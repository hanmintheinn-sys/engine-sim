#include "sim_orchestrator.h"
#include <string.h>

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif

#define WASM_TRACE_RING_CAP 1024u
#define WASM_TRACE_STRIDE   16u
#define WASM_AUDIO_RING_LEN 4096

/* Static linear-memory state (zero dynamic heap allocation) */
static SimState       g_sim;
static SimClosedLoop  g_cl;
static SimClTelemetry g_cl_telem;
static double         g_trace_ring[WASM_TRACE_RING_CAP * WASM_TRACE_STRIDE];
static float          g_pose_f32[KIN_MAX_CYL * POSE_STRIDE];
static float          g_audio_ring[WASM_AUDIO_RING_LEN];
static uint32_t       g_trace_write_idx  = 0u;
static uint32_t       g_trace_latest_idx = 0u;
static uint32_t       g_audio_write_idx  = 0u;
static double         g_audio_dc_prev_x  = 0.0;
static double         g_audio_dc_prev_y  = 0.0;
static int            g_initialized      = 0;
static int            g_cl_initialized   = 0;
static int            g_active_mode      = 0; /* 0 = legacy SimState, 1 = Phase 5C SimClosedLoop */

static void reset_bridge_buffers(void)
{
    memset(g_trace_ring, 0, sizeof(g_trace_ring));
    memset(g_pose_f32, 0, sizeof(g_pose_f32));
    memset(g_audio_ring, 0, sizeof(g_audio_ring));
    g_trace_write_idx  = 0u;
    g_trace_latest_idx = 0u;
    g_audio_write_idx  = 0u;
    g_audio_dc_prev_x  = 0.0;
    g_audio_dc_prev_y  = 0.0;
    sim_pack_trace16(&g_sim, &g_trace_ring[0]);
}

static double compute_exhaust_audio_sample(void)
{
    const int n_cyl = g_sim.crank_cfg.n_cyl;
    double x_raw = 0.0;
    double omega_abs = fabs(g_sim.crank.omega);
    int k;

    if (n_cyl <= 0) {
        return 0.0;
    }

    if (g_sim.physics_mode == (int)SIM_PHYS_COUPLED_0D_1D) {
        double sum = 0.0;
        for (k = 0; k < n_cyl; ++k) {
            if ((2 * k + 1) < g_sim.n_pipes) {
                const Pipe1D *pex = &g_sim.pipes[2 * k + 1];
                double r, u, p_ex, T, a;
                core_pipe1d_cell_prim(pex, pex->U, GLO(pex), &r, &u, &p_ex, &T, &a);
                sum += (p_ex - CORE_P_ATM);
            }
        }
        sum += 0.35 * (g_sim.plenums[1].p - CORE_P_ATM);
        x_raw = sum / ((double)n_cyl * 8.0e4);
    } else {
        double sum = 0.0;
        int fuel_on = (g_sim.ecu.enabled &&
                       !(g_sim.flags & SIM_WARN_FUEL_CUT) &&
                       g_sim.ecu.m_fuel_delivered_per_cyl > 1.0e-8) ? 1 : 0;
        double fuel_scale = core_clamp(g_sim.ecu.m_fuel_delivered_per_cyl / 3.2e-5, 0.0, 2.8);
        double p_evo_ex = (double)n_cyl *
            (6.0e4 * (g_sim.p_man / CORE_P_ATM) +
             (fuel_on ? (4.0e5 * (0.4 + 0.6 * fuel_scale)) : 0.0));

        for (k = 0; k < n_cyl; ++k) {
            double lift_ex = g_sim.pose[k].lift_ex;
            double dp = core_max(0.0, g_sim.p_cyl_cur[k] - CORE_P_ATM);
            double bank_gain = (g_sim.crank_cfg.bank_angle[k] > 0.0) ? 1.08 :
                               ((g_sim.crank_cfg.bank_angle[k] < 0.0) ? 0.92 : 1.0);

            if (lift_ex > 0.0) {
                double th_cyc = fmod(g_sim.crank.theta - g_sim.crank_cfg.fire_offset[k],
                                     CORE_FOUR_PI);
                double dth_ex;
                if (th_cyc < 0.0) {
                    th_cyc += CORE_FOUR_PI;
                }
                dth_ex = th_cyc - g_sim.vt_params.theta_evo;
                if (dth_ex < 0.0) {
                    dth_ex += CORE_FOUR_PI;
                }
                if (dth_ex >= 0.0 && dth_ex < g_sim.vt_params.dur_ex) {
                    double z = (dth_ex - 0.65) / 0.35;
                    double p_blow = p_evo_ex * exp(-0.5 * z * z);
                    dp = core_max(dp, p_blow);
                }
            }
            sum += bank_gain * dp * (lift_ex / 0.010);
        }
        x_raw = sum / ((double)n_cyl * 3.5e5);
    }

    if (!isfinite(x_raw) || omega_abs < 3.0) {
        x_raw = 0.0;
    } else {
        double gate = core_clamp((omega_abs - 3.0) / 7.0, 0.0, 1.0);
        x_raw *= gate;
    }

    return x_raw;
}

EMSCRIPTEN_KEEPALIVE
void wasm_pack_pose_f32(void)
{
    const double *src = (const double *)g_sim.pose;
    int total = g_sim.crank_cfg.n_cyl * POSE_STRIDE;
    int i;

    if (!g_initialized) {
        return;
    }
    if (total < 0) {
        total = 0;
    }
    if (total > KIN_MAX_CYL * POSE_STRIDE) {
        total = KIN_MAX_CYL * POSE_STRIDE;
    }
    for (i = 0; i < total; ++i) {
        g_pose_f32[i] = (float)src[i];
    }
}

EMSCRIPTEN_KEEPALIVE
int wasm_sim_init(int layout, int fuel_mode, uint32_t seed)
{
    int rc;

    if (layout < (int)LAYOUT_1CYL || layout > (int)LAYOUT_V8) {
        return (int)SIM_ERR_CONFIG;
    }
    if (fuel_mode < (int)ECU_MODE_SI_PFI || fuel_mode > (int)ECU_MODE_CI_PDE_EUI) {
        return (int)SIM_ERR_CONFIG;
    }

    rc = sim_init(&g_sim, (EngineLayout)layout, (EcuFuelMode)fuel_mode, (uint64_t)seed);
    if (rc != 0) {
        g_initialized = 0;
        return rc;
    }

    g_initialized = 1;
    g_active_mode = 0;
    reset_bridge_buffers();
    wasm_pack_pose_f32();
    return 0;
}

EMSCRIPTEN_KEEPALIVE
void wasm_sim_reset(uint32_t seed)
{
    if (!g_initialized) {
        (void)wasm_sim_init((int)LAYOUT_I4, (int)ECU_MODE_SI_PFI, seed);
        return;
    }
    g_active_mode = 0;
    sim_reset(&g_sim, (uint64_t)seed);
    reset_bridge_buffers();
    wasm_pack_pose_f32();
}

EMSCRIPTEN_KEEPALIVE
void wasm_sim_set_controls(int ecu_enabled,
                           int starter_on,
                           double pedal,
                           double brake_nm,
                           double visc,
                           double boost_bar)
{
    if (!g_initialized) {
        return;
    }
    g_sim.ecu.enabled   = (ecu_enabled != 0) ? 1 : 0;
    g_sim.starter_on    = (starter_on != 0) ? 1 : 0;
    g_sim.app_pedal     = isfinite(pedal) ? core_clamp(pedal, 0.0, 1.0) : 0.0;
    g_sim.dyno_brake_Nm = isfinite(brake_nm) ? core_max(brake_nm, 0.0) : 0.0;
    g_sim.dyno_visc     = isfinite(visc) ? core_max(visc, 0.0) : 0.0;
    if (isfinite(boost_bar) && boost_bar > 0.0) {
        g_sim.p_boost_target = core_clamp(boost_bar * 1.0e5, 1.0e5, 3.0e5);
    }
}

EMSCRIPTEN_KEEPALIVE
int wasm_sim_step_fixed(double dt_fixed)
{
    int rc;

    if (!g_initialized || !isfinite(dt_fixed) || dt_fixed <= 0.0) {
        return (int)SIM_ERR_CONFIG;
    }

    rc = sim_step_fixed(&g_sim, dt_fixed);
    sim_pack_trace16(&g_sim, &g_trace_ring[g_trace_write_idx * WASM_TRACE_STRIDE]);
    g_trace_latest_idx = g_trace_write_idx;
    g_trace_write_idx  = (g_trace_write_idx + 1u) % WASM_TRACE_RING_CAP;

    {
        double x_raw = compute_exhaust_audio_sample();
        double y = x_raw - g_audio_dc_prev_x + 0.965 * g_audio_dc_prev_y;
        if (!isfinite(y)) {
            y = 0.0;
            g_audio_dc_prev_x = 0.0;
            g_audio_dc_prev_y = 0.0;
        } else {
            g_audio_dc_prev_x = x_raw;
            g_audio_dc_prev_y = y;
        }
        g_audio_ring[g_audio_write_idx & (uint32_t)(WASM_AUDIO_RING_LEN - 1)] = (float)y;
        g_audio_write_idx++;
    }
    return rc;
}

EMSCRIPTEN_KEEPALIVE
int wasm_sim_step_frame(double frame_dt, double dt_fixed)
{
    double t_next, t_target;
    int steps = 0;

    if (!g_initialized || !isfinite(frame_dt) || !isfinite(dt_fixed) ||
        frame_dt < 0.0 || dt_fixed <= 0.0) {
        return 0;
    }

    t_next = g_sim.t_wall + frame_dt;
    g_sim.t_comp += (fabs(g_sim.t_wall) >= fabs(frame_dt))
        ? (g_sim.t_wall - t_next) + frame_dt
        : (frame_dt - t_next) + g_sim.t_wall;
    g_sim.t_wall = t_next;
    t_target = g_sim.t_wall + g_sim.t_comp;

    while (g_sim.t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
        if (wasm_sim_step_fixed(dt_fixed) != 0) {
            break;
        }
        steps++;
    }
    return steps;
}

EMSCRIPTEN_KEEPALIVE
const double *wasm_get_pose_ptr(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (const double *)g_cl.pose;
    }
    return (const double *)g_sim.pose;
}

EMSCRIPTEN_KEEPALIVE
const float *wasm_get_pose_f32_ptr(void)
{
    return (const float *)g_pose_f32;
}

EMSCRIPTEN_KEEPALIVE
const double *wasm_get_trace_ptr(void)
{
    return &g_trace_ring[g_trace_latest_idx * WASM_TRACE_STRIDE];
}

EMSCRIPTEN_KEEPALIVE
const double *wasm_get_trace_ring_ptr(void)
{
    return g_trace_ring;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_trace_ring_cap(void)
{
    return (int)WASM_TRACE_RING_CAP;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_trace_latest_idx(void)
{
    return (int)g_trace_latest_idx;
}

EMSCRIPTEN_KEEPALIVE
float *wasm_get_audio_ring_ptr(void)
{
    return g_audio_ring;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_audio_ring_len(void)
{
    return (int)WASM_AUDIO_RING_LEN;
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_get_audio_write_idx(void)
{
    return g_audio_write_idx;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_n_cyl(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl.crank_cfg.n_cyl;
    }
    return g_sim.crank_cfg.n_cyl;
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_get_flags(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.flags;
    }
    return g_sim.flags;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_sync_state(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (int)g_cl_telem.sync_mode;
    }
    return g_sim.ecu.trig.sync_state;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_sim_time(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.time_s;
    }
    return g_sim.t_sim;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_wall_time(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl.host_t_wall + g_cl.host_t_comp;
    }
    return g_sim.t_wall + g_sim.t_comp;
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_get_n_steps(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (uint32_t)g_cl_telem.tick;
    }
    return (uint32_t)g_sim.n_steps;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_rpm(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.rpm;
    }
    return g_sim.crank.omega * (30.0 / CORE_PI);
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_map_pa(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.map_pa;
    }
    return g_sim.p_man;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_turbo_rpm(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl.sock_next.exh_out.omega_turbo_rads * (30.0 / CORE_PI);
    }
    return g_sim.turbo.omega * (30.0 / CORE_PI);
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_tps(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.etc_cmd;
    }
    return g_sim.ecu.tps_actual;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_inj_pulse_s(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl.sock_next.ecu_ctrl_out.inj_pw_s;
    }
    return g_sim.ecu.inj_pulse_s;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_ign_dwell_s(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl.sock_next.ecu_ctrl_out.dwell_s;
    }
    return g_sim.ecu.ign_dwell_s;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_etc_duty(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.etc_cmd;
    }
    return g_sim.ecu.etc_duty;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_wg_duty(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.wg_cmd;
    }
    return g_sim.ecu.wg_duty;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_p_inj_pa(void)
{
    if (!g_initialized) {
        return 0.0;
    }
    return g_sim.ecu.fuel_cmd.p_inj_pa;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_wiebe_terms(void)
{
    if (!g_initialized) {
        return 0;
    }
    return (int)g_sim.cyl[0].multi_wiebe.n_terms;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_bank_angle(int k)
{
    if (k < 0 || k >= g_sim.crank_cfg.n_cyl) {
        return 0.0;
    }
    return g_sim.crank_cfg.bank_angle[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_pin_phase(int k)
{
    if (k < 0 || k >= g_sim.crank_cfg.n_cyl) {
        return 0.0;
    }
    return g_sim.crank_cfg.pin_phase[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_z_pos(int k)
{
    if (k < 0 || k >= g_sim.crank_cfg.n_cyl) {
        return 0.0;
    }
    return g_sim.crank_cfg.z_pos[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_fire_offset(int k)
{
    if (k < 0 || k >= g_sim.crank_cfg.n_cyl) {
        return 0.0;
    }
    return g_sim.crank_cfg.fire_offset[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_bore(void)
{
    return g_sim.crank_cfg.B;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_stroke(void)
{
    return g_sim.crank_cfg.S;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_conrod(void)
{
    return g_sim.crank_cfg.l;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_s_tdc(void)
{
    return g_sim.crank_cfg.s_tdc;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_e_pin(void)
{
    return g_sim.crank_cfg.e_pin;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_cr(void)
{
    return g_sim.crank_cfg.cr;
}

EMSCRIPTEN_KEEPALIVE
void wasm_sim_set_physics_mode(int mode)
{
    if (!g_initialized) {
        return;
    }
    sim_set_physics_mode(&g_sim,
                         (mode != 0) ? SIM_PHYS_COUPLED_0D_1D : SIM_PHYS_FAST_MVEM);
    sim_pack_trace16(&g_sim, &g_trace_ring[g_trace_latest_idx * WASM_TRACE_STRIDE]);
    wasm_pack_pose_f32();
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_physics_mode(void)
{
    if (!g_initialized) {
        return (int)SIM_PHYS_FAST_MVEM;
    }
    return g_sim.physics_mode;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_runner_in_p(int cyl_idx)
{
    const Pipe1D *p;
    double r, u, press, T, a;

    if (!g_initialized || cyl_idx < 0 || cyl_idx >= g_sim.crank_cfg.n_cyl) {
        return CORE_P_ATM;
    }
    if (g_sim.physics_mode != (int)SIM_PHYS_COUPLED_0D_1D ||
        (2 * cyl_idx) >= g_sim.n_pipes) {
        return g_sim.p_man;
    }
    p = &g_sim.pipes[2 * cyl_idx + 0];
    core_pipe1d_cell_prim(p, p->U, GHI(p), &r, &u, &press, &T, &a);
    return press;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_runner_ex_p(int cyl_idx)
{
    const Pipe1D *p;
    double r, u, press, T, a;

    if (!g_initialized || cyl_idx < 0 || cyl_idx >= g_sim.crank_cfg.n_cyl) {
        return CORE_P_ATM;
    }
    if (g_sim.physics_mode != (int)SIM_PHYS_COUPLED_0D_1D ||
        (2 * cyl_idx + 1) >= g_sim.n_pipes) {
        return g_sim.p_exh;
    }
    p = &g_sim.pipes[2 * cyl_idx + 1];
    core_pipe1d_cell_prim(p, p->U, GLO(p), &r, &u, &press, &T, &a);
    return press;
}

/* ============================================================================
 * Phase 4B — SIL Physical Socket Bus & Sensor Layer WASM Exports
 * ============================================================================ */

EMSCRIPTEN_KEEPALIVE
double wasm_sil_get_sensor_v(int sock_id)
{
    if (!g_initialized || sock_id < 0 || sock_id >= g_sim.sil_bench.bus.n_sockets) {
        return 0.0;
    }
    return g_sim.sil_bench.bus.sockets[sock_id].effort;
}

EMSCRIPTEN_KEEPALIVE
double wasm_sil_get_sensor_aux1(int sock_id)
{
    if (!g_initialized || sock_id < 0 || sock_id >= g_sim.sil_bench.bus.n_sockets) {
        return 0.0;
    }
    return g_sim.sil_bench.bus.sockets[sock_id].aux1;
}

EMSCRIPTEN_KEEPALIVE
void wasm_sil_set_fault(int sock_id, int fault_flags)
{
    if (!g_initialized || sock_id < 0 || sock_id >= g_sim.sil_bench.bus.n_sockets) {
        return;
    }
    sil_bus_set_fault(&g_sim.sil_bench.bus, (int32_t)sock_id, (int32_t)fault_flags);
    if (fault_flags != SOCK_FAULT_NONE) {
        sil_bus_apply_elec_fault(&g_sim.sil_bench.bus.sockets[sock_id], 12.6);
    } else {
        sil_bench_step(&g_sim.sil_bench, 0.0);
    }
}

EMSCRIPTEN_KEEPALIVE
int wasm_sil_get_part_count(void)
{
    if (!g_initialized) {
        return 0;
    }
    return (int)g_sim.sil_bench.n_parts;
}

EMSCRIPTEN_KEEPALIVE
int wasm_sil_get_default_sock_id(int sensor_idx)
{
    if (!g_initialized) {
        return -1;
    }
    switch (sensor_idx) {
    case 0: return (int)g_sim.sock_ckp_v;
    case 1: return (int)g_sim.sock_cmp_v;
    case 2: return (int)g_sim.sock_map_v;
    case 3: return (int)g_sim.sock_clt_v;
    case 4: return (int)g_sim.sock_rail_v;
    case 5: return (int)g_sim.sock_o2_v;
    default: return -1;
    }
}

/* ============================================================================
 * Phase 5C — Full Closed-Loop WASM Telemetry & Fault-Injection Exports
 * ============================================================================ */

static void refresh_cl_pose_f32(void)
{
    const double *src = (const double *)g_cl.pose;
    int total = g_cl.crank_cfg.n_cyl * POSE_STRIDE;
    int i;
    if (total < 0) total = 0;
    if (total > KIN_MAX_CYL * POSE_STRIDE) total = KIN_MAX_CYL * POSE_STRIDE;
    for (i = 0; i < total; ++i) {
        g_pose_f32[i] = (float)src[i];
    }
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_init(int layout, int eng_type, double T_init_K, uint32_t seed)
{
    int rc;
    EcuCtrlEngineType et = (eng_type == (int)ECUC_ENG_CI_DIESEL)
        ? ECUC_ENG_CI_DIESEL : ECUC_ENG_SI_GASOLINE;
    rc = sim_cl_init(&g_cl, (EngineLayout)layout, et, T_init_K, (uint64_t)seed);
    if (rc != 0) {
        g_cl_initialized = 0;
        return rc;
    }
    g_cl_initialized = 1;
    g_active_mode    = 1;
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    refresh_cl_pose_f32();
    return 0;
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_reset(uint32_t seed)
{
    if (!g_cl_initialized) {
        (void)wasm_cl_init((int)LAYOUT_I4, (int)ECUC_ENG_SI_GASOLINE, 358.15, seed);
        return;
    }
    g_active_mode = 1;
    sim_cl_reset(&g_cl, (uint64_t)seed);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    refresh_cl_pose_f32();
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_set_controls(int key_run, int key_crank, double pedal,
                          int ac_clutch_cmd, double dyno_torque_nm, int clutch_engaged)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_set_controls(&g_cl, key_run, key_crank, pedal, ac_clutch_cmd,
                        dyno_torque_nm, clutch_engaged);
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_tick(void)
{
    int rc;
    if (!g_cl_initialized) {
        return (int)SIM_ERR_CONFIG;
    }
    rc = sim_cl_step_tick(&g_cl);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    return rc;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_duration(double duration_s)
{
    int rc;
    if (!g_cl_initialized) {
        return (int)SIM_ERR_CONFIG;
    }
    rc = sim_cl_step_duration(&g_cl, duration_s);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    refresh_cl_pose_f32();
    return rc;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_frame(double frame_dt)
{
    int steps;
    if (!g_cl_initialized) {
        return 0;
    }
    steps = sim_cl_step_host_frame(&g_cl, frame_dt);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    refresh_cl_pose_f32();
    return steps;
}

EMSCRIPTEN_KEEPALIVE
const SimClTelemetry *wasm_cl_get_telemetry_ptr(void)
{
    return &g_cl_telem;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_p_rail_pa(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.p_rail_pa;
    }
    return g_initialized ? g_sim.ecu.p_rail : 0.0;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_p_boost_pa(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.p_boost_pa;
    }
    if (!g_initialized) {
        return CORE_P_ATM;
    }
    {
        double n_tc = g_sim.turbo.omega / core_max(g_sim.turbo.omega_ref, 1.0);
        return CORE_P_ATM * core_clamp(1.0 + 1.25 * n_tc * n_tc, 1.0, 3.2);
    }
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_lambda(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.lambda;
    }
    if (!g_initialized || g_sim.cyl[0].comb.phi_used <= 1.0e-6) {
        return 1.0;
    }
    return 1.0 / g_sim.cyl[0].comb.phi_used;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_t_coolant_k(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.t_coolant_K;
    }
    return g_initialized ? g_sim.clt_true : CORE_T_REF;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_t_head_k(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.t_head_K;
    }
    return g_initialized ? (g_sim.clt_true + 15.0) : CORE_T_REF;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_opacity_pct(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.opacity_pct;
    }
    return 0.0;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_dtc_count(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (int)g_cl_telem.dtc_count;
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_mil(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (int)g_cl_telem.mil_on;
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_limp_home(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (int)g_cl_telem.limp_home;
    }
    return (g_initialized && (g_sim.flags & SIM_WARN_ETC_FAULT)) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE double wasm_cl_get_rpm(void)          { return g_cl_telem.rpm; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ecu_rpm(void)      { return g_cl_telem.ecu_rpm; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_map_pa(void)       { return g_cl_telem.map_pa; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_p_rail_pa(void)    { return g_cl_telem.p_rail_pa; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_p_boost_pa(void)   { return g_cl_telem.p_boost_pa; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_lambda(void)       { return g_cl_telem.lambda; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_t_coolant_k(void)  { return g_cl_telem.t_coolant_K; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_t_head_k(void)     { return g_cl_telem.t_head_K; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_t_block_k(void)    { return g_cl_telem.t_block_K; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_t_oil_k(void)      { return g_cl_telem.t_oil_K; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_p_oil_pa(void)     { return g_cl_telem.p_oil_pa; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_opacity_pct(void)  { return g_cl_telem.opacity_pct; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_v_batt_v(void)     { return g_cl_telem.v_batt_V; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_sim_time_s(void)   { return g_cl_telem.time_s; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_throt_deg(void)    { return g_cl_telem.throt_angle_deg; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_stft(void)         { return g_cl_telem.stft; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ltft(void)         { return g_cl_telem.ltft; }
EMSCRIPTEN_KEEPALIVE int    wasm_cl_get_sync_mode(void)    { return (int)g_cl_telem.sync_mode; }
EMSCRIPTEN_KEEPALIVE int    wasm_cl_get_dtc_count(void)    { return (int)g_cl_telem.dtc_count; }
EMSCRIPTEN_KEEPALIVE int    wasm_cl_get_mil(void)          { return (int)g_cl_telem.mil_on; }
EMSCRIPTEN_KEEPALIVE int    wasm_cl_get_limp_home(void)    { return (int)g_cl_telem.limp_home; }
EMSCRIPTEN_KEEPALIVE int    wasm_cl_get_ac_engaged(void)   { return (int)g_cl_telem.ac_engaged; }

EMSCRIPTEN_KEEPALIVE
void wasm_set_engine_fault(int fault_id, double value)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_set_engine_fault(&g_cl, (SimClEngineFaultId)fault_id, value);
}

EMSCRIPTEN_KEEPALIVE
void wasm_set_harness_sens_fault(int pin_idx, int fault_type)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_set_harness_sens_fault(&g_cl, (HarnessSensPin)pin_idx, (WireFaultType)fault_type);
}

EMSCRIPTEN_KEEPALIVE
void wasm_set_harness_act_fault(int pin_idx, int fault_type)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_set_harness_act_fault(&g_cl, (HarnessActPin)pin_idx, (WireFaultType)fault_type);
}

EMSCRIPTEN_KEEPALIVE
void wasm_set_harness_gnd_corroded(int corroded)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_set_harness_gnd_corroded(&g_cl, (int32_t)corroded);
}

EMSCRIPTEN_KEEPALIVE
void wasm_swap_harness_sens_pins(int pin_a, int pin_b)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_swap_harness_sens_pins(&g_cl, (HarnessSensPin)pin_a, (HarnessSensPin)pin_b);
}

EMSCRIPTEN_KEEPALIVE
void wasm_clear_dtcs(void)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_clear_dtcs(&g_cl);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
}
