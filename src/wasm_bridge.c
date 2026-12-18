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
static EngineProfilePOD g_profile_staging;
static int32_t          g_last_profile_err_field = (int32_t)EP_ERR_NONE;
static double         g_trace_ring[WASM_TRACE_RING_CAP * WASM_TRACE_STRIDE];
static float          g_pose_f32[KIN_MAX_CYL * POSE_STRIDE];
#define RUNNER_VIS_MAX_CELLS 32
static float g_run_in_cells_f32[KIN_MAX_CYL * RUNNER_VIS_MAX_CELLS];
static float g_run_ex_cells_f32[KIN_MAX_CYL * RUNNER_VIS_MAX_CELLS];
static int   g_run_vis_cells = 0;
#define BM_STATE_F32_LEN 16
static float g_bm_state_f32[BM_STATE_F32_LEN];
void wasm_pack_bm_state_f32(void);

void wasm_pack_runner_cells_f32(void);

static float          g_audio_ring[WASM_AUDIO_RING_LEN];
static double         g_prev_pose_f64[KIN_MAX_CYL * POSE_STRIDE];
static float          g_prev_pose_f32[KIN_MAX_CYL * POSE_STRIDE];
static float          g_prev_bm_state_f32[BM_STATE_F32_LEN];
static uint64_t       g_prev_tick_u64 = 0ULL;
static double         g_prev_time_s   = 0.0;
static SimEvent       g_event_drain[SIM_EVENT_RING_CAP];

typedef struct {
    uint64_t tick;
    double   time_s;
    double   pose_f64[KIN_MAX_CYL * POSE_STRIDE];
    float    pose_f32[KIN_MAX_CYL * POSE_STRIDE];
    float    bm_f32[BM_STATE_F32_LEN];
} BridgeSnapStaging;

static BridgeSnapStaging g_snap_stage;
static uint32_t       g_trace_write_idx  = 0u;
static uint32_t       g_trace_latest_idx = 0u;
static uint32_t       g_audio_write_idx  = 0u;
static double         g_audio_dc_prev_x  = 0.0;
static double         g_audio_dc_prev_y  = 0.0;
static int            g_initialized      = 0;
static int            g_cl_initialized   = 0;
static int            g_active_mode      = 0; /* 0 = legacy SimState, 1 = Phase 5C SimClosedLoop */
static double         g_cl_spark_vis_s[KIN_MAX_CYL];
static double         g_cl_inj_vis_s[KIN_MAX_CYL];
static double         g_cl_knock_vis_s   = 0.0;
static uint32_t       g_cl_trace_count   = 0u;
static int            g_in_cmd_dispatch  = 0;
static SimStateDigest g_m8_digest;
static char           g_m8_digest_hex[65];
static SimCheckpoint  g_m8_ckpt_drain[SIM_CHECKPOINT_CAP];
static SimReplayCmd   g_m8_rec_drain[SIM_CMD_LOG_CAP];
static SimReplayCmd   g_m8_replay_stage[SIM_REPLAY_CMD_CAP];
static uint8_t        g_m8_cmd24_staging[SIM_CMD24_BYTES];

static void m8_encode_cmd24(uint8_t out[SIM_CMD24_BYTES],
                            uint8_t op, uint8_t a, uint8_t b, uint8_t c,
                            uint32_t u32a, double f64a, double f64b)
{
    uint64_t ua = 0ULL, ub = 0ULL;
    memset(out, 0, SIM_CMD24_BYTES);
    out[0] = op;
    out[1] = a;
    out[2] = b;
    out[3] = c;
    out[4] = (uint8_t)(u32a);
    out[5] = (uint8_t)(u32a >> 8);
    out[6] = (uint8_t)(u32a >> 16);
    out[7] = (uint8_t)(u32a >> 24);
    memcpy(&ua, &f64a, 8u);
    memcpy(&ub, &f64b, 8u);
    out[8]  = (uint8_t)(ua);        out[9]  = (uint8_t)(ua >> 8);
    out[10] = (uint8_t)(ua >> 16);  out[11] = (uint8_t)(ua >> 24);
    out[12] = (uint8_t)(ua >> 32);  out[13] = (uint8_t)(ua >> 40);
    out[14] = (uint8_t)(ua >> 48);  out[15] = (uint8_t)(ua >> 56);
    out[16] = (uint8_t)(ub);        out[17] = (uint8_t)(ub >> 8);
    out[18] = (uint8_t)(ub >> 16);  out[19] = (uint8_t)(ub >> 24);
    out[20] = (uint8_t)(ub >> 32);  out[21] = (uint8_t)(ub >> 40);
    out[22] = (uint8_t)(ub >> 48);  out[23] = (uint8_t)(ub >> 56);
}

static void m8_maybe_record(uint8_t op, uint8_t a, uint8_t b, uint8_t c,
                            uint32_t u32a, double f64a, double f64b)
{
    uint8_t pkt[SIM_CMD24_BYTES];
    if (!g_cl_initialized || g_in_cmd_dispatch) {
        return;
    }
    if (!sim_cl_cmd_log_is_active(&g_cl)) {
        return;
    }
    m8_encode_cmd24(pkt, op, a, b, c, u32a, f64a, f64b);
    sim_cl_cmd_log_record(&g_cl, pkt);
}

static void cl_pack_trace16(const SimClosedLoop *cl, double out[16])
{
    double vd = (cl->crank_cfg.V_d > 1.0e-9) ? cl->crank_cfg.V_d : 1.0e-9;
    out[0]  = cl->crank.theta;
    out[1]  = cl->clk.time_s;
    out[2]  = cl->sock_next.p_cyl_pa[0];
    out[3]  = cl->sock_next.env_out.T_amb_K;
    out[4]  = cl->sock_next.V_cyl_m3[0] / vd;
    out[5]  = cl->sock_next.intake_out.mdot_maf_kgs;
    out[6]  = cl->sock_next.exh_mdot_avg_kgs;
    out[7]  = cl->sock_next.intake_out.p_man_pa;
    out[8]  = cl->sock_next.exh_T_avg_K;
    out[9]  = cl->sock_next.exh_out.p_exh_man_pa;
    out[10] = cl->sock_next.exh_out.omega_turbo_rads;
    out[11] = cl->crank.tau_gas_total;
    out[12] = cl->sock_next.ecu_ctrl_out.etc_cmd;
    out[13] = cl->sock_next.exh_out.P_comp_W;
    out[14] = (double)cl->flags;
    out[15] = cl->crank.omega;
}

static void reset_bridge_buffers(void)
{
    int k;
    memset(g_trace_ring, 0, sizeof(g_trace_ring));
    memset(g_pose_f32, 0, sizeof(g_pose_f32));
    memset(g_audio_ring, 0, sizeof(g_audio_ring));
    g_trace_write_idx  = 0u;
    g_trace_latest_idx = 0u;
    g_audio_write_idx  = 0u;
    g_audio_dc_prev_x  = 0.0;
    g_audio_dc_prev_y  = 0.0;
    g_cl_trace_count   = 0u;
    g_cl_knock_vis_s   = 0.0;
    for (k = 0; k < KIN_MAX_CYL; ++k) {
        g_cl_spark_vis_s[k] = 0.0;
        g_cl_inj_vis_s[k]   = 0.0;
    }
    memset(g_prev_pose_f64, 0, sizeof(g_prev_pose_f64));
    memset(g_prev_pose_f32, 0, sizeof(g_prev_pose_f32));
    memset(g_prev_bm_state_f32, 0, sizeof(g_prev_bm_state_f32));
    g_prev_tick_u64 = 0ULL;
    g_prev_time_s   = 0.0;
    if (g_active_mode == 1 && g_cl_initialized) {
        int total = g_cl.crank_cfg.n_cyl * POSE_STRIDE;
        if (total < 0) total = 0;
        if (total > KIN_MAX_CYL * POSE_STRIDE) total = KIN_MAX_CYL * POSE_STRIDE;
        g_prev_tick_u64 = g_cl.clk.tick;
        g_prev_time_s   = g_cl.clk.time_s;
        memcpy(g_prev_pose_f64, g_cl.pose, (size_t)total * sizeof(double));
        for (k = 0; k < total; ++k) {
            g_prev_pose_f32[k] = (float)((const double *)g_cl.pose)[k];
        }
        wasm_pack_bm_state_f32();
        memcpy(g_prev_bm_state_f32, g_bm_state_f32, sizeof(g_prev_bm_state_f32));
        cl_pack_trace16(&g_cl, &g_trace_ring[0]);
        g_cl_trace_count = 1u;
    } else if (g_initialized) {
        int total = g_sim.crank_cfg.n_cyl * POSE_STRIDE;
        if (total < 0) total = 0;
        if (total > KIN_MAX_CYL * POSE_STRIDE) total = KIN_MAX_CYL * POSE_STRIDE;
        g_prev_tick_u64 = g_sim.n_steps;
        g_prev_time_s   = g_sim.t_sim;
        memcpy(g_prev_pose_f64, g_sim.pose, (size_t)total * sizeof(double));
        for (k = 0; k < total; ++k) {
            g_prev_pose_f32[k] = (float)((const double *)g_sim.pose)[k];
        }
        sim_pack_trace16(&g_sim, &g_trace_ring[0]);
    }
}

static void capture_snap_stage(void)
{
    int i, total = 0;
    memset(&g_snap_stage, 0, sizeof(g_snap_stage));
    if (g_active_mode == 1 && g_cl_initialized) {
        total = g_cl.crank_cfg.n_cyl * POSE_STRIDE;
        if (total < 0) total = 0;
        if (total > KIN_MAX_CYL * POSE_STRIDE) total = KIN_MAX_CYL * POSE_STRIDE;
        g_snap_stage.tick   = g_cl.clk.tick;
        g_snap_stage.time_s = g_cl.clk.time_s;
        memcpy(g_snap_stage.pose_f64, g_cl.pose, (size_t)total * sizeof(double));
        for (i = 0; i < total; ++i) {
            g_snap_stage.pose_f32[i] = (float)g_snap_stage.pose_f64[i];
        }
        wasm_pack_bm_state_f32();
        memcpy(g_snap_stage.bm_f32, g_bm_state_f32, sizeof(g_snap_stage.bm_f32));
    } else if (g_initialized) {
        const double *src = (const double *)g_sim.pose;
        total = g_sim.crank_cfg.n_cyl * POSE_STRIDE;
        if (total < 0) total = 0;
        if (total > KIN_MAX_CYL * POSE_STRIDE) total = KIN_MAX_CYL * POSE_STRIDE;
        g_snap_stage.tick   = g_sim.n_steps;
        g_snap_stage.time_s = g_sim.t_sim;
        memcpy(g_snap_stage.pose_f64, src, (size_t)total * sizeof(double));
        for (i = 0; i < total; ++i) {
            g_snap_stage.pose_f32[i] = (float)src[i];
        }
    }
}

static void commit_prev_from_stage(void)
{
    g_prev_tick_u64 = g_snap_stage.tick;
    g_prev_time_s   = g_snap_stage.time_s;
    memcpy(g_prev_pose_f64, g_snap_stage.pose_f64, sizeof(g_prev_pose_f64));
    memcpy(g_prev_pose_f32, g_snap_stage.pose_f32, sizeof(g_prev_pose_f32));
    memcpy(g_prev_bm_state_f32, g_snap_stage.bm_f32, sizeof(g_prev_bm_state_f32));
}

static double compute_cl_exhaust_audio_sample(void)
{
    const int n_cyl = g_cl.crank_cfg.n_cyl;
    double omega_abs = fabs(g_cl.crank.omega);
    double sum = 0.0;
    double x_raw;
    int k;

    if (!g_cl_initialized || n_cyl <= 0) {
        return 0.0;
    }

    if (g_cl.enable_1d_euler) {
        /* M10: 1D on -> exhaust collector wave tap only. The wave is the
         * mean right-running characteristic (p-p_exh)+rho*a*u at each
         * exhaust runner outlet, DC-removed in cl_step_1d_runners; its
         * spectrum carries the firing harmonics physically. No synthetic
         * dp*lift/mdot fallback while 1D is on. Scale [ASSUMED: audio
         * gain only, ~1e4 Pa wave -> ~0.3 FS]. */
        double x_wave = g_cl.sock_next.exhaust_collector_wave_pa / 6.0e4;
        if (!isfinite(x_wave) || omega_abs < 3.0) {
            return 0.0;
        }
        return x_wave * core_clamp((omega_abs - 3.0) / 7.0, 0.0, 1.0);
    }

    for (k = 0; k < n_cyl; ++k) {
        double lift_ex = g_cl.pose[k].lift_ex;
        double p_cyl   = g_cl.sock_next.p_cyl_pa[k];
        double dp      = core_max(0.0, p_cyl - CORE_P_ATM);
        double m_exh   = core_max(0.0, g_cl.sock_next.comb_out[k].mdot_exh_kgs);
        double bank_gain = (g_cl.crank_cfg.bank_angle[k] > 0.0) ? 1.08 :
                           ((g_cl.crank_cfg.bank_angle[k] < 0.0) ? 0.92 : 1.0);
        sum += bank_gain * (dp * (lift_ex / 0.010) + m_exh * 1.2e6);
    }
    sum += 0.25 * core_max(0.0, g_cl.sock_next.exh_out.p_exh_man_pa - CORE_P_ATM);
    x_raw = sum / ((double)n_cyl * 3.0e5);

    if (!isfinite(x_raw) || omega_abs < 3.0) {
        x_raw = 0.0;
    } else {
        double gate = core_clamp((omega_abs - 3.0) / 7.0, 0.0, 1.0);
        x_raw *= gate;
    }
    return x_raw;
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

static void refresh_cl_pose_f32(void);

EMSCRIPTEN_KEEPALIVE
void wasm_pack_pose_f32(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        refresh_cl_pose_f32();
        wasm_pack_runner_cells_f32();
        return;
    }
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
    wasm_pack_runner_cells_f32();
    wasm_pack_bm_state_f32();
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

    capture_snap_stage();
    rc = sim_step_fixed(&g_sim, dt_fixed);
    commit_prev_from_stage();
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

    capture_snap_stage();
    t_next = g_sim.t_wall + frame_dt;
    g_sim.t_comp += (fabs(g_sim.t_wall) >= fabs(frame_dt))
        ? (g_sim.t_wall - t_next) + frame_dt
        : (frame_dt - t_next) + g_sim.t_wall;
    g_sim.t_wall = t_next;
    t_target = g_sim.t_wall + g_sim.t_comp;

    while (g_sim.t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
        if (sim_step_fixed(&g_sim, dt_fixed) != 0) {
            break;
        }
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
        steps++;
    }
    if (steps > 0) {
        commit_prev_from_stage();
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
        uint32_t f = g_cl_telem.flags | (uint32_t)g_cl.crank.flags;
        int k;
        int any_knock = (g_cl_knock_vis_s > 0.0 || g_cl.sock_next.knock_detected) ? 1 : 0;
        for (k = 0; k < g_cl.crank_cfg.n_cyl && k < KIN_MAX_CYL; ++k) {
            if (g_cl.comb[k].out.knock_flag) {
                any_knock = 1;
            }
        }
        if (!g_cl.ctrl_key_run) {
            f |= (uint32_t)SIM_WARN_SAFE_BOOT;
        }
        if (g_cl_telem.sync_mode == 0 && fabs(g_cl.crank.omega) > 5.0 && g_cl.ctrl_key_run) {
            f |= (uint32_t)SIM_WARN_SYNC_LOSS;
        }
        if (any_knock) {
            f |= (uint32_t)SIM_WARN_KNOCK;
        }
        if (g_cl.sock_next.ecu_ctrl_out.rev_limit_active) {
            f |= (uint32_t)(SIM_WARN_REV_LIMIT | SIM_WARN_FUEL_CUT);
        }
        if (g_cl_telem.limp_home) {
            f |= (uint32_t)SIM_WARN_ETC_FAULT;
        }
        if (g_cl_telem.dtc_count > 0 || g_cl_telem.mil_on) {
            f |= (uint32_t)SIM_WARN_SENSOR_FAULT;
        }
        if (g_cl.sock_next.smoke_out.dpf_clogged_flag || g_cl_telem.opacity_pct > 25.0) {
            f |= (uint32_t)SIM_WARN_SMOKE_LIMIT;
        }
        if (g_cl.sock_next.exh_out.surge_flag) {
            f |= (uint32_t)SIM_WARN_TURBO_SURGE;
        }
        if (g_cl.sock_next.exh_out.overboost_flag) {
            f |= (uint32_t)SIM_WARN_OVERBOOST;
        }
        if (g_cl.cooling.overheat_flag || g_cl.cooling.boiling_flag) {
            f |= (uint32_t)SIM_WARN_THERMAL;
        }
        /* SIM_WARN_CFL_SAT / SIM_WARN_KNOCK already surface via
         * g_cl_telem.flags (= cl->flags) and any_knock above. */
        return f;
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

static uint64_t bridge_curr_tick_u64(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl.tick_curr_u64;
    }
    if (g_initialized) {
        return g_sim.n_steps;
    }
    return 0ULL;
}

EMSCRIPTEN_KEEPALIVE uint32_t wasm_get_tick_lo(void)       { return (uint32_t)(bridge_curr_tick_u64() & 0xFFFFFFFFULL); }
EMSCRIPTEN_KEEPALIVE uint32_t wasm_get_tick_hi(void)       { return (uint32_t)(bridge_curr_tick_u64() >> 32); }
EMSCRIPTEN_KEEPALIVE double   wasm_get_tick_u64_f64(void)  { return (double)bridge_curr_tick_u64(); }
EMSCRIPTEN_KEEPALIVE uint32_t wasm_get_tick_prev_lo(void)  { return (uint32_t)(g_prev_tick_u64 & 0xFFFFFFFFULL); }
EMSCRIPTEN_KEEPALIVE uint32_t wasm_get_tick_prev_hi(void)  { return (uint32_t)(g_prev_tick_u64 >> 32); }
EMSCRIPTEN_KEEPALIVE double   wasm_get_tick_prev_u64_f64(void) { return (double)g_prev_tick_u64; }
EMSCRIPTEN_KEEPALIVE double   wasm_get_t_prev_s(void)      { return g_prev_time_s; }
EMSCRIPTEN_KEEPALIVE double   wasm_get_t_curr_s(void)      { return wasm_get_sim_time(); }
EMSCRIPTEN_KEEPALIVE const double *wasm_get_prev_pose_ptr(void)     { return g_prev_pose_f64; }
EMSCRIPTEN_KEEPALIVE const float  *wasm_get_prev_pose_f32_ptr(void) { return g_prev_pose_f32; }
EMSCRIPTEN_KEEPALIVE const float  *wasm_get_prev_bm_state_ptr(void) { return g_prev_bm_state_f32; }

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_get_event_count(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return sim_cl_event_count(&g_cl);
    }
    return 0u;
}

EMSCRIPTEN_KEEPALIVE
const SimEvent *wasm_get_event_ptr(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        (void)sim_event_ring_copy_fifo(&g_cl.events, g_event_drain, SIM_EVENT_RING_CAP);
    } else {
        memset(g_event_drain, 0, sizeof(g_event_drain));
    }
    return g_event_drain;
}

EMSCRIPTEN_KEEPALIVE
void wasm_clear_events(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        sim_cl_event_clear(&g_cl);
    }
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_get_trace_sample_count(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_trace_count;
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
        return g_cl_telem.tps_frac; /* actual butterfly, not target */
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
        return g_cl_telem.etc_duty; /* signed H-bridge duty */
    }
    return g_sim.ecu.etc_duty;
}

/* M10 DBW diag: 0 APP frac, 1 ETC target, 2 ETC duty, 3 TPS frac,
 * 4/5 APP1/2 V, 6/7 TPS1/2 V (harness pins as seen by ECU) */
EMSCRIPTEN_KEEPALIVE
double wasm_cl_get_dbw(int idx)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        switch (idx) {
            case 0: return g_cl_telem.app_frac;
            case 1: return g_cl_telem.etc_cmd;
            case 2: return g_cl_telem.etc_duty;
            case 3: return g_cl_telem.tps_frac;
            case 4: return g_cl_telem.v_app1_V;
            case 5: return g_cl_telem.v_app2_V;
            case 6: return g_cl_telem.v_tps1_V;
            case 7: return g_cl_telem.v_tps2_V;
            default: return 0.0;
        }
    }
    if (!g_initialized) return 0.0;
    switch (idx) {
        case 0: return g_sim.app_pedal;
        case 1: return g_sim.ecu.tps_target;
        case 2: return g_sim.ecu.etc_duty;
        case 3: return g_sim.ecu.tps_actual;
        case 4: return 0.5 + 4.0 * g_sim.app_pedal;
        case 5: return 4.5 - 4.0 * g_sim.app_pedal;
        case 6: return g_sim.ecu.sensors.tps_sens.track1.v_raw;
        case 7: return g_sim.ecu.sensors.tps_sens.track2.v_raw;
        default: return 0.0;
    }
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
    if (g_active_mode == 1 && g_cl_initialized) {
        return g_cl_telem.p_rail_pa;
    }
    if (!g_initialized) {
        return 0.0;
    }
    return g_sim.ecu.fuel_cmd.p_inj_pa;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_wiebe_terms(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (g_cl.eng_type == ECUC_ENG_CI_DIESEL) ? 2 : 1;
    }
    if (!g_initialized) {
        return 0;
    }
    return (int)g_sim.cyl[0].multi_wiebe.n_terms;
}

static const CrankConfig *active_crank_cfg(void)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return &g_cl.crank_cfg;
    }
    return &g_sim.crank_cfg;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_bank_angle(int k)
{
    const CrankConfig *cfg = active_crank_cfg();
    if (k < 0 || k >= cfg->n_cyl) {
        return 0.0;
    }
    return cfg->bank_angle[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_pin_phase(int k)
{
    const CrankConfig *cfg = active_crank_cfg();
    if (k < 0 || k >= cfg->n_cyl) {
        return 0.0;
    }
    return cfg->pin_phase[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_z_pos(int k)
{
    const CrankConfig *cfg = active_crank_cfg();
    if (k < 0 || k >= cfg->n_cyl) {
        return 0.0;
    }
    return cfg->z_pos[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_cyl_fire_offset(int k)
{
    const CrankConfig *cfg = active_crank_cfg();
    if (k < 0 || k >= cfg->n_cyl) {
        return 0.0;
    }
    return cfg->fire_offset[k];
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_bore(void)
{
    return active_crank_cfg()->B;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_stroke(void)
{
    return active_crank_cfg()->S;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_conrod(void)
{
    return active_crank_cfg()->l;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_s_tdc(void)
{
    return active_crank_cfg()->s_tdc;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_e_pin(void)
{
    return active_crank_cfg()->e_pin;
}

EMSCRIPTEN_KEEPALIVE
double wasm_get_geom_cr(void)
{
    return active_crank_cfg()->cr;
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
    if (g_active_mode == 1 && g_cl_initialized) {
        return 0;
    }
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

    if (g_active_mode == 1 && g_cl_initialized) {
        if (g_cl.enable_1d_euler &&
            cyl_idx >= 0 &&
            cyl_idx < g_cl.crank_cfg.n_cyl &&
            cyl_idx < KIN_MAX_CYL) {
            return g_cl.sock_next.p_port_in_pa[cyl_idx];
        }
        return g_cl.sock_next.intake_out.p_man_pa;
    }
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

    if (g_active_mode == 1 && g_cl_initialized) {
        if (g_cl.enable_1d_euler &&
            cyl_idx >= 0 &&
            cyl_idx < g_cl.crank_cfg.n_cyl &&
            cyl_idx < KIN_MAX_CYL) {
            return g_cl.sock_next.p_port_ex_pa[cyl_idx];
        }
        return g_cl.sock_next.exh_out.p_exh_man_pa;
    }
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

static void pack_pipe_cells_f32(const Pipe1D *p, float *dst, int n_out, int reverse)
{
    int i;
    int nc;
    if (!p || !dst || n_out <= 0) {
        return;
    }
    nc = p->n_cells;
    if (nc < PIPE_MIN_RUNNER_CELLS || nc > PIPE_MAX_CELLS) {
        for (i = 0; i < n_out; ++i) dst[i] = (float)CORE_P_ATM;
        return;
    }
    for (i = 0; i < n_out; ++i) {
        int src_i = (n_out == nc || n_out <= 1)
            ? i
            : (int)(((long)i * (long)(nc - 1)) / (long)(n_out - 1));
        int phys_i = reverse ? (nc - 1 - src_i) : src_i;
        double r = 0.0, u = 0.0, press = CORE_P_ATM, T = 300.0, a = 340.0;
        core_pipe1d_cell_prim(p, p->U, CELL(phys_i), &r, &u, &press, &T, &a);
        dst[i] = (float)press;
    }
}

EMSCRIPTEN_KEEPALIVE
void wasm_pack_runner_cells_f32(void)
{
    int k, n_cyl, n_cells = 0;
    if (g_active_mode == 1 && g_cl_initialized) {
        n_cyl = g_cl.crank_cfg.n_cyl;
        if (n_cyl > KIN_MAX_CYL) n_cyl = KIN_MAX_CYL;
        if (g_cl.enable_1d_euler && n_cyl > 0) {
            n_cells = g_cl.pipe_in[0].n_cells;
            if (n_cells > RUNNER_VIS_MAX_CELLS) n_cells = RUNNER_VIS_MAX_CELLS;
            if (n_cells < PIPE_MIN_RUNNER_CELLS) n_cells = 0;
            for (k = 0; k < n_cyl && n_cells > 0; ++k) {
                /* Intake: cell 0 = plenum (s=0), cell n-1 = valve port (s=1) */
                pack_pipe_cells_f32(&g_cl.pipe_in[k], &g_run_in_cells_f32[k * RUNNER_VIS_MAX_CELLS], n_cells, 0);
                /* Exhaust: reverse so cell 0 = collector (s=0), cell n-1 = valve port (s=1) */
                pack_pipe_cells_f32(&g_cl.pipe_ex[k], &g_run_ex_cells_f32[k * RUNNER_VIS_MAX_CELLS], n_cells, 1);
            }
        }
        g_run_vis_cells = n_cells;
        return;
    }
    if (g_initialized && g_sim.physics_mode == (int)SIM_PHYS_COUPLED_0D_1D && g_sim.n_pipes >= 2) {
        n_cyl = g_sim.crank_cfg.n_cyl;
        if (n_cyl > KIN_MAX_CYL) n_cyl = KIN_MAX_CYL;
        if (2 * n_cyl > g_sim.n_pipes) n_cyl = g_sim.n_pipes / 2;
        if (n_cyl > 0) {
            n_cells = g_sim.pipes[0].n_cells;
            if (n_cells > RUNNER_VIS_MAX_CELLS) n_cells = RUNNER_VIS_MAX_CELLS;
            if (n_cells < PIPE_MIN_RUNNER_CELLS) n_cells = 0;
            for (k = 0; k < n_cyl && n_cells > 0; ++k) {
                pack_pipe_cells_f32(&g_sim.pipes[2 * k + 0], &g_run_in_cells_f32[k * RUNNER_VIS_MAX_CELLS], n_cells, 0);
                pack_pipe_cells_f32(&g_sim.pipes[2 * k + 1], &g_run_ex_cells_f32[k * RUNNER_VIS_MAX_CELLS], n_cells, 1);
            }
        }
    }
    g_run_vis_cells = n_cells;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_runner_cell_count(void)
{
    return g_run_vis_cells;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_runner_cell_stride(void)
{
    return RUNNER_VIS_MAX_CELLS;
}

EMSCRIPTEN_KEEPALIVE
float *wasm_get_runner_in_cells_ptr(void)
{
    return g_run_in_cells_f32;
}

EMSCRIPTEN_KEEPALIVE
float *wasm_get_runner_ex_cells_ptr(void)
{
    return g_run_ex_cells_f32;
}

EMSCRIPTEN_KEEPALIVE
void wasm_pack_bm_state_f32(void)
{
    int i;
    if (g_active_mode == 1 && g_cl_initialized) {
        const BalanceMountState *bm = &g_cl.bal_mount;
        const BalancerCfg *bc = &g_cl.bal_mount_cfg.bal;
        g_bm_state_f32[0]  = (float)bm->disp_x;
        g_bm_state_f32[1]  = (float)bm->disp_y;
        g_bm_state_f32[2]  = (float)bm->disp_z;
        g_bm_state_f32[3]  = (float)bm->roll_z;
        g_bm_state_f32[4]  = (float)bm->pitch_x;
        g_bm_state_f32[5]  = (float)bm->yaw_y;
        g_bm_state_f32[6]  = (float)bm->dcg_x;
        g_bm_state_f32[7]  = (float)bm->dcg_y;
        g_bm_state_f32[8]  = (float)bm->dcg_z;
        g_bm_state_f32[9]  = (float)bm->theta_bal_L;
        g_bm_state_f32[10] = (float)bm->theta_bal_R;
        g_bm_state_f32[11] = (float)bm->vib_rms_ms2;
        g_bm_state_f32[12] = (float)bm->F_net_x;
        g_bm_state_f32[13] = (float)bm->F_net_y;
        g_bm_state_f32[14] = (float)((int)bc->mode);
        g_bm_state_f32[15] = (bc->enabled && bc->mode != BAL_MODE_NONE)
                           ? (bc->fault_belt_broken ? 0.25f : 1.0f)
                           : 0.0f;
        return;
    }
    for (i = 0; i < BM_STATE_F32_LEN; ++i) {
        g_bm_state_f32[i] = 0.0f;
    }
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_bm_state_len(void)
{
    return BM_STATE_F32_LEN;
}

EMSCRIPTEN_KEEPALIVE
float *wasm_get_bm_state_ptr(void)
{
    return g_bm_state_f32;
}

/* ============================================================================
 * Phase 4B — SIL Physical Socket Bus & Sensor Layer WASM Exports
 * ============================================================================ */

EMSCRIPTEN_KEEPALIVE
double wasm_sil_get_sensor_v(int sock_id)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        switch (sock_id) {
        case 0:  return g_cl.harness.out.v_sens_ecu_V[HPIN_CKP];
        case 1:  return g_cl.harness.out.v_sens_ecu_V[HPIN_CMP];
        case 2:  return g_cl.harness.out.v_sens_ecu_V[HPIN_MAP];
        case 3:  return g_cl.harness.out.v_sens_ecu_V[HPIN_CLT];
        case 4:  return g_cl.harness.out.v_sens_ecu_V[HPIN_RAIL_P];
        case 5:  return g_cl.harness.out.v_sens_ecu_V[HPIN_O2];
        case 6:  return g_cl.harness.out.v_sens_ecu_V[HPIN_TPS1];
        case 7:  return g_cl.harness.out.v_sens_ecu_V[HPIN_TPS2];
        case 8:  return g_cl.harness.out.v_sens_ecu_V[HPIN_IAT];
        case 9:  return g_cl.harness.out.v_sens_ecu_V[HPIN_KNOCK];
        case 10: return g_cl.harness.out.v_sens_ecu_V[HPIN_VBATT];
        case 11: return g_cl.harness.out.v_sens_ecu_V[HPIN_OIL_P];
        case 12: return g_cl.harness.out.v_sens_ecu_V[HPIN_BOOST_P];
        case 13: return g_cl.harness.out.v_sens_ecu_V[HPIN_APP1];
        case 14: return g_cl.harness.out.v_sens_ecu_V[HPIN_APP2];
        case 15: return g_cl.harness.out.v_sens_ecu_V[HPIN_DPF_DP];
        default: return 0.0;
        }
    }
    if (!g_initialized || sock_id < 0 || sock_id >= g_sim.sil_bench.bus.n_sockets) {
        return 0.0;
    }
    return g_sim.sil_bench.bus.sockets[sock_id].effort;
}

EMSCRIPTEN_KEEPALIVE
double wasm_sil_get_sensor_aux1(int sock_id)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        if (sock_id == 0) {
            return fabs(g_cl.harness.out.v_sens_ecu_V[HPIN_CKP]);
        }
        return wasm_sil_get_sensor_v(sock_id);
    }
    if (!g_initialized || sock_id < 0 || sock_id >= g_sim.sil_bench.bus.n_sockets) {
        return 0.0;
    }
    return g_sim.sil_bench.bus.sockets[sock_id].aux1;
}

EMSCRIPTEN_KEEPALIVE
void wasm_sil_set_fault(int sock_id, int fault_flags)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        m8_maybe_record((uint8_t)SIM_CMD_SIL_FAULT, 0u, 0u, 0u,
                        (uint32_t)sock_id, (double)fault_flags, 0.0);
        (void)sim_cl_set_sil_sens_fault(&g_cl, (int32_t)sock_id, (int32_t)fault_flags);
        return;
    }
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
    if (g_active_mode == 1 && g_cl_initialized) {
        return HARNESS_SENS_COUNT + HARNESS_ACT_COUNT;
    }
    if (!g_initialized) {
        return 0;
    }
    return (int)g_sim.sil_bench.n_parts;
}

EMSCRIPTEN_KEEPALIVE
int wasm_sil_get_default_sock_id(int sensor_idx)
{
    if (g_active_mode == 1 && g_cl_initialized) {
        return (sensor_idx >= 0 && sensor_idx <= 15) ? sensor_idx : -1;
    }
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
    wasm_pack_bm_state_f32();
}

static void record_scope_sample(void);
static void obd_ff_update(void);
EMSCRIPTEN_KEEPALIVE void wasm_cl_scope_reset(void);

static void cl_on_tick_post_step(void)
{
    const double dt_tick = (g_cl.clk.cfg.dt_ns > 0ULL)
        ? ((double)g_cl.clk.cfg.dt_ns * 1.0e-9) : 5.0e-5;
    const int n_cyl = g_cl.crank_cfg.n_cyl;
    int k;
    int any_knock = g_cl.sock_next.knock_detected ? 1 : 0;

    for (k = 0; k < n_cyl && k < KIN_MAX_CYL; ++k) {
        if (g_cl_spark_vis_s[k] > 0.0) {
            g_cl_spark_vis_s[k] -= dt_tick;
            if (g_cl_spark_vis_s[k] < 0.0) {
                g_cl_spark_vis_s[k] = 0.0;
            }
        }
        if (g_cl.sock_next.ign_out[k].spark_fired) {
            g_cl_spark_vis_s[k] = core_max(g_cl.sock_next.ign_out[k].arc_duration_s, 0.020);
        }
        if (g_cl_inj_vis_s[k] > 0.0) {
            g_cl_inj_vis_s[k] -= dt_tick;
            if (g_cl_inj_vis_s[k] < 0.0) {
                g_cl_inj_vis_s[k] = 0.0;
            }
        }
        if (g_cl.sock_next.mdot_fuel_cmd_inst_kgs[k] > 1.0e-7) {
            g_cl_inj_vis_s[k] = 0.020;
        }
        if (g_cl.comb[k].out.knock_flag) {
            any_knock = 1;
        }
    }

    if (g_cl_knock_vis_s > 0.0) {
        g_cl_knock_vis_s -= dt_tick;
        if (g_cl_knock_vis_s < 0.0) {
            g_cl_knock_vis_s = 0.0;
        }
    }
    if (any_knock) {
        g_cl_knock_vis_s = 0.060;
    }

    if ((g_cl.clk.tick % 5ULL) == 0ULL) {
        cl_pack_trace16(&g_cl, &g_trace_ring[g_trace_write_idx * WASM_TRACE_STRIDE]);
        g_trace_latest_idx = g_trace_write_idx;
        g_trace_write_idx  = (g_trace_write_idx + 1u) % WASM_TRACE_RING_CAP;
        g_cl_trace_count++;

        {
            double x_raw = compute_cl_exhaust_audio_sample();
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
    wasm_cl_scope_reset();
    reset_bridge_buffers();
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
    m8_maybe_record((uint8_t)SIM_CMD_CL_RESET, 0u, 0u, 0u, seed, 0.0, 0.0);
    g_active_mode = 1;
    sim_cl_reset(&g_cl, (uint64_t)seed);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    wasm_cl_scope_reset();
    reset_bridge_buffers();
    refresh_cl_pose_f32();
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_set_controls(int key_run, int key_crank, double pedal,
                          int ac_clutch_cmd, double dyno_torque_nm, int clutch_engaged)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_CL_CONTROLS,
                    (uint8_t)(key_run ? 1u : 0u),
                    (uint8_t)(key_crank ? 1u : 0u),
                    (uint8_t)((ac_clutch_cmd ? 1u : 0u) | ((clutch_engaged ? 1u : 0u) << 1)),
                    0u, pedal, dyno_torque_nm);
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
    capture_snap_stage();
    rc = sim_cl_step_tick(&g_cl);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    record_scope_sample();
    cl_on_tick_post_step();
    obd_ff_update();
    refresh_cl_pose_f32();
    commit_prev_from_stage();
    return rc;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_duration(double duration_s)
{
    uint64_t n_ticks, i;
    double dt_base;
    int rc = 0;

    if (!g_cl_initialized || !isfinite(duration_s) || duration_s < 0.0) {
        return (int)SIM_ERR_CONFIG;
    }
    dt_base = (double)g_cl.clk.cfg.dt_ns * 1.0e-9;
    if (dt_base <= 0.0) {
        return (int)SIM_ERR_CONFIG;
    }
    n_ticks = (uint64_t)floor(duration_s / dt_base + 0.5);
    if (n_ticks > 0ULL) {
        capture_snap_stage();
    }
    for (i = 0ULL; i < n_ticks; ++i) {
        rc = sim_cl_step_tick(&g_cl);
        if (rc != 0) {
            break;
        }
        record_scope_sample();
        cl_on_tick_post_step();
        obd_ff_update();
    }
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    refresh_cl_pose_f32();
    if (i > 0ULL) {
        commit_prev_from_stage();
    }
    return rc;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_frame(double frame_dt)
{
    int steps;
    if (!g_cl_initialized) {
        return 0;
    }
    capture_snap_stage();
    steps = sim_cl_step_host_frame(&g_cl, frame_dt);
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    if (steps > 0) {
        cl_pack_trace16(&g_cl, &g_trace_ring[g_trace_write_idx * WASM_TRACE_STRIDE]);
        g_trace_latest_idx = g_trace_write_idx;
        g_trace_write_idx  = (g_trace_write_idx + 1u) % WASM_TRACE_RING_CAP;
        g_cl_trace_count++;
        obd_ff_update();
    }
    refresh_cl_pose_f32();
    if (steps > 0) {
        commit_prev_from_stage();
    }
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
    m8_maybe_record((uint8_t)SIM_CMD_SET_ENG_FAULT, 0u, 0u, 0u,
                    (uint32_t)fault_id, value, 0.0);
    sim_cl_set_engine_fault(&g_cl, (SimClEngineFaultId)fault_id, value);
}

EMSCRIPTEN_KEEPALIVE
void wasm_set_harness_sens_fault(int pin_idx, int fault_type)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_SET_SENS_FAULT,
                    (uint8_t)pin_idx, (uint8_t)fault_type, 0u, 0u, 0.0, 0.0);
    sim_cl_set_harness_sens_fault(&g_cl, (HarnessSensPin)pin_idx, (WireFaultType)fault_type);
}

EMSCRIPTEN_KEEPALIVE
void wasm_set_harness_act_fault(int pin_idx, int fault_type)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_SET_ACT_FAULT,
                    (uint8_t)pin_idx, (uint8_t)fault_type, 0u, 0u, 0.0, 0.0);
    sim_cl_set_harness_act_fault(&g_cl, (HarnessActPin)pin_idx, (WireFaultType)fault_type);
}

EMSCRIPTEN_KEEPALIVE
void wasm_set_harness_gnd_corroded(int corroded)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_SET_GND_CORR,
                    (uint8_t)(corroded ? 1u : 0u), 0u, 0u, 0u, 0.0, 0.0);
    sim_cl_set_harness_gnd_corroded(&g_cl, (int32_t)corroded);
}

EMSCRIPTEN_KEEPALIVE
void wasm_swap_harness_sens_pins(int pin_a, int pin_b)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_SWAP_PINS,
                    (uint8_t)pin_a, (uint8_t)pin_b, 0u, 0u, 0.0, 0.0);
    sim_cl_swap_harness_sens_pins(&g_cl, (HarnessSensPin)pin_a, (HarnessSensPin)pin_b);
}

static void obd_ff_reset(void);

EMSCRIPTEN_KEEPALIVE
void wasm_clear_dtcs(void)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_CLEAR_DTCS, 0u, 0u, 0u, 0u, 0.0, 0.0);
    sim_cl_clear_dtcs(&g_cl);
    obd_ff_reset();
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
}


/* ============================================================================
 * Phase 5C Live 20 kHz 8-Channel Oscilloscope + OBD-II DTC & Freeze-Frame
 * Zero-Malloc Static Buffers | Strict C99
 * ============================================================================ */
#define WASM_SCOPE_CAP 2048u
#define WASM_SCOPE_CH  8u

static float    g_scope_ring[WASM_SCOPE_CAP * WASM_SCOPE_CH];
static uint32_t g_scope_write_idx = 0u;
static double   g_scope_acc_s     = 0.0;

typedef struct {
    int32_t valid;
    int32_t trigger_pcode;
    double  rpm;
    double  map_pa;
    double  clt_K;
    double  vbatt_V;
    double  lambda;
    double  throt_deg;
    double  time_s;
} WasmObdFreezeFrame;

static int32_t            g_obd_pcode[ECU_DTC_MAX];
static WasmObdFreezeFrame g_obd_ff;

static int32_t decode_dtc_pcode(int idx)
{
    double v_map  = g_cl.ecu_fnd.adc[ECU_ADC_MAP].v_filt_V;
    double v_tps1 = g_cl.ecu_fnd.adc[ECU_ADC_TPS1].v_filt_V;
    double v_clt  = g_cl.ecu_fnd.adc[ECU_ADC_CLT].v_filt_V;
    double v_iat  = g_cl.ecu_fnd.adc[ECU_ADC_IAT].v_filt_V;
    double v_o2   = g_cl.harness.out.v_sens_ecu_V[HPIN_O2];

    switch (idx) {
        case DTC_CKP_LOSS:       return 335;  /* P0335 */
        case DTC_MAP_RANGE:
            if (v_map < 0.25)    return 107;  /* P0107 MAP Low */
            if (v_map > 4.75)    return 108;  /* P0108 MAP High */
            return 106;                       /* P0106 MAP Range */
        case DTC_CLT_RANGE:
            return (v_clt < 0.25) ? 117 : 118;/* P0117 Low / P0118 High-Open */
        case DTC_IAT_RANGE:
            return (v_iat < 0.25) ? 112 : 113;/* P0112 Low / P0113 High-Open */
        case DTC_TPS_CORR:
            if (v_tps1 < 0.25)   return 122;  /* P0122 TPS A Low */
            if (v_tps1 > 4.75)   return 123;  /* P0123 TPS A High */
            return 2135;                      /* P2135 TPS A/B Correlation */
        case DTC_VBATT_LOW:      return 562;  /* P0562 */
        case DTC_WDT_TIMEOUT:    return 606;  /* P0606 */
        case DTC_CMP_LOSS:       return 340;  /* P0340 */
        case DTC_CAM_CRANK_CORR: return 16;   /* P0016 */
        case DTC_O2_FAULT:
            return (v_o2 < 0.25) ? 134 : 130; /* P0134 No Activity / P0130 Range */
        case DTC_RAIL_PRESS_LOW: return 87;   /* P0087 */
        case DTC_OIL_PRESS_LOW:  return 524;  /* P0524 */
        case DTC_CLT_OVERTEMP:   return 217;  /* P0217 */
        case DTC_OVERBOOST:      return 234;  /* P0234 */
        case DTC_IGN_PRIMARY:    return 351;  /* P0351 */
        case DTC_INJ_CIRCUIT:    return 201;  /* P0201 */
        case DTC_DPF_CLOGGED:    return 2002; /* P2002 */
        default:                 return 0;
    }
}

static void obd_ff_reset(void)
{
    int i;
    for (i = 0; i < ECU_DTC_MAX; ++i) {
        g_obd_pcode[i] = 0;
    }
    memset(&g_obd_ff, 0, sizeof(g_obd_ff));
}

static void obd_ff_update(void)
{
    int i;
    int any_active = 0;
    int first_confirmed = 0;

    if (!g_cl_initialized) {
        obd_ff_reset();
        return;
    }

    for (i = 1; i < ECU_DTC_MAX; ++i) {
        EcuDtcStatus st = g_cl.ecu_fnd.diag.status[i];
        if (st != DTC_ST_INACTIVE) {
            any_active = 1;
            if (g_obd_pcode[i] == 0) {
                g_obd_pcode[i] = decode_dtc_pcode(i);
            }
            if (st == DTC_ST_CONFIRMED && first_confirmed == 0) {
                first_confirmed = g_obd_pcode[i];
            }
        } else {
            g_obd_pcode[i] = 0;
        }
    }

    if (!any_active && g_cl.ecu_fnd.diag.active_count == 0 && !g_cl.ecu_fnd.diag.mil_on) {
        memset(&g_obd_ff, 0, sizeof(g_obd_ff));
        return;
    }

    if (!g_obd_ff.valid && g_cl.ecu_fnd.diag.active_count > 0) {
        SimClTelemetry snap;
        sim_cl_get_telemetry(&g_cl, &snap);
        g_obd_ff.valid         = 1;
        g_obd_ff.trigger_pcode = first_confirmed;
        g_obd_ff.rpm           = (g_cl.ecu_fnd.diag.ff_rpm > 0.0) ? g_cl.ecu_fnd.diag.ff_rpm : snap.rpm;
        g_obd_ff.vbatt_V       = (g_cl.ecu_fnd.diag.ff_vbatt_V > 0.0) ? g_cl.ecu_fnd.diag.ff_vbatt_V : snap.v_batt_V;
        g_obd_ff.map_pa        = snap.map_pa;
        g_obd_ff.clt_K         = snap.t_coolant_K;
        g_obd_ff.lambda        = snap.lambda;
        g_obd_ff.throt_deg     = snap.throt_angle_deg;
        g_obd_ff.time_s        = snap.time_s;
    }
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_scope_reset(void)
{
    uint32_t i;
    for (i = 0u; i < WASM_SCOPE_CAP * WASM_SCOPE_CH; ++i) {
        g_scope_ring[i] = 0.0f;
    }
    g_scope_write_idx = 0u;
    g_scope_acc_s     = 0.0;
    obd_ff_reset();
}

static void record_scope_sample(void)
{
    uint32_t slot = (g_scope_write_idx % WASM_SCOPE_CAP) * WASM_SCOPE_CH;
    double v_bus  = (g_cl.sock_next.v_bus_V > 1.0) ? g_cl.sock_next.v_bus_V : 12.0;

    WireFaultType f_ign = g_cl.harness.cfg.act[HPACT_IGN1].fault;
    WireFaultType f_inj = g_cl.harness.cfg.act[HPACT_INJ1].fault;

    double ign_v = (f_ign == WIRE_FAULT_SHORT_VBATT) ? v_bus
                 : ((f_ign == WIRE_FAULT_OPEN || f_ign == WIRE_FAULT_SHORT_GND) ? 0.0
                 : (g_cl.sock_next.dwell_cmd[0] ? v_bus : 0.0));
    double inj_v = (f_inj == WIRE_FAULT_SHORT_VBATT) ? v_bus
                 : ((f_inj == WIRE_FAULT_OPEN || f_inj == WIRE_FAULT_SHORT_GND) ? 0.0
                 : (g_cl.sock_next.inj_cmd[0] ? v_bus : 0.0));

    g_scope_ring[slot + 0u] = (float)g_cl.harness.out.v_sens_ecu_V[HPIN_CKP];
    g_scope_ring[slot + 1u] = (float)g_cl.harness.out.v_sens_ecu_V[HPIN_CMP];
    g_scope_ring[slot + 2u] = (float)ign_v;
    g_scope_ring[slot + 3u] = (float)inj_v;
    g_scope_ring[slot + 4u] = (float)(g_cl.comb[0].out.p_cyl_pa * 1.0e-5);
    g_scope_ring[slot + 5u] = (float)g_cl.harness.out.v_sens_ecu_V[HPIN_MAP];
    g_scope_ring[slot + 6u] = (float)g_cl.harness.out.v_sens_ecu_V[HPIN_TPS1];
    g_scope_ring[slot + 7u] = (float)g_cl.harness.out.v_sens_ecu_V[HPIN_O2];
    g_scope_write_idx += 1u;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_scope_frame(double frame_dt)
{
    int steps = 0;
    const double dt_tick = 5.0e-5;
    if (!g_cl_initialized) {
        return 0;
    }
    if (!isfinite(frame_dt) || frame_dt < 0.0) frame_dt = 0.0;
    if (frame_dt > 0.05) frame_dt = 0.05;
    g_scope_acc_s += frame_dt;

    capture_snap_stage();
    while ((g_scope_acc_s + 1.0e-12) >= dt_tick && steps < 1024) {
        if (sim_cl_step_tick(&g_cl) != 0) {
            break;
        }
        record_scope_sample();
        cl_on_tick_post_step();
        obd_ff_update();
        g_scope_acc_s -= dt_tick;
        if (g_scope_acc_s < 0.0) {
            g_scope_acc_s = 0.0;
        }
        steps++;
    }
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    refresh_cl_pose_f32();
    if (steps > 0) {
        commit_prev_from_stage();
    }
    return steps;
}

EMSCRIPTEN_KEEPALIVE const float *wasm_cl_get_scope_ptr(void)       { return g_scope_ring; }
EMSCRIPTEN_KEEPALIVE int          wasm_cl_get_scope_cap(void)       { return (int)WASM_SCOPE_CAP; }
EMSCRIPTEN_KEEPALIVE int          wasm_cl_get_scope_ch(void)        { return (int)WASM_SCOPE_CH; }
EMSCRIPTEN_KEEPALIVE uint32_t     wasm_cl_get_scope_write_idx(void) { return g_scope_write_idx; }

/* OBD-II DTC Table & Freeze-Frame Getters */
EMSCRIPTEN_KEEPALIVE int wasm_cl_get_dtc_max(void) { return (int)ECU_DTC_MAX; }

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_dtc_status(int idx)
{
    obd_ff_update();
    if (!g_cl_initialized || idx < 0 || idx >= ECU_DTC_MAX) return 0;
    return (int)g_cl.ecu_fnd.diag.status[idx];
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_dtc_debounce(int idx)
{
    if (!g_cl_initialized || idx < 0 || idx >= ECU_DTC_MAX) return 0;
    return (int)g_cl.ecu_fnd.diag.debounce[idx];
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_dtc_pcode(int idx)
{
    obd_ff_update();
    if (!g_cl_initialized || idx <= 0 || idx >= ECU_DTC_MAX) return 0;
    return (g_obd_pcode[idx] > 0) ? (int)g_obd_pcode[idx] : (int)decode_dtc_pcode(idx);
}

EMSCRIPTEN_KEEPALIVE int    wasm_cl_get_ff_valid(void)     { obd_ff_update(); return (int)g_obd_ff.valid; }
EMSCRIPTEN_KEEPALIVE int    wasm_cl_get_ff_pcode(void)     { obd_ff_update(); return (int)g_obd_ff.trigger_pcode; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ff_rpm(void)       { obd_ff_update(); return g_obd_ff.rpm; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ff_map_pa(void)    { obd_ff_update(); return g_obd_ff.map_pa; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ff_clt_k(void)     { obd_ff_update(); return g_obd_ff.clt_K; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ff_vbatt_v(void)   { obd_ff_update(); return g_obd_ff.vbatt_V; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ff_lambda(void)    { obd_ff_update(); return g_obd_ff.lambda; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ff_throt_deg(void) { obd_ff_update(); return g_obd_ff.throt_deg; }
EMSCRIPTEN_KEEPALIVE double wasm_cl_get_ff_time_s(void)    { obd_ff_update(); return g_obd_ff.time_s; }

EMSCRIPTEN_KEEPALIVE
double wasm_cl_get_extra_telem(int idx)
{
    if (!g_cl_initialized) {
        return 0.0;
    }
    switch (idx) {
        case 0:  return g_cl.pcv_ac.out.tau_ac_crank_Nm;
        case 1:  return g_cl.pcv_ac.out.p_cc_gauge_pa;
        case 2:  return g_cl.smoke.out.black_frac;
        case 3:  return g_cl.smoke.out.blue_frac;
        case 4:  return g_cl.smoke.out.white_frac;
        case 5:  return g_cl.smoke.out.dpf_load_frac;
        case 6:  return g_cl.harness.out.v_gnd_offset_V;
        case 7:  return g_cl.ecu_ctrl.out.ign_adv_deg;
        case 8:  return g_cl.ecu_ctrl.out.inj_pw_s * 1.0e3;
        case 9:  return g_cl.comb[0].out.p_cyl_pa * 1.0e-5;
        /* M10 Task 4 plume drive: collector wave + species mass flows */
        case 10: return g_cl.sock_next.exhaust_collector_wave_pa;
        case 11: return g_cl.sock_next.env_out.T_amb_K;
        case 12: return g_cl.smoke.out.mdot_soot_tailpipe_kgs;
        case 13: return g_cl.smoke.out.mdot_oil_smoke_kgs;
        case 14: return g_cl.smoke.out.mdot_white_smoke_kgs;
        case 15: return g_cl.smoke.out.dp_dpf_pa;
        default: return 0.0;
    }
}

/* Compact 3D Visual Effect Telemetry Getters & Quick Smoke Demo Helper */
EMSCRIPTEN_KEEPALIVE
double wasm_cl_get_cyl_p_bar(int k)
{
    if (!g_cl_initialized || k < 0 || k >= g_cl.crank_cfg.n_cyl || k >= KIN_MAX_CYL) {
        return 1.01325;
    }
    return g_cl.sock_next.p_cyl_pa[k] * 1.0e-5;
}

EMSCRIPTEN_KEEPALIVE
double wasm_cl_get_cyl_t_k(int k)
{
    if (!g_cl_initialized || k < 0 || k >= g_cl.crank_cfg.n_cyl || k >= KIN_MAX_CYL) {
        return CORE_T_REF;
    }
    return g_cl.sock_next.T_cyl_K[k];
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_cyl_spark(int k)
{
    if (!g_cl_initialized || k < 0 || k >= g_cl.crank_cfg.n_cyl || k >= KIN_MAX_CYL) {
        return 0;
    }
    if (g_cl.sock_next.ign_out[k].spark_fired || g_cl_spark_vis_s[k] > 0.0) {
        return 1;
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_cyl_inj(int k)
{
    if (!g_cl_initialized || k < 0 || k >= g_cl.crank_cfg.n_cyl || k >= KIN_MAX_CYL) {
        return 0;
    }
    if (g_cl.sock_next.mdot_fuel_cmd_inst_kgs[k] > 1.0e-7 || g_cl_inj_vis_s[k] > 0.0) {
        return 1;
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE
double wasm_cl_get_exh_temp_k(void)
{
    if (!g_cl_initialized) {
        return CORE_T_REF;
    }
    return g_cl.sock_next.exh_T_avg_K;
}

EMSCRIPTEN_KEEPALIVE
double wasm_cl_get_exh_mdot_kgs(void)
{
    if (!g_cl_initialized) {
        return 0.0;
    }
    return g_cl.sock_next.exh_mdot_avg_kgs;
}

EMSCRIPTEN_KEEPALIVE
double wasm_cl_get_crank_torque_nm(void)
{
    if (!g_cl_initialized) {
        return 0.0;
    }
    return g_cl.crank.tau_gas_total;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_knock_flag(void)
{
    int k;
    if (!g_cl_initialized) {
        return 0;
    }
    if (g_cl_knock_vis_s > 0.0 || g_cl.sock_next.knock_detected) {
        return 1;
    }
    for (k = 0; k < g_cl.crank_cfg.n_cyl && k < KIN_MAX_CYL; ++k) {
        if (g_cl.comb[k].out.knock_flag) {
            return 1;
        }
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_set_smoke_demo(int demo_id)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_CL_SMOKE_DEMO, (uint8_t)demo_id, 0u, 0u, 0u, 0.0, 0.0);
    sim_cl_set_smoke_demo(&g_cl, (int32_t)demo_id);
}

/* ============================================================================
 * Phase 5C 0D+1D Euler Toggle & Native Server Introspection Helpers
 * ============================================================================ */
EMSCRIPTEN_KEEPALIVE
void wasm_cl_set_1d_euler(int enable)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_CL_SET_1D_EULER,
                    (uint8_t)(enable ? 1u : 0u), 0u, 0u, 0u, 0.0, 0.0);
    sim_cl_set_1d_euler(&g_cl, (int32_t)(enable ? 1 : 0));
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_set_balancer_enabled(int enabled)
{
    if (!g_cl_initialized) {
        return;
    }
    m8_maybe_record((uint8_t)SIM_CMD_CL_SET_BALANCER,
                    (uint8_t)(enabled ? 1u : 0u), 0u, 0u, 0u, 0.0, 0.0);
    sim_cl_set_balancer_enabled(&g_cl, (int32_t)(enabled ? 1 : 0));
    wasm_pack_bm_state_f32();
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_balancer_enabled(void)
{
    if (!g_cl_initialized) {
        return 0;
    }
    return (g_cl.bal_mount_cfg.bal.enabled &&
            g_cl.bal_mount_cfg.bal.mode != BAL_MODE_NONE) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_1d_euler(void)
{
    if (!g_cl_initialized) {
        return 0;
    }
    return (int)g_cl.enable_1d_euler;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_pose_stride(void)
{
    return (int)POSE_STRIDE;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_active_mode(void)
{
    return g_active_mode;
}

EMSCRIPTEN_KEEPALIVE
uint8_t *wasm_get_profile_pod_ptr(void)
{
    return (uint8_t *)&g_profile_staging;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_profile_pod_size(void)
{
    return (int)sizeof(EngineProfilePOD);
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_profile_abi_version(void)
{
    return (int)ENGINE_PROFILE_ABI_VERSION;
}

EMSCRIPTEN_KEEPALIVE
int wasm_get_last_profile_err(void)
{
    return (int)g_last_profile_err_field;
}

EMSCRIPTEN_KEEPALIVE
int wasm_apply_profile_pod_seed(uint32_t seed)
{
    int32_t err_field = (int32_t)EP_ERR_NONE;
    int rc = sim_cl_apply_profile_ex(&g_cl, &g_profile_staging, (uint64_t)seed, &err_field);
    g_last_profile_err_field = err_field;
    if (rc != 0) {
        return rc;
    }
    g_cl_initialized = 1;
    g_active_mode    = 1;
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    wasm_cl_scope_reset();
    reset_bridge_buffers();
    refresh_cl_pose_f32();
    return 0;
}

EMSCRIPTEN_KEEPALIVE
int wasm_apply_profile_pod(void)
{
    return wasm_apply_profile_pod_seed(1u);
}

/* ============================================================================
 * Phase M8 — Multi-Rate 1D Divider, Canonical Digest, Checkpoints & Replay API
 * Zero-Malloc Static Staging Buffers | Strict C99
 * ============================================================================ */

EMSCRIPTEN_KEEPALIVE
int wasm_cl_set_1d_divider(int div_1d)
{
    if (!g_cl_initialized || div_1d <= 0) {
        return (int)SIM_ERR_CONFIG;
    }
    m8_maybe_record((uint8_t)SIM_CMD_CL_SET_1D_DIVIDER,
                    (uint8_t)(div_1d < 255 ? div_1d : 255), 0u, 0u,
                    (uint32_t)div_1d, 0.0, 0.0);
    return sim_cl_set_1d_divider(&g_cl, (uint32_t)div_1d);
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_get_1d_divider(void)
{
    if (!g_cl_initialized) {
        return 2;
    }
    return (int)sim_cl_get_1d_divider(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_ticks(uint32_t n_ticks)
{
    uint32_t i;
    int rc = 0;
    if (!g_cl_initialized) {
        return (int)SIM_ERR_CONFIG;
    }
    if (n_ticks > 0u) {
        capture_snap_stage();
    }
    for (i = 0u; i < n_ticks; ++i) {
        rc = sim_cl_step_tick(&g_cl);
        if (rc != 0) {
            break;
        }
        if (n_ticks <= 2048u || (i + 64u) >= n_ticks) {
            record_scope_sample();
            cl_on_tick_post_step();
        }
    }
    sim_cl_get_telemetry(&g_cl, &g_cl_telem);
    obd_ff_update();
    refresh_cl_pose_f32();
    if (i > 0u) {
        commit_prev_from_stage();
    }
    return rc;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_step_to_tick(uint32_t target_lo, uint32_t target_hi)
{
    uint64_t target = ((uint64_t)target_hi << 32) | (uint64_t)target_lo;
    if (!g_cl_initialized) {
        return (int)SIM_ERR_CONFIG;
    }
    if (target <= g_cl.clk.tick) {
        return 0;
    }
    while (g_cl.clk.tick < target) {
        uint64_t rem = target - g_cl.clk.tick;
        uint32_t chunk = (rem > 1000000ULL) ? 1000000u : (uint32_t)rem;
        int rc = wasm_cl_step_ticks(chunk);
        if (rc != 0) {
            return rc;
        }
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_compute_digest(void)
{
    memset(&g_m8_digest, 0, sizeof(g_m8_digest));
    if (g_cl_initialized) {
        sim_cl_compute_digest(&g_cl, &g_m8_digest);
    }
    sim_cl_digest_to_hex(&g_m8_digest, g_m8_digest_hex);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_get_digest_fnv_lo(void)
{
    return (uint32_t)(g_m8_digest.fnv64 & 0xFFFFFFFFULL);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_get_digest_fnv_hi(void)
{
    return (uint32_t)((g_m8_digest.fnv64 >> 32) & 0xFFFFFFFFULL);
}

EMSCRIPTEN_KEEPALIVE
const uint8_t *wasm_cl_get_digest_ptr(void)
{
    return (const uint8_t *)&g_m8_digest;
}

EMSCRIPTEN_KEEPALIVE
const char *wasm_cl_get_digest_hex_ptr(void)
{
    return g_m8_digest_hex;
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_ckpt_set_interval(uint32_t interval_ticks)
{
    if (!g_cl_initialized) {
        g_cl.checkpoints.interval_ticks = interval_ticks;
        return;
    }
    sim_cl_ckpt_set_interval(&g_cl, interval_ticks);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_ckpt_get_interval(void)
{
    return sim_cl_ckpt_get_interval(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_ckpt_capture_now(void)
{
    if (!g_cl_initialized) {
        return;
    }
    sim_cl_ckpt_capture_now(&g_cl, &g_m8_digest);
    sim_cl_digest_to_hex(&g_m8_digest, g_m8_digest_hex);
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_ckpt_clear(void)
{
    sim_cl_ckpt_clear(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_ckpt_count(void)
{
    return sim_cl_ckpt_count(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_ckpt_drain_copy(void)
{
    return sim_cl_ckpt_copy_fifo(&g_cl, g_m8_ckpt_drain, SIM_CHECKPOINT_CAP);
}

EMSCRIPTEN_KEEPALIVE
const uint8_t *wasm_cl_ckpt_drain_ptr(void)
{
    return (const uint8_t *)g_m8_ckpt_drain;
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_cmd_log_set_active(int active)
{
    sim_cl_cmd_log_set_active(&g_cl, active ? 1 : 0);
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_cmd_log_is_active(void)
{
    return (int)sim_cl_cmd_log_is_active(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_cmd_log_clear(void)
{
    sim_cl_cmd_log_clear(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_cmd_log_count(void)
{
    return sim_cl_cmd_log_count(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_cmd_log_drain_copy(void)
{
    return sim_cl_cmd_log_copy_fifo(&g_cl, g_m8_rec_drain, SIM_CMD_LOG_CAP);
}

EMSCRIPTEN_KEEPALIVE
const uint8_t *wasm_cl_cmd_log_drain_ptr(void)
{
    return (const uint8_t *)g_m8_rec_drain;
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_replay_clear(void)
{
    sim_cl_replay_clear(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
uint8_t *wasm_cl_replay_stage_ptr(void)
{
    return (uint8_t *)g_m8_replay_stage;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_replay_stage_cap(void)
{
    return (int)SIM_REPLAY_CMD_CAP;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_replay_commit_stage(uint32_t count)
{
    if (count > SIM_REPLAY_CMD_CAP) {
        return (int)SIM_ERR_CONFIG;
    }
    return sim_cl_replay_load(&g_cl, g_m8_replay_stage, count);
}

EMSCRIPTEN_KEEPALIVE
uint8_t *wasm_cl_cmd24_stage_ptr(void)
{
    return g_m8_cmd24_staging;
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_replay_append_staged(uint32_t tick_lo, uint32_t tick_hi)
{
    uint64_t tick = ((uint64_t)tick_hi << 32) | (uint64_t)tick_lo;
    return sim_cl_replay_append(&g_cl, tick, g_m8_cmd24_staging);
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_apply_cmd24_staged(int record_if_active)
{
    int rc;
    if (!g_cl_initialized) {
        return (int)SIM_ERR_CONFIG;
    }
    g_in_cmd_dispatch = 1;
    rc = sim_cl_apply_cmd24(&g_cl, g_m8_cmd24_staging, record_if_active ? 1 : 0);
    g_in_cmd_dispatch = 0;
    if (rc == 0) {
        sim_cl_get_telemetry(&g_cl, &g_cl_telem);
        refresh_cl_pose_f32();
    }
    return rc;
}

EMSCRIPTEN_KEEPALIVE
void wasm_cl_replay_set_armed(int armed)
{
    sim_cl_replay_set_armed(&g_cl, armed ? 1 : 0);
}

EMSCRIPTEN_KEEPALIVE
int wasm_cl_replay_is_armed(void)
{
    return (int)sim_cl_replay_is_armed(&g_cl);
}

EMSCRIPTEN_KEEPALIVE
uint32_t wasm_cl_replay_applied_count(void)
{
    return (uint32_t)g_cl.replay_queue.applied;
}
