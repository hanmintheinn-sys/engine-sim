#include "sensor/sensor_core.h"
#include "sim_orchestrator.h"
#include <string.h>

static void copy_params_or_defaults(PartInstance *self,
                                    const double *cfg_params,
                                    const double *defaults,
                                    int n_params)
{
    const double *src = cfg_params ? cfg_params : defaults;
    int i;
    for (i = 0; i < n_params && i < SIL_PART_MAX_PARAMS; ++i) {
        self->params[i] = src[i];
    }
}

static int valid_io_sockets(const PartInstance *self, const PhysSocket *sockets)
{
    int32_t in_id, out_id;
    if (!self || !sockets) {
        return 0;
    }
    in_id  = self->in_sock[0];
    out_id = self->out_sock[0];
    if (in_id < 0 || in_id >= SIL_MAX_SOCKETS || out_id < 0 || out_id >= SIL_MAX_SOCKETS) {
        return 0;
    }
    return 1;
}

static double step_first_order_lag(PartInstance *self, double x_in, double tau_s, double dt)
{
    double x_safe = isfinite(x_in) ? x_in : 0.0;
    if (self->state[1] < 0.5) {
        self->state[0] = x_safe;
        self->state[1] = 1.0;
    } else if (dt > 0.0 && tau_s > 1.0e-12) {
        double alpha = 1.0 - exp(-dt / tau_s);
        self->state[0] += alpha * (x_safe - self->state[0]);
    } else {
        self->state[0] = x_safe;
    }
    return self->state[0];
}

/* ============================================================================
 * 1. "sensor.ckp_vr" (in: SOCK_MECH_ROT, out: SOCK_ELEC_SIG)
 * params: [n_teeth, n_missing, air_gap_mm, k_flux, R_coil_ohm, L_coil_h, v_clamp]
 * ============================================================================ */

static void ckp_vr_init(PartInstance *self, const double *cfg_params)
{
    static const double defaults[7] = {
        60.0, 2.0, 0.8, 0.10, 850.0, 0.025, 24.0
    };
    copy_params_or_defaults(self, cfg_params, defaults, 7);
}

static void ckp_vr_step(PartInstance *self, PhysSocket *sockets, double dt)
{
    const PhysSocket *in_s;
    PhysSocket *out_s;
    double omega, theta, n_teeth, n_missing, air_gap_mm, k_flux, R_coil, L_coil, v_clamp;
    double tau, th_rev, tooth_pos, n_phys, gap_atten, v_amp_raw, v_emf, v_out;
    double w_tooth, coil_gain, v_pk_target;
    int in_gap;

    if (!valid_io_sockets(self, sockets)) {
        return;
    }
    in_s  = &sockets[self->in_sock[0]];
    out_s = &sockets[self->out_sock[0]];

    omega = isfinite(in_s->effort) ? in_s->effort : 0.0;
    theta = isfinite(in_s->aux0) ? in_s->aux0 : 0.0;

    n_teeth    = core_max(floor(self->params[0] + 0.5), 1.0);
    n_missing  = core_clamp(floor(self->params[1] + 0.5), 0.0, n_teeth - 1.0);
    air_gap_mm = core_max(self->params[2], 0.0);
    k_flux     = self->params[3];
    R_coil     = core_max(self->params[4], 1.0);
    L_coil     = core_max(self->params[5], 0.0);
    v_clamp    = core_max(fabs(self->params[6]), 0.1);
    tau        = L_coil / R_coil;

    th_rev = fmod(theta, CORE_TWO_PI);
    if (th_rev < 0.0) {
        th_rev += CORE_TWO_PI;
    }
    tooth_pos = th_rev * (n_teeth / CORE_TWO_PI);
    n_phys    = n_teeth - n_missing;
    in_gap    = (n_missing > 0.0 && tooth_pos >= n_phys) ? 1 : 0;

    gap_atten = exp(-air_gap_mm / 1.2);
    v_amp_raw = fabs(omega) * k_flux * gap_atten;
    if (in_gap) {
        v_emf = 0.0;
    } else {
        double sign_w = (omega >= 0.0) ? 1.0 : -1.0;
        v_emf = sign_w * v_amp_raw * sin(CORE_TWO_PI * tooth_pos);
    }

    if (dt > 0.0 && tau > 1.0e-12) {
        double alpha = 1.0 - exp(-dt / tau);
        self->state[0] += alpha * (v_emf - self->state[0]);
    } else {
        self->state[0] = v_emf;
    }
    v_out = core_clamp(self->state[0], -v_clamp, v_clamp);

    w_tooth     = fabs(omega) * n_teeth;
    coil_gain   = 1.0 / sqrt(1.0 + (w_tooth * tau) * (w_tooth * tau));
    v_pk_target = core_clamp(v_amp_raw * coil_gain, 0.0, v_clamp);

    if (self->state[2] < 0.5) {
        self->state[1] = v_pk_target;
        self->state[2] = 1.0;
    } else if (dt > 0.0) {
        double alpha_env = 1.0 - exp(-dt / 0.005);
        self->state[1] += alpha_env * (v_pk_target - self->state[1]);
    } else {
        self->state[1] = v_pk_target;
    }

    out_s->effort = v_out;
    out_s->flow   = 0.0;
    out_s->aux0   = R_coil;
    out_s->aux1   = self->state[1];
    sil_bus_apply_elec_fault(out_s, 12.6);
}

/* ============================================================================
 * 2. "sensor.cmp_hall" (in: SOCK_MECH_ROT, out: SOCK_ELEC_SIG)
 * params: [v_pullup, v_low, tooth_start_deg, tooth_width_deg, R_pullup]
 * ============================================================================ */

static void cmp_hall_init(PartInstance *self, const double *cfg_params)
{
    static const double defaults[5] = {
        5.0, 0.1, 85.0, 30.0, 1000.0
    };
    copy_params_or_defaults(self, cfg_params, defaults, 5);
}

static void cmp_hall_step(PartInstance *self, PhysSocket *sockets, double dt)
{
    const PhysSocket *in_s;
    PhysSocket *out_s;
    double theta, v_pullup, v_low, tooth_start, tooth_width, R_pullup;
    double cam_deg, start_deg, rel_deg, v_out;
    int high;
    (void)dt;

    if (!valid_io_sockets(self, sockets)) {
        return;
    }
    in_s  = &sockets[self->in_sock[0]];
    out_s = &sockets[self->out_sock[0]];

    theta       = isfinite(in_s->aux0) ? in_s->aux0 : 0.0;
    v_pullup    = self->params[0];
    v_low       = self->params[1];
    tooth_start = self->params[2];
    tooth_width = core_clamp(self->params[3], 0.0, 360.0);
    R_pullup    = core_max(self->params[4], 1.0);

    cam_deg = fmod((0.5 * theta) * (180.0 / CORE_PI), 360.0);
    if (cam_deg < 0.0) {
        cam_deg += 360.0;
    }
    start_deg = fmod(tooth_start, 360.0);
    if (start_deg < 0.0) {
        start_deg += 360.0;
    }
    rel_deg = cam_deg - start_deg;
    if (rel_deg < 0.0) {
        rel_deg += 360.0;
    }
    high  = (rel_deg < tooth_width) ? 1 : 0;
    v_out = high ? v_pullup : v_low;

    out_s->effort = v_out;
    out_s->flow   = 0.0;
    out_s->aux0   = R_pullup;
    out_s->aux1   = v_out;
    sil_bus_apply_elec_fault(out_s, 12.6);
}

/* ============================================================================
 * 3 & 5. Linear Pressure Piezo Sensors ("sensor.map_piezo", "sensor.rail_piezo")
 * params: [p_min_pa, p_max_pa, v_min, v_max, tau_s]
 * ============================================================================ */

static void map_piezo_init(PartInstance *self, const double *cfg_params)
{
    static const double defaults[5] = {
        10000.0, 300000.0, 0.5, 4.5, 0.004
    };
    copy_params_or_defaults(self, cfg_params, defaults, 5);
}

static void rail_piezo_init(PartInstance *self, const double *cfg_params)
{
    static const double defaults[5] = {
        0.0, 2500.0e5, 0.5, 4.5, 0.003
    };
    copy_params_or_defaults(self, cfg_params, defaults, 5);
}

static void pressure_piezo_step(PartInstance *self, PhysSocket *sockets, double dt)
{
    const PhysSocket *in_s;
    PhysSocket *out_s;
    double p_min, p_max, v_min, v_max, tau_s, p_filt, span, frac, v_out;

    if (!valid_io_sockets(self, sockets)) {
        return;
    }
    in_s  = &sockets[self->in_sock[0]];
    out_s = &sockets[self->out_sock[0]];

    p_min = self->params[0];
    p_max = self->params[1];
    v_min = self->params[2];
    v_max = self->params[3];
    tau_s = self->params[4];

    p_filt = step_first_order_lag(self, in_s->effort, tau_s, dt);
    span   = p_max - p_min;
    frac   = (fabs(span) > 1.0e-12) ? ((p_filt - p_min) / span) : 0.0;
    v_out  = core_clamp(v_min + frac * (v_max - v_min), 0.1, 4.9);

    out_s->effort = v_out;
    out_s->flow   = 0.0;
    out_s->aux0   = 100.0;
    out_s->aux1   = v_out;
    sil_bus_apply_elec_fault(out_s, 12.6);
}

/* ============================================================================
 * 4. "sensor.ntc_temp" (in: SOCK_THERMAL, out: SOCK_ELEC_SIG)
 * params: [R25_ohm, beta_k, R_pullup_ohm, v_ref, tau_s]
 * ============================================================================ */

static void ntc_temp_init(PartInstance *self, const double *cfg_params)
{
    static const double defaults[5] = {
        2500.0, 3435.0, 2490.0, 5.0, 2.0
    };
    copy_params_or_defaults(self, cfg_params, defaults, 5);
}

static void ntc_temp_step(PartInstance *self, PhysSocket *sockets, double dt)
{
    const PhysSocket *in_s;
    PhysSocket *out_s;
    double R25, beta, R_pullup, v_ref, tau_s, T_filt, T_safe, R_T, denom, v_out;

    if (!valid_io_sockets(self, sockets)) {
        return;
    }
    in_s  = &sockets[self->in_sock[0]];
    out_s = &sockets[self->out_sock[0]];

    R25      = core_max(self->params[0], 1.0);
    beta     = self->params[1];
    R_pullup = core_max(self->params[2], 1.0);
    v_ref    = self->params[3];
    tau_s    = self->params[4];

    T_filt = step_first_order_lag(self, in_s->effort, tau_s, dt);
    T_safe = core_max(T_filt, 100.0);
    R_T    = R25 * exp(beta * (1.0 / T_safe - 1.0 / 298.15));
    denom  = core_max(R_pullup + R_T, 1.0e-12);
    v_out  = v_ref * (R_T / denom);

    out_s->effort = v_out;
    out_s->flow   = 0.0;
    out_s->aux0   = (R_pullup * R_T) / denom;
    out_s->aux1   = v_out;
    sil_bus_apply_elec_fault(out_s, 12.6);
}

/* ============================================================================
 * 6. "sensor.o2_wideband" (in: SOCK_FLUID_GAS, out: SOCK_ELEC_SIG)
 * params: [tau_s, v_stoich, gain_v_per_lambda, v_min, v_max]
 * ============================================================================ */

static void o2_wideband_init(PartInstance *self, const double *cfg_params)
{
    static const double defaults[5] = {
        0.060, 2.5, 2.0, 0.5, 4.5
    };
    copy_params_or_defaults(self, cfg_params, defaults, 5);
}

static void o2_wideband_step(PartInstance *self, PhysSocket *sockets, double dt)
{
    const PhysSocket *in_s;
    PhysSocket *out_s;
    double tau_s, v_stoich, gain, v_min, v_max, lam_in, lam_filt, v_lo, v_hi, v_out;

    if (!valid_io_sockets(self, sockets)) {
        return;
    }
    in_s  = &sockets[self->in_sock[0]];
    out_s = &sockets[self->out_sock[0]];

    tau_s    = self->params[0];
    v_stoich = self->params[1];
    gain     = self->params[2];
    v_min    = self->params[3];
    v_max    = self->params[4];

    lam_in   = isfinite(in_s->aux1) ? core_clamp(in_s->aux1, 0.2, 5.0) : 1.0;
    lam_filt = step_first_order_lag(self, lam_in, tau_s, dt);

    v_lo  = core_min(v_min, v_max);
    v_hi  = core_max(v_min, v_max);
    v_out = core_clamp(v_stoich + gain * (lam_filt - 1.0), v_lo, v_hi);

    out_s->effort = v_out;
    out_s->flow   = 0.0;
    out_s->aux0   = 100.0;
    out_s->aux1   = v_out;
    sil_bus_apply_elec_fault(out_s, 12.6);
}

/* ============================================================================
 * VTable Registry Definitions & Registration
 * ============================================================================ */

static const PartVTable VT_CKP_VR = {
    "sensor.ckp_vr", SIL_BRANCH_SENSOR, ckp_vr_init, ckp_vr_step
};
static const PartVTable VT_CMP_HALL = {
    "sensor.cmp_hall", SIL_BRANCH_SENSOR, cmp_hall_init, cmp_hall_step
};
static const PartVTable VT_MAP_PIEZO = {
    "sensor.map_piezo", SIL_BRANCH_SENSOR, map_piezo_init, pressure_piezo_step
};
static const PartVTable VT_NTC_TEMP = {
    "sensor.ntc_temp", SIL_BRANCH_SENSOR, ntc_temp_init, ntc_temp_step
};
static const PartVTable VT_RAIL_PIEZO = {
    "sensor.rail_piezo", SIL_BRANCH_SENSOR, rail_piezo_init, pressure_piezo_step
};
static const PartVTable VT_O2_WIDEBAND = {
    "sensor.o2_wideband", SIL_BRANCH_SENSOR, o2_wideband_init, o2_wideband_step
};

void sensor_core_register_all(SilBench *bench)
{
    if (!bench) {
        return;
    }
    (void)sil_reg_register_type(bench, &VT_CKP_VR);
    (void)sil_reg_register_type(bench, &VT_CMP_HALL);
    (void)sil_reg_register_type(bench, &VT_MAP_PIEZO);
    (void)sil_reg_register_type(bench, &VT_NTC_TEMP);
    (void)sil_reg_register_type(bench, &VT_RAIL_PIEZO);
    (void)sil_reg_register_type(bench, &VT_O2_WIDEBAND);
}

/* ============================================================================
 * Orchestrator Default OEM Harness Integration (Strong Hook Overrides)
 * ============================================================================ */

void sil_orchestrator_wire_default(SimState *sim);
void sil_orchestrator_step(SimState *sim, double dt_fixed);

static double compute_exhaust_lambda(const SimState *sim)
{
    int k, count = 0;
    double phi_sum = 0.0;

    if (sim->physics_mode == (int)SIM_PHYS_COUPLED_0D_1D) {
        for (k = 0; k < sim->crank_cfg.n_cyl; ++k) {
            if (sim->cyl[k].comb.enable && sim->cyl[k].comb.phi_used > 1.0e-3) {
                phi_sum += sim->cyl[k].comb.phi_used;
                count++;
            }
        }
        if (count > 0) {
            double phi_avg = phi_sum / (double)count;
            return core_clamp(1.0 / core_max(phi_avg, 1.0e-4), 0.4, 2.5);
        }
    }

    if (sim->ecu.enabled &&
        !(sim->flags & SIM_WARN_FUEL_CUT) &&
        sim->ecu.fuel_cmd.m_fuel_kg > 1.0e-9 &&
        sim->ecu.fuel_cmd.m_air_kg > 1.0e-9 &&
        sim->afr_st > 0.0) {
        double phi_est = (sim->ecu.fuel_cmd.m_fuel_kg * sim->afr_st) / sim->ecu.fuel_cmd.m_air_kg;
        return core_clamp(1.0 / core_max(phi_est, 1.0e-4), 0.4, 2.5);
    }

    return 2.0;
}

static void push_sim_inputs_to_bus(SimState *sim)
{
    PhysSocket *socks = sim->sil_bench.bus.sockets;
    int32_t n_socks = sim->sil_bench.bus.n_sockets;
    double p_rail_live;

    if (sim->sock_crank >= 0 && sim->sock_crank < n_socks) {
        socks[sim->sock_crank].effort = sim->crank.omega;
        socks[sim->sock_crank].flow   = sim->crank.tau_gas_total;
        socks[sim->sock_crank].aux0   = sim->crank.theta;
        socks[sim->sock_crank].aux1   = 0.0;
    }

    if (sim->sock_intake >= 0 && sim->sock_intake < n_socks) {
        socks[sim->sock_intake].effort = sim->p_man;
        socks[sim->sock_intake].flow   = sim->turbo.mdot_c;
        socks[sim->sock_intake].aux0   = sim->T_man;
        socks[sim->sock_intake].aux1   = 1.0;
    }

    if (sim->sock_coolant >= 0 && sim->sock_coolant < n_socks) {
        socks[sim->sock_coolant].effort = sim->clt_true;
        socks[sim->sock_coolant].flow   = 0.0;
    }

    if (sim->sock_rail >= 0 && sim->sock_rail < n_socks) {
        if (sim->ecu.fuel_cmd.p_inj_pa > 0.0) {
            p_rail_live = sim->ecu.fuel_cmd.p_inj_pa;
        } else if (core_ecu_is_ci_mode(sim->ecu.cfg.fuel_mode)) {
            p_rail_live = sim->ecu.p_rail;
        } else {
            p_rail_live = sim->ecu.cfg.fuel_sys.p_inj_min_pa;
        }
        socks[sim->sock_rail].effort = p_rail_live;
        socks[sim->sock_rail].flow   = 0.0;
        socks[sim->sock_rail].aux0   = CORE_T_REF;
        socks[sim->sock_rail].aux1   = 0.0;
    }

    if (sim->sock_exhaust >= 0 && sim->sock_exhaust < n_socks) {
        socks[sim->sock_exhaust].effort = sim->p_exh;
        socks[sim->sock_exhaust].flow   = sim->turbo.mdot_exh;
        socks[sim->sock_exhaust].aux0   = sim->T_exh;
        socks[sim->sock_exhaust].aux1   = compute_exhaust_lambda(sim);
    }
}

void sil_orchestrator_wire_default(SimState *sim)
{
    double ckp_cfg[7];

    if (!sim) {
        return;
    }
    sil_bench_init(&sim->sil_bench);
    sensor_core_register_all(&sim->sil_bench);

    sim->sock_crank   = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_MECH_ROT);
    sim->sock_intake  = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_FLUID_GAS);
    sim->sock_coolant = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_THERMAL);
    sim->sock_rail    = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_FLUID_GAS);
    sim->sock_exhaust = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_FLUID_GAS);

    sim->sock_ckp_v   = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_ELEC_SIG);
    sim->sock_cmp_v   = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_ELEC_SIG);
    sim->sock_map_v   = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_ELEC_SIG);
    sim->sock_clt_v   = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_ELEC_SIG);
    sim->sock_rail_v  = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_ELEC_SIG);
    sim->sock_o2_v    = sil_bus_alloc_socket(&sim->sil_bench.bus, SOCK_ELEC_SIG);

    ckp_cfg[0] = (sim->ecu.cfg.trig_cfg.n_teeth > 0) ? (double)sim->ecu.cfg.trig_cfg.n_teeth : 60.0;
    ckp_cfg[1] = (sim->ecu.cfg.trig_cfg.n_missing >= 0) ? (double)sim->ecu.cfg.trig_cfg.n_missing : 2.0;
    ckp_cfg[2] = 0.8;
    ckp_cfg[3] = 0.10;
    ckp_cfg[4] = 850.0;
    ckp_cfg[5] = 0.025;
    ckp_cfg[6] = 24.0;

    (void)sil_reg_add_part(&sim->sil_bench, "sensor.ckp_vr",
                           &sim->sock_crank, 1, &sim->sock_ckp_v, 1, ckp_cfg);
    (void)sil_reg_add_part(&sim->sil_bench, "sensor.cmp_hall",
                           &sim->sock_crank, 1, &sim->sock_cmp_v, 1, NULL);
    (void)sil_reg_add_part(&sim->sil_bench, "sensor.map_piezo",
                           &sim->sock_intake, 1, &sim->sock_map_v, 1, NULL);
    (void)sil_reg_add_part(&sim->sil_bench, "sensor.ntc_temp",
                           &sim->sock_coolant, 1, &sim->sock_clt_v, 1, NULL);
    (void)sil_reg_add_part(&sim->sil_bench, "sensor.rail_piezo",
                           &sim->sock_rail, 1, &sim->sock_rail_v, 1, NULL);
    (void)sil_reg_add_part(&sim->sil_bench, "sensor.o2_wideband",
                           &sim->sock_exhaust, 1, &sim->sock_o2_v, 1, NULL);

    push_sim_inputs_to_bus(sim);
    sil_bench_step(&sim->sil_bench, 0.0);
}

void sil_orchestrator_step(SimState *sim, double dt_fixed)
{
    if (!sim) {
        return;
    }
    push_sim_inputs_to_bus(sim);
    sil_bench_step(&sim->sil_bench, dt_fixed);
}
