#include "sim_orchestrator.h"
#include <string.h>

/* Weak hooks overridden strongly by src/sensor/sensor_core.c when linked,
 * allowing standalone coreObjs probes (e.g. test_wasm_determinism.mjs) to link cleanly. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak)) void sil_orchestrator_wire_default(SimState *sim)
{
    (void)sim;
}

__attribute__((weak)) void sil_orchestrator_step(SimState *sim, double dt_fixed)
{
    (void)sim;
    (void)dt_fixed;
}
#endif

static void cl_reset_m8_rings_post_zero(SimClosedLoop *cl)
{
    if (!cl || cl->replay_queue.injecting) {
        return;
    }
    if (cl->checkpoints.interval_ticks == 0u) {
        memset(&cl->checkpoints, 0, sizeof(cl->checkpoints));
    } else {
        uint32_t saved_iv = cl->checkpoints.interval_ticks;
        memset(&cl->checkpoints, 0, sizeof(cl->checkpoints));
        cl->checkpoints.interval_ticks = saved_iv;
    }
    if (!cl->cmd_log.active) {
        memset(&cl->cmd_log, 0, sizeof(cl->cmd_log));
    }
    if (cl->replay_queue.armed) {
        cl->replay_queue.cursor  = 0u;
        cl->replay_queue.applied = 0ULL;
    } else {
        memset(&cl->replay_queue, 0, sizeof(cl->replay_queue));
    }
}

typedef struct {
    const SimState *sim;
} CoupledPressureCtx;

typedef struct {
    const double *p_start;
    const double *p_end;
    double        t_start;
    double        dt_fixed;
} RealCylPressureCtx;

static double real_cyl_pressure(int cyl_idx,
                                double theta_master,
                                double theta_cyc,
                                double t_eval,
                                void *user_ctx)
{
    const RealCylPressureCtx *ctx = (const RealCylPressureCtx *)user_ctx;
    double frac = (ctx->dt_fixed > 0.0)
        ? core_clamp((t_eval - ctx->t_start) / ctx->dt_fixed, 0.0, 1.0)
        : 1.0;
    double p_val = ctx->p_start[cyl_idx] + frac * (ctx->p_end[cyl_idx] - ctx->p_start[cyl_idx]);
    (void)theta_master;
    (void)theta_cyc;
    return core_max(p_val, CORE_P_MIN);
}

static double cyl0d_theta_from_crank(double theta_master, double fire_offset)
{
    double th_cyc = fmod(theta_master - fire_offset, CORE_FOUR_PI);
    if (th_cyc < 0.0) {
        th_cyc += CORE_FOUR_PI;
    }
    return (th_cyc < CORE_TWO_PI) ? th_cyc : (th_cyc - CORE_FOUR_PI);
}

static void init_runner_pipe(Pipe1D *p, double L, double D, int n_cells,
                             double p_init, double T_init,
                             double gamma, double R_gas)
{
    core_pipe1d_init_runner(p, L, D, n_cells, p_init, T_init, 0.0, gamma, R_gas);
}

static void sync_cyl_multi_wiebe_mode(SimState *sim, int is_coupled)
{
    int k;
    EcuFuelMode mode = sim->ecu.cfg.fuel_mode;
    const FuelSysParams *fs = &sim->ecu.cfg.fuel_sys;
    int use_mw = (is_coupled || (mode != ECU_MODE_SI_PFI && mode != ECU_MODE_CRDI_DIESEL)) ? 1 : 0;

    for (k = 0; k < sim->crank_cfg.n_cyl; ++k) {
        FuelDeliveryCmd cmd;
        sim->cyl[k].use_multi_wiebe = use_mw;
        memset(&cmd, 0, sizeof(cmd));
        cmd.p_inj_pa     = fs->p_inj_min_pa;
        cmd.pilot_active = fs->has_pilot ? 1 : 0;
        core_comb_build_multi_wiebe(&sim->cyl[k].multi_wiebe, &cmd, fs, 90.0, 1.0e-3);
    }
}

static void init_coupled_0d_1d(SimState *sim)
{
    int k, n_cyl = sim->crank_cfg.n_cyl;
    int is_diesel = core_ecu_is_ci_mode(sim->ecu.cfg.fuel_mode);
    double p_in0 = core_clamp(sim->p_man, 18000.0, 350000.0);
    double T_in0 = core_clamp(sim->T_man, CORE_T_MIN, 600.0);
    double p_ex0 = core_clamp(sim->p_exh, 80000.0, 450000.0);
    double T_ex0 = core_clamp(sim->T_exh, CORE_T_MIN, 1600.0);
    double rpm_cur = core_max(sim->crank.omega * (30.0 / CORE_PI), 1.0);

    if (n_cyl < 1 || 2 * n_cyl > PIPE_MAX_PIPES) {
        sim->physics_mode = (int)SIM_PHYS_FAST_MVEM;
        sim->n_pipes = 0;
        sim->flags |= SIM_ERR_CONFIG;
        return;
    }

    sim->n_pipes = 2 * n_cyl;
    sim->n_plenums = 2;

    core_junction_init(&sim->plenums[0], 0.0035, p_in0, T_in0, CORE_GAMMA_AIR, CORE_R_AIR);
    core_junction_init(&sim->plenums[1], 0.0020, p_ex0, T_ex0, 1.335, 287.0);
    sim->plenums[0].n_branches = n_cyl;
    sim->plenums[1].n_branches = n_cyl;

    for (k = 0; k < n_cyl; ++k) {
        Pipe1D *pin = &sim->pipes[2 * k + 0];
        Pipe1D *pex = &sim->pipes[2 * k + 1];
        double th_0d = cyl0d_theta_from_crank(sim->crank.theta, sim->crank_cfg.fire_offset[k]);
        double p0_cyl = p_in0, T0_cyl = T_in0;
        double cp_in, cp_ex;

        sim->plenums[0].branch_pipe[k] = 2 * k + 0;
        sim->plenums[0].branch_sign[k] = -1;
        sim->plenums[1].branch_pipe[k] = 2 * k + 1;
        sim->plenums[1].branch_sign[k] = +1;

        init_runner_pipe(pin, 0.35, 0.044, 6, p_in0, T_in0, CORE_GAMMA_AIR, CORE_R_AIR);
        pin->T_wall = 330.0;
        pin->enable_friction = 1;
        pin->enable_wall_ht = 0;
        cp_in = pin->gamma * pin->R_gas / (pin->gamma - 1.0);
        pin->bc_lo.type = BC_RESERVOIR;
        pin->bc_lo.dir = +1;
        pin->bc_lo.reflective = 1;
        pin->bc_lo.p0 = sim->plenums[0].p;
        pin->bc_lo.T0 = sim->plenums[0].T;
        pin->bc_hi.type = BC_VALVE;
        pin->bc_hi.dir = -1;
        pin->bc_hi.valve_mdot = 0.0;
        pin->bc_hi.valve_h0 = cp_in * T_in0;

        init_runner_pipe(pex, 0.45, 0.040, 6, p_ex0, T_ex0, 1.335, 287.0);
        pex->T_wall = 600.0;
        pex->enable_friction = 1;
        pex->enable_wall_ht = 1;
        cp_ex = pex->gamma * pex->R_gas / (pex->gamma - 1.0);
        pex->bc_lo.type = BC_VALVE;
        pex->bc_lo.dir = +1;
        pex->bc_lo.valve_mdot = 0.0;
        pex->bc_lo.valve_h0 = cp_ex * T_ex0;
        pex->bc_hi.type = BC_OUTLET;
        pex->bc_hi.dir = -1;
        pex->bc_hi.p_amb = sim->plenums[1].p;
        pex->bc_hi.T_amb = sim->plenums[1].T;

        core_cyl0d_init(&sim->cyl[k], sim->crank_cfg.B, sim->crank_cfg.S,
                        sim->crank_cfg.l, sim->crank_cfg.cr, is_diesel, rpm_cur);
        sim->cyl[k].comb.phi_smoke = sim->ecu.cfg.fuel_sys.phi_smoke;
        sim->cyl[k].n_v_in = 2;
        sim->cyl[k].n_v_ex = 2;
        sim->cyl[k].D_v_in = 0.030;
        sim->cyl[k].D_v_ex = 0.027;
        sim->cyl[k].valve_auto_lift = 0;
        sim->cyl[k].th_ivo = sim->vt_params.theta_ivo - CORE_FOUR_PI;
        sim->cyl[k].th_ivc = sim->cyl[k].th_ivo + sim->vt_params.dur_in;
        sim->cyl[k].th_evo = sim->vt_params.theta_evo;
        sim->cyl[k].th_evc = sim->cyl[k].th_evo + sim->vt_params.dur_ex;
        sim->cyl[k].th_ivc_latch = sim->cyl[k].th_ivc;
        sim->cyl[k].p_i = p_in0;
        sim->cyl[k].T_i = T_in0;
        sim->cyl[k].p_e = p_ex0;
        sim->cyl[k].T_e = T_ex0;
        sim->cyl[k].comb.enable = 0;
        sim->cyl[k].comb.m_f = 0.0;
        sim->cyl[k].comb.phi_req = 0.0;
        sim->cyl[k].comb.phi_used = 0.0;
        sim->cyl[k].y_f_u = 0.0;
        core_thermo_frozen_products((FuelKind)sim->cyl[k].comb.fuel, 0.0, sim->cyl[k].Y_b);
        sim->cyl[k].R_u_mix = core_thermo_R_charge(sim->cyl[k].Y_u,
                                                   (FuelKind)sim->cyl[k].comb.fuel, 0.0);
        sim->cyl[k].R_b_mix = core_thermo_R(sim->cyl[k].Y_b);
        sim->cyl[k].x_r = 0.0;
        sim->cyl_m_res_burned[k] = 0.0;

        if (sim->crank.omega >= 10.0 &&
            th_0d >= sim->cyl[k].th_ivc_latch && th_0d < sim->cyl[k].th_evo) {
            double V_ivc = 0.0, V_cur = 0.0, ratio;
            core_cyl0d_kinematics(&sim->cyl[k], sim->cyl[k].th_ivc, &V_ivc, NULL, NULL);
            core_cyl0d_kinematics(&sim->cyl[k], th_0d, &V_cur, NULL, NULL);
            ratio = core_clamp(V_ivc / core_max(V_cur, 1.0e-12), 1.0, sim->crank_cfg.cr);
            p0_cyl = p_in0 * pow(ratio, 1.32);
            T0_cyl = T_in0 * pow(ratio, 0.32);
        }

        core_cyl0d_reset(&sim->cyl[k], th_0d, p0_cyl, T0_cyl, -1.0);
        if (th_0d >= sim->cyl[k].th_ivc_latch - 1.0e-12) {
            core_cyl0d_latch_woschni_ivc(&sim->cyl[k]);
        }
        sim->p_cyl_cur[k] = sim->cyl[k].p;
    }

    sim->turbo.mdot_ref = 0.085;
    sim->turbo.A_t = 1.15e-4;
    sim->turbo.A_wg = 6.50e-4;
    core_ecu_pid_init(&sim->ecu.boost_pid,
                      1.4e-8, 3.6e-8, 1.8e-9, 0.02,
                      0.0, sim->turbo.A_wg, -2.0e-4, sim->turbo.A_wg, 4.0);

    sim->afr_st = sim->cyl[0].comb.AFR_st;
    sync_cyl_multi_wiebe_mode(sim, 1);
    core_kin_eval_state(&sim->crank_cfg, &sim->vt_params, sim->p_cyl_cur,
                        CORE_P_ATM, sim->crank.alpha, &sim->crank, sim->pose);
}

static void on_cyl_ivc_crossing(SimState *sim, int k, uint32_t step_flags)
{
    Cylinder0D *c = &sim->cyl[k];
    const FuelSysParams *fs = &sim->ecu.cfg.fuel_sys;
    int is_diesel = fs->is_ci;
    double m_fuel_ecu = (sim->ecu.enabled &&
                         !(step_flags & SIM_WARN_FUEL_CUT) &&
                         !(sim->ecu.flags & SIM_WARN_FUEL_CUT))
                        ? sim->ecu.m_fuel_delivered_per_cyl
                        : 0.0;
    double m_air;
    FuelDeliveryCmd cmd;

    if (k >= 0 && k < FAULT_MAX_CYL && sim->part_faults.inj_clog_frac[k] > 0.0) {
        m_fuel_ecu *= (1.0 - core_clamp(sim->part_faults.inj_clog_frac[k], 0.0, 1.0));
    }
    m_air = core_max(c->m * (1.0 - c->x_r), 1.0e-9);
    c->comb.phi_req = (m_fuel_ecu > 0.0)
        ? (m_fuel_ecu * c->comb.AFR_st / m_air)
        : 0.0;
    core_comb_charge_limits(&c->comb, is_diesel, m_air);
    c->comb.eta_comb = (c->comb.phi_used > 1.0) ? (1.0 / c->comb.phi_used) : 1.0;

    core_thermo_frozen_products((FuelKind)c->comb.fuel, c->comb.phi_used, c->Y_b);
    c->y_f_u = (c->comb.fuel != FUEL_NONE && c->comb.phi_used > 0.0)
        ? 1.0 / (1.0 + c->comb.AFR_st / c->comb.phi_used)
        : 0.0;
    c->R_u_mix = core_thermo_R_charge(c->Y_u, (FuelKind)c->comb.fuel, c->y_f_u);
    c->R_b_mix = core_thermo_R(c->Y_b);

    cmd = sim->ecu.fuel_cmd;
    cmd.m_fuel_kg    = c->comb.m_f;
    cmd.m_air_kg     = m_air;
    cmd.pilot_active = fs->has_pilot ? 1 : 0;

    if (c->use_multi_wiebe && !is_diesel) {
        double adv = core_clamp(sim->ecu.spark_adv_rad, -0.25, 0.90);
        cmd.soi_rad = -adv;
        core_comb_build_multi_wiebe(&c->multi_wiebe, &cmd, fs,
                                    core_max(sim->crank.omega, 1.0), 0.0);
        if (c->multi_wiebe.evap_cool_dT_k > 0.0) {
            double T_cool = core_max(CORE_T_MIN, c->T - c->multi_wiebe.evap_cool_dT_k);
            double u_cool = 0.0, cv_cool = 0.0, R_cool = 0.0;
            core_thermo_blend_props(c->Y_u, c->Y_b, (FuelKind)c->comb.fuel,
                                    c->y_f_u, c->x_r, T_cool,
                                    &u_cool, &cv_cool, &R_cool);
            (void)cv_cool;
            c->U       = c->m * u_cool;
            c->T       = T_cool;
            c->T_guess = T_cool;
            c->p       = core_max(1.0, c->m * R_cool * T_cool / core_max(c->V, 1.0e-12));
        }
    }

    core_cyl0d_latch_woschni_ivc(c);

    if (c->comb.m_f > 1.0e-9) {
        if (!is_diesel) {
            double adv = core_clamp(sim->ecu.spark_adv_rad, -0.25, 0.90);
            c->comb.th_soc = -adv;
            c->comb.enable = 1;
        } else {
            Cylinder0D probe = *c;
            double th_arr[80], p_arr[80], T_arr[80];
            double th_end = 25.0 * (CORE_PI / 180.0);
            int n_steps = 72;
            double dth_p = (th_end - probe.theta) / (double)n_steps;
            double I_end = 0.0, th_ign = 0.0;
            int s, fired;

            probe.comb.enable = 0;
            probe.valve_auto_lift = 0;
            probe.A_i = 0.0;
            probe.A_e = 0.0;
            probe.omega = core_max(sim->crank.omega, 1.0);

            th_arr[0] = probe.theta;
            p_arr[0]  = probe.p;
            T_arr[0]  = probe.T;
            if (dth_p > 1.0e-9) {
                for (s = 1; s <= n_steps; ++s) {
                    core_cyl0d_step_rk4(&probe, dth_p);
                    th_arr[s] = probe.theta;
                    p_arr[s]  = probe.p;
                    T_arr[s]  = probe.T;
                }
                fired = core_comb_find_ignition(&c->comb, th_arr, p_arr, T_arr,
                                                n_steps + 1, probe.omega, &I_end, &th_ign);
                if (fired && c->use_multi_wiebe) {
                    int s_best = 0;
                    double best_d = 1.0e9;
                    double tau_id;
                    for (s = 0; s <= n_steps; ++s) {
                        double d = fabs(th_arr[s] - th_ign);
                        if (d < best_d) {
                            best_d = d;
                            s_best = s;
                        }
                    }
                    tau_id = core_comb_tau_id(&c->comb, p_arr[s_best], T_arr[s_best]);
                    core_comb_build_multi_wiebe(&c->multi_wiebe, &cmd, fs, probe.omega, tau_id);
                }
                c->comb.enable = fired ? 1 : 0;
            } else {
                c->comb.enable = 0;
            }
        }
    } else {
        c->comb.enable = 0;
        if (c->use_multi_wiebe) {
            c->multi_wiebe.m_fuel_total_kg = 0.0;
            c->multi_wiebe.evap_cool_dT_k  = 0.0;
        }
    }
}

static double coupled_cyl_pressure(int cyl_idx,
                                   double theta_master,
                                   double theta_cyc,
                                   double t_eval,
                                   void *user_ctx)
{
    const SimState *sim = ((const CoupledPressureCtx *)user_ctx)->sim;
    double th_signed, p_cyl, d0, mot;
    (void)cyl_idx;
    (void)theta_master;
    (void)t_eval;

    th_signed = fmod(theta_cyc, CORE_FOUR_PI);
    if (th_signed < 0.0) th_signed += CORE_FOUR_PI;
    d0 = (th_signed <= CORE_TWO_PI) ? th_signed : (th_signed - CORE_FOUR_PI);

    /* Motored compression/expansion scaled to live manifold pressure */
    mot = 1.0 + 18.0 * exp(-0.5 * (d0 / 0.48) * (d0 / 0.48));
    p_cyl = sim->p_man * mot;

    /* Fired combustion rise scaled by ECU fuel delivery and spark timing */
    if (sim->ecu.enabled &&
        !(sim->ecu.flags & SIM_WARN_FUEL_CUT) &&
        sim->ecu.m_fuel_delivered_per_cyl > 1.0e-8) {
        double adv_rad = sim->ecu.spark_adv_rad;
        double spark_gain = core_clamp(1.0 + 1.15 * (adv_rad - 0.26), 0.65, 1.30);
        double fuel_scale = core_clamp(sim->ecu.m_fuel_delivered_per_cyl / 3.2e-5, 0.0, 2.8);
        double df = d0 - 0.24;
        p_cyl += 4.3e6 * fuel_scale * spark_gain * exp(-0.5 * (df / 0.30) * (df / 0.30));
    }

    return core_max(p_cyl, CORE_P_MIN);
}

static void step_etc_servo(EcuState *ecu, double u_duty, double dt)
{
    /* Geared DC throttle body servo (§7.4.2): J*a'' + b*a' + k*(a - 0.07) = Km*u */
    const double J = 0.0004, b = 0.06, k = 0.30, Km = 4.0, a_limp = 0.07;
    double a = ecu->tps_actual;
    double v = ecu->tps_vel;
    double k1a, k1v, k2a, k2v, k3a, k3v, k4a, k4v;

    k1a = v;
    k1v = (Km * u_duty - b * v - k * (a - a_limp)) / J;

    k2a = v + 0.5 * dt * k1v;
    k2v = (Km * u_duty - b * k2a - k * (a + 0.5 * dt * k1a - a_limp)) / J;

    k3a = v + 0.5 * dt * k2v;
    k3v = (Km * u_duty - b * k3a - k * (a + 0.5 * dt * k2a - a_limp)) / J;

    k4a = v + dt * k3v;
    k4v = (Km * u_duty - b * k4a - k * (a + dt * k3a - a_limp)) / J;

    ecu->tps_actual = core_clamp(a + (dt / 6.0) * (k1a + 2.0 * k2a + 2.0 * k3a + k4a), 0.0, 1.0);
    ecu->tps_vel    = v + (dt / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
}

int sim_init(SimState *sim, EngineLayout layout, EcuFuelMode mode, uint64_t seed)
{
    int k;
    int is_diesel = core_ecu_is_ci_mode(mode);

    if (!sim) {
        return (int)SIM_ERR_CONFIG;
    }
    memset(sim, 0, sizeof(*sim));

    if (core_thermo_check_units() != 0) {
        return (int)SIM_ERR_CONFIG;
    }

    if (core_kin_init_layout(&sim->crank_cfg, layout,
                             0.086, 0.086, 0.143, 0.001,
                             is_diesel ? 16.5 : 10.5,
                             0.35, 0.50, 0.30, 0.16, 0.095, 1) != 0) {
        return (int)SIM_ERR_CONFIG;
    }

    sim->vt_params.theta_ivo    = 365.0 * (CORE_PI / 180.0);
    sim->vt_params.dur_in       = 215.0 * (CORE_PI / 180.0);
    sim->vt_params.L_max_in     = 0.010;
    sim->vt_params.theta_evo    = 140.0 * (CORE_PI / 180.0);
    sim->vt_params.dur_ex       = 215.0 * (CORE_PI / 180.0);
    sim->vt_params.L_max_ex     = 0.0095;
    sim->vt_params.F_preload    = 280.0;
    sim->vt_params.k_s          = 45000.0;
    sim->vt_params.m_vt         = 0.110;
    sim->vt_params.recess_clear = 0.0022;
    sim->vt_params.cant_angle   = 0.0;
    if (core_valve_kin_init(&sim->vt_params) != 0) {
        return (int)SIM_ERR_CONFIG;
    }

    for (k = 0; k < sim->crank_cfg.n_cyl; ++k) {
        core_cyl0d_init(&sim->cyl[k], sim->crank_cfg.B, sim->crank_cfg.S,
                        sim->crank_cfg.l, sim->crank_cfg.cr, is_diesel, 850.0);
        sim->p_cyl_cur[k] = CORE_P_ATM;
    }
    sim->afr_st = sim->cyl[0].comb.AFR_st;

    core_turbo_init_default(&sim->turbo);
    sim->turbo.mdot_ref = 0.045;
    sim->turbo.A_wg_cmd = 0.0;
    sil_faults_init(&sim->part_faults);

    sim->n_pipes   = 0;
    sim->n_plenums = 2;
    core_junction_init(&sim->plenums[0], 0.0035, CORE_P_ATM, CORE_T_REF, CORE_GAMMA_AIR, CORE_R_AIR);
    core_junction_init(&sim->plenums[1], 0.0020, 1.05e5,     750.0,      1.335,          287.0);

    core_ecu_init_default(&sim->ecu, mode, seed);
    for (k = 0; k < sim->crank_cfg.n_cyl; ++k) {
        sim->cyl[k].comb.phi_smoke = sim->ecu.cfg.fuel_sys.phi_smoke;
    }

    sim_reset(sim, seed);
    return 0;
}

void sim_reset(SimState *sim, uint64_t seed)
{
    int k;
    EcuFuelMode mode = sim->ecu.cfg.fuel_mode;

    core_kin_reset_state(&sim->crank, 0.0, 0.0);
    core_turbo_init_default(&sim->turbo);
    sim->turbo.mdot_ref = 0.045;
    sim->turbo.A_wg_cmd = 0.0;
    core_ecu_init_default(&sim->ecu, mode, seed);

    /* Tuned closed-loop PID parameters matching E4 verification */
    core_ecu_pid_init(&sim->ecu.etc_pid,   12.0,  50.0, 0.08,   0.004, -1.0, 1.0,  -0.30,  0.30,  4.0);
    core_ecu_pid_init(&sim->ecu.idle_pid,  0.00055, 0.0012, 0.00002, 0.02, -0.05, 0.35, -0.05, 0.30, 2.0);
    core_ecu_pid_init(&sim->ecu.boost_pid, 3.5e-9,  9.0e-9, 0.45e-9, 0.02,  0.0,  1.5e-4, -0.5e-4, 1.5e-4, 4.0);

    sim->app_pedal      = 0.0;
    sim->dyno_brake_Nm  = 0.0;
    sim->dyno_visc      = 0.0;
    sim->clt_true       = 360.0;
    sim->v_batt_true    = 13.8;
    sim->p_man          = CORE_P_ATM;
    sim->T_man          = 305.0;
    sim->p_exh          = 1.05e5;
    sim->T_exh          = 650.0;
    sim->p_boost_target = 1.60e5;
    sim->starter_on     = 0;
    sim->flags          = SIM_WARN_SAFE_BOOT;
    sim->t_wall         = 0.0;
    sim->t_comp         = 0.0;
    sim->t_sim          = 0.0;
    sim->n_steps        = 0;

    for (k = 0; k < sim->crank_cfg.n_cyl; ++k) {
        sim->p_cyl_cur[k] = CORE_P_ATM;
        sim->cyl_m_res_burned[k] = 0.0;
    }
    if (sim->physics_mode == (int)SIM_PHYS_COUPLED_0D_1D) {
        init_coupled_0d_1d(sim);
    } else {
        sync_cyl_multi_wiebe_mode(sim, 0);
        core_kin_eval_state(&sim->crank_cfg, &sim->vt_params, sim->p_cyl_cur,
                            CORE_P_ATM, 0.0, &sim->crank, sim->pose);
    }
    sil_orchestrator_wire_default(sim);
}

void sim_set_physics_mode(SimState *sim, SimPhysicsMode mode)
{
    if (!sim) {
        return;
    }
    if (mode == SIM_PHYS_COUPLED_0D_1D) {
        sim->physics_mode = (int)SIM_PHYS_COUPLED_0D_1D;
        init_coupled_0d_1d(sim);
    } else {
        sim->physics_mode = (int)SIM_PHYS_FAST_MVEM;
        sim->n_pipes = 0;
        sync_cyl_multi_wiebe_mode(sim, 0);
    }
}

static double pipe_valve_dt_limit(const Pipe1D *p, const BcParams *bc,
                                  double press, double r, double inv_gm1)
{
    double abs_SE = fabs(bc->valve_mdot * bc->valve_h0) / (p->A * p->dx);
    double T = press / (r * p->R_gas);
    double e_int;

    if (T < CORE_T_MIN) {
        T = CORE_T_MIN;
    }
    e_int = r * p->R_gas * inv_gm1 * T;
    return 0.25 * e_int / (abs_SE + CORE_EPS_ZERO);
}

static double pipe1d_fast_dt(const Pipe1D *p, double cfl)
{
    const double gamma   = p->gamma;
    const double gm1     = gamma - 1.0;
    const double inv_gm1 = 1.0 / gm1;
    const double cfl_dx  = cfl * p->dx;
    const int    lo      = GLO(p);
    const int    hi      = GHI(p);
    double max_wave = 0.0;
    double dt_min   = 1.0e30;
    int g;

    for (g = lo; g <= hi; ++g) {
        double rho   = RHO(p->U, g);
        double rhou  = RHOU(p->U, g);
        double rhoE  = RHOE(p->U, g);
        double r     = (rho > CORE_RHO_MIN) ? rho : CORE_RHO_MIN;
        double u     = rhou / r;
        double press = gm1 * (rhoE - 0.5 * r * u * u);
        double a2, a, wave;

        if (press < CORE_P_MIN) {
            press = CORE_P_MIN;
        }
        a2   = gamma * press / r;
        a    = (a2 > CORE_A_MIN * CORE_A_MIN) ? sqrt(a2) : CORE_A_MIN;
        wave = fabs(u) + a;
        if (wave > max_wave) {
            max_wave = wave;
        }

        if (g == lo && p->bc_lo.type == BC_VALVE && p->bc_lo.valve_mdot != 0.0) {
            dt_min = core_min(dt_min, pipe_valve_dt_limit(p, &p->bc_lo, press, r, inv_gm1));
        }
        if (g == hi && p->bc_hi.type == BC_VALVE && p->bc_hi.valve_mdot != 0.0) {
            dt_min = core_min(dt_min, pipe_valve_dt_limit(p, &p->bc_hi, press, r, inv_gm1));
        }
    }

    if (max_wave > CORE_EPS_ZERO) {
        dt_min = core_min(dt_min, cfl_dx / max_wave);
    }
    return dt_min;
}

static void eval_cyl_valve_areas(const SimState *sim, const Cylinder0D *c, double th,
                                 double *L_in_out, double *L_ex_out,
                                 double *A_in_out, double *A_ex_out)
{
    double lift_in = 0.0, lift_ex = 0.0;

    core_valve_kin_eval_lift(th, sim->vt_params.theta_ivo, sim->vt_params.dur_in,
                             sim->vt_params.L_max_in, &lift_in, NULL, NULL);
    core_valve_kin_eval_lift(th, sim->vt_params.theta_evo, sim->vt_params.dur_ex,
                             sim->vt_params.L_max_ex, &lift_ex, NULL, NULL);
    *L_in_out = lift_in;
    *L_ex_out = lift_ex;
    *A_in_out = (lift_in > 0.0)
        ? core_cyl0d_valve_eff_area(c->n_v_in, c->D_v_in, lift_in, c->cos_beta_in, c->Cd_in)
        : 0.0;
    *A_ex_out = (lift_ex > 0.0)
        ? core_cyl0d_valve_eff_area(c->n_v_ex, c->D_v_ex, lift_ex, c->cos_beta_ex, c->Cd_ex)
        : 0.0;
}

static inline void pipe_cell_puT(const Pipe1D *p, int g,
                                 double *u_out, double *p_out, double *T_out)
{
    double rho  = RHO(p->U, g);
    double rhou = RHOU(p->U, g);
    double rhoE = RHOE(p->U, g);
    double r    = (rho > CORE_RHO_MIN) ? rho : CORE_RHO_MIN;
    double u    = rhou / r;
    double pr   = (p->gamma - 1.0) * (rhoE - 0.5 * r * u * u);
    double T;

    if (pr < CORE_P_MIN) pr = CORE_P_MIN;
    T = pr / (r * p->R_gas);
    if (T < CORE_T_MIN) T = CORE_T_MIN;
    if (u_out) *u_out = u;
    if (p_out) *p_out = pr;
    if (T_out) *T_out = T;
}

static uint32_t advance_cyl0d_coupled(SimState *sim, int k, double omega_cur,
                                      double dtheta_master, double dtheta_tot,
                                      uint32_t step_flags)
{
    const Pipe1D *pin = &sim->pipes[2 * k + 0];
    const Pipe1D *pex = &sim->pipes[2 * k + 1];
    Cylinder0D *c = &sim->cyl[k];
    double p_in, T_in, p_ex, T_ex;

    pipe_cell_puT(pin, GHI(pin), NULL, &p_in, &T_in);
    pipe_cell_puT(pex, GLO(pex), NULL, &p_ex, &T_ex);

    c->p_i   = p_in;
    c->T_i   = T_in;
    c->p_e   = p_ex;
    c->T_e   = T_ex;
    c->omega = core_max(omega_cur, 1.0);

    if (dtheta_tot < 1.0e-9) {
        eval_cyl_valve_areas(sim, c, c->theta, &c->L_i, &c->L_e, &c->A_i, &c->A_e);
        sim->p_cyl_cur[k] = c->p;
        return step_flags;
    }

    int n_cyl_sub = (dtheta_master > 0.07 || dtheta_tot > 0.07) ? 2 : 1;
    double dtheta_sub = dtheta_tot / (double)n_cyl_sub;
    int s_cyl;

    for (s_cyl = 0; s_cyl < n_cyl_sub; ++s_cyl) {
        double m_in_before  = c->m_in;
        double m_out_before = c->m_out;
        double dm_in_step, dm_out_step;

        eval_cyl_valve_areas(sim, c, c->theta + 0.5 * dtheta_sub,
                             &c->L_i, &c->L_e, &c->A_i, &c->A_e);

        if (k >= 0 && k < FAULT_MAX_CYL) {
            c->fault_ring_blowby_cda   = sim->part_faults.ring_blowby_cda_m2[k];
            c->fault_valve_in_leak_cda = sim->part_faults.valve_in_leak_cda_m2[k];
            c->fault_valve_ex_leak_cda = sim->part_faults.valve_ex_leak_cda_m2[k];
        } else {
            c->fault_ring_blowby_cda   = 0.0;
            c->fault_valve_in_leak_cda = 0.0;
            c->fault_valve_ex_leak_cda = 0.0;
        }
        c->fault_p_crankcase_pa    = sim->part_faults.p_crankcase_pa;
        if (core_cyl0d_step_rk4(c, dtheta_sub) != 0) {
            step_flags |= SIM_ERR_NAN;
        }
        dm_in_step  = c->m_in  - m_in_before;
        dm_out_step = c->m_out - m_out_before;

        if (!c->ivc_latched) {
            if (dm_in_step < 0.0) {
                sim->cyl_m_res_burned[k] += dm_in_step * c->x_r;
            }
            if (dm_out_step > 0.0) {
                sim->cyl_m_res_burned[k] -= dm_out_step * c->x_r;
            } else if (dm_out_step < 0.0) {
                sim->cyl_m_res_burned[k] += (-dm_out_step);
            }
            sim->cyl_m_res_burned[k] = core_clamp(sim->cyl_m_res_burned[k], 0.0, c->m);
            c->x_r = (c->m > 1.0e-9)
                ? core_clamp(sim->cyl_m_res_burned[k] / c->m, 0.0, 1.0)
                : 1.0;
        }

        if (c->theta >= CORE_TWO_PI) {
            c->theta -= CORE_FOUR_PI;
            sim->cyl_m_res_burned[k] = c->Y_b_frac * c->m;
            c->x_r = c->Y_b_frac;
            c->comb.enable = 0;
            c->comb.m_f = 0.0;
            c->comb.phi_req = 0.0;
            c->comb.phi_used = 0.0;
            c->y_f_u = 0.0;
            c->R_u_mix = core_thermo_R_charge(c->Y_u, (FuelKind)c->comb.fuel, 0.0);
            c->x_b = 0.0;
            c->m_fb = 0.0;
            c->ivc_latched = 0;
            c->p_ref_w = 0.0;
            c->W = 0.0;
            c->Qw_int = 0.0;
            c->Qc_int = 0.0;
            c->H_in = 0.0;
            c->H_out = 0.0;
            c->m_in = 0.0;
            c->m_out = 0.0;
            c->p_max = c->p;
            c->p_min = c->p;
            c->T_max = c->T;
            c->T_min = c->T;
        }

        if (!c->ivc_latched && c->theta >= c->th_ivc_latch - 1.0e-12 && c->theta < 0.0) {
            on_cyl_ivc_crossing(sim, k, step_flags);
        }
    }

    sim->p_cyl_cur[k] = c->p;
    return step_flags;
}

static uint32_t step_coupled_0d_1d_substeps(SimState *sim,
                                            double theta_prev,
                                            double omega_cur,
                                            double dt_fixed,
                                            double p_cyl_start[KIN_MAX_CYL],
                                            uint32_t step_flags,
                                            SimProfile *prof)
{
    int k, sub;
    int n_cyl = sim->crank_cfg.n_cyl;
    double dtheta_cyl_tot[KIN_MAX_CYL];
    double p_cyl_hold[KIN_MAX_CYL];
    double T_cyl_hold[KIN_MAX_CYL];
    double R_cyl_hold[KIN_MAX_CYL];
    double gam_cyl_hold[KIN_MAX_CYL];
    double A_in_hold[KIN_MAX_CYL];
    double A_ex_hold[KIN_MAX_CYL];
    double cp_in_pipe[KIN_MAX_CYL];
    double cp_ex_pipe[KIN_MAX_CYL];
    double cp_in_pl = sim->plenums[0].gamma * sim->plenums[0].R_gas /
                      (sim->plenums[0].gamma - 1.0);
    double cp_ex_pl = sim->plenums[1].gamma * sim->plenums[1].R_gas /
                      (sim->plenums[1].gamma - 1.0);
    double dtheta_master = core_max(omega_cur, 0.0) * dt_fixed;
    double p_up, T_up, CdA_thr;
    double mdot_thr_int = 0.0;
    double dt_rem = dt_fixed;
    double t_sub = sim->t_sim;
    const int max_substeps = 64;
    double (*now_ns)(void) = prof ? prof->now_ns : NULL;
    double t_prof0 = 0.0, t_prof1 = 0.0;

    if (now_ns) t_prof0 = now_ns();
    sim->turbo.p3 = sim->plenums[1].p;
    sim->turbo.T3 = sim->plenums[1].T;
    sim->turbo.p4 = 1.05e5;

    {
        double N_tc = sim->turbo.omega / sim->turbo.omega_ref;
        double pr_req = core_clamp(1.0 + 1.25 * N_tc * N_tc, 1.0, 3.2);
        p_up = CORE_P_ATM * pr_req;
        core_turbo_step_rk4(&sim->turbo, CORE_P_ATM, CORE_T_REF, pr_req, dt_fixed);
    }
    if (now_ns) {
        t_prof1 = now_ns();
        prof->bucket_ns[3] += (t_prof1 - t_prof0);
        t_prof0 = t_prof1;
    }

    CdA_thr = 0.0022 * (0.0020 + 0.9980 * sim->ecu.tps_actual * sim->ecu.tps_actual);
    T_up = core_max(sim->turbo.T_ic, CORE_T_REF);

    /* Cache per-cylinder valve areas and held (p, T, gamma, R) for 1D sub-stepping */
    for (k = 0; k < n_cyl; ++k) {
        Pipe1D *pin = &sim->pipes[2 * k + 0];
        Pipe1D *pex = &sim->pipes[2 * k + 1];
        Cylinder0D *c = &sim->cyl[k];
        double th_crank_0d = cyl0d_theta_from_crank(theta_prev, sim->crank_cfg.fire_offset[k]);
        double delta_lag = th_crank_0d - c->theta;
        double lift_in = 0.0, lift_ex = 0.0;

        if (delta_lag > CORE_TWO_PI) delta_lag -= CORE_FOUR_PI;
        if (delta_lag < -CORE_TWO_PI) delta_lag += CORE_FOUR_PI;
        p_cyl_start[k]    = c->p;
        p_cyl_hold[k]     = c->p;
        T_cyl_hold[k]     = c->T;
        dtheta_cyl_tot[k] = core_max(0.0, dtheta_master + delta_lag);
        cp_in_pipe[k]     = pin->gamma * pin->R_gas / (pin->gamma - 1.0);
        cp_ex_pipe[k]     = pex->gamma * pex->R_gas / (pex->gamma - 1.0);

        eval_cyl_valve_areas(sim, c, c->theta + 0.5 * dtheta_cyl_tot[k],
                             &lift_in, &lift_ex, &A_in_hold[k], &A_ex_hold[k]);

        if (A_in_hold[k] > 0.0 || A_ex_hold[k] > 0.0) {
            double cv_c = 0.0, R_c = 287.0;
            core_thermo_blend_props(c->Y_u, c->Y_b, (FuelKind)c->comb.fuel,
                                    c->y_f_u, c->Y_b_frac, T_cyl_hold[k],
                                    NULL, &cv_c, &R_c);
            R_cyl_hold[k]   = R_c;
            gam_cyl_hold[k] = (cv_c + R_c) / core_max(cv_c, 1.0);
        } else {
            R_cyl_hold[k]   = c->R_u_mix;
            gam_cyl_hold[k] = 1.4;
        }
        if (A_in_hold[k] <= 0.0) {
            pin->bc_hi.valve_mdot = 0.0;
            pin->bc_hi.valve_h0   = cp_in_pipe[k] * T_cyl_hold[k];
        }
        if (A_ex_hold[k] <= 0.0) {
            pex->bc_lo.valve_mdot = 0.0;
            pex->bc_lo.valve_h0   = cp_ex_pipe[k] * T_cyl_hold[k];
        }
    }
    if (now_ns) {
        t_prof1 = now_ns();
        prof->bucket_ns[0] += (t_prof1 - t_prof0);
        if (prof->detailed) prof->sub_setup_ns += (t_prof1 - t_prof0);
        t_prof0 = t_prof1;
    }

    /* Phase 1: 1D Euler + Plenum CFL sub-stepping with held cylinder (p, T) */
    for (sub = 0; sub < max_substeps && dt_rem > 1.0e-12; ++sub) {
        double dt_sub = dt_rem;
        double mdot_thr_sub, h0_thr_sub, mdot_exh_sub, h0_exh_sub;
        double t_s0 = 0.0, t_s1 = 0.0;
        double p_pl0 = sim->plenums[0].p, T_pl0 = sim->plenums[0].T;
        double p_pl1 = sim->plenums[1].p, T_pl1 = sim->plenums[1].T;

        if (prof) prof->n_substeps++;
        if (now_ns && prof->detailed) t_s0 = now_ns();

        for (k = 0; k < n_cyl; ++k) {
            Pipe1D *pin = &sim->pipes[2 * k + 0];
            Pipe1D *pex = &sim->pipes[2 * k + 1];

            if (A_in_hold[k] > 0.0) {
                double u_in, p_in, T_in;
                pipe_cell_puT(pin, GHI(pin), &u_in, &p_in, &T_in);
                if (p_in >= p_cyl_hold[k]) {
                    double mdot_i = core_pipe1d_orifice_mdot(A_in_hold[k], p_in, T_in,
                                                             p_cyl_hold[k], pin->gamma, pin->R_gas);
                    pin->bc_hi.valve_mdot = -mdot_i;
                    pin->bc_hi.valve_h0   = cp_in_pipe[k] * T_in + 0.5 * u_in * u_in;
                } else {
                    double mdot_back = core_pipe1d_orifice_mdot(A_in_hold[k], p_cyl_hold[k], T_cyl_hold[k],
                                                                p_in, gam_cyl_hold[k], R_cyl_hold[k]);
                    pin->bc_hi.valve_mdot = mdot_back;
                    pin->bc_hi.valve_h0   = cp_in_pipe[k] * T_cyl_hold[k];
                }
            }

            if (A_ex_hold[k] > 0.0) {
                double u_ex, p_ex, T_ex;
                pipe_cell_puT(pex, GLO(pex), &u_ex, &p_ex, &T_ex);
                if (p_cyl_hold[k] >= p_ex) {
                    double mdot_e = core_pipe1d_orifice_mdot(A_ex_hold[k], p_cyl_hold[k], T_cyl_hold[k],
                                                             p_ex, gam_cyl_hold[k], R_cyl_hold[k]);
                    pex->bc_lo.valve_mdot = mdot_e;
                    pex->bc_lo.valve_h0   = cp_ex_pipe[k] * T_cyl_hold[k];
                } else {
                    double mdot_back = core_pipe1d_orifice_mdot(A_ex_hold[k], p_ex, T_ex,
                                                                p_cyl_hold[k], pex->gamma, pex->R_gas);
                    pex->bc_lo.valve_mdot = -mdot_back;
                    pex->bc_lo.valve_h0   = cp_ex_pipe[k] * T_ex + 0.5 * u_ex * u_ex;
                }
            }

            pin->bc_lo.p0    = p_pl0;
            pin->bc_lo.T0    = T_pl0;
            pex->bc_hi.p_amb = p_pl1;
            pex->bc_hi.T_amb = T_pl1;
        }
        if (now_ns && prof->detailed) {
            t_s1 = now_ns();
            prof->sub_valve_bc_ns += (t_s1 - t_s0);
            t_s0 = t_s1;
        }

        for (k = 0; k < sim->n_pipes; ++k) {
            dt_sub = core_min(dt_sub, pipe1d_fast_dt(&sim->pipes[k], 0.80));
        }
        dt_sub = core_min(dt_sub, core_junction_dt_limit(&sim->plenums[0], sim->pipes));
        dt_sub = core_min(dt_sub, core_junction_dt_limit(&sim->plenums[1], sim->pipes));
        if (!isfinite(dt_sub) || dt_sub <= 1.0e-12) {
            dt_sub = dt_rem;
        } else if (sub == max_substeps - 1 && dt_rem > dt_sub) {
            double dt_ceil = dt_sub * (0.95 / 0.80);
            if (dt_rem > dt_ceil) {
                step_flags |= SIM_WARN_CFL_SAT;
            }
            dt_sub = core_min(dt_rem, dt_ceil);
        }
        if (now_ns && prof->detailed) {
            t_s1 = now_ns();
            prof->sub_cfl_dt_ns += (t_s1 - t_s0);
            t_s0 = t_s1;
        }

        for (k = 0; k < sim->n_pipes; ++k) {
            if (core_pipe1d_step(&sim->pipes[k], dt_sub, t_sub) != 0) {
                step_flags |= SIM_ERR_NAN;
            }
        }
        if (now_ns && prof->detailed) {
            t_s1 = now_ns();
            prof->sub_pipe_step_ns += (t_s1 - t_s0);
            t_s0 = t_s1;
        }

        if (p_up >= sim->plenums[0].p) {
            mdot_thr_sub = core_pipe1d_orifice_mdot(CdA_thr, p_up, T_up,
                                                    sim->plenums[0].p,
                                                    CORE_GAMMA_AIR, CORE_R_AIR);
            h0_thr_sub = cp_in_pl * T_up;
        } else {
            mdot_thr_sub = -core_pipe1d_orifice_mdot(CdA_thr, sim->plenums[0].p,
                                                     sim->plenums[0].T, p_up,
                                                     CORE_GAMMA_AIR, CORE_R_AIR);
            h0_thr_sub = cp_in_pl * sim->plenums[0].T;
        }
        mdot_thr_int += mdot_thr_sub * dt_sub;
        sim->plenums[0].M += mdot_thr_sub * dt_sub;
        sim->plenums[0].E += mdot_thr_sub * h0_thr_sub * dt_sub;
        core_junction_step(&sim->plenums[0], sim->pipes, dt_sub);

        mdot_exh_sub = (sim->plenums[1].p > sim->turbo.p4) ? sim->turbo.mdot_exh : 0.0;
        h0_exh_sub = cp_ex_pl * sim->plenums[1].T;
        sim->plenums[1].M -= mdot_exh_sub * dt_sub;
        sim->plenums[1].E -= mdot_exh_sub * h0_exh_sub * dt_sub;
        core_junction_step(&sim->plenums[1], sim->pipes, dt_sub);
        if (now_ns && prof->detailed) {
            t_s1 = now_ns();
            prof->sub_junction_ns += (t_s1 - t_s0);
        }

        t_sub += dt_sub;
        dt_rem -= dt_sub;
    }

    sim->p_man = sim->plenums[0].p;
    sim->T_man = sim->plenums[0].T;
    sim->p_exh = sim->plenums[1].p;
    sim->T_exh = sim->plenums[1].T;
    if (now_ns) {
        t_prof1 = now_ns();
        prof->bucket_ns[0] += (t_prof1 - t_prof0);
        t_prof0 = t_prof1;
    }

    /* Phase 2: Decoupled 0D Cylinder RK4 (1 step <= 0.07 rad, 2 equal steps > 0.07 rad) */
    for (k = 0; k < n_cyl; ++k) {
        step_flags |= advance_cyl0d_coupled(sim, k, omega_cur, dtheta_master,
                                            dtheta_cyl_tot[k], step_flags);
    }
    if (now_ns) {
        t_prof1 = now_ns();
        prof->bucket_ns[1] += (t_prof1 - t_prof0);
        t_prof0 = t_prof1;
    }

    core_ecu_sensor_step(&sim->ecu.sensors.maf_sens, mdot_thr_int / dt_fixed, dt_fixed,
                         &sim->ecu.prng_state, &step_flags);
    if (now_ns) {
        t_prof1 = now_ns();
        prof->bucket_ns[3] += (t_prof1 - t_prof0);
    }
    return step_flags;
}

static inline int sim_step_fixed_impl(SimState *sim, double dt_fixed, SimProfile *prof)
{
    int k;
    uint32_t step_flags = SIM_WARN_NONE;
    double theta_prev = sim->crank.theta;
    double omega_cur  = sim->crank.omega;
    double rpm_true   = omega_cur * (30.0 / CORE_PI);
    double rpm_ecu    = sim->ecu.trig.omega_meas * (30.0 / CORE_PI);
    double mdot_eng, mdot_thr, mdot_exh_in, p_up;
    double CdA_thr, V_in = 0.0035, V_ex = 0.0020, R_ex = 287.0;
    double idle_tps_crdi = 0.08;
    CrankLoadParams ld;
    CoupledPressureCtx pctx;
    RealCylPressureCtx rctx;
    double p_cyl_start[KIN_MAX_CYL];
    double (*now_ns)(void) = prof ? prof->now_ns : NULL;
    double tp0 = 0.0, tp1 = 0.0;

    if (now_ns) tp0 = now_ns();

    /* Step 1: ECU Sensors & Safe-Boot / Closed-Loop Actuators */
    double v_batt_m = core_ecu_sensor_step(&sim->ecu.sensors.vbatt_sens,
                                           sim->v_batt_true, dt_fixed,
                                           &sim->ecu.prng_state, &step_flags);
    double p_map_m  = core_ecu_sensor_step(&sim->ecu.sensors.map_sens,
                                           sim->p_man, dt_fixed,
                                           &sim->ecu.prng_state, &step_flags);
    double T_iat_m  = core_ecu_ntc_step(&sim->ecu.sensors.iat_sens,
                                        sim->T_man, dt_fixed,
                                        &sim->ecu.prng_state, &step_flags);
    double T_clt_m  = core_ecu_ntc_step(&sim->ecu.sensors.clt_sens,
                                        sim->clt_true, dt_fixed,
                                        &sim->ecu.prng_state, &step_flags);
    double tps_m    = core_ecu_dual_tps_step(&sim->ecu.sensors.tps_sens,
                                             sim->ecu.tps_actual, dt_fixed,
                                             &sim->ecu.prng_state, &step_flags);
    (void)T_clt_m;

    if (!sim->ecu.enabled) {
        core_ecu_apply_safe_boot(&sim->ecu);
        sim->turbo.A_wg_cmd = 0.0;
        step_etc_servo(&sim->ecu, 0.0, dt_fixed);
        step_flags |= SIM_WARN_SAFE_BOOT;
    } else {
        double ve, m_air_cyl, rpm_ctrl, spark_idle_trim = 0.0;
        sim->ecu.flags &= ~SIM_WARN_SAFE_BOOT;

        rpm_ctrl = (sim->ecu.trig.sync_state != ECU_SYNC_NONE) ? rpm_ecu : rpm_true;

        if (rpm_ctrl >= sim->ecu.cfg.redline_rpm) {
            sim->ecu.rev_limit_active = 1;
        } else if (rpm_ctrl <= sim->ecu.cfg.redline_res_rpm) {
            sim->ecu.rev_limit_active = 0;
        }
        if (sim->ecu.rev_limit_active) {
            step_flags |= (SIM_WARN_REV_LIMIT | SIM_WARN_FUEL_CUT);
        }

        if (core_ecu_is_ci_mode(sim->ecu.cfg.fuel_mode) &&
            (sim->physics_mode == (int)SIM_PHYS_COUPLED_0D_1D ||
             sim->ecu.cfg.fuel_mode != ECU_MODE_CRDI_DIESEL)) {
            sim->ecu.tps_target = 1.0;
            if ((sim->ecu.cfg.fuel_mode == ECU_MODE_CRDI_DIESEL ||
                 sim->ecu.cfg.fuel_mode == ECU_MODE_CI_PDE_EUI) &&
                sim->app_pedal < 0.02 && !sim->starter_on) {
                idle_tps_crdi = core_ecu_pid_step(&sim->ecu.idle_pid,
                                                  sim->ecu.cfg.idle_rpm, rpm_ctrl,
                                                  0.08, dt_fixed);
            }
        } else if (sim->app_pedal < 0.02 && !sim->starter_on) {
            double w_ref = sim->ecu.cfg.idle_rpm * (CORE_PI / 30.0);
            double w_cur = rpm_ctrl * (CORE_PI / 30.0);
            double idle_tps = core_ecu_pid_step(&sim->ecu.idle_pid,
                                                sim->ecu.cfg.idle_rpm, rpm_ctrl,
                                                0.045, dt_fixed);
            sim->ecu.tps_target = core_clamp(idle_tps, 0.01, 0.35);
            spark_idle_trim = core_clamp(0.45 * (w_ref - w_cur), -8.0, 10.0) * (CORE_PI / 180.0);
        } else {
            sim->ecu.tps_target = core_clamp(0.06 + 0.94 * sim->app_pedal, 0.06, 1.0);
        }

        {
            double u_ff = (0.30 * (sim->ecu.tps_target - 0.07)) / 4.0;
            sim->ecu.etc_duty = core_ecu_pid_step(&sim->ecu.etc_pid,
                                                  sim->ecu.tps_target, tps_m,
                                                  u_ff, dt_fixed);
            step_etc_servo(&sim->ecu, sim->ecu.etc_duty, dt_fixed);
        }

        {
            double wg_ff_scale = (sim->physics_mode == (int)SIM_PHYS_COUPLED_0D_1D)
                ? (0.60 * sim->turbo.A_wg) : 0.90e-4;
            double u_ff = wg_ff_scale * core_clamp((p_map_m - 0.85 * sim->p_boost_target) /
                                                   core_max(0.15 * sim->p_boost_target, 1.0e4),
                                                   0.0, 1.0);
            sim->ecu.A_wg_cmd = core_ecu_pid_step(&sim->ecu.boost_pid,
                                                  -sim->p_boost_target, -p_map_m,
                                                  u_ff, dt_fixed);
            sim->ecu.wg_duty  = sim->ecu.A_wg_cmd / core_max(sim->turbo.A_wg, 1.0e-9);
            sim->turbo.A_wg_cmd = sim->ecu.A_wg_cmd;
            if (sim->part_faults.wg_fault_mode == WG_FAULT_STUCK_OPEN) {
                sim->turbo.A_wg_cmd = sim->turbo.A_wg;
            } else if (sim->part_faults.wg_fault_mode == WG_FAULT_STUCK_CLOSED) {
                sim->turbo.A_wg_cmd = 0.0;
            } else if (sim->part_faults.wg_fault_mode == WG_FAULT_STUCK_POS) {
                sim->turbo.A_wg_cmd = core_clamp(sim->part_faults.wg_stuck_pos, 0.0, 1.0) * sim->turbo.A_wg;
            }
        }

        ve = core_ecu_table2d_eval(&sim->ecu.cfg.ve_table, rpm_ctrl, p_map_m);
        m_air_cyl = core_ecu_speed_density_air(p_map_m, T_iat_m, sim->crank_cfg.V_d, ve);

        if (sim->ecu.cfg.fuel_mode == ECU_MODE_CRDI_DIESEL) {
            double m_f_req = (sim->physics_mode == (int)SIM_PHYS_COUPLED_0D_1D &&
                              sim->app_pedal < 0.02 && !sim->starter_on)
                ? core_clamp(1.2e-4 * idle_tps_crdi, 0.0, 3.0e-5)
                : (1.0e-5 + 6.5e-5 * sim->app_pedal);
            double soi_rad = -(6.0 + 8.0 * core_clamp(rpm_ctrl / 4800.0, 0.0, 1.0)) * (CORE_PI / 180.0);
            sim->ecu.p_rail = core_ecu_rail_pressure_step(
                sim->ecu.p_rail, 30.0e6 + 190.0e6 * sim->app_pedal,
                sim->ecu.cfg.crdi.tau_rail, dt_fixed);
            core_ecu_crdi_fuel(&sim->ecu.cfg.crdi, m_f_req, m_air_cyl, rpm_ctrl,
                               sim->ecu.p_rail, sim->p_man, v_batt_m, sim->afr_st,
                               &sim->ecu.m_fuel_cmd_per_cyl, &sim->ecu.inj_pulse_s,
                               &step_flags);
            sim->ecu.m_fuel_delivered_per_cyl = sim->ecu.m_fuel_cmd_per_cyl;
            sim->ecu.ign_dwell_s   = 0.0;
            sim->ecu.spark_adv_rad = 0.0;
            sim->ecu.fuel_cmd.m_fuel_kg    = sim->ecu.m_fuel_delivered_per_cyl;
            sim->ecu.fuel_cmd.m_air_kg     = m_air_cyl;
            sim->ecu.fuel_cmd.p_inj_pa     = sim->ecu.p_rail;
            sim->ecu.fuel_cmd.soi_rad      = soi_rad;
            sim->ecu.fuel_cmd.t_inj_s      = sim->ecu.inj_pulse_s;
            sim->ecu.fuel_cmd.ign_dwell_s  = 0.0;
            sim->ecu.fuel_cmd.pilot_active = 1;
        } else if (sim->ecu.cfg.fuel_mode == ECU_MODE_CI_VE_ROTARY ||
                   sim->ecu.cfg.fuel_mode == ECU_MODE_CI_INLINE_PUMP) {
            double p_inj = 0.0, m_f_cmd = 0.0, t_inj = 0.0, soi_rad = 0.0;
            core_ecu_mech_diesel_fuel(&sim->ecu.cfg.fuel_sys,
                                      sim->app_pedal, sim->ecu.cfg.idle_rpm,
                                      rpm_ctrl, rpm_ctrl * (CORE_PI / 30.0),
                                      p_map_m, m_air_cyl, sim->p_man,
                                      &p_inj, &m_f_cmd, &t_inj, &soi_rad, &step_flags);
            sim->ecu.p_rail                   = p_inj;
            sim->ecu.m_fuel_cmd_per_cyl       = m_f_cmd;
            sim->ecu.m_fuel_delivered_per_cyl = m_f_cmd;
            sim->ecu.inj_pulse_s              = t_inj;
            sim->ecu.ign_dwell_s              = 0.0;
            sim->ecu.spark_adv_rad            = 0.0;
            sim->ecu.fuel_cmd.m_fuel_kg       = m_f_cmd;
            sim->ecu.fuel_cmd.m_air_kg        = m_air_cyl;
            sim->ecu.fuel_cmd.p_inj_pa        = p_inj;
            sim->ecu.fuel_cmd.soi_rad         = soi_rad;
            sim->ecu.fuel_cmd.t_inj_s         = t_inj;
            sim->ecu.fuel_cmd.ign_dwell_s     = 0.0;
            sim->ecu.fuel_cmd.pilot_active    = 0;
        } else if (sim->ecu.cfg.fuel_mode == ECU_MODE_CI_PDE_EUI) {
            double p_inj = 0.0, m_f_cmd = 0.0, t_inj = 0.0, soi_rad = 0.0;
            double m_f_req = (sim->app_pedal < 0.02 && !sim->starter_on)
                ? core_clamp(1.2e-4 * idle_tps_crdi, 0.0, 3.0e-5)
                : (1.0e-5 + 6.5e-5 * sim->app_pedal);
            core_ecu_pde_eui_fuel(&sim->ecu.cfg.fuel_sys, m_f_req, sim->app_pedal,
                                  rpm_ctrl, rpm_ctrl * (CORE_PI / 30.0),
                                  m_air_cyl, sim->p_man, v_batt_m,
                                  &p_inj, &m_f_cmd, &t_inj, &soi_rad, &step_flags);
            sim->ecu.p_rail                   = p_inj;
            sim->ecu.m_fuel_cmd_per_cyl       = m_f_cmd;
            sim->ecu.m_fuel_delivered_per_cyl = m_f_cmd;
            sim->ecu.inj_pulse_s              = t_inj;
            sim->ecu.ign_dwell_s              = 0.0;
            sim->ecu.spark_adv_rad            = 0.0;
            sim->ecu.fuel_cmd.m_fuel_kg       = m_f_cmd;
            sim->ecu.fuel_cmd.m_air_kg        = m_air_cyl;
            sim->ecu.fuel_cmd.p_inj_pa        = p_inj;
            sim->ecu.fuel_cmd.soi_rad         = soi_rad;
            sim->ecu.fuel_cmd.t_inj_s         = t_inj;
            sim->ecu.fuel_cmd.ign_dwell_s     = 0.0;
            sim->ecu.fuel_cmd.pilot_active    = 0;
        } else if (sim->ecu.cfg.fuel_mode == ECU_MODE_SI_GDI) {
            const FuelSysParams *fs = &sim->ecu.cfg.fuel_sys;
            double m_f_des = (sim->ecu.rev_limit_active || rpm_ctrl < 80.0)
                ? 0.0 : (m_air_cyl / sim->afr_st) * sim->ecu.fuel_trim;
            double p_rail_tgt = fs->p_inj_min_pa + (fs->p_inj_max_pa - fs->p_inj_min_pa) *
                core_clamp(0.55 * sim->app_pedal + 0.45 * (rpm_ctrl / 6800.0), 0.0, 1.0);
            double t_inj = 0.0;
            sim->ecu.p_rail = core_ecu_rail_pressure_step(sim->ecu.p_rail, p_rail_tgt,
                                                          fs->tau_rail_s, dt_fixed);
            if (m_f_des > 0.0) {
                double dp = core_max(sim->ecu.p_rail - sim->p_man, 0.0);
                double mdot_flow = fs->Cd_inj * fs->A_inj * sqrt(2.0 * fs->rho_fuel * dp);
                if (mdot_flow > 1.0e-18) {
                    t_inj = core_ecu_deadtime_vbatt(v_batt_m) + m_f_des / mdot_flow;
                }
            }
            sim->ecu.m_fuel_cmd_per_cyl       = m_f_des;
            sim->ecu.m_fuel_delivered_per_cyl = m_f_des; /* Direct injection: no Aquino wall film */
            sim->ecu.inj_pulse_s              = t_inj;
            sim->ecu.ign_dwell_s              = core_ecu_dwell_vbatt(v_batt_m, ECU_MODE_SI_GDI);
            sim->ecu.spark_adv_rad            = core_ecu_table2d_eval(&sim->ecu.cfg.spark_table, rpm_ctrl, p_map_m)
                                              + spark_idle_trim - sim->ecu.knock_retard_rad;
            sim->ecu.fuel_cmd.m_fuel_kg       = m_f_des;
            sim->ecu.fuel_cmd.m_air_kg        = m_air_cyl;
            sim->ecu.fuel_cmd.p_inj_pa        = sim->ecu.p_rail;
            sim->ecu.fuel_cmd.soi_rad         = -sim->ecu.spark_adv_rad;
            sim->ecu.fuel_cmd.t_inj_s         = t_inj;
            sim->ecu.fuel_cmd.ign_dwell_s     = sim->ecu.ign_dwell_s;
            sim->ecu.fuel_cmd.pilot_active    = 0;
        } else {
            double m_f_des = (sim->ecu.rev_limit_active || rpm_ctrl < 80.0)
                ? 0.0 : (m_air_cyl / sim->afr_st) * sim->ecu.fuel_trim;
            double f_cyc = core_max(rpm_ctrl / 120.0, 1.0);
            double mdot_des = m_f_des * f_cyc;
            double mdot_cmd = core_ecu_aquino_compensate(mdot_des, sim->ecu.m_film_obs[0],
                                                         sim->ecu.cfg.X_wet, sim->ecu.cfg.tau_wet);
            double m_deliv  = core_ecu_aquino_step(&sim->ecu.m_film_cyl[0], mdot_cmd,
                                                   sim->ecu.cfg.X_wet, sim->ecu.cfg.tau_wet, dt_fixed);
            core_ecu_aquino_step(&sim->ecu.m_film_obs[0], mdot_cmd,
                                 sim->ecu.cfg.X_wet, sim->ecu.cfg.tau_wet, dt_fixed);

            sim->ecu.m_fuel_cmd_per_cyl       = m_f_des;
            sim->ecu.m_fuel_delivered_per_cyl = (f_cyc > 0.0) ? (m_deliv / (dt_fixed * f_cyc)) : m_f_des;
            sim->ecu.inj_pulse_s = (m_f_des > 0.0)
                ? (core_ecu_deadtime_vbatt(v_batt_m) + m_f_des / sim->ecu.cfg.mdot_inj_si)
                : 0.0;
            sim->ecu.ign_dwell_s = core_ecu_dwell_vbatt(v_batt_m, ECU_MODE_SI_PFI);
            sim->ecu.spark_adv_rad = core_ecu_table2d_eval(&sim->ecu.cfg.spark_table, rpm_ctrl, p_map_m)
                                   + spark_idle_trim - sim->ecu.knock_retard_rad;
            sim->ecu.fuel_cmd.m_fuel_kg    = sim->ecu.m_fuel_delivered_per_cyl;
            sim->ecu.fuel_cmd.m_air_kg     = m_air_cyl;
            sim->ecu.fuel_cmd.p_inj_pa     = sim->ecu.cfg.fuel_sys.p_inj_min_pa;
            sim->ecu.fuel_cmd.soi_rad      = -sim->ecu.spark_adv_rad;
            sim->ecu.fuel_cmd.t_inj_s      = sim->ecu.inj_pulse_s;
            sim->ecu.fuel_cmd.ign_dwell_s  = sim->ecu.ign_dwell_s;
            sim->ecu.fuel_cmd.pilot_active = 0;
        }
        sim->ecu.flags = step_flags;
    }
    if (now_ns) {
        tp1 = now_ns();
        prof->bucket_ns[3] += (tp1 - tp0);
    }

    if (sim->physics_mode == (int)SIM_PHYS_COUPLED_0D_1D) {
        double p_max_bar = 10.0;
        step_flags |= step_coupled_0d_1d_substeps(sim, theta_prev, omega_cur, dt_fixed,
                                                  p_cyl_start, step_flags, prof);

        if (now_ns) tp0 = now_ns();
        for (k = 0; k < sim->crank_cfg.n_cyl; ++k) {
            p_max_bar = core_max(p_max_bar, sim->cyl[k].p_max * 1.0e-5);
        }
        memset(&ld, 0, sizeof(ld));
        ld.p_atm             = CORE_P_ATM;
        ld.p_max_bar         = core_clamp(p_max_bar, 10.0, 140.0);
        ld.fmep_a            = 0.50;
        ld.fmep_b            = 5.0e-3;
        ld.fmep_c            = 0.060;
        ld.fmep_d            = 1.5e-3;
        ld.omega_eps         = 10.0;
        ld.tau_stall         = 280.0;
        ld.omega_starter_max = 45.0;
        ld.tau_acc0          = 2.0;
        ld.c_acc             = 0.020;
        ld.tau_brake         = sim->dyno_brake_Nm;
        ld.c_visc            = sim->dyno_visc;
        ld.starter_engaged   = sim->starter_on;

        rctx.p_start  = p_cyl_start;
        rctx.p_end    = sim->p_cyl_cur;
        rctx.t_start  = sim->t_sim;
        rctx.dt_fixed = dt_fixed;
        core_kin_step_rk4(&sim->crank_cfg, &ld, real_cyl_pressure, &rctx, dt_fixed, &sim->crank);
        core_kin_eval_state(&sim->crank_cfg, &sim->vt_params, sim->p_cyl_cur,
                            CORE_P_ATM, sim->crank.alpha, &sim->crank, sim->pose);
        if (now_ns) {
            tp1 = now_ns();
            prof->bucket_ns[2] += (tp1 - tp0);
        }
    } else {
        /* Steps 2-6: Intake/Exhaust Plenums + Dynamic Turbocharger (Fast MVEM) */
        if (now_ns) tp0 = now_ns();
        {
            double ve_true = core_ecu_table2d_eval(&sim->ecu.cfg.ve_table, rpm_true, sim->p_man);
            double Vdot_eng = (double)sim->crank_cfg.n_cyl * sim->crank_cfg.V_d *
                              core_max(omega_cur, 0.0) / CORE_FOUR_PI * ve_true;
            mdot_eng = (sim->p_man / (CORE_R_AIR * core_max(sim->T_man, CORE_T_MIN))) * Vdot_eng;

            sim->turbo.p3 = sim->p_exh;
            sim->turbo.T3 = sim->T_exh;
            sim->turbo.p4 = 1.05e5;

            {
                double N_tc = sim->turbo.omega / sim->turbo.omega_ref;
                double pr_req = core_clamp(1.0 + 1.25 * N_tc * N_tc, 1.0, 3.2);
                p_up = CORE_P_ATM * pr_req;
                core_turbo_step_rk4(&sim->turbo, CORE_P_ATM, CORE_T_REF, pr_req, dt_fixed);
            }

            CdA_thr = 0.0022 * (0.0020 + 0.9980 * sim->ecu.tps_actual * sim->ecu.tps_actual);
            if (p_up >= sim->p_man) {
                mdot_thr = core_pipe1d_orifice_mdot(CdA_thr, p_up,
                                                    core_max(sim->turbo.T_ic, CORE_T_REF),
                                                    sim->p_man, CORE_GAMMA_AIR, CORE_R_AIR);
            } else {
                mdot_thr = -core_pipe1d_orifice_mdot(CdA_thr, sim->p_man, sim->T_man,
                                                     p_up, CORE_GAMMA_AIR, CORE_R_AIR);
            }

            {
                double dp_man = (CORE_R_AIR * sim->T_man / V_in) * (mdot_thr - mdot_eng);
                sim->p_man = core_clamp(sim->p_man + dt_fixed * dp_man, 18000.0, 295000.0);
                sim->T_man = core_clamp(sim->T_man + dt_fixed * 4.0 *
                                        (core_max(sim->turbo.T_ic, 300.0) - sim->T_man),
                                        250.0, 420.0);
            }

            {
                double mdot_fuel_tot = (sim->ecu.enabled && !(step_flags & SIM_WARN_FUEL_CUT))
                    ? (mdot_eng / sim->afr_st) : 0.0;
                double T_exh_tgt = (mdot_fuel_tot > 1.0e-6)
                    ? core_clamp(620.0 + 400.0 * core_clamp(sim->p_man / 1.8e5, 0.2, 1.2), 620.0, 1080.0)
                    : 380.0;
                double dp_exh;
                mdot_exh_in = mdot_eng + mdot_fuel_tot;
                dp_exh = (R_ex * sim->T_exh / V_ex) * (mdot_exh_in - sim->turbo.mdot_exh);
                sim->p_exh = core_clamp(sim->p_exh + dt_fixed * dp_exh, 1.05e5, 4.5e5);
                sim->T_exh += dt_fixed * 3.0 * (T_exh_tgt - sim->T_exh);
            }
            core_ecu_sensor_step(&sim->ecu.sensors.maf_sens, mdot_thr, dt_fixed,
                                 &sim->ecu.prng_state, &step_flags);
        }
        if (now_ns) {
            tp1 = now_ns();
            prof->bucket_ns[3] += (tp1 - tp0);
            tp0 = tp1;
        }

        /* Step 7: Crankshaft RK4 (no internal omega clamp) + Trigger Decode */
        memset(&ld, 0, sizeof(ld));
        ld.p_atm             = CORE_P_ATM;
        ld.p_max_bar         = core_clamp(sim->p_man * 1.0e-5 * 35.0, 10.0, 120.0);
        ld.fmep_a            = 0.50;
        ld.fmep_b            = 5.0e-3;
        ld.fmep_c            = 0.060;
        ld.fmep_d            = 1.5e-3;
        ld.omega_eps         = 10.0;
        ld.tau_stall         = 120.0;
        ld.omega_starter_max = 45.0;
        ld.tau_acc0          = 2.0;
        ld.c_acc             = 0.020;
        ld.tau_brake         = sim->dyno_brake_Nm;
        ld.c_visc            = sim->dyno_visc;
        ld.starter_engaged   = sim->starter_on;

        pctx.sim = sim;
        core_kin_step_rk4(&sim->crank_cfg, &ld, coupled_cyl_pressure, &pctx, dt_fixed, &sim->crank);

        for (k = 0; k < sim->crank_cfg.n_cyl; ++k) {
            double th_cyc = fmod(sim->crank.theta - sim->crank_cfg.fire_offset[k], CORE_FOUR_PI);
            if (th_cyc < 0.0) th_cyc += CORE_FOUR_PI;
            sim->p_cyl_cur[k] = coupled_cyl_pressure(k, sim->crank.theta, th_cyc,
                                                     sim->t_sim + dt_fixed, &pctx);
        }
        core_kin_eval_state(&sim->crank_cfg, &sim->vt_params, sim->p_cyl_cur,
                            CORE_P_ATM, sim->crank.alpha, &sim->crank, sim->pose);
        if (now_ns) {
            tp1 = now_ns();
            prof->bucket_ns[2] += (tp1 - tp0);
        }
    }

    if (now_ns) tp0 = now_ns();
    core_ecu_trigger_step(&sim->ecu.cfg.trig_cfg, &sim->ecu.trig,
                          theta_prev, sim->crank.theta, sim->t_sim, dt_fixed);

    sim->n_steps++;
    sim->t_sim = (double)sim->n_steps * dt_fixed;
    sim->crank.n_steps = sim->n_steps;
    sim->crank.t_sim   = sim->t_sim;

    step_flags |= sim->crank.flags | sim->turbo.flags | sim->ecu.trig.flags;
    if (!isfinite(sim->crank.theta) || !isfinite(sim->crank.omega) ||
        !isfinite(sim->p_man) || !isfinite(sim->T_man) ||
        !isfinite(sim->p_exh) || !isfinite(sim->T_exh) ||
        !isfinite(sim->turbo.omega) || (step_flags & SIM_ERR_NAN)) {
        step_flags |= SIM_ERR_NAN;
        sim->flags = step_flags;
        if (now_ns) {
            tp1 = now_ns();
            prof->bucket_ns[3] += (tp1 - tp0);
        }
        if (prof) prof->n_steps++;
        return -1;
    }
    sim->flags = step_flags;
    sil_orchestrator_step(sim, dt_fixed);
    if (now_ns) {
        tp1 = now_ns();
        prof->bucket_ns[3] += (tp1 - tp0);
    }
    if (prof) prof->n_steps++;
    return 0;
}

int sim_step_fixed(SimState *sim, double dt_fixed)
{
    return sim_step_fixed_impl(sim, dt_fixed, NULL);
}

int sim_step_fixed_profiled(SimState *sim, double dt_fixed, SimProfile *prof)
{
    return sim_step_fixed_impl(sim, dt_fixed, prof);
}

int sim_step_host_frame(SimState *sim, double frame_dt, double dt_fixed)
{
    double t_next, t_target;
    int steps = 0;

    t_next = sim->t_wall + frame_dt;
    sim->t_comp += (fabs(sim->t_wall) >= fabs(frame_dt))
        ? (sim->t_wall - t_next) + frame_dt
        : (frame_dt - t_next) + sim->t_wall;
    sim->t_wall = t_next;
    t_target = sim->t_wall + sim->t_comp;

    while (sim->t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
        if (sim_step_fixed(sim, dt_fixed) != 0) {
            break;
        }
        steps++;
    }
    return steps;
}

void sim_pack_trace16(const SimState *sim, double out[16])
{
    out[0]  = sim->crank.theta;
    out[1]  = sim->t_sim;
    out[2]  = sim->p_cyl_cur[0];
    out[3]  = sim->T_man;
    out[4]  = sim->cyl[0].m;
    out[5]  = sim->ecu.sensors.maf_sens.y_meas;
    out[6]  = sim->turbo.mdot_exh;
    out[7]  = sim->p_man;
    out[8]  = sim->T_man;
    out[9]  = sim->p_exh;
    out[10] = sim->turbo.omega;
    out[11] = sim->crank.tau_gas_total;
    out[12] = sim->ecu.tps_actual;
    out[13] = sim->turbo.P_c;
    out[14] = (double)sim->flags;
    out[15] = sim->crank.omega;
}

/* ============================================================================
 * Phase 5C — Full Closed-Loop System Integration (Zero-Malloc, Multi-Rate)
 * ============================================================================ */

static double cl_wrap_4pi(double ang)
{
    double w = fmod(ang, CORE_FOUR_PI);
    return (w < 0.0) ? (w + CORE_FOUR_PI) : w;
}

static double cl_wrap_720(double deg)
{
    double w = fmod(deg, 720.0);
    return (w < 0.0) ? (w + 720.0) : w;
}

static double cl_cyl_pressure_cb(int cyl_idx,
                                 double theta_master,
                                 double theta_cyc,
                                 double t_eval,
                                 void *user_ctx)
{
    const SimClosedLoop *cl = (const SimClosedLoop *)user_ctx;
    (void)theta_master;
    (void)theta_cyc;
    (void)t_eval;
    if (!cl || cyl_idx < 0 || cyl_idx >= KIN_MAX_CYL) {
        return CORE_P_ATM;
    }
    return core_max(cl->sock_cur.comb_out[cyl_idx].p_cyl_pa, CORE_P_MIN);
}

static uint16_t cl_quantize_12bit(double v_V, double vref_V)
{
    double vr = (vref_V > 0.1) ? vref_V : 5.0;
    double norm = core_clamp(v_V / vr, 0.0, 1.0);
    return (uint16_t)floor(norm * 4095.0 + 0.5);
}

static double cl_decode_ntc_temp(double v_ecu_V)
{
    /* Invert HPIN_CLT / HPIN_IAT harness divider (r_src=100, r_pull=2200, v_pull=5V) */
    const double frac_src  = 2200.0 / 2300.0;
    const double bias_pull = 5.0 * (100.0 / 2300.0);
    double v_ntc = core_clamp((v_ecu_V - bias_pull) / frac_src, 0.05, 4.95);
    double r_ntc = 2200.0 * v_ntc / core_max(5.0 - v_ntc, 0.05);
    double inv_T = (1.0 / 298.15) + log(core_max(r_ntc, 1.0) / 2200.0) / 3435.0;
    return core_clamp((inv_T > 1.0e-6) ? (1.0 / inv_T) : 298.15, 220.0, 450.0);
}

static void cl_populate_harness_in(const SimClosedLoop *cl,
                                   const SimClSocketBus *s,
                                   double v_clt_ntc_V,
                                   HarnessSocketIn *out)
{
    int k;
    int n_cyl = cl->crank_cfg.n_cyl;
    double p_rail_max_s = (cl->ecu_fnd.cfg.p_rail_sens_max_pa > 1.0e4)
                          ? cl->ecu_fnd.cfg.p_rail_sens_max_pa
                          : ((cl->eng_type == ECUC_ENG_CI_DIESEL) ? 2.0e8 : 5.0e5);
    double ped = core_clamp(cl->ctrl_pedal, 0.0, 1.0);

    memset(out, 0, sizeof(*out));
    out->T_harness_K    = 0.5 * (s->env_out.T_amb_K + s->bh_out.T_block_K);
    out->v_batt_V       = s->v_bus_V;
    out->I_gnd_return_A = s->I_gnd_return_A;

    out->v_sens_eng_V[HPIN_CKP]     = s->v_vr_ckp_V;
    out->v_sens_eng_V[HPIN_CMP]     = s->v_hall_cmp_V;
    out->v_sens_eng_V[HPIN_MAP]     = s->intake_out.v_map_V;
    /* APP/TPS are ECU 5 V-ref sensors: unpowered key-off => 0 V */
    out->v_sens_eng_V[HPIN_TPS1]    = cl->ctrl_key_run ? s->intake_out.v_tps1_V : 0.0;
    out->v_sens_eng_V[HPIN_TPS2]    = cl->ctrl_key_run ? s->intake_out.v_tps2_V : 0.0;
    out->v_sens_eng_V[HPIN_CLT]     = v_clt_ntc_V;
    out->v_sens_eng_V[HPIN_IAT]     = s->intake_out.v_iat_V;
    out->v_sens_eng_V[HPIN_O2]      = s->exh_out.v_o2_wb_V;
    out->v_sens_eng_V[HPIN_KNOCK]   = s->v_knock_piezo_V;
    out->v_sens_eng_V[HPIN_VBATT]   = s->v_bus_V * 0.25;
    out->v_sens_eng_V[HPIN_OIL_P]   = 0.5 + 4.0 * core_clamp(s->oil_p_gallery_pa / 8.0e5, 0.0, 1.0);
    out->v_sens_eng_V[HPIN_RAIL_P]  = 0.5 + 4.0 * core_clamp(s->fuel_out.p_rail_pa / p_rail_max_s, 0.0, 1.0);
    out->v_sens_eng_V[HPIN_BOOST_P] = 0.5 + 4.0 * core_clamp((s->exh_out.p_boost_pa - 20000.0) / 380000.0, 0.0, 1.0);
    out->v_sens_eng_V[HPIN_APP1]    = cl->ctrl_key_run ? (0.5 + 4.0 * ped) : 0.0;
    out->v_sens_eng_V[HPIN_APP2]    = cl->ctrl_key_run ? (4.5 - 4.0 * ped) : 0.0;
    out->v_sens_eng_V[HPIN_DPF_DP]  = 0.5 + 4.0 * core_clamp(s->smoke_out.dp_dpf_pa / 50000.0, 0.0, 1.0);

    for (k = 0; k < n_cyl && k < 16; ++k) {
        int pin_inj = core_harness_inj_pin(k);
        int pin_ign = core_harness_ign_pin(k);
        out->v_act_ecu_V[pin_inj]  = (cl->ctrl_key_run && s->ecu_ctrl_out.m_fuel_cmd_kg > 0.0) ? s->v_bus_V : 0.0;
        out->pwm_duty_ecu[pin_inj] = (cl->ctrl_key_run && s->inj_cmd[k]) ? 1.0 : 0.0;
        out->v_act_ecu_V[pin_ign]  = (cl->ctrl_key_run && s->ecu_ctrl_out.spark_enable) ? s->v_bus_V : 0.0;
        out->pwm_duty_ecu[pin_ign] = (cl->ctrl_key_run && s->dwell_cmd[k]) ? 1.0 : 0.0;
    }
    out->v_act_ecu_V[HPACT_ETC]      = cl->ctrl_key_run ? s->v_bus_V : 0.0;
    out->pwm_duty_ecu[HPACT_ETC]     = cl->ctrl_key_run ? core_clamp(s->ecu_ctrl_out.etc_duty, -1.0, 1.0) : 0.0;
    out->v_act_ecu_V[HPACT_IACV]     = cl->ctrl_key_run ? s->v_bus_V : 0.0;
    out->pwm_duty_ecu[HPACT_IACV]    = cl->ctrl_key_run ? core_clamp(s->ecu_ctrl_out.iacv_cmd, 0.0, 1.0) : 0.0;
    out->v_act_ecu_V[HPACT_WG]       = cl->ctrl_key_run ? s->v_bus_V : 0.0;
    out->pwm_duty_ecu[HPACT_WG]      = cl->ctrl_key_run ? core_clamp(s->ecu_ctrl_out.wg_cmd, 0.0, 1.0) : 0.0;
    out->v_act_ecu_V[HPACT_SCV]      = cl->ctrl_key_run ? s->v_bus_V : 0.0;
    out->pwm_duty_ecu[HPACT_SCV]     = cl->ctrl_key_run ? core_clamp(s->ecu_ctrl_out.scv_duty, 0.0, 1.0) : 0.0;
    out->v_act_ecu_V[HPACT_LP_PUMP]  = (cl->ctrl_key_run && s->ecu_ctrl_out.lp_pump_duty > 0.1) ? s->v_bus_V : 0.0;
    out->pwm_duty_ecu[HPACT_LP_PUMP] = cl->ctrl_key_run ? core_clamp(s->ecu_ctrl_out.lp_pump_duty, 0.0, 1.0) : 0.0;
    out->v_act_ecu_V[HPACT_STARTER]  = cl->ctrl_key_crank ? s->v_bus_V : 0.0;
    out->pwm_duty_ecu[HPACT_STARTER] = cl->ctrl_key_crank ? 1.0 : 0.0;
    out->v_act_ecu_V[HPACT_PRV]      = cl->ctrl_key_run ? s->v_bus_V : 0.0;
    out->pwm_duty_ecu[HPACT_PRV]     = cl->ctrl_key_run ? core_clamp(s->ecu_ctrl_out.prv_setpoint_pa / 2.5e8, 0.0, 1.0) : 0.0;
}

static void cl_step_fast(SimClosedLoop *cl, double dt_fast)
{
    const SimClSocketBus *cur = &cl->sock_cur;
    SimClSocketBus *nxt       = &cl->sock_next;
    const int n_cyl           = cl->crank_cfg.n_cyl;
    const double rad2deg      = 180.0 / CORE_PI;
    const double deg2rad      = CORE_PI / 180.0;
    double p_max_cyl          = CORE_P_ATM;
    double omega_cur          = cur->omega_crank;
    double tau_pr_Nm, tau_acc_tot, tau_cam_load, tau_ripple, tau_belt;
    double v_fast_sens[HARNESS_SENS_COUNT];
    double v_fast_act[HARNESS_ACT_COUNT];
    double v_ckp_ecu, v_cmp_ecu, v_knock_ecu;
    EcuSocketIn ecu_in;
    int k;

    /* 1. Crankshaft RK4 + Timing Drive + Pulley/Damper (reads latched sock_cur) */
    for (k = 0; k < n_cyl; ++k) {
        if (cur->comb_out[k].p_cyl_pa > p_max_cyl) {
            p_max_cyl = cur->comb_out[k].p_cyl_pa;
        }
    }

    tau_pr_Nm = (omega_cur > 5.0) ? (cur->pr_P_fric_sum_W / omega_cur) : 0.0;
    {
        double tau_pulley_damp = (omega_cur > 1.0)
            ? ((cl->pulley.P_elastomer_W +
                cl->pulley.cfg.c_crank_snout_Nms_rad * cl->pulley.omega_snout_rads * cl->pulley.omega_snout_rads) /
               omega_cur)
            : 0.0;
        tau_acc_tot = tau_pr_Nm + cur->brg_tau_total_Nm + cur->oil_tau_drag_Nm +
                      cur->cool_tau_drag_Nm + cur->fuel_out.tau_drive_drag_Nm +
                      cur->tau_alt_drag_Nm + cur->pcv_out.tau_ac_crank_Nm +
                      cur->tau_bal_drag_Nm +
                      fabs(cur->tau_timing_crank_Nm) + tau_pulley_damp;
    }

    {
        CrankLoadParams ld;
        memset(&ld, 0, sizeof(ld));
        ld.p_atm             = cur->env_out.p_amb_pa;
        ld.p_max_bar         = core_clamp(p_max_cyl * 1.0e-5, 10.0, 140.0);
        ld.fmep_a            = 0.85;
        ld.fmep_b            = 4.0e-3;
        ld.fmep_c            = 0.045;
        ld.fmep_d            = 1.0e-3;
        ld.omega_eps         = 10.0;
        ld.tau_acc0          = 0.5 + tau_acc_tot;
        ld.c_acc             = 0.0;
        ld.tau_brake         = cur->env_out.tau_load_Nm;
        ld.c_visc            = 0.0;
        ld.omega_starter_max = 38.0;
        if (cur->tau_starter_Nm > 0.0 && cur->harness_out.v_act_eng_V[HPACT_STARTER] >= 4.5) {
            double ratio = core_max(1.0 - core_max(omega_cur, 0.0) / 38.0, 0.05);
            ld.starter_engaged = 1;
            ld.tau_stall       = cur->tau_starter_Nm / ratio;
        }
        core_kin_step_rk4(&cl->crank_cfg, &ld, cl_cyl_pressure_cb, cl, dt_fast, &cl->crank);
    }

    tau_cam_load = 0.8 + 0.005 * fabs(cl->timing_drive.omega_cam_rads);
    core_td_step(&cl->timing_drive, cl->crank.theta, cl->crank.omega, tau_cam_load, dt_fast);

    tau_ripple = cl->crank.tau_gas_total * 0.25;
    tau_belt   = cur->cool_tau_drag_Nm + cur->tau_alt_drag_Nm + cur->pcv_out.tau_ac_crank_Nm;
    core_pulley_step(&cl->pulley, tau_ripple, tau_belt, 0.0, dt_fast);

    core_kin_eval_state(&cl->crank_cfg, &cl->vt_params, cur->p_cyl_pa,
                        cur->env_out.p_amb_pa, cl->crank.alpha, &cl->crank, cl->pose);

    cl->crank.n_steps++;
    cl->crank.t_sim = cl->clk.time_s;

    nxt->theta_crank         = cl->crank.theta;
    nxt->omega_crank         = cl->crank.omega;
    nxt->tau_timing_crank_Nm = cl->timing_drive.tau_drive_Nm / core_max(cl->timing_drive.cfg.ratio, 1.0);
    core_bm_step(&cl->bal_mount_cfg, &cl->bal_mount, &cl->crank_cfg, &cl->crank,
                 cl->crank.tau_gas_total + cl->crank.tau_inertia_total, dt_fast);
    nxt->tau_bal_drag_Nm     = cl->bal_mount.tau_bal_drag_Nm;
    nxt->crank_F1_shaking_N  = cl->bal_mount.F_net_y;

    for (k = 0; k < n_cyl; ++k) {
        const CylinderKin *ck = &cl->crank.cyl[k];
        double th_cyc_kin     = cl_wrap_4pi(cl->crank.theta - cl->crank_cfg.fire_offset[k]);
        double th_cam_cyc     = cl->timing_drive.cfg.fault_snapped
            ? cl_wrap_4pi(cl->timing_drive.theta_cam_rad * cl->timing_drive.cfg.ratio - cl->crank_cfg.fire_offset[k])
            : cl_wrap_4pi(th_cyc_kin + cl->timing_drive.phase_error_crank_deg * deg2rad);
        double lift_in = 0.0, lift_ex = 0.0;

        core_valve_kin_eval_lift(th_cam_cyc, cl->vt_params.theta_ivo, cl->vt_params.dur_in,
                                 cl->vt_params.L_max_in, &lift_in, NULL, NULL);
        core_valve_kin_eval_lift(th_cam_cyc, cl->vt_params.theta_evo, cl->vt_params.dur_ex,
                                 cl->vt_params.L_max_ex, &lift_ex, NULL, NULL);

        nxt->V_cyl_m3[k]       = ck->V;
        nxt->dV_dt_m3s[k]      = ck->dV_dth * cl->crank.omega;
        nxt->v_piston_ms[k]    = ck->ds_dth * cl->crank.omega;
        nxt->F_rod_side_N[k]   = ck->F_side;
        nxt->F_pin_load_N[k]   = hypot(ck->F_pin_gx, ck->F_pin_gy);
        nxt->omega_pin_rads[k] = ck->dphi_dth * cl->crank.omega;
        nxt->theta_720_deg[k]  = cl_wrap_720(th_cyc_kin * rad2deg + 360.0);
        nxt->A_int_eff_m2[k]   = core_cyl0d_valve_eff_area(
            cl->vt_n_in_valves > 0 ? cl->vt_n_in_valves : 2,
            cl->vt_d_in_valve_m > 0.0 ? cl->vt_d_in_valve_m : 0.032,
            lift_in, 1.0,
            cl->vt_valve_cd > 0.0 ? cl->vt_valve_cd : 0.55);
        nxt->A_exh_eff_m2[k]   = core_cyl0d_valve_eff_area(
            cl->vt_n_ex_valves > 0 ? cl->vt_n_ex_valves : 2,
            cl->vt_d_ex_valve_m > 0.0 ? cl->vt_d_ex_valve_m : 0.028,
            lift_ex, 1.0,
            cl->vt_valve_cd > 0.0 ? cl->vt_valve_cd : 0.55);
    }

    /* 2. Trigger Wheel (60-2 CKP + CMP) -> VR Coil -> Fast Harness -> Schmitt */
    {
        double th_ckp_front = cur->theta_crank + cl->pulley.theta_snout_rad;
        double om_ckp_front = cur->omega_crank + cl->pulley.omega_snout_rads;
        double th_ckp = fmod(th_ckp_front + cl->tw_ckp.tdc_offset_deg * deg2rad, CORE_TWO_PI);
        double slot_f, frac, dphi_dth;

        if (th_ckp < 0.0) th_ckp += CORE_TWO_PI;
        slot_f = (th_ckp / CORE_TWO_PI) * (double)cl->tw_ckp.n_teeth;
        frac   = slot_f - floor(slot_f);

        core_tw_eval(&cl->tw_ckp, th_ckp_front, om_ckp_front, &nxt->tw_ckp_out);
        dphi_dth = nxt->tw_ckp_out.in_gap ? 0.0 : sin(CORE_TWO_PI * frac);
        nxt->v_vr_ckp_V = core_es_vr_step(&cl->vr_ckp, om_ckp_front, dphi_dth, dt_fast);

        core_tw_eval(&cl->tw_cmp, cl->timing_drive.theta_cam_rad,
                     cl->timing_drive.omega_cam_rads, &nxt->tw_cmp_out);
        nxt->v_hall_cmp_V = nxt->tw_cmp_out.voltage_v;
    }

    memset(v_fast_sens, 0, sizeof(v_fast_sens));
    v_fast_sens[HPIN_CKP]   = cur->v_vr_ckp_V;
    v_fast_sens[HPIN_CMP]   = cur->v_hall_cmp_V;
    v_fast_sens[HPIN_KNOCK] = cur->v_knock_piezo_V;

    v_ckp_ecu = core_harness_eval_fast_sens(&cl->harness, HPIN_CKP, v_fast_sens,
                                            cur->harness_out.v_gnd_offset_V, cur->v_bus_V);
    v_cmp_ecu = core_harness_eval_fast_sens(&cl->harness, HPIN_CMP, v_fast_sens,
                                            cur->harness_out.v_gnd_offset_V, cur->v_bus_V);
    v_knock_ecu = core_harness_eval_fast_sens(&cl->harness, HPIN_KNOCK, v_fast_sens,
                                              cur->harness_out.v_gnd_offset_V, cur->v_bus_V);

    nxt->ckp_dig = core_es_schmitt_step(&cl->schmitt_ckp, v_ckp_ecu);
    nxt->cmp_dig = core_es_schmitt_step(&cl->schmitt_cmp, v_cmp_ecu);
    /* Layer 4 Knock Bandpass + Short-to-VBATT DC-Rail Suppression (zero physical bypass) */
    cl->ecu_knock_dc_V += (dt_fast / 0.005) * (v_knock_ecu - cl->ecu_knock_dc_V);
    if (v_knock_ecu > 11.8) {
        cl->ecu_knock_rail_s += dt_fast;
    } else {
        cl->ecu_knock_rail_s = 0.0;
    }
    {
        double v_knock_hp = v_knock_ecu - cl->ecu_knock_dc_V;
        int rail_short = (cl->ecu_knock_rail_s >= 0.00020 || fabs(cl->ecu_knock_dc_V) > 2.5);
        if (rail_short) {
            cl->acc_1ms_knock_peak_V = 0.0;
        } else if (fabs(v_knock_hp) > cl->acc_1ms_knock_peak_V) {
            cl->acc_1ms_knock_peak_V = fabs(v_knock_hp);
        }
    }

    /* 3. Virtual ECU Foundation (CKP/CMP Sync Capture + Pure 12-bit ADC + 10ms Diag) */
    {
        int is_diesel = (cl->eng_type == ECUC_ENG_CI_DIESEL) ? 1 : 0;
        double mdot_air_s  = (cur->ecu_ctrl_out.m_air_cyl_kg * (double)(n_cyl > 0 ? n_cyl : 1)) *
                             (core_max(cur->ecu_rpm_filt, 0.0) / 120.0);
        double mdot_fuel_s = (cur->ecu_ctrl_out.m_fuel_cmd_kg * (double)(n_cyl > 0 ? n_cyl : 1)) *
                             (core_max(cur->ecu_rpm_filt, 0.0) / 120.0);
        if (cl->ign_pri_hold_s > 0.0) {
            cl->ign_pri_hold_s = core_max(0.0, cl->ign_pri_hold_s - dt_fast);
        }
        if (cl->inj_ckt_hold_s > 0.0) {
            cl->inj_ckt_hold_s = core_max(0.0, cl->inj_ckt_hold_s - dt_fast);
        }

        memset(&ecu_in, 0, sizeof(ecu_in));
        ecu_in.ckp_dig = cur->ckp_dig;
        ecu_in.cmp_dig = cur->cmp_dig;
        ecu_in.adc_raw[ECU_ADC_MAP]     = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_MAP],     5.0);
        ecu_in.adc_raw[ECU_ADC_TPS1]    = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_TPS1],    5.0);
        ecu_in.adc_raw[ECU_ADC_TPS2]    = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_TPS2],    5.0);
        ecu_in.adc_raw[ECU_ADC_CLT]     = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_CLT],     5.0);
        ecu_in.adc_raw[ECU_ADC_IAT]     = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_IAT],     5.0);
        ecu_in.adc_raw[ECU_ADC_VBATT]   = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_VBATT],   5.0);
        ecu_in.adc_raw[ECU_ADC_O2]      = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_O2],      5.0);
        ecu_in.adc_raw[ECU_ADC_OIL_P]   = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_OIL_P],   5.0);
        ecu_in.adc_raw[ECU_ADC_RAIL_P]  = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_RAIL_P],  5.0);
        ecu_in.adc_raw[ECU_ADC_BOOST_P] = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_BOOST_P], 5.0);
        ecu_in.adc_raw[ECU_ADC_DPF_DP]  = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_DPF_DP],  5.0);
        ecu_in.adc_raw[ECU_ADC_APP1]    = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_APP1],    5.0);
        ecu_in.adc_raw[ECU_ADC_APP2]    = cl_quantize_12bit(cur->harness_out.v_sens_ecu_V[HPIN_APP2],    5.0);
        ecu_in.adc_raw[ECU_ADC_KNOCK]   = cl_quantize_12bit(core_clamp(v_knock_ecu, 0.0, 5.0),           5.0);
        ecu_in.kick_wdt = cl->ecu_kick_wdt;
        ecu_in.diag_en_mask = ECU_DIAG_EN_O2 | ECU_DIAG_EN_RAIL | ECU_DIAG_EN_OIL |
                              ECU_DIAG_EN_OVERHEAT | ECU_DIAG_EN_BOOST | ECU_DIAG_EN_INJ |
                              ECU_DIAG_EN_APP | (is_diesel ? ECU_DIAG_EN_DPF : ECU_DIAG_EN_IGN);
        ecu_in.is_diesel        = is_diesel;
        ecu_in.ign_shunt_fault  = (cl->ign_pri_hold_s > 0.0) ? 1 : 0;
        ecu_in.inj_shunt_fault  = (cl->inj_ckt_hold_s > 0.0) ? 1 : 0;
        ecu_in.v_ign_shunt_V    = cur->harness_out.i_act_eng_A[HPACT_IGN1] * 0.05;
        ecu_in.v_inj_shunt_V    = cur->harness_out.i_act_eng_A[HPACT_INJ1] * 0.10;
        ecu_in.p_rail_tgt_pa    = cur->ecu_ctrl_out.p_rail_tgt_pa;
        ecu_in.etc_target_frac  = cur->ecu_ctrl_out.etc_cmd;
        ecu_in.etc_duty_cmd     = cur->ecu_ctrl_out.etc_duty;
        ecu_in.mdot_exh_est_kgs = mdot_air_s + mdot_fuel_s;
    }

    if (cl->ctrl_key_run) {
        core_ecu_step(&cl->ecu_fnd, &ecu_in, dt_fast);
    }
    nxt->ecu_fnd_out            = cl->ecu_fnd.out;
    nxt->ecu_sync_omega_rads    = cl->ecu_fnd.sync.omega_crank_rads;
    nxt->ecu_sync_last_edge_t_s = cl->ecu_fnd.sync.last_edge_t_s;
    nxt->ecu_cpu_time_s         = cl->ecu_fnd.cpu.sim_time_s;
    nxt->ecu_sync_tooth_idx     = cl->ecu_fnd.sync.tooth_idx;
    if (cl->ctrl_key_run && cl->ecu_fnd.out.sync_mode != ECU_SYNC_NONE) {
        cl->acc_1ms_ecu_rpm_sum += cl->ecu_fnd.out.rpm;
        cl->acc_1ms_ecu_rpm_cnt += 1;
    } else {
        cl->acc_1ms_ecu_rpm_sum = 0.0;
        cl->acc_1ms_ecu_rpm_cnt = 0;
    }

    /* 4. ECU Sequential Firing Angle Scheduler (only uses latched ECU-decoded angle & speed) */
    if (cl->ctrl_key_run && cur->ecu_fnd_out.sync_mode == ECU_SYNC_FULL_720) {
        double ecu_omega = cur->ecu_sync_omega_rads;
        double dt_edge   = cur->ecu_cpu_time_s - cur->ecu_sync_last_edge_t_s;
        double deg_tooth = 360.0 / (double)(cl->ecu_fnd.cfg.teeth_total > 0 ? cl->ecu_fnd.cfg.teeth_total : 60);
        double max_ext   = (cur->ecu_sync_tooth_idx >= (cl->ecu_fnd.cfg.teeth_total - cl->ecu_fnd.cfg.teeth_missing - 1))
                           ? (deg_tooth * (double)(cl->ecu_fnd.cfg.teeth_missing + 1) - 0.05)
                           : (deg_tooth - 0.05);
        double deg_ext   = core_clamp(core_max(dt_edge, 0.0) * ecu_omega * rad2deg, 0.0, max_ext);
        double deg_interp = cur->ecu_fnd_out.crank_angle_deg + deg_ext;
        double th_ecu_master_deg = cl_wrap_720(deg_interp + (360.0 - cl->ecu_ctrl.cfg.ckp_tdc_offset_deg));
        double deg_per_s = core_max(ecu_omega * rad2deg, 100.0);
        double cyc_max_s = 1.6 * (360.0 / deg_per_s); /* <= 80% of 720-deg cycle */

        for (k = 0; k < n_cyl; ++k) {
            double fire_deg  = cl->ecu_ctrl.cfg.fire_offset_deg[k];
            double th_ecu_k  = cl_wrap_720(th_ecu_master_deg - fire_deg + 360.0);
            double th_spk    = 360.0 - cur->ecu_ctrl_out.ign_adv_deg;
            double dwl_deg   = core_clamp(cur->ecu_ctrl_out.dwell_s * 1.10 * deg_per_s, 3.0, 75.0);
            double dwl_start = th_spk - dwl_deg;
            double soi_deg   = (cl->eng_type == ECUC_ENG_CI_DIESEL) ? 350.0 : 40.0;

            /* Stateful monotonic ignition dwell & spark-fire sequencer */
            int32_t ig_st = cur->ign_seq_state[k];
            double  dw_t  = cur->ign_dwell_time_s[k];
            int32_t dw_c  = 0;

            if (!cur->ecu_ctrl_out.spark_enable) {
                ig_st = 0;
                dw_t  = 0.0;
                dw_c  = 0;
            } else if (ig_st == 0) {
                if (th_ecu_k >= dwl_start && th_ecu_k < th_spk) {
                    ig_st = 1;
                    dw_t  = dt_fast;
                    dw_c  = 1;
                }
            } else if (ig_st == 1) {
                dw_t += dt_fast;
                if ((th_ecu_k >= th_spk && th_ecu_k < th_spk + 45.0) || dw_t >= 0.012) {
                    ig_st = 2;
                    dw_t  = 0.0;
                    dw_c  = 0;
                } else {
                    dw_c  = 1;
                }
            } else {
                if (th_ecu_k >= 420.0 && th_ecu_k < 600.0) {
                    ig_st = 0;
                }
                dw_t = 0.0;
                dw_c = 0;
            }
            nxt->ign_seq_state[k]    = ig_st;
            nxt->ign_dwell_time_s[k] = dw_t;
            nxt->dwell_cmd[k]        = dw_c;

            /* Stateful monotonic fuel injection sequencer */
            int32_t ij_st = cur->inj_seq_state[k];
            double  ij_t  = cur->inj_open_time_s[k];
            int32_t ij_c  = 0;
            double  pw_tgt = core_clamp(cur->ecu_ctrl_out.inj_pw_s, 0.0, cyc_max_s);

            if (cur->ecu_ctrl_out.m_fuel_cmd_kg <= 1.0e-9 || pw_tgt <= 0.0) {
                ij_st = 0;
                ij_t  = 0.0;
                ij_c  = 0;
            } else if (ij_st == 0) {
                if (th_ecu_k >= soi_deg && th_ecu_k < soi_deg + 45.0) {
                    ij_st = 1;
                    ij_t  = dt_fast;
                    ij_c  = 1;
                }
            } else if (ij_st == 1) {
                ij_t += dt_fast;
                if (ij_t >= pw_tgt) {
                    ij_st = 2;
                    ij_t  = 0.0;
                    ij_c  = 0;
                } else {
                    ij_c  = 1;
                }
            } else {
                if (th_ecu_k >= 540.0 && th_ecu_k < 700.0) {
                    ij_st = 0;
                }
                ij_t = 0.0;
                ij_c = 0;
            }
            nxt->inj_seq_state[k]   = ij_st;
            nxt->inj_open_time_s[k] = ij_t;
            nxt->inj_cmd[k]         = ij_c;
        }
    } else {
        for (k = 0; k < n_cyl; ++k) {
            nxt->dwell_cmd[k]        = 0;
            nxt->inj_cmd[k]          = 0;
            nxt->ign_seq_state[k]    = 0;
            nxt->inj_seq_state[k]    = 0;
            nxt->ign_dwell_time_s[k] = 0.0;
            nxt->inj_open_time_s[k]  = 0.0;
        }
    }

    /* 5. Fast Actuator Harness + Ignition L/R + Injector Driver + In-Cylinder Combustion */
    memset(v_fast_act, 0, sizeof(v_fast_act));
    for (k = 0; k < n_cyl && k < 16; ++k) {
        int pin_inj = core_harness_inj_pin(k);
        int pin_ign = core_harness_ign_pin(k);
        v_fast_act[pin_inj] = (cl->ctrl_key_run && cur->ecu_ctrl_out.m_fuel_cmd_kg > 0.0) ? cur->v_bus_V : 0.0;
        v_fast_act[pin_ign] = (cl->ctrl_key_run && cur->ecu_ctrl_out.spark_enable) ? cur->v_bus_V : 0.0;
    }

    {
        double rho_fuel = core_max(cl->fuel.cfg.fuel.rho_kg_m3, 500.0);
        double p_rail   = core_max(cur->fuel_out.p_rail_pa, 0.0);
        double p_ref    = core_max(cl->ecu_ctrl.cfg.p_rail_ref_pa, 1.0e4);
        double mdot_rated = cl->ecu_ctrl.cfg.inj_flow_ref_kgs * sqrt(p_rail / p_ref);
        double deliv_scale = (p_rail > 0.5e5) ? 1.0 : core_clamp(p_rail / 0.5e5, 0.0, 1.0);
        double T_int_cyl = cur->env_out.T_amb_K +
                           cl->intercooler_bypass * core_max(cur->exh_out.T_comp_out_K - cur->env_out.T_amb_K, 0.0);

        if (cl->fuel.cfg.fault_lp_dead && p_rail < 0.1e5) {
            deliv_scale = 0.0;
        }

        for (k = 0; k < n_cyl; ++k) {
            IgnitionSocketIn ign_in;
            CombSocketIn comb_in;
            double mdot_req_k, mdot_deliv_k;
            double mdot_gk = 0.0;
            double v_inj_k = 0.0, v_ign_k = 0.0;
            int inj_cmd_k = 0, dwl_cmd_k = 0;

            core_harness_eval_fast_act(&cl->harness, core_harness_inj_pin(k), v_fast_act,
                                       cur->inj_cmd[k], cur->harness_out.v_gnd_offset_V,
                                       cur->v_bus_V, &v_inj_k, &inj_cmd_k);
            core_harness_eval_fast_act(&cl->harness, core_harness_ign_pin(k), v_fast_act,
                                       cur->dwell_cmd[k], cur->harness_out.v_gnd_offset_V,
                                       cur->v_bus_V, &v_ign_k, &dwl_cmd_k);

            ign_in.v_bus_V   = v_ign_k;
            ign_in.p_cyl_pa  = cur->comb_out[k].p_cyl_pa;
            ign_in.T_cyl_K   = cur->comb_out[k].T_cyl_K;
            ign_in.dwell_cmd = dwl_cmd_k;
            core_ign_step(&cl->ign_coil[k], &ign_in, dt_fast);
            nxt->ign_out[k] = cl->ign_coil[k].out;

            core_es_inj_step(&cl->inj_drv[k], v_inj_k, inj_cmd_k, dt_fast);
            nxt->inj_needle_open[k] = cl->inj_drv[k].needle_open;
            nxt->inj_current_A[k]   = cl->inj_drv[k].i_inj_A;

            /* Actuator Electrical Circuit Diagnostics (ECU driver shunt feedback) */
            if (cl->ctrl_key_run && cur->omega_crank > 30.0) {
                int is_diesel = (cl->eng_type == ECUC_ENG_CI_DIESEL) ? 1 : 0;
                if (!is_diesel && cur->ecu_ctrl_out.spark_enable && cur->ecu_ctrl_out.dwell_s >= 0.0015) {
                    if ((cur->dwell_cmd[k] && cur->ign_dwell_time_s[k] >= 0.0012 && nxt->ign_out[k].I_pri_A < 0.30) ||
                        (cur->ign_seq_state[k] == 0 && !cur->dwell_cmd[k] && nxt->ign_out[k].I_pri_A > 1.5)) {
                        cl->ign_pri_hold_s = 0.35;
                    }
                }
                double min_pw_inj   = is_diesel ? 0.00035 : 0.0012;
                double min_open_inj = is_diesel ? 0.00025 : 0.0010;
                if (cur->ecu_ctrl_out.m_fuel_cmd_kg > 0.0 && cur->ecu_ctrl_out.inj_pw_s >= min_pw_inj) {
                    double i_min_inj = is_diesel ? 2.0 : 0.40;
                    /* Off-state overcurrent needs persistence beyond the
                     * flyback decay: at high rpm/long PW the sequencer
                     * re-arms (state 0) while coil current is still
                     * decaying through the clamp, which is not a short.
                     * A real short-to-Vbatt sustains current >> 1.5 ms. */
                    if (cur->inj_seq_state[k] == 0 && cur->inj_cmd[k] == 0 &&
                        nxt->inj_current_A[k] > 0.45) {
                        cl->inj_off_diag_s[k] += dt_fast;
                    } else {
                        cl->inj_off_diag_s[k] = 0.0;
                    }
                    if ((cur->inj_cmd[k] && cur->inj_open_time_s[k] >= min_open_inj && nxt->inj_current_A[k] < i_min_inj) ||
                        cl->inj_off_diag_s[k] > 0.0015) {
                        cl->inj_ckt_hold_s = 0.35;
                    }
                }
            }

            mdot_req_k   = cl->inj_drv[k].needle_open * mdot_rated;
            mdot_deliv_k = mdot_req_k * deliv_scale;
            nxt->mdot_fuel_cmd_inst_kgs[k] = mdot_deliv_k;

            cl->acc_1ms_fuel_inj_m3       += (mdot_req_k / rho_fuel) * dt_fast;
            cl->acc_1ms_fuel_delivered_kg += mdot_deliv_k * dt_fast;
            cl->acc_10ms_fuel_kg          += mdot_deliv_k * dt_fast;

            memset(&comb_in, 0, sizeof(comb_in));
            comb_in.theta_720_deg    = cur->theta_720_deg[k];
            comb_in.omega_crank_rads = cur->omega_crank;
            comb_in.V_cyl_m3         = cur->V_cyl_m3[k];
            comb_in.dV_dt_m3s        = cur->dV_dt_m3s[k];
            comb_in.A_int_eff_m2     = cur->A_int_eff_m2[k];
            comb_in.A_exh_eff_m2     = cur->A_exh_eff_m2[k];
            if (cl->enable_1d_euler) {
                comb_in.p_int_pa     = cur->p_port_in_pa[k];
                comb_in.T_int_K      = cur->T_port_in_K[k];
                comb_in.p_exh_pa     = cur->p_port_ex_pa[k];
                comb_in.T_exh_port_K = cur->T_port_ex_K[k];
            } else {
                comb_in.p_int_pa     = cur->intake_out.p_man_pa;
                comb_in.T_int_K      = T_int_cyl;
                comb_in.p_exh_pa     = cur->exh_out.p_exh_man_pa;
                comb_in.T_exh_port_K = core_max(cur->exh_T_avg_K, 300.0);
            }
            comb_in.T_wall_K         = cur->bh_out.T_head_K;
            /* M10 X-tau (Aquino) PFI wall wetting, mass-conserving:
             * dm_film/dt = X*mdot_inj - m_film/tau;
             * mdot_cyl = (1-X)*mdot_inj + m_film/tau (exact integral in
             * core_ecu_aquino_step: m_cyl + dm_film == mdot_inj*dt).
             * Bypassed for GDI/CI (direct injection, no port film). */
            if (cl->eng_type == ECUC_ENG_SI_GASOLINE &&
                cl->fuel.cfg.sys_type == FUEL_SYS_PORT_EFI &&
                cl->ww_x > 0.0 && cl->ww_tau_s > 0.0) {
                double m_vap_kg = core_ecu_aquino_step(&cl->m_film_kg[k],
                                                       cur->mdot_fuel_cmd_inst_kgs[k],
                                                       cl->ww_x, cl->ww_tau_s,
                                                       dt_fast);
                cl->m_port_vap_kg[k] += m_vap_kg;
                if (comb_in.A_int_eff_m2 > 0.0 && comb_in.A_exh_eff_m2 <= 1.0e-9 &&
                    comb_in.p_int_pa > cur->comb_out[k].p_cyl_pa && dt_fast > 0.0) {
                    double sweep_frac = core_clamp(dt_fast / 0.0002, 0.0, 1.0);
                    double dm_in = cl->m_port_vap_kg[k] * sweep_frac;
                    cl->m_port_vap_kg[k] -= dm_in;
                    comb_in.mdot_fuel_in_kgs = dm_in / dt_fast;
                } else {
                    comb_in.mdot_fuel_in_kgs = 0.0;
                }
            } else {
                cl->m_film_kg[k] = 0.0;
                cl->m_port_vap_kg[k] = 0.0;
                comb_in.mdot_fuel_in_kgs = cur->mdot_fuel_cmd_inst_kgs[k];
            }
            if (cur->bh_out.gasket_blown_flag && cur->bh_out.gasket_leak_area_m2 > 0.0) {
                double A_gk = cur->bh_out.gasket_leak_area_m2 / (double)(n_cyl > 0 ? n_cyl : 1);
                double p_cool_abs = cur->env_out.p_amb_pa + cur->cool_p_cap_gauge_pa;
                mdot_gk = core_pipe1d_orifice_mdot(0.65 * A_gk, cur->comb_out[k].p_cyl_pa,
                                                   core_max(cur->comb_out[k].T_cyl_K, CORE_T_MIN),
                                                   p_cool_abs, 1.32, CORE_R_AIR);
                cl->acc_10ms_gasket_heat_J += mdot_gk * 1005.0 *
                    core_max(cur->comb_out[k].T_cyl_K - cur->cool_T_eng_K, 0.0) * dt_fast;
            }
            comb_in.mdot_blowby_kgs  = cur->pr_out[k].mdot_blowby_kgs + mdot_gk;
            comb_in.spark_fired      = cur->ign_out[k].spark_fired;

            core_comb_step(&cl->comb[k], &comb_in, dt_fast);
            nxt->comb_out[k] = cl->comb[k].out;
            nxt->p_cyl_pa[k] = cl->comb[k].out.p_cyl_pa;
            nxt->T_cyl_K[k]  = cl->comb[k].out.T_cyl_K;

            cl->acc_10ms_hc_kg += cl->comb[k].out.mdot_hc_exh_kgs * dt_fast;
            cl->acc_1ms_cyl_int_kg += cl->comb[k].out.mdot_int_kgs * dt_fast;
            cl->acc_1ms_cyl_exh_kg += cl->comb[k].out.mdot_exh_kgs * dt_fast;
            cl->acc_1d_int_kg[k]   += cl->comb[k].out.mdot_int_kgs * dt_fast;
            cl->acc_1d_exh_kg[k]   += cl->comb[k].out.mdot_exh_kgs * dt_fast;
            if (cl->comb[k].out.mdot_exh_kgs > 0.0) {
                cl->acc_1ms_cyl_exh_enthalpy += cl->comb[k].out.mdot_exh_kgs *
                                                cl->comb[k].out.T_exh_out_K * dt_fast;
            }
            cl->acc_10ms_comb_head_J   += cl->comb[k].out.Q_to_head_W * dt_fast;
            cl->acc_10ms_comb_piston_J += cl->comb[k].out.Q_to_piston_W * dt_fast;
            cl->acc_10ms_comb_liner_J  += cl->comb[k].out.Q_to_liner_W * dt_fast;
            if (cl->comb[k].out.F_knock_impact_N > cl->acc_1ms_knock_impact_peak_N) {
                cl->acc_1ms_knock_impact_peak_N = cl->comb[k].out.F_knock_impact_N;
            }
            if (cl->comb[k].out.F_knock_impact_N > cl->acc_10ms_knock_impact_peak_N) {
                cl->acc_10ms_knock_impact_peak_N = cl->comb[k].out.F_knock_impact_N;
            }
        }
    }

    /* 6. Piezo Knock Sensor */
    {
        double f_knock = cur->bh_out.a_knock_sensor_ms2 * cl->block_head.cfg.m_struct_eff_kg +
                         cl->acc_1ms_knock_impact_peak_N;
        nxt->v_knock_piezo_V = core_es_piezo_step(&cl->piezo_knock, f_knock, dt_fast);
    }
}

static void cl_init_1d_runners(SimClosedLoop *cl)
{
    int k;
    int n_cyl = cl->crank_cfg.n_cyl;
    double p_in0 = core_clamp(cl->sock_next.intake_out.p_man_pa, 18000.0, 350000.0);
    double T_in0 = core_clamp(cl->env.out.T_amb_K +
                              cl->intercooler_bypass * core_max(cl->sock_next.exh_out.T_comp_out_K - cl->env.out.T_amb_K, 0.0),
                              CORE_T_MIN, 600.0);
    double p_ex0 = core_clamp(cl->sock_next.exh_out.p_exh_man_pa, 50000.0, 450000.0);
    double T_ex0 = core_clamp(cl->sock_next.exh_T_avg_K, CORE_T_MIN, 1600.0);

    for (k = 0; k < n_cyl && k < KIN_MAX_CYL; ++k) {
        Pipe1D *pin = &cl->pipe_in[k];
        Pipe1D *pex = &cl->pipe_ex[k];
        double cp_in, cp_ex;

        init_runner_pipe(pin,
                         cl->run_in_length_m > 0.0 ? cl->run_in_length_m : 0.35,
                         cl->run_in_diam_m > 0.0 ? cl->run_in_diam_m : 0.044,
                         cl->run_in_n_cells >= PIPE_MIN_RUNNER_CELLS ? cl->run_in_n_cells : 8,
                         p_in0, T_in0, CORE_GAMMA_AIR, CORE_R_AIR);
        pin->roughness       = cl->run_in_roughness_m;
        pin->T_wall          = (cl->run_in_wall_temp_K > 200.0) ? cl->run_in_wall_temp_K : 330.0;
        pin->enable_friction = cl->run_in_en_fric;
        pin->enable_wall_ht  = cl->run_in_en_ht;
        cp_in = pin->gamma * pin->R_gas / (pin->gamma - 1.0);
        pin->bc_lo.type       = BC_RESERVOIR;
        pin->bc_lo.dir        = +1;
        pin->bc_lo.reflective = 1;
        pin->bc_lo.p0         = p_in0;
        pin->bc_lo.T0         = T_in0;
        pin->bc_hi.type       = BC_VALVE;
        pin->bc_hi.dir        = -1;
        pin->bc_hi.valve_mdot = 0.0;
        pin->bc_hi.valve_h0   = cp_in * T_in0;

        init_runner_pipe(pex,
                         cl->run_ex_length_m > 0.0 ? cl->run_ex_length_m : 0.45,
                         cl->run_ex_diam_m > 0.0 ? cl->run_ex_diam_m : 0.040,
                         cl->run_ex_n_cells >= PIPE_MIN_RUNNER_CELLS ? cl->run_ex_n_cells : 8,
                         p_ex0, T_ex0, 1.335, 287.0);
        pex->roughness       = cl->run_ex_roughness_m;
        pex->T_wall          = (cl->run_ex_wall_temp_K > 200.0) ? cl->run_ex_wall_temp_K : 600.0;
        pex->enable_friction = cl->run_ex_en_fric;
        pex->enable_wall_ht  = cl->run_ex_en_ht;
        cp_ex = pex->gamma * pex->R_gas / (pex->gamma - 1.0);
        pex->bc_lo.type       = BC_VALVE;
        pex->bc_lo.dir        = +1;
        pex->bc_lo.valve_mdot = 0.0;
        pex->bc_lo.valve_h0   = cp_ex * T_ex0;
        pex->bc_hi.type       = BC_OUTLET;
        pex->bc_hi.dir        = -1;
        pex->bc_hi.p_amb      = p_ex0;
        pex->bc_hi.T_amb      = T_ex0;

        cl->sock_next.p_port_in_pa[k] = p_in0;
        cl->sock_next.T_port_in_K[k]  = T_in0;
        cl->sock_next.p_port_ex_pa[k] = p_ex0;
        cl->sock_next.T_port_ex_K[k]  = T_ex0;
        cl->sock_cur.p_port_in_pa[k]  = p_in0;
        cl->sock_cur.T_port_in_K[k]   = T_in0;
        cl->sock_cur.p_port_ex_pa[k]  = p_ex0;
        cl->sock_cur.T_port_ex_K[k]   = T_ex0;
    }

    cl->sock_next.runner_in_dp_pa           = 0.0;
    cl->sock_next.runner_ex_dp_pa           = 0.0;
    cl->sock_next.exhaust_collector_wave_pa = 0.0;
    cl->sock_cur.runner_in_dp_pa            = 0.0;
    cl->sock_cur.runner_ex_dp_pa            = 0.0;
    cl->sock_cur.exhaust_collector_wave_pa  = 0.0;

    cl->run_adaptive_reduced     = 0;
    cl->acc_1ms_runner_in_kg     = 0.0;
    cl->acc_1ms_runner_ex_kg     = 0.0;
    cl->acc_1ms_runner_ex_pos_kg = 0.0;
    cl->acc_1ms_runner_ex_mT     = 0.0;
    cl->acc_10ms_runner_ex_kg    = 0.0;
    cl->acc_10ms_runner_ex_pos_kg = 0.0;
    cl->acc_10ms_runner_ex_mT    = 0.0;
    cl->exh_col_dc_pa            = 0.0;
    cl->runner_win_in_min_pa     = p_in0;
    cl->runner_win_in_max_pa     = p_in0;
    cl->runner_win_ex_min_pa     = p_ex0;
    cl->runner_win_ex_max_pa     = p_ex0;
    cl->runner_prev_in_dp_pa     = 0.0;
    cl->runner_prev_ex_dp_pa     = 0.0;
    cl->runner_win_cnt           = 0;
    for (k = 0; k < KIN_MAX_CYL; ++k) {
        cl->p_cyl_win_start[k] = cl->sock_next.p_cyl_pa[k];
        cl->T_cyl_win_start[k] = cl->sock_next.T_cyl_K[k];
        cl->V_cyl_win_start[k] = cl->sock_next.V_cyl_m3[k];
        cl->p_port_in_1d_pa[k] = cl->sock_next.p_port_in_pa[k];
        cl->p_port_ex_1d_pa[k] = cl->sock_next.p_port_ex_pa[k];
        cl->acc_1d_int_kg[k]   = 0.0;
        cl->acc_1d_exh_kg[k]   = 0.0;
    }
}

static void step_pipe_cfl_substeps(Pipe1D *p, double dt_total, double t_base,
                                   double cfl_target, int max_substeps, uint32_t *flags_out)
{
    double dt_rem = dt_total;
    double t_sub  = t_base;
    int sub;

    if (max_substeps < 8) max_substeps = 8;
    if (max_substeps > 64) max_substeps = 64;
    if (cfl_target < 0.10) cfl_target = 0.10;
    if (cfl_target > 0.95) cfl_target = 0.95;

    for (sub = 0; sub < max_substeps && dt_rem > 1.0e-12; ++sub) {
        double dt_cfl = pipe1d_fast_dt(p, cfl_target);
        double dt_sub;
        if (!isfinite(dt_cfl) || dt_cfl <= 1.0e-12 || dt_cfl >= dt_rem) {
            dt_sub = dt_rem;
        } else if (sub == max_substeps - 1) {
            double dt_ceil = dt_cfl * (0.95 / cfl_target);
            if (flags_out && dt_rem > dt_ceil) {
                *flags_out |= SIM_WARN_CFL_SAT;
            }
            dt_sub = core_min(dt_rem, dt_ceil);
        } else {
            int rem_slots = max_substeps - sub;
            int n_div = (int)ceil(dt_rem / dt_cfl);
            dt_sub = (n_div <= rem_slots)
                     ? (dt_rem / (double)(n_div > 0 ? n_div : 1))
                     : dt_cfl;
        }
        if (core_pipe1d_step(p, dt_sub, t_sub) != 0 && flags_out) {
            *flags_out |= SIM_ERR_NAN;
        }
        t_sub  += dt_sub;
        dt_rem -= dt_sub;
    }
}

/* M10 deterministic adaptive runner resolution: 8 -> 6 cells ONLY when
 * n_cyl >= 8 AND rpm >= 4500; restore 8 when rpm <= 3800 (hysteresis band
 * 3800..4500 holds current resolution). Decision inputs are n_cyl and
 * crank omega only (plus the hysteresis state itself). Applies only to
 * runners configured at the 8-cell default; other configured counts are
 * left untouched. Remap is conservative FVM (core_pipe1d_remap_cells). */
static void cl_adaptive_runner_cells(SimClosedLoop *cl)
{
    int k;
    int n_cyl = cl->crank_cfg.n_cyl;
    double rpm = fabs(cl->crank.omega) * (30.0 / CORE_PI);
    int target = 0;
    if (n_cyl < 8) {
        return;
    }
    if (!cl->run_adaptive_reduced && rpm >= 4500.0 &&
        cl->run_in_n_cells == 8 && cl->run_ex_n_cells == 8) {
        target = 6;
    } else if (cl->run_adaptive_reduced && rpm <= 3800.0) {
        target = 8;
    } else {
        return;
    }
    for (k = 0; k < n_cyl && k < KIN_MAX_CYL; ++k) {
        if (cl->pipe_in[k].n_cells == 8 || cl->pipe_in[k].n_cells == 6) {
            (void)core_pipe1d_remap_cells(&cl->pipe_in[k], target);
        }
        if (cl->pipe_ex[k].n_cells == 8 || cl->pipe_ex[k].n_cells == 6) {
            (void)core_pipe1d_remap_cells(&cl->pipe_ex[k], target);
        }
    }
    cl->run_adaptive_reduced = (target == 6) ? 1 : 0;
}

static void cl_step_1d_runners(SimClosedLoop *cl, double dt_1d)
{
    const SimClSocketBus *cur = &cl->sock_cur;
    SimClSocketBus *nxt       = &cl->sock_next;
    const int n_cyl           = cl->crank_cfg.n_cyl;
    const double alpha_port   = 1.0; /* M9-B: direct 1D runner cell -> 0D port coupling */
    double p_man_pa    = core_clamp(cur->intake_out.p_man_pa, 12000.0, 400000.0);
    double T_man_K     = core_clamp(cur->env_out.T_amb_K +
                                    cl->intercooler_bypass * core_max(cur->exh_out.T_comp_out_K - cur->env_out.T_amb_K, 0.0),
                                    CORE_T_MIN, 600.0);
    double p_exh_pa    = core_clamp(cur->exh_out.p_exh_man_pa, 50000.0, 600000.0);
    double T_exh_man_K = core_clamp(cur->exh_T_avg_K, cur->env_out.T_amb_K, 1500.0);
    double t_base      = cl->clk.time_s - dt_1d;
    double col_wave_sum = 0.0;
    int k;

    cl_adaptive_runner_cells(cl);

    for (k = 0; k < n_cyl && k < KIN_MAX_CYL; ++k) {
        Pipe1D *pin      = &cl->pipe_in[k];
        Pipe1D *pex      = &cl->pipe_ex[k];
        double T_cyl_k   = core_clamp(nxt->T_cyl_K[k], CORE_T_MIN, 3500.0);
        double mdot_in   = cl->acc_1d_int_kg[k] / dt_1d;
        double mdot_ex   = cl->acc_1d_exh_kg[k] / dt_1d;
        double cp_in     = pin->gamma * pin->R_gas / (pin->gamma - 1.0);
        double cp_ex     = pex->gamma * pex->R_gas / (pex->gamma - 1.0);
        double u_c, p_c, T_c, rho_c, m_cap, m_bc;
        double p_p, T_p, r_col, u_col, p_col, T_col, a_col;

        cl->acc_1d_int_kg[k] = 0.0;
        cl->acc_1d_exh_kg[k] = 0.0;

        /* 1. Intake Runner: exact valve flux from 0D cylinder -> 1D HLLC Euler */
        pin->bc_lo.p0 = p_man_pa;
        pin->bc_lo.T0 = T_man_K;
        pipe_cell_puT(pin, GHI(pin), &u_c, &p_c, &T_c);
        rho_c = p_c / core_max(pin->R_gas * T_c, 1.0);
        m_cap = 0.25 * rho_c * pin->A * pin->dx / dt_1d;
        m_bc  = core_clamp(mdot_in, -m_cap, m_cap);
        pin->bc_hi.valve_mdot = -m_bc;
        pin->bc_hi.valve_h0   = (m_bc >= 0.0)
                                ? (cp_in * T_c + 0.5 * u_c * u_c)
                                : (cp_in * T_cyl_k);

        step_pipe_cfl_substeps(pin, dt_1d, t_base,
                               cl->run_cfl_target > 0.0 ? cl->run_cfl_target : 0.80,
                               cl->run_max_substeps > 0 ? cl->run_max_substeps : 64,
                               &cl->flags);

        pipe_cell_puT(pin, GHI(pin), NULL, &p_p, &T_p);
        if (!isfinite(p_p) || !isfinite(T_p) || p_p <= 0.0 || T_p <= 0.0) {
            cl->flags |= SIM_ERR_NAN;
        } else {
            double p_in_new = core_clamp(p_p, 8000.0, 500000.0);
            double T_in_new = core_clamp(T_p, CORE_T_MIN, 1200.0);
            cl->p_port_in_1d_pa[k] += alpha_port * (p_in_new - cl->p_port_in_1d_pa[k]);
            nxt->p_port_in_pa[k]    = cl->p_port_in_1d_pa[k];
            nxt->T_port_in_K[k]     = cur->T_port_in_K[k] + alpha_port * (T_in_new - cur->T_port_in_K[k]);
        }

        /* 2. Exhaust Runner: exact blowdown flux from 0D cylinder -> 1D HLLC Euler */
        pex->bc_hi.p_amb = p_exh_pa;
        pex->bc_hi.T_amb = T_exh_man_K;
        pipe_cell_puT(pex, GLO(pex), &u_c, &p_c, &T_c);
        rho_c = p_c / core_max(pex->R_gas * T_c, 1.0);
        m_cap = 0.25 * rho_c * pex->A * pex->dx / dt_1d;
        m_bc  = core_clamp(mdot_ex, -m_cap, m_cap);
        pex->bc_lo.valve_mdot = m_bc;
        pex->bc_lo.valve_h0   = (m_bc >= 0.0)
                                ? (cp_ex * T_cyl_k)
                                : (cp_ex * T_c + 0.5 * u_c * u_c);

        step_pipe_cfl_substeps(pex, dt_1d, t_base,
                               cl->run_cfl_target > 0.0 ? cl->run_cfl_target : 0.80,
                               cl->run_max_substeps > 0 ? cl->run_max_substeps : 64,
                               &cl->flags);

        pipe_cell_puT(pex, GLO(pex), NULL, &p_p, &T_p);
        if (!isfinite(p_p) || !isfinite(T_p) || p_p <= 0.0 || T_p <= 0.0) {
            cl->flags |= SIM_ERR_NAN;
        } else {
            double p_ex_new = core_clamp(p_p, 20000.0, 800000.0);
            double T_ex_new = core_clamp(T_p, CORE_T_MIN, 2500.0);
            cl->p_port_ex_1d_pa[k] += alpha_port * (p_ex_new - cl->p_port_ex_1d_pa[k]);
            nxt->p_port_ex_pa[k]    = cl->p_port_ex_1d_pa[k];
            nxt->T_port_ex_K[k]     = cur->T_port_ex_K[k] + alpha_port * (T_ex_new - cur->T_port_ex_K[k]);
        }

        /* 3. Exhaust Collector Acoustic Wave (right-running characteristic) */
        core_pipe1d_cell_prim(pex, pex->U, GHI(pex), &r_col, &u_col, &p_col, &T_col, &a_col);
        {
            double bank_gain = (cl->crank_cfg.bank_angle[k] > 0.0) ? 1.08 :
                               ((cl->crank_cfg.bank_angle[k] < 0.0) ? 0.92 : 1.0);
            double wave_k = (p_col - p_exh_pa) + r_col * a_col * u_col;
            col_wave_sum += bank_gain * wave_k;
        }
    }

    {
        double inv_nc = 1.0 / (double)(n_cyl > 0 ? n_cyl : 1);
        double p_col_raw = col_wave_sum * inv_nc + 0.35 * (p_exh_pa - cur->env_out.p_amb_pa);
        cl->exh_col_dc_pa += (dt_1d / 0.060) * (p_col_raw - cl->exh_col_dc_pa);
        nxt->exhaust_collector_wave_pa = p_col_raw - cl->exh_col_dc_pa;
    }

    if (cl->runner_win_cnt == 0) {
        cl->runner_win_in_min_pa = nxt->p_port_in_pa[0];
        cl->runner_win_in_max_pa = nxt->p_port_in_pa[0];
        cl->runner_win_ex_min_pa = nxt->p_port_ex_pa[0];
        cl->runner_win_ex_max_pa = nxt->p_port_ex_pa[0];
    } else {
        cl->runner_win_in_min_pa = core_min(cl->runner_win_in_min_pa, nxt->p_port_in_pa[0]);
        cl->runner_win_in_max_pa = core_max(cl->runner_win_in_max_pa, nxt->p_port_in_pa[0]);
        cl->runner_win_ex_min_pa = core_min(cl->runner_win_ex_min_pa, nxt->p_port_ex_pa[0]);
        cl->runner_win_ex_max_pa = core_max(cl->runner_win_ex_max_pa, nxt->p_port_ex_pa[0]);
    }
    cl->runner_win_cnt++;
    {
        double cur_in_dp = cl->runner_win_in_max_pa - cl->runner_win_in_min_pa;
        double cur_ex_dp = cl->runner_win_ex_max_pa - cl->runner_win_ex_min_pa;
        nxt->runner_in_dp_pa = core_max(cl->runner_prev_in_dp_pa, cur_in_dp);
        nxt->runner_ex_dp_pa = core_max(cl->runner_prev_ex_dp_pa, cur_ex_dp);
        if (cl->runner_win_cnt >= 2000) {
            cl->runner_prev_in_dp_pa = cur_in_dp;
            cl->runner_prev_ex_dp_pa = cur_ex_dp;
            cl->runner_win_cnt       = 0;
        }
    }
}

static void cl_step_med(SimClosedLoop *cl, double dt_med)
{
    const SimClSocketBus *cur = &cl->sock_cur;
    SimClSocketBus *nxt       = &cl->sock_next;
    const int n_cyl           = cl->crank_cfg.n_cyl;
    int k;

    /* 1. Environment Boundary */
    {
        EnvSocketIn env_in;
        memset(&env_in, 0, sizeof(env_in));
        env_in.omega_crank_rads    = cur->omega_crank;
        env_in.dyno_torque_cmd_Nm  = cl->ctrl_dyno_torque_Nm;
        env_in.dyno_omega_tgt_rads = cl->ctrl_dyno_omega_tgt_rads;
        env_in.wind_head_ms        = cl->ctrl_wind_head_ms;
        env_in.clutch_engaged      = cl->ctrl_clutch_engaged;
        core_env_step(&cl->env, &env_in, dt_med);
        nxt->env_out = cl->env.out;
    }

    /* 2. Electrical Power System (Battery, Starter, Alternator, Regulator) */
    {
        double i_ign_sum = 0.0;
        double i_inj_sum = 0.0;
        double i_veh_load;
        int starter_cmd;

        for (k = 0; k < n_cyl; ++k) {
            i_ign_sum += cur->ign_out[k].I_pri_A;
            i_inj_sum += fabs(cur->inj_current_A[k]);
        }
        i_veh_load = (cl->ctrl_key_run ? 3.5 : 0.2) +
                     i_ign_sum + i_inj_sum +
                     cur->fuel_out.I_elec_draw_A +
                     cur->intake_out.I_act_draw_A +
                     cur->pcv_out.I_ac_elec_A +
                     cl->cooling.fan_duty * 12.0;

        starter_cmd = (cl->ctrl_key_crank && cur->harness_out.v_act_eng_V[HPACT_STARTER] >= 4.5) ? 1 : 0;
        core_elec_step(&cl->elec, starter_cmd, cur->omega_crank, i_veh_load, dt_med);

        nxt->v_bus_V         = cl->elec.v_bus_V;
        nxt->tau_starter_Nm  = cl->elec.tau_starter_Nm;
        nxt->tau_alt_drag_Nm = cl->elec.tau_alt_drag_Nm;
        nxt->I_gnd_return_A  = i_veh_load + 0.15 * cl->elec.I_alt_A + 0.05 * cl->elec.I_starter_A;
    }

    /* 3. Intake Air, Throttle, Idle Bypass & Manifold Filling ODE */
    {
        double mdot_cyl_int_avg;
        cl->acc_1ms_runner_in_kg = 0.0;
        mdot_cyl_int_avg = cl->acc_1ms_cyl_int_kg / dt_med;
        double mdot_evap_tot    = cur->pcv_out.mdot_evap_air_kgs + cur->pcv_out.mdot_evap_fuel_kgs;
        double mdot_eng_demand  = mdot_cyl_int_avg - cur->pcv_out.mdot_pcv_kgs -
                                  mdot_evap_tot - cur->exh_out.mdot_egr_kgs;
        IntakeSocketIn in_ia;

        cl->acc_1ms_cyl_int_kg = 0.0;
        memset(&in_ia, 0, sizeof(in_ia));
        in_ia.p_amb_pa            = cur->exh_out.p_boost_pa;
        in_ia.T_amb_K             = cur->env_out.T_amb_K +
                                    cl->intercooler_bypass * core_max(cur->exh_out.T_comp_out_K - cur->env_out.T_amb_K, 0.0);
        in_ia.T_coolant_K         = cur->cool_T_eng_K;
        {
            /* ETC motor supply + signed duty as delivered by harness:
             * open/short-gnd/key-off => v=0 and/or duty=0 => spring limp;
             * short-vbatt => duty forced +1 (full drive). */
            double v_etc  = cur->harness_out.v_act_eng_V[HPACT_ETC];
            double v_iacv = cur->harness_out.v_act_eng_V[HPACT_IACV];
            in_ia.v_bus_V      = v_etc;
            in_ia.throttle_cmd = cur->harness_out.duty_act_eng[HPACT_ETC];
            in_ia.iacv_cmd     = (v_iacv > 4.0) ? cur->harness_out.duty_act_eng[HPACT_IACV] : 0.0;
        }
        in_ia.mdot_eng_demand_kgs = core_max(mdot_eng_demand, 0.0);

        core_intake_step(&cl->intake, &in_ia, dt_med);
        nxt->intake_out = cl->intake.out;
    }

    /* 4. Fuel Delivery Rail Hydraulics */
    {
        FuelSocketIn in_fd;
        double v_lp  = cur->harness_out.v_act_eng_V[HPACT_LP_PUMP];
        double v_scv = cur->harness_out.v_act_eng_V[HPACT_SCV];
        double v_prv = cur->harness_out.v_act_eng_V[HPACT_PRV];
        double d_lp  = cur->harness_out.duty_act_eng[HPACT_LP_PUMP];
        double d_scv = cur->harness_out.duty_act_eng[HPACT_SCV];
        double d_prv = cur->harness_out.duty_act_eng[HPACT_PRV];
        memset(&in_fd, 0, sizeof(in_fd));
        in_fd.omega_drive_rads = cur->omega_crank;
        in_fd.v_bus_V          = cur->v_bus_V;
        if (v_lp >= 10.0) {
            in_fd.lp_pump_duty = d_lp;
        } else if (v_lp > 4.0) {
            in_fd.lp_pump_duty = d_lp * ((v_lp - 4.0) / 6.0);
        } else {
            in_fd.lp_pump_duty = 0.0;
        }
        if (v_scv >= 10.0) {
            in_fd.scv_duty = d_scv;
        } else if (v_scv > 3.0) {
            in_fd.scv_duty = d_scv * ((v_scv - 3.0) / 7.0);
        } else {
            in_fd.scv_duty = 0.0;
        }
        in_fd.prv_setpoint_pa  = (v_prv > 4.0) ? (d_prv * 2.5e8) : 0.0;
        in_fd.Q_inj_demand_m3s = cl->acc_1ms_fuel_inj_m3 / dt_med;
        in_fd.T_fuel_K         = cur->env_out.T_amb_K;

        cl->acc_1ms_fuel_inj_m3 = 0.0;
        core_fuel_step(&cl->fuel, &in_fd, dt_med);
        nxt->fuel_out          = cl->fuel.out;
        nxt->fuel_mdot_avg_kgs = cl->acc_1ms_fuel_delivered_kg / dt_med;
        cl->acc_1ms_fuel_delivered_kg = 0.0;
    }

    /* 5. Exhaust, Turbocharger, Wastegate, EGR & O2/EGT Sensors */
    {
        double mdot_exh_avg, T_exh_inst;
        double T_exh_filt;
        double lam_sum = 0.0;
        ExhaustSocketIn in_ex;

        cl->acc_1ms_runner_ex_kg = 0.0;
        mdot_exh_avg = cl->acc_1ms_cyl_exh_kg / dt_med;
        T_exh_inst   = (cl->acc_1ms_cyl_exh_kg > 1.0e-9)
                       ? (cl->acc_1ms_cyl_exh_enthalpy / cl->acc_1ms_cyl_exh_kg)
                       : cur->exh_T_avg_K;
        T_exh_filt = core_clamp(cur->exh_T_avg_K + 0.15 * (T_exh_inst - cur->exh_T_avg_K),
                                cur->env_out.T_amb_K, 1500.0);

        cl->acc_10ms_exh_kg         += cl->acc_1ms_cyl_exh_kg;
        cl->acc_10ms_exh_enthalpy   += cl->acc_1ms_cyl_exh_enthalpy;
        cl->acc_1ms_cyl_exh_kg         = 0.0;
        cl->acc_1ms_cyl_exh_enthalpy   = 0.0;
        cl->acc_1ms_runner_ex_pos_kg   = 0.0;
        cl->acc_1ms_runner_ex_mT       = 0.0;

        for (k = 0; k < n_cyl; ++k) {
            lam_sum += cur->comb_out[k].lambda_actual;
        }
        nxt->comb_lambda_avg = lam_sum / (double)(n_cyl > 0 ? n_cyl : 1);
        nxt->exh_T_avg_K     = T_exh_filt;
        nxt->exh_mdot_avg_kgs = mdot_exh_avg;

        memset(&in_ex, 0, sizeof(in_ex));
        in_ex.p_amb_pa        = cur->env_out.p_amb_pa; /* DPF dp enters downstream, not via p_amb */
        in_ex.dp_dpf_pa       = cur->smoke_out.dp_dpf_pa;
        in_ex.T_amb_K         = cur->env_out.T_amb_K;
        in_ex.p_intake_man_pa = cur->intake_out.p_man_pa;
        in_ex.T_coolant_K     = cur->cool_T_eng_K;
        in_ex.mdot_comp_kgs   = cur->intake_out.mdot_maf_kgs;
        in_ex.mdot_exh_kgs    = mdot_exh_avg;
        in_ex.T_exh_K         = T_exh_filt;
        in_ex.lambda_actual   = cur->comb_lambda_avg;
        {
            double v_wg = cur->harness_out.v_act_eng_V[HPACT_WG];
            in_ex.wg_cmd = (v_wg > 4.0) ? cur->harness_out.duty_act_eng[HPACT_WG] : 0.0;
        }
        in_ex.egr_cmd         = cl->ctrl_key_run ? cur->ecu_ctrl_out.egr_cmd : 0.0;

        core_exh_step(&cl->exh, &in_ex, dt_med);
        nxt->exh_out = cl->exh.out;
    }

    /* 6. Piston, Rings, Blow-by & Wrist Pin Friction */
    {
        double bb_sum = 0.0, oil_b_sum = 0.0, p_fric_sum = 0.0;
        double oil_avail = core_clamp(cur->oil_p_gallery_pa / 0.8e5, 0.0, 1.0);

        for (k = 0; k < n_cyl; ++k) {
            PistonRingSocketIn in_pr;
            memset(&in_pr, 0, sizeof(in_pr));
            in_pr.p_cyl_pa       = cur->comb_out[k].p_cyl_pa;
            in_pr.T_cyl_K        = cur->comb_out[k].T_cyl_K;
            in_pr.p_crankcase_pa = cur->pcv_out.p_crankcase_pa;
            in_pr.v_piston_ms    = cur->v_piston_ms[k];
            in_pr.F_rod_side_N   = cur->F_rod_side_N[k];
            in_pr.F_pin_load_N   = cur->F_pin_load_N[k];
            in_pr.omega_pin_rads = cur->omega_pin_rads[k];
            in_pr.bore_hot_m     = cur->bh_out.bore_hot_m;
            in_pr.T_piston_K     = cur->bh_out.T_head_K + 10.0 + 0.005 * core_max(cur->comb_out[k].Q_to_piston_W, 0.0);
            in_pr.mu_oil_Pa_s    = cur->oil_mu_Pa_s;
            in_pr.oil_film_avail = oil_avail;

            core_pr_step(&cl->piston_ring[k], &in_pr, dt_med);
            nxt->pr_out[k] = cl->piston_ring[k].out;
            bb_sum     += cl->piston_ring[k].out.mdot_blowby_kgs;
            oil_b_sum  += cl->piston_ring[k].out.Q_oil_burn_m3s;
            p_fric_sum += cl->piston_ring[k].out.P_fric_total_W;
        }
        nxt->pr_mdot_blowby_sum_kgs = bb_sum;
        nxt->pr_Q_oil_burn_sum_m3s  = oil_b_sum;
        nxt->pr_P_fric_sum_W        = p_fric_sum;
    }

    /* 7. Crankcase Ventilation (PCV), EVAP Purge & A/C Compressor Clutch */
    {
        PcvAcSocketIn in_pa;
        memset(&in_pa, 0, sizeof(in_pa));
        in_pa.p_amb_pa        = cur->env_out.p_amb_pa;
        in_pa.T_amb_K         = cur->env_out.T_amb_K;
        in_pa.p_intake_man_pa = cur->intake_out.p_man_pa;
        in_pa.T_oil_K         = cur->oil_T_K;
        in_pa.mdot_blowby_kgs = cur->pr_mdot_blowby_sum_kgs;
        in_pa.omega_crank_rads = cur->omega_crank;
        in_pa.v_bus_V         = cur->v_bus_V;
        in_pa.evap_purge_cmd  = cl->ctrl_evap_purge_cmd;
        in_pa.ac_clutch_cmd   = cl->ctrl_ac_clutch_cmd;
        in_pa.ac_disp_cmd     = 0.0;

        core_pcv_ac_step(&cl->pcv_ac, &in_pa, dt_med);
        nxt->pcv_out = cl->pcv_ac.out;
    }

    /* 8. Oil Circuit Hydraulics & Hydrodynamic Main/Rod Bearings */
    {
        double tau_sum = 0.0, p_sum = 0.0, q_sum = 0.0;

        core_oil_circuit_step(&cl->oil_circuit, cur->omega_crank, 1.0, cur->oil_mu_Pa_s, dt_med);
        nxt->oil_p_gallery_pa = cl->oil_circuit.p_gallery_pa;
        nxt->oil_tau_drag_Nm  = cl->oil_circuit.tau_crank_drag_Nm;

        for (k = 0; k < n_cyl; ++k) {
            core_bearing_eval(&cl->rod_brg_geom, cur->omega_crank, cur->F_pin_load_N[k],
                              cur->oil_mu_Pa_s, cl->oil_circuit.p_gallery_pa, &cl->rod_brg_res[k]);
            tau_sum += fabs(cl->rod_brg_res[k].tau_fric_Nm);
            p_sum   += cl->rod_brg_res[k].P_loss_W;
            q_sum   += cl->rod_brg_res[k].Q_leak_m3s;
        }
        for (k = 0; k <= n_cyl; ++k) {
            double f_main = 0.0;
            if (k > 0)     f_main += 0.5 * cur->F_pin_load_N[k - 1];
            if (k < n_cyl) f_main += 0.5 * cur->F_pin_load_N[k];
            core_bearing_eval(&cl->main_brg_geom, cur->omega_crank, f_main,
                              cur->oil_mu_Pa_s, cl->oil_circuit.p_gallery_pa, &cl->main_brg_res[k]);
            tau_sum += fabs(cl->main_brg_res[k].tau_fric_Nm);
            p_sum   += cl->main_brg_res[k].P_loss_W;
            q_sum   += cl->main_brg_res[k].Q_leak_m3s;
        }
        nxt->brg_tau_total_Nm     = tau_sum;
        nxt->brg_P_loss_total_W   = p_sum;
        nxt->brg_Q_leak_total_m3s = q_sum;

        cl->acc_10ms_fric_block_J += (cur->pr_P_fric_sum_W + p_sum) * dt_med;
        cl->acc_10ms_oil_heat_J   += p_sum * dt_med;
    }

    /* 9. NTC Coolant Sensor + Full Wire & Harness Layer */
    {
        double v_clt_ntc = core_es_ntc_step(&cl->ntc_clt, cur->cool_T_eng_K, dt_med);
        HarnessSocketIn h_in;
        cl_populate_harness_in(cl, cur, v_clt_ntc, &h_in);
        core_harness_step(&cl->harness, &h_in, dt_med);
        nxt->harness_out = cl->harness.out;
    }

    /* 10. ECU Control Strategy (reads ONLY ECU Foundation ADC/Sync + Harness pins) */
    {
        double v_o2_wb   = cur->harness_out.v_sens_ecu_V[HPIN_O2];
        double lam_meas  = (v_o2_wb >= 0.45 && v_o2_wb <= 4.60)
                           ? (0.65 + (v_o2_wb - 0.50) / 4.0) : 0.0;
        double p_map_est = (cl->ecu_fnd.diag.status[DTC_MAP_RANGE] == DTC_ST_CONFIRMED ||
                            cl->ecu_fnd.adc[ECU_ADC_MAP].fault_range)
                           ? 101325.0
                           : (1.0e4 + ((cur->ecu_fnd_out.v_filt_V[ECU_ADC_MAP] - 0.5) / 4.0) * 2.4e5);
        double T_iat_est = (cl->ecu_fnd.diag.status[DTC_IAT_RANGE] == DTC_ST_CONFIRMED ||
                            cl->ecu_fnd.adc[ECU_ADC_IAT].fault_range)
                           ? 298.15
                           : cl_decode_ntc_temp(cur->ecu_fnd_out.v_filt_V[ECU_ADC_IAT]);
        double T_clt_est = (cl->ecu_fnd.diag.status[DTC_CLT_RANGE] == DTC_ST_CONFIRMED ||
                            cl->ecu_fnd.adc[ECU_ADC_CLT].fault_range)
                           ? 353.15
                           : cl_decode_ntc_temp(cur->ecu_fnd_out.v_filt_V[ECU_ADC_CLT]);
        double v_bat_est = (cl->ecu_fnd.diag.status[DTC_VBATT_LOW] == DTC_ST_CONFIRMED ||
                            cl->ecu_fnd.adc[ECU_ADC_VBATT].fault_range)
                           ? 12.6
                           : (cur->ecu_fnd_out.v_filt_V[ECU_ADC_VBATT] * 4.0);
        double v_app1 = cur->ecu_fnd_out.v_filt_V[ECU_ADC_APP1];
        double v_app2 = cur->ecu_fnd_out.v_filt_V[ECU_ADC_APP2];
        int app_ok = (!cl->ecu_fnd.adc[ECU_ADC_APP1].fault_range &&
                      !cl->ecu_fnd.adc[ECU_ADC_APP2].fault_range &&
                      fabs((v_app1 + v_app2) - 5.0) <= 0.45 &&
                      cl->ecu_fnd.diag.status[DTC_TPS_CORR] != DTC_ST_CONFIRMED);
        double pedal_est = app_ok ? core_clamp((v_app1 - 0.5) / 4.0, 0.0, 1.0) : 0.0;
        double v_bst = cur->ecu_fnd_out.v_filt_V[ECU_ADC_BOOST_P];
        double p_boost_est = (!cl->ecu_fnd.adc[ECU_ADC_BOOST_P].fault_range && v_bst >= 0.40)
                             ? (20000.0 + core_clamp((v_bst - 0.5) / 4.0, 0.0, 1.0) * 380000.0)
                             : 101325.0;
        double p_rail_sens_max = (cl->ecu_fnd.cfg.p_rail_sens_max_pa > 1.0e4)
                                 ? cl->ecu_fnd.cfg.p_rail_sens_max_pa
                                 : ((cl->eng_type == ECUC_ENG_CI_DIESEL) ? 2.0e8 : 5.0e5);
        double v_rail = cur->ecu_fnd_out.v_filt_V[ECU_ADC_RAIL_P];
        double p_rail_est = cl->ecu_fnd.adc[ECU_ADC_RAIL_P].fault_range
                            ? 0.0
                            : (core_clamp((v_rail - 0.5) / 4.0, 0.0, 1.0) * p_rail_sens_max);
        int32_t knock_ev = (cl->acc_1ms_knock_peak_V > 1.5) ? 1 : 0;

        cl->acc_1ms_knock_peak_V        = 0.0;
        cl->acc_1ms_knock_impact_peak_N = 0.0;
        nxt->knock_detected             = knock_ev;

        /* 38 ms moving-average ECU speedometer (nulls 4-cyl firing ripple, zero fast jitter) */
        {
            double rpm_sample = (cl->acc_1ms_ecu_rpm_cnt > 0)
                                ? (cl->acc_1ms_ecu_rpm_sum / (double)cl->acc_1ms_ecu_rpm_cnt)
                                : cur->ecu_fnd_out.rpm;
            int32_t idx = cur->ecu_rpm_idx;
            int32_t cnt = cur->ecu_rpm_cnt;
            double  sum = cur->ecu_rpm_sum;

            cl->acc_1ms_ecu_rpm_sum = 0.0;
            cl->acc_1ms_ecu_rpm_cnt = 0;

            if (cur->ecu_fnd_out.sync_mode == ECU_SYNC_NONE || !cl->ctrl_key_run) {
                memset(nxt->ecu_rpm_ring, 0, sizeof(nxt->ecu_rpm_ring));
                nxt->ecu_rpm_sum  = 0.0;
                nxt->ecu_rpm_idx  = 0;
                nxt->ecu_rpm_cnt  = 0;
                nxt->ecu_rpm_filt = 0.0;
            } else {
                if (cnt < 38) {
                    sum += rpm_sample;
                    cnt += 1;
                } else {
                    sum += rpm_sample - cur->ecu_rpm_ring[idx];
                }
                double avg_38 = sum / (double)cnt;
                nxt->ecu_rpm_ring[idx] = rpm_sample;
                nxt->ecu_rpm_idx       = (idx + 1) % 38;
                nxt->ecu_rpm_cnt       = cnt;
                nxt->ecu_rpm_sum       = sum;
                nxt->ecu_rpm_filt      = cur->ecu_rpm_filt + 0.15 * (avg_38 - cur->ecu_rpm_filt);
            }
        }

        if (cl->ctrl_key_run) {
            EcuCtrlSocketIn in_ecuc;
            memset(&in_ecuc, 0, sizeof(in_ecuc));
            in_ecuc.sync_ok        = (cur->ecu_fnd_out.sync_mode == ECU_SYNC_FULL_720) ? 1 : 0;
            in_ecuc.limp_home_in   = cur->ecu_fnd_out.limp_home;
            in_ecuc.knock_detected = knock_ev;
            in_ecuc.key_crank      = cl->ctrl_key_crank;
            in_ecuc.rpm            = nxt->ecu_rpm_filt;
            in_ecuc.pedal_frac     = pedal_est;
            in_ecuc.p_map_pa       = p_map_est;
            in_ecuc.T_iat_K        = T_iat_est;
            in_ecuc.T_clt_K        = T_clt_est;
            in_ecuc.v_batt_V       = v_bat_est;
            in_ecuc.lambda_meas    = lam_meas;
            in_ecuc.p_boost_pa     = p_boost_est;
            in_ecuc.p_rail_pa      = p_rail_est;
            {
                double v_tps1 = cur->ecu_fnd_out.v_filt_V[ECU_ADC_TPS1];
                double v_tps2 = cur->ecu_fnd_out.v_filt_V[ECU_ADC_TPS2];
                in_ecuc.tps_frac  = core_clamp((v_tps1 - 0.5) / 4.0, 0.0, 1.0);
                in_ecuc.tps_valid = (!cl->ecu_fnd.adc[ECU_ADC_TPS1].fault_range &&
                                     !cl->ecu_fnd.adc[ECU_ADC_TPS2].fault_range &&
                                     fabs((v_tps1 + v_tps2) - 5.0) <= 0.45) ? 1 : 0;
            }

            core_ecuc_step(&cl->ecu_ctrl, &in_ecuc, dt_med);
            nxt->ecu_ctrl_out = cl->ecu_ctrl.out;
        } else {
            memset(&nxt->ecu_ctrl_out, 0, sizeof(nxt->ecu_ctrl_out));
        }
    }
}

static void cl_step_slow(SimClosedLoop *cl, double dt_slow)
{
    const SimClSocketBus *cur = &cl->sock_cur;
    SimClSocketBus *nxt       = &cl->sock_next;

    /* 1. Block & Cylinder Head Thermal Soak, Warpage & Structural Mode */
    {
        BlockHeadSocketIn in_bh;
        memset(&in_bh, 0, sizeof(in_bh));
        in_bh.Q_comb_head_W     = (cl->acc_10ms_comb_head_J + 0.5 * cl->acc_10ms_comb_piston_J) / dt_slow;
        in_bh.Q_fric_block_W    = (cl->acc_10ms_comb_liner_J + 0.5 * cl->acc_10ms_comb_piston_J +
                                   cl->acc_10ms_fric_block_J) / dt_slow;
        in_bh.T_coolant_K       = cur->cool_T_eng_K;
        in_bh.coolant_flow_frac = cl->cooling.cfg.fault_drive_broken
                                  ? core_max(cur->cool_flow_frac, 0.25)
                                  : cur->cool_flow_frac;
        in_bh.T_oil_K           = cur->oil_T_K;
        in_bh.T_amb_K           = cur->env_out.T_amb_K;
        in_bh.F_shaking_N       = 0.0; /* core_balance_mount is sole 6-DOF mount authority */
        in_bh.F_comb_impact_N   = cl->acc_10ms_knock_impact_peak_N;

        cl->acc_10ms_comb_head_J         = 0.0;
        cl->acc_10ms_comb_piston_J       = 0.0;
        cl->acc_10ms_comb_liner_J        = 0.0;
        cl->acc_10ms_fric_block_J        = 0.0;
        cl->acc_10ms_knock_impact_peak_N = 0.0;

        core_bh_step(&cl->block_head, &in_bh, dt_slow);
        nxt->bh_out = cl->block_head.out;
    }

    /* 2. Coolant Jacket, Thermostat, Radiator & Electric Fan */
    {
        double Q_cool_tot = cur->bh_out.Q_to_coolant_W + (cl->acc_10ms_gasket_heat_J / dt_slow);
        cl->acc_10ms_gasket_heat_J = 0.0;

        core_cooling_step(&cl->cooling, cur->omega_crank, 1.0,
                          Q_cool_tot, cur->env_out.v_veh_ms,
                          cur->env_out.T_amb_K, dt_slow);
        nxt->cool_T_eng_K        = cl->cooling.T_eng_K;
        nxt->cool_flow_frac      = core_clamp(cl->cooling.Q_pump_m3s / 0.00035, 0.0, 1.0);
        nxt->cool_tau_drag_Nm    = cl->cooling.tau_crank_drag_Nm;
        nxt->cool_p_cap_gauge_pa = cl->cooling.cfg.fault_cap_leak ? 0.0 : cl->cooling.cfg.p_cap_gauge_pa;
    }

    /* 3. Oil Thermal Balance & Vogel Viscosity */
    {
        double P_oil_heat = cur->bh_out.Q_to_oil_W + (cl->acc_10ms_oil_heat_J / dt_slow);
        cl->acc_10ms_oil_heat_J = 0.0;

        core_oil_step(&cl->oil_sys, cur->omega_crank, cur->brg_Q_leak_total_m3s,
                      P_oil_heat, cur->cool_T_eng_K, dt_slow);
        nxt->oil_T_K     = cl->oil_sys.T_oil_K;
        nxt->oil_mu_Pa_s = cl->oil_sys.mu_Pa_s;
    }

    /* 4. Tailpipe Smoke Opacity & DPF Soot / Regeneration */
    {
        double mdot_exh_avg, T_exh_avg;
        double mdot_fuel_avg = cl->acc_10ms_fuel_kg / dt_slow;
        SmokeSocketIn in_sm;

        cl->acc_10ms_runner_ex_kg = 0.0;
        mdot_exh_avg = cl->acc_10ms_exh_kg / dt_slow;
        /* Continuity floor: mean tailpipe flow = fresh air + fuel.
         * A 10 ms window at idle can net ~zero from backflow pulsation;
         * using it as the dilution flow would blow up species
         * concentration (opacity spikes) unphysically. */
        {
            double mdot_cont = cur->intake_out.mdot_maf_kgs + mdot_fuel_avg;
            if (mdot_exh_avg < mdot_cont) mdot_exh_avg = mdot_cont;
        }
        /* Enthalpy/mass ratio only when the window carried real mass;
         * otherwise keep the filtered exhaust temperature. */
        T_exh_avg    = (cl->acc_10ms_exh_kg > 2.0e-5)
                       ? (cl->acc_10ms_exh_enthalpy / cl->acc_10ms_exh_kg)
                       : cur->exh_T_avg_K;

        cl->acc_10ms_exh_kg            = 0.0;
        cl->acc_10ms_exh_enthalpy      = 0.0;
        cl->acc_10ms_runner_ex_pos_kg  = 0.0;
        cl->acc_10ms_runner_ex_mT      = 0.0;
        cl->acc_10ms_fuel_kg           = 0.0;

        memset(&in_sm, 0, sizeof(in_sm));
        in_sm.p_amb_pa           = cur->env_out.p_amb_pa;
        in_sm.T_amb_K            = cur->env_out.T_amb_K;
        in_sm.p_exh_man_pa       = cur->exh_out.p_exh_man_pa;
        in_sm.mdot_hc_unburned_kgs = cl->acc_10ms_hc_kg / dt_slow;
        in_sm.v_inj_bus_V        = cur->v_bus_V;
        {
            /* PCV oil mist: blow-by gas carries oil aerosol into the
             * intake; mist loading rises with blow-by rate and a stuck-
             * open PCV [ASSUMED: w_mist 0.002 base + 0.02 at 2 g/s
             * blow-by + 0.01 stuck-open, kg oil / kg PCV gas]. */
            double mdot_pcv = (cur->pcv_out.mdot_pcv_kgs > 0.0)
                            ? cur->pcv_out.mdot_pcv_kgs : 0.0;
            double w_mist = 0.0002
                + 0.01 * core_clamp(cur->pr_mdot_blowby_sum_kgs / 0.002, 0.0, 1.0)
                + (cl->pcv_ac.cfg.fault_pcv_stuck_open ? 0.01 : 0.0);
            in_sm.Q_oil_pcv_m3s = mdot_pcv * w_mist / 850.0;
            /* Turbo shaft-seal leak: oil gallery pressure drives oil
             * past the worn seal into compressor/exhaust
             * [ASSUMED: effective seal leak area 2e-8 m2, Cd 0.65]. */
            if (cl->fault_turbo_seal && cur->oil_p_gallery_pa > 0.0) {
                in_sm.Q_oil_turbo_m3s = 0.65 * 2.0e-8
                    * sqrt(2.0 * cur->oil_p_gallery_pa / 850.0);
            }
        }
        cl->acc_10ms_hc_kg = 0.0;
        in_sm.T_exh_K            = core_clamp(T_exh_avg, cur->env_out.T_amb_K, 1600.0);
        in_sm.T_coolant_K        = cur->cool_T_eng_K;
        in_sm.p_coolant_gauge_pa = cur->cool_p_cap_gauge_pa;
        in_sm.mdot_exh_kgs       = mdot_exh_avg;
        in_sm.mdot_fuel_kgs      = mdot_fuel_avg;
        in_sm.lambda_actual      = cur->comb_lambda_avg;
        in_sm.Q_oil_burn_m3s     = cur->pr_Q_oil_burn_sum_m3s;
        in_sm.gasket_leak_area_m2 = cur->bh_out.gasket_leak_area_m2;

        core_smoke_step(&cl->smoke, &in_sm, dt_slow);
        nxt->smoke_out = cl->smoke.out;
    }
}

static void cl_settle_initial_bus(SimClosedLoop *cl, double T0)
{
    int k;

    for (k = 0; k < cl->crank_cfg.n_cyl; ++k) {
        double th_cyc_kin = cl_wrap_4pi(0.0 - cl->crank_cfg.fire_offset[k]);
        double th_comb_deg = cl_wrap_720(th_cyc_kin * (180.0 / CORE_PI) + 360.0);

        core_kin_eval_slider(&cl->crank_cfg,
                             cl->crank.theta + cl->crank_cfg.pin_phase[k] - cl->crank_cfg.bank_angle[k],
                             &cl->crank.cyl[k]);
        cl->comb[k].prev_theta_deg    = th_comb_deg;
        cl->comb[k].T_cyl_K           = cl->env.out.T_amb_K;
        cl->comb[k].p_cyl_pa          = cl->env.out.p_amb_pa;
        cl->comb[k].m_air_kg          = (cl->env.out.p_amb_pa * cl->crank.cyl[k].V) /
                                        (287.058 * cl->env.out.T_amb_K);
        cl->comb[k].out.p_cyl_pa      = cl->comb[k].p_cyl_pa;
        cl->comb[k].out.T_cyl_K       = cl->comb[k].T_cyl_K;
        cl->comb[k].out.lambda_actual = 1.0;

        cl->sock_next.p_port_in_pa[k]  = cl->env.out.p_amb_pa;
        cl->sock_next.T_port_in_K[k]   = cl->env.out.T_amb_K;
        cl->sock_next.p_port_ex_pa[k]  = cl->env.out.p_amb_pa;
        cl->sock_next.T_port_ex_K[k]   = cl->env.out.T_amb_K;
        cl->sock_next.p_cyl_pa[k]      = cl->comb[k].p_cyl_pa;
        cl->sock_next.T_cyl_K[k]       = cl->comb[k].T_cyl_K;
        cl->sock_next.V_cyl_m3[k]      = cl->crank.cyl[k].V;
        cl->sock_next.theta_720_deg[k] = th_comb_deg;
        cl->sock_next.comb_out[k]      = cl->comb[k].out;
    }

    core_kin_eval_state(&cl->crank_cfg, &cl->vt_params, cl->sock_next.p_cyl_pa,
                        cl->env.out.p_amb_pa, 0.0, &cl->crank, cl->pose);
    core_bm_step(&cl->bal_mount_cfg, &cl->bal_mount, &cl->crank_cfg, &cl->crank, 0.0, 0.0);

    /* Settle initial double-buffered socket bus so tick 1 has zero startup transients */
    cl->sock_next.env_out                = cl->env.out;
    cl->sock_next.v_bus_V                = cl->elec.v_bus_V;
    cl->sock_next.oil_T_K                = cl->oil_sys.T_oil_K;
    cl->sock_next.oil_mu_Pa_s            = cl->oil_sys.mu_Pa_s;
    cl->sock_next.cool_T_eng_K           = cl->cooling.T_eng_K;
    cl->sock_next.cool_flow_frac         = 0.0;
    cl->sock_next.cool_p_cap_gauge_pa    = cl->cooling.cfg.p_cap_gauge_pa;
    cl->sock_next.exh_T_avg_K            = cl->env.out.T_amb_K;
    cl->sock_next.comb_lambda_avg        = 1.0;
    cl->sock_next.bh_out.T_block_K       = T0;
    cl->sock_next.bh_out.T_head_K        = T0;
    cl->sock_next.bh_out.bore_hot_m      = cl->crank_cfg.B *
        (1.0 + cl->block_head.cfg.block_mat.cte_per_K * (T0 - 293.15));
    cl->sock_next.pcv_out.p_crankcase_pa = cl->env.out.p_amb_pa;

    {
        IntakeSocketIn in_ia;
        memset(&in_ia, 0, sizeof(in_ia));
        in_ia.p_amb_pa    = cl->env.out.p_amb_pa;
        in_ia.T_amb_K     = cl->env.out.T_amb_K;
        in_ia.T_coolant_K = cl->cooling.T_eng_K;
        in_ia.v_bus_V     = cl->elec.v_bus_V;
        core_intake_step(&cl->intake, &in_ia, 0.001);
        cl->sock_next.intake_out = cl->intake.out;
    }
    cl->exh.p_boost_pa       = cl->env.out.p_amb_pa;
    cl->exh.m_boost_kg       = cl->exh.p_boost_pa * cl->exh.cfg.V_boost_m3
                             / (287.058 * cl->env.out.T_amb_K);
    cl->exh.out.p_boost_pa   = cl->exh.p_boost_pa;
    cl->exh.out.T_comp_out_K = cl->env.out.T_amb_K;
    cl->exh.out.p_exh_man_pa = cl->env.out.p_amb_pa;
    cl->exh.out.v_o2_wb_V    = 1.90;
    cl->sock_next.exh_out    = cl->exh.out;

    {
        double v_clt_ntc = core_es_ntc_step(&cl->ntc_clt, cl->cooling.T_eng_K, 0.05);
        HarnessSocketIn h_in;
        int i;
        core_tw_eval(&cl->tw_cmp, cl->timing_drive.theta_cam_rad, 0.0, &cl->sock_next.tw_cmp_out);
        cl->sock_next.v_hall_cmp_V = cl->sock_next.tw_cmp_out.voltage_v;
        cl_populate_harness_in(cl, &cl->sock_next, v_clt_ntc, &h_in);
        for (i = 0; i < 10; ++i) {
            core_harness_step(&cl->harness, &h_in, 0.005);
        }
        cl->sock_next.harness_out = cl->harness.out;

        /* Pre-align all 14 ECU Foundation ADC LPF channels to initial sensor voltages */
        {
            static const int pin_to_adc[13][2] = {
                {HPIN_MAP,     ECU_ADC_MAP},
                {HPIN_TPS1,    ECU_ADC_TPS1},
                {HPIN_TPS2,    ECU_ADC_TPS2},
                {HPIN_CLT,     ECU_ADC_CLT},
                {HPIN_IAT,     ECU_ADC_IAT},
                {HPIN_VBATT,   ECU_ADC_VBATT},
                {HPIN_O2,      ECU_ADC_O2},
                {HPIN_OIL_P,   ECU_ADC_OIL_P},
                {HPIN_RAIL_P,  ECU_ADC_RAIL_P},
                {HPIN_BOOST_P, ECU_ADC_BOOST_P},
                {HPIN_DPF_DP,  ECU_ADC_DPF_DP},
                {HPIN_APP1,    ECU_ADC_APP1},
                {HPIN_APP2,    ECU_ADC_APP2}
            };
            for (i = 0; i < 13; ++i) {
                cl->ecu_fnd.adc[pin_to_adc[i][1]].v_filt_V =
                    cl->harness.out.v_sens_ecu_V[pin_to_adc[i][0]];
            }
            cl->ecu_fnd.adc[ECU_ADC_KNOCK].v_filt_V = 0.0;
            for (i = 0; i < ECU_ADC_CHANNELS; ++i) {
                cl->ecu_fnd.out.v_filt_V[i] = cl->ecu_fnd.adc[i].v_filt_V;
            }
        }
        cl->sock_next.ecu_fnd_out = cl->ecu_fnd.out;
    }

    cl_init_1d_runners(cl);
    cl->sock_cur      = cl->sock_next;
    cl->tick_prev_u64 = cl->clk.tick;
    cl->tick_curr_u64 = cl->clk.tick;
    cl->t_prev_s      = cl->clk.time_s;
    cl->t_curr_s      = cl->clk.time_s;
    memcpy(cl->pose_prev, cl->pose, sizeof(cl->pose_prev));
    cl->bm_prev       = cl->bal_mount;
    cl->evt_prev_sync = (int8_t)cl->ecu_fnd.out.sync_mode;
    cl->initialized   = 1;
}

int sim_cl_apply_profile_ex(SimClosedLoop *cl, const EngineProfilePOD *pod, uint64_t seed,
                            int32_t *out_err_field)
{
    FlywheelCfg           tmp_fw;
    PulleyDamperState     tmp_pul;
    TimingDriveState      tmp_td;
    TriggerWheelCfg       tmp_ckp;
    TriggerWheelCfg       tmp_cmp;
    CrankConfig           tmp_crank;
    ValvetrainEditableCfg tmp_vt_edit;
    ValvetrainParams      tmp_vt;
    BlockHeadState        tmp_bh;
    int                   is_diesel, k, i, j;
    FuelDeliveryType      fd_type;
    FuelType              f_type;
    FuelAirLinkType       fal_type;
    double                T0;

    if (!cl) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_NULL;
        return (int)SIM_ERR_CONFIG;
    }
    if (core_profile_validate(pod, out_err_field) != 0) {
        return (int)SIM_ERR_CONFIG;
    }

    /* Pre-build and validate all sub-configs on stack BEFORE mutating *cl (atomic guarantee) */
    T0 = pod->t_init_K;
    is_diesel = core_ecu_is_ci_mode((EcuFuelMode)pod->fuel_mode);

    core_flywheel_init_default(&tmp_fw);
    tmp_fw.outer_diameter_m = pod->flywheel_outer_diam_m;
    tmp_fw.ring_gear_teeth  = pod->flywheel_ring_gear_teeth;
    if (pod->flywheel_mass_kg > 0.0) {
        tmp_fw.mass_override_kg = pod->flywheel_mass_kg;
    }
    if (core_flywheel_validate(&tmp_fw) != 0) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_FLYWHEEL;
        return (int)SIM_ERR_CONFIG;
    }
    if (pod->flywheel_inertia_kgm2 > 0.0) {
        tmp_fw.J_flywheel_kgm2 = pod->flywheel_inertia_kgm2;
    }

    core_pulley_init_default(&tmp_pul);
    tmp_pul.cfg.mount_external = 1;

    core_td_init_default(&tmp_td, (TimingDriveType)pod->td_type);
    tmp_td.cfg.z_crank         = pod->td_z_crank;
    tmp_td.cfg.z_cam           = pod->td_z_cam;
    tmp_td.cfg.k_drive_Nm_rad  = pod->td_k_drive_Nm_rad;
    tmp_td.cfg.c_drive_Nms_rad = pod->td_c_drive_Nms_rad;
    tmp_td.cfg.J_cam_kgm2      = pod->td_j_cam_kgm2;
    tmp_td.cfg.backlash_rad    = pod->td_backlash_rad;
    if (core_td_validate(&tmp_td.cfg) != 0) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_TIMING_DRIVE;
        return (int)SIM_ERR_CONFIG;
    }

    core_tw_init_preset(&tmp_ckp, TW_PRESET_60_2, (TriggerSensorType)pod->ckp_sensor_type);
    tmp_ckp.n_teeth          = pod->ckp_n_teeth;
    tmp_ckp.n_missing        = pod->ckp_n_missing;
    tmp_ckp.tdc_offset_deg   = pod->ckp_tdc_offset_deg;
    tmp_ckp.airgap_m         = pod->ckp_airgap_m;
    tmp_ckp.outer_diameter_m = pod->ckp_outer_diam_m;
    tmp_ckp.inner_diameter_m = core_min(0.045, 0.35 * pod->ckp_outer_diam_m);
    tmp_ckp.tooth_length_m   = core_min(0.005, 0.10 * pod->ckp_outer_diam_m);
    if (core_tw_validate(&tmp_ckp) != 0) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_TRIGGER_WHEEL;
        return (int)SIM_ERR_CONFIG;
    }

    core_tw_init_preset(&tmp_cmp, TW_PRESET_60_2, (TriggerSensorType)pod->cmp_sensor_type);
    tmp_cmp.n_teeth          = pod->cmp_n_teeth;
    tmp_cmp.n_missing        = pod->cmp_n_missing;
    tmp_cmp.tooth_width_frac = 0.35;
    tmp_cmp.tdc_offset_deg   = pod->cmp_tdc_offset_deg;
    if (core_tw_validate(&tmp_cmp) != 0) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_TRIGGER_WHEEL;
        return (int)SIM_ERR_CONFIG;
    }

    memset(&tmp_crank, 0, sizeof(tmp_crank));
    tmp_crank.layout    = (EngineLayout)pod->layout_type;
    tmp_crank.B         = pod->bore_m;
    tmp_crank.S         = pod->stroke_m;
    tmp_crank.l         = pod->conrod_length_m;
    tmp_crank.e_pin     = pod->wrist_pin_offset_m;
    tmp_crank.cr        = pod->compression_ratio;
    tmp_crank.m_piston  = pod->piston_mass_kg;
    tmp_crank.m_rod     = pod->rod_mass_kg;
    tmp_crank.rod_com   = pod->rod_com_ratio;
    tmp_crank.J_crank   = pod->crank_inertia_kgm2 + tmp_fw.J_flywheel_kgm2 +
                          tmp_ckp.J_wheel_kgm2 + tmp_pul.cfg.J_hub_kgm2;
    tmp_crank.n_cyl     = pod->n_cyl;
    tmp_crank.n_pins    = pod->n_pins;
    tmp_crank.n_strokes = pod->n_strokes;
    tmp_crank.n_cw      = pod->n_cw;
    for (k = 0; k < pod->n_cyl; ++k) {
        tmp_crank.pin_id[k]      = pod->cyl_pin_id[k];
        tmp_crank.bank_angle[k]  = pod->cyl_bank_angle_rad[k];
        tmp_crank.pin_phase[k]   = pod->cyl_pin_phase_rad[k];
        tmp_crank.fire_offset[k] = pod->cyl_fire_offset_rad[k];
        tmp_crank.z_pos[k]       = pod->cyl_z_pos_m[k];
    }
    for (k = 0; k < pod->n_cw; ++k) {
        tmp_crank.cw_mr[k]    = pod->cw_mr_kgm[k];
        tmp_crank.cw_phase[k] = pod->cw_phase_rad[k];
        tmp_crank.cw_z[k]     = pod->cw_z_pos_m[k];
    }
    if (core_kin_validate_config(&tmp_crank) != 0) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_CONROD_GEOM;
        return (int)SIM_ERR_CONFIG;
    }

    core_valve_kin_cfg_default(&tmp_vt_edit, (ValvetrainArchType)pod->vt_arch);
    tmp_vt_edit.follower               = (CamFollowerType)pod->vt_follower;
    tmp_vt_edit.lsa_deg                = pod->lsa_deg;
    tmp_vt_edit.cant_angle_deg         = pod->cant_angle_deg;
    tmp_vt_edit.F_preload_N            = pod->spring_preload_N;
    tmp_vt_edit.k_spring_Nm            = pod->spring_rate_Nm;
    tmp_vt_edit.recess_clear_m         = pod->recess_clearance_m;
    tmp_vt_edit.in_lobe.r_base_m       = pod->in_base_circle_radius_m;
    tmp_vt_edit.in_lobe.lobe_lift_m    = pod->in_lobe_lift_m;
    tmp_vt_edit.in_lobe.open_crank_deg = pod->in_open_crank_deg;
    tmp_vt_edit.in_lobe.dur_crank_deg  = pod->in_dur_crank_deg;
    tmp_vt_edit.in_lobe.vvt_phase_deg  = pod->in_vvt_phase_deg;
    tmp_vt_edit.in_rocker.ratio        = pod->in_rocker_ratio;
    tmp_vt_edit.in_rocker.m_rocker_kg  = 0.0;
    tmp_vt_edit.in_rocker.m_pushrod_kg = 0.0;
    tmp_vt_edit.in_rocker.m_valve_kg   = pod->effective_mass_kg;
    tmp_vt_edit.ex_lobe.r_base_m       = pod->ex_base_circle_radius_m;
    tmp_vt_edit.ex_lobe.lobe_lift_m    = pod->ex_lobe_lift_m;
    tmp_vt_edit.ex_lobe.open_crank_deg = pod->ex_open_crank_deg;
    tmp_vt_edit.ex_lobe.dur_crank_deg  = pod->ex_dur_crank_deg;
    tmp_vt_edit.ex_lobe.vvt_phase_deg  = pod->ex_vvt_phase_deg;
    tmp_vt_edit.ex_rocker.ratio        = pod->ex_rocker_ratio;
    tmp_vt_edit.ex_rocker.m_rocker_kg  = 0.0;
    tmp_vt_edit.ex_rocker.m_pushrod_kg = 0.0;
    tmp_vt_edit.ex_rocker.m_valve_kg   = pod->effective_mass_kg;
    if (core_valve_kin_apply_cfg(&tmp_vt, &tmp_vt_edit) != 0) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_CAM_LOBE;
        return (int)SIM_ERR_CONFIG;
    }

    core_bh_init(&tmp_bh, (MetalMaterial)pod->block_material, (MetalMaterial)pod->head_material, T0);
    tmp_bh.cfg.n_cyl              = pod->n_cyl;
    tmp_bh.cfg.bore_nom_m         = pod->bore_m;
    tmp_bh.cfg.vol_block_metal_m3 = pod->vol_block_metal_m3;
    tmp_bh.cfg.vol_head_metal_m3  = pod->vol_head_metal_m3;
    tmp_bh.cfg.m_internals_kg     = pod->m_internals_kg;
    tmp_bh.cfg.mount_external     = 1;
    if (core_bh_validate(&tmp_bh.cfg) != 0) {
        if (out_err_field) *out_err_field = (int32_t)EP_ERR_COOLING_LUBE;
        return (int)SIM_ERR_CONFIG;
    }

    /* Validation succeeded: commit atomically to *cl (preserve active_profile if self-aliased) */
    memset(cl, 0, offsetof(SimClosedLoop, has_active_profile));
    if (pod != &cl->active_profile) {
        cl->active_profile = *pod;
    }
    cl->has_active_profile = 1;
    cl_reset_m8_rings_post_zero(cl);

    cl->layout          = (EngineLayout)pod->layout_type;
    cl->eng_type        = is_diesel ? ECUC_ENG_CI_DIESEL : ECUC_ENG_SI_GASOLINE;
    cl->T_init_K        = T0;
    cl->seed            = seed;
    cl->enable_1d_euler = pod->enable_1d_euler ? 1 : 0;

    cl->vt_n_in_valves     = pod->n_in_valves;
    cl->vt_n_ex_valves     = pod->n_ex_valves;
    cl->vt_d_in_valve_m    = pod->d_in_valve_m;
    cl->vt_d_ex_valve_m    = pod->d_ex_valve_m;
    cl->vt_valve_cd        = pod->valve_discharge_coeff;
    cl->intercooler_bypass = 1.0 - pod->eta_intercooler;
    cl->run_cfl_target     = pod->cfl_target;
    cl->run_max_substeps   = pod->max_substeps;
    cl->run_in_n_cells     = pod->in_runner_n_cells;
    cl->run_in_en_fric     = pod->in_runner_enable_friction ? 1 : 0;
    cl->run_in_en_ht       = pod->in_runner_enable_wall_ht ? 1 : 0;
    cl->run_ex_n_cells     = pod->ex_runner_n_cells;
    cl->run_ex_en_fric     = pod->ex_runner_enable_friction ? 1 : 0;
    cl->run_ex_en_ht       = pod->ex_runner_enable_wall_ht ? 1 : 0;
    cl->run_in_length_m    = pod->in_runner_length_m;
    cl->run_in_diam_m      = pod->in_runner_diam_m;
    cl->run_in_roughness_m = pod->in_runner_roughness_m;
    cl->run_in_wall_temp_K = pod->in_runner_wall_temp_K;
    cl->run_ex_length_m    = pod->ex_runner_length_m;
    cl->run_ex_diam_m      = pod->ex_runner_diam_m;
    cl->run_ex_roughness_m = pod->ex_runner_roughness_m;
    cl->run_ex_wall_temp_K = pod->ex_runner_wall_temp_K;
    cl->ww_x               = pod->wall_wetting_x;
    cl->ww_tau_s           = pod->wall_wetting_tau_s;

    core_clock_init_default(&cl->clk);
    core_env_init_default(&cl->env);

    cl->flywheel = tmp_fw;
    core_starter_init_default(&cl->starter_cfg);
    cl->pulley       = tmp_pul;
    cl->timing_drive = tmp_td;
    cl->tw_ckp       = tmp_ckp;
    cl->tw_cmp       = tmp_cmp;
    cl->crank_cfg    = tmp_crank;
    core_kin_crank_cfg_default(&cl->crank_edit, &cl->crank_cfg);
    cl->crank_edit.d_main     = pod->d_main_m;
    cl->crank_edit.l_main     = pod->l_main_m;
    cl->crank_edit.c_main     = pod->c_main_m;
    cl->crank_edit.d_rod      = pod->d_rod_m;
    cl->crank_edit.l_rod      = pod->l_rod_m;
    cl->crank_edit.c_rod      = pod->c_rod_m;
    cl->crank_edit.bore_pitch = pod->bore_pitch_m;
    core_kin_reset_state(&cl->crank, 0.0, 0.0);

    cl->vt_edit   = tmp_vt_edit;
    cl->vt_params = tmp_vt;
    core_td_reset(&cl->timing_drive, 0.0, 0.0);

    core_elec_init_default(&cl->elec);
    cl->elec.batt.n_series          = pod->batt_n_series;
    cl->elec.batt.n_parallel        = pod->batt_n_parallel;
    cl->elec.batt.q_cell_C          = pod->batt_cell_capacity_C;
    cl->elec.batt.r_cell_ref_Ohm    = pod->batt_r_cell_ref_Ohm;
    cl->elec.v_ocv_V                = core_elec_batt_ocv(&cl->elec.batt);
    cl->elec.r_batt_Ohm             = core_elec_batt_R(&cl->elec.batt);
    cl->elec.v_bus_V                = cl->elec.v_ocv_V;
    cl->elec.starter.gear_ratio     = pod->starter_gear_ratio;
    cl->elec.starter.k_t_Nm_per_A   = pod->starter_kt_Nm_per_A;
    cl->elec.starter.k_e_Vs_per_rad = pod->starter_ke_Vs_per_rad;
    cl->elec.starter.R_armature_Ohm = pod->starter_r_armature_Ohm;
    cl->elec.starter.I_no_load_A    = 28.0;
    cl->elec.alt.belt_ratio         = pod->alt_belt_ratio;
    cl->elec.alt.I_max_A            = pod->alt_i_max_A;
    cl->elec.reg.v_set_ref_V        = pod->alt_v_set_ref_V;
    core_es_vr_init(&cl->vr_ckp);
    core_es_schmitt_init(&cl->schmitt_ckp, 0.04, 0.15, 5.0, 0);
    core_es_schmitt_init(&cl->schmitt_cmp, 1.50, 3.00, 5.0, 0);
    core_es_ntc_init(&cl->ntc_clt);
    core_es_piezo_init(&cl->piezo_knock);

    if (pod->fuel_mode == (int32_t)ECU_MODE_SI_GDI) {
        fd_type = FUEL_SYS_GDI;
    } else if (is_diesel) {
        fd_type = FUEL_SYS_CRDI;
    } else {
        fd_type = FUEL_SYS_PORT_EFI;
    }
    if (pod->fuel_kind == (int32_t)EP_FUEL_KIND_DIESEL || pod->fuel_kind == (int32_t)EP_FUEL_KIND_NC7H16) {
        f_type = FUEL_DIESEL;
    } else if (pod->fuel_kind == (int32_t)EP_FUEL_KIND_E85) {
        f_type = FUEL_E85;
    } else {
        f_type = FUEL_GASOLINE;
    }
    core_fuel_init(&cl->fuel, fd_type, f_type);
    cl->fuel.cfg.fuel.rho_kg_m3   = pod->fuel_density_kg_m3;
    cl->fuel.cfg.fuel.bulk_mod_pa = pod->bulk_modulus_pa;
    cl->fuel.cfg.fuel.lhv_J_kg    = pod->lhv_j_kg;
    cl->fuel.cfg.rail_vol_m3      = pod->rail_vol_m3;
    if (pod->p_inj_max_pa > cl->fuel.cfg.rail_p_max_pa) {
        cl->fuel.cfg.rail_p_max_pa = pod->p_inj_max_pa;
    }

    fal_type = (fd_type == FUEL_SYS_CRDI) ? FAL_CRDI :
               ((fd_type == FUEL_SYS_GDI) ? FAL_GDI : FAL_PORT_EFI);
    core_intake_init(&cl->intake, (ThrottleType)pod->throttle_type,
                     (IdleSysType)pod->idle_sys_type, fal_type);
    cl->intake.cfg.throt_diam_m = pod->throttle_diam_m;
    cl->intake.cfg.throt_cd     = pod->throttle_cd;
    cl->intake.cfg.man_vol_m3   = pod->intake_plenum_vol_m3;

    core_exh_init_default(&cl->exh);
    cl->exh.cfg.exh_vol_m3      = pod->exhaust_plenum_vol_m3;
    /* [ASSUMED: charge pipe + intercooler ~2.5x exhaust plenum, ~5 L @2.0 L] */
    cl->exh.cfg.V_boost_m3      = 2.5 * pod->exhaust_plenum_vol_m3;
    cl->exh.cfg.J_turbo_kgm2    = pod->j_turbo_kgm2;
    cl->exh.cfg.A_turb_eff_m2   = pod->a_turb_eff_m2;
    cl->exh.cfg.A_wg_max_m2     = pod->a_wg_max_m2;
    cl->exh.cfg.eta_turb        = pod->eta_turb;
    cl->exh.cfg.eta_comp        = pod->eta_comp;
    cl->exh.cfg.omega_pr_ref    = pod->omega_pr_ref_rads;
    cl->exh.cfg.omega_turbo_max = pod->omega_max_rads;
    cl->exh.cfg.pr_comp_max     = pod->pr_comp_max;
    cl->exh.cfg.p_wg_crack_pa   = pod->p_wg_crack_pa;
    cl->exh.cfg.p_wg_full_pa    = pod->p_wg_full_pa;
    cl->exh.cfg.p_overboost_pa  = pod->p_overboost_pa;
    cl->exh.cfg.A_egr_max_m2    = pod->a_egr_max_m2;
    if (!pod->turbo_enabled) {
        cl->exh.cfg.k_pr_speed    = 0.0;
        cl->exh.cfg.pr_comp_max   = 1.0;
        cl->exh.omega_turbo_rads  = 0.0;
        cl->exh.cfg.A_turb_eff_m2 = core_max(pod->a_turb_eff_m2, 2.5e-3);
    }

    core_pcv_ac_init(&cl->pcv_ac, AC_TYPE_FIXED_CLUTCH);
    core_oil_init(&cl->oil_sys, (OilSaeGrade)pod->oil_grade, T0);
    core_oil_circuit_init(&cl->oil_circuit, (OilPumpDriveType)pod->oil_pump_drive);
    cl->oil_sys.cfg.p_relief_pa           = pod->oil_relief_crack_pa;
    cl->oil_circuit.cfg.p_relief_crack_pa = pod->oil_relief_crack_pa;
    core_bearing_default(&cl->main_brg_geom, pod->d_main_m, pod->l_main_m, pod->c_main_m);
    core_bearing_default(&cl->rod_brg_geom,  pod->d_rod_m,  pod->l_rod_m,  pod->c_rod_m);

    core_cooling_init(&cl->cooling, (CoolPumpDriveType)pod->coolant_pump_drive, T0);
    cl->cooling.cfg.T_thermo_crack_K = pod->thermostat_crack_K;
    cl->cooling.cfg.T_thermo_full_K  = pod->thermostat_full_K;
    cl->cooling.cfg.p_cap_gauge_pa   = pod->p_cap_gauge_pa;
    cl->cooling.cfg.T_overheat_K     = pod->t_overheat_K;
    cl->cooling.T_boil_K             = core_cooling_boil_temp(cl->cooling.cfg.p_cap_gauge_pa);

    cl->block_head = tmp_bh;

    core_bm_init(&cl->bal_mount_cfg, &cl->bal_mount, &cl->crank_cfg, pod->m_static_kg);
    cl->bal_mount_cfg.bal.mode           = (BalancerMode)pod->balancer_mode;
    cl->bal_mount_cfg.bal.enabled        = pod->balancer_enabled ? 1 : 0;
    cl->bal_mount_cfg.bal.speed_ratio    = pod->bal_speed_ratio;
    cl->bal_mount_cfg.bal.mr_per_weight  = pod->bal_mr_per_weight_kgm;
    cl->bal_mount_cfg.bal.phase_base_rad = pod->bal_phase_base_rad;
    cl->bal_mount_cfg.bal.z_arm_m        = pod->bal_z_arm_m;
    cl->bal_mount_cfg.m_static_kg        = pod->m_static_kg;
    cl->bal_mount_cfg.m_total_kg         = pod->m_static_kg +
                                           (double)cl->crank_cfg.n_cyl *
                                           (cl->crank_cfg.m_recip + cl->crank_cfg.m_rot);
    cl->bal_mount_cfg.cg0_x              = pod->cg0_m[0];
    cl->bal_mount_cfg.cg0_y              = pod->cg0_m[1];
    cl->bal_mount_cfg.cg0_z              = pod->cg0_m[2];
    cl->bal_mount_cfg.I_xx               = pod->inertia_principal_kgm2[0];
    cl->bal_mount_cfg.I_yy               = pod->inertia_principal_kgm2[1];
    cl->bal_mount_cfg.I_zz               = pod->inertia_principal_kgm2[2];
    cl->bal_mount_cfg.n_mounts           = pod->n_mounts;
    for (k = 0; k < pod->n_mounts && k < BM_MAX_MOUNTS; ++k) {
        cl->bal_mount_cfg.mounts[k].x      = pod->mount_pos_m[k][0];
        cl->bal_mount_cfg.mounts[k].y      = pod->mount_pos_m[k][1];
        cl->bal_mount_cfg.mounts[k].z      = pod->mount_pos_m[k][2];
        cl->bal_mount_cfg.mounts[k].kx     = pod->mount_stiffness_nm[k][0];
        cl->bal_mount_cfg.mounts[k].ky     = pod->mount_stiffness_nm[k][1];
        cl->bal_mount_cfg.mounts[k].kz     = pod->mount_stiffness_nm[k][2];
        cl->bal_mount_cfg.mounts[k].cx     = pod->mount_damping_nsm[k][0];
        cl->bal_mount_cfg.mounts[k].cy     = pod->mount_damping_nsm[k][1];
        cl->bal_mount_cfg.mounts[k].cz     = pod->mount_damping_nsm[k][2];
        cl->bal_mount_cfg.mounts[k].health = 1.0;
    }
    core_bm_reset(&cl->bal_mount_cfg, &cl->bal_mount);

    core_smoke_init(&cl->smoke, is_diesel ? SMOKE_ENG_DIESEL : SMOKE_ENG_GASOLINE, pod->has_dpf ? 1 : 0);

    core_harness_init_default(&cl->harness);
    cl->harness.cfg.gnd_length_m              = pod->gnd_strap_length_m;
    cl->harness.cfg.gnd_area_m2               = pod->gnd_strap_area_m2;
    for (k = 0; k < 16; ++k) {
        cl->harness.cfg.act[core_harness_ign_pin(k)].r_src_Ohm = 0.03;
    }
    for (k = 0; k < HARNESS_SENS_COUNT; ++k) {
        cl->harness.cfg.sens[k].is_differential = (pod->differential_sens_mask & (1u << k)) ? 1 : 0;
    }

    core_ecuf_init_default(&cl->ecu_fnd);
    cl->ecu_fnd.cfg.teeth_total         = pod->ckp_n_teeth;
    cl->ecu_fnd.cfg.teeth_missing       = pod->ckp_n_missing;
    cl->ecu_fnd.cfg.cmp_ref_rise_deg    = pod->cmp_ref_rise_deg;
    cl->ecu_fnd.cfg.cmp_corr_tol_deg    = pod->cmp_corr_tol_deg;
    cl->ecu_fnd.cfg.oil_min_diag_pa     = pod->oil_min_diag_pa;
    cl->ecu_fnd.cfg.t_overheat_diag_K   = pod->t_overheat_K;
    cl->ecu_fnd.cfg.p_overboost_diag_pa = pod->p_overboost_pa;
    cl->ecu_fnd.cfg.p_rail_sens_max_pa  = is_diesel ? 2.0e8 : 5.0e5;

    core_ecuc_init(&cl->ecu_ctrl, cl->eng_type);
    /* ECU film-compensation calibration must match the plant film;
     * direct injection (GDI/CI) has no port film to compensate. */
    cl->ecu_ctrl.cfg.ww_x     = (cl->fuel.cfg.sys_type == FUEL_SYS_PORT_EFI)
                              ? cl->ww_x : 0.0;
    cl->ecu_ctrl.cfg.ww_tau_s = cl->ww_tau_s;
    cl->ecu_ctrl.cfg.n_cyl            = cl->crank_cfg.n_cyl;
    cl->ecu_ctrl.cfg.ckp_tdc_offset_deg = cl->tw_ckp.tdc_offset_deg;
    for (k = 0; k < cl->crank_cfg.n_cyl && k < 16; ++k) {
        cl->ecu_ctrl.cfg.fire_offset_deg[k] = cl->crank_cfg.fire_offset[k] * (180.0 / CORE_PI);
    }
    cl->ecu_ctrl.cfg.n_rpm_bins       = pod->ecu_n_rpm_bins;
    cl->ecu_ctrl.cfg.n_load_bins      = pod->ecu_n_load_bins;
    cl->ecu_ctrl.cfg.n_vbat_bins      = pod->ecu_n_vbat_bins;
    cl->ecu_ctrl.cfg.V_cyl_disp_m3    = cl->crank_cfg.V_d;
    cl->ecu_ctrl.cfg.afr_stoich       = pod->afr_stoich;
    cl->ecu_ctrl.cfg.inj_flow_ref_kgs = pod->inj_flow_ref_kgs;
    cl->ecu_ctrl.cfg.p_rail_ref_pa    = pod->p_rail_ref_pa;
    memset(cl->ecu_ctrl.cfg.rpm_axis, 0, sizeof(cl->ecu_ctrl.cfg.rpm_axis));
    memset(cl->ecu_ctrl.cfg.load_axis_pa, 0, sizeof(cl->ecu_ctrl.cfg.load_axis_pa));
    memset(cl->ecu_ctrl.cfg.ve_map, 0, sizeof(cl->ecu_ctrl.cfg.ve_map));
    memset(cl->ecu_ctrl.cfg.ign_adv_map, 0, sizeof(cl->ecu_ctrl.cfg.ign_adv_map));
    memset(cl->ecu_ctrl.cfg.vbat_axis_V, 0, sizeof(cl->ecu_ctrl.cfg.vbat_axis_V));
    memset(cl->ecu_ctrl.cfg.dwell_table_s, 0, sizeof(cl->ecu_ctrl.cfg.dwell_table_s));
    memset(cl->ecu_ctrl.cfg.inj_dead_table_s, 0, sizeof(cl->ecu_ctrl.cfg.inj_dead_table_s));
    for (j = 0; j < pod->ecu_n_rpm_bins; ++j) {
        cl->ecu_ctrl.cfg.rpm_axis[j] = pod->rpm_axis[j];
    }
    for (i = 0; i < pod->ecu_n_load_bins; ++i) {
        cl->ecu_ctrl.cfg.load_axis_pa[i] = pod->load_axis_pa[i];
        for (j = 0; j < pod->ecu_n_rpm_bins; ++j) {
            cl->ecu_ctrl.cfg.ve_map[i][j]      = pod->ve_map[i][j];
            cl->ecu_ctrl.cfg.ign_adv_map[i][j] = pod->ign_adv_map_deg[i][j];
        }
    }
    for (i = 0; i < pod->ecu_n_vbat_bins; ++i) {
        cl->ecu_ctrl.cfg.vbat_axis_V[i]      = pod->vbat_axis_V[i];
        cl->ecu_ctrl.cfg.dwell_table_s[i]    = pod->dwell_table_s[i];
        cl->ecu_ctrl.cfg.inj_dead_table_s[i] = pod->inj_dead_table_s[i];
    }
    cl->ecu_ctrl.cfg.idle_rpm_warm     = pod->idle_rpm_warm;
    cl->ecu_ctrl.cfg.idle_rpm_cold     = pod->idle_rpm_cold;
    cl->ecu_ctrl.cfg.rpm_rev_limit     = pod->rpm_rev_limit;
    cl->ecu_ctrl.cfg.rpm_rev_hyst      = pod->rpm_rev_hyst;
    cl->ecu_ctrl.cfg.p_boost_max_pa    = pod->p_boost_target_max_pa;
    cl->ecu_ctrl.cfg.p_rail_min_pa     = pod->p_rail_target_min_pa;
    cl->ecu_ctrl.cfg.p_rail_max_pa     = pod->p_rail_target_max_pa;
    cl->ecu_ctrl.cfg.limp_rpm_limit    = pod->limp_rpm_limit;
    cl->ecu_ctrl.cfg.limp_etc_max      = pod->limp_etc_max;
    cl->ecu_ctrl.cfg.limp_boost_max_pa = pod->limp_boost_max_pa;
    cl->ecu_ctrl.cfg.limp_rail_max_pa  = pod->limp_rail_max_pa;
    if (!is_diesel) {
        cl->ecu_ctrl.cfg.idle_base_duty = 0.065;
        cl->ecu_ctrl.cfg.kp_idle        = 1.6e-4;
        cl->ecu_ctrl.cfg.ki_idle        = 1.2e-4;
        cl->ecu_ctrl.cfg.kd_idle        = 3.5e-5;
    }

    cl->ctrl_key_run  = 1;
    cl->ecu_kick_wdt  = 1;

    for (k = 0; k < cl->crank_cfg.n_cyl; ++k) {
        core_ign_init_default(&cl->ign_coil[k]);
        core_es_inj_init(&cl->inj_drv[k], is_diesel ? INJ_DRV_PEAK_HOLD : INJ_DRV_SATURATED);
        core_comb_init(&cl->comb[k],
                       is_diesel ? COMB_MODE_CI_DIESEL : COMB_MODE_SI_GASOLINE,
                       cl->crank_cfg.B, cl->crank_cfg.S, cl->crank_cfg.cr);
        cl->comb[k].cfg.lhv_J_kg          = pod->lhv_j_kg;
        cl->comb[k].cfg.afr_stoich        = pod->afr_stoich;
        cl->comb[k].cfg.fuel_ron          = pod->ron;
        cl->comb[k].cfg.comb_eff          = pod->comb_eff;
        cl->comb[k].cfg.wiebe_a           = pod->wiebe_a;
        cl->comb[k].cfg.wiebe_m           = pod->wiebe_m;
        cl->comb[k].cfg.si_ign_delay_deg  = pod->si_ign_delay_deg;
        cl->comb[k].cfg.si_burn_dur_deg   = pod->si_burn_dur_deg;
        cl->comb[k].cfg.ci_premix_dur_deg = pod->ci_premix_dur_deg;
        cl->comb[k].cfg.ci_diff_dur_deg   = pod->ci_diff_dur_deg;
        cl->comb[k].cfg.ci_diff_m         = pod->ci_diff_m;

        core_pr_init_default(&cl->piston_ring[k]);
        cl->piston_ring[k].cfg.bore_nom_m         = pod->bore_m;
        cl->piston_ring[k].cfg.piston_diam_cold_m = pod->piston_skirt_cold_diam_m;
        cl->piston_ring[k].cfg.cte_piston_per_K   = pod->piston_cte_per_K;
        cl->piston_ring[k].cfg.ring_end_gap_m     = pod->ring_end_gap_m;
        cl->piston_ring[k].cfg.ring_tension_N     = pod->ring_tension_N;
        cl->piston_ring[k].cfg.m_piston_kg        = pod->piston_mass_kg;
    }

    cl_settle_initial_bus(cl, T0);
    sim_event_ring_push(&cl->events,
                        cl->tick_curr_u64,
                        cl->t_curr_s,
                        (uint16_t)EVENT_PROFILE_APPLIED,
                        (uint16_t)pod->abi_version,
                        pod->profile_flags,
                        cl->crank_cfg.V_d * (double)cl->crank_cfg.n_cyl);
    if (out_err_field) *out_err_field = (int32_t)EP_ERR_NONE;
    return 0;
}

int sim_cl_apply_profile(SimClosedLoop *cl, const EngineProfilePOD *pod, uint64_t seed)
{
    return sim_cl_apply_profile_ex(cl, pod, seed, NULL);
}

const EngineProfilePOD *sim_cl_get_profile(const SimClosedLoop *cl)
{
    if (!cl || !cl->has_active_profile) {
        return NULL;
    }
    return &cl->active_profile;
}

int sim_cl_init(SimClosedLoop *cl, EngineLayout layout, EcuCtrlEngineType eng_type,
                double T_init_K, uint64_t seed)
{
    if (!cl) {
        return (int)SIM_ERR_CONFIG;
    }
    if (layout < LAYOUT_1CYL || layout > LAYOUT_V8) {
        return (int)SIM_ERR_CONFIG;
    }
    memset(cl, 0, offsetof(SimClosedLoop, checkpoints));
    cl_reset_m8_rings_post_zero(cl);
    cl->layout          = layout;
    cl->eng_type        = eng_type;
    cl->T_init_K        = (T_init_K > 220.0) ? T_init_K : 358.15;
    cl->seed            = seed;
    cl->enable_1d_euler = 1;
    sim_cl_reset(cl, seed);
    return (cl->flags & SIM_ERR_CONFIG) ? (int)SIM_ERR_CONFIG : 0;
}

void sim_cl_reset(SimClosedLoop *cl, uint64_t seed)
{
    EngineLayout layout;
    EcuCtrlEngineType eng_type;
    double T0;
    int32_t en_1d;
    int is_diesel, k;

    if (!cl) {
        return;
    }
    if (cl->has_active_profile) {
        cl->active_profile.enable_1d_euler = cl->initialized
            ? (cl->enable_1d_euler ? 1 : 0)
            : cl->active_profile.enable_1d_euler;
        (void)sim_cl_apply_profile_ex(cl, &cl->active_profile, seed, NULL);
        return;
    }
    layout    = cl->layout;
    eng_type  = cl->eng_type;
    T0        = (cl->T_init_K > 220.0) ? cl->T_init_K : 358.15;
    en_1d     = cl->initialized ? cl->enable_1d_euler : 1;
    is_diesel = (eng_type == ECUC_ENG_CI_DIESEL) ? 1 : 0;

    memset(cl, 0, offsetof(SimClosedLoop, checkpoints));
    cl_reset_m8_rings_post_zero(cl);
    cl->layout          = layout;
    cl->eng_type        = eng_type;
    cl->T_init_K        = T0;
    cl->seed            = seed;
    cl->enable_1d_euler = en_1d;

    cl->vt_n_in_valves     = 2;
    cl->vt_n_ex_valves     = 2;
    cl->vt_d_in_valve_m    = 0.032;
    cl->vt_d_ex_valve_m    = 0.028;
    cl->vt_valve_cd        = 0.55;
    cl->intercooler_bypass = 0.35;
    cl->run_cfl_target     = 0.80;
    cl->run_max_substeps   = 64;
    cl->run_in_n_cells     = 8;
    cl->run_in_en_fric     = 1;
    cl->run_in_en_ht       = 1;
    cl->run_ex_n_cells     = 8;
    cl->run_ex_en_fric     = 1;
    cl->run_ex_en_ht       = 1;
    cl->run_in_length_m    = 0.35;
    cl->run_in_diam_m      = 0.044;
    cl->run_in_roughness_m = 0.0;
    cl->run_in_wall_temp_K = 330.0;
    cl->run_ex_length_m    = 0.45;
    cl->run_ex_diam_m      = 0.040;
    cl->run_ex_roughness_m = 0.0;
    cl->run_ex_wall_temp_K = 600.0;
    cl->ww_x               = is_diesel ? 0.0 : 0.35; /* [ASSUMED: profile default] */
    cl->ww_tau_s           = 0.25;

    core_clock_init_default(&cl->clk);
    core_env_init_default(&cl->env);

    /* Rotating inertia: flywheel + trigger wheel + pulley hub + crank shaft */
    core_flywheel_init_default(&cl->flywheel);
    core_starter_init_default(&cl->starter_cfg);
    core_pulley_init_default(&cl->pulley);
    cl->pulley.cfg.mount_external = 1;
    core_td_init_default(&cl->timing_drive, TD_BELT);

    core_tw_init_preset(&cl->tw_ckp, TW_PRESET_60_2, TW_SENSOR_VR);
    core_tw_init_preset(&cl->tw_cmp, TW_PRESET_60_2, TW_SENSOR_HALL);
    cl->tw_cmp.n_teeth          = 2;
    cl->tw_cmp.n_missing        = 1;
    cl->tw_cmp.tooth_width_frac = 0.35;
    cl->tw_cmp.tdc_offset_deg   = 268.5; /* HIGH at 246 deg crank (cycle_half=0), LOW at 606 deg */
    core_tw_validate(&cl->tw_cmp);

    {
        double J_crank_tot = 0.065 + cl->flywheel.J_flywheel_kgm2 +
                             cl->tw_ckp.J_wheel_kgm2 + cl->pulley.cfg.J_hub_kgm2;
        if (core_kin_init_layout(&cl->crank_cfg, layout,
                                 0.086, 0.086, 0.143, 0.001,
                                 is_diesel ? 17.5 : 10.5,
                                 0.38, 0.55, 0.30, J_crank_tot, 0.095, 1) != 0) {
            cl->flags |= SIM_ERR_CONFIG;
            return;
        }
    }
    core_kin_crank_cfg_default(&cl->crank_edit, &cl->crank_cfg);
    core_kin_reset_state(&cl->crank, 0.0, 0.0);

    core_valve_kin_cfg_default(&cl->vt_edit, VT_DOHC);
    cl->vt_edit.in_lobe.open_crank_deg = 355.0;
    cl->vt_edit.in_lobe.dur_crank_deg  = 215.0;
    cl->vt_edit.ex_lobe.open_crank_deg = 140.0;
    cl->vt_edit.ex_lobe.dur_crank_deg  = 215.0;
    core_valve_kin_apply_cfg(&cl->vt_params, &cl->vt_edit);
    core_td_reset(&cl->timing_drive, 0.0, 0.0);

    core_elec_init_default(&cl->elec);
    /* Planetary gear-reduction starter & 850 CCA AGM battery matched to 2.0L I4 compression */
    if (is_diesel) {
        cl->elec.batt.r_cell_ref_Ohm     = 0.0010;
        cl->elec.starter.gear_ratio      = 26.0;
        cl->elec.starter.k_t_Nm_per_A    = 0.048;
    } else {
        cl->elec.batt.r_cell_ref_Ohm     = 0.0014;
        cl->elec.starter.gear_ratio      = 20.0;
        cl->elec.starter.k_t_Nm_per_A    = 0.038;
    }
    cl->elec.starter.k_e_Vs_per_rad  = 0.017;
    cl->elec.starter.R_armature_Ohm  = 0.015;
    cl->elec.starter.I_no_load_A     = 28.0;
    core_es_vr_init(&cl->vr_ckp);
    core_es_schmitt_init(&cl->schmitt_ckp, 0.04, 0.15, 5.0, 0);
    core_es_schmitt_init(&cl->schmitt_cmp, 1.50, 3.00, 5.0, 0);
    core_es_ntc_init(&cl->ntc_clt);
    core_es_piezo_init(&cl->piezo_knock);

    core_fuel_init(&cl->fuel,
                   is_diesel ? FUEL_SYS_CRDI : FUEL_SYS_PORT_EFI,
                   is_diesel ? FUEL_DIESEL   : FUEL_GASOLINE);
    core_intake_init(&cl->intake,
                     is_diesel ? THROT_DIESEL_NONE : THROT_ETC,
                     IDLE_NONE_ETC,
                     is_diesel ? FAL_CRDI : FAL_PORT_EFI);
    if (!is_diesel) {
        cl->intake.cfg.throt_diam_m = 0.040;   /* 40 mm throttle body matched to 2.0L I4 */
        cl->intake.cfg.man_vol_m3   = 0.0014;  /* 1.4 L intake plenum */
    }
    core_exh_init_default(&cl->exh);
    core_pcv_ac_init(&cl->pcv_ac, AC_TYPE_FIXED_CLUTCH);
    core_oil_init(&cl->oil_sys, OIL_SAE_5W30, T0);
    core_oil_circuit_init(&cl->oil_circuit, OP_DRV_CRANK_DIRECT);
    core_bearing_default(&cl->main_brg_geom, 0.055, 0.024, 2.5e-5);
    core_bearing_default(&cl->rod_brg_geom,  0.048, 0.022, 2.5e-5);
    core_cooling_init(&cl->cooling, WP_DRV_BELT, T0);
    core_bh_init(&cl->block_head, MAT_CAST_IRON, MAT_ALUMINUM_356, T0);
    cl->block_head.cfg.mount_external = 1;
    core_bm_init(&cl->bal_mount_cfg, &cl->bal_mount, &cl->crank_cfg, cl->block_head.cfg.m_total_kg);
    core_smoke_init(&cl->smoke,
                    is_diesel ? SMOKE_ENG_DIESEL : SMOKE_ENG_GASOLINE,
                    is_diesel ? 1 : 0);

    core_harness_init_default(&cl->harness);
    for (k = 0; k < 16; ++k) {
        cl->harness.cfg.act[core_harness_ign_pin(k)].r_src_Ohm = 0.03; /* Direct switched +12V ignition relay feed */
    }
    cl->harness.cfg.sens[HPIN_CLT].is_differential     = 1; /* Dedicated 2-wire NTC sensor ground return */
    cl->harness.cfg.sens[HPIN_OIL_P].is_differential   = 1; /* 3-wire transducer ECU AGND return */
    cl->harness.cfg.sens[HPIN_RAIL_P].is_differential  = 1; /* 3-wire transducer ECU AGND return */
    cl->harness.cfg.sens[HPIN_BOOST_P].is_differential = 1; /* 3-wire transducer ECU AGND return */
    cl->harness.cfg.sens[HPIN_TPS1].is_differential    = 1; /* ETC TPS ECU sensor-ground return */
    cl->harness.cfg.sens[HPIN_TPS2].is_differential    = 1; /* ETC TPS ECU sensor-ground return */
    cl->harness.cfg.sens[HPIN_APP1].is_differential    = 1; /* Cabin pedal sensor ECU AGND return */
    cl->harness.cfg.sens[HPIN_APP2].is_differential    = 1; /* Cabin pedal sensor ECU AGND return */
    cl->harness.cfg.sens[HPIN_DPF_DP].is_differential  = 1; /* 3-wire transducer ECU AGND return */
    core_ecuf_init_default(&cl->ecu_fnd);
    cl->ecu_fnd.cfg.cmp_ref_rise_deg   = 657.0;
    cl->ecu_fnd.cfg.cmp_corr_tol_deg   = 10.0;
    cl->ecu_fnd.cfg.p_rail_sens_max_pa = is_diesel ? 2.0e8 : 5.0e5;
    core_ecuc_init(&cl->ecu_ctrl, eng_type);
    cl->ecu_ctrl.cfg.ww_x     = (cl->fuel.cfg.sys_type == FUEL_SYS_PORT_EFI)
                              ? cl->ww_x : 0.0;
    cl->ecu_ctrl.cfg.ww_tau_s = cl->ww_tau_s;
    cl->ecu_ctrl.cfg.n_cyl              = cl->crank_cfg.n_cyl;
    cl->ecu_ctrl.cfg.V_cyl_disp_m3      = cl->crank_cfg.V_d;
    cl->ecu_ctrl.cfg.ckp_tdc_offset_deg = cl->tw_ckp.tdc_offset_deg;
    for (k = 0; k < cl->crank_cfg.n_cyl && k < 16; ++k) {
        cl->ecu_ctrl.cfg.fire_offset_deg[k] = cl->crank_cfg.fire_offset[k] * (180.0 / CORE_PI);
    }
    if (!is_diesel) {
        cl->ecu_ctrl.cfg.idle_base_duty = 0.065;
        cl->ecu_ctrl.cfg.kp_idle        = 1.6e-4;
        cl->ecu_ctrl.cfg.ki_idle        = 1.2e-4;
        cl->ecu_ctrl.cfg.kd_idle        = 3.5e-5;
    }

    cl->ctrl_key_run  = 1;
    cl->ecu_kick_wdt  = 1;

    for (k = 0; k < cl->crank_cfg.n_cyl; ++k) {
        core_ign_init_default(&cl->ign_coil[k]);
        core_es_inj_init(&cl->inj_drv[k], is_diesel ? INJ_DRV_PEAK_HOLD : INJ_DRV_SATURATED);
        core_comb_init(&cl->comb[k],
                       is_diesel ? COMB_MODE_CI_DIESEL : COMB_MODE_SI_GASOLINE,
                       cl->crank_cfg.B, cl->crank_cfg.S, cl->crank_cfg.cr);
        core_pr_init_default(&cl->piston_ring[k]);
        cl->piston_ring[k].cfg.piston_diam_cold_m = 0.08586; /* 70 um radial cold skirt clearance for CI block */
    }

    cl_settle_initial_bus(cl, T0);
}

void sim_cl_set_1d_euler(SimClosedLoop *cl, int32_t enable)
{
    int32_t next_en = (enable != 0) ? 1 : 0;
    if (!cl) {
        return;
    }
    if (next_en == cl->enable_1d_euler) {
        return;
    }
    cl->enable_1d_euler = next_en;
    if (!cl->initialized) {
        return;
    }
    if (next_en) {
        cl_init_1d_runners(cl);
    } else {
        int k;
        double p_in = cl->sock_next.intake_out.p_man_pa;
        double T_in = core_clamp(cl->env.out.T_amb_K +
                                 cl->intercooler_bypass * core_max(cl->sock_next.exh_out.T_comp_out_K - cl->env.out.T_amb_K, 0.0),
                                 CORE_T_MIN, 600.0);
        double p_ex = cl->sock_next.exh_out.p_exh_man_pa;
        double T_ex = core_max(cl->sock_next.exh_T_avg_K, 300.0);
        for (k = 0; k < KIN_MAX_CYL; ++k) {
            cl->sock_next.p_port_in_pa[k] = p_in;
            cl->sock_next.T_port_in_K[k]  = T_in;
            cl->sock_next.p_port_ex_pa[k] = p_ex;
            cl->sock_next.T_port_ex_K[k]  = T_ex;
            cl->sock_cur.p_port_in_pa[k]  = p_in;
            cl->sock_cur.T_port_in_K[k]   = T_in;
            cl->sock_cur.p_port_ex_pa[k]  = p_ex;
            cl->sock_cur.T_port_ex_K[k]   = T_ex;
        }
        cl->sock_next.runner_in_dp_pa           = 0.0;
        cl->sock_next.runner_ex_dp_pa           = 0.0;
        cl->sock_next.exhaust_collector_wave_pa = 0.0;
        cl->sock_cur.runner_in_dp_pa            = 0.0;
        cl->sock_cur.runner_ex_dp_pa            = 0.0;
        cl->sock_cur.exhaust_collector_wave_pa  = 0.0;
        cl->acc_1ms_runner_in_kg      = 0.0;
        cl->acc_1ms_runner_ex_kg      = 0.0;
        cl->acc_1ms_runner_ex_pos_kg  = 0.0;
        cl->acc_1ms_runner_ex_mT      = 0.0;
        cl->acc_10ms_runner_ex_kg     = 0.0;
        cl->acc_10ms_runner_ex_pos_kg = 0.0;
        cl->acc_10ms_runner_ex_mT     = 0.0;
    }
}

static void cl_emit_state_transitions(SimClosedLoop *cl, int include_tick_signals)
{
    int i;
    int8_t cur_mil  = (int8_t)(cl->ecu_fnd.out.mil_on ? 1 : 0);
    int8_t cur_limp = (int8_t)(cl->ecu_fnd.out.limp_home ? 1 : 0);

    for (i = 1; i < ECU_DTC_MAX; ++i) {
        uint8_t cur_st = (uint8_t)cl->ecu_fnd.diag.status[i];
        uint8_t prv_st = cl->evt_prev_dtc[i];
        if (cur_st != prv_st) {
            uint32_t tr = (cur_st == DTC_ST_CONFIRMED) ? SIM_EVT_DTC_CONFIRMED
                        : ((cur_st == DTC_ST_PENDING) ? SIM_EVT_DTC_PENDING : SIM_EVT_DTC_CLEARED);
            sim_event_ring_push(&cl->events, cl->tick_curr_u64, cl->t_curr_s,
                                (uint16_t)SIM_EVT_DTC_TRANS, (uint16_t)i, tr,
                                cl->sock_next.omega_crank * (30.0 / CORE_PI));
            cl->evt_prev_dtc[i] = cur_st;
        }
    }

    if (cur_mil != cl->evt_prev_mil || cur_limp != cl->evt_prev_limp) {
        uint32_t fl      = ((cur_mil ? 1u : 0u) << 0) | ((cur_limp ? 1u : 0u) << 1);
        uint16_t prev_fl = (uint16_t)(((cl->evt_prev_mil ? 1u : 0u) << 0) |
                                      ((cl->evt_prev_limp ? 1u : 0u) << 1));
        sim_event_ring_push(&cl->events, cl->tick_curr_u64, cl->t_curr_s,
                            (uint16_t)SIM_EVT_MIL_LIMP, prev_fl, fl,
                            (double)cl->ecu_fnd.out.dtc_active_count);
        cl->evt_prev_mil  = cur_mil;
        cl->evt_prev_limp = cur_limp;
    }

    if (include_tick_signals) {
        int8_t cur_sync = (int8_t)cl->ecu_fnd.out.sync_mode;
        int8_t cur_cfl  = (int8_t)((cl->flags & SIM_WARN_CFL_SAT) ? 1 : 0);
        int8_t cur_knk  = (int8_t)(cl->sock_next.knock_detected ? 1 : 0);

        if (cur_sync != cl->evt_prev_sync) {
            uint32_t fl = (cur_sync == ECU_SYNC_FULL_720) ? SIM_EVT_SYNC_LOCK : SIM_EVT_SYNC_LOSS;
            sim_event_ring_push(&cl->events, cl->tick_curr_u64, cl->t_curr_s,
                                (uint16_t)SIM_EVT_SYNC_TRANS, (uint16_t)cur_sync, fl,
                                cl->ecu_fnd.out.rpm);
            cl->evt_prev_sync = cur_sync;
        }
        if (cur_knk && !cl->evt_prev_knock) {
            sim_event_ring_push(&cl->events, cl->tick_curr_u64, cl->t_curr_s,
                                (uint16_t)SIM_EVT_KNOCK_ONSET, 0u, 1u,
                                cl->sock_next.v_knock_piezo_V);
        }
        cl->evt_prev_knock = cur_knk;

        if (cur_cfl != cl->evt_prev_cfl_sat) {
            sim_event_ring_push(&cl->events, cl->tick_curr_u64, cl->t_curr_s,
                                (uint16_t)SIM_EVT_CFL_SAT, (uint16_t)cur_cfl, cl->flags,
                                0.0);
            cl->evt_prev_cfl_sat = cur_cfl;
        }
    }
}

int sim_cl_step_tick(SimClosedLoop *cl)
{
    if (!cl || !cl->initialized) {
        return (int)SIM_ERR_CONFIG;
    }

    if (cl->replay_queue.armed && !cl->replay_queue.injecting) {
        cl->replay_queue.injecting = 1u;
        while (cl->replay_queue.cursor < cl->replay_queue.count) {
            const SimReplayCmd *rc = &cl->replay_queue.items[cl->replay_queue.cursor];
            if (rc->tick_u64 < cl->clk.tick) {
                cl->replay_queue.cursor++;
                continue;
            }
            if (rc->tick_u64 > cl->clk.tick) {
                break;
            }
            cl->replay_queue.cursor++;
            cl->replay_queue.applied++;
            (void)sim_cl_apply_cmd24(cl, rc->cmd_24B, 0);
        }
        cl->replay_queue.injecting = 0u;
    }

    cl->tick_prev_u64 = cl->tick_curr_u64;
    cl->t_prev_s      = cl->t_curr_s;
    memcpy(cl->pose_prev, cl->pose, sizeof(cl->pose_prev));
    cl->bm_prev       = cl->bal_mount;

    core_clock_step(&cl->clk, &cl->clk_flags);
    cl->sock_cur = cl->sock_next;

    if (cl->clk_flags.run_fast) {
        cl_step_fast(cl, cl->clk_flags.dt_fast_s);
    }
    if (cl->enable_1d_euler && cl->clk_flags.run_1d) {
        cl_step_1d_runners(cl, cl->clk_flags.dt_1d_s);
    }
    if (cl->clk_flags.run_med) {
        cl_step_med(cl, cl->clk_flags.dt_med_s);
    }
    if (cl->clk_flags.run_slow) {
        cl_step_slow(cl, cl->clk_flags.dt_slow_s);
    }

    cl->tick_curr_u64 = cl->clk.tick;
    cl->t_curr_s      = cl->clk.time_s;
    cl_emit_state_transitions(cl, 1);

    if (!isfinite(cl->crank.theta) || !isfinite(cl->crank.omega) ||
        !isfinite(cl->sock_next.intake_out.p_man_pa) ||
        !isfinite(cl->sock_next.cool_T_eng_K) ||
        !isfinite(cl->sock_next.p_port_in_pa[0]) ||
        !isfinite(cl->sock_next.p_port_ex_pa[0]) ||
        (cl->flags & SIM_ERR_NAN)) {
        cl->flags |= SIM_ERR_NAN;
        return -1;
    }

    if (cl->checkpoints.interval_ticks > 0u &&
        (cl->clk.tick % (uint64_t)cl->checkpoints.interval_ticks) == 0ULL) {
        SimCheckpoint ckpt;
        sim_cl_compute_digest(cl, &ckpt);
        sim_ckpt_ring_push(&cl->checkpoints, &ckpt);
    }
    return 0;
}

int sim_cl_step_duration(SimClosedLoop *cl, double duration_s)
{
    uint64_t n_ticks, i;
    double dt_base;

    if (!cl || !cl->initialized || !isfinite(duration_s) || duration_s < 0.0) {
        return (int)SIM_ERR_CONFIG;
    }
    dt_base = (double)cl->clk.cfg.dt_ns * 1.0e-9;
    if (dt_base <= 0.0) {
        return (int)SIM_ERR_CONFIG;
    }
    n_ticks = (uint64_t)floor(duration_s / dt_base + 0.5);
    for (i = 0ULL; i < n_ticks; ++i) {
        if (sim_cl_step_tick(cl) != 0) {
            return -1;
        }
    }
    return 0;
}

int sim_cl_step_host_frame(SimClosedLoop *cl, double frame_dt)
{
    double dt_base, t_next, t_target;
    int steps = 0;

    if (!cl || !cl->initialized || !isfinite(frame_dt) || frame_dt < 0.0) {
        return 0;
    }
    dt_base = (double)cl->clk.cfg.dt_ns * 1.0e-9;
    if (dt_base <= 0.0) {
        return 0;
    }

    t_next = cl->host_t_wall + frame_dt;
    cl->host_t_comp += (fabs(cl->host_t_wall) >= fabs(frame_dt))
        ? (cl->host_t_wall - t_next) + frame_dt
        : (frame_dt - t_next) + cl->host_t_wall;
    cl->host_t_wall = t_next;
    t_target = cl->host_t_wall + cl->host_t_comp;

    while (cl->clk.time_s + dt_base <= t_target + 1.0e-12 * dt_base) {
        if (sim_cl_step_tick(cl) != 0) {
            break;
        }
        steps++;
    }
    return steps;
}

void sim_cl_set_controls(SimClosedLoop *cl, int key_run, int key_crank,
                         double pedal, int ac_clutch_cmd,
                         double dyno_torque_nm, int clutch_engaged)
{
    if (!cl) {
        return;
    }
    cl->ctrl_key_run        = (key_run != 0 || key_crank != 0) ? 1 : 0;
    cl->ctrl_key_crank      = (key_crank != 0) ? 1 : 0;
    cl->ctrl_pedal          = isfinite(pedal) ? core_clamp(pedal, 0.0, 1.0) : 0.0;
    cl->ctrl_ac_clutch_cmd  = (ac_clutch_cmd != 0) ? 1 : 0;
    if (cl->ecu_ctrl.cfg.eng_type == ECUC_ENG_SI_GASOLINE) {
        cl->ecu_ctrl.cfg.idle_base_duty = cl->ctrl_ac_clutch_cmd ? 0.092 : 0.065;
    }
    cl->ctrl_dyno_torque_Nm = isfinite(dyno_torque_nm) ? core_max(dyno_torque_nm, 0.0) : 0.0;
    cl->ctrl_clutch_engaged = (clutch_engaged != 0) ? 1 : 0;
    if (cl->ctrl_dyno_torque_Nm > 0.0 && cl->ctrl_clutch_engaged) {
        cl->env.cfg.dyno_mode = DYNO_CONST_TORQUE;
    } else if (!cl->ctrl_clutch_engaged) {
        cl->env.cfg.dyno_mode = DYNO_FREE_NEUTRAL;
    }
}

void sim_cl_get_telemetry(const SimClosedLoop *cl, SimClTelemetry *out)
{
    const SimClSocketBus *s;
    if (!cl || !out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    s = &cl->sock_next;

    out->time_s          = cl->clk.time_s;
    out->tick            = cl->clk.tick;
    out->rpm             = s->omega_crank * (30.0 / CORE_PI);
    out->ecu_rpm         = s->ecu_fnd_out.rpm;
    out->map_pa          = s->intake_out.p_man_pa;
    out->p_rail_pa       = s->fuel_out.p_rail_pa;
    out->p_boost_pa      = s->exh_out.p_boost_pa;
    out->lambda          = s->comb_lambda_avg;
    out->t_coolant_K     = s->cool_T_eng_K;
    out->t_head_K        = s->bh_out.T_head_K;
    out->t_block_K       = s->bh_out.T_block_K;
    out->t_oil_K         = s->oil_T_K;
    out->p_oil_pa        = s->oil_p_gallery_pa;
    out->opacity_pct     = s->smoke_out.opacity_pct;
    out->v_batt_V        = s->v_bus_V;
    out->etc_cmd         = s->ecu_ctrl_out.etc_cmd;
    out->app_frac        = s->ecu_ctrl_out.pedal_est_frac;
    out->etc_duty        = s->ecu_ctrl_out.etc_duty;
    out->tps_frac        = s->intake_out.throt_frac;
    out->v_app1_V        = s->harness_out.v_sens_ecu_V[HPIN_APP1];
    out->v_app2_V        = s->harness_out.v_sens_ecu_V[HPIN_APP2];
    out->v_tps1_V        = s->harness_out.v_sens_ecu_V[HPIN_TPS1];
    out->v_tps2_V        = s->harness_out.v_sens_ecu_V[HPIN_TPS2];
    out->throt_angle_deg = s->intake_out.throt_angle_deg;
    out->wg_cmd          = s->ecu_ctrl_out.wg_cmd;
    out->stft            = s->ecu_ctrl_out.stft;
    out->ltft            = s->ecu_ctrl_out.ltft;
    out->sync_mode       = (int32_t)s->ecu_fnd_out.sync_mode;
    out->dtc_count       = s->ecu_fnd_out.dtc_active_count;
    out->mil_on          = s->ecu_fnd_out.mil_on;
    out->limp_home       = s->ecu_fnd_out.limp_home;
    out->ac_engaged      = (s->pcv_out.ac_clutch_frac > 0.5) ? 1 : 0;
    out->flags           = cl->flags;
}

void sim_cl_set_harness_sens_fault(SimClosedLoop *cl, HarnessSensPin pin, WireFaultType fault)
{
    if (!cl || pin < 0 || pin >= HARNESS_SENS_COUNT) {
        return;
    }
    cl->harness.cfg.sens[pin].fault = fault;
}

void sim_cl_set_harness_act_fault(SimClosedLoop *cl, HarnessActPin pin, WireFaultType fault)
{
    if (!cl || pin < 0 || pin >= HARNESS_ACT_COUNT) {
        return;
    }
    cl->harness.cfg.act[pin].fault = fault;
}

void sim_cl_set_harness_gnd_corroded(SimClosedLoop *cl, int32_t corroded)
{
    if (!cl) {
        return;
    }
    cl->harness.cfg.fault_gnd_corroded = corroded ? 1 : 0;
}

void sim_cl_swap_harness_sens_pins(SimClosedLoop *cl, HarnessSensPin a, HarnessSensPin b)
{
    if (!cl) {
        return;
    }
    core_harness_swap_sens_pins(&cl->harness, (int)a, (int)b);
}

void sim_cl_set_engine_fault(SimClosedLoop *cl, SimClEngineFaultId fault_id, double value)
{
    int on = (value != 0.0) ? 1 : 0;
    if (!cl) {
        return;
    }
    switch (fault_id) {
    case CL_FAULT_RING_STUCK_CYL0:
        cl->piston_ring[0].cfg.fault_ring_stuck = on;
        break;
    case CL_FAULT_VALVE_LEAK_CYL0:
        cl->comb[0].cfg.fault_valve_leak_m2 = core_max(value, 0.0);
        break;
    case CL_FAULT_ETC_LIMP:
        cl->intake.cfg.fault_etc_limp = on;
        break;
    case CL_FAULT_VAC_LEAK:
        cl->intake.cfg.fault_vac_leak_m2 = core_max(value, 0.0);
        break;
    case CL_FAULT_WG_STUCK_CLOSED:
        cl->exh.cfg.fault_wg_stuck_closed = on;
        break;
    case CL_FAULT_WG_STUCK_OPEN:
        cl->exh.cfg.fault_wg_stuck_open = on;
        break;
    case CL_FAULT_O2_OPEN:
        cl->exh.cfg.fault_o2_open = on;
        break;
    case CL_FAULT_HEAD_GASKET_BLOWN:
        cl->block_head.cfg.fault_gasket_blown = on;
        break;
    case CL_FAULT_COOL_PUMP_BROKEN:
        cl->cooling.cfg.fault_drive_broken = on;
        break;
    case CL_FAULT_COOL_THERMO_CLOSED:
        cl->cooling.cfg.fault_thermo_stuck_closed = on;
        break;
    case CL_FAULT_OIL_STARVE:
        cl->oil_circuit.cfg.fault_pickup_clog_frac = core_clamp(value, 0.0, 1.0);
        cl->oil_sys.cfg.fault_starve_frac          = core_clamp(value, 0.0, 1.0);
        break;
    case CL_FAULT_FUEL_LP_DEAD:
        cl->fuel.cfg.fault_lp_dead = on;
        break;
    case CL_FAULT_FUEL_FILTER_CLOG:
        cl->fuel.cfg.filter_clog_frac = core_clamp(value, 0.0, 0.999);
        break;
    case CL_FAULT_IGN_OPEN_PRI_CYL0:
        cl->ign_coil[0].cfg.fault_open_pri = on;
        break;
    case CL_FAULT_PLUG_FOULED_CYL0:
        cl->ign_coil[0].cfg.fault_plug_fouled = on;
        break;
    case CL_FAULT_PCV_STUCK_OPEN:
        cl->pcv_ac.cfg.fault_pcv_stuck_open = on;
        break;
    case CL_FAULT_AC_SEIZED:
        cl->pcv_ac.cfg.fault_ac_seized = on;
        break;
    case CL_FAULT_TIMING_JUMPED_TEETH: {
        int32_t prev_t = cl->timing_drive.cfg.fault_jumped_teeth;
        int32_t new_t  = (int32_t)value;
        double r       = (cl->timing_drive.cfg.ratio > 0.0) ? cl->timing_drive.cfg.ratio : 2.0;
        double z_cam   = (double)(cl->timing_drive.cfg.z_cam > 0 ? cl->timing_drive.cfg.z_cam : 48);
        double tooth_rad = CORE_TWO_PI / z_cam;
        cl->timing_drive.cfg.fault_jumped_teeth = new_t;
        cl->timing_drive.theta_cam_rad -= (double)(new_t - prev_t) * tooth_rad;
        if (new_t == 0) {
            cl->timing_drive.theta_cam_rad += (double)cl->timing_drive.jumped_teeth_accum * tooth_rad;
            cl->timing_drive.jumped_teeth_accum = 0;
        }
        cl->timing_drive.phase_error_crank_deg =
            (cl->timing_drive.theta_cam_rad - cl->crank.theta / r) * r * (180.0 / CORE_PI);
        break;
    }
    case CL_FAULT_DPF_CLOGGED:
        cl->smoke.cfg.fault_dpf_clogged = on;
        break;
    case CL_FAULT_TIMING_SNAPPED:
        cl->timing_drive.cfg.fault_snapped = on;
        if (!on) {
            double r = (cl->timing_drive.cfg.ratio > 0.0) ? cl->timing_drive.cfg.ratio : 2.0;
            core_td_reset(&cl->timing_drive, cl->crank.theta, cl->crank.omega);
            cl->timing_drive.phase_error_crank_deg =
                (cl->timing_drive.theta_cam_rad - cl->crank.theta / r) * r * (180.0 / CORE_PI);
        }
        break;
    case CL_FAULT_PULLEY_DELAM:
        cl->pulley.cfg.fault_delaminated = on;
        break;
    case CL_FAULT_BAL_BELT_BROKEN:
        cl->bal_mount_cfg.bal.fault_belt_broken = on;
        break;
    case CL_FAULT_BAL_PHASE_180:
        cl->bal_mount_cfg.bal.phase_err_rad = on ? CORE_PI : 0.0;
        break;
    case CL_FAULT_AIR_FILTER_CLOG:
        cl->intake.cfg.filter_clog_frac = core_clamp(value, 0.0, 0.99);
        break;
    case CL_FAULT_TURBO_SEAL_LEAK:
        cl->fault_turbo_seal = on;
        break;
    case CL_FAULT_DPF_REMOVED:
        cl->smoke.cfg.fault_dpf_removed = on;
        break;
    case CL_FAULT_MOUNT_TORN:
        cl->bal_mount_cfg.fault_mount_torn  = on;
        cl->block_head.cfg.fault_mount_torn = on;
        cl->pulley.cfg.fault_mount_torn     = on;
        break;
    default:
        break;
    }
}

void sim_cl_set_balancer_enabled(SimClosedLoop *cl, int32_t enabled)
{
    if (!cl) {
        return;
    }
    if (cl->bal_mount_cfg.bal.mode == BAL_MODE_NONE) {
        cl->bal_mount_cfg.bal.enabled = 0;
        return;
    }
    cl->bal_mount_cfg.bal.enabled = enabled ? 1 : 0;
}

void sim_cl_clear_dtcs(SimClosedLoop *cl)
{
    if (!cl) {
        return;
    }
    cl->ign_pri_hold_s = 0.0;
    cl->inj_ckt_hold_s = 0.0;
    core_ecu_clear_dtcs(&cl->ecu_fnd);
    cl->sock_cur.ecu_fnd_out  = cl->ecu_fnd.out;
    cl->sock_next.ecu_fnd_out = cl->ecu_fnd.out;
    cl_emit_state_transitions(cl, 0);
}

uint32_t sim_cl_event_count(const SimClosedLoop *cl)
{
    if (!cl || !cl->initialized) return 0u;
    return cl->events.count;
}

const SimEvent *sim_cl_event_get(const SimClosedLoop *cl, uint32_t idx)
{
    if (!cl || !cl->initialized || idx >= cl->events.count) return NULL;
    return &cl->events.items[(cl->events.head + idx) % SIM_EVENT_RING_CAP];
}

void sim_cl_event_clear(SimClosedLoop *cl)
{
    if (!cl) return;
    sim_event_ring_clear(&cl->events);
}

/* ============================================================================
 * Phase M8 — Multi-Rate Divider, Canonical State Digest, Checkpoints & Replay
 * ============================================================================ */

int sim_cl_set_1d_divider(SimClosedLoop *cl, uint32_t div_1d)
{
    if (!cl) return -1;
    return core_clock_set_1d_divider(&cl->clk, div_1d);
}

uint32_t sim_cl_get_1d_divider(const SimClosedLoop *cl)
{
    if (!cl) return 2u;
    return (cl->clk.cfg.div_1d > 0u) ? cl->clk.cfg.div_1d : 2u;
}

/* Smoke fault presets (M10 Task 4; API name kept for M8 replay/WS
 * command compatibility). Each preset injects only real plant faults;
 * the smoke itself emerges from lambda/Q_oil/coolant physics. The old
 * demo gains (afr_stoich=8.5, soot onset lambda 4.2, sigma_blue x8.75,
 * yield boost) are removed. Preset 0 clears exactly these faults. */
void sim_cl_set_smoke_demo(SimClosedLoop *cl, int32_t demo_id)
{
    int k;
    if (!cl || !cl->initialized) {
        return;
    }
    cl->ecu_ctrl.ltft                    = 0.0;
    cl->ecu_ctrl.stft_i                  = 0.0;
    cl->exh.cfg.fault_o2_open            = 0;
    cl->exh.cfg.fault_wg_stuck_open      = 0;
    cl->intake.cfg.filter_clog_frac      = 0.0;
    cl->smoke.cfg.fault_dpf_removed      = 0;
    cl->fault_turbo_seal                 = 0;
    cl->block_head.cfg.fault_gasket_blown = 0;
    for (k = 0; k < cl->crank_cfg.n_cyl && k < KIN_MAX_CYL; ++k) {
        cl->piston_ring[k].cfg.fault_ring_stuck = 0;
        cl->piston_ring[k].cfg.ring_wear_frac   = 0.0;
    }

    if (demo_id == 1) {
        /* Black: air starvation (clogged filter + WG stuck open on
         * turbo engines) drives lambda down / turbo lag rich, O2 open
         * defeats SI closed-loop correction, DPF removed lets the
         * engine-out soot reach the tailpipe. */
        cl->intake.cfg.filter_clog_frac = 0.85;
        cl->exh.cfg.fault_o2_open       = 1;
        cl->exh.cfg.fault_wg_stuck_open = 1;
        cl->smoke.cfg.fault_dpf_removed = 1;
    } else if (demo_id == 2) {
        /* Blue: worn + stuck rings on all cylinders plus turbo seal
         * leak; Q_oil transport does the rest. */
        for (k = 0; k < cl->crank_cfg.n_cyl && k < KIN_MAX_CYL; ++k) {
            cl->piston_ring[k].cfg.fault_ring_stuck = 1;
            cl->piston_ring[k].cfg.ring_wear_frac   = 1.0;
        }
        cl->fault_turbo_seal = 1;
    } else if (demo_id == 3) {
        /* White: blown head gasket coolant leak. */
        sim_cl_set_engine_fault(cl, CL_FAULT_HEAD_GASKET_BLOWN, 1.0);
    }
}

int sim_cl_set_sil_sens_fault(SimClosedLoop *cl, int32_t sock_id, int32_t fault_flags)
{
    static const HarnessSensPin k_sock_pin[HARNESS_SENS_COUNT] = {
        HPIN_CKP, HPIN_CMP, HPIN_MAP, HPIN_CLT,
        HPIN_RAIL_P, HPIN_O2, HPIN_TPS1, HPIN_TPS2,
        HPIN_IAT, HPIN_KNOCK, HPIN_VBATT, HPIN_OIL_P,
        HPIN_BOOST_P, HPIN_APP1, HPIN_APP2, HPIN_DPF_DP
    };
    WireFaultType wf = WIRE_FAULT_NONE;
    if (!cl || !cl->initialized || sock_id < 0 || sock_id >= HARNESS_SENS_COUNT) {
        return -1;
    }
    if (fault_flags == 1)      wf = WIRE_FAULT_OPEN;
    else if (fault_flags == 2) wf = WIRE_FAULT_SHORT_GND;
    else if (fault_flags == 4) wf = WIRE_FAULT_SHORT_VBATT;
    else if (fault_flags == 3) wf = WIRE_FAULT_SHORT_VBATT;
    sim_cl_set_harness_sens_fault(cl, k_sock_pin[sock_id], wf);
    return 0;
}

typedef struct {
    uint32_t state[8];
    uint64_t bitlen;
    uint8_t  buf[64];
    uint32_t buflen;
} ClSha256Ctx;

static uint32_t cl_rotr32(uint32_t x, uint32_t n)
{
    return (x >> n) | (x << (32u - n));
}

static void cl_sha256_transform(ClSha256Ctx *ctx, const uint8_t block[64])
{
    static const uint32_t K[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
        0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
        0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
        0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
        0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
        0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
        0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
        0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
        0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
    };
    uint32_t w[64];
    uint32_t a, b, c, d, e, f, g, h;
    uint32_t i;

    for (i = 0u; i < 16u; ++i) {
        w[i] = ((uint32_t)block[i * 4u + 0u] << 24) |
               ((uint32_t)block[i * 4u + 1u] << 16) |
               ((uint32_t)block[i * 4u + 2u] << 8)  |
               ((uint32_t)block[i * 4u + 3u]);
    }
    for (i = 16u; i < 64u; ++i) {
        uint32_t s0 = cl_rotr32(w[i - 15u], 7u) ^ cl_rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
        uint32_t s1 = cl_rotr32(w[i - 2u], 17u) ^ cl_rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }

    a = ctx->state[0]; b = ctx->state[1]; c = ctx->state[2]; d = ctx->state[3];
    e = ctx->state[4]; f = ctx->state[5]; g = ctx->state[6]; h = ctx->state[7];

    for (i = 0u; i < 64u; ++i) {
        uint32_t S1 = cl_rotr32(e, 6u) ^ cl_rotr32(e, 11u) ^ cl_rotr32(e, 25u);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t temp1 = h + S1 + ch + K[i] + w[i];
        uint32_t S0 = cl_rotr32(a, 2u) ^ cl_rotr32(a, 13u) ^ cl_rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t temp2 = S0 + maj;

        h = g; g = f; f = e; e = d + temp1;
        d = c; c = b; b = a; a = temp1 + temp2;
    }

    ctx->state[0] += a; ctx->state[1] += b; ctx->state[2] += c; ctx->state[3] += d;
    ctx->state[4] += e; ctx->state[5] += f; ctx->state[6] += g; ctx->state[7] += h;
}

static void cl_sha256_init(ClSha256Ctx *ctx)
{
    ctx->state[0] = 0x6a09e667u; ctx->state[1] = 0xbb67ae85u;
    ctx->state[2] = 0x3c6ef372u; ctx->state[3] = 0xa54ff53au;
    ctx->state[4] = 0x510e527fu; ctx->state[5] = 0x9b05688cu;
    ctx->state[6] = 0x1f83d9abu; ctx->state[7] = 0x5be0cd19u;
    ctx->bitlen   = 0ULL;
    ctx->buflen   = 0u;
    memset(ctx->buf, 0, sizeof(ctx->buf));
}

static void cl_sha256_update(ClSha256Ctx *ctx, const uint8_t *data, uint32_t len)
{
    uint32_t i;
    for (i = 0u; i < len; ++i) {
        ctx->buf[ctx->buflen++] = data[i];
        if (ctx->buflen == 64u) {
            cl_sha256_transform(ctx, ctx->buf);
            ctx->bitlen += 512ULL;
            ctx->buflen  = 0u;
        }
    }
}

static void cl_sha256_final(ClSha256Ctx *ctx, uint8_t out_hash[32])
{
    uint64_t total_bits = ctx->bitlen + ((uint64_t)ctx->buflen * 8ULL);
    uint32_t i = ctx->buflen;

    if (i < 56u) {
        ctx->buf[i++] = 0x80u;
        while (i < 56u) ctx->buf[i++] = 0x00u;
    } else {
        ctx->buf[i++] = 0x80u;
        while (i < 64u) ctx->buf[i++] = 0x00u;
        cl_sha256_transform(ctx, ctx->buf);
        memset(ctx->buf, 0, 56u);
    }

    ctx->buf[56] = (uint8_t)(total_bits >> 56);
    ctx->buf[57] = (uint8_t)(total_bits >> 48);
    ctx->buf[58] = (uint8_t)(total_bits >> 40);
    ctx->buf[59] = (uint8_t)(total_bits >> 32);
    ctx->buf[60] = (uint8_t)(total_bits >> 24);
    ctx->buf[61] = (uint8_t)(total_bits >> 16);
    ctx->buf[62] = (uint8_t)(total_bits >> 8);
    ctx->buf[63] = (uint8_t)(total_bits);
    cl_sha256_transform(ctx, ctx->buf);

    for (i = 0u; i < 8u; ++i) {
        out_hash[i * 4u + 0u] = (uint8_t)(ctx->state[i] >> 24);
        out_hash[i * 4u + 1u] = (uint8_t)(ctx->state[i] >> 16);
        out_hash[i * 4u + 2u] = (uint8_t)(ctx->state[i] >> 8);
        out_hash[i * 4u + 3u] = (uint8_t)(ctx->state[i]);
    }
}

typedef struct {
    uint64_t    fnv64;
    ClSha256Ctx sha;
} ClDigestCtx;

static void dg_init(ClDigestCtx *d)
{
    d->fnv64 = 0xcbf29ce484222325ULL;
    cl_sha256_init(&d->sha);
}

static void dg_feed_bytes(ClDigestCtx *d, const uint8_t *p, uint32_t n)
{
    uint32_t i;
    for (i = 0u; i < n; ++i) {
        d->fnv64 ^= (uint64_t)p[i];
        d->fnv64 *= 0x100000001b3ULL;
    }
    cl_sha256_update(&d->sha, p, n);
}

static void dg_feed_u32(ClDigestCtx *d, uint32_t v)
{
    uint8_t b[4];
    b[0] = (uint8_t)(v);
    b[1] = (uint8_t)(v >> 8);
    b[2] = (uint8_t)(v >> 16);
    b[3] = (uint8_t)(v >> 24);
    dg_feed_bytes(d, b, 4u);
}

static void dg_feed_i32(ClDigestCtx *d, int32_t v)
{
    dg_feed_u32(d, (uint32_t)v);
}

static void dg_feed_u64(ClDigestCtx *d, uint64_t v)
{
    uint8_t b[8];
    b[0] = (uint8_t)(v);
    b[1] = (uint8_t)(v >> 8);
    b[2] = (uint8_t)(v >> 16);
    b[3] = (uint8_t)(v >> 24);
    b[4] = (uint8_t)(v >> 32);
    b[5] = (uint8_t)(v >> 40);
    b[6] = (uint8_t)(v >> 48);
    b[7] = (uint8_t)(v >> 56);
    dg_feed_bytes(d, b, 8u);
}

static void dg_feed_f64(ClDigestCtx *d, double v)
{
    double norm = (v == 0.0) ? 0.0 : v;
    uint64_t bits = 0ULL;
    memcpy(&bits, &norm, sizeof(bits));
    dg_feed_u64(d, bits);
}

static void dg_feed_pipe1d(ClDigestCtx *d, const Pipe1D *p)
{
    int i;
    int nc = p->n_cells;
    if (nc < 0) nc = 0;
    if (nc > PIPE_MAX_CELLS) nc = PIPE_MAX_CELLS;
    dg_feed_i32(d, (int32_t)nc);
    dg_feed_f64(d, p->mass);
    dg_feed_f64(d, p->energy);
    dg_feed_f64(d, p->momentum);
    dg_feed_f64(d, p->mdot_lo);
    dg_feed_f64(d, p->mdot_hi);
    for (i = 0; i < nc; ++i) {
        int base = (i + GHOST) * STRIDE_U;
        dg_feed_f64(d, p->U[base + 0]);
        dg_feed_f64(d, p->U[base + 1]);
        dg_feed_f64(d, p->U[base + 2]);
    }
}

void sim_cl_compute_digest(const SimClosedLoop *cl, SimStateDigest *out)
{
    static const uint8_t k_tag[8] = { 'H', 'M', 'S', 'M', '8', 'D', '0', '1' };
    ClDigestCtx d;
    int32_t n_cyl;
    int32_t k;

    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!cl || !cl->initialized) return;

    dg_init(&d);
    dg_feed_bytes(&d, k_tag, 8u);

    /* MasterClock & Mode */
    dg_feed_u64(&d, cl->clk.tick);
    dg_feed_u64(&d, cl->clk.cfg.dt_ns);
    dg_feed_u32(&d, cl->clk.cfg.div_fast);
    dg_feed_u32(&d, cl->clk.cfg.div_med);
    dg_feed_u32(&d, cl->clk.cfg.div_slow);
    dg_feed_u32(&d, cl->clk.cfg.div_1d);
    dg_feed_u64(&d, cl->clk.cnt_fast);
    dg_feed_u64(&d, cl->clk.cnt_med);
    dg_feed_u64(&d, cl->clk.cnt_slow);
    dg_feed_u64(&d, cl->clk.cnt_1d);
    dg_feed_f64(&d, cl->clk.time_s);

    n_cyl = (int32_t)cl->crank_cfg.n_cyl;
    if (n_cyl < 0) n_cyl = 0;
    if (n_cyl > KIN_MAX_CYL) n_cyl = KIN_MAX_CYL;

    dg_feed_i32(&d, (int32_t)cl->layout);
    dg_feed_i32(&d, (int32_t)cl->eng_type);
    dg_feed_i32(&d, cl->enable_1d_euler);
    dg_feed_i32(&d, cl->run_adaptive_reduced);
    dg_feed_u32(&d, cl->flags);
    dg_feed_i32(&d, n_cyl);
    dg_feed_i32(&d, cl->bal_mount_cfg.bal.enabled);

    /* Controls */
    dg_feed_i32(&d, cl->ctrl_key_run);
    dg_feed_i32(&d, cl->ctrl_key_crank);
    dg_feed_i32(&d, cl->ctrl_ac_clutch_cmd);
    dg_feed_i32(&d, cl->ctrl_clutch_engaged);
    dg_feed_f64(&d, cl->ctrl_pedal);
    dg_feed_f64(&d, cl->ctrl_dyno_torque_Nm);
    dg_feed_f64(&d, cl->ctrl_dyno_omega_tgt_rads);
    dg_feed_f64(&d, cl->ctrl_wind_head_ms);

    /* Crank state */
    dg_feed_f64(&d, cl->crank.theta);
    dg_feed_f64(&d, cl->crank.omega);
    dg_feed_f64(&d, cl->crank.alpha);
    dg_feed_f64(&d, cl->crank.J_eff);
    dg_feed_f64(&d, cl->crank.dJ_dth);
    dg_feed_f64(&d, cl->crank.tau_gas_total);
    dg_feed_f64(&d, cl->crank.tau_inertia_total);
    dg_feed_f64(&d, cl->crank.tau_fric);
    dg_feed_f64(&d, cl->crank.tau_acc);
    dg_feed_f64(&d, cl->crank.tau_load);
    dg_feed_f64(&d, cl->crank.tau_starter);
    dg_feed_f64(&d, cl->crank.t_wall);
    dg_feed_f64(&d, cl->crank.t_comp);
    dg_feed_f64(&d, cl->crank.t_sim);
    dg_feed_i32(&d, (int32_t)cl->crank.starter_engaged);
    dg_feed_u32(&d, (uint32_t)cl->crank.flags);

    /* Per-cylinder kinematic, thermodynamic, injection & 1D runner channels */
    for (k = 0; k < n_cyl; ++k) {
        const PoseFrame *pf = &cl->pose[k];
        const CombustionState *cb = &cl->comb[k];
        dg_feed_f64(&d, pf->theta_crank);
        dg_feed_f64(&d, pf->y_piston);
        dg_feed_f64(&d, pf->phi_conrod);
        dg_feed_f64(&d, pf->lift_in);
        dg_feed_f64(&d, pf->lift_ex);
        dg_feed_f64(&d, pf->p_cyl);
        dg_feed_f64(&d, pf->F_pin_x);
        dg_feed_f64(&d, pf->F_pin_y);

        dg_feed_f64(&d, cb->m_air_kg);
        dg_feed_f64(&d, cb->m_fuel_unburned_kg);
        dg_feed_f64(&d, cb->m_burned_kg);
        dg_feed_f64(&d, cb->T_cyl_K);
        dg_feed_f64(&d, cb->p_cyl_pa);
        dg_feed_f64(&d, cb->prev_theta_deg);
        dg_feed_f64(&d, cb->m_air_cycle_kg);
        dg_feed_f64(&d, cb->m_fuel_cycle_kg);
        dg_feed_f64(&d, cb->x_res_trapped);
        dg_feed_f64(&d, cb->lambda_cycle);
        dg_feed_f64(&d, cb->knock_integral);
        dg_feed_f64(&d, cb->knock_intensity);
        dg_feed_f64(&d, cb->work_cycle_J);
        dg_feed_f64(&d, cb->last_imep_pa);
        dg_feed_i32(&d, cb->ivc_latched);
        dg_feed_i32(&d, cb->comb_active);
        dg_feed_i32(&d, cb->comb_done);
        dg_feed_i32(&d, cb->knock_latched);
        dg_feed_i32(&d, cb->ci_ignited);

        dg_feed_f64(&d, cl->sock_next.p_port_in_pa[k]);
        dg_feed_f64(&d, cl->sock_next.T_port_in_K[k]);
        dg_feed_f64(&d, cl->sock_next.p_port_ex_pa[k]);
        dg_feed_f64(&d, cl->sock_next.T_port_ex_K[k]);
        dg_feed_f64(&d, cl->sock_next.mdot_fuel_cmd_inst_kgs[k]);
        dg_feed_f64(&d, cl->sock_next.inj_needle_open[k]);
        dg_feed_f64(&d, cl->sock_next.inj_current_A[k]);
        dg_feed_i32(&d, cl->sock_next.dwell_cmd[k]);
        dg_feed_i32(&d, cl->sock_next.inj_cmd[k]);
        dg_feed_f64(&d, cl->m_film_kg[k]);
        dg_feed_f64(&d, cl->m_port_vap_kg[k]);

        if (cl->enable_1d_euler) {
            dg_feed_pipe1d(&d, &cl->pipe_in[k]);
            dg_feed_pipe1d(&d, &cl->pipe_ex[k]);
        }
    }

    /* 6-DOF BalanceMountState */
    dg_feed_f64(&d, cl->bal_mount.theta_bal_L);
    dg_feed_f64(&d, cl->bal_mount.theta_bal_R);
    dg_feed_f64(&d, cl->bal_mount.tau_bal_drag_Nm);
    dg_feed_f64(&d, cl->bal_mount.F_bal_x);
    dg_feed_f64(&d, cl->bal_mount.F_bal_y);
    dg_feed_f64(&d, cl->bal_mount.M_bal_x);
    dg_feed_f64(&d, cl->bal_mount.M_bal_y);
    dg_feed_f64(&d, cl->bal_mount.M_bal_z);
    dg_feed_f64(&d, cl->bal_mount.F_raw_x);
    dg_feed_f64(&d, cl->bal_mount.F_raw_y);
    dg_feed_f64(&d, cl->bal_mount.F_net_x);
    dg_feed_f64(&d, cl->bal_mount.F_net_y);
    dg_feed_f64(&d, cl->bal_mount.M_raw_x);
    dg_feed_f64(&d, cl->bal_mount.M_raw_y);
    dg_feed_f64(&d, cl->bal_mount.M_net_x);
    dg_feed_f64(&d, cl->bal_mount.M_net_y);
    dg_feed_f64(&d, cl->bal_mount.M_net_z);
    dg_feed_f64(&d, cl->bal_mount.cg_x);
    dg_feed_f64(&d, cl->bal_mount.cg_y);
    dg_feed_f64(&d, cl->bal_mount.cg_z);
    dg_feed_f64(&d, cl->bal_mount.dcg_x);
    dg_feed_f64(&d, cl->bal_mount.dcg_y);
    dg_feed_f64(&d, cl->bal_mount.dcg_z);
    dg_feed_f64(&d, cl->bal_mount.disp_x);
    dg_feed_f64(&d, cl->bal_mount.disp_y);
    dg_feed_f64(&d, cl->bal_mount.disp_z);
    dg_feed_f64(&d, cl->bal_mount.vel_x);
    dg_feed_f64(&d, cl->bal_mount.vel_y);
    dg_feed_f64(&d, cl->bal_mount.vel_z);
    dg_feed_f64(&d, cl->bal_mount.roll_z);
    dg_feed_f64(&d, cl->bal_mount.pitch_x);
    dg_feed_f64(&d, cl->bal_mount.yaw_y);
    dg_feed_f64(&d, cl->bal_mount.w_roll);
    dg_feed_f64(&d, cl->bal_mount.w_pitch);
    dg_feed_f64(&d, cl->bal_mount.w_yaw);
    dg_feed_f64(&d, cl->bal_mount.acc_x);
    dg_feed_f64(&d, cl->bal_mount.acc_y);
    dg_feed_f64(&d, cl->bal_mount.acc_z);
    dg_feed_f64(&d, cl->bal_mount.vib_rms_ms2);
    dg_feed_f64(&d, cl->bal_mount.vib_rms_sq_ema);

    /* Thermo-Fluid & Electrical Socket Bus */
    dg_feed_f64(&d, cl->sock_next.env_out.p_amb_pa);
    dg_feed_f64(&d, cl->sock_next.env_out.T_amb_K);
    dg_feed_f64(&d, cl->sock_next.env_out.tau_load_Nm);
    dg_feed_f64(&d, cl->sock_next.env_out.v_veh_ms);
    dg_feed_f64(&d, cl->sock_next.v_bus_V);
    dg_feed_f64(&d, cl->sock_next.v_vr_ckp_V);
    dg_feed_f64(&d, cl->sock_next.v_hall_cmp_V);
    dg_feed_f64(&d, cl->sock_next.v_knock_piezo_V);
    dg_feed_i32(&d, cl->sock_next.ckp_dig);
    dg_feed_i32(&d, cl->sock_next.cmp_dig);
    dg_feed_f64(&d, cl->sock_next.intake_out.p_man_pa);
    dg_feed_f64(&d, cl->sock_next.intake_out.throt_angle_deg);
    dg_feed_f64(&d, cl->sock_next.intake_out.mdot_throt_kgs);
    dg_feed_f64(&d, cl->sock_next.intake_out.mdot_maf_kgs);
    dg_feed_f64(&d, cl->sock_next.fuel_out.p_rail_pa);
    dg_feed_f64(&d, cl->sock_next.fuel_out.mdot_inj_kgs);
    dg_feed_f64(&d, cl->sock_next.exh_out.p_exh_man_pa);
    dg_feed_f64(&d, cl->sock_next.exh_out.p_boost_pa);
    dg_feed_f64(&d, cl->sock_next.exh_out.omega_turbo_rads);
    dg_feed_f64(&d, cl->sock_next.cool_T_eng_K);
    dg_feed_f64(&d, cl->sock_next.bh_out.T_head_K);
    dg_feed_f64(&d, cl->sock_next.bh_out.T_block_K);
    dg_feed_f64(&d, cl->sock_next.oil_T_K);
    dg_feed_f64(&d, cl->sock_next.oil_p_gallery_pa);
    dg_feed_f64(&d, cl->sock_next.smoke_out.opacity_pct);
    dg_feed_f64(&d, cl->sock_next.comb_lambda_avg);

    /* ECU Sync, Control, Fault & DTC State */
    dg_feed_i32(&d, (int32_t)cl->ecu_fnd.sync.mode);
    dg_feed_i32(&d, cl->ecu_fnd.sync.tooth_idx);
    dg_feed_i32(&d, cl->ecu_fnd.sync.cycle_half);
    dg_feed_i32(&d, cl->ecu_fnd.sync.prev_ckp_level);
    dg_feed_f64(&d, cl->ecu_fnd.sync.omega_crank_rads);
    dg_feed_f64(&d, cl->ecu_fnd.sync.rpm);
    dg_feed_f64(&d, cl->ecu_fnd.sync.crank_angle_deg);

    dg_feed_i32(&d, cl->ecu_fnd.diag.active_count);
    dg_feed_i32(&d, cl->ecu_fnd.diag.mil_on);
    dg_feed_i32(&d, cl->ecu_fnd.diag.limp_home);
    dg_feed_i32(&d, cl->ecu_fnd.diag.cmp_phase_fault);
    dg_feed_f64(&d, cl->ecu_fnd.diag.ff_rpm);
    dg_feed_f64(&d, cl->ecu_fnd.diag.ff_vbatt_V);
    dg_feed_f64(&d, cl->ecu_fnd.diag.run_time_s);
    for (k = 0; k < ECU_DTC_MAX; ++k) {
        dg_feed_i32(&d, (int32_t)cl->ecu_fnd.diag.status[k]);
        dg_feed_i32(&d, cl->ecu_fnd.diag.debounce[k]);
    }

    dg_feed_f64(&d, cl->ecu_ctrl.stft_i);
    dg_feed_f64(&d, cl->ecu_ctrl.ltft);
    dg_feed_f64(&d, cl->ecu_ctrl.knock_retard_deg);
    dg_feed_f64(&d, cl->ecu_ctrl.idle_i);
    dg_feed_f64(&d, cl->ecu_ctrl.wg_i);
    dg_feed_f64(&d, cl->ecu_ctrl.scv_i);
    dg_feed_i32(&d, cl->ecu_ctrl.rev_cut_latched);
    dg_feed_f64(&d, cl->ecu_ctrl.out.ve_est);
    dg_feed_f64(&d, cl->ecu_ctrl.out.m_air_cyl_kg);
    dg_feed_f64(&d, cl->ecu_ctrl.out.lambda_target);
    dg_feed_f64(&d, cl->ecu_ctrl.out.m_fuel_cmd_kg);
    dg_feed_f64(&d, cl->ecu_ctrl.out.inj_pw_s);
    dg_feed_f64(&d, cl->ecu_ctrl.out.ign_adv_deg);
    dg_feed_f64(&d, cl->ecu_ctrl.out.dwell_s);
    dg_feed_f64(&d, cl->ecu_ctrl.out.etc_cmd);
    dg_feed_f64(&d, cl->ecu_ctrl.out.etc_duty);
    dg_feed_f64(&d, cl->ecu_ctrl.etc_i);
    dg_feed_f64(&d, cl->ecu_ctrl.etc_target_slewed);
    dg_feed_f64(&d, cl->ecu_ctrl.etc_vel_est);
    dg_feed_f64(&d, cl->ecu_ctrl.m_film_obs_kg);
    dg_feed_f64(&d, cl->intake.throt_frac);
    dg_feed_f64(&d, cl->intake.throt_vel_frac_s);
    dg_feed_i32(&d, cl->ecu_fnd.diag.etc_stuck_cnt);
    dg_feed_i32(&d, cl->ecu_fnd.diag.app_fault);
    dg_feed_i32(&d, cl->ecu_fnd.diag.tps_fault);
    dg_feed_f64(&d, cl->ecu_ctrl.out.wg_cmd);
    dg_feed_f64(&d, cl->ecu_ctrl.out.p_boost_tgt_pa);
    dg_feed_f64(&d, cl->ecu_ctrl.out.p_rail_tgt_pa);
    dg_feed_i32(&d, cl->ecu_ctrl.out.closed_loop_active);
    dg_feed_i32(&d, cl->ecu_ctrl.out.spark_enable);
    dg_feed_i32(&d, cl->ecu_ctrl.out.rev_limit_active);
    dg_feed_i32(&d, cl->ecu_ctrl.out.limp_active);

    /* Harness Faults & Events */
    dg_feed_i32(&d, cl->harness.cfg.fault_gnd_corroded);
    for (k = 0; k < HARNESS_SENS_COUNT; ++k) {
        dg_feed_i32(&d, (int32_t)cl->harness.cfg.sens[k].fault);
        dg_feed_i32(&d, cl->harness.cfg.sens[k].pin_map);
    }
    for (k = 0; k < HARNESS_ACT_COUNT; ++k) {
        dg_feed_i32(&d, (int32_t)cl->harness.cfg.act[k].fault);
        dg_feed_i32(&d, cl->harness.cfg.act[k].pin_map);
    }
    dg_feed_u32(&d, cl->events.total_seq);

    out->tick_u64   = cl->clk.tick;
    out->sim_time_s = (cl->clk.time_s == 0.0) ? 0.0 : cl->clk.time_s;
    out->fnv64      = d.fnv64;
    cl_sha256_final(&d.sha, out->sha256);
}

void sim_cl_digest_to_hex(const SimStateDigest *d, char out_hex[65])
{
    static const char k_hex[] = "0123456789abcdef";
    uint32_t i;
    if (!out_hex) return;
    if (!d) {
        memset(out_hex, '0', 64u);
        out_hex[64] = '\0';
        return;
    }
    for (i = 0u; i < 32u; ++i) {
        out_hex[i * 2u + 0u] = k_hex[(d->sha256[i] >> 4) & 0x0Fu];
        out_hex[i * 2u + 1u] = k_hex[d->sha256[i] & 0x0Fu];
    }
    out_hex[64] = '\0';
}

void sim_cl_ckpt_set_interval(SimClosedLoop *cl, uint32_t interval_ticks)
{
    if (!cl) return;
    cl->checkpoints.interval_ticks = interval_ticks;
}

uint32_t sim_cl_ckpt_get_interval(const SimClosedLoop *cl)
{
    if (!cl) return 0u;
    return cl->checkpoints.interval_ticks;
}

void sim_cl_ckpt_capture_now(SimClosedLoop *cl, SimCheckpoint *out)
{
    SimCheckpoint ck;
    if (!cl || !cl->initialized) {
        if (out) memset(out, 0, sizeof(*out));
        return;
    }
    sim_cl_compute_digest(cl, &ck);
    sim_ckpt_ring_push(&cl->checkpoints, &ck);
    if (out) *out = ck;
}

void sim_cl_ckpt_clear(SimClosedLoop *cl)
{
    if (!cl) return;
    sim_ckpt_ring_clear(&cl->checkpoints);
    cl->checkpoints.total_seq = 0u;
    cl->checkpoints.dropped   = 0u;
}

uint32_t sim_cl_ckpt_count(const SimClosedLoop *cl)
{
    if (!cl) return 0u;
    return cl->checkpoints.count;
}

uint32_t sim_cl_ckpt_copy_fifo(const SimClosedLoop *cl, SimCheckpoint *out, uint32_t max_out)
{
    if (!cl) return 0u;
    return sim_ckpt_ring_copy_fifo(&cl->checkpoints, out, max_out);
}

void sim_cl_cmd_log_set_active(SimClosedLoop *cl, int32_t active)
{
    if (!cl) return;
    cl->cmd_log.active = active ? 1u : 0u;
}

int32_t sim_cl_cmd_log_is_active(const SimClosedLoop *cl)
{
    if (!cl) return 0;
    return cl->cmd_log.active ? 1 : 0;
}

void sim_cl_cmd_log_clear(SimClosedLoop *cl)
{
    if (!cl) return;
    sim_cmd_log_clear(&cl->cmd_log);
    cl->cmd_log.total_seq = 0u;
    cl->cmd_log.dropped   = 0u;
}

void sim_cl_cmd_log_record(SimClosedLoop *cl, const uint8_t cmd_24B[SIM_CMD24_BYTES])
{
    if (!cl || !cmd_24B) return;
    if (!cl->cmd_log.active || cl->replay_queue.injecting) return;
    sim_cmd_log_push(&cl->cmd_log, cl->clk.tick, cmd_24B);
}

uint32_t sim_cl_cmd_log_count(const SimClosedLoop *cl)
{
    if (!cl) return 0u;
    return cl->cmd_log.count;
}

uint32_t sim_cl_cmd_log_copy_fifo(const SimClosedLoop *cl, SimReplayCmd *out, uint32_t max_out)
{
    if (!cl) return 0u;
    return sim_cmd_log_copy_fifo(&cl->cmd_log, out, max_out);
}

static void cl_replay_sort_stable(SimReplayCmd *arr, uint32_t count)
{
    uint32_t i;
    for (i = 1u; i < count; ++i) {
        SimReplayCmd key = arr[i];
        uint32_t j = i;
        while (j > 0u && arr[j - 1u].tick_u64 > key.tick_u64) {
            arr[j] = arr[j - 1u];
            --j;
        }
        arr[j] = key;
    }
}

void sim_cl_replay_clear(SimClosedLoop *cl)
{
    if (!cl) return;
    memset(&cl->replay_queue, 0, sizeof(cl->replay_queue));
}

int sim_cl_replay_load(SimClosedLoop *cl, const SimReplayCmd *entries, uint32_t count)
{
    uint32_t i;
    if (!cl) return -1;
    if (count > SIM_REPLAY_CMD_CAP) return -1;
    cl->replay_queue.count   = 0u;
    cl->replay_queue.cursor  = 0u;
    cl->replay_queue.applied = 0ULL;
    if (entries && count > 0u) {
        for (i = 0u; i < count; ++i) {
            cl->replay_queue.items[i] = entries[i];
        }
        cl_replay_sort_stable(cl->replay_queue.items, count);
        cl->replay_queue.count = count;
    }
    return 0;
}

int sim_cl_replay_append(SimClosedLoop *cl, uint64_t tick_u64, const uint8_t cmd_24B[SIM_CMD24_BYTES])
{
    uint32_t n;
    if (!cl || !cmd_24B || cl->replay_queue.count >= SIM_REPLAY_CMD_CAP) {
        return -1;
    }
    n = cl->replay_queue.count;
    cl->replay_queue.items[n].tick_u64 = tick_u64;
    memcpy(cl->replay_queue.items[n].cmd_24B, cmd_24B, SIM_CMD24_BYTES);
    cl->replay_queue.count = n + 1u;
    cl_replay_sort_stable(cl->replay_queue.items, cl->replay_queue.count);
    return 0;
}

void sim_cl_replay_set_armed(SimClosedLoop *cl, int32_t armed)
{
    if (!cl) return;
    cl->replay_queue.armed = armed ? 1u : 0u;
    if (cl->replay_queue.armed) {
        cl->replay_queue.cursor  = 0u;
        cl->replay_queue.applied = 0ULL;
    }
}

int32_t sim_cl_replay_is_armed(const SimClosedLoop *cl)
{
    if (!cl) return 0;
    return cl->replay_queue.armed ? 1 : 0;
}

static uint32_t cl_rd_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static double cl_rd_f64_le(const uint8_t *p)
{
    uint64_t u = (uint64_t)p[0]        | ((uint64_t)p[1] << 8)  |
                 ((uint64_t)p[2] << 16) | ((uint64_t)p[3] << 24) |
                 ((uint64_t)p[4] << 32) | ((uint64_t)p[5] << 40) |
                 ((uint64_t)p[6] << 48) | ((uint64_t)p[7] << 56);
    double d = 0.0;
    memcpy(&d, &u, sizeof(d));
    return d;
}

int sim_cl_apply_cmd24(SimClosedLoop *cl, const uint8_t cmd_24B[SIM_CMD24_BYTES], int32_t record_if_active)
{
    uint8_t op, a, b, c;
    uint32_t u32a;
    double f64a, f64b;

    if (!cl || !cmd_24B) return -1;

    op   = cmd_24B[0];
    a    = cmd_24B[1];
    b    = cmd_24B[2];
    c    = cmd_24B[3];
    u32a = cl_rd_u32_le(cmd_24B + 4);
    f64a = cl_rd_f64_le(cmd_24B + 8);
    f64b = cl_rd_f64_le(cmd_24B + 16);

    if (record_if_active && cl->cmd_log.active && !cl->replay_queue.injecting) {
        switch (op) {
        case SIM_CMD_CL_INIT:
        case SIM_CMD_CL_RESET:
        case SIM_CMD_CL_CONTROLS:
        case SIM_CMD_CL_SET_1D_EULER:
        case SIM_CMD_CL_SMOKE_DEMO:
        case SIM_CMD_SET_ENG_FAULT:
        case SIM_CMD_SET_SENS_FAULT:
        case SIM_CMD_SET_ACT_FAULT:
        case SIM_CMD_SET_GND_CORR:
        case SIM_CMD_SWAP_PINS:
        case SIM_CMD_CLEAR_DTCS:
        case SIM_CMD_SIL_FAULT:
        case SIM_CMD_CL_SET_BALANCER:
        case SIM_CMD_CL_SET_1D_DIVIDER:
            sim_cmd_log_push(&cl->cmd_log, cl->clk.tick, cmd_24B);
            break;
        default:
            break;
        }
    }

    switch (op) {
    case SIM_CMD_CL_INIT:
        return sim_cl_init(cl, (EngineLayout)a, (EcuCtrlEngineType)b,
                           f64a > 200.0 ? f64a : 358.15, (uint64_t)u32a);
    case SIM_CMD_CL_RESET:
        sim_cl_reset(cl, (uint64_t)u32a);
        return 0;
    case SIM_CMD_CL_CONTROLS:
        sim_cl_set_controls(cl, (int)a, (int)b, f64a, (int)(c & 1u),
                            f64b, (int)((c >> 1) & 1u));
        return 0;
    case SIM_CMD_CL_SET_1D_EULER:
        sim_cl_set_1d_euler(cl, (int32_t)a);
        return 0;
    case SIM_CMD_CL_SMOKE_DEMO:
        sim_cl_set_smoke_demo(cl, (int32_t)a);
        return 0;
    case SIM_CMD_SET_ENG_FAULT:
        sim_cl_set_engine_fault(cl, (SimClEngineFaultId)u32a, f64a);
        return 0;
    case SIM_CMD_SET_SENS_FAULT:
        sim_cl_set_harness_sens_fault(cl, (HarnessSensPin)a, (WireFaultType)b);
        return 0;
    case SIM_CMD_SET_ACT_FAULT:
        sim_cl_set_harness_act_fault(cl, (HarnessActPin)a, (WireFaultType)b);
        return 0;
    case SIM_CMD_SET_GND_CORR:
        sim_cl_set_harness_gnd_corroded(cl, (int32_t)a);
        return 0;
    case SIM_CMD_SWAP_PINS:
        sim_cl_swap_harness_sens_pins(cl, (HarnessSensPin)a, (HarnessSensPin)b);
        return 0;
    case SIM_CMD_CLEAR_DTCS:
        sim_cl_clear_dtcs(cl);
        return 0;
    case SIM_CMD_SIL_FAULT:
        return sim_cl_set_sil_sens_fault(cl, (int32_t)u32a, (int32_t)f64a);
    case SIM_CMD_CL_SET_BALANCER:
        sim_cl_set_balancer_enabled(cl, (int32_t)a);
        return 0;
    case SIM_CMD_CL_SET_1D_DIVIDER:
        return sim_cl_set_1d_divider(cl, u32a > 0u ? u32a : (uint32_t)a);
    default:
        return -1;
    }
}

int sim_cl_step_ticks(SimClosedLoop *cl, uint32_t n_ticks)
{
    uint32_t i;
    if (!cl || !cl->initialized) {
        return (int)SIM_ERR_CONFIG;
    }
    for (i = 0u; i < n_ticks; ++i) {
        int rc = sim_cl_step_tick(cl);
        if (rc != 0) {
            return rc;
        }
    }
    return 0;
}

int sim_cl_step_to_tick(SimClosedLoop *cl, uint64_t target_tick)
{
    if (!cl || !cl->initialized) {
        return (int)SIM_ERR_CONFIG;
    }
    while (cl->clk.tick < target_tick) {
        int rc = sim_cl_step_tick(cl);
        if (rc != 0) {
            return rc;
        }
    }
    return 0;
}
