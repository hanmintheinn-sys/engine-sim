#include "core_exhaust_turbo.h"
#include <math.h>
#include <string.h>

static const double EX_R_EXH   = 288.0;     /* J/(kg*K) */
static const double EX_CP_EXH  = 1150.0;    /* J/(kg*K) */
static const double EX_GAM_EXH = 1.34;
static const double EX_R_AIR   = 287.058;   /* J/(kg*K) */
static const double EX_CP_AIR  = 1005.0;    /* J/(kg*K) */
static const double EX_GAM_AIR = 1.40;

static double ex_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static double ex_orifice_mdot(double cd, double area_m2, double p_up, double T_up, double p_dn) {
    if (area_m2 <= 1e-12 || p_up <= 100.0 || T_up <= 100.0 || p_dn >= p_up) return 0.0;
    double pr = p_dn / p_up;
    if (pr < 0.05) pr = 0.05;
    double pr_crit = 0.538; /* gamma ~ 1.34 */
    double psi = 0.674;
    if (pr > pr_crit) {
        double t1 = pow(pr, 2.0 / EX_GAM_EXH);
        double t2 = pow(pr, (EX_GAM_EXH + 1.0) / EX_GAM_EXH);
        double d  = t1 - t2;
        psi = (d > 0.0) ? sqrt((2.0 * EX_GAM_EXH / (EX_GAM_EXH - 1.0)) * d) : 0.0;
    }
    return cd * area_m2 * (p_up / sqrt(EX_R_EXH * T_up)) * psi;
}

static double ex_air_orifice_mdot(double cd, double area_m2, double p_up, double T_up, double p_dn) {
    if (area_m2 <= 1e-12 || p_up <= 100.0 || T_up <= 100.0 || p_dn >= p_up) return 0.0;
    double pr = p_dn / p_up;
    if (pr < 0.05) pr = 0.05;
    double pr_crit = 0.5282817877; /* gamma = 1.40 */
    double psi = 0.6847314568;
    if (pr > pr_crit) {
        double t1 = pow(pr, 2.0 / EX_GAM_AIR);
        double t2 = pow(pr, (EX_GAM_AIR + 1.0) / EX_GAM_AIR);
        double d  = t1 - t2;
        psi = (d > 0.0) ? sqrt((2.0 * EX_GAM_AIR / (EX_GAM_AIR - 1.0)) * d) : 0.0;
    }
    return cd * area_m2 * (p_up / sqrt(EX_R_AIR * T_up)) * psi;
}

/* Map ExhaustTurboCfg parameters onto the verified core_turbo TurboState */
static void ex_sync_turbo_cfg(ExhaustTurboState *st, double T_amb) {
    const ExhaustTurboCfg *c = &st->cfg;
    TurboState *tc = &st->tc;
    double a_turb = (c->A_turb_eff_m2 > 1.0e-6) ? c->A_turb_eff_m2 : 3.2e-4;
    double a_wg   = (c->A_wg_max_m2   > 0.0)    ? c->A_wg_max_m2   : 4.5e-4;

    tc->J            = (c->J_turbo_kgm2 > 1.0e-6) ? c->J_turbo_kgm2 : 2.2e-5;
    tc->eta_mech     = 0.96;
    tc->b0           = 2.0e-4;
    tc->b1           = (c->c_turbo_fric >= 0.0) ? c->c_turbo_fric : 4.0e-6;
    tc->omega_eps    = 20.0;
    /* Compressor-map scaling from cfg: core_turbo's surge line is
     * PR_surge = 1 + 2.6*(omega/omega_ref)^2; choosing
     * omega_ref = omega_pr_ref*sqrt(2.6/k_pr_speed) makes it pass through
     * the cfg point PR = 1 + k_pr_speed at omega = omega_pr_ref
     * (default: PR 2.25 @ 12000 rad/s, omega_ref = 17304 rad/s).
     * mdot_ref scales with turbine nozzle area (engine size proxy):
     * default 0.317 kg/s, putting 2.0 L WOT draw 0.08-0.14 kg/s at
     * N = omega/omega_ref ~ 0.55-0.75, xc ~ 0.8 on the map. */
    double k_pr      = (c->k_pr_speed > 1.0e-6) ? c->k_pr_speed : 1.25;
    double w_ref     = (c->omega_pr_ref > 100.0) ? c->omega_pr_ref : 12000.0;
    double spd_scale = sqrt(2.6 / k_pr);
    tc->omega_ref    = w_ref * spd_scale;
    tc->A_t          = 0.78 * a_turb; /* Cd folded into effective area */
    tc->A_wg         = 0.70 * a_wg;
    tc->mdot_ref     = ex_clamp(0.22 * (a_turb / 3.2e-4) * spd_scale, 0.05, 1.50);
    tc->PR_surge_max = ex_clamp(c->pr_comp_max - 1.0, 0.0, 5.0);
    tc->eta_c_max    = ex_clamp(c->eta_comp, 0.45, 0.92);
    tc->eta_t        = ex_clamp(c->eta_turb, 0.30, 0.95);
    tc->cp_c         = EX_CP_AIR;
    tc->gam_c        = EX_GAM_AIR;
    tc->cp_t         = EX_CP_EXH;
    tc->gam_t        = EX_GAM_EXH;
    tc->eta_ic       = 0.65;
    tc->T_cool       = T_amb;
    tc->p_wg_open    = c->p_wg_crack_pa;
}

void core_exh_init_default(ExhaustTurboState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    ExhaustTurboCfg *c = &st->cfg;
    c->exh_vol_m3      = 0.0020;
    c->A_turb_eff_m2   = 3.2e-4;   /* ~20 mm eq turbine nozzle */
    c->eta_turb        = 0.72;
    c->J_turbo_kgm2    = 2.2e-5;   /* compact passenger turbo  */
    c->c_turbo_fric    = 4.0e-6;
    c->omega_turbo_max = 18000.0;  /* ~172,000 RPM */

    c->eta_comp        = 0.74;
    c->k_pr_speed      = 1.25;
    c->omega_pr_ref    = 12000.0;
    c->pr_comp_max     = 3.2;
    c->V_boost_m3      = 0.0050; /* [ASSUMED: charge pipe + IC ~5 L, 2.0 L eng] */

    c->A_wg_max_m2     = 4.5e-4;
    c->p_wg_crack_pa   = 1.75e5;   /* 0.75 bar gauge crack */
    c->p_wg_full_pa    = 2.15e5;   /* 1.15 bar gauge full  */
    c->p_overboost_pa  = 2.35e5;   /* 1.35 bar gauge alarm */

    c->A_egr_max_m2    = 1.6e-4;
    c->egr_cooler_eff  = 0.65;

    c->cat_k_clean     = 4.5e5;    /* ~2.9 kPa @ 0.08 kg/s clean */
    c->cat_clog_frac   = 0.0;

    core_turbo_init_default(&st->tc);
    st->p_exh_man_pa     = 101325.0;
    st->p_boost_pa       = 101325.0; /* boost plenum starts at ambient */
    st->m_boost_kg       = st->p_boost_pa * c->V_boost_m3 / (EX_R_AIR * 298.15);
    st->omega_turbo_rads = 1500.0; /* idle spin */
    st->tc.omega         = st->omega_turbo_rads;
    st->tc.x             = st->omega_turbo_rads * st->omega_turbo_rads;
    st->out.p_boost_pa   = st->p_boost_pa;
    ex_sync_turbo_cfg(st, 298.15);
}

void core_exh_step(ExhaustTurboState *st, const ExhaustSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const ExhaustTurboCfg *c = &st->cfg;
    ExhaustSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    double p_amb = (in->p_amb_pa > 1.0e4) ? in->p_amb_pa : 101325.0;
    double T_amb = (in->T_amb_K  > 200.0) ? in->T_amb_K  : 298.15;
    double T_exh = (in->T_exh_K  > 250.0) ? in->T_exh_K  : 700.0;
    double m_in  = (in->mdot_exh_kgs > 0.0) ? in->mdot_exh_kgs : 0.0;
    double m_comp = (in->mdot_comp_kgs > 0.0) ? in->mdot_comp_kgs : 0.0;
    int turbo_on = !(c->pr_comp_max <= 1.0 && c->k_pr_speed <= 0.0);

    ex_sync_turbo_cfg(st, T_amb);

    /* 1. Downstream backpressure: turbine outlet sees ambient plus the
     * series pressure drops of catalyst/muffler and DPF (M10 Task 4).
     * p_post_turb = p_amb + dp_cat + dp_dpf. A clogged DPF therefore
     * raises p_post_turb, cuts turbine expansion ratio and shaft power,
     * and backs the exhaust manifold up (residual/VE/EGT choke through
     * the cylinder p_exh socket) instead of inflating p_amb itself,
     * which would corrupt the compressor pressure ratio. No dp cap:
     * flow through the turbine/WG orifices self-limits as p_exh_man
     * equilibrates against p_post_turb. */
    double clog = ex_clamp(c->cat_clog_frac, 0.0, 0.98);
    double k_cat = c->cat_k_clean / ((1.0 - clog) * (1.0 - clog));
    double dp_cat = k_cat * m_in * m_in;
    double dp_dpf = (in->dp_dpf_pa > 0.0) ? in->dp_dpf_pa : 0.0;
    double p_post_turb = p_amb + dp_cat + dp_dpf;

    /* 2. EGR Opening */
    double egr_open = c->fault_egr_stuck_open ? 1.0 : ex_clamp(in->egr_cmd, 0.0, 1.0);

    /* 3. Coupled Sub-stepped Boost-Plenum Mass Balance, Exhaust Manifold &
     *    Turbo Shaft RK4. p_boost is a state, never an algebraic function of
     *    shaft speed: PR_c = p_boost/p_amb is the compressor-map operating
     *    point, mdot_c comes off the map, and the plenum integrates
     *    dm_boost/dt = mdot_c - mdot_out - mdot_bov. */
    if (!(st->p_boost_pa > 1.0e4)) st->p_boost_pa = p_amb;
    double V_exh   = (c->exh_vol_m3 > 1.0e-5) ? c->exh_vol_m3 : 1.0e-5;
    double V_boost = (c->V_boost_m3 > 1.0e-5) ? c->V_boost_m3 : 0.0050;
    int sub = (int)ceil(dt_s / 0.00025);
    if (sub < 4) sub = 4;
    if (sub > 64) sub = 64;
    double dt_sub = dt_s / (double)sub;

    double wg_open = 0.0;
    double m_turb = 0.0, m_wg = 0.0, m_egr = 0.0;
    double T_comp_out = T_amb;
    double P_turb = 0.0, P_comp = 0.0;
    int surge_flag = 0;

    if (!turbo_on) {
        st->omega_turbo_rads = 0.0;
        st->tc.x = 0.0;
        st->tc.omega = 0.0;
        st->tc.flags &= ~SIM_WARN_TURBO_SURGE;
        st->p_boost_pa = p_amb; /* NA: intake draws straight from ambient */
        st->m_boost_kg = st->p_boost_pa * V_boost / (EX_R_AIR * T_amb);
    } else {
        double w0 = (st->omega_turbo_rads > 0.0) ? st->omega_turbo_rads : 0.0;
        st->tc.omega = w0;
        st->tc.x     = w0 * w0;
    }

    for (int s = 0; s < sub; s++) {
        if (c->fault_wg_stuck_closed) {
            wg_open = 0.0;
        } else if (c->fault_wg_stuck_open) {
            wg_open = 1.0;
        } else {
            double pneu = ex_clamp((st->p_boost_pa - c->p_wg_crack_pa) /
                                   (c->p_wg_full_pa - c->p_wg_crack_pa + 1.0), 0.0, 1.0);
            double cmd = ex_clamp(in->wg_cmd, 0.0, 1.0);
            wg_open = (pneu > cmd) ? pneu : cmd;
        }

        st->tc.p3       = st->p_exh_man_pa;
        st->tc.T3       = T_exh;
        st->tc.p4       = p_post_turb;
        st->tc.A_wg_cmd = st->tc.A_wg * wg_open;

        if (!turbo_on) {
            core_turbo_eval(&st->tc, p_amb, T_amb, 1.0);
        } else {
            /* Compressor-map operating point from the plenum state. Above
             * the surge line core_turbo_eval clamps PR_c to the surge line,
             * sets SIM_WARN_TURBO_SURGE and mdot_c -> 0, so the plenum can
             * only drain through the engine/BOV: no algebraic PR ceiling. */
            double PR_c = st->p_boost_pa / p_amb;
            core_turbo_eval(&st->tc, p_amb, T_amb, PR_c);
            /* Shaft RK4: dx/dt = 2*(P_t*eta_mech - P_c - P_f)/J, x=omega^2,
             * re-evaluating the map at every stage. No omega clamp: spool,
             * overspeed and decay are whatever the power balance gives. */
            core_turbo_step_rk4(&st->tc, p_amb, T_amb, PR_c, dt_sub);
            st->omega_turbo_rads = st->tc.omega;
            core_turbo_eval(&st->tc, p_amb, T_amb, PR_c);

            double T_plenum = (st->tc.T_ic > 200.0) ? st->tc.T_ic : T_amb;
            /* Diverter/BOV: only on throttle close (engine draw collapsed,
             * manifold in vacuum, plenum still pressurised). Never a
             * boost-regulation path at WOT. */
            double mdot_bov = (m_comp < 0.015 && in->p_intake_man_pa > 1.0e4 &&
                               st->p_boost_pa > in->p_intake_man_pa + 3.5e4 &&
                               st->p_boost_pa > 1.15 * p_amb)
                              ? ex_air_orifice_mdot(0.65, 2.2e-4, st->p_boost_pa, T_plenum, p_amb)
                              : 0.0;

            /* Boost-plenum mass balance (mdot_out = engine air draw). */
            double dm_boost = (st->tc.mdot_c - m_comp - mdot_bov) * dt_sub;
            st->m_boost_kg += dm_boost;
            st->p_boost_pa += (EX_R_AIR * T_plenum / V_boost) * dm_boost;
            if (st->p_boost_pa < 2.0e4) { /* anti-negative guard only */
                st->p_boost_pa = 2.0e4;
                st->m_boost_kg = st->p_boost_pa * V_boost / (EX_R_AIR * T_plenum);
            }

            T_comp_out = st->tc.T2;
            P_turb     = st->tc.P_t;
            P_comp     = st->tc.P_c;
            surge_flag = (st->tc.flags & SIM_WARN_TURBO_SURGE) ? 1 : 0;
        }

        m_turb = st->tc.mdot_t;
        m_wg   = st->tc.mdot_wg;
        m_egr  = ex_orifice_mdot(0.68, c->A_egr_max_m2 * egr_open, st->p_exh_man_pa, T_exh, in->p_intake_man_pa);

        double dP = (EX_R_EXH * T_exh / V_exh) * (m_in - m_turb - m_wg - m_egr) * dt_sub;
        /* Manifold proof bound only [ASSUMED: 12 bar abs]; equilibrium is
         * set by orifice flow balance, and the floor follows p_post_turb
         * so a clogged DPF can back the manifold up past the old 6 bar. */
        double p_man_max = (p_post_turb + 2.0e5 > 1.2e6) ? (p_post_turb + 2.0e5) : 1.2e6;
        st->p_exh_man_pa = ex_clamp(st->p_exh_man_pa + dP, p_post_turb, p_man_max);
    }

    /* 7. EGR Cooler & Sensor Electrical Outputs (O2 Narrowband/Wideband, EGT) */
    double T_cool = (in->T_coolant_K > 250.0) ? in->T_coolant_K : 360.0;
    double T_egr_out = T_exh - c->egr_cooler_eff * (T_exh - T_cool);

    double lam = (in->lambda_actual > 0.2) ? in->lambda_actual : 1.0;
    double v_o2_nb = 0.0, v_o2_wb = 0.0;
    if (!c->fault_o2_open) {
        /* Narrowband ZrO2 switch around lambda = 1.0 */
        v_o2_nb = 0.10 + 0.78 / (1.0 + exp(35.0 * (lam - 1.0)));
        /* Wideband linear 0.5..4.5 V over lambda 0.65..1.65 */
        v_o2_wb = ex_clamp(0.5 + 4.0 * ((lam - 0.65) / 1.0), 0.5, 4.5);
    }
    /* K-type EGT thermocouple (~41 uV/K) */
    double v_egt = 41.0e-6 * (T_exh - T_amb);
    if (v_egt < 0.0) v_egt = 0.0;

    o->p_exh_man_pa     = st->p_exh_man_pa;
    o->p_post_turb_pa   = p_post_turb;
    o->dp_cat_pa        = dp_cat;
    o->dp_dpf_pa        = dp_dpf;
    o->p_boost_pa       = st->p_boost_pa;
    o->T_comp_out_K     = T_comp_out;
    o->omega_turbo_rads = st->omega_turbo_rads;
    o->P_turb_W         = P_turb;
    o->P_comp_W         = P_comp;
    o->wg_open_frac     = wg_open;
    o->mdot_turb_kgs    = m_turb;
    o->mdot_wg_kgs      = m_wg;
    o->mdot_egr_kgs     = m_egr;
    o->T_egr_out_K      = T_egr_out;
    o->v_o2_nb_V        = v_o2_nb;
    o->v_o2_wb_V        = v_o2_wb;
    o->v_egt_V          = v_egt;
    o->overboost_flag   = (st->p_boost_pa > c->p_overboost_pa) ? 1 : 0;
    o->surge_flag       = surge_flag;
}
