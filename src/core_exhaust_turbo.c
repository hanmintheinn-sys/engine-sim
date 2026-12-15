#include "core_exhaust_turbo.h"
#include <math.h>
#include <string.h>

static const double EX_R_EXH   = 288.0;  /* J/(kg*K) */
static const double EX_CP_EXH  = 1150.0; /* J/(kg*K) */
static const double EX_GAM_EXH = 1.34;
static const double EX_CP_AIR  = 1005.0; /* J/(kg*K) */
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

    c->A_wg_max_m2     = 4.5e-4;
    c->p_wg_crack_pa   = 1.75e5;   /* 0.75 bar gauge crack */
    c->p_wg_full_pa    = 2.15e5;   /* 1.15 bar gauge full  */
    c->p_overboost_pa  = 2.35e5;   /* 1.35 bar gauge alarm */

    c->A_egr_max_m2    = 1.6e-4;
    c->egr_cooler_eff  = 0.65;

    c->cat_k_clean     = 4.5e5;    /* ~2.9 kPa @ 0.08 kg/s clean */
    c->cat_clog_frac   = 0.0;

    st->p_exh_man_pa     = 101325.0;
    st->omega_turbo_rads = 1500.0; /* idle spin */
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

    /* 1. Catalytic Converter Backpressure */
    double clog = ex_clamp(c->cat_clog_frac, 0.0, 0.98);
    double k_cat = c->cat_k_clean / ((1.0 - clog) * (1.0 - clog));
    double dp_cat = k_cat * m_in * m_in;
    if (dp_cat > 2.5e5) dp_cat = 2.5e5;
    double p_post_turb = p_amb + dp_cat;

    /* 2. Compressor Boost & Outlet Temperature from Current Shaft Speed */
    double w_ratio = st->omega_turbo_rads / (c->omega_pr_ref > 100.0 ? c->omega_pr_ref : 12000.0);
    double pr_comp = ex_clamp(1.0 + c->k_pr_speed * w_ratio * w_ratio, 1.0, c->pr_comp_max);
    double p_boost = p_amb * pr_comp;
    double exp_a   = (EX_GAM_AIR - 1.0) / EX_GAM_AIR;
    double T_comp_out = T_amb * (1.0 + (pow(pr_comp, exp_a) - 1.0) / (c->eta_comp > 0.1 ? c->eta_comp : 0.7));

    /* 3. Wastegate Opening (Pneumatic + ECU Command + Faults) */
    double wg_open = 0.0;
    if (c->fault_wg_stuck_closed) {
        wg_open = 0.0;
    } else if (c->fault_wg_stuck_open) {
        wg_open = 1.0;
    } else {
        double pneu = ex_clamp((p_boost - c->p_wg_crack_pa) /
                               (c->p_wg_full_pa - c->p_wg_crack_pa + 1.0), 0.0, 1.0);
        double cmd = ex_clamp(in->wg_cmd, 0.0, 1.0);
        wg_open = (pneu > cmd) ? pneu : cmd;
    }

    /* 4. EGR Opening */
    double egr_open = c->fault_egr_stuck_open ? 1.0 : ex_clamp(in->egr_cmd, 0.0, 1.0);

    /* 5. Sub-stepped Exhaust Manifold Pressure & Turbine/WG/EGR Flows */
    int sub = 4;
    double dt_sub = dt_s / (double)sub;
    double m_turb = 0.0, m_wg = 0.0, m_egr = 0.0;

    for (int s = 0; s < sub; s++) {
        m_turb = ex_orifice_mdot(0.78, c->A_turb_eff_m2, st->p_exh_man_pa, T_exh, p_post_turb);
        m_wg   = ex_orifice_mdot(0.70, c->A_wg_max_m2 * wg_open, st->p_exh_man_pa, T_exh, p_post_turb);
        m_egr  = ex_orifice_mdot(0.68, c->A_egr_max_m2 * egr_open, st->p_exh_man_pa, T_exh, in->p_intake_man_pa);

        double dP = (EX_R_EXH * T_exh / (c->exh_vol_m3 > 1e-5 ? c->exh_vol_m3 : 1e-5))
                  * (m_in - m_turb - m_wg - m_egr) * dt_sub;
        st->p_exh_man_pa = ex_clamp(st->p_exh_man_pa + dP, p_post_turb, 6.0e5);
    }

    /* 6. Turbine Power, Compressor Power & Turbo Shaft Acceleration */
    double P_turb = 0.0;
    double P_comp = 0.0;
    if (c->pr_comp_max <= 1.0 && c->k_pr_speed <= 0.0) {
        st->omega_turbo_rads = 0.0;
    } else {
        double exp_e = (EX_GAM_EXH - 1.0) / EX_GAM_EXH;
        double pr_turb = (st->p_exh_man_pa > p_post_turb) ? (p_post_turb / st->p_exh_man_pa) : 1.0;
        P_turb = c->eta_turb * m_turb * EX_CP_EXH * T_exh * (1.0 - pow(pr_turb, exp_e));
        if (P_turb < 0.0) P_turb = 0.0;

        double m_comp = (in->mdot_comp_kgs > 0.0) ? in->mdot_comp_kgs : m_in;
        P_comp = m_comp * EX_CP_AIR * (T_comp_out - T_amb);
        if (P_comp < 0.0) P_comp = 0.0;

        double w_safe = (st->omega_turbo_rads > 500.0) ? st->omega_turbo_rads : 500.0;
        double tau_net = (P_turb - P_comp) / w_safe - c->c_turbo_fric * st->omega_turbo_rads;
        st->omega_turbo_rads = ex_clamp(st->omega_turbo_rads + (tau_net / c->J_turbo_kgm2) * dt_s,
                                        500.0, c->omega_turbo_max);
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
    o->p_boost_pa       = p_boost;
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
    o->overboost_flag   = (p_boost > c->p_overboost_pa) ? 1 : 0;
}
