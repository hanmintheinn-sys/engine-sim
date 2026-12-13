#include "core_comb.h"
#include <string.h>

void core_comb_init_default(CombustionParams *c, int is_diesel)
{
    if (!c) {
        return;
    }
    memset(c, 0, sizeof(*c));
    c->enable    = 1;
    c->eta_comb  = 1.0;
    c->a_p       = 5.0;  /* [VERIFIED: §5.4.1 standard Wiebe a=5 -> 99.33% at z=1] */
    c->m_p       = 2.0;  /* [VERIFIED: §5.4.1 standard Wiebe m=2] */
    c->a_d       = 5.0;
    c->m_d       = 1.0;  /* [ASSUMED: §5.4.2 CRDI diffusion shape, range 0.8-1.2] */
    c->beta      = 0.30; /* [ASSUMED: §5.4.2 CRDI premixed fraction, range 0.20-0.35] */
    c->delta_p   = 0.35; /* [ASSUMED: §5.4.2 CRDI premixed duration factor, range 0.25-0.50] */
    c->phi_smoke   = 0.70; /* [ASSUMED: §5.4.5 CRDI smoke limit, range 0.65-0.80] */
    c->phi_rich_si = 1.25; /* [ASSUMED: §5.4.5 SI rich limit] */
    c->id_ON     = 95.0;

    if (is_diesel) {
        c->kind     = WIEBE_DOUBLE;
        c->fuel     = FUEL_NC7H16;
        c->th_soc   = -5.0 * CORE_PI / 180.0;
        c->dur      = 60.0 * CORE_PI / 180.0;
        c->id_enable = 1;
        c->id_model  = ID_MODEL_WOLFER;
        c->id_A      = 0.44e-3; /* [VERIFIED: Wolfer 1938 / Heywood, p in bar] */
        c->id_n      = 1.19;
        c->id_Ea_R   = 4650.0;
        c->phi_req   = 0.70;
        c->phi_used  = 0.70;
        c->AFR_st    = 15.17;   /* [VERIFIED: §5.2.2 nC7H16] */
        c->LHV       = 44.6e6;  /* [VERIFIED: §5.2.2 nC7H16] */
    } else {
        c->kind     = WIEBE_SINGLE;
        c->fuel     = FUEL_IC8H18;
        c->th_soc   = -10.0 * CORE_PI / 180.0;
        c->dur      =  50.0 * CORE_PI / 180.0;
        c->id_enable = 0;
        c->id_model  = ID_MODEL_DOUAUD_EYZAT;
        c->id_A      = 1.768e-2; /* [VERIFIED: Douaud & Eyzat 1978, p in bar] */
        c->id_n      = 1.05;
        c->id_Ea_R   = 3800.0;
        c->phi_req   = 0.90;
        c->phi_used  = 0.90;
        c->AFR_st    = 15.13;   /* [VERIFIED: §5.2.2 iC8H18] */
        c->LHV       = 44.4e6;  /* [VERIFIED: §5.2.2 iC8H18] */
    }
}

static void eval_single_wiebe(double theta, double th_soc, double dur,
                              double a, double m,
                              double *xb_out, double *dxb_out)
{
    if (theta <= th_soc || dur <= 0.0) {
        *xb_out  = 0.0;
        *dxb_out = 0.0;
        return;
    }
    double z = (theta - th_soc) / dur;
    double zm = (m == 0.0) ? 1.0
              : ((m == 1.0) ? z
              : ((m == 2.0) ? (z * z) : pow(z, m)));
    double w = a * zm * z;
    double e = (w > 700.0) ? 0.0 : exp(-w);
    *xb_out  = 1.0 - e;
    *dxb_out = (a * (m + 1.0) / dur) * zm * e;
}

void core_comb_wiebe(const CombustionParams *c, double theta,
                     double *xb_out, double *dxb_dth_out)
{
    if (!c || !c->enable || theta <= c->th_soc || c->dur <= 0.0) {
        if (xb_out)      *xb_out      = 0.0;
        if (dxb_dth_out) *dxb_dth_out = 0.0;
        return;
    }

    if (c->kind == WIEBE_SINGLE) {
        double xb = 0.0, dxb = 0.0;
        eval_single_wiebe(theta, c->th_soc, c->dur, c->a_p, c->m_p, &xb, &dxb);
        if (xb_out)      *xb_out      = xb;
        if (dxb_dth_out) *dxb_dth_out = dxb;
        return;
    }

    /* §5.4.2 Double Wiebe: premixed uses delta_p * dur (short), diffusion uses dur (long) */
    double dur_p = c->delta_p * c->dur;
    double dur_d = c->dur;
    double xb_p = 0.0, dxb_p = 0.0;
    double xb_d = 0.0, dxb_d = 0.0;
    eval_single_wiebe(theta, c->th_soc, dur_p, c->a_p, c->m_p, &xb_p, &dxb_p);
    eval_single_wiebe(theta, c->th_soc, dur_d, c->a_d, c->m_d, &xb_d, &dxb_d);

    double beta = core_clamp(c->beta, 0.0, 1.0);
    if (xb_out)      *xb_out      = beta * xb_p  + (1.0 - beta) * xb_d;
    if (dxb_dth_out) *dxb_dth_out = beta * dxb_p + (1.0 - beta) * dxb_d;
}

double core_comb_heat_release_rad(const CombustionParams *c, double theta)
{
    double xb = 0.0, dxb_dth = 0.0;
    core_comb_wiebe(c, theta, &xb, &dxb_dth);
    (void)xb;
    /* §5.4.6: J/rad directly (NOT multiplied or divided by omega) */
    return c->eta_comb * c->m_f * c->LHV * dxb_dth;
}

double core_comb_tau_id(const CombustionParams *c, double p_pa, double T_K)
{
    if (!c) {
        return 10.0;
    }
    /* §5.4.3 explicit Pa -> bar conversion at correlation boundary */
    double p_bar = core_max(p_pa, CORE_P_MIN) * 1.0e-5;
    double T_safe = core_max(T_K, CORE_T_MIN);
    double tau = 10.0;

    if (c->id_model == ID_MODEL_DOUAUD_EYZAT) {
        double on_ratio = core_max(c->id_ON, 1.0) / 100.0;
        tau = c->id_A * pow(on_ratio, 3.402) * pow(p_bar, -c->id_n) * exp(c->id_Ea_R / T_safe);
    } else if (c->id_model == ID_MODEL_WOLFER) {
        tau = c->id_A * pow(p_bar, -c->id_n) * exp(c->id_Ea_R / T_safe);
    }

    /* §5.4.4 guard: floor at 1e-7 s, cap at 10 s */
    return core_clamp(tau, 1.0e-7, 10.0);
}

int core_comb_charge_limits(CombustionParams *c, int is_diesel, double m_air)
{
    if (!c) {
        return CHARGE_LIMIT_NONE;
    }
    int code = CHARGE_LIMIT_NONE;
    if (is_diesel) {
        if (c->phi_req > c->phi_smoke) {
            c->phi_used = c->phi_smoke;
            c->flags |= SIM_WARN_SMOKE_LIMIT;
            code = CHARGE_LIMIT_SMOKE;
        } else {
            c->phi_used = core_max(0.0, c->phi_req);
        }
    } else {
        if (c->phi_req > c->phi_rich_si) {
            c->phi_used = c->phi_rich_si;
            c->flags |= SIM_WARN_SMOKE_LIMIT;
            code = CHARGE_LIMIT_RICH_CLAMP;
        } else {
            c->phi_used = core_max(0.0, c->phi_req);
        }
    }

    if (m_air > 0.0 && c->AFR_st > 0.0) {
        c->m_f = m_air * (c->phi_used / c->AFR_st);
    } else {
        c->m_f = 0.0;
    }
    return code;
}

int core_comb_find_ignition(CombustionParams *c,
                            const double *theta_arr, const double *p_arr,
                            const double *T_arr, int n_pts,
                            double omega, double *I_end_out, double *th_ign_out)
{
    if (!c || !theta_arr || !p_arr || !T_arr || n_pts < 2 || omega <= 0.0) {
        if (c) c->flags |= SIM_WARN_NO_IGNITION;
        if (I_end_out) *I_end_out = 0.0;
        return 0;
    }

    double I = 0.0;
    double inv_tau_prev = 1.0 / core_comb_tau_id(c, p_arr[0], T_arr[0]);
    int fired = 0;
    double th_ign = theta_arr[n_pts - 1];

    for (int k = 1; k < n_pts; ++k) {
        double dth = theta_arr[k] - theta_arr[k - 1];
        double inv_tau_cur = 1.0 / core_comb_tau_id(c, p_arr[k], T_arr[k]);
        double I_next = I + 0.5 * (inv_tau_prev + inv_tau_cur) * (dth / omega);
        if (!fired && I_next >= 1.0) {
            double denom = I_next - I;
            double frac = (denom > 1.0e-30) ? (1.0 - I) / denom : 0.0;
            th_ign = theta_arr[k - 1] + frac * dth;
            fired = 1;
        }
        I = I_next;
        inv_tau_prev = inv_tau_cur;
    }

    if (I_end_out) *I_end_out = I;
    if (th_ign_out) *th_ign_out = th_ign;

    if (fired) {
        /* §5.4.4: theta_soc == theta_ign identically */
        c->th_soc = th_ign;
        c->flags &= ~SIM_WARN_NO_IGNITION;
        return 1;
    } else {
        c->flags |= SIM_WARN_NO_IGNITION;
        return 0;
    }
}

/* ============================================================================
 * Universal 1-4 Term Multi-Wiebe Model (Phase 4A)
 * ============================================================================ */

void core_comb_multi_wiebe_eval(const CombMultiWiebe *mw, double theta_rad,
                                double *xb_out, double *dxb_out)
{
    int j, n;
    double xb_sum = 0.0;
    double dxb_sum = 0.0;

    if (!mw || mw->n_terms <= 0) {
        if (xb_out)  *xb_out  = 0.0;
        if (dxb_out) *dxb_out = 0.0;
        return;
    }

    n = (mw->n_terms > COMB_MAX_WIEBE) ? COMB_MAX_WIEBE : (int)mw->n_terms;
    for (j = 0; j < n; ++j) {
        const WiebeTerm *t = &mw->terms[j];
        double xb_j = 0.0, dxb_j = 0.0;
        if (t->weight <= 0.0 || t->a <= 0.0 || t->dtheta_rad <= 1.0e-12 ||
            theta_rad <= t->theta0_rad) {
            continue;
        }
        eval_single_wiebe(theta_rad, t->theta0_rad, t->dtheta_rad,
                          t->a, core_max(t->m, 0.0), &xb_j, &dxb_j);
        xb_sum  += t->weight * xb_j;
        dxb_sum += t->weight * dxb_j;
    }

    if (xb_out)  *xb_out  = core_clamp(xb_sum, 0.0, 1.0);
    if (dxb_out) *dxb_out = core_max(0.0, dxb_sum);
}

double core_comb_multi_wiebe_xb(const CombMultiWiebe *mw, double theta_rad)
{
    double xb = 0.0;
    core_comb_multi_wiebe_eval(mw, theta_rad, &xb, NULL);
    return xb;
}

double core_comb_multi_wiebe_dxb_dtheta(const CombMultiWiebe *mw, double theta_rad)
{
    double dxb = 0.0;
    core_comb_multi_wiebe_eval(mw, theta_rad, NULL, &dxb);
    return dxb;
}

void core_comb_build_multi_wiebe(CombMultiWiebe *out,
                                 const FuelDeliveryCmd *cmd,
                                 const FuelSysParams *fs,
                                 double omega,
                                 double tau_id_s)
{
    const double d2r = CORE_PI / 180.0;
    double omega_pos, tau_safe, p_min, p_max, p_inj, p_ref;

    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!cmd || !fs) {
        return;
    }

    omega_pos = core_max(omega, 0.0);
    tau_safe  = core_clamp(tau_id_s, 0.0, 1.0);
    p_min     = core_max(fs->p_inj_min_pa, 1.0e5);
    p_max     = core_max(fs->p_inj_max_pa, p_min);
    p_inj     = core_clamp(cmd->p_inj_pa, p_min, p_max);
    p_ref     = (fs->p_ref_pa > 1.0e5) ? fs->p_ref_pa : 1000.0e5;

    out->ign_type        = fs->is_ci ? 1 : 0;
    out->q_lhv_j_kg      = fs->q_lhv_j_kg;
    out->m_fuel_total_kg = core_max(0.0, cmd->m_fuel_kg);

    if (!fs->is_ci) {
        /* SI (MPI / GDI): single Wiebe term + optional GDI evaporative cooling */
        out->n_terms     = 1;
        out->tau_id_s    = 0.0;
        out->premix_frac = 1.0;
        if (fs->evap_hfg_j_kg > 0.0 && out->m_fuel_total_kg > 0.0) {
            /* [VERIFIED: energy balance dT = m_f*h_fg/(m_air*c_v_air), h_fg=360 kJ/kg, cv=720 J/(kg*K)] */
            out->evap_cool_dT_k = core_clamp(
                (out->m_fuel_total_kg * fs->evap_hfg_j_kg) / core_max(cmd->m_air_kg * 720.0, 1.0e-6),
                0.0, 45.0);
        } else {
            out->evap_cool_dT_k = 0.0;
        }
        out->terms[0].weight     = 1.0;
        out->terms[0].a          = 5.0;
        out->terms[0].m          = (fs->m_pre > 0.0) ? fs->m_pre : 2.0;
        out->terms[0].theta0_rad = cmd->soi_rad;
        out->terms[0].dtheta_rad = (fs->dtheta_base_rad > 1.0e-6) ? fs->dtheta_base_rad : (48.0 * d2r);
        return;
    }

    /* CI Diesel: 2-term (VE / Inline / PDE) or 3-term (CRDI pilot + premixed + diffusion) */
    {
        int use_pilot = (fs->has_pilot && cmd->pilot_active && fs->pilot_weight > 0.0) ? 1 : 0;
        double tau_eff = tau_safe * (use_pilot ? core_clamp(fs->pilot_tau_factor, 0.1, 1.0) : 1.0);
        double dur_base = (fs->dtheta_base_rad > 1.0e-6) ? fs->dtheta_base_rad : (40.0 * d2r);
        double dur_diff = dur_base * pow(p_ref / p_inj, 0.25);
        double dur_pre  = (fs->dtheta_pre_rad > 1.0e-6) ? fs->dtheta_pre_rad : (9.0 * d2r);
        double beta, theta_main;

        dur_diff = core_clamp(dur_diff, 15.0 * d2r, 95.0 * d2r);
        beta = core_clamp((tau_eff * omega_pos) / core_max(dur_diff, 0.05), 0.08, 0.65);
        theta_main = cmd->soi_rad + core_clamp(tau_eff * omega_pos, 0.0, 30.0 * d2r);

        out->evap_cool_dT_k = 0.0;
        out->tau_id_s       = tau_eff;
        out->premix_frac    = beta;

        if (use_pilot) {
            double w_pilot = core_clamp(fs->pilot_weight, 0.0, 0.25);
            double w_main  = 1.0 - w_pilot;
            double lead    = (fs->pilot_lead_rad > 0.0) ? fs->pilot_lead_rad : (10.0 * d2r);
            double dur_pil = (fs->pilot_dtheta_rad > 1.0e-6) ? fs->pilot_dtheta_rad : (6.0 * d2r);

            out->n_terms = 3;
            out->terms[0].weight     = w_pilot;
            out->terms[0].a          = 5.0;
            out->terms[0].m          = 2.0;
            out->terms[0].theta0_rad = theta_main - lead;
            out->terms[0].dtheta_rad = dur_pil;

            out->terms[1].weight     = w_main * beta;
            out->terms[1].a          = 5.0;
            out->terms[1].m          = (fs->m_pre > 0.0) ? fs->m_pre : 3.0;
            out->terms[1].theta0_rad = theta_main;
            out->terms[1].dtheta_rad = dur_pre;

            out->terms[2].weight     = w_main * (1.0 - beta);
            out->terms[2].a          = 5.0;
            out->terms[2].m          = (fs->m_diff > 0.0) ? fs->m_diff : 0.90;
            out->terms[2].theta0_rad = theta_main;
            out->terms[2].dtheta_rad = dur_diff;
        } else {
            out->n_terms = 2;
            out->terms[0].weight     = beta;
            out->terms[0].a          = 5.0;
            out->terms[0].m          = (fs->m_pre > 0.0) ? fs->m_pre : 3.0;
            out->terms[0].theta0_rad = theta_main;
            out->terms[0].dtheta_rad = dur_pre;

            out->terms[1].weight     = 1.0 - beta;
            out->terms[1].a          = 5.0;
            out->terms[1].m          = (fs->m_diff > 0.0) ? fs->m_diff : 0.70;
            out->terms[1].theta0_rad = theta_main;
            out->terms[1].dtheta_rad = dur_diff;
        }
    }
}
