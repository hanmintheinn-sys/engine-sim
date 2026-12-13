#include "core_cyl0d.h"
#include <string.h>

void core_geo0d_init(Geo0D *g, double B, double S, double l, double cr, int n_cyl)
{
    if (!g) {
        return;
    }
    memset(g, 0, sizeof(*g));
    g->B     = B;
    g->S     = S;
    g->l     = l;
    g->a     = 0.5 * S;
    g->Ap    = 0.25 * CORE_PI * B * B;
    g->Vd    = g->Ap * S;
    g->cr    = cr;
    g->Vc    = (cr > 1.0) ? (g->Vd / (cr - 1.0)) : 0.0;
    g->n_cyl = (n_cyl > 0) ? n_cyl : 1;
}

void core_cyl0d_kinematics(const Cylinder0D *c, double theta,
                           double *V_out, double *dV_out, double *A_wall_out)
{
    if (c->is_stub_vol) {
        double V = c->geo.Vc;
        double Ap = c->geo.Ap;
        if (V_out)      *V_out = V;
        if (dV_out)     *dV_out = 0.0;
        if (A_wall_out) *A_wall_out = 2.0 * Ap + CORE_PI * c->geo.B * V / Ap;
        return;
    }

    const double a  = c->geo.a;
    const double l  = c->geo.l;
    const double Ap = c->geo.Ap;
    const double s_th = sin(theta);
    const double c_th = cos(theta);
    double under = l * l - a * a * s_th * s_th;
    if (under < 1.0e-18) {
        under = 1.0e-18;
    }
    double root = sqrt(under);

    /* §5.3.3: +a^2*sin*cos / sqrt(l^2 - a^2*sin^2) */
    double V = c->geo.Vc + Ap * (l + a - a * c_th - root);
    double dV = Ap * (a * s_th + (a * a * s_th * c_th) / root);
    double A_wall = 2.0 * Ap + CORE_PI * c->geo.B * V / Ap;

    if (V_out)      *V_out = V;
    if (dV_out)     *dV_out = dV;
    if (A_wall_out) *A_wall_out = A_wall;
}

double core_cyl0d_half_sine_lift(double theta, double th_open, double th_close, double L_max)
{
    if (theta <= th_open || theta >= th_close || th_close <= th_open || L_max <= 0.0) {
        return 0.0;
    }
    double phase = (theta - th_open) / (th_close - th_open);
    double lift = L_max * sin(CORE_PI * phase);
    return (lift < 0.0) ? 0.0 : lift; /* Guard G10 */
}

double core_cyl0d_valve_eff_area(int n_v, double D_v, double L_v, double cos_beta, double Cd)
{
    if (n_v <= 0 || D_v <= 0.0 || L_v <= 0.0 || Cd <= 0.0) {
        return 0.0;
    }
    double nv = (double)n_v;
    /* §4.6.4: cap curtain area at seat throat area */
    double A_curtain = nv * CORE_PI * D_v * L_v * cos_beta;
    double A_seat    = nv * 0.25 * CORE_PI * D_v * D_v;
    return Cd * core_min(A_curtain, A_seat);
}

double core_cyl0d_orifice_mdot(double A_eff, double p_u, double T_u,
                               double p_d, double gamma, double R_mix)
{
    if (A_eff <= 0.0 || p_u <= p_d || p_u <= CORE_P_MIN || T_u < 100.0 ||
        gamma <= 1.0 || R_mix <= 0.0) {
        return 0.0;
    }
    double r = core_clamp(p_d / p_u, 1.0e-6, 1.0); /* Guard G9 */
    double r_c = pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));
    double fac;
    if (r <= r_c) {
        fac = sqrt(gamma) * pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));
    } else {
        double r_1g = pow(r, 1.0 / gamma);
        double term = r_1g * r_1g - r * r_1g;
        fac = sqrt(core_max(0.0, (2.0 * gamma / (gamma - 1.0)) * term));
    }
    return A_eff * (p_u / sqrt(R_mix * T_u)) * fac;
}

static void refresh_thermo_state(const Cylinder0D *c, double theta, double V,
                                 double m_val, double U_val,
                                 double T_guess, double *T_out, double *p_out,
                                 double *R_out, double *gam_out, double *h_int_out,
                                 double *xb_out, double *dxb_out, double *Yb_out)
{
    double xb = 0.0, dxb = 0.0;
    if (c->use_multi_wiebe) {
        core_comb_multi_wiebe_eval(&c->multi_wiebe, theta, &xb, &dxb);
    } else {
        core_comb_wiebe(&c->comb, theta, &xb, &dxb);
    }
    /* §5.3.5 + C12: Y_b = x_r + (1 - x_r) * eta_comb * x_b */
    double Yb_raw = c->x_r + (1.0 - c->x_r) * c->comb.eta_comb * xb;
    double Yb = core_clamp(Yb_raw, 0.0, 1.0);

    double u_sp = U_val / core_max(m_val, CORE_M_CLAMP);
    double T = 300.0, R_m = 287.2, gam_m = 1.4, h_int = 0.0;

    if (c->const_gamma_mode) {
        double cv = c->const_cv;
        double gam = c->const_gamma;
        R_m = cv * (gam - 1.0);
        gam_m = gam;
        T = core_clamp(TREF + u_sp / cv, CORE_T_MIN, CORE_T_MAX);
        double u_sens = cv * (T - TREF);
        h_int = c->neg_ctrl_us_flux ? u_sens : (u_sens + R_m * T);
    } else {
        unsigned int dummy_flags = 0;
        double u_m = 0.0, cv_m = 0.0;
        T = core_thermo_T_from_u_props(u_sp, c->Y_u, c->Y_b, (FuelKind)c->comb.fuel,
                                       c->y_f_u, Yb, T_guess, &dummy_flags,
                                       &u_m, &cv_m, &R_m);
        gam_m = (cv_m + R_m) / core_max(cv_m, 1.0);
        /* C5: always use static enthalpy h_s = u_s + R*T unless neg_ctrl_us_flux */
        h_int = c->neg_ctrl_us_flux ? u_m : (u_m + R_m * T);
    }

    double p = m_val * R_m * T / core_max(V, 1.0e-12);
    if (p < 1.0) {
        p = 1.0; /* §5.8 p <= 0 release floor */
    }

    if (T_out)     *T_out = T;
    if (p_out)     *p_out = p;
    if (R_out)     *R_out = R_m;
    if (gam_out)   *gam_out = gam_m;
    if (h_int_out) *h_int_out = h_int;
    if (xb_out)    *xb_out = xb;
    if (dxb_out)   *dxb_out = dxb;
    if (Yb_out)    *Yb_out = Yb;
}

void core_cyl0d_latch_woschni_ivc(Cylinder0D *c)
{
    if (!c) {
        return;
    }
    double T = 0.0, p = 0.0, R_m = 0.0, gam_m = 1.4, h_i = 0.0, xb = 0.0, dxb = 0.0, Yb = 0.0;
    double V = 0.0;
    core_cyl0d_kinematics(c, c->theta, &V, NULL, NULL);
    refresh_thermo_state(c, c->theta, V, c->m, c->U, c->T_guess,
                         &T, &p, &R_m, &gam_m, &h_i, &xb, &dxb, &Yb);
    (void)R_m; (void)h_i; (void)xb; (void)dxb; (void)Yb;
    /* C9: dedicated Woschni latch fields, never touching m_ivc/T_ivc */
    c->p_ref_w     = p;
    c->V_ref_w     = V;
    c->T_ref_w     = T;
    c->gamma_ref_w = gam_m;
    c->ivc_latched = 1;
}

void core_cyl0d_init(Cylinder0D *c, double B, double S, double l, double cr,
                     int is_diesel, double rpm)
{
    if (!c) {
        return;
    }
    memset(c, 0, sizeof(*c));
    core_geo0d_init(&c->geo, B, S, l, cr, 1);
    core_comb_init_default(&c->comb, is_diesel);
    core_ht_init_default(&c->ht, HT_WOSCHNI, B, is_diesel ? 480.0 : 450.0);

    core_thermo_air_21_79(c->Y_u);
    double phi_prod = c->comb.phi_used;
    core_thermo_frozen_products((FuelKind)c->comb.fuel, phi_prod, c->Y_b);

    c->y_f_u = (c->comb.fuel != FUEL_NONE && c->comb.phi_used > 0.0)
             ? 1.0 / (1.0 + c->comb.AFR_st / c->comb.phi_used)
             : 0.0;

    c->R_u_mix = core_thermo_R_charge(c->Y_u, (FuelKind)c->comb.fuel, c->y_f_u);
    c->R_b_mix = core_thermo_R(c->Y_b);

    c->omega = rpm * CORE_TWO_PI / 60.0;
    c->x_r   = 0.0;

    /* Default port & valve parameters (§5.3.4, §8.4, §8.10) */
    const double d2r = CORE_PI / 180.0;
    c->th_ivo = -355.0 * d2r;
    c->th_ivc = -140.0 * d2r;
    c->th_evo =  140.0 * d2r;
    c->th_evc =  355.0 * d2r;
    c->th_ivc_latch = -140.0 * d2r;

    c->L_max_in    = 0.010;
    c->L_max_ex    = 0.010;
    c->D_v_in      = 0.033;
    c->D_v_ex      = 0.033;
    c->Cd_in       = 0.60;
    c->Cd_ex       = 0.60;
    c->cos_beta_in = cos(45.0 * d2r);
    c->cos_beta_ex = cos(45.0 * d2r);
    c->n_v_in      = 1;
    c->n_v_ex      = 1;
    c->valve_auto_lift = 1;

    if (is_diesel) {
        c->p_i = 2.0e5; c->T_i = 330.0;
        c->p_e = 1.5e5; c->T_e = 500.0;
    } else {
        c->p_i = 1.0e5; c->T_i = 300.0;
        c->p_e = 1.05e5; c->T_e = 700.0;
    }

    /* Nominal trapped fuel mass at IVC */
    double V_ivc = 0.0;
    core_cyl0d_kinematics(c, c->th_ivc, &V_ivc, NULL, NULL);
    double m_ivc_nom = c->p_i * V_ivc / (c->R_u_mix * c->T_i);
    c->comb.m_f = m_ivc_nom * c->y_f_u;

    core_cyl0d_reset(c, c->th_ivc, c->p_i, c->T_i, -1.0);
}

void core_cyl0d_init_stub(Cylinder0D *c, double V_const, double p_i, double T_i,
                          double p_0, double T_0, double m_0,
                          double A_eff, double rpm)
{
    if (!c) {
        return;
    }
    memset(c, 0, sizeof(*c));
    double B = 0.086;
    core_geo0d_init(&c->geo, B, 0.0, 0.143, 10.5, 1);
    c->geo.Vc = V_const;
    c->is_stub_vol = 1;

    core_comb_init_default(&c->comb, 0);
    c->comb.enable = 0;
    core_ht_init_default(&c->ht, HT_NONE, B, 300.0);

    core_thermo_air_21_79(c->Y_u);
    core_thermo_frozen_products(FUEL_IC8H18, 0.90, c->Y_b);
    c->y_f_u = 1.0 / (1.0 + 15.13 / 0.90);
    c->R_u_mix = core_thermo_R_charge(c->Y_u, FUEL_IC8H18, c->y_f_u);
    c->R_b_mix = core_thermo_R(c->Y_b);

    c->p_i = p_i; c->T_i = T_i;
    c->p_e = CORE_P_ATM; c->T_e = T_i;
    c->A_i = A_eff;
    c->A_e = 0.0;
    c->valve_auto_lift = 0;
    c->omega = rpm * CORE_TWO_PI / 60.0;

    core_cyl0d_reset(c, 0.0, p_0, T_0, m_0);
}

void core_cyl0d_reset(Cylinder0D *c, double theta0, double p0, double T0, double m_override)
{
    if (!c) {
        return;
    }
    c->theta = theta0;
    c->flags = SIM_WARN_NONE;
    c->guard_state = 0;
    c->ivc_latched = 0;

    double V0 = 0.0, dV0 = 0.0, A_w0 = 0.0;
    core_cyl0d_kinematics(c, theta0, &V0, &dV0, &A_w0);

    double u0 = 0.0, gam0 = 1.4, R0 = c->R_u_mix;
    if (c->const_gamma_mode) {
        R0   = c->const_cv * (c->const_gamma - 1.0);
        gam0 = c->const_gamma;
        u0   = c->const_cv * (T0 - TREF);
    } else {
        double Yb0 = core_clamp(c->x_r, 0.0, 1.0);
        double cv0 = 0.0;
        core_thermo_blend_props(c->Y_u, c->Y_b, (FuelKind)c->comb.fuel,
                                c->y_f_u, Yb0, T0, &u0, &cv0, &R0);
        gam0 = (cv0 + R0) / core_max(cv0, 1.0);
    }

    double m0 = (m_override > 0.0) ? m_override : (p0 * V0 / (R0 * T0));
    c->m_ivc   = m0;
    c->T_ivc   = T0;
    c->T_guess = T0;
    c->m       = m0;
    c->U       = m0 * u0;
    c->m_fb    = 0.0;
    c->x_b     = 0.0;
    c->Y_b_frac = core_clamp(c->x_r, 0.0, 1.0);

    /* Disable (p - p_mot) Woschni term during gas exchange prior to IVC latch */
    if (c->valve_auto_lift && theta0 < c->th_ivc_latch - 1.0e-12) {
        c->p_ref_w = 0.0;
    } else {
        c->p_ref_w = p0;
    }
    c->V_ref_w     = V0;
    c->T_ref_w     = T0;
    c->gamma_ref_w = gam0;

    c->W      = 0.0;
    c->Qw_int = 0.0;
    c->Qc_int = 0.0;
    c->H_in   = 0.0;
    c->H_out  = 0.0;
    c->m_in   = 0.0;
    c->m_out  = 0.0;

    /* Evaluate initial derived diagnostics */
    double dm0 = 0.0, dU0 = 0.0;
    Cylinder0D diag = *c;
    core_cyl0d_rhs(c, theta0, c->m, c->U, T0, &dm0, &dU0, &diag);
    (void)dm0; (void)dU0;
    c->T      = diag.T;
    c->p      = diag.p;
    c->V      = diag.V;
    c->dV     = diag.dV;
    c->A_wall = diag.A_wall;
    c->w_vel  = diag.w_vel;
    c->h_c    = diag.h_c;
    c->mdot_i = diag.mdot_i;
    c->mdot_e = diag.mdot_e;
    c->h_i    = diag.h_i;
    c->h_e    = diag.h_e;
    c->Qdot_w = diag.Qdot_w;
    c->Qdot_c = diag.Qdot_c;
    c->p_max  = diag.p;
    c->p_min  = diag.p;
    c->T_max  = diag.T;
    c->T_min  = diag.T;
}

void core_cyl0d_rhs(const Cylinder0D *c, double theta, double m_val, double U_val,
                    double T_guess, double *dm_dth_out, double *dU_dth_out,
                    Cylinder0D *diag_out)
{
    double V = 0.0, dV = 0.0, A_wall = 0.0;
    core_cyl0d_kinematics(c, theta, &V, &dV, &A_wall);

    double T = 300.0, p = 1.0e5, R_m = 287.2, gam_m = 1.4, h_int = 0.0;
    double xb = 0.0, dxb = 0.0, Yb = 0.0;
    refresh_thermo_state(c, theta, V, m_val, U_val, T_guess,
                         &T, &p, &R_m, &gam_m, &h_int, &xb, &dxb, &Yb);

    double L_i = c->L_i;
    double L_e = c->L_e;
    double A_i = c->A_i;
    double A_e = c->A_e;
    if (c->valve_auto_lift) {
        L_i = core_cyl0d_half_sine_lift(theta, c->th_ivo, c->th_ivc, c->L_max_in);
        L_e = core_cyl0d_half_sine_lift(theta, c->th_evo, c->th_evc, c->L_max_ex);
        A_i = core_cyl0d_valve_eff_area(c->n_v_in, c->D_v_in, L_i, c->cos_beta_in, c->Cd_in);
        A_e = core_cyl0d_valve_eff_area(c->n_v_ex, c->D_v_ex, L_e, c->cos_beta_ex, c->Cd_ex);
    }

    /* Port thermo properties (gamma, R, h_s via C5 core_thermo_h_sens*) */
    double R_pi = c->R_u_mix, gam_pi = 1.4, h_pi = 0.0;
    double R_pe = c->R_b_mix, gam_pe = 1.35, h_pe = 0.0;
    int need_in_port = (diag_out != NULL) || (A_i > 0.0 && c->p_i >= p);
    int need_ex_port = (diag_out != NULL) || (A_e > 0.0 && p < c->p_e);

    if (c->const_gamma_mode) {
        R_pi   = c->const_cv * (c->const_gamma - 1.0);
        gam_pi = c->const_gamma;
        h_pi   = c->neg_ctrl_us_flux
               ? (c->const_cv * (c->T_i - TREF))
               : (c->const_cv * (c->T_i - TREF) + R_pi * c->T_i);
        R_pe   = R_pi;
        gam_pe = gam_pi;
        h_pe   = c->neg_ctrl_us_flux
               ? (c->const_cv * (c->T_e - TREF))
               : (c->const_cv * (c->T_e - TREF) + R_pe * c->T_e);
    } else {
        if (need_in_port) {
            double cp_pi = core_thermo_cp_charge(c->Y_u, (FuelKind)c->comb.fuel, c->y_f_u, c->T_i);
            double cv_pi = core_max(cp_pi - R_pi, 1.0);
            gam_pi = cp_pi / cv_pi;
            h_pi = c->neg_ctrl_us_flux
                 ? core_thermo_u_sens_charge(c->Y_u, (FuelKind)c->comb.fuel, c->y_f_u, c->T_i)
                 : core_thermo_h_sens_charge(c->Y_u, (FuelKind)c->comb.fuel, c->y_f_u, c->T_i);
        }
        if (need_ex_port) {
            double cp_pe = core_thermo_cp(c->Y_b, c->T_e);
            double cv_pe = core_max(cp_pe - R_pe, 1.0);
            gam_pe = cp_pe / cv_pe;
            h_pe = c->neg_ctrl_us_flux
                 ? core_thermo_u_sens(c->Y_b, c->T_e)
                 : core_thermo_h_sens(c->Y_b, c->T_e); /* C5 & C2: exhaust port T_e */
        }
    }

    if (c->fault_valve_in_leak_cda > A_i) A_i = c->fault_valve_in_leak_cda;
    if (c->fault_valve_ex_leak_cda > A_e) A_e = c->fault_valve_ex_leak_cda;

    /* Upwind valve flow & enthalpy (§5.3.4) */
    double mdot_i = 0.0, h_i_up = h_pi;
    if (A_i > 0.0) {
        if (c->p_i >= p) {
            mdot_i = core_cyl0d_orifice_mdot(A_i, c->p_i, c->T_i, p, gam_pi, R_pi);
            h_i_up = h_pi;
        } else {
            mdot_i = -core_cyl0d_orifice_mdot(A_i, p, T, c->p_i, gam_m, R_m);
            h_i_up = h_int;
        }
    }

    double mdot_e = 0.0, h_e_up = h_int;
    if (A_e > 0.0) {
        if (p >= c->p_e) {
            mdot_e = core_cyl0d_orifice_mdot(A_e, p, T, c->p_e, gam_m, R_m);
            h_e_up = h_int;
        } else {
            /* C2: exhaust backflow uses port gas at T_e, never interior T */
            mdot_e = -core_cyl0d_orifice_mdot(A_e, c->p_e, c->T_e, p, gam_pe, R_pe);
            h_e_up = h_pe;
        }
    }

    /* Wall heat transfer (§5.5) */
    double rpm = c->omega * 60.0 / CORE_TWO_PI;
    double Sp = 2.0 * c->geo.S * rpm / 60.0; /* §5.3.3 */
    double w_vel = 0.0;
    double h_c = core_ht_coeff(&c->ht, p, T, V, Sp, L_i, L_e, c->geo.Vd,
                               c->p_ref_w, c->V_ref_w, c->T_ref_w, c->gamma_ref_w, &w_vel);
    double Qdot_w = h_c * A_wall * (T - c->ht.T_wall); /* W */

    /* Heat release rate in [J/rad] (§5.3.2 & §5.4.6) */
    double q_lhv   = c->use_multi_wiebe ? c->multi_wiebe.q_lhv_j_kg      : c->comb.LHV;
    double m_f_tot = c->use_multi_wiebe ? c->multi_wiebe.m_fuel_total_kg : c->comb.m_f;
    double Qdot_c_rad = c->comb.enable
                      ? (c->comb.eta_comb * m_f_tot * q_lhv * dxb)
                      : 0.0;

    double omega_safe = (fabs(c->omega) > 1.0e-6) ? c->omega : 1.0e-6;
    double mdot_bb = 0.0;
    if (c->fault_ring_blowby_cda > 0.0) {
        double p_cc = (c->fault_p_crankcase_pa > 1.0) ? c->fault_p_crankcase_pa : 101325.0;
        if (p > p_cc) mdot_bb = core_cyl0d_orifice_mdot(c->fault_ring_blowby_cda, p, T, p_cc, gam_m, R_m);
    }
    double dm_dth = (mdot_bb > 0.0) ? ((mdot_i - mdot_e - mdot_bb) / omega_safe) : ((mdot_i - mdot_e) / omega_safe);
    double dU_dth = Qdot_c_rad
                  + ((mdot_bb > 0.0) ? (-Qdot_w + mdot_i * h_i_up - mdot_e * h_e_up - mdot_bb * h_int) : (-Qdot_w + mdot_i * h_i_up - mdot_e * h_e_up)) / omega_safe
                  - p * dV;

    if (dm_dth_out) *dm_dth_out = dm_dth;
    if (dU_dth_out) *dU_dth_out = dU_dth;

    if (diag_out) {
        diag_out->T        = T;
        diag_out->p        = p;
        diag_out->V        = V;
        diag_out->dV       = dV;
        diag_out->A_wall   = A_wall;
        diag_out->w_vel    = w_vel;
        diag_out->h_c      = h_c;
        diag_out->mdot_i   = mdot_i;
        diag_out->mdot_e   = mdot_e;
        diag_out->h_i      = h_i_up;
        diag_out->h_e      = h_e_up;
        diag_out->Qdot_w   = Qdot_w;
        diag_out->Qdot_c   = Qdot_c_rad * omega_safe; /* W */
        diag_out->x_b      = xb;
        diag_out->m_fb     = c->comb.eta_comb * m_f_tot * xb;
        diag_out->Y_b_frac = Yb;
        diag_out->L_i      = L_i;
        diag_out->L_e      = L_e;
        diag_out->A_i      = A_i;
        diag_out->A_e      = A_e;
    }
}

static int rk4_advance_raw(Cylinder0D *c, double th0, double dth,
                           double m0, double U0, double Tg,
                           double *m_out, double *U_out)
{
    double k1m = 0.0, k1U = 0.0;
    double k2m = 0.0, k2U = 0.0;
    double k3m = 0.0, k3U = 0.0;
    double k4m = 0.0, k4U = 0.0;

    core_cyl0d_rhs(c, th0,             m0,                U0,                Tg, &k1m, &k1U, NULL);
    core_cyl0d_rhs(c, th0 + 0.5 * dth, m0 + 0.5*dth*k1m,  U0 + 0.5*dth*k1U,  Tg, &k2m, &k2U, NULL);
    core_cyl0d_rhs(c, th0 + 0.5 * dth, m0 + 0.5*dth*k2m,  U0 + 0.5*dth*k2U,  Tg, &k3m, &k3U, NULL);
    core_cyl0d_rhs(c, th0 + dth,       m0 + dth*k3m,      U0 + dth*k3U,      Tg, &k4m, &k4U, NULL);

    double mn = m0 + (dth / 6.0) * (k1m + 2.0 * k2m + 2.0 * k3m + k4m);
    double Un = U0 + (dth / 6.0) * (k1U + 2.0 * k2U + 2.0 * k3U + k4U);
    if (!isfinite(mn) || !isfinite(Un) || mn <= 0.0) {
        return -1;
    }
    *m_out = mn;
    *U_out = Un;
    return 0;
}

int core_cyl0d_step_rk4(Cylinder0D *c, double dtheta)
{
    if (!c || !isfinite(dtheta) || dtheta <= 0.0) {
        if (c) c->flags |= SIM_ERR_NAN;
        return -1;
    }

    /* Latch Woschni IVC state once at IVC crossing (C9) */
    if (c->valve_auto_lift && !c->ivc_latched && c->theta >= c->th_ivc_latch - 1.0e-12) {
        core_cyl0d_latch_woschni_ivc(c);
    }

    double m_save = c->m;
    double U_save = c->U;
    double th_save = c->theta;
    double p_prev = c->p;
    double Qw_prev = c->Qdot_w;
    double mi_prev = c->mdot_i, hi_prev = c->h_i;
    double me_prev = c->mdot_e, he_prev = c->h_e;

    double mn = 0.0, Un = 0.0;
    int status = rk4_advance_raw(c, th_save, dtheta, m_save, U_save, c->T_guess, &mn, &Un);
    if (status < 0) {
        /* C4 / §5.8 Gate 1: halve dtheta and retry */
        c->guard_state = 1;
        double half = 0.5 * dtheta;
        double mm = 0.0, Um = 0.0;
        if (rk4_advance_raw(c, th_save, half, m_save, U_save, c->T_guess, &mm, &Um) == 0 &&
            rk4_advance_raw(c, th_save + half, half, mm, Um, c->T_guess, &mn, &Un) == 0) {
            status = 0;
        } else {
            /* Gate 2 & Gate 3: roll back and clamp mass floor 1e-9 kg */
            c->guard_state = 3;
            c->flags |= STATE_CLAMPED;
            mn = CORE_M_CLAMP;
            Un = U_save;
            if (!isfinite(Un)) {
                c->flags |= SIM_ERR_NAN;
                return -1;
            }
        }
    }

    c->m = mn;
    c->U = Un;
    c->theta = th_save + dtheta;

    double dm_dummy = 0.0, dU_dummy = 0.0;
    Cylinder0D diag = *c;
    core_cyl0d_rhs(c, c->theta, c->m, c->U, c->T_guess, &dm_dummy, &dU_dummy, &diag);
    (void)dm_dummy; (void)dU_dummy;

    c->T        = diag.T;
    c->p        = diag.p;
    c->V        = diag.V;
    c->dV       = diag.dV;
    c->A_wall   = diag.A_wall;
    c->w_vel    = diag.w_vel;
    c->h_c      = diag.h_c;
    c->mdot_i   = diag.mdot_i;
    c->mdot_e   = diag.mdot_e;
    c->h_i      = diag.h_i;
    c->h_e      = diag.h_e;
    c->Qdot_w   = diag.Qdot_w;
    c->Qdot_c   = diag.Qdot_c;
    c->x_b      = diag.x_b;
    c->m_fb     = diag.m_fb;
    c->Y_b_frac = diag.Y_b_frac;
    c->L_i      = diag.L_i;
    c->L_e      = diag.L_e;
    c->A_i      = diag.A_i;
    c->A_e      = diag.A_e;
    c->T_guess  = diag.T;

    /* Trapezoidal work and flux integrals (§5.3.6) */
    double dV_mid = 0.0;
    core_cyl0d_kinematics(c, th_save + 0.5 * dtheta, NULL, &dV_mid, NULL);
    double dt = dtheta / core_max(fabs(c->omega), 1.0e-6);

    c->W      += 0.5 * (p_prev + c->p) * dV_mid * dtheta;
    c->Qw_int += 0.5 * (Qw_prev + c->Qdot_w) * dt;
    c->H_in   += 0.5 * (mi_prev * hi_prev + c->mdot_i * c->h_i) * dt;
    c->H_out  += 0.5 * (me_prev * he_prev + c->mdot_e * c->h_e) * dt;
    c->m_in   += 0.5 * (mi_prev + c->mdot_i) * dt;
    c->m_out  += 0.5 * (me_prev + c->mdot_e) * dt;
    /* Algebraic cumulative heat release (§5.3.2) */
    {
        double q_lhv   = c->use_multi_wiebe ? c->multi_wiebe.q_lhv_j_kg      : c->comb.LHV;
        double m_f_tot = c->use_multi_wiebe ? c->multi_wiebe.m_fuel_total_kg : c->comb.m_f;
        c->Qc_int = c->comb.enable ? (c->comb.eta_comb * m_f_tot * q_lhv * c->x_b) : 0.0;
    }

    if (c->p > c->p_max) c->p_max = c->p;
    if (c->p < c->p_min) c->p_min = c->p;
    if (c->T > c->T_max) c->T_max = c->T;
    if (c->T < c->T_min) c->T_min = c->T;

    if (!c->const_gamma_mode) {
        double Yb_raw = c->x_r + (1.0 - c->x_r) * c->comb.eta_comb * c->x_b;
        if (Yb_raw < -1.0e-12 || Yb_raw > 1.0 + 1.0e-12) {
            c->flags |= SIM_WARN_YB;
        }
    }

    return 0;
}

void core_cyl0d_pack_telem(const Cylinder0D *c, double dt, double out[TELEM_STRIDE])
{
    if (!c || !out) {
        return;
    }
    out[TL_THETA]  = c->theta;
    out[TL_P]      = c->p;
    out[TL_T]      = c->T;
    out[TL_V]      = c->V;
    out[TL_M]      = c->m;
    out[TL_U]      = c->U;
    out[TL_XB]     = c->x_b;
    out[TL_YB]     = c->Y_b_frac;
    out[TL_MDOT_I] = c->mdot_i;
    out[TL_MDOT_E] = c->mdot_e;
    out[TL_HC]     = c->h_c;
    out[TL_QW]     = c->Qdot_w;
    out[TL_QDOTC]  = c->Qdot_c;
    out[TL_MB]     = c->m_fb;
    out[TL_PMAX]   = c->p_max;
    out[TL_TMAX]   = c->T_max;
    out[TL_FMEP]   = c->fmep;
    out[TL_W]      = c->W;
    out[TL_QC_INT] = c->Qc_int;
    out[TL_FLAGS]  = (double)c->flags;
    out[TL_GUARD]  = (double)c->guard_state;
    out[TL_DT]     = dt;
}
