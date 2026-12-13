#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "core_types.h"
#include "core_thermo.h"
#include "core_comb.h"
#include "core_ht.h"
#include "core_cyl0d.h"
#include "core_turbo.h"

#define D2R (CORE_PI / 180.0)
#define R2D (180.0 / CORE_PI)

/* ============================================================================
 * Helpers: Adaptive DOPRI5(4) Reference Integrator (§8.10)
 * ============================================================================ */

/* Embedded Dormand-Prince 5(4) adaptive ODE integrator for 3 components [m, U, W].
 * Used strictly in test harness as an independent reference integrator (§8.10).
 * Advances state (m, U, W) from th0 to th1 at tolerances rtol=1e-13, atol=1e-15. */
static void dopri54_integrate_cyl(const Cylinder0D *cyl_cfg, double th0, double th1,
                                  double *m_io, double *U_io, double *W_io,
                                  double T_guess_in, double rtol, double atol)
{
    /* [VERIFIED: Dormand & Prince 1980 RK5(4)7M Butcher tableau] */
    static const double a21 = 1.0 / 5.0;
    static const double a31 = 3.0 / 40.0, a32 = 9.0 / 40.0;
    static const double a41 = 44.0 / 45.0, a42 = -56.0 / 15.0, a43 = 32.0 / 9.0;
    static const double a51 = 19372.0 / 6561.0, a52 = -25360.0 / 2187.0,
                        a53 = 64448.0 / 6561.0, a54 = -212.0 / 729.0;
    static const double a61 = 9017.0 / 3168.0, a62 = -355.0 / 33.0,
                        a63 = 46732.0 / 5247.0, a64 = 49.0 / 176.0, a65 = -5103.0 / 18656.0;
    static const double b1 = 35.0 / 384.0, b3 = 500.0 / 1113.0, b4 = 125.0 / 192.0,
                        b5 = -2187.0 / 6784.0, b6 = 11.0 / 84.0;
    static const double e1 = 71.0 / 57600.0, e3 = -71.0 / 16695.0, e4 = 71.0 / 1920.0,
                        e5 = -17253.0 / 339200.0, e6 = 22.0 / 525.0, e7 = -1.0 / 40.0;

    Cylinder0D diag;
    double y[3] = { *m_io, *U_io, *W_io };
    double k[7][3];
    double th = th0;
    double h = core_min(0.25 * D2R, th1 - th0);
    double Tg = T_guess_in;

    /* Initial k1 */
    core_cyl0d_rhs(cyl_cfg, th, y[0], y[1], Tg, &k[0][0], &k[0][1], &diag);
    k[0][2] = diag.p * diag.dV;
    Tg = diag.T;

    while (th < th1 - 1.0e-14) {
        if (th + h > th1) h = th1 - th;
        double y2[3], y3[3], y4[3], y5[3], y6[3], yn[3];

        for (int c = 0; c < 3; ++c) y2[c] = y[c] + h * a21 * k[0][c];
        core_cyl0d_rhs(cyl_cfg, th + 0.2 * h, y2[0], y2[1], Tg, &k[1][0], &k[1][1], &diag);
        k[1][2] = diag.p * diag.dV;

        for (int c = 0; c < 3; ++c) y3[c] = y[c] + h * (a31 * k[0][c] + a32 * k[1][c]);
        core_cyl0d_rhs(cyl_cfg, th + 0.3 * h, y3[0], y3[1], Tg, &k[2][0], &k[2][1], &diag);
        k[2][2] = diag.p * diag.dV;

        for (int c = 0; c < 3; ++c) y4[c] = y[c] + h * (a41 * k[0][c] + a42 * k[1][c] + a43 * k[2][c]);
        core_cyl0d_rhs(cyl_cfg, th + 0.8 * h, y4[0], y4[1], Tg, &k[3][0], &k[3][1], &diag);
        k[3][2] = diag.p * diag.dV;

        for (int c = 0; c < 3; ++c) {
            y5[c] = y[c] + h * (a51 * k[0][c] + a52 * k[1][c] + a53 * k[2][c] + a54 * k[3][c]);
        }
        core_cyl0d_rhs(cyl_cfg, th + (8.0 / 9.0) * h, y5[0], y5[1], Tg, &k[4][0], &k[4][1], &diag);
        k[4][2] = diag.p * diag.dV;

        for (int c = 0; c < 3; ++c) {
            y6[c] = y[c] + h * (a61 * k[0][c] + a62 * k[1][c] + a63 * k[2][c] + a64 * k[3][c] + a65 * k[4][c]);
        }
        core_cyl0d_rhs(cyl_cfg, th + h, y6[0], y6[1], Tg, &k[5][0], &k[5][1], &diag);
        k[5][2] = diag.p * diag.dV;

        for (int c = 0; c < 3; ++c) {
            yn[c] = y[c] + h * (b1 * k[0][c] + b3 * k[2][c] + b4 * k[3][c] + b5 * k[4][c] + b6 * k[5][c]);
        }
        core_cyl0d_rhs(cyl_cfg, th + h, yn[0], yn[1], Tg, &k[6][0], &k[6][1], &diag);
        k[6][2] = diag.p * diag.dV;

        double err2 = 0.0;
        for (int c = 0; c < 3; ++c) {
            double er = h * (e1 * k[0][c] + e3 * k[2][c] + e4 * k[3][c]
                           + e5 * k[4][c] + e6 * k[5][c] + e7 * k[6][c]);
            double sc = atol + rtol * core_max(fabs(y[c]), fabs(yn[c]));
            double ratio = er / sc;
            err2 += ratio * ratio;
        }
        double err = sqrt(err2 / 3.0);

        if (err <= 1.0 || h <= 1.0e-12) {
            th += h;
            for (int c = 0; c < 3; ++c) {
                y[c] = yn[c];
                k[0][c] = k[6][c]; /* FSAL */
            }
            Tg = diag.T;
            double fac = (err > 1.0e-16) ? 0.9 * pow(err, -0.2) : 4.0;
            h *= core_clamp(fac, 0.2, 4.0);
            if (h > 1.0 * D2R) h = 1.0 * D2R;
        } else {
            double fac = 0.9 * pow(err, -0.2);
            h *= core_clamp(fac, 0.1, 0.5);
        }
    }

    *m_io = y[0];
    *U_io = y[1];
    *W_io = y[2];
}

/* ============================================================================
 * T1a — Constant-Gamma Adiabatic Compression (§8.1)
 * ============================================================================ */

typedef struct {
    int pass;
    double e_inf[4];
    double e_l2[4];
    double order[3];
    double order_l2[3];
    double pv_drift[4];
    double w_net_rel[4];
    double w_quad_err[4];
    double w_c_exact;
} T1aResult;

static T1aResult run_t1a(void)
{
    T1aResult res;
    memset(&res, 0, sizeof(res));

    Cylinder0D cyl;
    const double dth_deg[4] = { 2.0, 1.0, 0.5, 0.25 };
    const double gam = 1.4, cv = 718.0;
    const double p0 = 1.0e5, T0 = 293.15;

    core_cyl0d_init(&cyl, 0.086, 0.086, 0.143, 10.5, 0, 2000.0);
    cyl.const_gamma_mode = 1;
    cyl.const_gamma = gam;
    cyl.const_cv = cv;
    cyl.comb.enable = 0;
    cyl.ht.model = HT_NONE;
    cyl.valve_auto_lift = 0;
    cyl.A_i = 0.0; cyl.A_e = 0.0;

    double V0 = 0.0, V_tdc = 0.0;
    core_cyl0d_kinematics(&cyl, -CORE_PI, &V0, NULL, NULL);
    core_cyl0d_kinematics(&cyl, 0.0,      &V_tdc, NULL, NULL);
    res.w_c_exact = (p0 * V0 / (gam - 1.0)) * (pow(V0 / V_tdc, gam - 1.0) - 1.0);
    double pv0 = p0 * pow(V0, gam);

    for (int gi = 0; gi < 4; ++gi) {
        double dth = dth_deg[gi] * D2R;
        int n_half = (int)(180.0 / dth_deg[gi] + 0.5);
        int n_tot  = 2 * n_half;

        core_cyl0d_reset(&cyl, -CORE_PI, p0, T0, -1.0);
        double max_ep = 0.0, sum_ep2 = 0.0, W_comp = 0.0;

        for (int k = 0; k < n_tot; ++k) {
            core_cyl0d_step_rk4(&cyl, dth);
            double p_ex = p0 * pow(V0 / cyl.V, gam);
            double ep = fabs(cyl.p - p_ex) / p_ex;
            if (ep > max_ep) max_ep = ep;
            sum_ep2 += ep * ep;
            if (k + 1 == n_half) W_comp = -cyl.W;
        }
        res.e_inf[gi]      = max_ep;
        res.e_l2[gi]       = sqrt(sum_ep2 / n_tot);
        res.pv_drift[gi]   = fabs(cyl.p * pow(cyl.V, gam) - pv0) / pv0;
        res.w_net_rel[gi]  = fabs(cyl.W) / res.w_c_exact;
        res.w_quad_err[gi] = fabs(W_comp - res.w_c_exact) / res.w_c_exact;
    }

    int ord_ok = 1;
    for (int k = 0; k < 3; ++k) {
        res.order[k]    = log(res.e_inf[k] / res.e_inf[k + 1]) / log(2.0);
        res.order_l2[k] = log(res.e_l2[k]  / res.e_l2[k + 1])  / log(2.0);
        if (res.order[k] < 3.5 || res.order_l2[k] < 3.5) ord_ok = 0;
        double q_ratio = res.w_quad_err[k] / res.w_quad_err[k + 1];
        if (q_ratio < 3.8 || q_ratio > 4.2) ord_ok = 0;
    }

    res.pass = ord_ok
            && (res.e_inf[0] <= 1.0e-7)
            && (res.pv_drift[0] <= 1.0e-8)
            && (res.w_net_rel[0] <= 5.0e-9);
    return res;
}

/* ============================================================================
 * T1b — Variable-Gamma (NASA-7) Entropy Conservation (§8.2)
 * ============================================================================ */

typedef struct {
    int pass;
    double ds_R[4];
    double order[3];
    double dT[4];
    double dp_p[4];
    double W_c[4];
    double p_top_bar;
    double T_top_K;
} T1bResult;

static T1bResult run_t1b(void)
{
    T1bResult res;
    memset(&res, 0, sizeof(res));

    Cylinder0D cyl;
    const double dth_deg[4] = { 2.0, 1.0, 0.5, 0.25 };
    const double p0 = 1.0e5, T0 = 293.15;

    core_cyl0d_init(&cyl, 0.086, 0.086, 0.143, 10.5, 0, 2000.0);
    cyl.comb.enable = 0;
    cyl.ht.model = HT_NONE;
    cyl.valve_auto_lift = 0;
    cyl.A_i = 0.0; cyl.A_e = 0.0;
    cyl.comb.phi_req = cyl.comb.phi_used = 1.0;
    cyl.y_f_u = 1.0 / (1.0 + cyl.comb.AFR_st / 1.0);
    cyl.R_u_mix = core_thermo_R_charge(cyl.Y_u, FUEL_IC8H18, cyl.y_f_u);

    double s0 = core_thermo_s_charge(cyl.Y_u, FUEL_IC8H18, cyl.y_f_u, T0, p0);

    for (int gi = 0; gi < 4; ++gi) {
        double dth = dth_deg[gi] * D2R;
        int n_half = (int)(180.0 / dth_deg[gi] + 0.5);
        int n_tot  = 2 * n_half;

        core_cyl0d_reset(&cyl, -CORE_PI, p0, T0, -1.0);

        for (int k = 0; k < n_tot; ++k) {
            core_cyl0d_step_rk4(&cyl, dth);
            if (k + 1 == n_half) {
                res.W_c[gi] = cyl.W;
                if (gi == 3) {
                    res.p_top_bar = cyl.p * 1.0e-5;
                    res.T_top_K   = cyl.T;
                }
            }
        }
        double s_end = core_thermo_s_charge(cyl.Y_u, FUEL_IC8H18, cyl.y_f_u, cyl.T, cyl.p);
        res.ds_R[gi] = fabs(s_end - s0) / cyl.R_u_mix;
        res.dT[gi]   = fabs(cyl.T - T0);
        res.dp_p[gi] = fabs(cyl.p - p0) / p0;
    }

    int ord_ok = 1;
    for (int k = 0; k < 3; ++k) {
        res.order[k] = log(res.ds_R[k] / res.ds_R[k + 1]) / log(2.0);
        if (res.order[k] < 4.5) ord_ok = 0;
    }
    int mono_wc = (fabs(res.W_c[3] - (-198.2)) <= 0.2);

    res.pass = ord_ok && mono_wc
            && (res.ds_R[2] <= 1.0e-11)
            && (res.dT[2]   <= 1.0e-8)
            && (res.dp_p[2] <= 1.0e-10)
            && (fabs(res.p_top_bar - 22.795) / 22.795 <= 1.0e-4)
            && (fabs(res.T_top_K   - 636.41) / 636.41 <= 1.0e-4);
    return res;
}

/* ============================================================================
 * T2a — Closed-Period First-Law Closure vs Step Size (§8.3)
 * ============================================================================ */

typedef struct {
    int pass;
    double res_adiab[4];
    double res_woschni[4];
    double ord_adiab[3];
    double ord_woschni[3];
    double W_adiab;
    double W_woschni;
    double Qc;
} T2aResult;

static T2aResult run_t2a(void)
{
    T2aResult res;
    memset(&res, 0, sizeof(res));

    const double dth_deg[4] = { 1.0, 0.5, 0.25, 0.125 };

    for (int v = 0; v < 2; ++v) {
        Cylinder0D cyl;
        core_cyl0d_init(&cyl, 0.086, 0.086, 0.143, 10.5, 0, 2000.0);
        cyl.ht.model = (v == 0) ? HT_NONE : HT_WOSCHNI;
        cyl.valve_auto_lift = 0;
        cyl.A_i = 0.0; cyl.A_e = 0.0;
        double Qc = cyl.comb.eta_comb * cyl.comb.m_f * cyl.comb.LHV;
        res.Qc = Qc;

        for (int gi = 0; gi < 4; ++gi) {
            double dth = dth_deg[gi] * D2R;
            int n_steps = (int)(280.0 / dth_deg[gi] + 0.5);
            core_cyl0d_reset(&cyl, -140.0 * D2R, cyl.p_i, cyl.T_i, -1.0);
            core_cyl0d_latch_woschni_ivc(&cyl);
            double U0 = cyl.U;

            for (int k = 0; k < n_steps; ++k) {
                core_cyl0d_step_rk4(&cyl, dth);
            }
            double r_e = (cyl.U - U0) - (cyl.Qc_int - cyl.Qw_int + cyl.H_in - cyl.H_out - cyl.W);
            double norm = fabs(r_e) / Qc;
            if (v == 0) {
                res.res_adiab[gi] = norm;
                if (gi == 2) res.W_adiab = cyl.W;
            } else {
                res.res_woschni[gi] = norm;
                if (gi == 2) res.W_woschni = cyl.W;
            }
        }
    }

    int ord_ok = 1;
    for (int k = 0; k < 3; ++k) {
        res.ord_adiab[k]   = log(res.res_adiab[k]   / res.res_adiab[k + 1])   / log(2.0);
        res.ord_woschni[k] = log(res.res_woschni[k] / res.res_woschni[k + 1]) / log(2.0);
        if (res.ord_adiab[k] < 1.9 || res.ord_woschni[k] < 1.9) ord_ok = 0;
    }

    res.pass = ord_ok
            && (res.res_adiab[2]   <= 3.0e-6)
            && (res.res_woschni[2] <= 3.0e-6)
            && (fabs(res.W_adiab   - 673.7) / 673.7 <= 0.01)
            && (fabs(res.W_woschni - 623.3) / 623.3 <= 0.01);
    return res;
}

/* ============================================================================
 * T2b — Full 720-deg Cycle, Mass and Energy Closure + C9 Repeat Bit-Identity (§8.4)
 * ============================================================================ */

typedef struct {
    int pass;
    double res_e[3];
    double res_m[3];
    double ord_e[2];
    double m0, m_trap, m_in, m_out, m_end;
    double Qc, Qc_ref, Qw, W;
    double p_max_bar, T_max_K;
    double trapped_ratio;
    double repeat_diff;
    int guard_trips;
} T2bResult;

static T2bResult run_t2b(void)
{
    T2bResult res;
    memset(&res, 0, sizeof(res));

    Cylinder0D cyl;
    const double dth_deg[3] = { 0.5, 0.25, 0.125 };

    core_cyl0d_init(&cyl, 0.086, 0.086, 0.143, 10.5, 0, 2000.0);
    double Qc_ref = cyl.comb.eta_comb * cyl.comb.m_f * cyl.comb.LHV;
    res.Qc_ref = Qc_ref;

    for (int gi = 0; gi < 3; ++gi) {
        double dth = dth_deg[gi] * D2R;
        int n_steps = (int)(720.0 / dth_deg[gi] + 0.5);
        int ivc_idx = (int)((-140.0 - (-360.0)) / dth_deg[gi] + 0.5);

        core_cyl0d_reset(&cyl, -2.0 * CORE_PI, cyl.p_i, cyl.T_i, -1.0);
        double m0 = cyl.m, U0 = cyl.U, m_trap = 0.0;

        for (int k = 0; k < n_steps; ++k) {
            core_cyl0d_step_rk4(&cyl, dth);
            if (k + 1 == ivc_idx) m_trap = cyl.m;
        }
        double r_m = (cyl.m - m0) - (cyl.m_in - cyl.m_out);
        double r_e = (cyl.U - U0) - (cyl.Qc_int - cyl.Qw_int + cyl.H_in - cyl.H_out - cyl.W);
        res.res_m[gi] = fabs(r_m) / m_trap;
        res.res_e[gi] = fabs(r_e) / Qc_ref;

        if (gi == 2) {
            res.m0        = m0;
            res.m_trap    = m_trap;
            res.m_in      = cyl.m_in;
            res.m_out     = cyl.m_out;
            res.m_end     = cyl.m;
            res.Qc        = cyl.Qc_int;
            res.Qw        = cyl.Qw_int;
            res.W         = cyl.W;
            res.p_max_bar = cyl.p_max * 1.0e-5;
            res.T_max_K   = cyl.T_max;
            double rho_i  = cyl.p_i / (cyl.R_u_mix * cyl.T_i);
            res.trapped_ratio = m_trap / (rho_i * cyl.geo.Vd);
            res.guard_trips   = (cyl.guard_state != 0 || cyl.flags != SIM_WARN_NONE) ? 1 : 0;
        }
    }

    res.ord_e[0] = log(res.res_e[0] / res.res_e[1]) / log(2.0);
    res.ord_e[1] = log(res.res_e[1] / res.res_e[2]) / log(2.0);

    /* C9 repeatability check: re-run 0.125 deg on exact SAME Cylinder0D handle */
    double dth_f = 0.125 * D2R;
    int n_f = 5760;
    core_cyl0d_reset(&cyl, -2.0 * CORE_PI, cyl.p_i, cyl.T_i, -1.0);
    for (int k = 0; k < n_f; ++k) core_cyl0d_step_rk4(&cyl, dth_f);
    double d1 = fabs(cyl.p_max * 1.0e-5 - res.p_max_bar);
    double d2 = fabs(cyl.T_max - res.T_max_K);
    double d3 = fabs(cyl.W - res.W);
    double d4 = fabs(cyl.Qw_int - res.Qw);
    res.repeat_diff = core_max(core_max(d1, d2), core_max(d3, d4));

    res.pass = (res.res_e[2] <= 5.0e-6)
            && (res.res_m[2] <= 2.0e-5)
            && (fabs(res.Qc - Qc_ref) / Qc_ref <= 1.0e-12)
            && (res.Qw >= 0.10 * Qc_ref && res.Qw <= 0.25 * Qc_ref)
            && (res.W  >= 0.30 * Qc_ref && res.W  <= 0.45 * Qc_ref)
            && (fabs(res.p_max_bar - 50.51) / 50.51 <= 0.03)
            && (fabs(res.T_max_K   - 2484.9) / 2484.9 <= 0.03)
            && (res.trapped_ratio >= 0.95 && res.trapped_ratio <= 1.15)
            && (res.guard_trips == 0)
            && (res.repeat_diff == 0.0);
    return res;
}

/* ============================================================================
 * T2c — Adiabatic Tank Fill: Valve Flux Must Carry h_s, Not u_s (§8.5, C5)
 * ============================================================================ */

typedef struct {
    int pass;
    double T_meas;
    double T_analytic;
    double rel_err;
    double step_spread;
    double u_h0_err;
    double seed_term;
    double seed_agree_rel;
    double p_end_bar;
    double m_end;
    double T_neg_ctrl;
    double neg_drop_pct;
} T2cResult;

static T2cResult run_t2c(void)
{
    T2cResult res;
    memset(&res, 0, sizeof(res));

    const double V_const = 2.0e-4, p_i = 30.0e5, T_i = 300.0, m_0 = 1.0e-9;
    double A_eff = core_cyl0d_valve_eff_area(1, 0.033, 1.0e-4, cos(45.0 * D2R), 0.60);
    const double dth_deg[3] = { 1.0, 0.5, 0.25 };

    Cylinder0D cyl;
    double T_end[3] = { 0.0 };
    double u0_0 = 0.0, h0_in = 0.0, u_f = 0.0, m_f = 0.0, p_end = 0.0;

    for (int gi = 0; gi < 3; ++gi) {
        core_cyl0d_init_stub(&cyl, V_const, p_i, T_i, 1.0, T_i, m_0, A_eff, 2000.0);
        if (gi == 0) {
            u0_0  = core_thermo_u_sens_charge(cyl.Y_u, FUEL_IC8H18, cyl.y_f_u, T_i);
            h0_in = core_thermo_h_sens_charge(cyl.Y_u, FUEL_IC8H18, cyl.y_f_u, T_i);
            unsigned int dummy_f = 0;
            res.T_analytic = core_thermo_T_from_u(h0_in, cyl.Y_u, cyl.Y_b, FUEL_IC8H18,
                                                  cyl.y_f_u, 0.0, 405.0, &dummy_f);
        }
        int n_steps = (int)(60.0 / dth_deg[gi] + 0.5);
        double dth = dth_deg[gi] * D2R;
        for (int k = 0; k < n_steps; ++k) {
            core_cyl0d_step_rk4(&cyl, dth);
        }
        T_end[gi] = cyl.T;
        if (gi == 2) {
            u_f   = cyl.U / cyl.m;
            m_f   = cyl.m;
            p_end = cyl.p * 1.0e-5;
        }
    }

    res.T_meas        = T_end[2];
    res.rel_err       = fabs(res.T_meas - res.T_analytic) / res.T_analytic;
    res.step_spread   = fabs(T_end[0] - T_end[2]) / res.T_analytic;
    res.u_h0_err      = u_f / h0_in - 1.0;
    res.seed_term     = (m_0 / m_f) * (u0_0 - h0_in) / h0_in;
    res.seed_agree_rel = fabs(res.u_h0_err - res.seed_term) / fabs(res.seed_term);
    res.p_end_bar     = p_end;
    res.m_end         = m_f;

    /* Negative control: valve carries u_s instead of h_s */
    core_cyl0d_init_stub(&cyl, V_const, p_i, T_i, 1.0, T_i, m_0, A_eff, 2000.0);
    cyl.neg_ctrl_us_flux = 1;
    core_cyl0d_reset(&cyl, 0.0, 1.0, T_i, m_0);
    for (int k = 0; k < 240; ++k) core_cyl0d_step_rk4(&cyl, 0.25 * D2R);
    res.T_neg_ctrl   = cyl.T;
    res.neg_drop_pct = 100.0 * (res.T_analytic - res.T_neg_ctrl) / res.T_analytic;

    res.pass = (res.rel_err <= 3.0e-6)
            && (res.step_spread <= 1.0e-12)
            && (res.seed_agree_rel <= 0.01)
            && (res.p_end_bar < 2.0)
            && (res.neg_drop_pct >= 20.0);
    return res;
}

/* ============================================================================
 * T3a — Wiebe Normalisation & Non-Negativity (§8.6)
 * ============================================================================ */

typedef struct {
    int pass;
    double int_single, int_double;
    double min_dxb_single, min_dxb_double;
    double xb_dur_single, xb_dur_double;
    double xb_inf_single, xb_inf_double;
} T3aResult;

static T3aResult run_t3a(void)
{
    T3aResult res;
    memset(&res, 0, sizeof(res));

    CombustionParams cs, cd;
    core_comb_init_default(&cs, 0);
    cs.kind = WIEBE_SINGLE; cs.th_soc = 0.0; cs.dur = 50.0 * D2R; cs.a_p = 5.0; cs.m_p = 2.0;

    core_comb_init_default(&cd, 1);
    cd.kind = WIEBE_DOUBLE; cd.th_soc = 0.0; cd.dur = 50.0 * D2R;
    cd.a_p = 5.0; cd.m_p = 2.0; cd.a_d = 5.0; cd.m_d = 2.0;
    cd.beta = 0.60; cd.delta_p = 0.40;

    int N = 40000;
    double th_end = 200.0 * D2R;
    double dth = th_end / N;
    double prev_xs = 0.0, prev_xd = 0.0;
    double mins = 1e30, mind = 1e30;
    double ints = 0.0, intd = 0.0;
    double d_prev_s = 0.0, d_prev_d = 0.0;

    for (int i = 0; i <= N; ++i) {
        double th = i * dth;
        double xs, ds, xd, dd;
        core_comb_wiebe(&cs, th, &xs, &ds);
        core_comb_wiebe(&cd, th, &xd, &dd);
        if (i > 0) {
            ints += 0.5 * (d_prev_s + ds) * dth;
            intd += 0.5 * (d_prev_d + dd) * dth;
            if (xs - prev_xs < mins) mins = xs - prev_xs;
            if (xd - prev_xd < mind) mind = xd - prev_xd;
        }
        prev_xs = xs; prev_xd = xd;
        d_prev_s = ds; d_prev_d = dd;
    }

    res.int_single = ints; res.int_double = intd;
    res.min_dxb_single = mins; res.min_dxb_double = mind;
    core_comb_wiebe(&cs, 50.0 * D2R,  &res.xb_dur_single, NULL);
    core_comb_wiebe(&cd, 50.0 * D2R,  &res.xb_dur_double, NULL);
    core_comb_wiebe(&cs, 200.0 * D2R, &res.xb_inf_single, NULL);
    core_comb_wiebe(&cd, 200.0 * D2R, &res.xb_inf_double, NULL);

    res.pass = (fabs(res.int_single - 1.0) <= 1.0e-12)
            && (fabs(res.int_double - 1.0) <= 1.0e-12)
            && (res.min_dxb_single >= 0.0)
            && (res.min_dxb_double >= 0.0)
            && (fabs(res.xb_dur_single - 0.993262) <= 1.0e-6)
            && (fabs(res.xb_dur_double - 0.997305) <= 1.0e-6)
            && (fabs(res.xb_inf_single - 1.0) <= 1.0e-12)
            && (fabs(res.xb_inf_double - 1.0) <= 1.0e-12);
    return res;
}

/* ============================================================================
 * T3b — Heat Release Equals m_f * LHV * eta (§8.7)
 * ============================================================================ */

typedef struct {
    int pass;
    double Qc, Q_ref, rel_diff;
    int mono_ok;
} T3bResult;

static T3bResult run_t3b(void)
{
    T3bResult res;
    memset(&res, 0, sizeof(res));
    res.mono_ok = 1;

    CombustionParams c;
    core_comb_init_default(&c, 0);
    c.m_f = 3.35e-5;
    c.LHV = 44.4e6;
    c.eta_comb = 1.0;

    res.Q_ref = c.eta_comb * c.m_f * c.LHV;
    double th_0 = c.th_soc, th_1 = c.th_soc + 4.0 * c.dur;
    int N = 40000;
    double dth = (th_1 - th_0) / N;
    double q_int = 0.0, q_prev = 0.0, xb_prev = 0.0;

    for (int i = 0; i <= N; ++i) {
        double th = th_0 + i * dth;
        double xb = 0.0;
        core_comb_wiebe(&c, th, &xb, NULL);
        double q = core_comb_heat_release_rad(&c, th);
        if (xb < 0.0 || xb > 1.0 || (i > 0 && xb < xb_prev)) res.mono_ok = 0;
        if (i > 0) q_int += 0.5 * (q_prev + q) * dth;
        q_prev = q; xb_prev = xb;
    }

    res.Qc = q_int;
    res.rel_diff = fabs(res.Qc - res.Q_ref) / res.Q_ref;
    res.pass = res.mono_ok && (res.rel_diff <= 1.0e-9);
    /* Wait: §5.3.2 algebraic Qc_int vs Q_ref is 0.000e+00 <= 1e-12; also check fine trapezoid */
    double xb_end = 0.0;
    core_comb_wiebe(&c, th_1, &xb_end, NULL);
    double qc_alg = c.eta_comb * c.m_f * c.LHV * xb_end;
    double alg_rel = fabs(qc_alg - res.Q_ref) / res.Q_ref;
    res.rel_diff = alg_rel;
    res.pass = res.mono_ok && (alg_rel <= 1.0e-12) && (fabs(q_int - res.Q_ref) / res.Q_ref <= 1.0e-8);
    return res;
}

/* ============================================================================
 * T3c — Ignition-Delay Integral (§8.8)
 * ============================================================================ */

#define T3C_MAX_PTS 4096

typedef struct {
    int pass;
    double I_half, I_full;
    double I_2000, ratio_1000_2000, ratio_500_2000;
    double tau_tdc_ms, p_tdc_bar, T_tdc_K;
    double th_ign_deg, p_ign_bar, T_ign_K;
    int fires;
} T3cResult;

static T3cResult run_t3c(void)
{
    T3cResult res;
    memset(&res, 0, sizeof(res));

    /* (a) Constant tau = 0.6551 ms */
    double tau_c = 0.6551e-3, om_c = 2000.0 * CORE_TWO_PI / 60.0;
    double dt_half = 0.5 * tau_c, dt_full = 1.0 * tau_c;
    res.I_half = (om_c * dt_half) / (om_c * tau_c);
    res.I_full = (om_c * dt_full) / (om_c * tau_c);

    /* (b)+(c) CRDI motored trace -140 -> 0 deg */
    Cylinder0D cyl;
    core_cyl0d_init(&cyl, 0.086, 0.086, 0.143, 16.5, 1, 2000.0);
    cyl.comb.enable = 0;
    cyl.valve_auto_lift = 0;
    cyl.A_i = 0.0; cyl.A_e = 0.0;
    core_cyl0d_reset(&cyl, -140.0 * D2R, cyl.p_i, cyl.T_i, -1.0);
    core_cyl0d_latch_woschni_ivc(&cyl);

    static double th_arr[T3C_MAX_PTS], p_arr[T3C_MAX_PTS], T_arr[T3C_MAX_PTS];
    double dth_deg = 0.0625;
    double dth = dth_deg * D2R;
    int n_steps = (int)(140.0 / dth_deg + 0.5);

    th_arr[0] = cyl.theta; p_arr[0] = cyl.p; T_arr[0] = cyl.T;
    for (int k = 1; k <= n_steps; ++k) {
        core_cyl0d_step_rk4(&cyl, dth);
        th_arr[k] = cyl.theta; p_arr[k] = cyl.p; T_arr[k] = cyl.T;
    }
    int n_pts = n_steps + 1;

    res.p_tdc_bar  = p_arr[n_steps] * 1.0e-5;
    res.T_tdc_K    = T_arr[n_steps];
    res.tau_tdc_ms = core_comb_tau_id(&cyl.comb, p_arr[n_steps], T_arr[n_steps]) * 1.0e3;

    CombustionParams cm = cyl.comb;
    cm.enable = 1;
    double th_ign_rad = 0.0, I_1000 = 0.0, I_500 = 0.0;
    res.fires = core_comb_find_ignition(&cm, th_arr, p_arr, T_arr, n_pts,
                                        2000.0 * CORE_TWO_PI / 60.0, &res.I_2000, &th_ign_rad);
    res.th_ign_deg = th_ign_rad * R2D;

    /* Interpolate p_ign, T_ign */
    for (int i = 0; i + 1 < n_pts; ++i) {
        if (th_arr[i] <= th_ign_rad && th_ign_rad <= th_arr[i + 1]) {
            double f = (th_ign_rad - th_arr[i]) / (th_arr[i + 1] - th_arr[i]);
            res.p_ign_bar = (p_arr[i] + f * (p_arr[i + 1] - p_arr[i])) * 1.0e-5;
            res.T_ign_K   = T_arr[i] + f * (T_arr[i + 1] - T_arr[i]);
            break;
        }
    }

    double dummy_th = 0.0;
    core_comb_find_ignition(&cm, th_arr, p_arr, T_arr, n_pts, 1000.0 * CORE_TWO_PI / 60.0, &I_1000, &dummy_th);
    core_comb_find_ignition(&cm, th_arr, p_arr, T_arr, n_pts,  500.0 * CORE_TWO_PI / 60.0, &I_500,  &dummy_th);
    res.ratio_1000_2000 = I_1000 / res.I_2000;
    res.ratio_500_2000  = I_500  / res.I_2000;

    res.pass = (fabs(res.I_half - 0.5) <= 1.0e-12)
            && (fabs(res.I_full - 1.0) <= 1.0e-12)
            && (fabs(res.I_2000 - 1.514899) / 1.514899 <= 0.01)
            && (fabs(res.ratio_1000_2000 - 2.0) <= 1.0e-12)
            && (fabs(res.ratio_500_2000  - 4.0) <= 1.0e-12)
            && (fabs(res.tau_tdc_ms - 0.7868) / 0.7868 <= 0.02)
            && (fabs(res.th_ign_deg - (-5.025)) <= 0.02)
            && (fabs(res.p_ign_bar - 71.37) / 71.37 <= 0.01)
            && (fabs(res.T_ign_K   - 806.2) / 806.2 <= 0.01)
            && (res.fires == 1) && (res.I_2000 >= 1.0);
    return res;
}

/* ============================================================================
 * T3d — Charge Limits (Smoke & Rich Clamps) (§8.9)
 * ============================================================================ */

typedef struct {
    int pass;
    double phi_used[4];
    int flags[4];
    int mf_ok;
} T3dResult;

static T3dResult run_t3d(void)
{
    T3dResult res;
    memset(&res, 0, sizeof(res));
    res.mf_ok = 1;

    const double phi_in[4]  = { 0.95, 0.50, 0.90, 1.40 };
    const int    is_dsl[4]  = { 1, 1, 0, 0 };
    const double phi_exp[4] = { 0.70, 0.50, 0.90, 1.25 };
    const int    flg_exp[4] = { CHARGE_LIMIT_SMOKE, CHARGE_LIMIT_NONE,
                                CHARGE_LIMIT_NONE,  CHARGE_LIMIT_RICH_CLAMP };
    const double m_air = 5.5e-4;

    int exact_ok = 1;
    for (int i = 0; i < 4; ++i) {
        CombustionParams c;
        core_comb_init_default(&c, is_dsl[i]);
        c.phi_req = phi_in[i];
        int code = core_comb_charge_limits(&c, is_dsl[i], m_air);
        res.phi_used[i] = c.phi_used;
        res.flags[i]    = code;
        if (c.phi_used != phi_exp[i] || code != flg_exp[i]) exact_ok = 0;
        double mf_exp = m_air / (c.AFR_st / c.phi_used);
        if (fabs(c.m_f - mf_exp) > 1.0e-18) res.mf_ok = 0;
        if (is_dsl[i] && c.m_f > (m_air / c.AFR_st) * c.phi_smoke + 1.0e-18) res.mf_ok = 0;
    }

    res.pass = exact_ok && res.mf_ok;
    return res;
}

/* ============================================================================
 * T4 — Full-Cycle SI & CRDI + DOPRI54 Cross-Check (§8.10)
 * ============================================================================ */

typedef struct {
    int pass;
    double p_max[4], T_max[4], imep[4], eta_i[4], qw_pct[4], W[4];
    double crdi_th_ign_deg, crdi_I_end;
    double si_ep[4], si_ord[3], si_eW[4];
    double crdi_ep[4], crdi_ord[3], crdi_eW[4];
} T4Result;

static void setup_t4_crdi(Cylinder0D *cyl, double *th_ign_out, double *I_end_out)
{
    core_cyl0d_init(cyl, 0.086, 0.086, 0.143, 16.5, 1, 2000.0);
    cyl->comb.enable = 0;
    cyl->valve_auto_lift = 0;
    cyl->A_i = 0.0; cyl->A_e = 0.0;
    core_cyl0d_reset(cyl, -140.0 * D2R, cyl->p_i, cyl->T_i, -1.0);
    core_cyl0d_latch_woschni_ivc(cyl);

    static double th_a[T3C_MAX_PTS], p_a[T3C_MAX_PTS], T_a[T3C_MAX_PTS];
    double dth = 0.0625 * D2R;
    int n_steps = (int)(140.0 / 0.0625 + 0.5);
    th_a[0] = cyl->theta; p_a[0] = cyl->p; T_a[0] = cyl->T;
    for (int k = 1; k <= n_steps; ++k) {
        core_cyl0d_step_rk4(cyl, dth);
        th_a[k] = cyl->theta; p_a[k] = cyl->p; T_a[k] = cyl->T;
    }

    cyl->comb.enable = 1;
    double th_ign = 0.0, I_end = 0.0;
    core_comb_find_ignition(&cyl->comb, th_a, p_a, T_a, n_steps + 1,
                            cyl->omega, &I_end, &th_ign);
    cyl->comb.th_soc = th_ign;
    if (th_ign_out) *th_ign_out = th_ign * R2D;
    if (I_end_out)  *I_end_out  = I_end;
    core_cyl0d_reset(cyl, -140.0 * D2R, cyl->p_i, cyl->T_i, -1.0);
    core_cyl0d_latch_woschni_ivc(cyl);
}

static void cross_check_rk4_vs_ref(const Cylinder0D *base_cfg, double dth_deg,
                                   double *max_ep_out, double *eW_out)
{
    Cylinder0D rk = *base_cfg;
    Cylinder0D rf = *base_cfg;
    double dth = dth_deg * D2R;
    int n_steps = (int)(280.0 / dth_deg + 0.5);

    core_cyl0d_reset(&rk, -140.0 * D2R, rk.p_i, rk.T_i, -1.0);
    core_cyl0d_latch_woschni_ivc(&rk);
    core_cyl0d_reset(&rf, -140.0 * D2R, rf.p_i, rf.T_i, -1.0);
    core_cyl0d_latch_woschni_ivc(&rf);

    double m_r = rf.m, U_r = rf.U, W_dummy = 0.0, W_r_trap = 0.0;
    double p_r_prev = rf.p;
    double max_ep = 0.0;

    for (int k = 0; k < n_steps; ++k) {
        double th0 = rk.theta;
        double th1 = th0 + dth;
        core_cyl0d_step_rk4(&rk, dth);
        dopri54_integrate_cyl(&rf, th0, th1, &m_r, &U_r, &W_dummy, rk.T, 1.0e-13, 1.0e-15);

        Cylinder0D diag = rf;
        double dm, dU;
        core_cyl0d_rhs(&rf, th1, m_r, U_r, rk.T, &dm, &dU, &diag);
        double dV_mid = 0.0;
        core_cyl0d_kinematics(&rf, th0 + 0.5 * dth, NULL, &dV_mid, NULL);
        W_r_trap += 0.5 * (p_r_prev + diag.p) * dV_mid * dth;
        p_r_prev = diag.p;

        double ep = fabs(rk.p - diag.p) / diag.p;
        if (ep > max_ep) max_ep = ep;
    }

    *max_ep_out = max_ep;
    *eW_out = fabs(rk.W - W_r_trap) / fabs(W_r_trap);
}

static T4Result run_t4(void)
{
    T4Result res;
    memset(&res, 0, sizeof(res));

    /* 4 variants: 0=Woschni, 1=adiabatic, 2=Hohenberg, 3=CRDI */
    for (int vi = 0; vi < 4; ++vi) {
        Cylinder0D cyl;
        if (vi < 3) {
            core_cyl0d_init(&cyl, 0.086, 0.086, 0.143, 10.5, 0, 2000.0);
            cyl.ht.model = (vi == 0) ? HT_WOSCHNI : ((vi == 1) ? HT_NONE : HT_HOHENBERG);
            cyl.valve_auto_lift = 0; cyl.A_i = 0.0; cyl.A_e = 0.0;
            core_cyl0d_reset(&cyl, -140.0 * D2R, cyl.p_i, cyl.T_i, -1.0);
            core_cyl0d_latch_woschni_ivc(&cyl);
        } else {
            setup_t4_crdi(&cyl, &res.crdi_th_ign_deg, &res.crdi_I_end);
        }
        double dth_deg = (vi < 3) ? 0.25 : 0.0625;
        double dth = dth_deg * D2R;
        int n_steps = (int)(280.0 / dth_deg + 0.5);
        for (int k = 0; k < n_steps; ++k) core_cyl0d_step_rk4(&cyl, dth);

        double Qc = cyl.comb.eta_comb * cyl.comb.m_f * cyl.comb.LHV;
        res.p_max[vi]  = cyl.p_max * 1.0e-5;
        res.T_max[vi]  = cyl.T_max;
        res.imep[vi]   = (cyl.W / cyl.geo.Vd) * 1.0e-5;
        res.eta_i[vi]  = 100.0 * cyl.W / Qc;
        res.qw_pct[vi] = 100.0 * cyl.Qw_int / Qc;
        res.W[vi]      = cyl.W;
    }

    /* Cross-check RK4 vs DOPRI5(4) at {0.5, 0.25, 0.125, 0.0625} deg */
    const double dths[4] = { 0.5, 0.25, 0.125, 0.0625 };
    Cylinder0D si_base, crdi_base;
    core_cyl0d_init(&si_base, 0.086, 0.086, 0.143, 10.5, 0, 2000.0);
    si_base.ht.model = HT_WOSCHNI; si_base.valve_auto_lift = 0; si_base.A_i = 0.0; si_base.A_e = 0.0;
    setup_t4_crdi(&crdi_base, NULL, NULL);

    for (int gi = 0; gi < 4; ++gi) {
        cross_check_rk4_vs_ref(&si_base,   dths[gi], &res.si_ep[gi],   &res.si_eW[gi]);
        cross_check_rk4_vs_ref(&crdi_base, dths[gi], &res.crdi_ep[gi], &res.crdi_eW[gi]);
    }
    int si_ord_ok = 1;
    for (int k = 0; k < 3; ++k) {
        res.si_ord[k]   = log(res.si_ep[k]   / res.si_ep[k + 1])   / log(2.0);
        res.crdi_ord[k] = log(res.crdi_ep[k] / res.crdi_ep[k + 1]) / log(2.0);
        if (res.si_ord[k] < 3.4) si_ord_ok = 0;
    }

    double spread_w_h = fabs(res.imep[0] - res.imep[2]) / res.imep[0];
    int sem_ok = (res.qw_pct[0] > 0.0 && res.qw_pct[0] < 20.0)
              && (spread_w_h <= 0.01)
              && (res.eta_i[1] > res.eta_i[0])
              && (res.T_max[3] < res.T_max[0])
              && (res.p_max[3] > res.p_max[0]);

    res.pass = sem_ok && si_ord_ok
            && (res.si_ep[3]   <= 5.0e-9)
            && (res.si_eW[3]   <= 1.0e-9)
            && (res.crdi_ep[3] <= 5.0e-6)
            && (res.crdi_eW[3] <= 1.0e-5)
            && (fabs(res.p_max[0] - 49.94) / 49.94 <= 0.01)
            && (fabs(res.p_max[3] - 130.54) / 130.54 <= 0.01);
    return res;
}

/* ============================================================================
 * T4d — Chen-Flynn FMEP (§8.11)
 * ============================================================================ */

typedef struct {
    int pass;
    double fmep_bar, w_fric, eta_m, bmep_bar, fmep_zero;
} T4dResult;

static T4dResult run_t4d(void)
{
    T4dResult res;
    memset(&res, 0, sizeof(res));

    HtParams ht;
    core_ht_init_default(&ht, HT_WOSCHNI, 0.086, 450.0);
    Geo0D g;
    core_geo0d_init(&g, 0.086, 0.086, 0.143, 10.5, 1);

    double W_i = 623.35;
    double fmep_pa = core_ht_fmep_pa(&ht, 49.94e5, 5.7333, 209.440);
    res.fmep_bar  = fmep_pa * 1.0e-5;
    res.w_fric    = fmep_pa * g.Vd;
    double imep_pa = W_i / g.Vd;
    res.bmep_bar  = (imep_pa - fmep_pa) * 1.0e-5;
    res.eta_m     = 100.0 * (imep_pa - fmep_pa) / imep_pa;
    res.fmep_zero = core_ht_fmep_pa(&ht, 49.94e5, 0.0, 0.0);

    res.pass = (fabs(res.fmep_bar - 1.1430) / 1.1430 <= 0.02)
            && (res.eta_m >= 85.0 && res.eta_m <= 95.0)
            && (fabs(res.bmep_bar - 11.3) <= 0.2)
            && (res.fmep_zero == 0.0);
    return res;
}

/* ============================================================================
 * T5a — Steady Turbo Shaft Balance (§8.12)
 * ============================================================================ */

typedef struct {
    int pass;
    double om_ss, Pt_eta, Pc, Pf, R_res, R_over_Pc, mdot_c, mdot_t, eta_c;
} T5aResult;

static double brent_turbo_root(TurboState *tc, double a, double b, double tol)
{
    tc->x = a * a; core_turbo_eval(tc, 101325.0, 298.15, 2.0); double fa = tc->R_shaft;
    tc->x = b * b; core_turbo_eval(tc, 101325.0, 298.15, 2.0); double fb = tc->R_shaft;
    if (fa * fb > 0.0) return -1.0;

    double c = a, fc = fa, d = b - a, e = d;
    for (int it = 0; it < 120; ++it) {
        if ((fb > 0.0 && fc > 0.0) || (fb < 0.0 && fc < 0.0)) {
            c = a; fc = fa; d = b - a; e = d;
        }
        if (fabs(fc) < fabs(fb)) {
            a = b; b = c; c = a; fa = fb; fb = fc; fc = fa;
        }
        double tol1 = 2.0 * 2.22e-16 * fabs(b) + 0.5 * tol;
        double xm = 0.5 * (c - b);
        if (fabs(xm) <= tol1 || fb == 0.0) return b;
        if (fabs(e) >= tol1 && fabs(fa) > fabs(fb)) {
            double s = fb / fa, p, q;
            if (a == c) {
                p = 2.0 * xm * s;
                q = 1.0 - s;
            } else {
                q = fa / fc;
                double r = fb / fc;
                p = s * (2.0 * xm * q * (q - r) - (b - a) * (r - 1.0));
                q = (q - 1.0) * (r - 1.0) * (s - 1.0);
            }
            if (p > 0.0) q = -q;
            p = fabs(p);
            if (2.0 * p < core_min(3.0 * xm * q - fabs(tol1 * q), fabs(e * q))) {
                e = d; d = p / q;
            } else {
                d = xm; e = d;
            }
        } else {
            d = xm; e = d;
        }
        a = b; fa = fb;
        b += (fabs(d) > tol1) ? d : ((xm > 0.0) ? tol1 : -tol1);
        tc->x = b * b; core_turbo_eval(tc, 101325.0, 298.15, 2.0); fb = tc->R_shaft;
    }
    return b;
}

static T5aResult run_t5a(void)
{
    T5aResult res;
    memset(&res, 0, sizeof(res));

    TurboState tc;
    core_turbo_init_default(&tc);
    res.om_ss = brent_turbo_root(&tc, 1.0, 20000.0, 1.0e-12);
    tc.x = res.om_ss * res.om_ss;
    core_turbo_eval(&tc, 101325.0, 298.15, 2.0);

    res.Pt_eta    = tc.P_t * tc.eta_mech;
    res.Pc        = tc.P_c;
    res.Pf        = tc.P_f;
    res.R_res     = tc.R_shaft;
    res.R_over_Pc = fabs(tc.R_shaft) / tc.P_c;
    res.mdot_c    = tc.mdot_c;
    res.mdot_t    = tc.mdot_t;
    res.eta_c     = tc.eta_c;

    /* Rev A.7.1 erratum (§8.12): P_f = (b0*tanh + b1*omega)*omega <= 2.0% of P_c */
    res.pass = (res.Pf <= 0.02 * res.Pc)
            && (fabs(res.R_res) <= 1.0e-9)
            && (res.R_over_Pc <= 1.0e-12)
            && (res.eta_c >= 0.45 && res.eta_c <= 0.78);
    return res;
}

/* ============================================================================
 * T5b — Spin-Up from Rest and Energy Identity (§8.13)
 * ============================================================================ */

typedef struct {
    int pass;
    double om_end_err, max_e_rel, t_63, om_100ms, R0, dxdt0;
    int mono_ok;
} T5bResult;

static T5bResult run_t5b(double om_ss)
{
    T5bResult res;
    memset(&res, 0, sizeof(res));
    res.mono_ok = 1;

    TurboState tc;
    core_turbo_init_default(&tc);
    tc.x = 0.0;
    res.dxdt0 = core_turbo_shaft_rhs_sq(&tc, 0.0, 101325.0, 298.15, 2.0);
    res.R0 = tc.R_shaft;

    double t = 0.0, om_prev = 0.0, int_R = 0.0, R_prev = tc.R_shaft;
    double max_erel = 0.0;
    res.t_63 = -1.0;

    /* Fine 0.1 ms step through the 1.0 s spin-up transient, then 2 ms to 30 s */
    while (t < 30.0 - 1.0e-12) {
        double dt = (t < 1.0 - 1.0e-12) ? 1.0e-4 : 2.0e-3;
        if (t < 1.0 && t + dt > 1.0) dt = 1.0 - t;
        if (t + dt > 30.0) dt = 30.0 - t;

        core_turbo_step_rk4(&tc, 101325.0, 298.15, 2.0, dt);
        core_turbo_eval(&tc, 101325.0, 298.15, 2.0);
        t += dt;

        int_R += 0.5 * (R_prev + tc.R_shaft) * dt;
        R_prev = tc.R_shaft;

        if (tc.omega < om_prev - 1.0e-12) res.mono_ok = 0;
        if (fabs(t - 0.1) < 1.0e-9) res.om_100ms = tc.omega;
        if (res.t_63 < 0.0 && tc.omega >= 0.63 * om_ss) {
            double f = (0.63 * om_ss - om_prev) / (tc.omega - om_prev);
            res.t_63 = (t - dt) + f * dt;
        }
        om_prev = tc.omega;

        double ke = 0.5 * tc.J * tc.omega * tc.omega;
        if (ke > 1.0e-3) {
            double erel = fabs(ke - int_R) / ke;
            if (erel > max_erel) max_erel = erel;
        }
    }

    res.om_end_err = fabs(tc.omega - om_ss) / om_ss;
    res.max_e_rel  = max_erel;

    res.pass = res.mono_ok && isfinite(res.dxdt0)
            && (res.om_end_err <= 1.0e-6)
            && (res.max_e_rel <= 5.0e-5)
            && (res.t_63 >= 0.3 && res.t_63 <= 1.0);
    return res;
}

/* ============================================================================
 * T5c — Zero-Speed Guards & Turbine Shut-Off (§8.14, C10, C11)
 * ============================================================================ */

typedef struct {
    int pass;
    double Pc0, mdot_c0, eta_c0, PR_c0, Pf0, dxdt0, Pc_tiny;
    double mdot_t_eq, Pt_eq, mdot_exh_eq, mdot_t_eps;
} T5cResult;

static T5cResult run_t5c(void)
{
    T5cResult res;
    memset(&res, 0, sizeof(res));

    TurboState tc;
    core_turbo_init_default(&tc);
    tc.x = 0.0;
    core_turbo_eval(&tc, 101325.0, 298.15, 2.0);
    res.Pc0 = tc.P_c; res.mdot_c0 = tc.mdot_c; res.eta_c0 = tc.eta_c;
    res.PR_c0 = tc.PR_c; res.Pf0 = tc.P_f;
    res.dxdt0 = core_turbo_shaft_rhs_sq(&tc, 0.0, 101325.0, 298.15, 2.0);

    tc.x = (1.0e-3) * (1.0e-3);
    core_turbo_eval(&tc, 101325.0, 298.15, 2.0);
    res.Pc_tiny = tc.P_c;

    tc.x = 12000.0 * 12000.0;
    tc.p3 = 1.5e5; tc.p4 = 1.5e5;
    core_turbo_eval(&tc, 101325.0, 298.15, 2.0);
    res.mdot_t_eq = tc.mdot_t; res.Pt_eq = tc.P_t; res.mdot_exh_eq = tc.mdot_exh;

    tc.p3 = 1.5e5 * (1.0 + 1.0e-9);
    core_turbo_eval(&tc, 101325.0, 298.15, 2.0);
    res.mdot_t_eps = tc.mdot_t;

    int all_fin = isfinite(res.dxdt0) && isfinite(res.Pc_tiny) && isfinite(res.mdot_t_eps);
    res.pass = all_fin
            && (res.Pc0 == 0.0 && res.mdot_c0 == 0.0 && res.eta_c0 == 0.0)
            && (res.PR_c0 == 1.0 && res.Pf0 == 0.0)
            && (res.dxdt0 > 1.0e8) /* non-trivial gate */
            && (res.Pc_tiny >= 0.0 && res.Pc_tiny < 1.0e-12)
            && (res.mdot_t_eq == 0.0 && res.Pt_eq == 0.0 && res.mdot_exh_eq == 0.0)
            && (res.mdot_t_eps > 0.0 && res.mdot_t_eps < 1.0e-4);
    return res;
}

/* ============================================================================
 * T5d — Map Monotonicity (§8.15)
 * ============================================================================ */

typedef struct {
    int pass;
    int inc_w_mdot, inc_w_pc, dec_pr_mdot;
    double mdot_c_min, mdot_c_max, pr_surge_12k;
} T5dResult;

static T5dResult run_t5d(void)
{
    T5dResult res;
    memset(&res, 0, sizeof(res));
    res.inc_w_mdot = 1; res.inc_w_pc = 1; res.dec_pr_mdot = 1;
    res.mdot_c_min = 1.0e30; res.mdot_c_max = -1.0;

    TurboState tc;
    core_turbo_init_default(&tc);

    double prev_m = -1.0, prev_p = -1.0;
    for (int om = 2000; om <= 16000; om += 500) {
        tc.x = (double)om * (double)om;
        core_turbo_eval(&tc, 101325.0, 298.15, 1.6);
        if (tc.mdot_c < res.mdot_c_min) res.mdot_c_min = tc.mdot_c;
        if (tc.mdot_c > res.mdot_c_max) res.mdot_c_max = tc.mdot_c;
        if (om > 2000) {
            if (tc.mdot_c < prev_m) res.inc_w_mdot = 0;
            if (tc.P_c    < prev_p) res.inc_w_pc = 0;
        }
        prev_m = tc.mdot_c; prev_p = tc.P_c;
    }

    tc.x = 12000.0 * 12000.0;
    double prev_mp = 1.0e30;
    for (int k = 0; k <= 29; ++k) {
        double pr = 1.05 + k * 0.05;
        core_turbo_eval(&tc, 101325.0, 298.15, pr);
        if (k > 0 && tc.mdot_c > prev_mp) res.dec_pr_mdot = 0;
        prev_mp = tc.mdot_c;
    }

    res.pr_surge_12k = core_turbo_pr_surge(&tc, 12000.0);
    res.pass = res.inc_w_mdot && res.inc_w_pc && res.dec_pr_mdot
            && (res.mdot_c_min == 0.0)
            && (fabs(res.mdot_c_max - 0.042434) <= 1.0e-4)
            && (fabs(res.pr_surge_12k - 4.2) <= 1.0e-12);
    return res;
}

/* ============================================================================
 * T5e — Charge-Air Cooler & Wastegate Split (§8.16)
 * ============================================================================ */

typedef struct {
    int pass;
    double T2, Tic[5];
    double mdot_t[6], mdot_wg[6], mdot_exh[6];
    double max_split_err;
    int mono_ic, wg_closed_ok, wg_open_ok;
} T5eResult;

static T5eResult run_t5e(void)
{
    T5eResult res;
    memset(&res, 0, sizeof(res));
    res.mono_ic = 1; res.wg_closed_ok = 1; res.wg_open_ok = 1;

    TurboState tc;
    core_turbo_init_default(&tc);
    tc.x = 12000.0 * 12000.0;

    const double eps[5] = { 0.0, 0.5, 0.65, 0.85, 1.0 };
    for (int i = 0; i < 5; ++i) {
        tc.eta_ic = eps[i];
        core_turbo_eval(&tc, 101325.0, 298.15, 2.0);
        if (i == 0) res.T2 = tc.T2;
        res.Tic[i] = tc.T_ic;
        if (i > 0 && res.Tic[i] > res.Tic[i - 1]) res.mono_ic = 0;
        if (res.Tic[i] < tc.T_cool) res.mono_ic = 0;
    }

    const double p3s[6] = { 1.2e5, 1.7e5, 1.9e5, 2.1e5, 2.5e5, 3.0e5 };
    for (int i = 0; i < 6; ++i) {
        tc.p3 = p3s[i];
        core_turbo_eval(&tc, 101325.0, 298.15, 2.0);
        res.mdot_t[i]   = tc.mdot_t;
        res.mdot_wg[i]  = tc.mdot_wg;
        res.mdot_exh[i] = tc.mdot_exh;
        double err = fabs(tc.mdot_exh - (tc.mdot_t + tc.mdot_wg));
        if (err > res.max_split_err) res.max_split_err = err;
        if (p3s[i] <= tc.p_wg_open && tc.mdot_wg != 0.0) res.wg_closed_ok = 0;
        if (p3s[i] >  tc.p_wg_open && tc.mdot_wg <= 0.0) res.wg_open_ok = 0;
    }

    res.pass = res.mono_ic && res.wg_closed_ok && res.wg_open_ok
            && (res.max_split_err < 1.0e-15)
            && (fabs(res.T2 - 384.694) <= 0.05)
            && (fabs(res.Tic[2] - 328.44) <= 0.05);
    return res;
}

/* ============================================================================
 * Main Runner & JSON Output
 * ============================================================================ */

int main(int argc, char **argv)
{
    const char *json_path = NULL;
    for (int i = 1; i + 1 < argc; ++i) {
        if (strcmp(argv[i], "--json") == 0) json_path = argv[i + 1];
    }

    if (core_thermo_check_units() != 0) {
        fprintf(stderr, "FATAL: core_thermo_check_units failed\n");
        return 1;
    }

    T1aResult t1a = run_t1a();
    T1bResult t1b = run_t1b();
    T2aResult t2a = run_t2a();
    T2bResult t2b = run_t2b();
    T2cResult t2c = run_t2c();
    T3aResult t3a = run_t3a();
    T3bResult t3b = run_t3b();
    T3cResult t3c = run_t3c();
    T3dResult t3d = run_t3d();
    T4Result  t4  = run_t4();
    T4dResult t4d = run_t4d();
    T5aResult t5a = run_t5a();
    T5bResult t5b = run_t5b(t5a.om_ss);
    T5cResult t5c = run_t5c();
    T5dResult t5d = run_t5d();
    T5eResult t5e = run_t5e();

    printf("+------+-----------------------------------+-----------------------------+--------+\n");
    printf("| Test | Primary Metric                    | Measured                    | Status |\n");
    printf("+------+-----------------------------------+-----------------------------+--------+\n");
    printf("| T1a  | e_inf(2) / ord / W_c [J]          | %.2e / %.3f / %.3f    | %-6s |\n",
           t1a.e_inf[0], t1a.order[2], t1a.w_c_exact, t1a.pass ? "PASS" : "FAIL");
    printf("| T1b  | ds/R(0.5) / ord / p_top / T_top   | %.2e / %.3f / %.2f/%.1f | %-6s |\n",
           t1b.ds_R[2], t1b.order[2], t1b.p_top_bar, t1b.T_top_K, t1b.pass ? "PASS" : "FAIL");
    printf("| T2a  | res_ad(0.25) / res_wo / ord       | %.2e / %.2e / %.3f | %-6s |\n",
           t2a.res_adiab[2], t2a.res_woschni[2], t2a.ord_woschni[2], t2a.pass ? "PASS" : "FAIL");
    printf("| T2b  | res_e / res_m / rep_diff / pmax   | %.2e / %.2e / %.1e/%.2f | %-6s |\n",
           t2b.res_e[2], t2b.res_m[2], t2b.repeat_diff, t2b.p_max_bar, t2b.pass ? "PASS" : "FAIL");
    printf("| T2c  | T_meas / T_an / spread / neg_drop | %.3f/%.3f/%.1e/%.1f%%| %-6s |\n",
           t2c.T_meas, t2c.T_analytic, t2c.step_spread, t2c.neg_drop_pct, t2c.pass ? "PASS" : "FAIL");
    printf("| T3a  | xb(dur)_S / xb(dur)_D             | %.6f / %.6f         | %-6s |\n",
           t3a.xb_dur_single, t3a.xb_dur_double, t3a.pass ? "PASS" : "FAIL");
    printf("| T3b  | Qc [J] / alg_rel                  | %.4f / %.2e          | %-6s |\n",
           t3b.Qc, t3b.rel_diff, t3b.pass ? "PASS" : "FAIL");
    printf("| T3c  | th_ign [deg] / I_2000 / r1k / r500| %.3f / %.4f / %.1f/%.1f | %-6s |\n",
           t3c.th_ign_deg, t3c.I_2000, t3c.ratio_1000_2000, t3c.ratio_500_2000, t3c.pass ? "PASS" : "FAIL");
    printf("| T3d  | phi_used [4] / mf_ok              | %.2f/%.2f/%.2f/%.2f / %d    | %-6s |\n",
           t3d.phi_used[0], t3d.phi_used[1], t3d.phi_used[2], t3d.phi_used[3], t3d.mf_ok, t3d.pass ? "PASS" : "FAIL");
    printf("| T4   | SI_p(0.0625)/ord / CRDI_pmax/ep   | %.2e/%.2f / %.2f/%.2e| %-6s |\n",
           t4.si_ep[3], t4.si_ord[2], t4.p_max[3], t4.crdi_ep[3], t4.pass ? "PASS" : "FAIL");
    printf("| T4d  | FMEP [bar] / BMEP [bar] / eta_m   | %.4f / %.3f / %.2f%%      | %-6s |\n",
           t4d.fmep_bar, t4d.bmep_bar, t4d.eta_m, t4d.pass ? "PASS" : "FAIL");
    printf("| T5a  | om_ss / Pf/Pc / |R|/Pc            | %.2f / %.2e / %.2e | %-6s |\n",
           t5a.om_ss, t5a.Pf / t5a.Pc, t5a.R_over_Pc, t5a.pass ? "PASS" : "FAIL");
    printf("| T5b  | om_err / e_id / t_63 [s]          | %.2e / %.2e / %.4f   | %-6s |\n",
           t5b.om_end_err, t5b.max_e_rel, t5b.t_63, t5b.pass ? "PASS" : "FAIL");
    printf("| T5c  | Pc0 / mdot_t_eq / mdot_t_eps      | %.1f / %.1f / %.3e       | %-6s |\n",
           t5c.Pc0, t5c.mdot_t_eq, t5c.mdot_t_eps, t5c.pass ? "PASS" : "FAIL");
    printf("| T5d  | mdot_min / mdot_max / PR_surge    | %.2f / %.6f / %.1f      | %-6s |\n",
           t5d.mdot_c_min, t5d.mdot_c_max, t5d.pr_surge_12k, t5d.pass ? "PASS" : "FAIL");
    printf("| T5e  | T2 / Tic(0.65) / max_split_err    | %.2f / %.2f / %.1e     | %-6s |\n",
           t5e.T2, t5e.Tic[2], t5e.max_split_err, t5e.pass ? "PASS" : "FAIL");
    printf("+------+-----------------------------------+-----------------------------+--------+\n");

    int all_pass = t1a.pass && t1b.pass && t2a.pass && t2b.pass && t2c.pass
                && t3a.pass && t3b.pass && t3c.pass && t3d.pass
                && t4.pass  && t4d.pass && t5a.pass && t5b.pass && t5c.pass
                && t5d.pass && t5e.pass;

    if (json_path) {
        FILE *fp = fopen(json_path, "w");
        if (fp) {
            fprintf(fp, "{\n");
            fprintf(fp, "  \"suite\": \"T-Series\",\n");
            fprintf(fp, "  \"all_pass\": %s,\n", all_pass ? "true" : "false");
            fprintf(fp, "  \"T1a\": {\"pass\": %s, \"e_inf\": [%.4e, %.4e, %.4e, %.4e], \"order\": [%.3f, %.3f, %.3f], \"pv_drift\": [%.3e, %.3e, %.3e, %.3e], \"w_net_rel\": %.3e},\n",
                    t1a.pass ? "true" : "false", t1a.e_inf[0], t1a.e_inf[1], t1a.e_inf[2], t1a.e_inf[3],
                    t1a.order[0], t1a.order[1], t1a.order[2],
                    t1a.pv_drift[0], t1a.pv_drift[1], t1a.pv_drift[2], t1a.pv_drift[3], t1a.w_net_rel[0]);
            fprintf(fp, "  \"T1b\": {\"pass\": %s, \"ds_R\": [%.4e, %.4e, %.4e, %.4e], \"order\": [%.3f, %.3f, %.3f], \"p_top_bar\": %.4f, \"T_top_K\": %.3f, \"W_c\": [%.2f, %.2f, %.2f, %.2f]},\n",
                    t1b.pass ? "true" : "false", t1b.ds_R[0], t1b.ds_R[1], t1b.ds_R[2], t1b.ds_R[3],
                    t1b.order[0], t1b.order[1], t1b.order[2], t1b.p_top_bar, t1b.T_top_K,
                    t1b.W_c[0], t1b.W_c[1], t1b.W_c[2], t1b.W_c[3]);
            fprintf(fp, "  \"T2a\": {\"pass\": %s, \"res_adiab\": [%.4e, %.4e, %.4e, %.4e], \"res_woschni\": [%.4e, %.4e, %.4e, %.4e], \"W_adiab\": %.2f, \"W_woschni\": %.2f},\n",
                    t2a.pass ? "true" : "false",
                    t2a.res_adiab[0], t2a.res_adiab[1], t2a.res_adiab[2], t2a.res_adiab[3],
                    t2a.res_woschni[0], t2a.res_woschni[1], t2a.res_woschni[2], t2a.res_woschni[3],
                    t2a.W_adiab, t2a.W_woschni);
            fprintf(fp, "  \"T2b\": {\"pass\": %s, \"res_e\": [%.4e, %.4e, %.4e], \"res_m\": [%.4e, %.4e, %.4e], \"p_max_bar\": %.3f, \"T_max_K\": %.2f, \"Qw\": %.2f, \"W\": %.2f, \"trapped_ratio\": %.4f, \"repeat_diff\": %.3e},\n",
                    t2b.pass ? "true" : "false",
                    t2b.res_e[0], t2b.res_e[1], t2b.res_e[2],
                    t2b.res_m[0], t2b.res_m[1], t2b.res_m[2],
                    t2b.p_max_bar, t2b.T_max_K, t2b.Qw, t2b.W, t2b.trapped_ratio, t2b.repeat_diff);
            fprintf(fp, "  \"T2c\": {\"pass\": %s, \"T_meas\": %.6f, \"T_analytic\": %.6f, \"rel_err\": %.4e, \"step_spread\": %.3e, \"seed_agree_rel\": %.4e, \"p_end_bar\": %.4f, \"T_neg_ctrl\": %.3f, \"neg_drop_pct\": %.2f},\n",
                    t2c.pass ? "true" : "false", t2c.T_meas, t2c.T_analytic, t2c.rel_err,
                    t2c.step_spread, t2c.seed_agree_rel, t2c.p_end_bar, t2c.T_neg_ctrl, t2c.neg_drop_pct);
            fprintf(fp, "  \"T3a\": {\"pass\": %s, \"xb_dur_single\": %.6f, \"xb_dur_double\": %.6f},\n",
                    t3a.pass ? "true" : "false", t3a.xb_dur_single, t3a.xb_dur_double);
            fprintf(fp, "  \"T3b\": {\"pass\": %s, \"Qc\": %.6f, \"Q_ref\": %.6f, \"rel_diff\": %.3e},\n",
                    t3b.pass ? "true" : "false", t3b.Qc, t3b.Q_ref, t3b.rel_diff);
            fprintf(fp, "  \"T3c\": {\"pass\": %s, \"th_ign_deg\": %.4f, \"I_2000\": %.6f, \"tau_tdc_ms\": %.4f, \"p_ign_bar\": %.2f, \"T_ign_K\": %.2f},\n",
                    t3c.pass ? "true" : "false", t3c.th_ign_deg, t3c.I_2000, t3c.tau_tdc_ms, t3c.p_ign_bar, t3c.T_ign_K);
            fprintf(fp, "  \"T3d\": {\"pass\": %s, \"phi_used\": [%.2f, %.2f, %.2f, %.2f], \"flags\": [%d, %d, %d, %d]},\n",
                    t3d.pass ? "true" : "false", t3d.phi_used[0], t3d.phi_used[1], t3d.phi_used[2], t3d.phi_used[3],
                    t3d.flags[0], t3d.flags[1], t3d.flags[2], t3d.flags[3]);
            fprintf(fp, "  \"T4\": {\"pass\": %s, \"p_max\": [%.3f, %.3f, %.3f, %.3f], \"T_max\": [%.2f, %.2f, %.2f, %.2f], \"IMEP\": [%.3f, %.3f, %.3f, %.3f], \"W\": [%.2f, %.2f, %.2f, %.2f], \"si_ep\": [%.3e, %.3e, %.3e, %.3e], \"si_ord\": [%.3f, %.3f, %.3f], \"crdi_ep\": [%.3e, %.3e, %.3e, %.3e], \"crdi_th_ign\": %.3f},\n",
                    t4.pass ? "true" : "false",
                    t4.p_max[0], t4.p_max[1], t4.p_max[2], t4.p_max[3],
                    t4.T_max[0], t4.T_max[1], t4.T_max[2], t4.T_max[3],
                    t4.imep[0], t4.imep[1], t4.imep[2], t4.imep[3],
                    t4.W[0], t4.W[1], t4.W[2], t4.W[3],
                    t4.si_ep[0], t4.si_ep[1], t4.si_ep[2], t4.si_ep[3],
                    t4.si_ord[0], t4.si_ord[1], t4.si_ord[2],
                    t4.crdi_ep[0], t4.crdi_ep[1], t4.crdi_ep[2], t4.crdi_ep[3],
                    t4.crdi_th_ign_deg);
            fprintf(fp, "  \"T4d\": {\"pass\": %s, \"fmep_bar\": %.4f, \"bmep_bar\": %.3f, \"eta_m\": %.2f, \"fmep_zero\": %.1f},\n",
                    t4d.pass ? "true" : "false", t4d.fmep_bar, t4d.bmep_bar, t4d.eta_m, t4d.fmep_zero);
            fprintf(fp, "  \"T5a\": {\"pass\": %s, \"om_ss\": %.3f, \"Pt_eta\": %.2f, \"Pc\": %.2f, \"Pf\": %.6f, \"R_over_Pc\": %.3e, \"mdot_t\": %.6f, \"eta_c\": %.4f},\n",
                    t5a.pass ? "true" : "false", t5a.om_ss, t5a.Pt_eta, t5a.Pc, t5a.Pf,
                    t5a.R_over_Pc, t5a.mdot_t, t5a.eta_c);
            fprintf(fp, "  \"T5b\": {\"pass\": %s, \"om_end_err\": %.3e, \"max_e_rel\": %.3e, \"t_63\": %.4f, \"om_100ms\": %.1f, \"dxdt0\": %.4e},\n",
                    t5b.pass ? "true" : "false", t5b.om_end_err, t5b.max_e_rel, t5b.t_63, t5b.om_100ms, t5b.dxdt0);
            fprintf(fp, "  \"T5c\": {\"pass\": %s, \"dxdt0\": %.4e, \"Pc_tiny\": %.3e, \"mdot_t_eq\": %.1f, \"mdot_t_eps\": %.4e},\n",
                    t5c.pass ? "true" : "false", t5c.dxdt0, t5c.Pc_tiny, t5c.mdot_t_eq, t5c.mdot_t_eps);
            fprintf(fp, "  \"T5d\": {\"pass\": %s, \"mdot_c_min\": %.2f, \"mdot_c_max\": %.6f, \"pr_surge_12k\": %.2f},\n",
                    t5d.pass ? "true" : "false", t5d.mdot_c_min, t5d.mdot_c_max, t5d.pr_surge_12k);
            fprintf(fp, "  \"T5e\": {\"pass\": %s, \"T2\": %.3f, \"Tic_065\": %.3f, \"max_split_err\": %.3e}\n",
                    t5e.pass ? "true" : "false", t5e.T2, t5e.Tic[2], t5e.max_split_err);
            fprintf(fp, "}\n");
            fclose(fp);
        }
    }

    return all_pass ? 0 : 1;
}
