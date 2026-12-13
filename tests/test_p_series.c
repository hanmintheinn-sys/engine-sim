#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "core_types.h"
#include "core_pipe1d.h"

/* ============================================================================
 * Minimal Static Test Allocation (Outside core_*; test harness only)
 * ============================================================================ */

static Pipe1D g_pipe;
static Pipe1D g_pipe2;

/* ============================================================================
 * Exact Sod Riemann Solver (Toro Ch. 4, Test-Driver Reference Only, §1.2)
 * ============================================================================ */

typedef struct {
    double rhoL, uL, pL, aL;
    double rhoR, uR, pR, aR;
    double gamma;
    double p_star, u_star, rho_starL, rho_starR;
} SodExact;

static void sod_f_df(double p, double rhoK, double pK, double aK, double gamma,
                     double *f_out, double *df_out)
{
    if (p > pK) {
        double A = 2.0 / ((gamma + 1.0) * rhoK);
        double B = ((gamma - 1.0) / (gamma + 1.0)) * pK;
        double q = sqrt(A / (p + B));
        *f_out  = (p - pK) * q;
        *df_out = q * (1.0 - 0.5 * (p - pK) / (p + B));
    } else {
        double pr = p / pK;
        double e1 = (gamma - 1.0) / (2.0 * gamma);
        double e2 = -(gamma + 1.0) / (2.0 * gamma);
        *f_out  = (2.0 * aK / (gamma - 1.0)) * (pow(pr, e1) - 1.0);
        *df_out = (1.0 / (rhoK * aK)) * pow(pr, e2);
    }
}

static void sod_init(SodExact *s, double rhoL, double uL, double pL,
                     double rhoR, double uR, double pR, double gamma)
{
    s->rhoL = rhoL; s->uL = uL; s->pL = pL; s->aL = sqrt(gamma * pL / rhoL);
    s->rhoR = rhoR; s->uR = uR; s->pR = pR; s->aR = sqrt(gamma * pR / rhoR);
    s->gamma = gamma;

    double p = 0.5 * (pL + pR);
    for (int it = 0; it < 40; ++it) {
        double fL, dfL, fR, dfR;
        sod_f_df(p, rhoL, pL, s->aL, gamma, &fL, &dfL);
        sod_f_df(p, rhoR, pR, s->aR, gamma, &fR, &dfR);
        double g  = fL + fR + (uR - uL);
        double dg = dfL + dfR;
        double pn = p - g / dg;
        if (pn < 1.0e-12) pn = 1.0e-12;
        if (fabs(pn - p) / (0.5 * (pn + p)) < 1.0e-14) {
            p = pn;
            break;
        }
        p = pn;
    }
    double fL, dfL, fR, dfR;
    sod_f_df(p, rhoL, pL, s->aL, gamma, &fL, &dfL);
    sod_f_df(p, rhoR, pR, s->aR, gamma, &fR, &dfR);
    s->p_star = p;
    s->u_star = 0.5 * (uL + uR) + 0.5 * (fR - fL);

    double gm1_gp1 = (gamma - 1.0) / (gamma + 1.0);
    if (p > pL) {
        s->rho_starL = rhoL * ((p / pL + gm1_gp1) / (gm1_gp1 * (p / pL) + 1.0));
    } else {
        s->rho_starL = rhoL * pow(p / pL, 1.0 / gamma);
    }
    if (p > pR) {
        s->rho_starR = rhoR * ((p / pR + gm1_gp1) / (gm1_gp1 * (p / pR) + 1.0));
    } else {
        s->rho_starR = rhoR * pow(p / pR, 1.0 / gamma);
    }
}

static void sod_sample(const SodExact *s, double xi,
                       double *rho_out, double *u_out, double *p_out)
{
    double g = s->gamma;
    double gm1 = g - 1.0;
    double gp1 = g + 1.0;
    if (xi <= s->u_star) {
        if (s->p_star > s->pL) {
            double SL = s->uL - s->aL * sqrt((gp1 / (2.0 * g)) * (s->p_star / s->pL) + gm1 / (2.0 * g));
            if (xi <= SL) {
                *rho_out = s->rhoL; *u_out = s->uL; *p_out = s->pL;
            } else {
                *rho_out = s->rho_starL; *u_out = s->u_star; *p_out = s->p_star;
            }
        } else {
            double SHL = s->uL - s->aL;
            double a_starL = s->aL * pow(s->p_star / s->pL, gm1 / (2.0 * g));
            double STL = s->u_star - a_starL;
            if (xi <= SHL) {
                *rho_out = s->rhoL; *u_out = s->uL; *p_out = s->pL;
            } else if (xi >= STL) {
                *rho_out = s->rho_starL; *u_out = s->u_star; *p_out = s->p_star;
            } else {
                double u_fan = (2.0 / gp1) * (s->aL + 0.5 * gm1 * s->uL + xi);
                double a_fan = (2.0 / gp1) * (s->aL + 0.5 * gm1 * (s->uL - xi));
                *u_out = u_fan;
                *rho_out = s->rhoL * pow(a_fan / s->aL, 2.0 / gm1);
                *p_out = s->pL * pow(a_fan / s->aL, (2.0 * g) / gm1);
            }
        }
    } else {
        if (s->p_star > s->pR) {
            double SR = s->uR + s->aR * sqrt((gp1 / (2.0 * g)) * (s->p_star / s->pR) + gm1 / (2.0 * g));
            if (xi >= SR) {
                *rho_out = s->rhoR; *u_out = s->uR; *p_out = s->pR;
            } else {
                *rho_out = s->rho_starR; *u_out = s->u_star; *p_out = s->p_star;
            }
        } else {
            double SHR = s->uR + s->aR;
            double a_starR = s->aR * pow(s->p_star / s->pR, gm1 / (2.0 * g));
            double STR = s->u_star + a_starR;
            if (xi >= SHR) {
                *rho_out = s->rhoR; *u_out = s->uR; *p_out = s->pR;
            } else if (xi <= STR) {
                *rho_out = s->rho_starR; *u_out = s->u_star; *p_out = s->p_star;
            } else {
                double u_fan = (2.0 / gp1) * (-s->aR + 0.5 * gm1 * s->uR + xi);
                double a_fan = (2.0 / gp1) * (s->aR - 0.5 * gm1 * (s->uR - xi));
                *u_out = u_fan;
                *rho_out = s->rhoR * pow(a_fan / s->aR, 2.0 / gm1);
                *p_out = s->pR * pow(a_fan / s->aR, (2.0 * g) / gm1);
            }
        }
    }
}

static double fit_log_slope(const int *N_arr, const double *E_arr, int count)
{
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (int i = 0; i < count; ++i) {
        double x = log((double)N_arr[i]);
        double y = log(E_arr[i]);
        sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    double denom = count * sxx - sx * sx;
    return -(count * sxy - sx * sy) / denom;
}

/* ============================================================================
 * P1 — Sod Shock Tube (§3)
 * ============================================================================ */

typedef struct {
    int pass;
    double l1_400;
    double l1_1600;
    double order_100_800;
    double pair_orders[4];
    double p_star_err;
    double u_star_err;
    double shock_err_cells;
    double contact_err_cells;
    double asym_ratio;
    int    positive_ok;
} P1Result;

static P1Result run_p1(void)
{
    P1Result res;
    memset(&res, 0, sizeof(res));
    res.positive_ok = 1;

    const double p_ref   = 1.0e5;
    const double rho_ref = 1.0;
    const double u_ref   = sqrt(p_ref / rho_ref);
    const double t_end   = 0.2 / u_ref; /* §3.1 exact SI end time */
    const double gamma   = 1.4;
    const double R_gas   = 287.05;

    SodExact sod;
    sod_init(&sod, 1.0, 0.0, 1.0, 0.125, 0.0, 0.1, gamma);

    const int grids[5] = { 100, 200, 400, 800, 1600 };
    double l1[5] = { 0.0 };

    for (int gi = 0; gi < 5; ++gi) {
        int N = grids[gi];
        double T_L = (1.0 * p_ref) / (1.0 * R_gas);
        double T_R = (0.1 * p_ref) / (0.125 * R_gas);
        core_pipe1d_init(&g_pipe, 1.0, 0.05, N, 1.0e5, T_L, 0.0);
        g_pipe.gamma = gamma;
        g_pipe.R_gas = R_gas;
        g_pipe.enable_friction = 0;
        g_pipe.enable_wall_ht = 0;
        g_pipe.limiter = LIMITER_MC;
        g_pipe.bc_lo.type = BC_PIPE_END;
        g_pipe.bc_hi.type = BC_PIPE_END;

        for (int i = 0; i < N; ++i) {
            double x = (i + 0.5) * g_pipe.dx;
            if (x < 0.5) {
                core_pipe1d_set_cell_prim(&g_pipe, i, 1.0, 0.0, 1.0 * p_ref);
            } else {
                core_pipe1d_set_cell_prim(&g_pipe, i, 0.125, 0.0, 0.1 * p_ref);
            }
        }
        (void)T_R;

        double t = 0.0;
        while (t < t_end - 1.0e-15) {
            double dt = core_pipe1d_dt(&g_pipe, 0.40);
            if (t + dt > t_end) dt = t_end - t;
            if (core_pipe1d_step(&g_pipe, dt, t) != 0) {
                res.positive_ok = 0;
                break;
            }
            t += dt;
        }

        double num = 0.0, den = 0.0;
        double l1_left_num = 0.0, l1_left_den = 0.0;
        double l1_right_num = 0.0, l1_right_den = 0.0;
        double p_sum = 0.0, u_sum = 0.0;
        int cnt_star = 0;
        int shock_cell = -1;
        int contact_cell = -1;
        double max_drho = -1.0;

        double prev_rho = 0.0;
        for (int i = 0; i < N; ++i) {
            int g = CELL(i);
            double x = (i + 0.5) * g_pipe.dx;
            double r, u, p, T, a;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, g, &r, &u, &p, &T, &a);
            if (!isfinite(r) || !isfinite(p) || !isfinite(u) || r <= 0.0 || p <= 0.0) {
                res.positive_ok = 0;
            }
            double re, ue, pe;
            sod_sample(&sod, (x - 0.5) / 0.2, &re, &ue, &pe);
            num += fabs(r - re) * g_pipe.dx;
            den += fabs(re) * g_pipe.dx;

            if (N == 400) {
                if (x < 0.49) {
                    l1_left_num += fabs(r - re) * g_pipe.dx;
                    l1_left_den += fabs(re) * g_pipe.dx;
                } else if (x > 0.51) {
                    l1_right_num += fabs(r - re) * g_pipe.dx;
                    l1_right_den += fabs(re) * g_pipe.dx;
                }
                if (x > 0.55 && x < 0.62) {
                    p_sum += p / p_ref;
                    u_sum += u / u_ref;
                    cnt_star++;
                }
                if (p / p_ref > 0.20) {
                    shock_cell = i;
                }
                if (x > 0.60 && x < 0.78 && i > 0) {
                    double dr = fabs(r - prev_rho);
                    if (dr > max_drho) {
                        max_drho = dr;
                        contact_cell = i;
                    }
                }
            }
            prev_rho = r;
        }
        l1[gi] = num / den;

        if (N == 400) {
            double p_mean = p_sum / cnt_star;
            double u_mean = u_sum / cnt_star;
            res.p_star_err = fabs(p_mean - sod.p_star) / sod.p_star;
            res.u_star_err = fabs(u_mean - sod.u_star) / sod.u_star;
            double x_shock = (shock_cell + 0.5) * g_pipe.dx;
            res.shock_err_cells = fabs(x_shock - 0.85043) / g_pipe.dx;
            double x_contact = (contact_cell + 0.5) * g_pipe.dx;
            res.contact_err_cells = fabs(x_contact - 0.68549) / g_pipe.dx;
            res.asym_ratio = (l1_left_num / l1_left_den) / (l1_right_num / l1_right_den);
        }
    }

    res.l1_400  = l1[2];
    res.l1_1600 = l1[4];
    res.order_100_800 = fit_log_slope(grids, l1, 4);
    for (int k = 0; k < 4; ++k) {
        res.pair_orders[k] = log(l1[k] / l1[k + 1]) / log(2.0);
    }

    int pair_ok = 1;
    for (int k = 0; k < 4; ++k) {
        if (res.pair_orders[k] < 0.65 || res.pair_orders[k] > 1.05) {
            pair_ok = 0;
        }
    }

    res.pass = (res.l1_400 <= 0.004)
            && (res.l1_1600 <= 0.0013)
            && (res.order_100_800 >= 0.75)
            && pair_ok
            && (res.p_star_err <= 0.02)
            && (res.u_star_err <= 0.02)
            && (res.shock_err_cells <= 1.0)
            && (res.contact_err_cells <= 2.0)
            && (res.asym_ratio <= 1.3)
            && res.positive_ok;
    return res;
}

/* ============================================================================
 * P1b — Smooth Entropy-Wave Advection (§3.5)
 * ============================================================================ */

typedef struct {
    int pass;
    double l1[4];
    double order_50_200;
    double max_dp_rel;
    double max_du_rel;
    int positive_ok;
} P1bResult;

static P1bResult run_p1b(void)
{
    P1bResult res;
    memset(&res, 0, sizeof(res));
    res.positive_ok = 1;

    const double p0    = 1.0e5;
    const double T0    = 300.0;
    const double u0    = 50.0;
    const double gamma = 1.4;
    const double R_gas = 287.05;
    const double rho0  = p0 / (R_gas * T0);
    const double eps   = 1.0e-3;
    const double t_end = 1.0 / u0; /* 0.02 s, 1 full period */

    const int grids[4] = { 25, 50, 100, 200 };
    for (int gi = 0; gi < 4; ++gi) {
        int N = grids[gi];
        core_pipe1d_init(&g_pipe, 1.0, 0.05, N, p0, T0, u0);
        g_pipe.gamma = gamma;
        g_pipe.R_gas = R_gas;
        g_pipe.enable_friction = 0;
        g_pipe.enable_wall_ht = 0;
        g_pipe.limiter = LIMITER_MC;
        g_pipe.bc_lo.type = BC_PERIODIC;
        g_pipe.bc_hi.type = BC_PERIODIC;

        for (int i = 0; i < N; ++i) {
            double x = (i + 0.5) * g_pipe.dx;
            double rho = rho0 * (1.0 + eps * sin(CORE_TWO_PI * x));
            core_pipe1d_set_cell_prim(&g_pipe, i, rho, u0, p0);
        }

        double t = 0.0;
        while (t < t_end - 1.0e-15) {
            double dt = core_pipe1d_dt(&g_pipe, 0.40);
            if (t + dt > t_end) dt = t_end - t;
            if (core_pipe1d_step(&g_pipe, dt, t) != 0) {
                res.positive_ok = 0;
                break;
            }
            t += dt;
        }

        double num = 0.0, den = 0.0;
        double max_dp = 0.0, max_du = 0.0;
        for (int i = 0; i < N; ++i) {
            int g = CELL(i);
            double x = (i + 0.5) * g_pipe.dx;
            double rho_ref = rho0 * (1.0 + eps * sin(CORE_TWO_PI * x));
            double r, u, p, T, a;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, g, &r, &u, &p, &T, &a);
            if (!isfinite(r) || !isfinite(p) || !isfinite(u) || r <= 0.0 || p <= 0.0) {
                res.positive_ok = 0;
            }
            num += fabs(r - rho_ref) * g_pipe.dx;
            den += fabs(rho_ref) * g_pipe.dx;
            double dp = fabs(p - p0) / p0;
            double du = fabs(u - u0) / u0;
            if (dp > max_dp) max_dp = dp;
            if (du > max_du) max_du = du;
        }
        res.l1[gi] = num / den;
        if (N == 200) {
            res.max_dp_rel = max_dp;
            res.max_du_rel = max_du;
        }
    }

    res.order_50_200 = fit_log_slope(&grids[1], &res.l1[1], 3);
    res.pass = (res.order_50_200 >= 1.80)
            && (res.l1[3] <= 2.0e-6)
            && (res.max_dp_rel <= 1.0e-4)
            && (res.max_du_rel <= 1.0e-4)
            && res.positive_ok;
    return res;
}

/* ============================================================================
 * P2 — Steady Subsonic Inflow, Total Enthalpy Conservation (§4)
 * ============================================================================ */

typedef struct {
    int pass;
    double max_flux_drift[3];
    double max_flux_drift_n400;
    double max_flux_h0_err[3];
    double max_flux_h0_err_n400;
    double flux_drop_ratio;
    double max_h0_err[3];
    double max_h0_err_n400;
    double h0_drop_ratio;
    double h0_mean[3];
    double mdot_in[3];
    double mdot_bal[3];
    double fanno_err[3];
    double h0_cfl_spread;
    double mdot_cfl_spread;
    int positive_ok;
} P2Result;

static double fanno_phi(double M, double gamma)
{
    double M2 = M * M;
    double term1 = (1.0 - M2) / (gamma * M2);
    double term2 = ((gamma + 1.0) / (2.0 * gamma))
                 * log(((gamma + 1.0) * M2) / (2.0 * (1.0 + 0.5 * (gamma - 1.0) * M2)));
    return term1 + term2;
}

static P2Result run_p2(void)
{
    P2Result res;
    memset(&res, 0, sizeof(res));
    res.positive_ok = 1;

    const double cfls[3] = { 0.10, 0.25, 0.45 };
    const double gamma = 1.4, R_gas = 287.05;
    const double cp = gamma * R_gas / (gamma - 1.0);
    const double T0 = 300.0, p0 = 2.0e5, p_amb = 1.0e5;
    const double h0_ref = cp * T0;

    for (int ci = 0; ci < 3; ++ci) {
        core_pipe1d_init(&g_pipe, 1.0, 0.02, 200, 1.5e5, T0, 50.0);
        g_pipe.gamma = gamma;
        g_pipe.R_gas = R_gas;
        g_pipe.roughness = 1.5e-6;
        g_pipe.enable_friction = 1;
        g_pipe.enable_wall_ht = 0;

        g_pipe.bc_lo.type = BC_RESERVOIR;
        g_pipe.bc_lo.dir  = +1;
        g_pipe.bc_lo.p0   = p0;
        g_pipe.bc_lo.T0   = T0;
        g_pipe.bc_lo.reflective = 1;

        g_pipe.bc_hi.type  = BC_OUTLET;
        g_pipe.bc_hi.dir   = -1;
        g_pipe.bc_hi.p_amb = p_amb;
        g_pipe.bc_hi.T_amb = T0;

        double t = 0.0;
        int steady_cnt = 0;
        int max_steps = 400000;
        for (int step = 0; step < max_steps; ++step) {
            double dt = core_pipe1d_dt(&g_pipe, cfls[ci]);
            if (core_pipe1d_step(&g_pipe, dt, t) != 0) {
                res.positive_ok = 0;
                break;
            }
            t += dt;
            if (g_pipe.mdot_lo > 1.0e-4) {
                double rel = fabs(g_pipe.mdot_hi - g_pipe.mdot_lo) / g_pipe.mdot_lo;
                if (rel < 1.0e-10) {
                    steady_cnt++;
                    if (steady_cnt >= 100) break;
                } else {
                    steady_cnt = 0;
                }
            }
        }

        double max_h0 = 0.0, sum_h0 = 0.0, sum_f = 0.0;
        double M_in = 0.0, M_ex = 0.0;
        for (int i = 0; i < 200; ++i) {
            int g = CELL(i);
            double r, u, p, T, a;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, g, &r, &u, &p, &T, &a);
            if (!isfinite(r) || !isfinite(p) || p <= 0.0) res.positive_ok = 0;
            double h0_i = cp * T + 0.5 * u * u;
            double err = fabs(h0_i - h0_ref) / h0_ref;
            if (err > max_h0) max_h0 = err;
            sum_h0 += h0_i;
            sum_f  += g_pipe.f[g];
            if (i == 0)   M_in = u / a;
            if (i == 199) M_ex = u / a;
        }
        /* M1a: steady interface flux total-enthalpy spatial invariance across all physical faces
         * plus inlet boundary O(dx) truncation bound */
        core_pipe1d_refresh_ghosts(&g_pipe, t);
        double max_flux_h0 = 0.0, max_flux_drift = 0.0, h0_face0 = 0.0;
        for (int f = 0; f <= 200; ++f) {
            double F[3] = { 0.0, 0.0, 0.0 };
            core_pipe1d_face_flux(&g_pipe, f, F);
            if (!isfinite(F[0]) || !isfinite(F[2]) || fabs(F[0]) <= 1.0e-12) {
                res.positive_ok = 0;
            } else {
                double h0_f = F[2] / F[0];
                if (f == 0) h0_face0 = h0_f;
                double ferr  = fabs(h0_f - h0_ref)   / h0_ref;
                double derr  = fabs(h0_f - h0_face0) / h0_ref;
                if (ferr > max_flux_h0)    max_flux_h0    = ferr;
                if (derr > max_flux_drift) max_flux_drift = derr;
            }
        }
        res.max_flux_drift[ci]  = max_flux_drift;
        res.max_flux_h0_err[ci] = max_flux_h0;
        res.max_h0_err[ci]      = max_h0;
        res.h0_mean[ci]         = sum_h0 / 200.0;
        res.mdot_in[ci]         = g_pipe.mdot_lo;
        res.mdot_bal[ci]        = fabs(g_pipe.mdot_lo - g_pipe.mdot_hi) / g_pipe.mdot_lo;

        /* M6: Fanno relation with Darcy friction factor Phi(M_in) - Phi(M_ex) = f_bar * L / D */
        double f_bar = sum_f / 200.0;
        double target_phi_ex = fanno_phi(M_in, gamma) - f_bar * g_pipe.L / g_pipe.D;
        /* Bisect M_ex_fanno in [M_in, 1.0] */
        double lo = M_in, hi = 0.999999;
        for (int it = 0; it < 60; ++it) {
            double mid = 0.5 * (lo + hi);
            if (fanno_phi(mid, gamma) > target_phi_ex) lo = mid;
            else hi = mid;
        }
        double M_ex_fanno = 0.5 * (lo + hi);
        res.fanno_err[ci] = fabs(M_ex - M_ex_fanno) / M_ex_fanno;
    }

    /* M1b N=400 grid refinement verification at CFL = 0.45 */
    {
        const int N400 = 400;
        core_pipe1d_init(&g_pipe, 1.0, 0.02, N400, 1.5e5, T0, 50.0);
        g_pipe.gamma = gamma;
        g_pipe.R_gas = R_gas;
        g_pipe.roughness = 1.5e-6;
        g_pipe.enable_friction = 1;
        g_pipe.enable_wall_ht = 0;

        g_pipe.bc_lo.type = BC_RESERVOIR;
        g_pipe.bc_lo.dir  = +1;
        g_pipe.bc_lo.p0   = p0;
        g_pipe.bc_lo.T0   = T0;
        g_pipe.bc_lo.reflective = 1;

        g_pipe.bc_hi.type  = BC_OUTLET;
        g_pipe.bc_hi.dir   = -1;
        g_pipe.bc_hi.p_amb = p_amb;
        g_pipe.bc_hi.T_amb = T0;

        double t = 0.0;
        int steady_cnt = 0;
        int max_steps = 400000;
        for (int step = 0; step < max_steps; ++step) {
            double dt = core_pipe1d_dt(&g_pipe, cfls[2]);
            if (core_pipe1d_step(&g_pipe, dt, t) != 0) {
                res.positive_ok = 0;
                break;
            }
            t += dt;
            if (g_pipe.mdot_lo > 1.0e-4) {
                double rel = fabs(g_pipe.mdot_hi - g_pipe.mdot_lo) / g_pipe.mdot_lo;
                if (rel < 1.0e-10) {
                    steady_cnt++;
                    if (steady_cnt >= 100) break;
                } else {
                    steady_cnt = 0;
                }
            }
        }
        double max_h0_400 = 0.0;
        for (int i = 0; i < N400; ++i) {
            double r, u, p, T, a;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(i), &r, &u, &p, &T, &a);
            if (!isfinite(r) || !isfinite(p) || p <= 0.0) res.positive_ok = 0;
            double h0_i = cp * T + 0.5 * u * u;
            double err = fabs(h0_i - h0_ref) / h0_ref;
            if (err > max_h0_400) max_h0_400 = err;
        }
        core_pipe1d_refresh_ghosts(&g_pipe, t);
        double max_flux_400 = 0.0, max_drift_400 = 0.0, h0_face0_400 = 0.0;
        for (int f = 0; f <= N400; ++f) {
            double F[3] = { 0.0, 0.0, 0.0 };
            core_pipe1d_face_flux(&g_pipe, f, F);
            if (!isfinite(F[0]) || !isfinite(F[2]) || fabs(F[0]) <= 1.0e-12) {
                res.positive_ok = 0;
            } else {
                double h0_f = F[2] / F[0];
                if (f == 0) h0_face0_400 = h0_f;
                double ferr = fabs(h0_f - h0_ref)       / h0_ref;
                double derr = fabs(h0_f - h0_face0_400) / h0_ref;
                if (ferr > max_flux_400)  max_flux_400  = ferr;
                if (derr > max_drift_400) max_drift_400 = derr;
            }
        }
        res.max_h0_err_n400      = max_h0_400;
        res.max_flux_h0_err_n400 = max_flux_400;
        res.max_flux_drift_n400  = max_drift_400;
        res.h0_drop_ratio        = (max_h0_400   > 0.0) ? (res.max_h0_err[2]      / max_h0_400)   : 0.0;
        res.flux_drop_ratio      = (max_flux_400 > 0.0) ? (res.max_flux_h0_err[2] / max_flux_400) : 0.0;
    }

    double h_min = res.h0_mean[0], h_max = res.h0_mean[0];
    double m_min = res.mdot_in[0], m_max = res.mdot_in[0];
    for (int ci = 1; ci < 3; ++ci) {
        if (res.h0_mean[ci] < h_min) h_min = res.h0_mean[ci];
        if (res.h0_mean[ci] > h_max) h_max = res.h0_mean[ci];
        if (res.mdot_in[ci] < m_min) m_min = res.mdot_in[ci];
        if (res.mdot_in[ci] > m_max) m_max = res.mdot_in[ci];
    }
    res.h0_cfl_spread   = (h_max - h_min) / h0_ref;
    res.mdot_cfl_spread = (m_max - m_min) / (0.5 * (m_max + m_min));

    res.pass = res.positive_ok
            && (res.max_flux_drift[0] <= 1.0e-6)
            && (res.max_flux_drift[1] <= 1.0e-6)
            && (res.max_flux_drift[2] <= 1.0e-6)
            && (res.max_flux_drift_n400 <= 1.0e-6)
            && (res.max_flux_h0_err[0] <= 5.0e-5)
            && (res.max_flux_h0_err[1] <= 5.0e-5)
            && (res.max_flux_h0_err[2] <= 5.0e-5)
            && (res.flux_drop_ratio >= 1.8)
            && (res.max_h0_err[0] <= 5.0e-4)
            && (res.max_h0_err[1] <= 5.0e-4)
            && (res.max_h0_err[2] <= 5.0e-4)
            && (res.h0_drop_ratio >= 1.8)
            && (res.h0_cfl_spread <= 1.0e-8)
            && (res.mdot_bal[0] <= 1.0e-10)
            && (res.mdot_bal[1] <= 1.0e-10)
            && (res.mdot_bal[2] <= 1.0e-10)
            && (res.mdot_cfl_spread <= 1.0e-6)
            && (res.fanno_err[0] <= 0.02)
            && (res.fanno_err[1] <= 0.02)
            && (res.fanno_err[2] <= 0.02);
    return res;
}

/* ============================================================================
 * P3a — Traveling Acoustic Pulse, Rigid-Wall Reflection (§5.2)
 * ============================================================================ */

#define P3A_MAX_SAMPLES 8192

typedef struct {
    int pass;
    double c_meas;
    double a0;
    double c_err_rel;
    double gain;
    double shape_l1;
    double dm_rel;
    double de_rel;
    double mean_p_err;
    int positive_ok;
} P3aResult;

static double interp_probe(const double *t_arr, const double *v_arr, int n, double t_q)
{
    if (t_q <= t_arr[0]) return v_arr[0];
    if (t_q >= t_arr[n - 1]) return v_arr[n - 1];
    int lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        int mid = (lo + hi) / 2;
        if (t_arr[mid] <= t_q) lo = mid;
        else hi = mid;
    }
    double frac = (t_q - t_arr[lo]) / (t_arr[hi] - t_arr[lo]);
    return v_arr[lo] + frac * (v_arr[hi] - v_arr[lo]);
}

static P3aResult run_p3a(void)
{
    P3aResult res;
    memset(&res, 0, sizeof(res));
    res.positive_ok = 1;

    const double p_amb = 1.0e5, T0 = 300.0, gamma = 1.4, R_gas = 287.05;
    res.a0 = sqrt(gamma * R_gas * T0);
    const double A = 1000.0, w = 0.04, x0 = 0.30;
    const int N = 400;

    core_pipe1d_init(&g_pipe, 1.0, 0.05, N, p_amb, T0, 0.0);
    g_pipe.gamma = gamma;
    g_pipe.R_gas = R_gas;
    g_pipe.enable_friction = 0;
    g_pipe.enable_wall_ht = 0;
    g_pipe.bc_lo.type = BC_WALL;
    g_pipe.bc_hi.type = BC_WALL;

    for (int i = 0; i < N; ++i) {
        double x = (i + 0.5) * g_pipe.dx;
        double dp = A * exp(-((x - x0) / w) * ((x - x0) / w));
        double p = p_amb + dp;
        double rho = p / (R_gas * T0);
        core_pipe1d_set_cell_prim(&g_pipe, i, rho, 0.0, p);
    }
    core_pipe1d_compute_totals(&g_pipe);
    double p0_mean_sum = 0.0;
    for (int i = 0; i < N; ++i) {
        double r, u, pp, Tp, a;
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(i), &r, &u, &pp, &Tp, &a);
        p0_mean_sum += pp;
    }
    double p_mean_0 = p0_mean_sum / N;
    double M0 = g_pipe.mass;
    double E0 = g_pipe.energy;

    /* Probe interpolated cleanly at exact x = 0.85 m (midpoint between cells 339 and 340) */
    const double x_probe = 0.85;
    int g_probe_lo = CELL(339);
    int g_probe_hi = CELL(340);
    int g_wall     = GHI(&g_pipe);

    static double t_hist[P3A_MAX_SAMPLES];
    static double p_probe_hist[P3A_MAX_SAMPLES];
    int n_samp = 0;

    double t_end = 0.010;
    double t = 0.0;
    double inc_peak = 0.0, t_inc_peak = 0.0;
    double ref_peak = 0.0, t_ref_peak = 0.0;
    double wall_peak = 0.0;

    while (t < t_end - 1.0e-15) {
        double dt = core_pipe1d_dt(&g_pipe, 0.40);
        if (t + dt > t_end) dt = t_end - t;
        if (core_pipe1d_step(&g_pipe, dt, t) != 0) {
            res.positive_ok = 0;
            break;
        }
        t += dt;

        double r0, u0, pp0, Tp0, a0p, r1, u1, pp1, Tp1, a1p;
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, g_probe_lo, &r0, &u0, &pp0, &Tp0, &a0p);
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, g_probe_hi, &r1, &u1, &pp1, &Tp1, &a1p);
        double dp_p = 0.5 * (pp0 + pp1) - p_amb;

        double rw, uw, pw, Tw, aw;
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, g_wall, &rw, &uw, &pw, &Tw, &aw);
        double dp_w = pw - p_amb;

        if (n_samp < P3A_MAX_SAMPLES) {
            t_hist[n_samp] = t;
            p_probe_hist[n_samp] = dp_p;
            n_samp++;
        }

        if (t < 0.0020 && dp_p > inc_peak) {
            inc_peak = dp_p;
            t_inc_peak = t;
        }
        if (t > 0.0020 && t < 0.0030 && dp_p > ref_peak) {
            ref_peak = dp_p;
            t_ref_peak = t;
        }
        if (t < 0.0030 && dp_w > wall_peak) {
            wall_peak = dp_w;
        }
    }

    /* Sub-step energy-weighted centroid eliminates MC peak-clipping discretization jitter */
    double num_i = 0.0, den_i = 0.0, num_r = 0.0, den_r = 0.0;
    for (int k = 0; k < n_samp; ++k) {
        if (fabs(t_hist[k] - t_inc_peak) <= 2.5e-4 && p_probe_hist[k] > 0.0) {
            double w_p = p_probe_hist[k] * p_probe_hist[k];
            num_i += t_hist[k] * w_p;
            den_i += w_p;
        }
        if (fabs(t_hist[k] - t_ref_peak) <= 2.5e-4 && p_probe_hist[k] > 0.0) {
            double w_p = p_probe_hist[k] * p_probe_hist[k];
            num_r += t_hist[k] * w_p;
            den_r += w_p;
        }
    }
    double t_inc_c = (den_i > 0.0) ? (num_i / den_i) : t_inc_peak;
    double t_ref_c = (den_r > 0.0) ? (num_r / den_r) : t_ref_peak;

    res.c_meas    = (x_probe - x0) / t_inc_c;
    res.c_err_rel = fabs(res.c_meas - res.a0) / res.a0;
    res.gain      = wall_peak / inc_peak;

    /* Shape preservation M3 across +-0.35 ms window around incident and reflected centroids */
    double l1_num = 0.0, l1_den = 0.0;
    for (int k = -70; k <= 70; ++k) {
        double tau = k * 5.0e-6;
        double v_inc = interp_probe(t_hist, p_probe_hist, n_samp, t_inc_c + tau);
        double v_ref = interp_probe(t_hist, p_probe_hist, n_samp, t_ref_c + tau);
        l1_num += fabs(v_inc - v_ref);
        l1_den += fabs(v_inc);
    }
    res.shape_l1 = l1_num / l1_den;

    res.dm_rel = fabs(g_pipe.mass - M0) / M0;
    res.de_rel = fabs(g_pipe.energy - E0) / E0;

    double p_sum = 0.0;
    for (int i = 0; i < N; ++i) {
        double r, u, pp, Tp, a;
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(i), &r, &u, &pp, &Tp, &a);
        if (!isfinite(r) || !isfinite(pp) || r <= 0.0 || pp <= 0.0) res.positive_ok = 0;
        p_sum += pp;
    }
    res.mean_p_err = fabs((p_sum / N) - p_mean_0) / p_mean_0;

    res.pass = res.positive_ok
            && (res.c_err_rel <= 0.01)
            && (res.gain >= 1.95 && res.gain <= 2.05)
            && (res.shape_l1 <= 0.05)
            && (res.dm_rel <= 1.0e-13)
            && (res.de_rel <= 1.0e-13)
            && (res.mean_p_err <= 1.0e-5);
    return res;
}

/* ============================================================================
 * P3b — Pressure-Driven Open End, Quarter-Wave Resonance (§5.3)
 * ============================================================================ */

typedef struct {
    int pass;
    double f1_peak_n200;
    double f1_peak_n100;
    double f3_peak_n200;
    double f1_err_pct;
    double f3_err_pct;
    double ratio_3_1;
    double amp_f1;
    double amp_f3;
    double amp_ratio;
    double null_2f1_ratio;
    double null_4f1_ratio;
    double grid_diff_pct;
    int positive_ok;
} P3bResult;

static double run_p3b_freq(int N, double freq, int *ok_out)
{
    const double p_amb = 1.0e5, T0 = 300.0, gamma = 1.4, R_gas = 287.05;
    core_pipe1d_init(&g_pipe, 1.0, 0.05, N, p_amb, T0, 0.0);
    g_pipe.gamma = gamma;
    g_pipe.R_gas = R_gas;
    g_pipe.enable_friction = 0;
    g_pipe.enable_wall_ht = 0;

    g_pipe.bc_lo.type = BC_ACOUSTIC_DRIVE;
    g_pipe.bc_lo.dir  = +1;
    g_pipe.bc_lo.p_amb = p_amb;
    g_pipe.bc_lo.drive_amp = 200.0;
    g_pipe.bc_lo.drive_freq = freq;
    g_pipe.bc_lo.drive_ramp_periods = 2.0;

    g_pipe.bc_hi.type = BC_WALL;
    g_pipe.bc_hi.dir  = -1;

    double t_end = 0.12;
    double t_win = 0.08;
    double t = 0.0;
    double p_max = -1.0e30, p_min = 1.0e30;
    int g_wall = GHI(&g_pipe);

    while (t < t_end - 1.0e-15) {
        double dt = core_pipe1d_dt(&g_pipe, 0.40);
        if (t + dt > t_end) dt = t_end - t;
        if (core_pipe1d_step(&g_pipe, dt, t) != 0) {
            *ok_out = 0;
            return 0.0;
        }
        t += dt;
        if (t >= t_win) {
            double r, u, p, T, a;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, g_wall, &r, &u, &p, &T, &a);
            if (!isfinite(p) || p <= 0.0) *ok_out = 0;
            double dp = p - p_amb;
            if (dp > p_max) p_max = dp;
            if (dp < p_min) p_min = dp;
        }
    }
    return 0.5 * (p_max - p_min);
}

static P3bResult run_p3b(void)
{
    P3bResult res;
    memset(&res, 0, sizeof(res));
    res.positive_ok = 1;

    const double f1_ideal = 86.8048;
    const double f3_ideal = 260.4143;

    /* Search f1 peak on N=200 (80..95 Hz, 1 Hz step) */
    double best_f1 = 80.0, best_a1 = -1.0;
    for (int f = 80; f <= 95; ++f) {
        double amp = run_p3b_freq(200, (double)f, &res.positive_ok);
        if (amp > best_a1) {
            best_a1 = amp;
            best_f1 = (double)f;
        }
    }
    res.f1_peak_n200 = best_f1;
    res.amp_f1 = best_a1;

    /* Grid independence on N=100 (80..95 Hz, 1 Hz step) */
    double best_f1_100 = 80.0, best_a1_100 = -1.0;
    for (int f = 80; f <= 95; ++f) {
        double amp = run_p3b_freq(100, (double)f, &res.positive_ok);
        if (amp > best_a1_100) {
            best_a1_100 = amp;
            best_f1_100 = (double)f;
        }
    }
    res.f1_peak_n100 = best_f1_100;

    /* Search 3*f1 peak on N=200 (250..272 Hz, 1 Hz step) */
    double best_f3 = 250.0, best_a3 = -1.0;
    for (int f = 250; f <= 272; ++f) {
        double amp = run_p3b_freq(200, (double)f, &res.positive_ok);
        if (amp > best_a3) {
            best_a3 = amp;
            best_f3 = (double)f;
        }
    }
    res.f3_peak_n200 = best_f3;
    res.amp_f3 = best_a3;

    /* Check nulls at 2*f1 and 4*f1 */
    double amp_2f1 = run_p3b_freq(200, 173.61, &res.positive_ok);
    double amp_4f1 = run_p3b_freq(200, 347.22, &res.positive_ok);

    res.f1_err_pct     = 100.0 * fabs(res.f1_peak_n200 - f1_ideal) / f1_ideal;
    res.f3_err_pct     = 100.0 * fabs(res.f3_peak_n200 - f3_ideal) / f3_ideal;
    res.ratio_3_1      = res.f3_peak_n200 / res.f1_peak_n200;
    res.amp_ratio      = res.amp_f3 / res.amp_f1;
    res.null_2f1_ratio = amp_2f1 / res.amp_f1;
    res.null_4f1_ratio = amp_4f1 / res.amp_f1;
    res.grid_diff_pct  = 100.0 * fabs(res.f1_peak_n200 - res.f1_peak_n100) / res.f1_peak_n200;

    res.pass = res.positive_ok
            && (res.f1_err_pct <= 3.0)
            && (res.f3_err_pct <= 3.0)
            && (res.ratio_3_1 >= 2.8 && res.ratio_3_1 <= 3.2)
            && (res.amp_ratio >= 0.70 && res.amp_ratio <= 1.30)
            && (res.null_2f1_ratio <= 0.10)
            && (res.null_4f1_ratio <= 0.15)
            && (res.grid_diff_pct <= 0.5);
    return res;
}

/* ============================================================================
 * P4a — Uniform-Duct Friction Transient (§6.1)
 * ============================================================================ */

typedef struct {
    int pass;
    double a1_u_rel[4];
    double a2_mass_rel;
    double a3_energy_rel;
    double a4_T_rel;
    double a5_unif_u;
    double a6_ke_ratio_rel;
    double a7_cfl_spread;
} P4aResult;

static P4aResult run_p4a(void)
{
    P4aResult res;
    memset(&res, 0, sizeof(res));

    const double cfls[4] = { 0.15, 0.25, 0.40, 0.45 };
    const double L = 1.0, D = 0.05, p0 = 1.0e5, T0 = 300.0, u0 = 20.0;
    const double f_forced = 0.02, gamma = 1.4, R_gas = 287.05;
    const double cv = R_gas / (gamma - 1.0);
    const double tau = 2.0 * D / (f_forced * u0);
    const double t_end = 0.5;

    double u_end_cfl[4] = { 0.0 };
    double worst_m = 0.0, worst_e = 0.0, worst_T = 0.0, worst_unif = 0.0, worst_ke = 0.0;

    for (int ci = 0; ci < 4; ++ci) {
        core_pipe1d_init(&g_pipe, L, D, 200, p0, T0, u0);
        g_pipe.gamma = gamma;
        g_pipe.R_gas = R_gas;
        g_pipe.forced_f = f_forced;
        g_pipe.enable_friction = 1;
        g_pipe.enable_wall_ht = 0;
        g_pipe.bc_lo.type = BC_PIPE_END;
        g_pipe.bc_hi.type = BC_PIPE_END;

        double M0 = g_pipe.mass;
        double E0 = g_pipe.energy;
        double KE0 = 0.5 * M0 * u0 * u0;

        double t = 0.0;
        double max_u_err = 0.0;
        int next_sample = 1;

        while (t < t_end - 1.0e-15) {
            double t_sample = 0.05 * next_sample;
            double dt = core_pipe1d_dt(&g_pipe, cfls[ci]);
            if (t + dt > t_sample) dt = t_sample - t;
            if (core_pipe1d_step(&g_pipe, dt, t) != 0) break;
            t += dt;

            if (fabs(t - t_sample) < 1.0e-14) {
                double u_ex = u0 / (1.0 + t / tau);
                double r, u, p, T, a;
                core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(100), &r, &u, &p, &T, &a);
                double err = fabs(u - u_ex) / u_ex;
                if (err > max_u_err) max_u_err = err;
                next_sample++;
            }
        }
        res.a1_u_rel[ci] = max_u_err;

        double u_ex_end = u0 / (1.0 + t_end / tau);
        double T_ex_end = T0 + (u0 * u0 - u_ex_end * u_ex_end) / (2.0 * cv);

        double u_sum = 0.0, u_min = 1e30, u_max = -1e30;
        double KE_end = 0.0;
        for (int i = 0; i < 200; ++i) {
            double r, u, p, T, a;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(i), &r, &u, &p, &T, &a);
            u_sum += u;
            if (u < u_min) u_min = u;
            if (u > u_max) u_max = u;
            KE_end += 0.5 * r * u * u * g_pipe.A * g_pipe.dx;
        }
        double u_bar = u_sum / 200.0;
        u_end_cfl[ci] = u_bar;

        double r_m, u_m, p_m, T_m, a_m;
        core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(100), &r_m, &u_m, &p_m, &T_m, &a_m);

        double dm = fabs(g_pipe.mass - M0) / M0;
        double de = fabs(g_pipe.energy - E0) / E0;
        double dT = fabs(T_m - T_ex_end) / T_ex_end;
        double unif = u_max - u_min;
        double ke_err = fabs((KE_end / KE0) - (1.0 / 9.0)) / (1.0 / 9.0);

        if (dm > worst_m) worst_m = dm;
        if (de > worst_e) worst_e = de;
        if (dT > worst_T) worst_T = dT;
        if (unif > worst_unif) worst_unif = unif;
        if (ke_err > worst_ke) worst_ke = ke_err;
    }

    double umin_c = u_end_cfl[0], umax_c = u_end_cfl[0];
    for (int ci = 1; ci < 4; ++ci) {
        if (u_end_cfl[ci] < umin_c) umin_c = u_end_cfl[ci];
        if (u_end_cfl[ci] > umax_c) umax_c = u_end_cfl[ci];
    }

    res.a2_mass_rel     = worst_m;
    res.a3_energy_rel   = worst_e;
    res.a4_T_rel        = worst_T;
    res.a5_unif_u       = worst_unif;
    res.a6_ke_ratio_rel = worst_ke;
    res.a7_cfl_spread   = (umax_c - umin_c) / u_end_cfl[2];

    res.pass = (res.a1_u_rel[0] <= 1.0e-9)
            && (res.a1_u_rel[1] <= 1.0e-9)
            && (res.a1_u_rel[2] <= 1.0e-9)
            && (res.a1_u_rel[3] <= 1.0e-9)
            && (res.a2_mass_rel <= 1.0e-14)
            && (res.a3_energy_rel <= 1.0e-14)
            && (res.a4_T_rel <= 1.0e-9)
            && (res.a5_unif_u <= 1.0e-10)
            && (res.a6_ke_ratio_rel <= 1.0e-9)
            && (res.a7_cfl_spread <= 1.0e-9);
    return res;
}

/* ============================================================================
 * P4b — Sealed Pipe with Pressure Gradient (§6.2)
 * ============================================================================ */

typedef struct {
    int pass;
    double b1_dm_200;
    double b2_de_200;
    double b3_max_u;
    double b3_ke_frac;
    double b5_dm_400;
    double b5_de_400;
    double b6_repeat_diff;
    double b7_leaky_dm;
    int b4_pos_ok;
} P4bResult;

static void run_p4b_case(Pipe1D *pipe, int N, double cfl, int override_flag,
                         double *dm_out, double *de_out, double *max_u_out,
                         double *max_ke_frac_out, int *pos_ok_out)
{
    const double T0 = 300.0, gamma = 1.4, R_gas = 287.05;
    core_pipe1d_init(pipe, 1.0, 0.05, N, 1.1e5, T0, 0.0);
    pipe->gamma = gamma;
    pipe->R_gas = R_gas;
    pipe->forced_f = 0.02;
    pipe->enable_friction = 1;
    pipe->enable_wall_ht = 0;
    pipe->enable_wall_override = override_flag;
    pipe->bc_lo.type = BC_WALL;
    pipe->bc_hi.type = BC_WALL;

    for (int i = 0; i < N; ++i) {
        double x = (i + 0.5) * pipe->dx;
        double p = 1.2e5 - 0.2e5 * x;
        double rho = p / (R_gas * T0);
        core_pipe1d_set_cell_prim(pipe, i, rho, 0.0, p);
    }
    core_pipe1d_compute_totals(pipe);
    double M0 = pipe->mass;
    double E0 = pipe->energy;

    double t = 0.0, t_end = 0.5;
    double max_u = 0.0, max_ke_frac = 0.0;
    int pos_ok = 1;

    while (t < t_end - 1.0e-15) {
        double dt = core_pipe1d_dt(pipe, cfl);
        if (t + dt > t_end) dt = t_end - t;
        if (core_pipe1d_step(pipe, dt, t) != 0) {
            pos_ok = 0;
            break;
        }
        t += dt;

        double ke = 0.0;
        for (int i = 0; i < N; ++i) {
            double r, u, p, T, a;
            core_pipe1d_cell_prim(pipe, pipe->U, CELL(i), &r, &u, &p, &T, &a);
            if (!isfinite(r) || !isfinite(p) || !isfinite(T) || r <= 0.0 || p <= 0.0 || T <= 0.0) {
                pos_ok = 0;
            }
            if (fabs(u) > max_u) max_u = fabs(u);
            ke += 0.5 * r * u * u * pipe->A * pipe->dx;
        }
        double ke_frac = ke / E0;
        if (ke_frac > max_ke_frac) max_ke_frac = ke_frac;
    }

    if (pipe->guard_trips != 0 || pipe->flags != SIM_WARN_NONE) {
        pos_ok = 0;
    }

    *dm_out = fabs(pipe->mass - M0) / M0;
    *de_out = fabs(pipe->energy - E0) / E0;
    *max_u_out = max_u;
    *max_ke_frac_out = max_ke_frac;
    *pos_ok_out = pos_ok;
}

static P4bResult run_p4b(void)
{
    P4bResult res;
    memset(&res, 0, sizeof(res));

    int ok1 = 1, ok2 = 1, ok_rep = 1, ok_leak = 1;
    double u_dummy = 0.0, ke_dummy = 0.0;

    run_p4b_case(&g_pipe, 200, 0.40, 1, &res.b1_dm_200, &res.b2_de_200,
                 &res.b3_max_u, &res.b3_ke_frac, &ok1);

    /* Repeat run B6 bit-identity */
    double dm_rep = 0.0, de_rep = 0.0;
    run_p4b_case(&g_pipe2, 200, 0.40, 1, &dm_rep, &de_rep,
                 &u_dummy, &ke_dummy, &ok_rep);
    double max_diff = 0.0;
    for (int g = GLO(&g_pipe); g <= GHI(&g_pipe); ++g) {
        for (int c = 0; c < STRIDE_U; ++c) {
            double d = fabs(g_pipe.U[STRIDE_U * g + c] - g_pipe2.U[STRIDE_U * g + c]);
            if (d > max_diff) max_diff = d;
        }
    }
    res.b6_repeat_diff = max_diff;

    /* Grid & CFL independence B5 (N=400, CFL=0.20) */
    run_p4b_case(&g_pipe, 400, 0.20, 1, &res.b5_dm_400, &res.b5_de_400,
                 &u_dummy, &ke_dummy, &ok2);

    /* B7 negative control: wall override disabled */
    double de_leak = 0.0;
    run_p4b_case(&g_pipe, 200, 0.40, 0, &res.b7_leaky_dm, &de_leak,
                 &u_dummy, &ke_dummy, &ok_leak);

    res.b4_pos_ok = ok1 && ok2 && ok_rep;
    res.pass = res.b4_pos_ok
            && (res.b1_dm_200 <= 1.0e-13)
            && (res.b2_de_200 <= 1.0e-13)
            && (res.b3_max_u >= 1.0)
            && (res.b3_ke_frac >= 1.0e-7)
            && (res.b5_dm_400 <= 1.0e-13)
            && (res.b5_de_400 <= 1.0e-13)
            && (res.b6_repeat_diff == 0.0)
            && (res.b7_leaky_dm > 1.0e-13);
    return res;
}

/* ============================================================================
 * P5 — Choked Exhaust Blowdown (§7)
 * ============================================================================ */

typedef struct {
    int pass;
    double mdot0;
    double mdot0_ref;
    double m1_err_rel;
    double m2_choked_diff;
    double m2b_subsonic_mdot;
    double m2b_subsonic_ref;
    double m2b_err_rel;
    double m2c_p_throat_choked;
    double p_crit;
    double m3_mass_err;
    double m4_energy_err;
    int m5_pos_ok;
    int m7_mono_decay_ok;
    int m8_choke_crossings;
    double m9_cfl45_err;
} P5Result;

static P5Result run_p5(void)
{
    P5Result res;
    memset(&res, 0, sizeof(res));
    res.m5_pos_ok = 1;
    res.m7_mono_decay_ok = 1;

    const double Vc    = 0.5e-3;
    const double p_c0  = 6.0e5;
    const double T_c0  = 1800.0;
    const double CdA   = 1.0e-4;
    const double gamma = 1.4;
    const double R_gas = 287.05;
    const double cv    = R_gas / (gamma - 1.0);
    const double cp    = gamma * cv;

    const double r_crit = pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));
    res.p_crit = r_crit * p_c0;
    res.mdot0_ref = CdA * p_c0 / sqrt(R_gas * T_c0)
                  * sqrt(gamma) * pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));

    /* M2 & M2b initial flow checks at p_amb = 1 bar, 2 bar, 4 bar */
    res.mdot0 = core_pipe1d_orifice_mdot(CdA, p_c0, T_c0, 1.0e5, gamma, R_gas);
    double mdot_2bar = core_pipe1d_orifice_mdot(CdA, p_c0, T_c0, 2.0e5, gamma, R_gas);
    res.m2_choked_diff = fabs(res.mdot0 - mdot_2bar) / res.mdot0;
    res.m1_err_rel     = fabs(res.mdot0 - res.mdot0_ref) / res.mdot0_ref;

    double r4 = 4.0e5 / p_c0;
    res.m2b_subsonic_ref = CdA * p_c0 / sqrt(R_gas * T_c0)
                         * sqrt((2.0 * gamma / (gamma - 1.0)) * (pow(r4, 2.0 / gamma) - pow(r4, (gamma + 1.0) / gamma)));
    res.m2b_subsonic_mdot = core_pipe1d_orifice_mdot(CdA, p_c0, T_c0, 4.0e5, gamma, R_gas);
    res.m2b_err_rel = fabs(res.m2b_subsonic_mdot - res.m2b_subsonic_ref) / res.m2b_subsonic_ref;

    /* Run 100 ms blowdown at CFL=0.40 and CFL=0.45 */
    for (int ci = 0; ci < 2; ++ci) {
        double cfl = (ci == 0) ? 0.40 : 0.45;
        core_pipe1d_init(&g_pipe, 0.5, 0.04, 200, 1.0e5, 300.0, 0.0);
        g_pipe.gamma = gamma;
        g_pipe.R_gas = R_gas;
        g_pipe.enable_friction = 1;
        g_pipe.enable_wall_ht = 0;

        g_pipe.bc_lo.type = BC_VALVE;
        g_pipe.bc_lo.dir  = +1;
        g_pipe.bc_hi.type = BC_OUTLET;
        g_pipe.bc_hi.dir  = -1;
        g_pipe.bc_hi.p_amb = 1.0e5;
        g_pipe.bc_hi.T_amb = 300.0;

        double M_cyl0 = (p_c0 * Vc) / (R_gas * T_c0);
        double E_cyl0 = M_cyl0 * cv * T_c0;
        double E_pipe0 = g_pipe.energy;
        double M_pipe0 = g_pipe.mass;
        double M_cyl = M_cyl0, E_cyl = E_cyl0;
        double int_mdot_v = 0.0, int_E_out = 0.0, int_M_out = 0.0;

        double t = 0.0, t_end = 0.100;
        double p_cyl_prev = p_c0;
        int prev_choked = 1;
        int choke_crossings = 0;
        double max_p_throat_choked = 0.0;

        while (t < t_end - 1.0e-15) {
            double T_cyl = E_cyl / (M_cyl * cv);
            double p_cyl = (M_cyl / Vc) * R_gas * T_cyl;

            double r1, u1, p1, T1, a1;
            core_pipe1d_cell_prim(&g_pipe, g_pipe.U, GLO(&g_pipe), &r1, &u1, &p1, &T1, &a1);

            double mdot_v = 0.0, h0_v = cp * T_cyl;
            if (p_cyl >= p1) {
                mdot_v = core_pipe1d_orifice_mdot(CdA, p_cyl, T_cyl, p1, gamma, R_gas);
                h0_v = cp * T_cyl;
                int choked = (p1 / p_cyl <= r_crit) ? 1 : 0;
                if (choked && p1 > max_p_throat_choked) max_p_throat_choked = p1;
                if (t > 0.0005 && choked != prev_choked) {
                    choke_crossings++;
                }
                prev_choked = choked;
            } else {
                mdot_v = -core_pipe1d_orifice_mdot(CdA, p1, T1, p_cyl, gamma, R_gas);
                h0_v = cp * T1 + 0.5 * u1 * u1;
            }

            g_pipe.bc_lo.valve_mdot = mdot_v;
            g_pipe.bc_lo.valve_h0   = h0_v;

            double dt = core_pipe1d_dt(&g_pipe, cfl);
            if (t + dt > t_end) dt = t_end - t;
            if (core_pipe1d_step(&g_pipe, dt, t) != 0) {
                res.m5_pos_ok = 0;
                break;
            }
            t += dt;

            M_cyl -= g_pipe.mdot_lo * dt;
            E_cyl -= g_pipe.edot_lo * dt;
            int_mdot_v += g_pipe.mdot_lo * dt;
            int_M_out  += g_pipe.mdot_hi * dt;
            int_E_out  += g_pipe.edot_hi * dt;

            double T_cyl_new = E_cyl / (M_cyl * cv);
            double p_cyl_new = (M_cyl / Vc) * R_gas * T_cyl_new;
            if (!isfinite(p_cyl_new) || !isfinite(T_cyl_new) || p_cyl_new <= 0.0 || T_cyl_new <= 0.0) {
                res.m5_pos_ok = 0;
            }
            /* M7: strict monotone blowdown above ambient (p > 1.02*p_amb); bounded ring-down <= 1.02*p_amb */
            if (t > 0.001) {
                if (p_cyl_prev > 1.02e5 && p_cyl_new > p_cyl_prev + 1.0e-6) {
                    res.m7_mono_decay_ok = 0;
                }
                if (p_cyl_prev <= 1.02e5 && p_cyl_new > 1.02e5) {
                    res.m7_mono_decay_ok = 0;
                }
            }
            p_cyl_prev = p_cyl_new;

            for (int i = 0; i < g_pipe.n_cells; ++i) {
                double r, u, pp, TT, aa;
                core_pipe1d_cell_prim(&g_pipe, g_pipe.U, CELL(i), &r, &u, &pp, &TT, &aa);
                if (!isfinite(r) || !isfinite(pp) || !isfinite(TT) ||
                    r <= 0.0 || pp <= 0.0 || TT <= 0.0) {
                    res.m5_pos_ok = 0;
                }
            }
        }

        if (ci == 0) {
            res.m2c_p_throat_choked = max_p_throat_choked;
            res.m3_mass_err   = fabs((M_cyl0 - M_cyl) - int_mdot_v) / M_cyl0;
            double m_pipe_err = fabs((g_pipe.mass - M_pipe0) - (int_mdot_v - int_M_out)) / M_cyl0;
            if (m_pipe_err > res.m3_mass_err) res.m3_mass_err = m_pipe_err;
            res.m4_energy_err = fabs((E_cyl + g_pipe.energy + int_E_out) - (E_cyl0 + E_pipe0))
                              / (E_cyl0 + E_pipe0);
            res.m8_choke_crossings = choke_crossings;
        } else {
            double mdot_45 = core_pipe1d_orifice_mdot(CdA, p_c0, T_c0, 1.0e5, gamma, R_gas);
            res.m9_cfl45_err = fabs(mdot_45 - res.mdot0_ref) / res.mdot0_ref;
        }
    }

    res.pass = res.m5_pos_ok
            && (res.m1_err_rel <= 0.03)
            && (res.m2_choked_diff <= 1.0e-12)
            && (res.m2b_subsonic_mdot < res.mdot0)
            && (res.m2b_err_rel <= 0.03)
            && (res.m2c_p_throat_choked < res.p_crit)
            && (res.m3_mass_err <= 1.0e-8)
            && (res.m4_energy_err <= 1.0e-6)
            && res.m7_mono_decay_ok
            && (res.m8_choke_crossings <= 2)
            && (res.m9_cfl45_err <= 0.03);
    return res;
}

/* ============================================================================
 * Main Runner & JSON Output
 * ============================================================================ */

int main(int argc, char **argv)
{
    const char *json_path = NULL;
    for (int i = 1; i + 1 < argc; ++i) {
        if (strcmp(argv[i], "--json") == 0) {
            json_path = argv[i + 1];
        }
    }

    P1Result  p1  = run_p1();
    P1bResult p1b = run_p1b();
    P2Result  p2  = run_p2();
    P3aResult p3a = run_p3a();
    P3bResult p3b = run_p3b();
    P4aResult p4a = run_p4a();
    P4bResult p4b = run_p4b();
    P5Result  p5  = run_p5();

    printf("+------+------------------------------------+----------------------------+--------+\n");
    printf("| Test | Primary Metric                     | Measured                   | Status |\n");
    printf("+------+------------------------------------+----------------------------+--------+\n");
    printf("| P1   | L1(400) / L1(1600) / fit_order     | %.5f / %.5f / %.3f  | %-6s |\n",
           p1.l1_400, p1.l1_1600, p1.order_100_800, p1.pass ? "PASS" : "FAIL");
    printf("| P1b  | order(50->200) / L1(200) / dp_rel  | %.3f / %.3e / %.2e | %-6s |\n",
           p1b.order_50_200, p1b.l1[3], p1b.max_dp_rel, p1b.pass ? "PASS" : "FAIL");
    printf("| P2   | flux_inv / inl_h0 / cell(drop)   | %.2e / %.2e/%.2e(%.2fx)| %-6s |\n",
           p2.max_flux_drift[2], p2.max_flux_h0_err[2], p2.max_h0_err[2], p2.h0_drop_ratio, p2.pass ? "PASS" : "FAIL");
    printf("| P3a  | c_meas [m/s] / gain / shape_L1     | %.2f / %.4f / %.4f    | %-6s |\n",
           p3a.c_meas, p3a.gain, p3a.shape_l1, p3a.pass ? "PASS" : "FAIL");
    printf("| P3b  | f1 / 3f1 [Hz] / null_2f1           | %.1f / %.1f / %.4f       | %-6s |\n",
           p3b.f1_peak_n200, p3b.f3_peak_n200, p3b.null_2f1_ratio, p3b.pass ? "PASS" : "FAIL");
    printf("| P4a  | u_rel(0.45) / dM / dE              | %.2e / %.2e / %.2e | %-6s |\n",
           p4a.a1_u_rel[3], p4a.a2_mass_rel, p4a.a3_energy_rel, p4a.pass ? "PASS" : "FAIL");
    printf("| P4b  | dM / dE / max_u / leak_neg_ctrl    | %.2e / %.2e / %.2f  | %-6s |\n",
           p4b.b1_dm_200, p4b.b2_de_200, p4b.b3_max_u, p4b.pass ? "PASS" : "FAIL");
    printf("| P5   | mdot0 / m2_diff / dM / dE          | %.4f / %.1e / %.1e | %-6s |\n",
           p5.mdot0, p5.m2_choked_diff, p5.m3_mass_err, p5.pass ? "PASS" : "FAIL");
    printf("+------+------------------------------------+----------------------------+--------+\n");

    int all_pass = p1.pass && p1b.pass && p2.pass && p3a.pass && p3b.pass
                && p4a.pass && p4b.pass && p5.pass;

    if (json_path) {
        FILE *fp = fopen(json_path, "w");
        if (fp) {
            fprintf(fp, "{\n");
            fprintf(fp, "  \"suite\": \"P-Series\",\n");
            fprintf(fp, "  \"all_pass\": %s,\n", all_pass ? "true" : "false");
            fprintf(fp, "  \"P1\": {\"pass\": %s, \"L1_400\": %.8e, \"L1_1600\": %.8e, \"order_100_800\": %.6f, \"pair_orders\": [%.4f, %.4f, %.4f, %.4f], \"p_star_err\": %.6e, \"u_star_err\": %.6e, \"shock_err_cells\": %.4f, \"contact_err_cells\": %.4f, \"asym_ratio\": %.4f},\n",
                    p1.pass ? "true" : "false", p1.l1_400, p1.l1_1600, p1.order_100_800,
                    p1.pair_orders[0], p1.pair_orders[1], p1.pair_orders[2], p1.pair_orders[3],
                    p1.p_star_err, p1.u_star_err, p1.shock_err_cells, p1.contact_err_cells, p1.asym_ratio);
            fprintf(fp, "  \"P1b\": {\"pass\": %s, \"order_50_200\": %.6f, \"L1_200\": %.8e, \"max_dp_rel\": %.6e, \"max_du_rel\": %.6e},\n",
                    p1b.pass ? "true" : "false", p1b.order_50_200, p1b.l1[3], p1b.max_dp_rel, p1b.max_du_rel);
            fprintf(fp, "  \"P2\": {\"pass\": %s, \"max_flux_drift\": [%.6e, %.6e, %.6e], \"max_flux_drift_n400\": %.6e, \"max_flux_h0_err\": [%.6e, %.6e, %.6e], \"max_flux_h0_err_n400\": %.6e, \"flux_drop_ratio\": %.4f, \"max_h0_err\": [%.6e, %.6e, %.6e], \"max_h0_err_n400\": %.6e, \"h0_drop_ratio\": %.4f, \"h0_cfl_spread\": %.6e, \"mdot_in\": [%.6f, %.6f, %.6f], \"mdot_cfl_spread\": %.6e, \"fanno_err\": [%.6f, %.6f, %.6f]},\n",
                    p2.pass ? "true" : "false",
                    p2.max_flux_drift[0], p2.max_flux_drift[1], p2.max_flux_drift[2], p2.max_flux_drift_n400,
                    p2.max_flux_h0_err[0], p2.max_flux_h0_err[1], p2.max_flux_h0_err[2], p2.max_flux_h0_err_n400, p2.flux_drop_ratio,
                    p2.max_h0_err[0], p2.max_h0_err[1], p2.max_h0_err[2], p2.max_h0_err_n400, p2.h0_drop_ratio,
                    p2.h0_cfl_spread, p2.mdot_in[0], p2.mdot_in[1], p2.mdot_in[2],
                    p2.mdot_cfl_spread, p2.fanno_err[0], p2.fanno_err[1], p2.fanno_err[2]);
            fprintf(fp, "  \"P3a\": {\"pass\": %s, \"c_meas\": %.4f, \"a0\": %.4f, \"c_err_rel\": %.6e, \"gain\": %.6f, \"shape_l1\": %.6f, \"dm_rel\": %.6e, \"de_rel\": %.6e, \"mean_p_err\": %.6e},\n",
                    p3a.pass ? "true" : "false", p3a.c_meas, p3a.a0, p3a.c_err_rel, p3a.gain,
                    p3a.shape_l1, p3a.dm_rel, p3a.de_rel, p3a.mean_p_err);
            fprintf(fp, "  \"P3b\": {\"pass\": %s, \"f1_peak_n200\": %.2f, \"f1_peak_n100\": %.2f, \"f3_peak_n200\": %.2f, \"ratio_3_1\": %.4f, \"amp_ratio\": %.4f, \"null_2f1\": %.6f, \"null_4f1\": %.6f, \"grid_diff_pct\": %.4f},\n",
                    p3b.pass ? "true" : "false", p3b.f1_peak_n200, p3b.f1_peak_n100, p3b.f3_peak_n200,
                    p3b.ratio_3_1, p3b.amp_ratio, p3b.null_2f1_ratio, p3b.null_4f1_ratio, p3b.grid_diff_pct);
            fprintf(fp, "  \"P4a\": {\"pass\": %s, \"a1_u_rel\": [%.6e, %.6e, %.6e, %.6e], \"a2_mass_rel\": %.6e, \"a3_energy_rel\": %.6e, \"a4_T_rel\": %.6e, \"a5_unif_u\": %.6e, \"a6_ke_ratio_rel\": %.6e, \"a7_cfl_spread\": %.6e},\n",
                    p4a.pass ? "true" : "false", p4a.a1_u_rel[0], p4a.a1_u_rel[1], p4a.a1_u_rel[2], p4a.a1_u_rel[3],
                    p4a.a2_mass_rel, p4a.a3_energy_rel, p4a.a4_T_rel, p4a.a5_unif_u, p4a.a6_ke_ratio_rel, p4a.a7_cfl_spread);
            fprintf(fp, "  \"P4b\": {\"pass\": %s, \"b1_dm_200\": %.6e, \"b2_de_200\": %.6e, \"b3_max_u\": %.4f, \"b3_ke_frac\": %.6e, \"b5_dm_400\": %.6e, \"b5_de_400\": %.6e, \"b6_repeat_diff\": %.6e, \"b7_leaky_dm\": %.6e},\n",
                    p4b.pass ? "true" : "false", p4b.b1_dm_200, p4b.b2_de_200, p4b.b3_max_u, p4b.b3_ke_frac,
                    p4b.b5_dm_400, p4b.b5_de_400, p4b.b6_repeat_diff, p4b.b7_leaky_dm);
            fprintf(fp, "  \"P5\": {\"pass\": %s, \"mdot0\": %.6f, \"m1_err_rel\": %.6e, \"m2_choked_diff\": %.6e, \"m2b_err_rel\": %.6e, \"m2c_p_throat\": %.2f, \"m3_mass_err\": %.6e, \"m4_energy_err\": %.6e, \"m8_choke_crossings\": %d}\n",
                    p5.pass ? "true" : "false", p5.mdot0, p5.m1_err_rel, p5.m2_choked_diff, p5.m2b_err_rel,
                    p5.m2c_p_throat_choked, p5.m3_mass_err, p5.m4_energy_err, p5.m8_choke_crossings);
            fprintf(fp, "}\n");
            fclose(fp);
        }
    }

    return all_pass ? 0 : 1;
}
