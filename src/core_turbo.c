#include "core_turbo.h"
#include <string.h>

static double turbo_nozzle_mdot(double A, double p_u, double T_u,
                                double p_d, double gam, double R)
{
    if (A <= 0.0 || p_u <= p_d || p_u <= CORE_P_MIN || T_u < 100.0 ||
        gam <= 1.0 || R <= 0.0) {
        return 0.0;
    }
    /* C10: both Saint-Venant branches in one expression so mdot_t -> 0 as p3 -> p4 */
    double r = core_clamp(p_d / p_u, 1.0e-6, 1.0);
    double rc = pow(2.0 / (gam + 1.0), gam / (gam - 1.0));
    double fac;
    if (r <= rc) {
        fac = sqrt(gam) * pow(2.0 / (gam + 1.0), (gam + 1.0) / (2.0 * (gam - 1.0)));
    } else {
        double term = pow(r, 2.0 / gam) - pow(r, (gam + 1.0) / gam);
        fac = sqrt(core_max(0.0, (2.0 * gam / (gam - 1.0)) * term));
    }
    return A * (p_u / sqrt(R * T_u)) * fac;
}

void core_turbo_init_default(TurboState *tc)
{
    if (!tc) {
        return;
    }
    memset(tc, 0, sizeof(*tc));
    tc->J            = 3.0e-5;   /* [ASSUMED: §5.6.1 small auto turbo, range 1e-5..3e-4] */
    tc->eta_mech     = 0.96;     /* [ASSUMED: §5.6.1] */
    tc->b0           = 2.0e-4;   /* [ASSUMED: §5.6.4 N*m] */
    tc->b1           = 1.0e-7;   /* [ASSUMED: §5.6.4 N*m*s] */
    tc->omega_eps    = 20.0;     /* [ASSUMED: §5.6.4 rad/s] */
    tc->omega_ref    = 1.0e4;    /* [ASSUMED: §5.6.1 rad/s (~95.5k rpm)] */
    tc->mdot_ref     = 0.027;    /* [ASSUMED: §5.6.2 kg/s] */
    tc->PR_surge_max = 3.2;      /* [ASSUMED: §5.6.2 increment above 1] */
    tc->eta_c_max    = 0.78;     /* [ASSUMED: §5.6.2] */
    tc->eta_t        = 0.72;     /* [ASSUMED: §5.6.3 range 0.65-0.78] */
    tc->A_t          = 9.0e-5;   /* [ASSUMED: §5.6.3 m^2] */

    tc->p3           = 2.1e5;    /* Pa */
    tc->T3           = 900.0;    /* K  */
    tc->p4           = 1.05e5;   /* Pa */

    tc->cp_c         = 1005.0;   /* [VERIFIED: air cp, §5.6.2] */
    tc->gam_c        = 1.4;
    tc->cp_t         = 1150.0;   /* [ASSUMED: §5.6.3 exhaust gas] */
    tc->gam_t        = 1.335;    /* [ASSUMED: §5.6.3 exhaust gas] */

    tc->eta_ic       = 0.65;     /* [ASSUMED: §5.6.5 air-to-air CAC] */
    tc->T_cool       = 298.15;   /* K */

    tc->A_wg         = 1.5e-4;   /* [ASSUMED: §5.6.6 m^2] */
    tc->p_wg_open    = 1.9e5;    /* [ASSUMED: §5.6.6 Pa] */
    tc->A_wg_cmd     = -1.0;     /* C13: < 0 selects passive pneumatic schedule */

    tc->PR_c         = 1.0;
    tc->PR_t         = 1.0;
    tc->T2           = 298.15;
    tc->T_ic         = 298.15;
}

double core_turbo_pr_surge(const TurboState *tc, double omega)
{
    double N = (tc->omega_ref > 0.0) ? (core_max(omega, 0.0) / tc->omega_ref) : 0.0;
    return 1.0 + core_min(2.6 * N * N, tc->PR_surge_max);
}

void core_turbo_eval(TurboState *tc, double p0, double T0, double PR_req)
{
    if (!tc) {
        return;
    }
    if (tc->x < 0.0) {
        tc->x = 0.0; /* §5.8 */
    }
    tc->omega = sqrt(tc->x);
    double N = (tc->omega_ref > 0.0) ? (tc->omega / tc->omega_ref) : 0.0;

    /* Compressor (§5.6.2) */
    double PR_surge = core_turbo_pr_surge(tc, tc->omega);
    double PR_demand = core_max(1.0, PR_req);
    if (PR_demand > PR_surge) {
        tc->PR_c = PR_surge;
        tc->flags |= SIM_WARN_TURBO_SURGE;
    } else {
        tc->PR_c = PR_demand;
        tc->flags &= ~SIM_WARN_TURBO_SURGE;
    }

    if (tc->omega <= 0.0 || PR_surge <= 1.0 + 1.0e-12) {
        tc->mdot_c = 0.0;
        tc->eta_c  = 0.0;
        tc->P_c    = 0.0;
        tc->T2     = T0;
    } else {
        double xc = core_clamp((tc->PR_c - 1.0) / (PR_surge - 1.0), 0.0, 1.0);
        tc->mdot_c = tc->mdot_ref * N * sqrt(core_max(0.0, 1.0 - xc * xc));
        double over = core_max(0.0, N - 1.0);
        tc->eta_c = core_clamp(tc->eta_c_max - 0.22 * xc * xc - 0.10 * over * over,
                               0.45, tc->eta_c_max);
        double pr_term = pow(tc->PR_c, (tc->gam_c - 1.0) / tc->gam_c) - 1.0;
        tc->P_c = (tc->mdot_c * tc->cp_c * T0 / tc->eta_c) * pr_term;
        tc->T2  = T0 * (1.0 + pr_term / tc->eta_c);
    }

    /* Charge-air cooler (§5.6.5) */
    double eff_ic = core_clamp(tc->eta_ic, 0.0, 1.0);
    tc->T_ic = tc->T2 - eff_ic * (tc->T2 - tc->T_cool);
    if (tc->T2 >= tc->T_cool && tc->T_ic < tc->T_cool) {
        tc->T_ic = tc->T_cool;
    }

    /* Turbine (§5.6.3, C10) */
    double R_t = tc->cp_t * (tc->gam_t - 1.0) / tc->gam_t;
    tc->mdot_t = turbo_nozzle_mdot(tc->A_t, tc->p3, tc->T3, tc->p4, tc->gam_t, R_t);
    double p4_safe = core_max(tc->p4, CORE_P_MIN);
    tc->PR_t = core_max(tc->p3 / p4_safe, 1.0);
    tc->P_t = tc->mdot_t * tc->cp_t * tc->T3 * tc->eta_t
            * (1.0 - pow(tc->PR_t, -(tc->gam_t - 1.0) / tc->gam_t));

    /* Wastegate / VGT bypass (§5.6.6, C13) */
    double A_wg_eff;
    if (tc->A_wg_cmd >= 0.0) {
        A_wg_eff = core_clamp(tc->A_wg_cmd, 0.0, tc->A_wg);
    } else {
        double p_open = core_max(tc->p_wg_open, CORE_P_MIN);
        A_wg_eff = tc->A_wg * core_clamp((tc->p3 - p_open) / p_open, 0.0, 1.0);
    }
    tc->mdot_wg  = turbo_nozzle_mdot(A_wg_eff, tc->p3, tc->T3, tc->p4, tc->gam_t, R_t);
    tc->mdot_exh = tc->mdot_t + tc->mdot_wg;

    /* Bearing friction with C1 zero-speed tanh gate (§5.6.4) */
    double gate = (tc->omega_eps > 0.0) ? tanh(tc->omega / tc->omega_eps) : 1.0;
    tc->P_f = (tc->b0 * gate + tc->b1 * tc->omega) * tc->omega;

    /* J*omega*domega/dt [kg m^2 * 1/s * 1/s^2 * s = W] (C11) */
    tc->R_shaft = tc->P_t * tc->eta_mech - tc->P_c - tc->P_f;
    (void)p0;
}

double core_turbo_shaft_rhs_sq(TurboState *tc, double x_val, double p0, double T0, double PR_req)
{
    tc->x = (x_val > 0.0) ? x_val : 0.0;
    core_turbo_eval(tc, p0, T0, PR_req);
    /* dx/dt = 2 * R_shaft / J  where R_shaft = J * omega * d(omega)/dt [W] (C11) */
    return (2.0 / tc->J) * tc->R_shaft;
}

double core_turbo_shaft_rhs(TurboState *tc, double omega_val, double p0, double T0, double PR_req)
{
    double om = (omega_val > 0.0) ? omega_val : 0.0;
    tc->x = om * om;
    core_turbo_eval(tc, p0, T0, PR_req);
    double om_safe = core_max(om, tc->omega_eps);
    return tc->R_shaft / (tc->J * om_safe);
}

void core_turbo_step_rk4(TurboState *tc, double p0, double T0, double PR_req, double dt)
{
    if (!tc || dt <= 0.0) {
        return;
    }
    double x0 = core_max(tc->x, 0.0);
    tc->mdot_c_prev = tc->mdot_c;

    double k1 = core_turbo_shaft_rhs_sq(tc, x0,                  p0, T0, PR_req);
    double k2 = core_turbo_shaft_rhs_sq(tc, x0 + 0.5 * dt * k1,  p0, T0, PR_req);
    double k3 = core_turbo_shaft_rhs_sq(tc, x0 + 0.5 * dt * k2,  p0, T0, PR_req);
    double k4 = core_turbo_shaft_rhs_sq(tc, x0 + dt * k3,        p0, T0, PR_req);

    double x_next = x0 + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    tc->x = core_max(x_next, 0.0);
    core_turbo_eval(tc, p0, T0, PR_req);
}
