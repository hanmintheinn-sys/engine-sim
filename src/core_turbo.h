#ifndef CORE_TURBO_H
#define CORE_TURBO_H

#include "core_types.h"

/* ============================================================================
 * Dynamic Turbocharger (§5.6, §5.7, C10, C11, C13)
 * ============================================================================ */

typedef struct {
    double  J;              /* kg m^2                                       */
    double  eta_mech;
    double  b0, b1;         /* N m, N m s                                   */
    double  omega_eps;      /* rad/s                                        */
    double  omega_ref;      /* rad/s                                        */
    double  mdot_ref;       /* kg/s                                         */
    double  PR_surge_max, eta_c_max, eta_t;
    double  A_t;            /* m^2                                          */
    double  p3, T3, p4;     /* Pa, K, Pa                                    */
    double  cp_c, cp_t, gam_c, gam_t;
    double  eta_ic, T_cool; /* -, K  charge-air cooler                      */
    double  A_wg, p_wg_open;/* m^2, Pa  wastegate / VGT bypass              */
    double  A_wg_cmd;       /* m^2, ECU override (< 0 = passive §5.6.6 law) */

    /* --- state and outputs --- */
    double  x;              /* rad^2/s^2  (= omega^2)                       */
    double  omega, PR_c, PR_t;
    double  mdot_c, mdot_t, mdot_wg, mdot_exh, eta_c;
    double  T2, T_ic;       /* K, compressor delivery and after the cooler  */
    double  P_c, P_t, P_f, R_shaft;   /* W                                  */
    double  mdot_c_prev;    /* kg/s, one-step lag for the intake BC         */
    unsigned int flags;
    int     _pad0;
} TurboState;

/* Layout invariants (§5.7) */
CORE_STATIC_ASSERT(sizeof(TurboState) % sizeof(double) == 0, "TurboState stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(TurboState) == CORE_ALIGNOF(double), "TurboState align");
CORE_STATIC_ASSERT(offsetof(TurboState, x)       % sizeof(double) == 0, "x alignment");
CORE_STATIC_ASSERT(offsetof(TurboState, omega)   % sizeof(double) == 0, "omega alignment");
CORE_STATIC_ASSERT(offsetof(TurboState, R_shaft) % sizeof(double) == 0, "R alignment");

/* ============================================================================
 * Public API
 * ============================================================================ */

/* Initialize default TurboState matching §5.6 / T5 parameters. */
void core_turbo_init_default(TurboState *tc);

/* Evaluate compressor (with surge clamp), intercooler, turbine (choked + subsonic, C10),
 * wastegate split (with A_wg_cmd override, C13), bearing friction, and shaft balance. */
void core_turbo_eval(TurboState *tc, double p0, double T0, double PR_req);

/* Surge line Pi_surge(omega) = 1 + min(2.6*(omega/omega_ref)^2, PR_surge_max). */
double core_turbo_pr_surge(const TurboState *tc, double omega);

/* Shaft ODE RHS in x = omega^2 [rad^2/s^3] (§5.6.1, C11). */
double core_turbo_shaft_rhs_sq(TurboState *tc, double x_val, double p0, double T0, double PR_req);

/* Shaft angular acceleration d(omega)/dt [rad/s^2] for telemetry export (§5.6.1). */
double core_turbo_shaft_rhs(TurboState *tc, double omega_val, double p0, double T0, double PR_req);

/* Advance shaft state x = omega^2 by dt [s] using fixed-step RK4. */
void core_turbo_step_rk4(TurboState *tc, double p0, double T0, double PR_req, double dt);

#endif /* CORE_TURBO_H */
