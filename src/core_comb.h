#ifndef CORE_COMB_H
#define CORE_COMB_H

#include "core_thermo.h"
#include "core_ecu.h"

/* ============================================================================
 * Combustion Parameters & Models (§5.4, §5.7, Phase 4A Multi-Wiebe)
 * ============================================================================ */

#define COMB_MAX_WIEBE 4

typedef enum {
    WIEBE_SINGLE = 0,
    WIEBE_DOUBLE = 1
} WiebeKind;

typedef enum {
    ID_MODEL_NONE        = 0,
    ID_MODEL_DOUAUD_EYZAT = 1,
    ID_MODEL_WOLFER      = 2
} IgnitionDelayModel;

typedef enum {
    CHARGE_LIMIT_NONE       = 0,
    CHARGE_LIMIT_SMOKE      = 1,
    CHARGE_LIMIT_RICH_CLAMP = 2
} ChargeLimitCode;

typedef struct {
    WiebeKind kind;
    int    enable;          /* 0 = motored                                  */
    double th_soc;          /* rad, start of combustion (firing TDC = 0)    */
    double dur;             /* rad, burn duration                           */
    double a_p, m_p;        /* premixed / single-Wiebe shape                */
    double a_d, m_d;        /* diffusion shape (WIEBE_DOUBLE)               */
    double beta;            /* premixed mass fraction, -                    */
    double delta_p;         /* premixed duration factor, -                  */
    double eta_comb;        /* combustion efficiency, -                     */

    /* ignition (optional, overrides th_soc when id_enable) */
    int    id_enable;
    int    id_model;        /* 0 = none, 1 = Douaud-Eyzat, 2 = Wolfer       */
    double id_A;            /* s, pre-exponential (1.768e-2 or 4.4e-4)      */
    double id_n;            /* pressure exponent (1.05 or 1.19)             */
    double id_Ea_R;         /* K (3800 or 4650)                             */
    double id_ON;           /* octane number, Douaud-Eyzat only             */

    /* charge limits */
    double phi_req, phi_used;
    double phi_smoke;       /* diesel smoke limit, -                        */
    double phi_rich_si;     /* SI rich clamp, -                             */
    double AFR_st;          /* stoichiometric AFR, -                        */
    double LHV;             /* J/kg                                         */
    double m_f;             /* kg, fuel per cycle per cylinder              */
    unsigned int flags;     /* SIM_WARN_SMOKE_LIMIT | SIM_WARN_NO_IGNITION  */
    int    fuel;            /* FuelKind                                     */
} CombustionParams;

CORE_STATIC_ASSERT(sizeof(CombustionParams) % sizeof(double) == 0, "CombustionParams stride");

typedef struct {
    double weight;
    double a;
    double m;
    double theta0_rad;
    double dtheta_rad;
} WiebeTerm;

typedef struct {
    int32_t   n_terms;
    int32_t   ign_type;        /* 0 = SI spark, 1 = CI auto-ignition */
    double    q_lhv_j_kg;
    double    m_fuel_total_kg;
    double    evap_cool_dT_k;
    double    tau_id_s;
    double    premix_frac;
    WiebeTerm terms[COMB_MAX_WIEBE];
} CombMultiWiebe;

CORE_STATIC_ASSERT(sizeof(WiebeTerm)      % sizeof(double) == 0, "WiebeTerm stride");
CORE_STATIC_ASSERT(sizeof(CombMultiWiebe) % sizeof(double) == 0, "CombMultiWiebe stride");

/* ============================================================================
 * Public API
 * ============================================================================ */

/* Initialize defaults for SI (is_diesel = 0) or CRDI (is_diesel = 1). */
void core_comb_init_default(CombustionParams *c, int is_diesel);

/* Evaluate burn fraction x_b in [0, 1] and dx_b/dtheta [1/rad] (§5.4.1-5.4.2). */
void core_comb_wiebe(const CombustionParams *c, double theta,
                     double *xb_out, double *dxb_dth_out);

/* Evaluate heat-release rate dQ_c/dtheta [J/rad] (§5.4.6). */
double core_comb_heat_release_rad(const CombustionParams *c, double theta);

/* Ignition delay tau(p, T) [s] (§5.4.3), clamped to [1e-7, 10.0] s (§5.4.4). */
double core_comb_tau_id(const CombustionParams *c, double p_pa, double T_K);

/* Enforce smoke / rich equivalence-ratio limit and recompute m_f (§5.4.5).
 * Returns CHARGE_LIMIT_NONE (0), CHARGE_LIMIT_SMOKE (1), or CHARGE_LIMIT_RICH_CLAMP (2). */
int core_comb_charge_limits(CombustionParams *c, int is_diesel, double m_air);

/* Livengood-Wu crank-angle integral over a motored (theta, p, T) trace (§5.4.4).
 * Returns 1 if I reaches 1.0 (with th_ign_out set), 0 if non-firing (sets SIM_WARN_NO_IGNITION). */
int core_comb_find_ignition(CombustionParams *c,
                            const double *theta_arr, const double *p_arr,
                            const double *T_arr, int n_pts,
                            double omega, double *I_end_out, double *th_ign_out);

/* Universal 1-4 term Multi-Wiebe API (Phase 4A) */
void   core_comb_multi_wiebe_eval(const CombMultiWiebe *mw, double theta_rad,
                                  double *xb_out, double *dxb_out);
double core_comb_multi_wiebe_xb(const CombMultiWiebe *mw, double theta_rad);
double core_comb_multi_wiebe_dxb_dtheta(const CombMultiWiebe *mw, double theta_rad);
void   core_comb_build_multi_wiebe(CombMultiWiebe *out,
                                   const FuelDeliveryCmd *cmd,
                                   const FuelSysParams *fs,
                                   double omega,
                                   double tau_id_s);

#endif /* CORE_COMB_H */
