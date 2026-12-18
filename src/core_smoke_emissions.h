#ifndef CORE_SMOKE_EMISSIONS_H
#define CORE_SMOKE_EMISSIONS_H

#include <stdint.h>

/* ============================================================================
 * Exhaust Smoke & Emissions (Black/Blue/White, Opacity %, DPF Clog & Regen)
 * Strict SI Units (kg/s, m^3/s, kg, Pa, K, m, m^2, s) + Decoupled Socket Links
 * ============================================================================ */

typedef enum {
    SMOKE_ENG_GASOLINE = 0,
    SMOKE_ENG_DIESEL   = 1
} SmokeEngineType;

typedef struct {
    SmokeEngineType eng_type;
    int32_t         has_dpf;              /* 1 = DPF installed                 */
    int32_t         fault_dpf_removed;    /* 1 = DPF gutted / bypassed         */
    int32_t         fault_dpf_clogged;    /* 1 = forced severe DPF blockage    */

    /* Soot formation/oxidation (carbon-balance, M10 Task 4) */
    double  phi_soot_onset;               /* -, equivalence ratio soot onset   */
    double  k_soot_form;                  /* -, formation gain (see .c tags)   */
    double  w_carbon_fuel;                /* -, fuel carbon mass fraction      */
    double  sigma_black_m2_kg;            /* m^2/kg, black soot extinction     */
    double  sigma_blue_m2_kg;             /* m^2/kg, oil mist extinction       */
    double  sigma_white_m2_kg;            /* m^2/kg, steam/fuel mist extinction*/
    double  optical_path_m;               /* m, tailpipe opacity path length   */

    /* DPF filtration, backpressure & regeneration */
    double  dpf_trap_eff;                 /* -, soot trapping efficiency (0.97)*/
    double  dpf_soot_max_kg;              /* kg, full-load soot capacity (0.04)*/
    double  dpf_k_clean;                  /* Pa/(kg/s)^2, clean DPF loss       */
    double  T_regen_onset_K;              /* K, active regen onset (823.15 K)  */
    double  k_regen_per_s;                /* 1/s, soot oxidation rate coeff    */
} SmokeEmissionsCfg;

/* Decoupled Socket Link — Inputs from Combustion, Piston/Ring, Block & Cooling */
typedef struct {
    double  p_amb_pa;                     /* Pa (abs), ambient pressure        */
    double  T_exh_K;                      /* K, exhaust gas temperature        */
    double  T_coolant_K;                  /* K, coolant temperature            */
    double  p_coolant_gauge_pa;           /* Pa (gauge), cooling cap pressure  */
    double  mdot_exh_kgs;                 /* kg/s, total exhaust mass flow     */
    double  mdot_fuel_kgs;                /* kg/s, injected fuel mass flow     */
    double  lambda_actual;                /* -, exhaust equivalence ratio      */
    double  Q_oil_burn_m3s;               /* m^3/s, oil past rings (ring pack) */
    double  Q_oil_pcv_m3s;                /* m^3/s, oil mist via PCV to intake */
    double  Q_oil_turbo_m3s;              /* m^3/s, oil past turbo shaft seal  */
    double  gasket_leak_area_m2;          /* m^2, head gasket leak area        */
    double  T_amb_K;                      /* K, ambient (condensation sink)    */
    double  p_exh_man_pa;                 /* Pa (abs), exhaust manifold press  */
    double  mdot_hc_unburned_kgs;         /* kg/s, unburned fuel HC in exhaust */
    double  v_inj_bus_V;                  /* V, injector supply (atomization)  */
} SmokeSocketIn;

/* Decoupled Socket Link — Outputs to Exhaust Backpressure & UI Telemetry */
typedef struct {
    double  mdot_soot_raw_kgs;            /* kg/s, engine-out black soot       */
    double  mdot_soot_tailpipe_kgs;       /* kg/s, post-DPF tailpipe soot      */
    double  mdot_oil_smoke_kgs;           /* kg/s, blue oil-mist smoke         */
    double  mdot_white_smoke_kgs;         /* kg/s, white steam/cold-fuel mist  */
    double  mdot_coolant_leak_kgs;        /* kg/s, coolant through gasket leak */
    double  mdot_condensate_kgs;          /* kg/s, combustion-water condensate */
    double  opacity_pct;                  /* %, Beer-Lambert opacity [0..100]  */
    double  black_frac;                   /* -, [0, 1] black smoke dominance   */
    double  blue_frac;                    /* -, [0, 1] blue smoke dominance    */
    double  white_frac;                   /* -, [0, 1] white smoke dominance   */
    double  dpf_soot_kg;                  /* kg, accumulated soot in DPF       */
    double  dpf_load_frac;                /* -, [0, 1.5] DPF soot load ratio   */
    double  dp_dpf_pa;                    /* Pa, DPF exhaust backpressure drop */
    int32_t dpf_regen_active;             /* 1 if active soot burn occurring   */
    int32_t dpf_clogged_flag;             /* 1 if DPF load >= 85% or faulted   */
} SmokeSocketOut;

typedef struct {
    SmokeEmissionsCfg cfg;
    double            dpf_soot_kg;
    double            dpf_ash_load_frac;  /* -, non-regenerable ash/blockage   */
    SmokeSocketOut    out;
} SmokeEmissionsState;

void core_smoke_init(SmokeEmissionsState *st, SmokeEngineType eng_type, int has_dpf);
void core_smoke_step(SmokeEmissionsState *st, const SmokeSocketIn *in, double dt_s);

#endif /* CORE_SMOKE_EMISSIONS_H */
