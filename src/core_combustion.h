#ifndef CORE_COMBUSTION_H
#define CORE_COMBUSTION_H

#include <stdint.h>

/* ============================================================================
 * In-Cylinder Combustion & Gas Exchange Foundation — Strict SI & Socket Links
 * 4-Stroke Cycle Convention:
 *   0..180 deg = Intake | 180..360 = Compression | 360 = TDC Firing
 *   360..540   = Power  | 540..720 = Exhaust
 * Units: m, m^2, m^3, kg, kg/s, Pa, K, J, J/kg, W, W/(m^2*K), N, rad/s, s
 * ============================================================================ */

typedef enum {
    COMB_MODE_SI_GASOLINE = 0, /* Spark-ignited single-Wiebe + Livengood-Wu  */
    COMB_MODE_CI_DIESEL   = 1  /* Auto-ignition delay + Double-Wiebe         */
} CombustionMode;

typedef struct {
    CombustionMode mode;
    int32_t        _pad0;

    /* Cylinder geometry (SI) */
    double  bore_m;             /* m, cylinder bore (0.086 m)                 */
    double  stroke_m;           /* m, piston stroke (0.086 m)                 */
    double  V_disp_m3;          /* m^3, swept displacement volume             */
    double  V_clear_m3;         /* m^3, TDC clearance volume                  */

    /* Fuel & thermochemistry (SI) */
    double  lhv_J_kg;           /* J/kg, lower heating value                  */
    double  afr_stoich;         /* -, stoichiometric air-fuel ratio           */
    double  fuel_ron;           /* -, Research Octane Number (SI knock)       */
    double  comb_eff;           /* -, peak combustion completeness (~0.95)    */

    /* Wiebe heat release parameters */
    double  wiebe_a;            /* -, Wiebe efficiency factor (5.0)           */
    double  wiebe_m;            /* -, SI / primary Wiebe form factor (2.0)    */
    double  si_ign_delay_deg;   /* deg, SI flame kernel delay (~4.0 deg)      */
    double  si_burn_dur_deg;    /* deg, SI 0-99% burn duration (~42.0 deg)    */

    /* CI Diesel auto-ignition & Double-Wiebe parameters */
    double  ci_id_A;            /* s*bar^n, Arrhenius ignition delay pre-exp  */
    double  ci_id_n;            /* -, pressure exponent (1.02)                */
    double  ci_id_Ta_K;         /* K, activation temp Ea/R (2100 K)           */
    double  ci_premix_dur_deg;  /* deg, premixed spike duration (~12.0 deg)   */
    double  ci_diff_dur_deg;    /* deg, diffusion burn duration (~45.0 deg)   */
    double  ci_diff_m;          /* -, diffusion Wiebe form factor (1.0)       */

    /* Woschni wall heat transfer scaling */
    double  woschni_scale;      /* -, tuning multiplier (default 1.0)         */

    /* Faults */
    double  fault_valve_leak_m2;/* m^2, burnt/bent valve leak area to exhaust */
} CombustionCfg;

/* Decoupled Socket Link — Inputs from Kinematics, Valves, Intake, Fuel, Ign, Exh */
typedef struct {
    double  theta_720_deg;      /* deg, [0, 720) cycle crank angle            */
    double  omega_crank_rads;   /* rad/s, crankshaft angular velocity         */
    double  V_cyl_m3;           /* m^3, instantaneous cylinder volume         */
    double  dV_dt_m3s;          /* m^3/s, instantaneous volume rate dV/dt     */
    double  A_int_eff_m2;       /* m^2, effective intake valve curtain area   */
    double  A_exh_eff_m2;       /* m^2, effective exhaust valve curtain area  */
    double  p_int_pa;           /* Pa (abs), intake port/manifold pressure    */
    double  T_int_K;            /* K, intake port air temperature             */
    double  p_exh_pa;           /* Pa (abs), exhaust port/manifold pressure   */
    double  T_exh_port_K;       /* K, exhaust port backflow temperature       */
    double  T_wall_K;           /* K, cylinder head/liner wall temperature    */
    double  mdot_fuel_in_kgs;   /* kg/s, fuel mass flow entering cylinder     */
    double  mdot_blowby_kgs;    /* kg/s, ring blow-by mass loss out of cyl    */
    int32_t spark_fired;        /* 1 on spark event from Ignition socket      */
    int32_t _pad0;
} CombSocketIn;

/* Decoupled Socket Link — Outputs to Crank, Intake, Exhaust, Block & Smoke */
typedef struct {
    double  p_cyl_pa;           /* Pa (abs), instantaneous cylinder pressure  */
    double  T_cyl_K;            /* K, instantaneous bulk gas temperature      */
    double  F_gas_piston_N;     /* N, axial gas force on piston crown         */
    double  mdot_int_kgs;       /* kg/s, intake valve flow (+ into cyl)       */
    double  mdot_exh_kgs;       /* kg/s, exhaust valve flow (+ out of cyl)    */
    double  T_exh_out_K;        /* K, gas temp exiting exhaust valve          */
    double  Q_chem_W;           /* W, instantaneous combustion heat release   */
    double  Q_wall_W;           /* W, total Woschni heat loss to walls        */
    double  Q_to_head_W;        /* W, wall heat routed to cylinder head       */
    double  Q_to_piston_W;      /* W, wall heat routed to piston crown        */
    double  Q_to_liner_W;       /* W, wall heat routed to block liner         */
    double  h_woschni_W_m2K;    /* W/(m^2*K), Woschni heat transfer coeff     */
    double  xb_burned;          /* -, [0, 1] cumulative Wiebe burn fraction   */
    double  x_res_trapped;      /* -, [0, 1] trapped residual gas fraction    */
    double  lambda_actual;      /* -, cycle air-fuel equivalence ratio        */
    double  imep_pa;            /* Pa, indicated mean effective pressure      */
    double  knock_integral;     /* -, Livengood-Wu integral (>= 1.0 = knock)  */
    double  knock_intensity;    /* -, severity metric on knock onset          */
    double  F_knock_impact_N;   /* N, structural impulse to Block knock mode  */
    double  mdot_hc_exh_kgs;    /* kg/s, unburned fuel HC leaving exhaust     */
    double  eta_comb_actual;    /* -, lambda/wall-corrected comb. efficiency  */
    int32_t knock_flag;         /* 1 if knock occurred in current cycle       */
    int32_t auto_ignited;       /* 1 if CI diesel auto-ignition triggered     */
    double  ci_ign_delay_deg;   /* deg, measured CI ignition delay            */
} CombSocketOut;

typedef struct {
    CombustionCfg cfg;

    /* Thermodynamic state */
    double  m_air_kg;
    double  m_fuel_unburned_kg;
    double  m_burned_kg;
    double  m_fuel_port_rev_kg;
    double  T_cyl_K;
    double  p_cyl_pa;

    /* Cycle trackers */
    double  prev_theta_deg;
    double  m_air_cycle_kg;
    double  m_fuel_cycle_kg;
    double  m_fuel_burnable_kg;
    double  m_fuel_premix_kg;
    double  x_res_trapped;
    double  lambda_cycle;

    /* Reference states (IVC & SOC) */
    double  p_ivc_pa;
    double  T_ivc_K;
    double  p_soc_pa;
    double  V_soc_m3;
    double  T_soc_K;

    /* Combustion & Knock latches */
    int32_t ivc_latched;
    int32_t comb_active;
    int32_t comb_done;
    int32_t knock_latched;
    int32_t ci_inj_started;
    int32_t ci_ignited;
    double  theta_soc_deg;
    double  theta_inj_start_deg;
    double  ci_id_integral;
    double  ci_ign_delay_deg;
    double  xb_prev;
    double  knock_integral;
    double  knock_intensity;

    /* Cycle work accumulator -> IMEP */
    double  work_cycle_J;
    double  last_imep_pa;

    CombSocketOut out;
} CombustionState;

void core_comb_init(CombustionState *st, CombustionMode mode,
                    double bore_m, double stroke_m, double comp_ratio);
void core_comb_step(CombustionState *st, const CombSocketIn *in, double dt_s);

#endif /* CORE_COMBUSTION_H */
