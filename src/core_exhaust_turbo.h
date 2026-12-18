#ifndef CORE_EXHAUST_TURBO_H
#define CORE_EXHAUST_TURBO_H

#include <stdint.h>
#include "core_turbo.h"

/* ============================================================================
 * Exhaust, Turbocharger, Wastegate, EGR, O2/EGT & Catalyst Foundation
 * Strict SI Units (Pa, K, kg/s, rad/s, kg*m^2, W, V, s) + Decoupled Sockets
 * ============================================================================ */

typedef struct {
    /* Exhaust manifold & turbine */
    double  exh_vol_m3;          /* m^3, exhaust manifold volume (~0.0020)    */
    double  A_turb_eff_m2;       /* m^2, turbine nozzle effective area        */
    double  eta_turb;            /* -, turbine isentropic efficiency (~0.72)  */
    double  J_turbo_kgm2;        /* kg*m^2, turbo rotor shaft inertia         */
    double  c_turbo_fric;        /* N*m*s/rad, bearing viscous friction       */
    double  omega_turbo_max;     /* rad/s, max safe shaft speed (~18000 rad/s)*/

    /* Compressor */
    double  eta_comp;            /* -, compressor isentropic eff (~0.74)      */
    double  k_pr_speed;          /* -, PR = 1 + k_pr * (w / w_ref)^2          */
    double  omega_pr_ref;        /* rad/s, reference shaft speed (12000 rad/s)*/
    double  pr_comp_max;         /* -, compressor map PR scale (3.2)          */
    double  V_boost_m3;          /* m^3, charge pipe + intercooler volume     */

    /* Wastegate */
    double  A_wg_max_m2;         /* m^2, max wastegate bypass area            */
    double  p_wg_crack_pa;       /* Pa (abs), pneumatic actuator crack press  */
    double  p_wg_full_pa;        /* Pa (abs), full-open boost pressure        */
    double  p_overboost_pa;      /* Pa (abs), overboost warning threshold     */

    /* EGR valve & cooler */
    double  A_egr_max_m2;        /* m^2, max EGR valve orifice area           */
    double  egr_cooler_eff;      /* -, EGR cooler effectiveness (~0.65)       */

    /* Catalytic converter & muffler */
    double  cat_k_clean;         /* Pa/(kg/s)^2, clean cat + muffler loss     */
    double  cat_clog_frac;       /* -, [0, 0.98] catalyst substrate clogging  */

    /* Faults */
    int32_t fault_wg_stuck_closed;
    int32_t fault_wg_stuck_open;
    int32_t fault_egr_stuck_open;
    int32_t fault_o2_open;
} ExhaustTurboCfg;

/* Decoupled Socket Link — Inputs from Combustion, Intake & ECU */
typedef struct {
    double  p_amb_pa;            /* Pa (abs), ambient atmospheric pressure    */
    double  T_amb_K;             /* K, ambient air temperature                */
    double  p_intake_man_pa;     /* Pa (abs), intake manifold pressure (EGR)  */
    double  T_coolant_K;         /* K, coolant temp for EGR cooler            */
    double  mdot_comp_kgs;       /* kg/s, compressor air mass flow            */
    double  mdot_exh_kgs;        /* kg/s, engine exhaust mass flow            */
    double  T_exh_K;             /* K, exhaust gas temperature from cyls      */
    double  lambda_actual;       /* -, exhaust equivalence ratio (1.0=stoich) */
    double  wg_cmd;              /* -, [0, 1] ECU wastegate duty (1=open)     */
    double  egr_cmd;             /* -, [0, 1] ECU EGR valve opening           */
    double  dp_dpf_pa;           /* Pa, DPF pressure drop (smoke socket)      */
} ExhaustSocketIn;

/* Decoupled Socket Link — Outputs back to Combustion, Intake & ECU */
typedef struct {
    double  p_exh_man_pa;        /* Pa (abs), pre-turbine exhaust pressure    */
    double  p_post_turb_pa;      /* Pa (abs), post-turbine / pre-cat pressure */
    double  dp_cat_pa;           /* Pa, catalytic converter pressure drop     */
    double  dp_dpf_pa;           /* Pa, DPF pressure drop applied downstream  */
    double  p_boost_pa;          /* Pa (abs), compressor outlet boost press   */
    double  T_comp_out_K;        /* K, compressor outlet air temperature      */
    double  omega_turbo_rads;    /* rad/s, turbocharger shaft speed           */
    double  P_turb_W;            /* W, turbine shaft power extracted          */
    double  P_comp_W;            /* W, compressor shaft power consumed        */
    double  wg_open_frac;        /* -, actual wastegate opening [0, 1]        */
    double  mdot_turb_kgs;       /* kg/s, exhaust flow through turbine        */
    double  mdot_wg_kgs;         /* kg/s, exhaust flow bypassed via wastegate */
    double  mdot_egr_kgs;        /* kg/s, EGR mass flow to intake socket      */
    double  T_egr_out_K;         /* K, cooled EGR gas temperature             */
    double  v_o2_nb_V;           /* V, narrowband ZrO2 O2 sensor (0.1..0.9 V) */
    double  v_o2_wb_V;           /* V, wideband O2 linear output (0.5..4.5 V) */
    double  v_egt_V;             /* V, K-type EGT thermocouple voltage        */
    int32_t overboost_flag;      /* 1 if p_boost_pa > p_overboost_pa          */
    int32_t surge_flag;          /* 1 if core_turbo SIM_WARN_TURBO_SURGE set  */
} ExhaustSocketOut;

typedef struct {
    ExhaustTurboCfg  cfg;
    TurboState       tc;         /* M9-C: Map-based compressor/turbine/IC + RK4 */
    double           p_exh_man_pa;
    double           p_boost_pa; /* Pa (abs), boost-plenum state (mass balance) */
    double           m_boost_kg; /* kg, boost-plenum trapped air mass           */
    double           omega_turbo_rads;
    ExhaustSocketOut out;
} ExhaustTurboState;

void core_exh_init_default(ExhaustTurboState *st);
void core_exh_step(ExhaustTurboState *st, const ExhaustSocketIn *in, double dt_s);

#endif /* CORE_EXHAUST_TURBO_H */
