#ifndef CORE_PCV_AC_H
#define CORE_PCV_AC_H

#include <stdint.h>

/* ============================================================================
 * Crankcase Ventilation (PCV), EVAP Purge & A/C Compressor Load Foundation
 * Strict SI Units (Pa, K, m^3, m^2, kg, kg/s, rad/s, N*m, W, V, A, s)
 * Zero-Malloc C99 + Decoupled Socket Links
 * ============================================================================ */

typedef enum {
    AC_TYPE_FIXED_CLUTCH = 0, /* Classic electromagnetic on/off clutch       */
    AC_TYPE_VAR_DISP     = 1  /* Variable-displacement swashplate solenoid   */
} AcCompressorType;

typedef struct {
    /* Crankcase & PCV geometry (SI) */
    double  V_crankcase_m3;       /* m^3, crankcase internal air volume (12L)*/
    double  A_breather_m2;        /* m^2, fresh-air breather vent area       */
    double  A_pcv_max_m2;         /* m^2, PCV max open metering area         */
    double  A_pcv_idle_m2;        /* m^2, PCV restricted area at high vacuum */
    double  p_seal_blow_gauge_pa; /* Pa (gauge), oil seal blow-out threshold */

    /* EVAP charcoal canister & purge solenoid */
    double  A_evap_max_m2;        /* m^2, EVAP purge valve max orifice area  */
    double  canister_cap_kg;      /* kg, charcoal canister HC mass capacity  */
    double  evap_max_hc_frac;     /* -, max HC vapor mass fraction in purge  */

    /* A/C compressor & clutch parameters (SI) */
    AcCompressorType ac_type;
    int32_t          _pad0;
    double  ac_disp_m3_rev;       /* m^3/rev, compressor displacement (140cc)*/
    double  ac_pulley_ratio;      /* -, omega_comp / omega_crank (e.g. 1.20) */
    double  ac_mech_eff;          /* -, compressor mechanical eff (~0.72)    */
    double  ac_base_drag_Nm;      /* N*m, bearing/seal parasitic drag        */
    double  ac_tau_clutch_s;      /* s, electromagnetic clutch lockup time   */
    double  ac_R_coil_Ohm;        /* Ohm, clutch coil resistance (~3.5 Ohm)  */
    double  ac_p_suction_pa;      /* Pa (abs), evaporator low-side pressure  */
    double  ac_belt_slip_Nm;      /* N*m, belt slip torque limit on seizure  */

    /* Fault Injection */
    int32_t fault_pcv_stuck_open;   /* 1 = wide-open bidirectional PCV leak  */
    int32_t fault_pcv_stuck_closed; /* 1 = clogged PCV -> crankcase pressure */
    int32_t fault_evap_stuck_open;  /* 1 = uncommanded EVAP purge leak       */
    int32_t fault_ac_seized;        /* 1 = seized compressor -> belt slip    */
    int32_t fault_ac_clutch_open;   /* 1 = open clutch/solenoid coil         */
    int32_t _pad1;
} PcvAcCfg;

/* Decoupled Socket Link — Inputs from Env, Piston/Ring, Intake, Crank & ECU */
typedef struct {
    double  p_amb_pa;             /* Pa (abs), ambient atmospheric pressure  */
    double  T_amb_K;              /* K, ambient air temperature              */
    double  p_intake_man_pa;      /* Pa (abs), intake manifold pressure      */
    double  T_oil_K;              /* K, crankcase/oil temperature            */
    double  mdot_blowby_kgs;      /* kg/s, blow-by gas from Piston/Ring sock */
    double  omega_crank_rads;     /* rad/s, crankshaft angular velocity      */
    double  v_bus_V;              /* V, electrical bus supply voltage        */
    double  evap_purge_cmd;       /* -, [0, 1] ECU EVAP purge solenoid duty  */
    double  ac_disp_cmd;          /* -, [0, 1] variable-disp swashplate duty */
    int32_t ac_clutch_cmd;        /* 1 = ECU A/C clutch relay ON             */
    int32_t _pad0;
} PcvAcSocketIn;

/* Decoupled Socket Link — Outputs to Intake, Crank, Electrical & Diagnostics */
typedef struct {
    /* Crankcase & PCV */
    double  p_crankcase_pa;       /* Pa (abs), instantaneous crankcase press */
    double  p_cc_gauge_pa;        /* Pa (gauge), crankcase pressure vs amb   */
    double  mdot_pcv_kgs;         /* kg/s, PCV flow (+ CC -> intake man)     */
    double  mdot_breather_kgs;    /* kg/s, breather flow (+ amb -> CC)       */
    int32_t oil_seal_blow_flag;   /* 1 if p_cc_gauge_pa > seal threshold     */
    int32_t _pad0;

    /* EVAP Purge */
    double  mdot_evap_air_kgs;    /* kg/s, fresh air portion of EVAP purge   */
    double  mdot_evap_fuel_kgs;   /* kg/s, HC fuel vapor entering intake     */
    double  canister_hc_kg;       /* kg, remaining HC mass in canister       */

    /* A/C Compressor & Electrical Load */
    double  ac_clutch_frac;       /* -, [0, 1] clutch engagement / disp frac */
    double  p_ac_high_pa;         /* Pa (abs), condenser discharge pressure  */
    double  tau_ac_crank_Nm;      /* N*m, drag torque reflected to crank     */
    double  P_ac_mech_W;          /* W, shaft power absorbed by A/C          */
    double  I_ac_elec_A;          /* A, clutch/solenoid electrical current   */
    int32_t ac_belt_slip_flag;    /* 1 if seized compressor slips belt       */
    int32_t _pad1;
} PcvAcSocketOut;

typedef struct {
    PcvAcCfg       cfg;
    double         p_crankcase_pa;
    double         canister_hc_kg;
    double         ac_clutch_frac;
    PcvAcSocketOut out;
} PcvAcState;

void core_pcv_ac_init(PcvAcState *st, AcCompressorType ac_type);
void core_pcv_ac_step(PcvAcState *st, const PcvAcSocketIn *in, double dt_s);

#endif /* CORE_PCV_AC_H */
