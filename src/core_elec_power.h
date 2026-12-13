#ifndef CORE_ELEC_POWER_H
#define CORE_ELEC_POWER_H

#include <stdint.h>

/* ============================================================================
 * Automotive Electrical Power Foundation — Strict SI Units
 * (V, A, Ohm, C, m, m^2, K, rad/s, N*m, W, s)
 * ============================================================================ */

typedef struct {
    int32_t n_series;             /* cells in series (e.g. 6 for 12V lead-acid) */
    int32_t n_parallel;           /* cells in parallel                          */
    double  q_cell_C;             /* C, single-cell capacity (60 Ah = 216000 C) */
    double  v_cell_empty_V;       /* V, cell OCV at SoC = 0 (e.g. 1.92 V)       */
    double  v_cell_full_V;        /* V, cell OCV at SoC = 1 (e.g. 2.12 V)       */
    double  r_cell_ref_Ohm;       /* Ohm, cell internal R at 298.15 K           */
    double  r_temp_beta_K;        /* K, Arrhenius R(T) sensitivity (~1500 K)    */
    double  soc;                  /* -, state of charge in [0, 1]               */
    double  T_batt_K;             /* K, battery temperature                     */
} BatteryPack;

typedef struct {
    double  length_m;             /* m, conductor length                        */
    double  area_m2;              /* m^2, cross-sectional area                  */
    double  rho_ref_Ohm_m;        /* Ohm*m, resistivity at 293.15 K (Cu=1.68e-8)*/
    double  alpha_temp_per_K;     /* 1/K, temp coeff (Cu = 0.00393 / K)         */
    double  T_wire_K;             /* K, conductor temperature                   */
} WireSpec;

typedef enum {
    SW_OK        = 0,
    SW_STUCK_OFF = 1,
    SW_WELDED_ON = 2,
    SW_CORRODED  = 3
} SwitchFault;

typedef struct {
    double      r_on_Ohm;         /* Ohm, closed contact resistance             */
    double      r_off_Ohm;        /* Ohm, open insulation resistance            */
    double      r_corroded_Ohm;   /* Ohm, high-resistance corroded contact      */
    double      v_pullin_V;       /* V, minimum coil voltage to close           */
    SwitchFault fault;
    int32_t     closed;           /* 1 if contacts closed                       */
} SwitchSpec;

typedef struct {
    double  gear_ratio;           /* -, Z_ring / Z_pinion (e.g. 13.2)           */
    double  gear_eff;             /* -, mesh efficiency (e.g. 0.85)             */
    double  R_armature_Ohm;       /* Ohm, starter armature + brush resistance   */
    double  k_t_Nm_per_A;         /* N*m/A, torque constant                     */
    double  k_e_Vs_per_rad;       /* V*s/rad, back-EMF constant                 */
    double  I_no_load_A;          /* A, internal friction current               */
} StarterElecCfg;

typedef struct {
    double  belt_ratio;           /* -, omega_alt / omega_crank (e.g. 2.5)      */
    double  R_field_Ohm;          /* Ohm, rotor field winding resistance        */
    double  R_stator_Ohm;         /* Ohm, rectified stator DC resistance        */
    double  k_react_Ohm_s_rad;    /* Ohm/(rad/s), synchronous reactance slope   */
    double  k_emf_Vs_per_Arad;    /* V/(A*rad/s), stator EMF constant           */
    double  v_diode_drop_V;       /* V, 3-phase bridge forward drop (~1.4 V)    */
    double  I_max_A;              /* A, thermal/magnetic current limit          */
    double  mech_eff;             /* -, electromechanical efficiency (~0.65)    */
} AlternatorCfg;

typedef struct {
    double  v_set_ref_V;          /* V, regulated bus voltage at 298.15 K       */
    double  v_temp_comp_V_per_K;  /* V/K, temp compensation (~ -0.024 V/K)      */
    double  kp;                   /* 1/V, proportional gain                     */
    double  ki;                   /* 1/(V*s), integral gain                     */
    double  integrator;           /* -, PI integrator state in [0, 1]           */
    double  duty_field;           /* -, PWM field duty in [0, 1]                */
    int32_t fault_shorted_field;  /* 1 = regulator transistor shorted (100% Df) */
    int32_t fault_open_field;     /* 1 = regulator open (0% Df, no charge)      */
} RegulatorState;

typedef struct {
    BatteryPack    batt;
    WireSpec       wire_starter;
    WireSpec       wire_alt;
    SwitchSpec     sw_starter;
    StarterElecCfg starter;
    AlternatorCfg  alt;
    RegulatorState reg;

    /* Live SI outputs */
    double  v_ocv_V;              /* V, battery open-circuit voltage            */
    double  r_batt_Ohm;           /* Ohm, total pack internal resistance        */
    double  v_bus_V;              /* V, main battery/bus terminal voltage       */
    double  v_starter_V;          /* V, voltage at starter motor terminal       */
    double  I_batt_A;             /* A, (+ charging, - discharging)             */
    double  I_starter_A;          /* A, starter motor current                   */
    double  I_alt_A;              /* A, alternator output current               */
    double  I_field_A;            /* A, alternator rotor field current          */
    double  tau_starter_Nm;       /* N*m, starter torque on crankshaft          */
    double  tau_alt_drag_Nm;      /* N*m, alternator mechanical load on crank   */
    double  P_wire_loss_W;        /* W, combined wire Joule heating             */
} ElecPowerSystem;

void   core_elec_init_default(ElecPowerSystem *sys);
double core_elec_wire_R(const WireSpec *w);
double core_elec_switch_R(const SwitchSpec *sw, int cmd, double v_coil_V);
double core_elec_batt_ocv(const BatteryPack *b);
double core_elec_batt_R(const BatteryPack *b);
void   core_elec_step(ElecPowerSystem *sys, int starter_cmd,
                      double omega_crank_rads, double I_veh_load_A, double dt_s);

#endif /* CORE_ELEC_POWER_H */
