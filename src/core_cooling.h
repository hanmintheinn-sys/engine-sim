#ifndef CORE_COOLING_H
#define CORE_COOLING_H

#include <stdint.h>

/* ============================================================================
 * Engine Cooling System — Strict SI Units
 * (K, Pa, m^3/s, kg, J/(kg*K), W, W/K, rad/s, N*m, m/s, s)
 * ============================================================================ */

typedef enum {
    WP_DRV_BELT        = 0, /* Serpentine accessory belt drive              */
    WP_DRV_TIMING_BELT = 1, /* Timing belt / chain driven water pump        */
    WP_DRV_GEAR        = 2, /* Direct gear driven water pump                */
    WP_DRV_ELECTRIC    = 3  /* Electric water pump (independent of crank)   */
} CoolPumpDriveType;

typedef struct {
    /* Water pump drive link & hydraulic parameters */
    CoolPumpDriveType drive_type;
    int32_t           fault_drive_broken;     /* 1 = belt/shaft broken       */
    double            drive_ratio;            /* -, omega_pump / omega_crank */
    double            drive_eff;              /* -, mechanical drive eff     */
    double            elec_max_omega_rads;    /* rad/s, max speed if elec    */
    double            k_flow_m3_per_rad;      /* m^3/rad, Q = k_flow * omega */
    double            k_torque_Nms2_per_rad2; /* N*m/(rad/s)^2, T = k * w^2  */

    /* Wax thermostat parameters */
    double            T_thermo_crack_K;       /* K, opening start (~355.15K) */
    double            T_thermo_full_K;        /* K, fully open (~368.15K)    */
    double            bypass_leak_frac;       /* -, small bleed (~0.02)      */
    int32_t           fault_thermo_stuck_closed;
    int32_t           fault_thermo_stuck_open;

    /* Radiator & electric fan parameters */
    double            UA_rad_base_W_per_K;    /* W/K, natural convection UA  */
    double            k_rad_air_W_per_Kms;    /* W/(K*(m/s)), airflow UA     */
    double            v_fan_max_ms;           /* m/s, max fan air velocity   */
    double            T_fan_on_K;             /* K, fan ramp start (~368.15) */
    double            T_fan_full_K;           /* K, fan 100% duty (~375.15)  */
    int32_t           fault_fan_failed;       /* 1 = electric fan dead       */
    int32_t           fault_cap_leak;         /* 1 = radiator cap 0 Pa gauge */

    /* Coolant thermal mass & pressure cap */
    double            rho_coolant_kg_m3;      /* kg/m^3, 50/50 mix (~1040)   */
    double            cp_coolant_J_kgK;       /* J/(kg*K), 50/50 mix (~3800) */
    double            m_eng_coolant_kg;       /* kg, engine jacket mass      */
    double            m_rad_coolant_kg;       /* kg, radiator core mass      */
    double            p_cap_gauge_pa;         /* Pa (gauge), cap (~1.1e5 Pa) */
    double            T_overheat_K;           /* K, overheat warning (383.15)*/
} CoolingCfg;

typedef struct {
    CoolingCfg cfg;
    /* Live SI state & telemetry */
    double     T_eng_K;           /* K, engine coolant jacket temperature    */
    double     T_rad_K;           /* K, radiator core coolant temperature    */
    double     T_boil_K;          /* K, current boiling point at cap press   */
    double     omega_pump_rads;   /* rad/s, water pump shaft speed           */
    double     Q_pump_m3s;        /* m^3/s, total pump coolant flow          */
    double     Q_rad_m3s;         /* m^3/s, coolant flow through radiator    */
    double     thermo_open_frac;  /* -, wax thermostat opening [0, 1]        */
    double     fan_duty;          /* -, electric fan PWM duty [0, 1]         */
    double     Q_rad_reject_W;    /* W, heat rejected by radiator to air     */
    double     tau_crank_drag_Nm; /* N*m, pump mechanical drag on crankshaft */
    double     P_pump_mech_W;     /* W, mechanical shaft power               */
    int32_t    overheat_flag;     /* 1 if T_eng_K >= T_overheat_K            */
    int32_t    boiling_flag;      /* 1 if T_eng_K >= T_boil_K                */
} CoolingState;

void   core_cooling_init(CoolingState *st, CoolPumpDriveType drv, double T_init_K);
double core_cooling_boil_temp(double p_gauge_pa);
void   core_cooling_step(CoolingState *st, double omega_crank_rads,
                         double elec_pump_duty, double Q_eng_heat_W,
                         double v_veh_ms, double T_amb_K, double dt_s);

#endif /* CORE_COOLING_H */
