#ifndef CORE_FUEL_DELIVERY_H
#define CORE_FUEL_DELIVERY_H

#include <stdint.h>

/* ============================================================================
 * Fuel Delivery Physics Foundation — Strict SI Units & Decoupled Socket Links
 * (Pa, m^3, m^3/s, kg/m^3, Pa*s, J/kg, K, rad/s, N*m, W, V, A, s)
 * ============================================================================ */

typedef enum {
    FUEL_GASOLINE = 0,
    FUEL_DIESEL   = 1,
    FUEL_E85      = 2
} FuelType;

typedef enum {
    FUEL_SYS_PORT_EFI = 0, /* Tank -> LP Elec -> Filter -> Pipe -> Rail (~3.5 bar)   */
    FUEL_SYS_GDI      = 1, /* + Cam-driven HP Pump + SCV -> Rail (~200 bar)          */
    FUEL_SYS_CRDI     = 2  /* + Gear/Chain HP Pump + SCV -> Common Rail (~1600 bar)  */
} FuelDeliveryType;

typedef enum {
    FHP_DRV_NONE     = 0,  /* No HP pump (Port EFI)                                  */
    FHP_DRV_CAM_LOBE = 1,  /* Driven by camshaft lobe (0.5:1 crank)                  */
    FHP_DRV_TIMING   = 2,  /* Driven by timing belt/chain (0.5:1 or 1:1)             */
    FHP_DRV_GEAR     = 3,  /* Driven by front gear train                             */
    FHP_DRV_ELECTRIC = 4   /* Independent electric HP pump                           */
} FuelHpDriveType;

typedef struct {
    FuelType type;
    int32_t  _pad0;
    double   rho_kg_m3;        /* kg/m^3, fuel density                               */
    double   bulk_mod_pa;      /* Pa, isothermal bulk modulus K                      */
    double   mu_Pa_s;          /* Pa*s, dynamic viscosity                            */
    double   p_vapor_pa;       /* Pa (abs), vapor pressure (cavitation threshold)    */
    double   lhv_J_kg;         /* J/kg, lower heating value                          */
} FuelProps;

typedef struct {
    FuelDeliveryType sys_type;
    FuelHpDriveType  hp_drive_type;
    FuelProps        fuel;

    /* Tank */
    double  tank_vol_m3;       /* m^3, total tank capacity                           */
    double  tank_height_m;     /* m, max fuel column height                          */
    double  tank_level_frac;   /* -, [0, 1] fill level                               */

    /* Low-pressure lift pump (electric) */
    double  lp_Q_max_m3s;      /* m^3/s, free-flow rate at nominal voltage           */
    double  lp_p_shutoff_pa;   /* Pa (gauge), deadhead shutoff pressure              */
    double  lp_v_nom_V;        /* V, nominal voltage (12.0 V)                        */
    double  lp_I_nom_A;        /* A, nominal current draw                            */

    /* Fuel filter & supply pipe */
    double  filter_c_clean;    /* m^3, clean filter conductance factor               */
    double  filter_clog_frac;  /* -, [0, 0.999] filter media clogging                */
    double  pipe_length_m;     /* m, supply line length                              */
    double  pipe_diam_m;       /* m, supply line inner diameter                      */

    /* High-pressure pump (GDI / CRDI) */
    double  hp_drive_ratio;    /* -, omega_hp / omega_drive_socket                   */
    double  hp_drive_eff;      /* -, mechanical drive efficiency                     */
    double  hp_disp_m3_rev;    /* m^3/rev, HP pump displacement                      */
    double  hp_vol_eff;        /* -, HP pump volumetric efficiency                   */
    double  hp_mech_eff;       /* -, HP pump mechanical efficiency                   */
    double  hp_leak_G;         /* (m^3/s)/Pa, internal HP plunger leakage            */

    /* Common rail / fuel rail & pressure regulator (FPR / PRV) */
    double  rail_vol_m3;       /* m^3, rail internal volume                          */
    double  rail_p_max_pa;     /* Pa, mechanical relief safety limit                 */
    double  prv_G;             /* (m^3/s)/Pa, regulator/PRV valve conductance        */

    /* Faults */
    int32_t fault_lp_dead;
    int32_t fault_hp_drive_broken;
    int32_t fault_rail_leak;
    int32_t _pad1;
} FuelDeliveryCfg;

/* Decoupled Socket Link — Inputs from external engine/ECU/electrical modules */
typedef struct {
    double  omega_drive_rads;  /* rad/s, mechanical drive socket speed               */
    double  v_bus_V;           /* V, electrical power socket voltage                 */
    double  lp_pump_duty;      /* -, [0, 1] LP pump PWM/relay command                */
    double  scv_duty;          /* -, [0, 1] HP pump suction control valve duty       */
    double  prv_setpoint_pa;   /* Pa (gauge), target rail pressure (FPR/PRV)         */
    double  Q_inj_demand_m3s;  /* m^3/s, total injector volume flow demand           */
    double  T_fuel_K;          /* K, thermal socket fuel temperature                 */
} FuelSocketIn;

/* Decoupled Socket Link — Outputs back to crank, electrical & injector modules */
typedef struct {
    double  p_lp_pa;           /* Pa (gauge), LP pump outlet pressure                */
    double  dp_filter_pa;      /* Pa, pressure drop across fuel filter               */
    double  dp_pipe_pa;        /* Pa, pressure drop along supply pipe                */
    double  p_hp_inlet_pa;     /* Pa (gauge), feed pressure at HP pump / rail inlet  */
    double  p_rail_pa;         /* Pa (gauge), common rail / fuel rail pressure       */
    double  Q_lp_m3s;          /* m^3/s, LP pump flow                                */
    double  Q_hp_m3s;          /* m^3/s, HP pump flow into rail                      */
    double  Q_prv_return_m3s;  /* m^3/s, regulator/PRV return flow to tank           */
    double  Q_inj_actual_m3s;  /* m^3/s, actual delivered injector flow              */
    double  mdot_inj_kgs;      /* kg/s, actual fuel mass flow to injectors           */
    double  tau_drive_drag_Nm; /* N*m, HP pump drag torque on drive socket           */
    double  P_pump_mech_W;     /* W, mechanical shaft power consumed                 */
    double  I_elec_draw_A;     /* A, electrical current drawn from bus socket        */
    int32_t starved_flag;      /* 1 if tank empty, cavitation, or rail starved       */
    int32_t _pad0;
} FuelSocketOut;

typedef struct {
    FuelDeliveryCfg cfg;
    double          p_rail_pa;
    double          tank_fuel_m3;
    FuelSocketOut   out;
} FuelDeliveryState;

void core_fuel_props_init(FuelProps *fp, FuelType type);
void core_fuel_init(FuelDeliveryState *st, FuelDeliveryType sys_type, FuelType fuel_type);
void core_fuel_step(FuelDeliveryState *st, const FuelSocketIn *in, double dt_s);

#endif /* CORE_FUEL_DELIVERY_H */
