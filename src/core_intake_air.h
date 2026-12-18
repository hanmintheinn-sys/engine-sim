#ifndef CORE_INTAKE_AIR_H
#define CORE_INTAKE_AIR_H

#include <stdint.h>

/* ============================================================================
 * Air Intake, Filter, Pipe, Throttle, Idle Systems & Sensors Foundation
 * Strict SI Units (Pa, K, kg/s, m, m^2, m^3, V, A, Ohm, s) + Decoupled Sockets
 * ============================================================================ */

typedef enum {
    THROT_CABLE       = 0, /* Mechanical cable butterfly + TPS               */
    THROT_ETC         = 1, /* Electronic Throttle Control (DBW + Limp-Home)  */
    THROT_CARB_SLIDE  = 2, /* Carburetor venturi / slide throttle            */
    THROT_DIESEL_NONE = 3  /* Unthrottled diesel intake (full bore open)     */
} ThrottleType;

typedef enum {
    IDLE_NONE_ETC       = 0, /* Idle handled directly by ETC butterfly       */
    IDLE_IACV_STEPPER   = 1, /* 4-wire stepper motor IACV (0..max_steps)     */
    IDLE_IACV_PWM_ROTARY= 2, /* 2/3-wire rotary solenoid PWM IACV (0..1)     */
    IDLE_WAX_THERMO     = 3, /* Coolant-heated wax fast-idle thermo valve    */
    IDLE_AIR_SCREW      = 4  /* Fixed manual idle air bypass screw           */
} IdleSysType;

typedef enum {
    FAL_PORT_EFI = 0, /* Port EFI (MAF/MAP -> ECU injector socket)           */
    FAL_GDI      = 1, /* Gasoline Direct Injection                           */
    FAL_CRDI     = 2, /* Diesel Common Rail (MAF/MAP -> smoke limit)         */
    FAL_CARB     = 3  /* Carburetor (venturi dP -> mechanical fuel jet)      */
} FuelAirLinkType;

typedef struct {
    ThrottleType    throt_type;
    IdleSysType     idle_type;
    FuelAirLinkType fuel_link_type;
    int32_t         _pad0;

    /* Air filter & intake pipe (SI) */
    double  filter_k_clean;      /* Pa/(kg/s)^2, clean filter pressure loss  */
    double  filter_clog_frac;    /* -, [0, 0.99] filter media clogging       */
    double  pipe_k_loss;         /* Pa/(kg/s)^2, intake duct/pipe loss coeff */

    /* Throttle body geometry & ETC dynamics */
    double  throt_diam_m;        /* m, throttle bore diameter (e.g. 0.060 m) */
    double  throt_cd;            /* -, discharge coefficient (~0.72)         */
    double  throt_min_deg;       /* deg, closed mechanical stop (~2.0 deg)   */
    double  throt_max_deg;       /* deg, WOT angle (90.0 deg)                */
    double  etc_limp_deg;        /* deg, spring limp-home angle (~7.0 deg)   */
    double  etc_tau_s;           /* s, legacy field, unused by 2nd-order ETC */
    /* ETC geared DC servo, normalized theta in [0,1] over [min,max] deg:
     * J*th'' + b*th' + k*(th-th_limp) = Km*u, u = signed H-bridge duty.
     * [ASSUMED: J from legacy servo; b gives zeta~0.91; k/Km=0.35 so WOT
     *  hold duty ~0.33 at 13.5 V, typical ETC hold-current range] */
    double  etc_J;               /* kg*m^2 equiv, reflected inertia (norm)   */
    double  etc_b;               /* N*m*s/rad equiv, damping (norm)          */
    double  etc_k;               /* N*m/rad equiv, return-spring rate (norm) */
    double  etc_Km;              /* N*m equiv per unit duty @13.5 V (norm)   */

    /* Idle Air Control (IACV / Wax / Screw) */
    int32_t iacv_max_steps;      /* steps, stepper full-open (e.g. 200)      */
    int32_t _pad1;
    double  iacv_area_max_m2;    /* m^2, max idle bypass area (e.g. 1.2e-4)  */
    double  iacv_cd;             /* -, idle bypass discharge coeff (~0.68)   */
    double  wax_T_cold_K;        /* K, wax valve full-open temp (~283.15 K)  */
    double  wax_T_hot_K;         /* K, wax valve closed temp (~348.15 K)     */
    double  screw_area_m2;       /* m^2, manual idle screw fixed area        */

    /* Intake manifold plenum */
    double  man_vol_m3;          /* m^3, intake manifold volume (0.0035 m^3) */
    double  map_p_min_pa;        /* Pa, MAP sensor 0.5V floor (10 kPa)       */
    double  map_p_max_pa;        /* Pa, MAP sensor 4.5V ceiling (250 kPa)    */

    /* Faults */
    double  fault_vac_leak_m2;   /* m^2, post-throttle unmetered vacuum leak */
    int32_t fault_etc_limp;      /* 1 = ETC motor power lost (limp-home)     */
    int32_t fault_iacv_stuck_0;  /* 1 = IACV stuck closed                    */
    int32_t fault_maf_open;      /* 1 = MAF sensor wire open (0.0 V)         */
    int32_t _pad2;
} IntakeAirCfg;

/* Decoupled Socket Link — Inputs from Ambient, ECU, Coolant & Engine Core */
typedef struct {
    double  p_amb_pa;            /* Pa (abs), ambient / post-intercooler P   */
    double  T_amb_K;             /* K, ambient / intake air temperature      */
    double  T_coolant_K;         /* K, coolant temp (for wax thermo valve)   */
    double  v_bus_V;             /* V, electrical bus supply voltage         */
    double  throttle_cmd;        /* cable/carb: [0,1] position; ETC: [-1,1]
                                    signed H-bridge duty (post-harness)     */
    double  iacv_cmd;            /* -, [0, 1] PWM duty or normalized steps   */
    double  mdot_eng_demand_kgs; /* kg/s, engine cylinder pumping demand     */
} IntakeSocketIn;

/* Decoupled Socket Link — Outputs to Engine Core, ECU & Fuel Delivery */
typedef struct {
    double  p_post_filter_pa;    /* Pa (abs), pressure after air filter      */
    double  p_pre_throt_pa;      /* Pa (abs), pressure before throttle body  */
    double  p_man_pa;            /* Pa (abs), intake manifold pressure (MAP) */
    double  dp_filter_pa;        /* Pa, pressure drop across air filter      */
    double  dp_pipe_pa;          /* Pa, pressure drop along intake pipe      */
    double  dp_venturi_pa;       /* Pa, carb venturi signal (if FAL_CARB)    */

    double  throt_angle_deg;     /* deg, actual throttle butterfly angle     */
    double  throt_frac;          /* -, [0,1] normalized butterfly position   */
    double  throt_vel_frac_s;    /* 1/s, butterfly angular velocity (norm)   */
    double  etc_u_eff;           /* -, duty actually applied to ETC motor     */
    double  A_throt_eff_m2;      /* m^2, effective throttle flow area        */
    double  A_idle_eff_m2;       /* m^2, effective idle bypass flow area     */

    double  mdot_maf_kgs;        /* kg/s, metered air flow through filter/MAF*/
    double  mdot_throt_kgs;      /* kg/s, air flow through throttle plate    */
    double  mdot_idle_kgs;       /* kg/s, air flow through idle bypass       */
    double  mdot_leak_kgs;       /* kg/s, unmetered vacuum leak air flow     */
    double  mdot_total_in_kgs;   /* kg/s, total air entering manifold        */

    /* Sensor electrical socket outputs (0..5 V standard automotive) */
    double  v_maf_V;             /* V, hot-wire MAF sensor output            */
    double  v_map_V;             /* V, MAP sensor output                     */
    double  v_tps1_V;            /* V, primary TPS (0.5 -> 4.5 V)            */
    double  v_tps2_V;            /* V, redundant TPS (4.5 -> 0.5 V)          */
    double  v_iat_V;             /* V, NTC IAT voltage divider output        */
    double  I_act_draw_A;        /* A, ETC + IACV actuator current draw      */
} IntakeSocketOut;

typedef struct {
    IntakeAirCfg    cfg;
    double          p_man_pa;
    double          throt_angle_deg;
    double          throt_frac;      /* -, ETC servo state theta [0,1]       */
    double          throt_vel_frac_s;/* 1/s, ETC servo state theta'          */
    IntakeSocketOut out;
} IntakeAirState;

void   core_intake_init(IntakeAirState *st, ThrottleType throt, IdleSysType idle,
                        FuelAirLinkType fuel_link);
double core_intake_orifice_mdot(double cd, double area_m2, double p_up_pa,
                                double T_up_K, double p_dn_pa);
void   core_intake_step(IntakeAirState *st, const IntakeSocketIn *in, double dt_s);

#endif /* CORE_INTAKE_AIR_H */
