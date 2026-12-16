#ifndef CORE_ENV_CLOCK_H
#define CORE_ENV_CLOCK_H

#include <stdint.h>

/* ============================================================================
 * Master Clock & Environment Physical Boundary — Strict SI & Decoupled Sockets
 * (m, s, ns, kg, K, Pa, m/s, m/s^2, kg/m^3, Pa*s, N*m, rad/s, W)
 * ============================================================================ */

/* --- 1. Deterministic Master Clock (Zero Float Drift) --- */
typedef struct {
    uint64_t dt_ns;          /* ns, base tick period (default 50000 = 50 us)   */
    uint32_t div_fast;       /* ticks per fast tier   (default 1   = 50 us)    */
    uint32_t div_med;        /* ticks per medium tier (default 20  = 1.0 ms)   */
    uint32_t div_slow;       /* ticks per slow tier   (default 200 = 10.0 ms)  */
    uint32_t div_1d;         /* ticks per 1D gas-dyn  (default 2   = 100 us)   */
} MasterClockCfg;

typedef struct {
    uint64_t tick;           /* current integer tick after step                */
    double   time_s;         /* s, exact tick * dt_ns * 1e-9                   */
    double   dt_fast_s;      /* s, fast tier dt                                */
    double   dt_med_s;       /* s, medium tier dt                              */
    double   dt_slow_s;      /* s, slow tier dt                                */
    double   dt_1d_s;        /* s, 1D gas-dynamics tier dt                     */
    int32_t  run_fast;       /* 1 on ticks where fast tier executes            */
    int32_t  run_med;        /* 1 on ticks where medium tier executes          */
    int32_t  run_slow;       /* 1 on ticks where slow tier executes          */
    int32_t  run_1d;         /* 1 on ticks where 1D gas-dynamics executes      */
} ClockTickFlags;

typedef struct {
    MasterClockCfg cfg;
    uint64_t       tick;
    uint64_t       cnt_fast;
    uint64_t       cnt_med;
    uint64_t       cnt_slow;
    uint64_t       cnt_1d;
    double         time_s;
} MasterClock;

/* --- 2. Environment & Dyno/Road-Load Boundary --- */
typedef enum {
    DYNO_FREE_NEUTRAL = 0,   /* Uncoupled neutral / minimal parasitic drag     */
    DYNO_CONST_TORQUE = 1,   /* Constant absorbing brake torque                */
    DYNO_SPEED_HOLD   = 2,   /* Speed-holding PI engine dynamometer            */
    DYNO_VEHICLE_ROAD = 3    /* Vehicle road-load (rolling + aero + grade)     */
} DynoMode;

typedef struct {
    /* Gravity & Atmosphere (SI) */
    double   g_ms2;              /* m/s^2, gravity (default 9.80665)           */
    double   altitude_m;         /* m, elevation above sea level               */
    double   p_sea_level_pa;     /* Pa, sea-level pressure (101325.0 Pa)       */
    double   T_sea_level_K;      /* K, ISA sea-level temp (288.15 K = 15 C)    */
    double   T_amb_override_K;   /* K, >100 K overrides ISA lapse temperature  */
    double   rel_humidity;       /* -, [0, 1] relative humidity                */

    /* Dyno & Vehicle Road-Load Boundary */
    DynoMode dyno_mode;
    int32_t  _pad0;
    double   dyno_kp_Nms_rad;    /* N*m/(rad/s), speed-hold P gain             */
    double   dyno_ki_Nm_rad;     /* N*m/rad, speed-hold I gain                 */
    double   dyno_tau_max_Nm;    /* N*m, max dyno absorber torque              */
    double   neutral_drag_Nms;   /* N*m*s/rad, neutral clutch/input drag       */

    double   veh_mass_kg;        /* kg, vehicle gross mass (e.g. 1400 kg)      */
    double   veh_c_rr;           /* -, tire rolling resistance coeff (0.012)   */
    double   veh_cd;             /* -, aerodynamic drag coeff (0.32)           */
    double   veh_area_m2;        /* m^2, frontal area (2.2 m^2)                */
    double   wheel_radius_m;     /* m, driven tire rolling radius (0.32 m)     */
    double   gear_ratio_total;   /* -, gear * final drive ratio (e.g. 4.0)     */
    double   driveline_eff;      /* -, transmission + diff efficiency (0.90)   */
    double   road_grade_rad;     /* rad, road slope (+uphill / -downhill)      */
} EnvBoundaryCfg;

/* Decoupled Socket Link — Inputs from Engine Crank & Testbench Controller */
typedef struct {
    double   omega_crank_rads;   /* rad/s, engine crankshaft speed             */
    double   dyno_torque_cmd_Nm; /* N*m, command torque (DYNO_CONST_TORQUE)    */
    double   dyno_omega_tgt_rads;/* rad/s, target speed (DYNO_SPEED_HOLD)      */
    double   wind_head_ms;       /* m/s, ambient headwind (+opposing vehicle)  */
    int32_t  clutch_engaged;     /* 1 = coupled to dyno/driveline, 0 = neutral */
    int32_t  _pad0;
} EnvSocketIn;

/* Decoupled Socket Link — Outputs to Intake, Exhaust, Cooling, Block & Crank */
typedef struct {
    double   g_ms2;              /* m/s^2, gravitational acceleration          */
    double   p_amb_pa;           /* Pa (abs), local barometric air pressure    */
    double   T_amb_K;            /* K, local ambient air temperature           */
    double   p_vapor_pa;         /* Pa, water vapor partial pressure           */
    double   rho_air_kg_m3;      /* kg/m^3, moist ambient air density          */
    double   R_air_J_kgK;        /* J/(kg*K), moist air specific gas constant  */
    double   a_sound_ms;         /* m/s, ambient acoustic speed                */
    double   mu_air_Pa_s;        /* Pa*s, Sutherland dynamic air viscosity     */
    double   o2_mass_frac;       /* -, ambient O2 mass fraction (dry ~0.2314)  */

    double   v_veh_ms;           /* m/s, vehicle ground speed                  */
    double   v_ram_air_ms;       /* m/s, radiator/intake ram-air speed         */
    double   tau_load_Nm;        /* N*m, resisting load torque on crankshaft   */
    double   P_dyno_absorb_W;    /* W, shaft power absorbed by dyno/road       */
} EnvSocketOut;

typedef struct {
    EnvBoundaryCfg cfg;
    double         dyno_integrator_Nm;
    EnvSocketOut   out;
} EnvBoundaryState;

/* Master Clock API */
void core_clock_init_default(MasterClock *clk);
void core_clock_reset(MasterClock *clk);
int  core_clock_set_1d_divider(MasterClock *clk, uint32_t div_1d);
int  core_clock_set_cfg(MasterClock *clk, const MasterClockCfg *cfg);
void core_clock_step(MasterClock *clk, ClockTickFlags *flags);

/* Environment Boundary API */
void core_env_init_default(EnvBoundaryState *st);
void core_env_compute_air(const EnvBoundaryCfg *c, EnvSocketOut *o);
void core_env_step(EnvBoundaryState *st, const EnvSocketIn *in, double dt_s);

#endif /* CORE_ENV_CLOCK_H */
