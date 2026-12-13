#ifndef CORE_ECU_H
#define CORE_ECU_H

#include "core_types.h"
#include "core_kin.h"

/* ============================================================================
 * Workstream D — ECU Digital Twin, Trigger, Fueling, Sensors & PID (SPEC §7)
 * ============================================================================ */

#define ECU_TBL_N      16
#define ECU_DELAY_RING 128

typedef enum {
    ECU_SYNC_NONE     = 0,
    ECU_SYNC_CRANK    = 1,
    ECU_SYNC_FULL_720 = 2
} EcuSyncState;

typedef enum {
    ECU_MODE_SI_PFI         = 0,
    ECU_MODE_CRDI_DIESEL    = 1,
    ECU_MODE_SI_GDI         = 2,
    ECU_MODE_CI_VE_ROTARY   = 3,
    ECU_MODE_CI_INLINE_PUMP = 4,
    ECU_MODE_CI_PDE_EUI     = 5
} EcuFuelMode;

#define ECU_MODE_CRDI ECU_MODE_CRDI_DIESEL
#define ECU_MODE_COUNT 6

typedef struct {
    EcuFuelMode mode;
    int32_t     is_ci;              /* 0 = SI spark, 1 = CI auto-ignition      */
    int32_t     use_wall_wetting;   /* 1 = Aquino X-tau (MPI/PFI), 0 = direct  */
    int32_t     has_pilot;          /* 1 = CRDI pilot injection pulse          */
    double      p_inj_min_pa;       /* Pa, nozzle opening / minimum pressure   */
    double      p_inj_max_pa;       /* Pa, maximum rail / cam injection press. */
    double      p_ref_pa;           /* Pa, reference P_inj for Wiebe scaling   */
    double      k_p_omega2;         /* Pa*s^2/rad^2, cam P_inj = P_nop + k*w^2 */
    double      Cd_inj;             /* -, injector discharge coefficient       */
    double      A_inj;              /* m^2, effective injector orifice area    */
    double      rho_fuel;           /* kg/m^3, liquid fuel density             */
    double      afr_st;             /* -, stoichiometric air-fuel ratio        */
    double      q_lhv_j_kg;         /* J/kg, lower heating value               */
    double      phi_smoke;          /* -, diesel smoke / SI rich clamp limit   */
    double      redline_rpm;        /* RPM, fuel-cut / governor overspeed RPM  */
    double      tau_rail_s;         /* s, 1st-order rail pressure time const   */
    double      dtheta_base_rad;    /* rad, base burn / diffusion duration     */
    double      dtheta_pre_rad;     /* rad, premixed burn duration             */
    double      m_pre;              /* -, premixed / SI Wiebe shape exponent   */
    double      m_diff;             /* -, diffusion Wiebe shape exponent       */
    double      pilot_weight;       /* -, pilot mass fraction (0 or 0.08)      */
    double      pilot_tau_factor;   /* -, main tau_id multiplier (1 or 0.45)   */
    double      pilot_dtheta_rad;   /* rad, pilot burn duration                */
    double      pilot_lead_rad;     /* rad, pilot advance before main SOC      */
    double      evap_hfg_j_kg;      /* J/kg, in-cyl evap cooling latent heat   */
} FuelSysParams;

typedef struct {
    double   m_fuel_kg;             /* kg, delivered fuel per cycle per cyl    */
    double   m_air_kg;              /* kg, trapped fresh air mass per cyl      */
    double   p_inj_pa;              /* Pa, active injection / rail pressure    */
    double   soi_rad;               /* rad, start of injection or spark timing */
    double   t_inj_s;               /* s, injector pulse width                 */
    double   ign_dwell_s;           /* s, ignition coil dwell (0.0 for all CI) */
    int32_t  pilot_active;          /* 1 if pilot pulse active (CRDI)          */
    int32_t  _pad0;
} FuelDeliveryCmd;

typedef struct {
    double x_axis[ECU_TBL_N];             /* RPM (strictly increasing)          */
    double y_axis[ECU_TBL_N];             /* MAP [Pa] (strictly increasing)     */
    double values[ECU_TBL_N * ECU_TBL_N]; /* row-major [iy * ECU_TBL_N + ix]    */
} Table2D16x16;

typedef struct {
    int    n_teeth, n_missing, n_extra, _pad0;
    double extra_slot_pos;                /* slot position for 36-2+1 (17.5)    */
    double tooth0_offset_rad;             /* rad, first physical tooth offset   */
    double cam_pulse_cyc_rad;             /* rad in [0, 4*pi), default pi (180) */
} TriggerConfig;

typedef struct {
    double       t_last_tooth, dt_last_norm, omega_interval_prev, t_mid_prev;
    double       theta_last_tooth, omega_meas;
    long long    gap_count, tooth_count, sync_loss_count;
    int          sync_state, tooth_idx, rev_half, cam_seen_this_rev;
    int          in_plus_one_half, has_prev_tooth, has_omega_prev, _pad0;
    uint32_t     flags, _pad1;
} TriggerState;

typedef struct {
    double   tau_s, x_min, x_max, x_safe;
    double   v_rail, v_op_lo, v_op_hi, v_fault_lo, v_fault_hi, noise_std;
    double   y_filt, y_meas, v_raw;
    int      initialized, fault;
} SensorChannel;

typedef struct {
    SensorChannel track1, track2;
    double        y_meas;
    int           fault, _pad0;
} DualTpsSensor;

typedef struct {
    SensorChannel map_sens, maf_sens, iat_sens, clt_sens;
    DualTpsSensor tps_sens;
    SensorChannel uego_sens, p_rail_sens, vbatt_sens;
    double        knock_peak_win, knock_last;
} EcuSensors;

typedef struct {
    double kp, ki, kd, tau_d, u_min, u_max, i_min, i_max, kaw;
    double integral, y_prev, d_filt, last_u;
    int    initialized, _pad0;
} PidController;

typedef struct {
    double Cd_inj, A_inj, rho_fuel, phi_smoke, redline_rpm, tau_rail;
} CrdiParams;

typedef struct {
    TriggerConfig trig_cfg;
    Table2D16x16  ve_table;
    Table2D16x16  spark_table;
    CrdiParams    crdi;
    FuelSysParams fuel_sys;
    double        mdot_inj_si, X_wet, tau_wet;
    double        idle_rpm, redline_rpm, redline_res_rpm;
    EcuFuelMode   fuel_mode;
    int           _pad0;
} EcuConfig;

typedef struct {
    EcuConfig       cfg;
    TriggerState    trig;
    EcuSensors      sensors;
    uint64_t        prng_state;                 /* xorshift64* deterministic seed */
    double          uego_ring[ECU_DELAY_RING];
    PidController   etc_pid, idle_pid, lambda_pid, boost_pid;
    double          m_film_cyl[KIN_MAX_CYL];
    double          m_film_obs[KIN_MAX_CYL];
    double          p_rail, tps_target, tps_actual, tps_vel;
    double          etc_duty, wg_duty, A_wg_cmd, inj_pulse_s, ign_dwell_s;
    double          fuel_trim, lambda_meas, spark_adv_rad, knock_retard_rad;
    double          m_fuel_cmd_per_cyl, m_fuel_delivered_per_cyl;
    FuelDeliveryCmd fuel_cmd;
    int             uego_head, enabled, rev_limit_active;
    uint32_t        flags;
} EcuState;

CORE_STATIC_ASSERT(sizeof(FuelSysParams)   % sizeof(double) == 0, "FuelSysParams stride");
CORE_STATIC_ASSERT(sizeof(FuelDeliveryCmd) % sizeof(double) == 0, "FuelDeliveryCmd stride");

CORE_STATIC_ASSERT(sizeof(Table2D16x16)  % sizeof(double) == 0, "Table2D16x16 stride");
CORE_STATIC_ASSERT(sizeof(TriggerState)  % sizeof(double) == 0, "TriggerState stride");
CORE_STATIC_ASSERT(sizeof(SensorChannel) % sizeof(double) == 0, "SensorChannel stride");
CORE_STATIC_ASSERT(sizeof(PidController) % sizeof(double) == 0, "PidController stride");
CORE_STATIC_ASSERT(sizeof(EcuState)      % sizeof(double) == 0, "EcuState stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(EcuState) == CORE_ALIGNOF(double), "EcuState align");
CORE_STATIC_ASSERT(offsetof(EcuState, prng_state) % sizeof(uint64_t) == 0, "PRNG align");

/* ---------- Deterministic PRNG (xorshift64*) ---------- */
uint64_t core_ecu_xorshift64s(uint64_t *state);
double   core_ecu_rand_normal(uint64_t *state);

/* ---------- 16x16 Bilinear Table Lookup & Speed-Density (§7.2.1) ---------- */
int    core_ecu_table2d_validate(const Table2D16x16 *tbl);
double core_ecu_table2d_eval(const Table2D16x16 *tbl, double x, double y);
double core_ecu_speed_density_air(double p_map, double T_iat, double V_d, double ve);

/* ---------- Trigger Wheel Synthesis & Decoder (§7.1) ---------- */
void core_ecu_trigger_init_pattern(TriggerConfig *cfg, int pattern_id);
void core_ecu_trigger_reset(TriggerState *st);
void core_ecu_trigger_on_cam(TriggerState *st);
void core_ecu_trigger_on_tooth(const TriggerConfig *cfg, TriggerState *st, double t_event);
int  core_ecu_trigger_step(const TriggerConfig *cfg, TriggerState *st,
                           double theta_prev, double theta_cur,
                           double t_prev, double dt);

/* ---------- Aquino X-Tau Wall Wetting & CRDI Fueling (§7.2.2-§7.2.3) ---------- */
double core_ecu_aquino_step(double *m_film, double mdot_inj,
                            double X, double tau_ww, double dt);
double core_ecu_aquino_compensate(double mdot_des, double m_film_obs,
                                  double X, double tau_ww);
double core_ecu_deadtime_vbatt(double v_batt);
double core_ecu_dwell_vbatt(double v_batt, EcuFuelMode mode);
void   core_ecu_crdi_fuel(const CrdiParams *crdi,
                          double m_f_req, double m_air_est, double rpm,
                          double p_rail, double p_cyl, double v_batt,
                          double afr_st_diesel,
                          double *m_f_cmd_out, double *t_inj_out,
                          uint32_t *flags_io);
double core_ecu_rail_pressure_step(double p_rail, double p_rail_tgt,
                                   double tau_rail, double dt);

/* ---------- Sensors & Knock Gate (§7.3) ---------- */
void   core_ecu_sensor_init(SensorChannel *s, double tau_s,
                            double x_min, double x_max, double x_safe,
                            double v_rail, double v_op_lo, double v_op_hi,
                            double v_fault_lo, double v_fault_hi, double noise_std);
double core_ecu_sensor_step(SensorChannel *s, double x_true, double dt,
                            uint64_t *prng_state, uint32_t *flags_io);
double core_ecu_sensor_step_voltage(SensorChannel *s, double v_forced, uint32_t *flags_io);
double core_ecu_ntc_step(SensorChannel *s, double T_true, double dt,
                         uint64_t *prng_state, uint32_t *flags_io);
double core_ecu_dual_tps_step(DualTpsSensor *tps, double tps_true, double dt,
                              uint64_t *prng_state, uint32_t *flags_io);
double core_ecu_dual_tps_check_voltages(DualTpsSensor *tps, double v1, double v2,
                                        uint32_t *flags_io);
double core_ecu_knock_gate(double theta_cyc_rad, double raw_energy);

/* ---------- Anti-Windup Filtered-Derivative PID (§7.4.2, C20) ---------- */
void   core_ecu_pid_init(PidController *pid,
                         double kp, double ki, double kd, double tau_d,
                         double u_min, double u_max, double i_min, double i_max,
                         double kaw);
void   core_ecu_pid_reset(PidController *pid);
double core_ecu_pid_step(PidController *pid, double setpoint, double meas,
                         double u_ff, double dt);

/* ---------- Universal Fuel System Defaults & Helpers (Phase 4A) ---------- */
static inline int core_ecu_is_ci_mode(EcuFuelMode mode)
{
    return (mode == ECU_MODE_CRDI_DIESEL ||
            mode == ECU_MODE_CI_VE_ROTARY ||
            mode == ECU_MODE_CI_INLINE_PUMP ||
            mode == ECU_MODE_CI_PDE_EUI) ? 1 : 0;
}

int  core_ecu_get_fuel_sys_defaults(EcuFuelMode mode, FuelSysParams *out);
void core_ecu_mech_diesel_fuel(const FuelSysParams *fs,
                               double app_pedal, double idle_rpm,
                               double rpm, double omega,
                               double p_map, double m_air_est, double p_cyl,
                               double *p_inj_out, double *m_f_cmd_out,
                               double *t_inj_out, double *soi_rad_out,
                               uint32_t *flags_io);
void core_ecu_pde_eui_fuel(const FuelSysParams *fs,
                           double m_f_req, double app_pedal,
                           double rpm, double omega,
                           double m_air_est, double p_cyl, double v_batt,
                           double *p_inj_out, double *m_f_cmd_out,
                           double *t_inj_out, double *soi_rad_out,
                           uint32_t *flags_io);

/* ---------- ECU Default Init, Safe-Boot Reset & Actuator Helpers ---------- */
void core_ecu_init_default(EcuState *ecu, EcuFuelMode mode, uint64_t seed);
void core_ecu_apply_safe_boot(EcuState *ecu);
void core_ecu_uego_push(EcuState *ecu, double lambda_in, int delay_slots);

#endif /* CORE_ECU_H */
