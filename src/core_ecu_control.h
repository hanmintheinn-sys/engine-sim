#ifndef CORE_ECU_CONTROL_H
#define CORE_ECU_CONTROL_H

#include <stdint.h>

/* ============================================================================
 * Virtual ECU Control Strategy Layer — Strict SI Units & Decoupled Sockets
 * (Pa, K, V, s, kg, kg/s, m^3, rad/s, deg) | Zero-Malloc C99
 * ============================================================================ */

#define ECUC_MAX_RPM_BINS   16
#define ECUC_MAX_LOAD_BINS  16
#define ECUC_MAX_VBAT_BINS  8

#define ECUC_RPM_BINS       6
#define ECUC_LOAD_BINS      5
#define ECUC_VBAT_BINS      5

typedef enum {
    ECUC_ENG_SI_GASOLINE = 0,
    ECUC_ENG_CI_DIESEL   = 1
} EcuCtrlEngineType;

typedef struct {
    EcuCtrlEngineType eng_type;
    int32_t           n_cyl;
    int32_t           n_rpm_bins;
    int32_t           n_load_bins;
    int32_t           n_vbat_bins;
    int32_t           _pad_bins;

    /* Engine & injector calibration (SI) */
    double  V_cyl_disp_m3;        /* m^3, single-cylinder displacement        */
    double  afr_stoich;           /* -, 14.7 (Gasoline) / 14.5 (Diesel)       */
    double  inj_flow_ref_kgs;     /* kg/s, injector flow at p_rail_ref_pa     */
    double  p_rail_ref_pa;        /* Pa, reference rail pressure for flow     */

    /* 2D Lookup Axes & Maps (variable active bins up to 16x16) */
    double  rpm_axis[ECUC_MAX_RPM_BINS];
    double  load_axis_pa[ECUC_MAX_LOAD_BINS];
    double  ve_map[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS];      /* -, [0..1.5] */
    double  ign_adv_map[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS]; /* deg BTDC    */

    /* 1D Battery Voltage Tables (Dwell & Injector Dead-Time, up to 8 bins) */
    double  vbat_axis_V[ECUC_MAX_VBAT_BINS];
    double  dwell_table_s[ECUC_MAX_VBAT_BINS];              /* s                 */
    double  inj_dead_table_s[ECUC_MAX_VBAT_BINS];           /* s                 */

    /* Knock control */
    double  knock_retard_step_deg;/* deg, retard step on knock event          */
    double  knock_retard_max_deg; /* deg, max authority retard                */
    double  knock_recovery_deg_s; /* deg/s, recovery rate when knock-free     */

    /* O2 Closed-Loop STFT / LTFT */
    double  kp_stft;              /* -, STFT proportional gain                */
    double  ki_stft;              /* 1/s, STFT integral gain                  */
    double  k_ltft_learn;         /* 1/s, LTFT slow adaptation rate           */
    double  stft_limit;           /* -, +/-0.25 max STFT                      */
    double  ltft_limit;           /* -, +/-0.20 max LTFT                      */
    double  T_clt_cl_min_K;       /* K, min coolant temp for closed-loop O2   */

    /* Idle Speed PID */
    double  idle_rpm_warm;        /* RPM, warm idle target (e.g. 800)         */
    double  idle_rpm_cold;        /* RPM, cold fast-idle target (e.g. 1200)   */
    double  idle_base_duty;       /* -, feedforward idle opening              */
    double  kp_idle;              /* 1/RPM                                    */
    double  ki_idle;              /* 1/(RPM*s)                                */
    double  kd_idle;              /* s/RPM                                    */

    /* Turbo Wastegate PID (wg_cmd: 0=closed/max boost, 1=open/bleed) */
    double  p_boost_max_pa;       /* Pa (abs), WOT boost target               */
    double  kp_wg_per_pa;         /* 1/Pa                                     */
    double  ki_wg_per_pas;        /* 1/(Pa*s)                                 */

    /* CRDI SCV Rail Pressure PID */
    double  p_rail_min_pa;        /* Pa, idle rail target (e.g. 350 bar)      */
    double  p_rail_max_pa;        /* Pa, WOT rail target (e.g. 1600 bar)      */
    double  kp_scv_per_pa;        /* 1/Pa                                     */
    double  ki_scv_per_pas;       /* 1/(Pa*s)                                 */

    /* Rev Limit & Limp-Home Derate Limits */
    double  rpm_rev_limit;        /* RPM, normal fuel/spark cut               */
    double  rpm_rev_hyst;         /* RPM, rev-limit recovery hysteresis       */
    double  limp_rpm_limit;       /* RPM, limp-home RPM ceiling (2500)        */
    double  limp_etc_max;         /* -, limp-home throttle ceiling (0.25)     */
    double  limp_boost_max_pa;    /* Pa (abs), limp-home boost cap (1.15 bar) */
    double  limp_rail_max_pa;     /* Pa, limp-home CRDI rail cap (600 bar)    */

    /* ETC position servo PID (feedback = decoded TPS fraction) */
    double  etc_kp;               /* duty per unit position error             */
    double  etc_ki;               /* duty per (unit error * s)                */
    double  etc_kd;               /* duty per (unit/s) TPS velocity           */
    double  etc_ff_per_frac;      /* duty feedforward per unit theta (k/Km)   */
    double  etc_theta_limp;       /* -, spring limp position fraction         */

    /* X-tau wall-wetting transient compensation (PFI only; 0 = off).
     * ECU-side Aquino inverse + film observer, mirroring legacy path:
     * mdot_inj = (mdot_des - m_film_obs/tau) / (1 - X). Without it the
     * plant film (M10) makes every tip-in run lean (lambda ~1.4). */
    double  ww_x;                 /* -, fraction of injected fuel to film     */
    double  ww_tau_s;             /* s, film evaporation time constant        */

    /* ECU NVM Crank / Cylinder Firing Geometry Calibration */
    double  ckp_tdc_offset_deg;   /* deg, CKP gap-to-Cyl0-TDC NVM offset      */
    double  fire_offset_deg[16];  /* deg [0, 720), per-cyl firing offsets     */
} EcuCtrlCfg;

/* Decoupled Socket Link — Inputs from ECU Foundation & Sensors */
typedef struct {
    int32_t sync_ok;              /* 1 = CKP/CMP synchronized                 */
    int32_t limp_home_in;         /* 1 = critical fault from ecu_foundation   */
    int32_t knock_detected;       /* 1 = knock event from knock processor     */
    int32_t key_crank;            /* 1 = ignition key in CRANK position       */
    double  rpm;                  /* RPM, decoded engine speed                */
    double  pedal_frac;           /* -, [0, 1] accelerator pedal position     */
    double  p_map_pa;             /* Pa (abs), intake manifold pressure       */
    double  T_iat_K;              /* K, intake air temperature                */
    double  T_clt_K;              /* K, coolant temperature                   */
    double  v_batt_V;             /* V, battery bus voltage                   */
    double  lambda_meas;          /* -, wideband O2 measured lambda           */
    double  p_boost_pa;           /* Pa (abs), compressor outlet pressure     */
    double  p_rail_pa;            /* Pa (gauge), fuel rail pressure           */
    double  tps_frac;             /* -, [0,1] decoded TPS1 position feedback  */
    int32_t tps_valid;            /* 1 = TPS1/2 correlation + range plausible */
} EcuCtrlSocketIn;

/* Decoupled Socket Link — Outputs to Engine Actuators / Harness */
typedef struct {
    double  ve_est;               /* -, interpolated volumetric efficiency    */
    double  m_air_cyl_kg;         /* kg, estimated trapped air mass per cyl   */
    double  lambda_target;        /* -, commanded equivalence ratio           */
    double  m_fuel_cmd_kg;        /* kg, commanded fuel mass per cyl/cycle    */
    double  inj_pw_s;             /* s, injector pulse width (incl dead-time) */
    double  ign_adv_deg;          /* deg BTDC, final spark advance            */
    double  dwell_s;              /* s, battery-compensated coil dwell time   */
    double  knock_retard_deg;     /* deg, active knock retard                 */
    double  stft;                 /* -, short-term fuel trim [-0.25, +0.25]   */
    double  ltft;                 /* -, long-term fuel trim  [-0.20, +0.20]   */
    double  idle_rpm_target;      /* RPM, active idle speed target            */
    double  etc_cmd;              /* -, [0, 1] ETC target position (slewed)   */
    double  etc_duty;             /* -, [-1,1] signed H-bridge duty to motor  */
    double  etc_err;              /* -, target - TPS feedback                 */
    double  pedal_est_frac;       /* -, [0,1] APP-decoded pedal (post-derate) */
    double  tps_meas_frac;        /* -, [0,1] TPS feedback as seen by ECU     */
    double  iacv_cmd;             /* -, [0, 1] idle air bypass valve command  */
    double  p_boost_tgt_pa;       /* Pa (abs), target boost pressure          */
    double  wg_cmd;               /* -, [0, 1] wastegate duty (1=open)        */
    double  egr_cmd;              /* -, [0, 1] EGR valve opening schedule      */
    double  p_rail_tgt_pa;        /* Pa (gauge), target CRDI/GDI rail press   */
    double  scv_duty;             /* -, [0, 1] HP pump SCV command            */
    double  prv_setpoint_pa;      /* Pa (gauge), rail PRV relief setpoint     */
    double  lp_pump_duty;         /* -, [0, 1] low-pressure fuel lift pump    */
    int32_t closed_loop_active;   /* 1 if O2 closed-loop trim is active       */
    int32_t spark_enable;         /* 1 if spark firing permitted              */
    int32_t rev_limit_active;     /* 1 if rev limiter fuel/spark cut active   */
    int32_t limp_active;          /* 1 if limp-home derating active           */
} EcuCtrlSocketOut;

typedef struct {
    EcuCtrlCfg       cfg;
    double           stft_i;
    double           ltft;
    double           knock_retard_deg;
    double           idle_i;
    double           idle_prev_err;
    double           wg_i;
    double           scv_i;
    double           etc_i;
    double           etc_target_slewed;
    double           etc_prev_tps;
    double           etc_vel_est;
    double           m_film_obs_kg; /* ECU estimate of port film per cyl     */
    int32_t          rev_cut_latched;
    int32_t          _pad0;
    EcuCtrlSocketOut out;
} EcuCtrlState;

void   core_ecuc_init(EcuCtrlState *st, EcuCtrlEngineType eng_type);
int    core_ecuc_validate_cfg(const EcuCtrlCfg *cfg);
double core_ecuc_lookup_1d(const double *ax, const double *tbl, int n, double x);
double core_ecuc_lookup_2d_n(const double *ax_y, int n_y,
                             const double *ax_x, int n_x,
                             const double tbl[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS],
                             double y, double x);
double core_ecuc_lookup_2d(const double *ax_y, const double *ax_x,
                           const double tbl[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS],
                           double y, double x);
void   core_ecuc_step(EcuCtrlState *st, const EcuCtrlSocketIn *in, double dt_s);

#endif /* CORE_ECU_CONTROL_H */
