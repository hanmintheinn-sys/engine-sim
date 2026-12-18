#ifndef CORE_ECU_FOUNDATION_H
#define CORE_ECU_FOUNDATION_H

#include <stdint.h>

/* ============================================================================
 * ECU Foundation: Sync (CKP/CMP), Analog Read, Fault Diagnosis (DTC) & CPU
 * Strict SI Units (rad, rad/s, V, s) + Zero-Malloc + Decoupled Socket Links
 * ============================================================================ */

#define ECU_ADC_CHANNELS 14
#define ECU_DTC_MAX      18

typedef enum {
    ECU_ADC_MAP     = 0,
    ECU_ADC_TPS1    = 1,
    ECU_ADC_TPS2    = 2,
    ECU_ADC_CLT     = 3,
    ECU_ADC_IAT     = 4,
    ECU_ADC_VBATT   = 5,
    ECU_ADC_O2      = 6,
    ECU_ADC_OIL_P   = 7,
    ECU_ADC_RAIL_P  = 8,
    ECU_ADC_BOOST_P = 9,
    ECU_ADC_DPF_DP  = 10,
    ECU_ADC_APP1    = 11,
    ECU_ADC_APP2    = 12,
    ECU_ADC_KNOCK   = 13
} EcuAdcId;

#ifndef CORE_ECU_H
typedef enum {
    ECU_SYNC_NONE     = 0, /* No crank signal / lost sync                   */
    ECU_SYNC_CRANK    = 1, /* Missing tooth found (360 deg crank lock)      */
    ECU_SYNC_FULL_720 = 2  /* CMP phase locked (720 deg sequential 4-stroke)*/
} EcuSyncMode;
#else
typedef EcuSyncState EcuSyncMode;
#endif

typedef enum {
    DTC_NONE           = 0,
    DTC_CKP_LOSS       = 1,  /* P0335 Crankshaft position sync lost           */
    DTC_MAP_RANGE      = 2,  /* P0106/107/108 MAP sensor out of range         */
    DTC_CLT_RANGE      = 3,  /* P0117/118 Coolant temp open / short           */
    DTC_IAT_RANGE      = 4,  /* P0112/113 Intake air temp open / short        */
    DTC_TPS_CORR       = 5,  /* P2135/122/123 TPS1/TPS2 correlation -> Limp   */
    DTC_VBATT_LOW      = 6,  /* P0562 System voltage low                      */
    DTC_WDT_TIMEOUT    = 7,  /* P0606 CPU watchdog reset                      */
    DTC_CMP_LOSS       = 8,  /* P0340 CMP sensor wire fault / signal loss     */
    DTC_CAM_CRANK_CORR = 9,  /* P0016 Cam/Crank correlation phase error       */
    DTC_O2_FAULT       = 10, /* P0130/P0134 O2 sensor open / out of range     */
    DTC_RAIL_PRESS_LOW = 11, /* P0087 Fuel rail pressure below target         */
    DTC_OIL_PRESS_LOW  = 12, /* P0524 Oil pressure below threshold -> Limp    */
    DTC_CLT_OVERTEMP   = 13, /* P0217 Coolant over-temperature -> Limp        */
    DTC_OVERBOOST      = 14, /* P0234 Sustained turbo overboost -> Limp       */
    DTC_IGN_PRIMARY    = 15, /* P0351 Ignition coil primary open / short      */
    DTC_INJ_CIRCUIT    = 16, /* P0201 Injector circuit open / short           */
    DTC_DPF_CLOGGED    = 17  /* P2002 Diesel DPF blockage                     */
} EcuDtcCode;

/* Optional extended runtime diagnostic enables on EcuSocketIn (0 = disabled) */
enum {
    ECU_DIAG_EN_O2       = (1u << 0),
    ECU_DIAG_EN_RAIL     = (1u << 1),
    ECU_DIAG_EN_OIL      = (1u << 2),
    ECU_DIAG_EN_OVERHEAT = (1u << 3),
    ECU_DIAG_EN_BOOST    = (1u << 4),
    ECU_DIAG_EN_IGN      = (1u << 5),
    ECU_DIAG_EN_INJ      = (1u << 6),
    ECU_DIAG_EN_DPF      = (1u << 7),
    ECU_DIAG_EN_APP      = (1u << 8)
};

typedef enum {
    DTC_ST_INACTIVE  = 0,
    DTC_ST_PENDING   = 1,
    DTC_ST_CONFIRMED = 2
} EcuDtcStatus;

typedef struct {
    int32_t teeth_total;       /* e.g. 60 for 60-2 wheel                    */
    int32_t teeth_missing;     /* e.g. 2 for 60-2 wheel                     */
    double  gap_ratio_thresh;  /* e.g. 1.8x previous tooth period           */
    double  sync_timeout_s;    /* s, max silence before loss of sync        */
    double  adc_vref_V;        /* V, ADC reference (5.0 V)                  */
    double  adc_alpha;         /* -, IIR LPF coeff in (0, 1]                */
    double  wdt_timeout_s;     /* s, CPU watchdog timeout (e.g. 0.050 s)    */
    int32_t dtc_confirm_cnt;   /* consecutive fault ticks to confirm DTC    */
    int32_t _pad0;
    double  cmp_ref_rise_deg;  /* deg crank [0, 720), expected CMP rise (<0 disables) */
    double  cmp_corr_tol_deg;  /* deg crank, max phase error before P0016   */
    double  oil_min_diag_pa;   /* Pa, minimum oil pressure threshold (75000)*/
    double  t_overheat_diag_K; /* K, coolant overheat DTC threshold (383.15)*/
    double  p_overboost_diag_pa;/* Pa, overboost DTC threshold (235000)     */
    double  p_rail_sens_max_pa;/* Pa, rail transducer 4.5V full-scale       */
    double  dpf_k_clean_diag;  /* Pa/(kg/s)^2, clean DPF expected dP coeff  */
} EcuCfg;

typedef struct {
    uint16_t raw_12bit;        /* 0..4095 raw ADC count                     */
    uint16_t _pad0;
    int32_t  fault_range;      /* 1 if out of [v_min, v_max]                */
    double   v_min_V;          /* V, lower plausibility bound               */
    double   v_max_V;          /* V, upper plausibility bound               */
    double   v_raw_V;          /* V, instantaneous converted voltage        */
    double   v_filt_V;         /* V, digitally filtered voltage             */
} EcuAdcChannel;

typedef struct {
    EcuSyncMode mode;
    int32_t     tooth_idx;         /* 0 .. (teeth_total - teeth_missing - 1)*/
    int32_t     cycle_half;        /* 0 = 0..360 deg, 1 = 360..720 deg      */
    int32_t     prev_ckp_level;
    double      last_edge_t_s;     /* s, timestamp of last CKP rising edge  */
    double      prev_dt_tooth_s;   /* s, previous tooth-to-tooth period     */
    double      omega_crank_rads;  /* rad/s, decoded crank angular speed    */
    double      rpm;               /* rev/min, decoded engine speed         */
    double      crank_angle_deg;   /* deg, [0, 720) synchronized angle      */
} EcuFndSyncState;

#ifndef CORE_ECU_H
typedef EcuFndSyncState EcuSyncState;
#endif

typedef struct {
    EcuDtcStatus status[ECU_DTC_MAX];
    int32_t      debounce[ECU_DTC_MAX];
    int32_t      active_count;
    int32_t      mil_on;           /* 1 = Check Engine Light ON             */
    int32_t      limp_home;        /* 1 = Critical fault limp-home active   */
    int32_t      prev_cmp_level;
    int32_t      cmp_phase_fault;
    int32_t      _pad0;
    double       ff_rpm;           /* Freeze-frame RPM on first confirmed   */
    double       ff_vbatt_V;       /* Freeze-frame V_batt on first confirmed*/
    double       cmp_silent_deg;   /* Crank degrees since last CMP transition */
    double       run_time_s;       /* Post-start steady run timer [s]       */
    /* DBW plausibility detail (all confirm as DTC_TPS_CORR, P2135 family;
     * ECU_DTC_MAX=18 is a wire-protocol invariant, no new code added) */
    int32_t      app_fault;        /* APP1/2 range/correlation fault now    */
    int32_t      tps_fault;        /* TPS1/2 range/correlation fault now    */
    int32_t      etc_stuck_fault;  /* ETC target vs TPS tracking fault      */
    int32_t      etc_stuck_cnt;    /* 10 ms ticks of sustained tracking err */
} EcuDiagState;

typedef struct {
    double   sim_time_s;
    double   acc_10ms_s;
    double   acc_100ms_s;
    double   wdt_timer_s;
    uint32_t cnt_1ms;
    uint32_t cnt_10ms;
    uint32_t cnt_100ms;
    int32_t  wdt_reset_flag;
    double   cpu_load_frac;        /* -, estimated CPU utilization [0, 1]   */
} EcuCpuState;

/* Decoupled Socket Link — Inputs from Hardware/Sensor Sockets */
/* Decoupled Socket Link — Pure Electrical / ADC & ECU-Internal Inputs */
typedef struct {
    int32_t  ckp_dig;                      /* 0/1 digital CKP from Schmitt     */
    int32_t  cmp_dig;                      /* 0/1 digital CMP Hall/VR          */
    uint16_t adc_raw[ECU_ADC_CHANNELS];    /* 12-bit ADC inputs                */
    int32_t  kick_wdt;                     /* 1 = normal software WDT kick     */
    uint32_t diag_en_mask;                 /* Bitmask of ECU_DIAG_EN_*         */
    int32_t  is_diesel;                    /* 1 = CI diesel, 0 = SI gasoline   */
    int32_t  ign_shunt_fault;              /* 1 = ECU low-side IGBT shunt fault*/
    int32_t  inj_shunt_fault;              /* 1 = ECU inj driver shunt fault   */
    double   v_ign_shunt_V;                /* V, ECU coil low-side shunt sense */
    double   v_inj_shunt_V;                /* V, ECU injector driver sense     */
    double   p_rail_tgt_pa;                /* Pa, ECU internal rail setpoint   */
    double   mdot_exh_est_kgs;             /* kg/s, ECU speed-density flow est */
    double   etc_target_frac;              /* -, ECU internal ETC target [0,1] */
    double   etc_duty_cmd;                 /* -, ECU internal signed ETC duty  */
} EcuSocketIn;

/* Decoupled Socket Link — Outputs to Actuators / Telemetry / OBD */
typedef struct {
    EcuSyncMode sync_mode;
    int32_t     mil_on;
    int32_t     limp_home;
    int32_t     dtc_active_count;
    double      rpm;
    double      crank_angle_deg;
    double      v_filt_V[ECU_ADC_CHANNELS];
    int32_t     wdt_reset_flag;
    int32_t     _pad0;
} EcuSocketOut;

typedef struct {
    EcuCfg          cfg;
    EcuFndSyncState sync;
    EcuAdcChannel   adc[ECU_ADC_CHANNELS];
    EcuDiagState    diag;
    EcuCpuState     cpu;
    EcuSocketOut    out;
} EcuFoundationState;

void core_ecuf_init_default(EcuFoundationState *st);
#ifndef CORE_ECU_H
#define core_ecu_init_default core_ecuf_init_default
#endif
void core_ecu_clear_dtcs(EcuFoundationState *st);
void core_ecu_step(EcuFoundationState *st, const EcuSocketIn *in, double dt_s);

#endif /* CORE_ECU_FOUNDATION_H */
