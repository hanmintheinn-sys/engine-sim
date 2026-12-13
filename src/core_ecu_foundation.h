#ifndef CORE_ECU_FOUNDATION_H
#define CORE_ECU_FOUNDATION_H

#include <stdint.h>

/* ============================================================================
 * ECU Foundation: Sync (CKP/CMP), Analog Read, Fault Diagnosis (DTC) & CPU
 * Strict SI Units (rad, rad/s, V, s) + Zero-Malloc + Decoupled Socket Links
 * ============================================================================ */

#define ECU_ADC_CHANNELS 6
#define ECU_DTC_MAX      8

typedef enum {
    ECU_ADC_MAP   = 0,
    ECU_ADC_TPS1  = 1,
    ECU_ADC_TPS2  = 2,
    ECU_ADC_CLT   = 3,
    ECU_ADC_IAT   = 4,
    ECU_ADC_VBATT = 5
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
    DTC_NONE          = 0,
    DTC_CKP_LOSS      = 1, /* P0335 Crankshaft position sync lost           */
    DTC_MAP_RANGE     = 2, /* P0106 MAP sensor out of range                 */
    DTC_CLT_RANGE     = 3, /* P0118 Coolant temp open / short               */
    DTC_IAT_RANGE     = 4, /* P0113 Intake air temp open / short            */
    DTC_TPS_CORR      = 5, /* P2135 TPS1/TPS2 correlation fault -> Limp     */
    DTC_VBATT_LOW     = 6, /* P0562 System voltage low                      */
    DTC_WDT_TIMEOUT   = 7  /* P0606 CPU watchdog reset                      */
} EcuDtcCode;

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
    int32_t      _pad0;
    double       ff_rpm;           /* Freeze-frame RPM on first confirmed   */
    double       ff_vbatt_V;       /* Freeze-frame V_batt on first confirmed*/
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
typedef struct {
    int32_t  ckp_dig;                      /* 0/1 digital CKP from Schmitt  */
    int32_t  cmp_dig;                      /* 0/1 digital CMP Hall/VR       */
    uint16_t adc_raw[ECU_ADC_CHANNELS];    /* 12-bit ADC inputs             */
    int32_t  kick_wdt;                     /* 1 = normal software WDT kick  */
    int32_t  _pad0;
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
