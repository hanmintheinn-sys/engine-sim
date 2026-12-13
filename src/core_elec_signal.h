#ifndef CORE_ELEC_SIGNAL_H
#define CORE_ELEC_SIGNAL_H

#include <stdint.h>

/* ============================================================================
 * Electrical Signal Conditioning, Sensors, Harness & Boost Injector Foundation
 * Strict SI Units (V, A, Ohm, H, F, C, K, m, m^2, rad/s, s) + Decoupled Sockets
 * ============================================================================ */

/* 1. Wire Harness RC + Fault Model */
typedef struct {
    double  length_m;         /* m, conductor length                           */
    double  area_m2;          /* m^2, conductor cross-section                  */
    double  c_stray_F;        /* F, line-to-ground stray capacitance           */
    double  T_wire_K;         /* K, harness temperature                        */
    int32_t fault_open;       /* 1 = broken wire (open circuit)                */
    int32_t fault_short_gnd;  /* 1 = shorted to chassis ground                 */
} SignalHarnessCfg;

/* 2. Variable Reluctance (VR) Coil Physics */
typedef struct {
    double  L_coil_H;         /* H, VR pickup coil inductance (e.g. 0.15 H)    */
    double  R_coil_Ohm;       /* Ohm, VR coil DC resistance (e.g. 1200 Ohm)    */
    double  R_load_Ohm;       /* Ohm, ECU differential input load (10 kOhm)    */
    double  k_flux_Vs;        /* V*s/rad, peak flux-linkage factor at ref gap  */
    double  airgap_ref_m;     /* m, reference airgap (0.001 m)                 */
    double  airgap_m;         /* m, actual sensor-to-tooth airgap              */
    int32_t fault_open;       /* 1 = open VR coil                              */
    int32_t _pad0;
} VrCoilCfg;

typedef struct {
    VrCoilCfg cfg;
    double    i_coil_A;       /* A, instantaneous coil current                 */
    double    v_emf_V;        /* V, open-circuit induced EMF                   */
    double    v_out_V;        /* V, loaded terminal voltage across R_load      */
} VrCoilState;

/* 3. Comparator / Schmitt Trigger (Analog -> Digital) */
typedef struct {
    double  v_th_hi_V;        /* V, rising threshold                           */
    double  v_th_lo_V;        /* V, falling threshold (v_th_lo < v_th_hi)      */
    double  v_logic_hi_V;     /* V, digital HIGH level (e.g. 5.0 V or 3.3 V)   */
    double  v_logic_lo_V;     /* V, digital LOW level (0.0 V)                  */
    int32_t invert;           /* 1 = inverting Schmitt trigger (e.g. 74HC14)   */
    int32_t state;            /* internal latched logic state (0 or 1)         */
    double  v_dig_out_V;      /* V, output digital voltage                     */
} SchmittState;

/* 4. NTC Thermistor + Voltage Divider + Harness */
typedef struct {
    double           r25_Ohm;      /* Ohm, resistance at 298.15 K (e.g. 2200)  */
    double           beta_K;       /* K, B-parameter (e.g. 3435 K)             */
    double           r_pullup_Ohm; /* Ohm, ECU pull-up resistor (e.g. 2200)    */
    double           v_ref_V;      /* V, ADC reference voltage (5.0 V)         */
    SignalHarnessCfg harness;
    double           r_ntc_Ohm;    /* Ohm, live NTC resistance                 */
    double           v_adc_V;      /* V, filtered voltage at ECU ADC pin       */
    uint16_t         adc_12bit;    /* 0..4095 quantized 12-bit ADC reading     */
    uint16_t         _pad0;
    int32_t          _pad1;
} NtcSensorState;

/* 5. Piezo Sensor (Knock / Pressure) */
typedef struct {
    double  dq_C_per_N;       /* C/N, piezoelectric charge sensitivity         */
    double  C_piezo_F;        /* F, piezo element + cable capacitance          */
    double  R_load_Ohm;       /* Ohm, amplifier input impedance                */
    double  v_clamp_V;        /* V, ESD/TVS clamping ceiling                   */
    double  prev_force_N;     /* N, previous step force/accel input            */
    double  v_out_V;          /* V, instantaneous piezo output voltage         */
} PiezoSensorState;

/* 6. Boost Converter + Solenoid / Piezo Injector Driver */
typedef enum {
    INJ_DRV_SATURATED = 0,    /* 12V saturated high-Z port EFI injector        */
    INJ_DRV_PEAK_HOLD = 1,    /* Boosted peak-and-hold (GDI / CRDI solenoid)   */
    INJ_DRV_PIEZO     = 2     /* High-voltage capacitive CRDI piezo injector   */
} InjDriverType;

typedef struct {
    InjDriverType type;
    int32_t       fault_open_inj;    /* 1 = open injector coil/stack           */
    /* Boost DC-DC stage */
    double        C_boost_F;         /* F, boost capacitor bank (e.g. 220 uF)  */
    double        v_boost_target_V;  /* V, target boost voltage (80V / 120V)   */
    double        P_boost_max_W;     /* W, DC-DC converter max charge power    */
    /* Solenoid injector params */
    double        L_inj_H;           /* H, injector inductance (0.002 H)       */
    double        R_inj_Ohm;         /* Ohm, injector resistance (0.8 / 12 Ohm)*/
    double        I_peak_A;          /* A, peak pull-in current (e.g. 16 A)    */
    double        I_hold_A;          /* A, holding current (e.g. 6 A)          */
    double        I_open_thresh_A;   /* A, current threshold to lift needle    */
    double        v_flyback_V;       /* V, flyback clamp voltage (e.g. 60 V)   */
    /* Piezo injector params */
    double        C_piezo_inj_F;     /* F, piezo stack capacitance (3.5 uF)    */
    double        R_piezo_drv_Ohm;   /* Ohm, charge/discharge series R (12 Ohm)*/
    double        v_piezo_open_V;    /* V, voltage for full needle lift (100V) */
} InjDriverCfg;

typedef struct {
    InjDriverCfg cfg;
    double       v_boost_V;          /* V, live boost capacitor voltage        */
    double       i_inj_A;            /* A, live injector current               */
    double       v_piezo_V;          /* V, live piezo stack voltage            */
    double       needle_open;        /* -, [0, 1] needle lift fraction         */
    int32_t      in_hold_phase;      /* 1 once I_peak reached during pulse     */
    int32_t      _pad0;
} InjDriverState;

/* API */
double core_es_harness_R(const SignalHarnessCfg *h);

void   core_es_vr_init(VrCoilState *st);
double core_es_vr_step(VrCoilState *st, double omega_rads, double dphi_dtheta, double dt_s);

void   core_es_schmitt_init(SchmittState *st, double v_lo, double v_hi, double v_logic_hi, int invert);
int    core_es_schmitt_step(SchmittState *st, double v_in_V);

void   core_es_ntc_init(NtcSensorState *st);
double core_es_ntc_step(NtcSensorState *st, double T_K, double dt_s);

void   core_es_piezo_init(PiezoSensorState *st);
double core_es_piezo_step(PiezoSensorState *st, double force_N, double dt_s);

void   core_es_inj_init(InjDriverState *st, InjDriverType type);
void   core_es_inj_step(InjDriverState *st, double v_bus_V, int inj_cmd, double dt_s);

#endif /* CORE_ELEC_SIGNAL_H */
