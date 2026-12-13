#ifndef CORE_TRIGGER_WHEEL_H
#define CORE_TRIGGER_WHEEL_H

#include <stdint.h>

typedef enum {
    TW_SENSOR_VR   = 0, /* Variable Reluctance (inductive, speed-dependent) */
    TW_SENSOR_HALL = 1  /* Hall-effect (digital 0-5V, speed-independent)    */
} TriggerSensorType;

typedef enum {
    TW_PRESET_60_2 = 0,
    TW_PRESET_36_1 = 1,
    TW_PRESET_24_2 = 2,
    TW_PRESET_12_0 = 3
} TriggerWheelPreset;

typedef struct {
    /* Editable geometric parameters */
    double            outer_diameter_m;  /* m, wheel outer diameter (tip-to-tip) */
    double            inner_diameter_m;  /* m, hub bore diameter                 */
    double            thickness_m;       /* m, axial wheel thickness             */
    double            tooth_length_m;    /* m, radial tooth height (root-to-tip) */
    double            tooth_width_frac;  /* -, tooth arc / pitch ratio (0.1..0.9)*/
    double            airgap_m;          /* m, sensor-to-tooth-tip airgap        */
    double            tdc_offset_deg;    /* deg, gap center relative to Cyl1 TDC */
    double            rho_steel;         /* kg/m^3, density (default 7850)       */
    int32_t           n_teeth;           /* total tooth slots (e.g. 60, 36, 24)  */
    int32_t           n_missing;         /* missing teeth count (e.g. 2, 1, 0)   */

    /* Sensor electrical parameters */
    TriggerSensorType sensor_type;
    int32_t           _pad0;
    double            vr_gain_v_per_ms;  /* V/(m/s), VR pickup sensitivity       */
    double            airgap_ref_m;      /* m, nominal airgap (e.g. 0.001 m)     */
    double            hall_v_low;        /* V, Hall low level (e.g. 0.1 V)       */
    double            hall_v_high;       /* V, Hall high level (e.g. 5.0 V)      */

    /* Derived geometry & inertia (computed by core_tw_validate) */
    double            tooth_pitch_m;     /* m, circumferential pitch at OD       */
    double            tooth_arc_m;       /* m, circumferential tooth tip length  */
    double            mass_kg;           /* kg, wheel steel mass                 */
    double            J_wheel_kgm2;      /* kg*m^2, rotational inertia           */
} TriggerWheelCfg;

typedef struct {
    int32_t  tooth_index;    /* current slot index [0 .. n_teeth-1]          */
    int32_t  in_gap;         /* 1 if inside missing-tooth gap                */
    int32_t  on_tooth;       /* 1 if sensor faces solid tooth metal          */
    int32_t  _pad0;
    double   v_tip_ms;       /* m/s, circumferential tooth tip speed         */
    double   voltage_v;      /* V, instantaneous VR or Hall output           */
} TriggerWheelOut;

void core_tw_init_preset(TriggerWheelCfg *cfg, TriggerWheelPreset preset,
                         TriggerSensorType sensor_type);
int  core_tw_validate(TriggerWheelCfg *cfg);
void core_tw_eval(const TriggerWheelCfg *cfg, double theta_crank_rad,
                  double omega_rad_s, TriggerWheelOut *out);

#endif /* CORE_TRIGGER_WHEEL_H */
