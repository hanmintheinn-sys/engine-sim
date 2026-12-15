#ifndef CORE_HARNESS_H
#define CORE_HARNESS_H

#include <stdint.h>

/* ============================================================================
 * Virtual Engine <-> Virtual ECU Wire & Harness Layer — Strict SI & Zero-Malloc
 * (m, m^2, Ohm, F, V, A, K, W, s)
 * ============================================================================ */

typedef enum {
    HPIN_CKP     = 0,  /* Differential VR/Hall CKP signal                       */
    HPIN_CMP     = 1,  /* Camshaft position signal                              */
    HPIN_MAP     = 2,  /* Manifold absolute pressure (0.5..4.5 V)               */
    HPIN_TPS1    = 3,  /* Throttle position 1 (0.5..4.5 V)                      */
    HPIN_TPS2    = 4,  /* Throttle position 2 (4.5..0.5 V)                      */
    HPIN_CLT     = 5,  /* Coolant temp NTC (5V pull-up divider / 2-wire return) */
    HPIN_IAT     = 6,  /* Intake air temp NTC (5V pull-up divider)              */
    HPIN_O2      = 7,  /* Exhaust O2 sensor                                     */
    HPIN_KNOCK   = 8,  /* Piezo knock sensor                                    */
    HPIN_VBATT   = 9,  /* Battery voltage sense                                 */
    HPIN_OIL_P   = 10, /* Oil gallery pressure sensor (0.5..4.5 V, 0..800 kPa)  */
    HPIN_RAIL_P  = 11, /* Fuel rail pressure sensor (0.5..4.5 V)                */
    HPIN_BOOST_P = 12, /* Boost pressure sensor (0.5..4.5 V, 20..400 kPa abs)   */
    HPIN_APP1    = 13, /* Accelerator pedal track 1 (0.5..4.5 V)                */
    HPIN_APP2    = 14, /* Accelerator pedal track 2 (4.5..0.5 V)                */
    HPIN_DPF_DP  = 15, /* DPF differential pressure sensor (0.5..4.5 V,0..50kPa)*/
    HARNESS_SENS_COUNT = 16
} HarnessSensPin;

typedef enum {
    HPACT_INJ1       = 0,  /* Cylinder 0 injector driver command / supply        */
    HPACT_IGN1       = 1,  /* Cylinder 0 ignition coil dwell command             */
    HPACT_ETC        = 2,  /* Electronic throttle motor drive                    */
    HPACT_IACV       = 3,  /* Idle air control valve                             */
    HPACT_WG         = 4,  /* Turbo wastegate solenoid                           */
    HPACT_SCV        = 5,  /* HP fuel pump SCV solenoid                          */
    HPACT_LP_PUMP    = 6,  /* Fuel lift pump relay                               */
    HPACT_STARTER    = 7,  /* Starter solenoid relay                             */
    HPACT_INJ_K_BASE = 8,  /* Cylinders 1..15 injectors (indices 8..22)          */
    HPACT_IGN_K_BASE = 23, /* Cylinders 1..15 ignition coils (indices 23..37)    */
    HPACT_PRV        = 38, /* Common-rail pressure relief valve (PRV) drive      */
    HARNESS_ACT_COUNT = 39
} HarnessActPin;

static inline int core_harness_inj_pin(int cyl_idx) {
    if (cyl_idx <= 0) return (int)HPACT_INJ1;
    if (cyl_idx < 16) return (int)HPACT_INJ_K_BASE + (cyl_idx - 1);
    return (int)HPACT_INJ1;
}

static inline int core_harness_ign_pin(int cyl_idx) {
    if (cyl_idx <= 0) return (int)HPACT_IGN1;
    if (cyl_idx < 16) return (int)HPACT_IGN_K_BASE + (cyl_idx - 1);
    return (int)HPACT_IGN1;
}

typedef enum {
    WIRE_FAULT_NONE        = 0,
    WIRE_FAULT_OPEN        = 1, /* Broken wire / unplugged connector pin     */
    WIRE_FAULT_SHORT_GND   = 2, /* Pin shorted to chassis ground (0 V)       */
    WIRE_FAULT_SHORT_VBATT = 3, /* Pin shorted to battery B+                 */
    WIRE_FAULT_HIGH_RES    = 4  /* Corroded connector / frayed strands       */
} WireFaultType;

typedef struct {
    double        length_m;        /* m, wire length                         */
    double        area_m2;         /* m^2, copper cross-sectional area       */
    double        r_contact_Ohm;   /* Ohm, clean terminal contact resistance */
    double        r_corroded_Ohm;  /* Ohm, added R under WIRE_FAULT_HIGH_RES */
    double        c_stray_F;       /* F, stray wire-to-ground capacitance    */
    double        r_src_Ohm;       /* Ohm, driver output impedance           */
    double        r_load_Ohm;      /* Ohm, receiver input/coil impedance     */
    double        r_pull_Ohm;      /* Ohm, receiver bias pull R (0 = none)   */
    double        v_pull_V;        /* V, receiver bias pull voltage          */
    double        v_clamp_lo_V;    /* V, receiver ESD/TVS lower clamp        */
    double        v_clamp_hi_V;    /* V, receiver ESD/TVS upper clamp        */
    int32_t       is_differential; /* 1 = twisted-pair (rejects GND offset)  */
    WireFaultType fault;
    int32_t       pin_map;         /* source index routed to this pin (swap) */
} HarnessWireCfg;

typedef struct {
    double  v_node_V;              /* V, unclamped wire voltage after RC lag */
    double  v_out_V;               /* V, receiver pin voltage after clamp    */
    double  i_wire_A;              /* A, wire current (+ source -> receiver) */
    double  r_wire_Ohm;            /* Ohm, active wire + contact resistance  */
    double  P_loss_W;              /* W, wire Joule heat loss I^2 * R_wire   */
} HarnessWireState;

typedef struct {
    /* Engine-to-Chassis ground strap */
    double  gnd_length_m;          /* m, ground strap length                 */
    double  gnd_area_m2;           /* m^2, ground strap cross-section        */
    double  gnd_r_contact_Ohm;     /* Ohm, clean lug contact resistance      */
    double  gnd_r_corroded_Ohm;    /* Ohm, corroded ground lug resistance    */
    int32_t fault_gnd_corroded;    /* 1 = bad engine ground strap            */
    int32_t _pad0;

    HarnessWireCfg sens[HARNESS_SENS_COUNT];
    HarnessWireCfg act[HARNESS_ACT_COUNT];
} HarnessCfg;

/* Decoupled Socket Link — Inputs from Virtual Engine, Virtual ECU & Power */
typedef struct {
    double  T_harness_K;                     /* K, engine bay loom temp      */
    double  v_batt_V;                        /* V, battery bus voltage       */
    double  I_gnd_return_A;                  /* A, total engine->GND return  */
    double  v_sens_eng_V[HARNESS_SENS_COUNT];/* V, engine sensor outputs     */
    double  v_act_ecu_V[HARNESS_ACT_COUNT];  /* V, ECU actuator drive pins   */
    double  pwm_duty_ecu[HARNESS_ACT_COUNT]; /* -, ECU commanded PWM/gate [0,1] */
} HarnessSocketIn;

/* Decoupled Socket Link — Outputs to Virtual ECU & Virtual Engine */
typedef struct {
    double  r_gnd_strap_Ohm;                 /* Ohm, live ground strap R     */
    double  v_gnd_offset_V;                  /* V, engine GND lift vs ECU    */
    double  P_total_loss_W;                  /* W, total loom Joule heating  */
    double  v_sens_ecu_V[HARNESS_SENS_COUNT];/* V, sensor pins seen by ECU   */
    double  v_act_eng_V[HARNESS_ACT_COUNT];  /* V, actuator pins at Engine   */
    double  i_act_eng_A[HARNESS_ACT_COUNT];  /* A, actuator drive currents   */
    double  duty_act_eng[HARNESS_ACT_COUNT]; /* -, conditioned actuator duty */
} HarnessSocketOut;

typedef struct {
    HarnessCfg       cfg;
    HarnessWireState sens_st[HARNESS_SENS_COUNT];
    HarnessWireState act_st[HARNESS_ACT_COUNT];
    HarnessSocketOut out;
} HarnessState;

void   core_harness_init_default(HarnessState *st);
double core_harness_copper_R(double length_m, double area_m2, double T_K);
void   core_harness_swap_sens_pins(HarnessState *st, int pin_a, int pin_b);
void   core_harness_swap_act_pins(HarnessState *st, int pin_a, int pin_b);
void   core_harness_step(HarnessState *st, const HarnessSocketIn *in, double dt_s);
double core_harness_eval_fast_sens(const HarnessState *st, int pin,
                                   const double v_src_arr[HARNESS_SENS_COUNT],
                                   double v_gnd_off, double v_batt_V);
void   core_harness_eval_fast_act(const HarnessState *st, int pin,
                                  const double v_act_ecu[HARNESS_ACT_COUNT],
                                  int cmd_ecu, double v_gnd_off, double v_batt_V,
                                  double *out_v_eng_V, int *out_cmd_eng);

#endif /* CORE_HARNESS_H */
