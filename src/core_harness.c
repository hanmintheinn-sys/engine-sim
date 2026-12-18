#include "core_harness.h"
#include <math.h>
#include <string.h>

static double hr_clamp(double x, double lo, double hi) {
    if (!isfinite(x)) return 0.0;
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

double core_harness_copper_R(double length_m, double area_m2, double T_K) {
    if (length_m <= 0.0 || area_m2 <= 1e-12) return 0.0;
    double rho = 1.68e-8 * (1.0 + 0.00393 * (T_K - 293.15));
    if (rho < 1e-10) rho = 1e-10;
    return rho * (length_m / area_m2);
}

static void init_sens_wire(HarnessWireCfg *w, int idx, double r_src, double r_pull,
                           double v_pull, int is_diff, double v_hi_clamp) {
    w->length_m        = 2.2;
    w->area_m2         = 0.50e-6;  /* 0.5 mm^2 sensor wire */
    w->r_contact_Ohm   = 0.015;
    w->r_corroded_Ohm  = 1500.0;
    w->c_stray_F       = 350.0e-12;/* ~160 pF/m * 2.2 m */
    w->r_src_Ohm       = r_src;
    w->r_load_Ohm      = 1.0e6;    /* 1 MOhm ECU ADC input Z */
    w->r_pull_Ohm      = r_pull;
    w->v_pull_V        = v_pull;
    w->v_clamp_lo_V    = -0.5;
    w->v_clamp_hi_V    = v_hi_clamp;
    w->is_differential = is_diff;
    w->fault           = WIRE_FAULT_NONE;
    w->pin_map         = idx;
}

static void init_act_wire(HarnessWireCfg *w, int idx, double area_m2, double r_load) {
    w->length_m        = 2.0;
    w->area_m2         = area_m2;
    w->r_contact_Ohm   = 0.010;
    w->r_corroded_Ohm  = 6.0;
    w->c_stray_F       = 300.0e-12;
    w->r_src_Ohm       = 0.20;     /* ECU MOSFET driver R_ds(on) + trace */
    w->r_load_Ohm      = r_load;
    w->r_pull_Ohm      = 0.0;
    w->v_pull_V        = 0.0;
    w->v_clamp_lo_V    = -1.0;
    w->v_clamp_hi_V    = 65.0;     /* flyback clamp ceiling */
    w->is_differential = 0;
    w->fault           = WIRE_FAULT_NONE;
    w->pin_map         = idx;
}

void core_harness_init_default(HarnessState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    HarnessCfg *c = &st->cfg;
    c->gnd_length_m       = 0.60;
    c->gnd_area_m2        = 16.0e-6; /* 16 mm^2 braided engine ground strap */
    c->gnd_r_contact_Ohm  = 0.0020;
    c->gnd_r_corroded_Ohm = 0.0250;

    /* Sensor wires: Engine -> ECU */
    init_sens_wire(&c->sens[HPIN_CKP],   HPIN_CKP,   100.0,    0.0, 0.0, 1, 25.0);
    init_sens_wire(&c->sens[HPIN_CMP],   HPIN_CMP,   100.0, 4700.0, 5.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_MAP],   HPIN_MAP,   100.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_TPS1],  HPIN_TPS1,  200.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_TPS2],  HPIN_TPS2,  200.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_CLT],   HPIN_CLT,   100.0, 2200.0, 5.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_IAT],   HPIN_IAT,   100.0, 2200.0, 5.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_O2],    HPIN_O2,    500.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_KNOCK],   HPIN_KNOCK,   500.0,    0.0, 0.0, 1, 12.0);
    init_sens_wire(&c->sens[HPIN_VBATT],   HPIN_VBATT,    50.0,    0.0, 0.0, 0, 24.0);
    init_sens_wire(&c->sens[HPIN_OIL_P],   HPIN_OIL_P,   100.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_RAIL_P],  HPIN_RAIL_P,  100.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_BOOST_P], HPIN_BOOST_P, 100.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_APP1],    HPIN_APP1,    200.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_APP2],    HPIN_APP2,    200.0,    0.0, 0.0, 0,  5.5);
    init_sens_wire(&c->sens[HPIN_DPF_DP],  HPIN_DPF_DP,  100.0,    0.0, 0.0, 0,  5.5);

    /* Actuator wires: ECU -> Engine */
    init_act_wire(&c->act[HPACT_INJ1],    HPACT_INJ1,    1.0e-6, 12.0);
    init_act_wire(&c->act[HPACT_IGN1],    HPACT_IGN1,    1.5e-6,  0.6);
    init_act_wire(&c->act[HPACT_ETC],     HPACT_ETC,     1.5e-6,  3.0);
    init_act_wire(&c->act[HPACT_IACV],    HPACT_IACV,    0.75e-6,15.0);
    init_act_wire(&c->act[HPACT_WG],      HPACT_WG,      0.75e-6,25.0);
    init_act_wire(&c->act[HPACT_SCV],     HPACT_SCV,     1.0e-6,  3.5);
    init_act_wire(&c->act[HPACT_LP_PUMP], HPACT_LP_PUMP, 2.5e-6,  2.2);
    init_act_wire(&c->act[HPACT_STARTER], HPACT_STARTER, 2.5e-6,  1.2);
    for (int k = 1; k < 16; k++) {
        int pin_inj = core_harness_inj_pin(k);
        int pin_ign = core_harness_ign_pin(k);
        init_act_wire(&c->act[pin_inj], pin_inj, 1.0e-6, 12.0);
        init_act_wire(&c->act[pin_ign], pin_ign, 1.5e-6,  0.6);
    }
    init_act_wire(&c->act[HPACT_PRV], HPACT_PRV, 1.0e-6, 3.5);
}

void core_harness_swap_sens_pins(HarnessState *st, int pin_a, int pin_b) {
    if (!st) return;
    if (pin_a < 0 || pin_a >= HARNESS_SENS_COUNT) return;
    if (pin_b < 0 || pin_b >= HARNESS_SENS_COUNT) return;
    int32_t tmp = st->cfg.sens[pin_a].pin_map;
    st->cfg.sens[pin_a].pin_map = st->cfg.sens[pin_b].pin_map;
    st->cfg.sens[pin_b].pin_map = tmp;
}

void core_harness_swap_act_pins(HarnessState *st, int pin_a, int pin_b) {
    if (!st) return;
    if (pin_a < 0 || pin_a >= HARNESS_ACT_COUNT) return;
    if (pin_b < 0 || pin_b >= HARNESS_ACT_COUNT) return;
    int32_t tmp = st->cfg.act[pin_a].pin_map;
    st->cfg.act[pin_a].pin_map = st->cfg.act[pin_b].pin_map;
    st->cfg.act[pin_b].pin_map = tmp;
}

static void step_wire(const HarnessWireCfg *w, HarnessWireState *ws,
                      double v_src_raw, double v_gnd_off, double gnd_sign,
                      double v_batt_V, double T_K, double dt_s) {
    double r_cu = core_harness_copper_R(w->length_m, w->area_m2, T_K);
    double r_w  = r_cu + w->r_contact_Ohm
                + ((w->fault == WIRE_FAULT_HIGH_RES) ? w->r_corroded_Ohm : 0.0);
    ws->r_wire_Ohm = r_w;

    double v_src = w->is_differential ? v_src_raw : (v_src_raw + gnd_sign * v_gnd_off);
    double r_src = (w->r_src_Ohm > 1e-4) ? w->r_src_Ohm : 1e-4;
    double G_load = (w->r_load_Ohm > 1e-4) ? (1.0 / w->r_load_Ohm) : 0.0;
    double G_pull = (w->r_pull_Ohm > 1e-4) ? (1.0 / w->r_pull_Ohm) : 0.0;

    double v_ss = 0.0;
    double R_th = 1.0;
    double i_w  = 0.0;

    if (w->fault == WIRE_FAULT_SHORT_GND) {
        v_ss = 0.0;
        R_th = 0.05;
        i_w  = v_src / (r_src + 0.5 * r_w + 0.05);
    } else if (w->fault == WIRE_FAULT_SHORT_VBATT) {
        v_ss = v_batt_V;
        R_th = 0.05;
        i_w  = (v_batt_V - v_src) / (r_src + 0.5 * r_w + 0.05);
    } else if (w->fault == WIRE_FAULT_OPEN) {
        double G_rx = G_load + G_pull;
        if (G_rx > 1e-12) {
            v_ss = (w->v_pull_V * G_pull) / G_rx;
            R_th = 1.0 / G_rx;
        } else {
            v_ss = 0.0;
            R_th = 1.0e6;
        }
        i_w = 0.0;
    } else {
        double G_ser = 1.0 / (r_src + r_w);
        double G_tot = G_ser + G_load + G_pull;
        v_ss = (v_src * G_ser + w->v_pull_V * G_pull) / G_tot;
        R_th = 1.0 / G_tot;
        i_w  = (v_src - v_ss) * G_ser;
    }

    double tau = R_th * (w->c_stray_F > 0.0 ? w->c_stray_F : 0.0);
    double alpha = (tau > 1e-12) ? (1.0 - exp(-dt_s / tau)) : 1.0;
    ws->v_node_V += alpha * (v_ss - ws->v_node_V);

    if (w->v_clamp_hi_V > w->v_clamp_lo_V) {
        ws->v_out_V = hr_clamp(ws->v_node_V, w->v_clamp_lo_V, w->v_clamp_hi_V);
    } else {
        ws->v_out_V = ws->v_node_V;
    }

    ws->i_wire_A = i_w;
    ws->P_loss_W = i_w * i_w * r_w;
}

void core_harness_step(HarnessState *st, const HarnessSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const HarnessCfg *c = &st->cfg;
    HarnessSocketOut *o = &st->out;

    double T_K = (in->T_harness_K > 180.0) ? in->T_harness_K : 298.15;

    /* 1. Engine-to-Chassis Ground Strap Resistance & Voltage Offset */
    double r_gnd = core_harness_copper_R(c->gnd_length_m, c->gnd_area_m2, T_K)
                 + c->gnd_r_contact_Ohm
                 + (c->fault_gnd_corroded ? c->gnd_r_corroded_Ohm : 0.0);
    double v_gnd_off = in->I_gnd_return_A * r_gnd;

    double P_tot = in->I_gnd_return_A * in->I_gnd_return_A * r_gnd;

    /* 2. Engine -> ECU Sensor Channels (Engine GND lift adds +v_gnd_off) */
    for (int i = 0; i < HARNESS_SENS_COUNT; i++) {
        int src_idx = c->sens[i].pin_map;
        if (src_idx < 0 || src_idx >= HARNESS_SENS_COUNT) src_idx = i;
        step_wire(&c->sens[i], &st->sens_st[i], in->v_sens_eng_V[src_idx],
                  v_gnd_off, +1.0, in->v_batt_V, T_K, dt_s);
        o->v_sens_ecu_V[i] = st->sens_st[i].v_out_V;
        P_tot += st->sens_st[i].P_loss_W;
    }

    /* 3. ECU -> Engine Actuator Channels (Engine GND lift subtracts -v_gnd_off) */
    for (int i = 0; i < HARNESS_ACT_COUNT; i++) {
        int src_idx = c->act[i].pin_map;
        if (src_idx < 0 || src_idx >= HARNESS_ACT_COUNT) src_idx = i;
        step_wire(&c->act[i], &st->act_st[i], in->v_act_ecu_V[src_idx],
                  v_gnd_off, -1.0, in->v_batt_V, T_K, dt_s);
        o->v_act_eng_V[i] = st->act_st[i].v_out_V;
        o->i_act_eng_A[i] = st->act_st[i].i_wire_A;
        /* Signed duty [-1,1]: H-bridge actuators (ETC) drive both ways;
         * unipolar actuators never command negative, so this is inert
         * for them. Open/short-gnd => 0, short-vbatt => +1 full drive. */
        double d_cmd = hr_clamp(in->pwm_duty_ecu[src_idx], -1.0, 1.0);
        WireFaultType flt = c->act[i].fault;
        if (flt == WIRE_FAULT_OPEN || flt == WIRE_FAULT_SHORT_GND) {
            o->duty_act_eng[i] = 0.0;
        } else if (flt == WIRE_FAULT_SHORT_VBATT) {
            o->duty_act_eng[i] = 1.0;
        } else if (flt == WIRE_FAULT_HIGH_RES) {
            double r_l = (c->act[i].r_load_Ohm > 1e-4) ? c->act[i].r_load_Ohm : 10.0;
            double att = r_l / (r_l + st->act_st[i].r_wire_Ohm);
            o->duty_act_eng[i] = d_cmd * hr_clamp(att, 0.0, 1.0);
        } else {
            o->duty_act_eng[i] = d_cmd;
        }
        P_tot += st->act_st[i].P_loss_W;
    }

    o->r_gnd_strap_Ohm = r_gnd;
    o->v_gnd_offset_V  = v_gnd_off;
    o->P_total_loss_W  = P_tot;
}

static double eval_fast_wire_steady(const HarnessWireCfg *w,
                                    double v_src_raw,
                                    double v_gnd_off,
                                    double gnd_sign,
                                    double v_batt_V,
                                    int apply_clamp) {
    double v_src = w->is_differential ? v_src_raw : (v_src_raw + gnd_sign * v_gnd_off);
    double v_out;
    if (w->fault == WIRE_FAULT_SHORT_GND) {
        v_out = 0.0;
    } else if (w->fault == WIRE_FAULT_SHORT_VBATT) {
        v_out = v_batt_V;
    } else {
        double g_load = (w->r_load_Ohm > 1.0e-4) ? (1.0 / w->r_load_Ohm) : 0.0;
        double g_pull = (w->r_pull_Ohm > 1.0e-4) ? (1.0 / w->r_pull_Ohm) : 0.0;
        if (w->fault == WIRE_FAULT_OPEN) {
            v_out = ((g_load + g_pull) > 1.0e-12) ? ((w->v_pull_V * g_pull) / (g_load + g_pull)) : 0.0;
        } else {
            double r_cu  = core_harness_copper_R(w->length_m, w->area_m2, 313.15);
            double r_w   = r_cu + w->r_contact_Ohm + ((w->fault == WIRE_FAULT_HIGH_RES) ? w->r_corroded_Ohm : 0.0);
            double r_src = (w->r_src_Ohm > 1.0e-4) ? w->r_src_Ohm : 1.0e-4;
            double g_ser = 1.0 / (r_src + r_w);
            double g_tot = g_ser + g_load + g_pull;
            v_out = (g_tot > 1.0e-12) ? ((v_src * g_ser + w->v_pull_V * g_pull) / g_tot) : 0.0;
        }
    }
    if (apply_clamp && w->v_clamp_hi_V > w->v_clamp_lo_V) {
        v_out = hr_clamp(v_out, w->v_clamp_lo_V, w->v_clamp_hi_V);
    }
    return v_out;
}

double core_harness_eval_fast_sens(const HarnessState *st, int pin,
                                   const double v_src_arr[HARNESS_SENS_COUNT],
                                   double v_gnd_off, double v_batt_V) {
    if (!st || !v_src_arr) return 0.0;
    if (pin < 0 || pin >= HARNESS_SENS_COUNT) pin = 0;
    const HarnessWireCfg *w = &st->cfg.sens[pin];
    int src_idx = w->pin_map;
    if (src_idx < 0 || src_idx >= HARNESS_SENS_COUNT) src_idx = pin;
    return eval_fast_wire_steady(w, v_src_arr[src_idx], v_gnd_off, +1.0, v_batt_V, 1);
}

void core_harness_eval_fast_act(const HarnessState *st, int pin,
                                const double v_act_ecu[HARNESS_ACT_COUNT],
                                int cmd_ecu, double v_gnd_off, double v_batt_V,
                                double *out_v_eng_V, int *out_cmd_eng) {
    double v_eng = 0.0;
    int cmd_eng = 0;
    if (st && v_act_ecu) {
        if (pin < 0 || pin >= HARNESS_ACT_COUNT) pin = 0;
        const HarnessWireCfg *w = &st->cfg.act[pin];
        int src_idx = w->pin_map;
        if (src_idx < 0 || src_idx >= HARNESS_ACT_COUNT) src_idx = pin;
        v_eng = eval_fast_wire_steady(w, v_act_ecu[src_idx], v_gnd_off, -1.0, v_batt_V, 0);
        if (w->fault == WIRE_FAULT_OPEN || w->fault == WIRE_FAULT_SHORT_GND) {
            cmd_eng = 0;
        } else if (w->fault == WIRE_FAULT_SHORT_VBATT) {
            cmd_eng = (v_eng > 4.0) ? 1 : (cmd_ecu ? 1 : 0);
        } else {
            cmd_eng = cmd_ecu ? 1 : 0;
        }
    }
    if (out_v_eng_V) *out_v_eng_V = v_eng;
    if (out_cmd_eng) *out_cmd_eng = cmd_eng;
}
