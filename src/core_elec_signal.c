#include "core_elec_signal.h"
#include <math.h>
#include <string.h>

static double es_clamp(double x, double lo, double hi) {
    if (!isfinite(x)) return 0.0;
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

double core_es_harness_R(const SignalHarnessCfg *h) {
    if (!h) return 0.0;
    if (h->fault_open) return 1.0e9;
    if (h->area_m2 <= 1e-12 || h->length_m <= 0.0) return 0.0;
    double rho = 1.68e-8 * (1.0 + 0.00393 * (h->T_wire_K - 293.15));
    if (rho < 1e-10) rho = 1e-10;
    return rho * (h->length_m / h->area_m2);
}

/* --- 2. VR Coil --- */
void core_es_vr_init(VrCoilState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->cfg.L_coil_H     = 0.15;
    st->cfg.R_coil_Ohm   = 1200.0;
    st->cfg.R_load_Ohm   = 10000.0;
    st->cfg.k_flux_Vs    = 0.025;
    st->cfg.airgap_ref_m = 0.0010;
    st->cfg.airgap_m     = 0.0010;
}

double core_es_vr_step(VrCoilState *st, double omega_rads, double dphi_dtheta, double dt_s) {
    if (!st || dt_s <= 0.0) return 0.0;
    const VrCoilCfg *c = &st->cfg;
    if (c->fault_open) {
        st->i_coil_A = 0.0;
        st->v_emf_V  = 0.0;
        st->v_out_V  = 0.0;
        return 0.0;
    }
    double gap = (c->airgap_m > 1e-4) ? c->airgap_m : 1e-4;
    double gap_scale = (c->airgap_ref_m / gap) * (c->airgap_ref_m / gap);
    st->v_emf_V = c->k_flux_Vs * gap_scale * omega_rads * dphi_dtheta;

    double R_tot = c->R_coil_Ohm + c->R_load_Ohm;
    double L     = (c->L_coil_H > 1e-6) ? c->L_coil_H : 1e-6;
    double i_ss  = st->v_emf_V / R_tot;
    double dec   = exp(-(R_tot * dt_s) / L);
    st->i_coil_A = i_ss + (st->i_coil_A - i_ss) * dec;
    st->v_out_V  = st->i_coil_A * c->R_load_Ohm;
    return st->v_out_V;
}

/* --- 3. Schmitt Trigger Comparator --- */
void core_es_schmitt_init(SchmittState *st, double v_lo, double v_hi, double v_logic_hi, int invert) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->v_th_lo_V    = v_lo;
    st->v_th_hi_V    = (v_hi > v_lo) ? v_hi : (v_lo + 0.1);
    st->v_logic_hi_V = v_logic_hi;
    st->v_logic_lo_V = 0.0;
    st->invert       = invert ? 1 : 0;
    st->state        = 0;
    st->v_dig_out_V  = st->invert ? st->v_logic_hi_V : st->v_logic_lo_V;
}

int core_es_schmitt_step(SchmittState *st, double v_in_V) {
    if (!st) return 0;
    if (v_in_V >= st->v_th_hi_V)      st->state = 1;
    else if (v_in_V <= st->v_th_lo_V) st->state = 0;

    int out_bit = st->invert ? (1 - st->state) : st->state;
    st->v_dig_out_V = out_bit ? st->v_logic_hi_V : st->v_logic_lo_V;
    return out_bit;
}

/* --- 4. NTC Thermistor + Harness --- */
void core_es_ntc_init(NtcSensorState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->r25_Ohm            = 2200.0;
    st->beta_K             = 3435.0;
    st->r_pullup_Ohm       = 2200.0;
    st->v_ref_V            = 5.0;
    st->harness.length_m   = 2.0;
    st->harness.area_m2    = 0.5e-6; /* 0.5 mm^2 sensor wire */
    st->harness.c_stray_F  = 2.0e-9; /* 2 nF */
    st->harness.T_wire_K   = 298.15;
    st->r_ntc_Ohm          = 2200.0;
    st->v_adc_V            = 2.5;
    st->adc_12bit          = 2048;
}

double core_es_ntc_step(NtcSensorState *st, double T_K, double dt_s) {
    if (!st || dt_s <= 0.0) return 0.0;
    double T = es_clamp(T_K, 223.15, 500.0);
    st->r_ntc_Ohm = st->r25_Ohm * exp(st->beta_K * (1.0 / T - 1.0 / 298.15));

    double v_target = 0.0;
    if (st->harness.fault_short_gnd) {
        v_target = 0.0;
    } else if (st->harness.fault_open) {
        v_target = st->v_ref_V;
    } else {
        double r_line = st->r_ntc_Ohm + core_es_harness_R(&st->harness);
        v_target = st->v_ref_V * (r_line / (r_line + st->r_pullup_Ohm));
    }

    double tau = st->r_pullup_Ohm * st->harness.c_stray_F;
    double alpha = (tau > 1e-12) ? (1.0 - exp(-dt_s / tau)) : 1.0;
    st->v_adc_V += alpha * (v_target - st->v_adc_V);
    double norm = es_clamp(st->v_adc_V / (st->v_ref_V > 0.1 ? st->v_ref_V : 5.0), 0.0, 1.0);
    st->adc_12bit = (uint16_t)floor(norm * 4095.0 + 0.5);
    return st->v_adc_V;
}

/* --- 5. Piezo Sensor --- */
void core_es_piezo_init(PiezoSensorState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->dq_C_per_N = 2.5e-11;  /* 25 pC/N knock piezo */
    st->C_piezo_F  = 1.2e-9;   /* 1.2 nF */
    st->R_load_Ohm = 1.0e6;    /* 1 MOhm input Z -> tau = 1.2 ms */
    st->v_clamp_V  = 12.0;
}

double core_es_piezo_step(PiezoSensorState *st, double force_N, double dt_s) {
    if (!st || dt_s <= 0.0) return 0.0;
    double dF = force_N - st->prev_force_N;
    st->prev_force_N = force_N;

    double C = (st->C_piezo_F > 1e-13) ? st->C_piezo_F : 1e-13;
    double R = (st->R_load_Ohm > 100.0) ? st->R_load_Ohm : 100.0;
    double dec = exp(-dt_s / (R * C));
    double dv_charge = (st->dq_C_per_N / C) * dF;

    st->v_out_V = es_clamp((st->v_out_V + dv_charge) * dec, -st->v_clamp_V, st->v_clamp_V);
    return st->v_out_V;
}

/* --- 6. Boost Converter + Solenoid / Piezo Injector Driver --- */
void core_es_inj_init(InjDriverState *st, InjDriverType type) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    InjDriverCfg *c = &st->cfg;
    c->type          = type;
    c->C_boost_F     = 220.0e-6; /* 220 uF boost bank */
    c->P_boost_max_W = 120.0;

    if (type == INJ_DRV_PIEZO) {
        c->v_boost_target_V = 120.0;
        c->C_piezo_inj_F    = 3.5e-6;  /* 3.5 uF piezo stack */
        c->R_piezo_drv_Ohm  = 10.0;    /* tau = 35 us */
        c->v_piezo_open_V   = 100.0;
    } else if (type == INJ_DRV_PEAK_HOLD) {
        c->v_boost_target_V = 80.0;    /* 80 V CRDI solenoid boost */
        c->L_inj_H          = 0.0012;
        c->R_inj_Ohm        = 0.80;
        c->I_peak_A         = 16.0;
        c->I_hold_A         = 6.0;
        c->I_open_thresh_A  = 10.0;
        c->v_flyback_V      = 60.0;
    } else { /* INJ_DRV_SATURATED */
        c->v_boost_target_V = 12.0;
        c->L_inj_H          = 0.0080;
        c->R_inj_Ohm        = 12.0;
        c->I_peak_A         = 1.2;
        c->I_hold_A         = 1.0;
        c->I_open_thresh_A  = 0.7;
        c->v_flyback_V      = 45.0;
    }
    st->v_boost_V = 12.0;
}

void core_es_inj_step(InjDriverState *st, double v_bus_V, int inj_cmd, double dt_s) {
    if (!st || dt_s <= 0.0) return;
    const InjDriverCfg *c = &st->cfg;

    /* 1. Recharge Boost Capacitor from V_bus (derated under wire brownout/high-R) */
    double v_scale = (v_bus_V >= 10.5) ? 1.0 : es_clamp((v_bus_V - 4.0) / 6.5, 0.0, 1.0);
    double v_tgt_boost = c->v_boost_target_V * v_scale;
    if (c->type != INJ_DRV_SATURATED) {
        if (v_bus_V > 4.0 && st->v_boost_V < v_tgt_boost) {
            double E_now = 0.5 * c->C_boost_F * st->v_boost_V * st->v_boost_V;
            double E_max = 0.5 * c->C_boost_F * v_tgt_boost * v_tgt_boost;
            double P_eff = c->P_boost_max_W * v_scale * v_scale;
            double E_new = E_now + P_eff * dt_s;
            if (E_new > E_max) E_new = E_max;
            st->v_boost_V = sqrt((2.0 * E_new) / c->C_boost_F);
        } else if (v_bus_V < 10.5 && st->v_boost_V > v_tgt_boost) {
            st->v_boost_V += es_clamp(dt_s / 0.005, 0.0, 1.0) * (v_tgt_boost - st->v_boost_V);
        }
    } else {
        st->v_boost_V = v_bus_V;
    }
    int eff_cmd = (inj_cmd && v_bus_V >= 4.0) ? 1 : 0;

    if (c->fault_open_inj) {
        st->i_inj_A       = 0.0;
        st->v_piezo_V     = 0.0;
        st->needle_open   = 0.0;
        st->in_hold_phase = 0;
        return;
    }

    /* 2. Piezo Injector Capacitive Charge/Discharge */
    if (c->type == INJ_DRV_PIEZO) {
        double tau = c->R_piezo_drv_Ohm * c->C_piezo_inj_F;
        double dec = exp(-dt_s / (tau > 1e-8 ? tau : 1e-8));
        double v_tgt = eff_cmd ? st->v_boost_V : 0.0;
        double v_old = st->v_piezo_V;
        st->v_piezo_V = v_tgt + (v_old - v_tgt) * dec;
        st->i_inj_A   = c->C_piezo_inj_F * (st->v_piezo_V - v_old) / dt_s;
        if (eff_cmd && st->i_inj_A > 0.0) {
            st->v_boost_V = es_clamp(st->v_boost_V - (st->i_inj_A * dt_s) / c->C_boost_F, v_bus_V, v_tgt_boost);
        }
        st->needle_open = es_clamp(st->v_piezo_V / (c->v_piezo_open_V > 1.0 ? c->v_piezo_open_V : 100.0), 0.0, 1.0);
        return;
    }

    /* 3. Solenoid Injector (Saturated or Boosted Peak-and-Hold) */
    double L = (c->L_inj_H > 1e-6) ? c->L_inj_H : 1e-6;
    double R = (c->R_inj_Ohm > 0.05) ? c->R_inj_Ohm : 0.05;
    double dec = exp(-(R * dt_s) / L);

    if (eff_cmd) {
        if (c->type == INJ_DRV_PEAK_HOLD && !st->in_hold_phase) {
            double i_ss = st->v_boost_V / R;
            st->i_inj_A = i_ss + (st->i_inj_A - i_ss) * dec;
            st->v_boost_V = es_clamp(st->v_boost_V - (st->i_inj_A * dt_s) / c->C_boost_F, v_bus_V, v_tgt_boost);
            if (st->i_inj_A >= c->I_peak_A) {
                st->i_inj_A       = c->I_peak_A;
                st->in_hold_phase = 1;
            }
        } else if (c->type == INJ_DRV_PEAK_HOLD && st->in_hold_phase) {
            /* PWM hold regulation around I_hold */
            double alpha = es_clamp(dt_s / 0.0001, 0.0, 1.0);
            st->i_inj_A += alpha * (c->I_hold_A - st->i_inj_A);
        } else {
            double i_ss = v_bus_V / R;
            st->i_inj_A = i_ss + (st->i_inj_A - i_ss) * dec;
        }
    } else {
        st->in_hold_phase = 0;
        /* Fast flyback demagnetization */
        double di = -((c->v_flyback_V + st->i_inj_A * R) / L) * dt_s;
        st->i_inj_A += di;
        if (st->i_inj_A < 0.0) st->i_inj_A = 0.0;
    }

    double tgt_lift = (st->i_inj_A >= c->I_open_thresh_A || (st->in_hold_phase && st->i_inj_A >= 0.5 * c->I_hold_A))
                    ? 1.0 : 0.0;
    double lift_alpha = es_clamp(dt_s / 0.00015, 0.0, 1.0);
    st->needle_open += lift_alpha * (tgt_lift - st->needle_open);
}
