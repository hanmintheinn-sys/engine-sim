#include "core_ecu_foundation.h"
#include <math.h>
#include <string.h>

static const double ECU_PI = 3.14159265358979323846;

void core_ecu_init_default(EcuFoundationState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    EcuCfg *c = &st->cfg;
    c->teeth_total      = 60;
    c->teeth_missing    = 2;
    c->gap_ratio_thresh = 1.8;
    c->sync_timeout_s   = 0.25;
    c->adc_vref_V       = 5.0;
    c->adc_alpha        = 0.25;
    c->wdt_timeout_s    = 0.050;
    c->dtc_confirm_cnt  = 5;
    c->cmp_ref_rise_deg    = -1.0;
    c->cmp_corr_tol_deg    = 10.0;
    c->oil_min_diag_pa     = 75000.0;
    c->t_overheat_diag_K   = 383.15;
    c->p_overboost_diag_pa = 235000.0;
    c->p_rail_sens_max_pa  = 5.0e5;
    c->dpf_k_clean_diag    = 3.5e5;

    for (int i = 0; i < ECU_ADC_CHANNELS; i++) {
        st->adc[i].v_min_V  = 0.15;
        st->adc[i].v_max_V  = 4.85;
        st->adc[i].v_filt_V = 2.5;
    }
    /* V_BATT divider (e.g. 1/4 divider: 12V -> 3.0V, valid 2.0..4.5V) */
    st->adc[ECU_ADC_VBATT].v_min_V  = 2.0;
    st->adc[ECU_ADC_VBATT].v_max_V  = 4.5;
    st->adc[ECU_ADC_VBATT].v_filt_V = 3.45;

    /* Piezo knock sensor rests at 0.0 V DC */
    st->adc[ECU_ADC_KNOCK].v_min_V  = -0.05;
    st->adc[ECU_ADC_KNOCK].v_max_V  = 4.95;
    st->adc[ECU_ADC_KNOCK].v_filt_V = 0.0;
}

static double ecu_fnd_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static double ecu_decode_clt_ntc_K(double v_ecu) {
    /* Invert HPIN_CLT harness divider (r_src=100, r_pull=2200, v_pull=5V; B=3435, R0=2200 @ 298.15K) */
    const double frac_src  = 2200.0 / 2300.0;
    const double bias_pull = 5.0 * (100.0 / 2300.0);
    double v_ntc = ecu_fnd_clamp((v_ecu - bias_pull) / frac_src, 0.05, 4.95);
    double r_ntc = 2200.0 * v_ntc / fmax(5.0 - v_ntc, 0.05);
    double inv_T = (1.0 / 298.15) + log(fmax(r_ntc, 1.0) / 2200.0) / 3435.0;
    return (inv_T > 1e-6) ? ecu_fnd_clamp(1.0 / inv_T, 220.0, 450.0) : 298.15;
}

void core_ecu_clear_dtcs(EcuFoundationState *st) {
    if (!st) return;
    int32_t prev_cmp = st->diag.prev_cmp_level;
    double  run_t    = st->diag.run_time_s;
    memset(&st->diag, 0, sizeof(st->diag));
    st->diag.prev_cmp_level  = prev_cmp;
    st->diag.run_time_s      = run_t;
    st->out.mil_on           = 0;
    st->out.limp_home        = 0;
    st->out.dtc_active_count = 0;
}

static void ecu_update_dtc(EcuFoundationState *st, EcuDtcCode code, int fault_now, int critical_limp) {
    if (code <= DTC_NONE || code >= ECU_DTC_MAX) return;
    EcuDiagState *d = &st->diag;

    if (fault_now) {
        if (d->debounce[code] < st->cfg.dtc_confirm_cnt) {
            d->debounce[code]++;
        }
        if (d->debounce[code] >= st->cfg.dtc_confirm_cnt) {
            if (d->status[code] != DTC_ST_CONFIRMED) {
                d->status[code] = DTC_ST_CONFIRMED;
                if (d->active_count == 0) {
                    d->ff_rpm     = st->sync.rpm;
                    d->ff_vbatt_V = st->adc[ECU_ADC_VBATT].v_filt_V * 4.0;
                }
            }
            if (critical_limp) d->limp_home = 1;
        } else if (d->status[code] == DTC_ST_INACTIVE) {
            d->status[code] = DTC_ST_PENDING;
        }
    } else {
        if (d->debounce[code] > 0) d->debounce[code]--;
        if (d->debounce[code] == 0 && d->status[code] == DTC_ST_PENDING) {
            d->status[code] = DTC_ST_INACTIVE;
        }
    }
}

static double ecu_wrap_diff(double diff, double period) {
    double half = 0.5 * period;
    double w = fmod(diff + half, period);
    if (w < 0.0) w += period;
    return w - half;
}

static void ecu_run_sync(EcuFoundationState *st, int ckp_dig, int cmp_dig, double dt_s) {
    EcuSyncState *s = &st->sync;
    const EcuCfg *c = &st->cfg;
    double now = st->cpu.sim_time_s;
    int32_t phys_teeth = c->teeth_total - c->teeth_missing;
    double deg_per_tooth = 360.0 / (double)(c->teeth_total > 0 ? c->teeth_total : 60);

    /* Rising edge on CKP */
    if (ckp_dig && !s->prev_ckp_level) {
        double dt_edge = now - s->last_edge_t_s;
        if (s->last_edge_t_s > 0.0 && dt_edge > 1e-6) {
            int is_gap = (s->prev_dt_tooth_s > 1e-6) &&
                         (dt_edge > c->gap_ratio_thresh * s->prev_dt_tooth_s);
            if (is_gap) {
                double t_tooth_est = dt_edge / (double)(c->teeth_missing + 1);
                s->prev_dt_tooth_s  = t_tooth_est;
                s->tooth_idx        = 0;
                if (s->mode == ECU_SYNC_NONE) {
                    s->mode = ECU_SYNC_CRANK;
                }
                if (cmp_dig) {
                    s->cycle_half = 0;
                    s->mode       = ECU_SYNC_FULL_720;
                } else if (s->mode == ECU_SYNC_FULL_720) {
                    s->cycle_half = 1 - s->cycle_half;
                }
            } else {
                s->prev_dt_tooth_s = dt_edge;
                s->tooth_idx++;
                if (s->tooth_idx >= phys_teeth) s->tooth_idx = 0;
            }

            if (s->prev_dt_tooth_s > 1e-6) {
                double rev_per_s = 1.0 / (s->prev_dt_tooth_s * (double)c->teeth_total);
                s->rpm              = rev_per_s * 60.0;
                s->omega_crank_rads = rev_per_s * 2.0 * ECU_PI;
            }
            s->crank_angle_deg = (double)s->cycle_half * 360.0 + (double)s->tooth_idx * deg_per_tooth;
        }
        s->last_edge_t_s = now;
    }
    s->prev_ckp_level = ckp_dig ? 1 : 0;

    /* Loss-of-sync timeout */
    if (s->mode != ECU_SYNC_NONE && (now - s->last_edge_t_s) > c->sync_timeout_s) {
        s->mode             = ECU_SYNC_NONE;
        s->rpm              = 0.0;
        s->omega_crank_rads = 0.0;
    }

    /* CMP signal presence & Cam/Crank correlation phase tracking */
    {
        int cmp_lvl = cmp_dig ? 1 : 0;
        if (cmp_lvl != st->diag.prev_cmp_level) {
            st->diag.cmp_silent_deg = 0.0;
            if (cmp_lvl && c->cmp_ref_rise_deg >= 0.0 &&
                s->mode != ECU_SYNC_NONE && s->rpm > 150.0) {
                double dt_since = now - s->last_edge_t_s;
                double d_th = s->omega_crank_rads * (180.0 / ECU_PI) * (dt_since > 0.0 ? dt_since : 0.0);
                if (d_th > 18.0) d_th = 18.0;
                double th_interp = s->crank_angle_deg + d_th;
                double tol = (c->cmp_corr_tol_deg > 0.5) ? c->cmp_corr_tol_deg : 10.0;
                double err = (s->mode == ECU_SYNC_FULL_720)
                             ? ecu_wrap_diff(th_interp - c->cmp_ref_rise_deg, 720.0)
                             : ecu_wrap_diff(th_interp - c->cmp_ref_rise_deg, 360.0);
                st->diag.cmp_phase_fault = (fabs(err) > tol) ? 1 : 0;
            }
        } else if (c->cmp_ref_rise_deg >= 0.0 && s->mode != ECU_SYNC_NONE && s->rpm > 150.0) {
            st->diag.cmp_silent_deg += s->omega_crank_rads * (180.0 / ECU_PI) * dt_s;
            if (st->diag.cmp_silent_deg > 1000.0) st->diag.cmp_silent_deg = 1000.0;
        }
        st->diag.prev_cmp_level = cmp_lvl;
    }
}

static void ecu_run_adc_1ms(EcuFoundationState *st, const uint16_t raw[ECU_ADC_CHANNELS]) {
    double vref = (st->cfg.adc_vref_V > 0.1) ? st->cfg.adc_vref_V : 5.0;
    double a    = st->cfg.adc_alpha;
    for (int i = 0; i < ECU_ADC_CHANNELS; i++) {
        EcuAdcChannel *ch = &st->adc[i];
        uint16_t r = (raw[i] <= 4095U) ? raw[i] : 4095U;
        ch->raw_12bit   = r;
        ch->v_raw_V     = ((double)r / 4095.0) * vref;
        ch->v_filt_V   += a * (ch->v_raw_V - ch->v_filt_V);
        ch->fault_range = (ch->v_raw_V < ch->v_min_V || ch->v_raw_V > ch->v_max_V) ? 1 : 0;
    }
}

static void ecu_run_diag_10ms(EcuFoundationState *st, const EcuSocketIn *in) {
    ecu_update_dtc(st, DTC_MAP_RANGE,   st->adc[ECU_ADC_MAP].fault_range,   0);
    ecu_update_dtc(st, DTC_CLT_RANGE,   st->adc[ECU_ADC_CLT].fault_range,   0);
    ecu_update_dtc(st, DTC_IAT_RANGE,   st->adc[ECU_ADC_IAT].fault_range,   0);
    ecu_update_dtc(st, DTC_VBATT_LOW,   st->adc[ECU_ADC_VBATT].fault_range, 0);
    ecu_update_dtc(st, DTC_WDT_TIMEOUT, st->cpu.wdt_reset_flag,             1);

    /* Dual TPS1 + TPS2 correlation: v_tps1 + v_tps2 must equal ~5.0 V.
     * APP1/2 same complementary-track check. ETC stuck = TPS not tracking
     * the ECU's own target (open/short/stuck plate): |err| > 0.22 sustained
     * 400 ms (40 x 10 ms) so WOT slew transients (err < 0.1) never trip. */
    double tps_sum = st->adc[ECU_ADC_TPS1].v_filt_V + st->adc[ECU_ADC_TPS2].v_filt_V;
    int tps_fault  = (fabs(tps_sum - 5.0) > 0.45) ||
                     st->adc[ECU_ADC_TPS1].fault_range ||
                     st->adc[ECU_ADC_TPS2].fault_range;
    int app_fault  = 0;
    if (in->diag_en_mask & ECU_DIAG_EN_APP) {
        double app_sum = st->adc[ECU_ADC_APP1].v_filt_V + st->adc[ECU_ADC_APP2].v_filt_V;
        app_fault  = (fabs(app_sum - 5.0) > 0.45) ||
                     st->adc[ECU_ADC_APP1].fault_range ||
                     st->adc[ECU_ADC_APP2].fault_range;
    }
    {
        double tps_meas = ecu_fnd_clamp((st->adc[ECU_ADC_TPS1].v_filt_V - 0.5) / 4.0,
                                        0.0, 1.0);
        double track_err = fabs(ecu_fnd_clamp(in->etc_target_frac, 0.0, 1.0) - tps_meas);
        if (!tps_fault && !in->is_diesel && track_err > 0.22) {
            if (st->diag.etc_stuck_cnt < 1000) st->diag.etc_stuck_cnt++;
        } else if (st->diag.etc_stuck_cnt > 0) {
            st->diag.etc_stuck_cnt--;
        }
        st->diag.etc_stuck_fault = (st->diag.etc_stuck_cnt >= 40) ? 1 : 0;
    }
    st->diag.app_fault = app_fault;
    st->diag.tps_fault = tps_fault;
    ecu_update_dtc(st, DTC_TPS_CORR,
                   tps_fault || app_fault || st->diag.etc_stuck_fault, 1);

    if (st->cfg.cmp_ref_rise_deg >= 0.0) {
        int running_sync = (st->sync.mode != ECU_SYNC_NONE && st->sync.rpm > 150.0) ? 1 : 0;
        int cmp_lost = (running_sync && st->diag.cmp_silent_deg > 760.0) ? 1 : 0;
        int cam_corr = (running_sync && st->diag.cmp_phase_fault) ? 1 : 0;
        ecu_update_dtc(st, DTC_CMP_LOSS,       cmp_lost, 0);
        ecu_update_dtc(st, DTC_CAM_CRANK_CORR, cam_corr, 0);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_O2) {
        double v_o2 = st->adc[ECU_ADC_O2].v_filt_V;
        int o2_bad = (v_o2 < 0.25 || v_o2 > 4.75 || st->adc[ECU_ADC_O2].fault_range) ? 1 : 0;
        ecu_update_dtc(st, DTC_O2_FAULT, o2_bad, 0);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_RAIL) {
        double p_max_r = (st->cfg.p_rail_sens_max_pa > 1.0e4)
                         ? st->cfg.p_rail_sens_max_pa
                         : (in->is_diesel ? 2.0e8 : 5.0e5);
        double p_rail_meas = ecu_fnd_clamp((st->adc[ECU_ADC_RAIL_P].v_filt_V - 0.5) / 4.0, 0.0, 1.0) * p_max_r;
        int rail_low = (st->sync.mode == ECU_SYNC_FULL_720 && st->sync.rpm > 450.0 &&
                        st->diag.run_time_s >= 0.50 && in->p_rail_tgt_pa > 5.0e4 &&
                        (p_rail_meas < 0.65 * in->p_rail_tgt_pa ||
                         st->adc[ECU_ADC_RAIL_P].fault_range)) ? 1 : 0;
        ecu_update_dtc(st, DTC_RAIL_PRESS_LOW, rail_low, 0);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_OIL) {
        double oil_min    = (st->cfg.oil_min_diag_pa > 0.0) ? st->cfg.oil_min_diag_pa : 75000.0;
        double p_oil_meas = ecu_fnd_clamp((st->adc[ECU_ADC_OIL_P].v_filt_V - 0.5) / 4.0, 0.0, 1.0) * 8.0e5;
        int oil_low = (st->sync.mode == ECU_SYNC_FULL_720 && st->sync.rpm > 450.0 &&
                       st->diag.run_time_s >= 0.50 &&
                       (p_oil_meas < oil_min || st->adc[ECU_ADC_OIL_P].fault_range)) ? 1 : 0;
        ecu_update_dtc(st, DTC_OIL_PRESS_LOW, oil_low, 1);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_OVERHEAT) {
        double t_ov = (st->cfg.t_overheat_diag_K > 250.0) ? st->cfg.t_overheat_diag_K : 383.15;
        double T_clt_meas = ecu_decode_clt_ntc_K(st->adc[ECU_ADC_CLT].v_filt_V);
        int clt_hot = (!st->adc[ECU_ADC_CLT].fault_range && T_clt_meas >= t_ov) ? 1 : 0;
        ecu_update_dtc(st, DTC_CLT_OVERTEMP, clt_hot, 1);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_BOOST) {
        double p_ob = (st->cfg.p_overboost_diag_pa > 1.0e5) ? st->cfg.p_overboost_diag_pa : 235000.0;
        double p_boost_meas = 20000.0 + ecu_fnd_clamp((st->adc[ECU_ADC_BOOST_P].v_filt_V - 0.5) / 4.0, 0.0, 1.0) * 380000.0;
        int overboost = (st->sync.rpm > 1200.0 &&
                         (p_boost_meas > p_ob || st->adc[ECU_ADC_BOOST_P].fault_range)) ? 1 : 0;
        ecu_update_dtc(st, DTC_OVERBOOST, overboost, 1);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_IGN) {
        ecu_update_dtc(st, DTC_IGN_PRIMARY, in->ign_shunt_fault ? 1 : 0, 0);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_INJ) {
        ecu_update_dtc(st, DTC_INJ_CIRCUIT, in->inj_shunt_fault ? 1 : 0, 0);
    }

    if (in->diag_en_mask & ECU_DIAG_EN_DPF) {
        double dp_dpf_meas = ecu_fnd_clamp((st->adc[ECU_ADC_DPF_DP].v_filt_V - 0.5) / 4.0, 0.0, 1.0) * 50000.0;
        double k_clean = (st->cfg.dpf_k_clean_diag > 0.0) ? st->cfg.dpf_k_clean_diag : 3.5e5;
        double dp_clean = k_clean * in->mdot_exh_est_kgs * in->mdot_exh_est_kgs;
        int dpf_clog = (in->is_diesel &&
                        (st->adc[ECU_ADC_DPF_DP].fault_range ||
                         (in->mdot_exh_est_kgs > 0.005 &&
                          dp_dpf_meas > fmax(1500.0, 6.0 * dp_clean)))) ? 1 : 0;
        ecu_update_dtc(st, DTC_DPF_CLOGGED, dpf_clog, 0);
    }

    int32_t cnt = 0;
    for (int i = 1; i < ECU_DTC_MAX; i++) {
        if (st->diag.status[i] == DTC_ST_CONFIRMED) cnt++;
    }
    st->diag.active_count = cnt;
    st->diag.mil_on       = (cnt > 0) ? 1 : 0;
}

void core_ecu_step(EcuFoundationState *st, const EcuSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;

    st->cpu.sim_time_s += dt_s;

    /* 1. High-rate CKP/CMP edge capture (runs every call) */
    ecu_run_sync(st, in->ckp_dig, in->cmp_dig, dt_s);
    if (st->sync.mode != ECU_SYNC_NONE && st->sync.rpm > 400.0) {
        st->diag.run_time_s += dt_s;
    } else if (st->sync.rpm < 200.0) {
        st->diag.run_time_s = 0.0;
    }

    /* 2. Watchdog Timer */
    if (in->kick_wdt) {
        st->cpu.wdt_timer_s = 0.0;
    } else {
        st->cpu.wdt_timer_s += dt_s;
        if (st->cpu.wdt_timer_s >= st->cfg.wdt_timeout_s) {
            st->cpu.wdt_reset_flag = 1;
        }
    }

    /* 3. Multi-rate deterministic task scheduler (1 ms / 10 ms / 100 ms) */
    double work = 0.08;
    st->cpu.cnt_1ms++;
    ecu_run_adc_1ms(st, in->adc_raw);

    st->cpu.acc_10ms_s += dt_s;
    if (st->cpu.acc_10ms_s + 1e-12 >= 0.010) {
        st->cpu.acc_10ms_s -= 0.010;
        st->cpu.cnt_10ms++;
        ecu_run_diag_10ms(st, in);
        work += 0.15;
    }

    st->cpu.acc_100ms_s += dt_s;
    if (st->cpu.acc_100ms_s + 1e-12 >= 0.100) {
        st->cpu.acc_100ms_s -= 0.100;
        st->cpu.cnt_100ms++;
        work += 0.10;
    }
    st->cpu.cpu_load_frac = work;

    /* 4. Populate decoupled Socket Out */
    st->out.sync_mode        = st->sync.mode;
    st->out.mil_on           = st->diag.mil_on;
    st->out.limp_home        = st->diag.limp_home;
    st->out.dtc_active_count = st->diag.active_count;
    st->out.rpm              = st->sync.rpm;
    st->out.crank_angle_deg  = st->sync.crank_angle_deg;
    st->out.wdt_reset_flag   = st->cpu.wdt_reset_flag;
    for (int i = 0; i < ECU_ADC_CHANNELS; i++) {
        st->out.v_filt_V[i] = st->adc[i].v_filt_V;
    }
}
