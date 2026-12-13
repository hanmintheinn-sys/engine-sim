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

    for (int i = 0; i < ECU_ADC_CHANNELS; i++) {
        st->adc[i].v_min_V  = 0.15;
        st->adc[i].v_max_V  = 4.85;
        st->adc[i].v_filt_V = 2.5;
    }
    /* V_BATT divider (e.g. 1/4 divider: 12V -> 3.0V, valid 2.0..4.5V) */
    st->adc[ECU_ADC_VBATT].v_min_V  = 2.0;
    st->adc[ECU_ADC_VBATT].v_max_V  = 4.5;
    st->adc[ECU_ADC_VBATT].v_filt_V = 3.45;
}

void core_ecu_clear_dtcs(EcuFoundationState *st) {
    if (!st) return;
    memset(&st->diag, 0, sizeof(st->diag));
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

static void ecu_run_sync(EcuFoundationState *st, int ckp_dig, int cmp_dig) {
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

static void ecu_run_diag_10ms(EcuFoundationState *st) {
    ecu_update_dtc(st, DTC_MAP_RANGE,   st->adc[ECU_ADC_MAP].fault_range,   0);
    ecu_update_dtc(st, DTC_CLT_RANGE,   st->adc[ECU_ADC_CLT].fault_range,   0);
    ecu_update_dtc(st, DTC_IAT_RANGE,   st->adc[ECU_ADC_IAT].fault_range,   0);
    ecu_update_dtc(st, DTC_VBATT_LOW,   st->adc[ECU_ADC_VBATT].fault_range, 0);
    ecu_update_dtc(st, DTC_WDT_TIMEOUT, st->cpu.wdt_reset_flag,             1);

    /* Dual TPS1 + TPS2 correlation: v_tps1 + v_tps2 must equal ~5.0 V */
    double tps_sum = st->adc[ECU_ADC_TPS1].v_filt_V + st->adc[ECU_ADC_TPS2].v_filt_V;
    int tps_fault  = (fabs(tps_sum - 5.0) > 0.45) ||
                     st->adc[ECU_ADC_TPS1].fault_range ||
                     st->adc[ECU_ADC_TPS2].fault_range;
    ecu_update_dtc(st, DTC_TPS_CORR, tps_fault, 1);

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
    ecu_run_sync(st, in->ckp_dig, in->cmp_dig);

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
        ecu_run_diag_10ms(st);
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
