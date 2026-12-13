#include "core_ignition.h"
#include <math.h>
#include <string.h>

void core_ign_init_default(IgnitionCoilState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    IgnitionCoilCfg *c = &st->cfg;
    c->L_pri_H          = 0.0040;   /* 4.0 mH COP primary */
    c->R_pri_Ohm        = 0.60;     /* 0.6 Ohm */
    c->I_limit_A        = 10.0;     /* 10 A igniter clamp */
    c->v_igbt_sat_V     = 0.40;

    c->eta_transfer     = 0.65;
    c->k_v_sec_V_per_A  = 5000.0;   /* 8 A -> 40 kV */
    c->v_sec_max_V      = 45000.0;  /* 45 kV ceiling */
    c->plug_gap_m       = 0.0009;   /* 0.9 mm gap */
    c->v_bd_base_V      = 2000.0;
    c->k_paschen_VK_Pam = 7000.0;   /* ~10.4 kV @ 8 bar, 600 K, 0.9 mm */
    c->E_min_ignite_J   = 0.015;    /* 15 mJ minimum ignition energy */
    c->P_arc_W          = 50.0;
}

double core_ign_breakdown_V(const IgnitionCoilCfg *c, double p_cyl_pa, double T_cyl_K) {
    if (!c) return 0.0;
    double p = (p_cyl_pa > 1.0e4) ? p_cyl_pa : 1.0e4;
    double T = (T_cyl_K  > 200.0) ? T_cyl_K  : 200.0;
    double d = (c->plug_gap_m > 1e-5) ? c->plug_gap_m : 1e-5;
    return c->v_bd_base_V + c->k_paschen_VK_Pam * (p / T) * d;
}

void core_ign_step(IgnitionCoilState *st, const IgnitionSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const IgnitionCoilCfg *c = &st->cfg;
    IgnitionSocketOut *o = &st->out;

    o->spark_fired    = 0;
    o->misfire_flag   = 0;
    o->E_spark_J      = 0.0;
    o->arc_duration_s = 0.0;
    o->v_sec_avail_V  = 0.0;
    o->v_breakdown_V  = core_ign_breakdown_V(c, in->p_cyl_pa, in->T_cyl_K);

    int dwell = (in->dwell_cmd != 0) ? 1 : 0;

    if (c->fault_open_pri) {
        st->I_pri_A   = 0.0;
        o->I_pri_A    = 0.0;
        o->E_stored_J = 0.0;
        if (st->prev_dwell == 1 && dwell == 0) {
            o->misfire_flag = 1;
        }
        st->prev_dwell = dwell;
        return;
    }

    if (dwell) {
        /* Exact discrete L/R charging: I(t+dt) = I_ss + (I - I_ss) * exp(-R*dt/L) */
        double v_eff = in->v_bus_V - c->v_igbt_sat_V;
        if (v_eff < 0.0) v_eff = 0.0;
        double R = (c->R_pri_Ohm > 1e-4) ? c->R_pri_Ohm : 1e-4;
        double L = (c->L_pri_H   > 1e-6) ? c->L_pri_H   : 1e-6;
        double I_ss = v_eff / R;
        double decay = exp(-(R * dt_s) / L);
        st->I_pri_A = I_ss + (st->I_pri_A - I_ss) * decay;
        if (st->I_pri_A > c->I_limit_A) st->I_pri_A = c->I_limit_A;
        if (st->I_pri_A < 0.0)          st->I_pri_A = 0.0;
    } else if (st->prev_dwell == 1) {
        /* Falling edge of dwell -> inductive kick & spark discharge */
        double I_fire = st->I_pri_A;
        double E_mag  = 0.5 * c->L_pri_H * I_fire * I_fire;

        double v_avail = c->k_v_sec_V_per_A * I_fire;
        if (v_avail > c->v_sec_max_V) v_avail = c->v_sec_max_V;
        if (c->fault_open_sec)    v_avail = 0.0;
        if (c->fault_plug_fouled) v_avail *= 0.15; /* shunt carbon leak */
        o->v_sec_avail_V = v_avail;

        if (!c->fault_open_sec && v_avail >= o->v_breakdown_V) {
            double E_sp = E_mag * c->eta_transfer;
            if (E_sp >= c->E_min_ignite_J) {
                o->spark_fired    = 1;
                o->misfire_flag   = 0;
                o->E_spark_J      = E_sp;
                o->arc_duration_s = (c->P_arc_W > 1.0) ? (E_sp / c->P_arc_W) : 0.0;
            } else {
                o->misfire_flag = 1;
            }
        } else {
            o->misfire_flag = 1;
        }
        st->I_pri_A = 0.0;
    } else {
        st->I_pri_A = 0.0;
    }

    o->I_pri_A    = st->I_pri_A;
    o->E_stored_J = 0.5 * c->L_pri_H * st->I_pri_A * st->I_pri_A;
    st->prev_dwell = dwell;
}
