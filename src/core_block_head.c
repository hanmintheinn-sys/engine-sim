#include "core_block_head.h"
#include <math.h>
#include <string.h>

static double bh_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_bh_metal_init(MetalProps *mp, MetalMaterial mat) {
    if (!mp) return;
    memset(mp, 0, sizeof(*mp));
    mp->mat = mat;
    switch (mat) {
        case MAT_ALUMINUM_356:
            mp->rho_kg_m3   = 2680.0;
            mp->cp_J_kgK    = 900.0;
            mp->k_cond_W_mK = 155.0;
            mp->cte_per_K   = 22.0e-6;
            mp->E_young_pa  = 72.0e9;
            mp->T_warp_K    = 415.15; /* 142 C aluminum warpage onset */
            break;
        case MAT_CGI_IRON:
            mp->rho_kg_m3   = 7100.0;
            mp->cp_J_kgK    = 470.0;
            mp->k_cond_W_mK = 38.0;
            mp->cte_per_K   = 11.8e-6;
            mp->E_young_pa  = 145.0e9;
            mp->T_warp_K    = 473.15; /* 200 C */
            break;
        case MAT_BILLET_6061:
            mp->rho_kg_m3   = 2700.0;
            mp->cp_J_kgK    = 896.0;
            mp->k_cond_W_mK = 167.0;
            mp->cte_per_K   = 23.6e-6;
            mp->E_young_pa  = 69.0e9;
            mp->T_warp_K    = 423.15; /* 150 C */
            break;
        case MAT_CAST_IRON:
        default:
            mp->rho_kg_m3   = 7200.0;
            mp->cp_J_kgK    = 460.0;
            mp->k_cond_W_mK = 50.0;
            mp->cte_per_K   = 11.5e-6;
            mp->E_young_pa  = 110.0e9;
            mp->T_warp_K    = 463.15; /* 190 C */
            break;
    }
}

int core_bh_validate(BlockHeadCfg *c) {
    if (!c) return -1;
    if (c->n_cyl < 1 || c->bore_nom_m <= 0.01) return -1;
    if (c->vol_block_metal_m3 <= 1e-5 || c->vol_head_metal_m3 <= 1e-5) return -1;

    c->m_block_kg  = c->block_mat.rho_kg_m3 * c->vol_block_metal_m3;
    c->m_head_kg   = c->head_mat.rho_kg_m3  * c->vol_head_metal_m3;
    c->m_total_kg  = c->m_block_kg + c->m_head_kg + c->m_internals_kg;
    c->C_block_J_K = c->m_block_kg * c->block_mat.cp_J_kgK;
    c->C_head_J_K  = c->m_head_kg  * c->head_mat.cp_J_kgK;

    /* Scale structural knock-mode stiffness with block Young's modulus */
    double e_scale = c->block_mat.E_young_pa / 110.0e9;
    c->k_struct_Nm = c->k_struct_ref_Nm * e_scale;
    return 0;
}

void core_bh_init(BlockHeadState *st, MetalMaterial block_mat,
                  MetalMaterial head_mat, double T_init_K) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    BlockHeadCfg *c = &st->cfg;
    core_bh_metal_init(&c->block_mat, block_mat);
    core_bh_metal_init(&c->head_mat,  head_mat);

    c->n_cyl              = 4;
    c->bore_nom_m         = 0.086;     /* 86 mm bore */
    c->vol_block_metal_m3 = 0.0065;    /* ~46.8 kg Cast Iron / ~17.4 kg Al */
    c->vol_head_metal_m3  = 0.0045;    /* ~12.1 kg Al head */
    c->m_internals_kg     = 45.0;

    c->UA_gasket_W_K      = 85.0;
    c->UA_cool_block_W_K  = 420.0;
    c->UA_cool_head_W_K   = 520.0;
    c->UA_oil_block_W_K   = 90.0;
    c->UA_amb_block_W_K   = 18.0;
    c->UA_amb_head_W_K    = 14.0;

    c->k_warp_m_per_Ks    = 2.0e-7;    /* 0.05 mm in ~5 s at 50 K over-temp */
    c->warp_blow_thresh_m = 5.0e-5;    /* 0.05 mm head flatness limit */
    c->gasket_leak_max_m2 = 6.0e-6;    /* 6 mm^2 blown gasket passage */

    c->k_mount_Nm         = 1.1e6;
    c->c_mount_Nsm        = 3200.0;
    c->m_struct_eff_kg    = 4.0;
    c->k_struct_ref_Nm    = 6.4e8;     /* ~2 kHz block structural mode */
    c->c_struct_Nsm       = 8000.0;

    core_bh_validate(c);

    double T0 = (T_init_K > 230.0) ? T_init_K : 298.15;
    st->T_block_K = T0;
    st->T_head_K  = T0;
}

void core_bh_step(BlockHeadState *st, const BlockHeadSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const BlockHeadCfg *c = &st->cfg;
    BlockHeadSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    /* 1. 2-Node Metal Thermal Balance (Block + Cylinder Head) */
    double flow_f = bh_clamp(in->coolant_flow_frac, 0.0, 1.0);
    double ua_cb  = c->UA_cool_block_W_K * flow_f;
    double ua_ch  = c->UA_cool_head_W_K  * flow_f;

    double Q_hb      = c->UA_gasket_W_K * (st->T_head_K - st->T_block_K);
    double Q_blk_c   = ua_cb * (st->T_block_K - in->T_coolant_K);
    double Q_hd_c    = ua_ch * (st->T_head_K  - in->T_coolant_K);
    double Q_blk_oil = c->UA_oil_block_W_K * (st->T_block_K - in->T_oil_K);
    double Q_blk_amb = c->UA_amb_block_W_K * (st->T_block_K - in->T_amb_K);
    double Q_hd_amb  = c->UA_amb_head_W_K  * (st->T_head_K  - in->T_amb_K);

    double dT_blk = (in->Q_fric_block_W + Q_hb - Q_blk_c - Q_blk_oil - Q_blk_amb) / c->C_block_J_K;
    double dT_hd  = (in->Q_comb_head_W  - Q_hb - Q_hd_c  - Q_hd_amb)              / c->C_head_J_K;

    st->T_block_K = bh_clamp(st->T_block_K + dT_blk * dt_s, 223.15, 900.0);
    st->T_head_K  = bh_clamp(st->T_head_K  + dT_hd  * dt_s, 223.15, 1000.0);

    /* 2. Bore Thermal Expansion, Head Warpage & Head Gasket Integrity */
    double d_bore = c->bore_nom_m * c->block_mat.cte_per_K * (st->T_block_K - 293.15);
    if (st->T_head_K > c->head_mat.T_warp_K) {
        st->head_warp_m += c->k_warp_m_per_Ks * (st->T_head_K - c->head_mat.T_warp_K) * dt_s;
    }

    int32_t blown = (c->fault_gasket_blown || st->head_warp_m >= c->warp_blow_thresh_m) ? 1 : 0;
    double leak_a = 0.0;
    if (blown) {
        double sev = c->fault_gasket_blown ? 1.0
                   : bh_clamp(st->head_warp_m / (2.0 * c->warp_blow_thresh_m), 0.25, 1.0);
        leak_a = c->gasket_leak_max_m2 * sev;
    }

    /* 3. Engine Mount Rigid-Body Vibration (disabled when core_balance_mount is authoritative) */
    double a_m = 0.0;
    if (!c->mount_external) {
        double k_m = c->fault_mount_torn ? (0.20 * c->k_mount_Nm)  : c->k_mount_Nm;
        double c_m = c->fault_mount_torn ? (0.25 * c->c_mount_Nsm) : c->c_mount_Nsm;
        a_m = (in->F_shaking_N - k_m * st->y_mount_m - c_m * st->v_mount_ms) / c->m_total_kg;
        st->v_mount_ms += a_m * dt_s;
        st->y_mount_m  += st->v_mount_ms * dt_s;
    } else {
        st->v_mount_ms = 0.0;
        st->y_mount_m  = 0.0;
    }

    /* 4. Block High-Frequency Structural Knock Mode (CFL/Euler stability sub-stepped) */
    double omega_n = sqrt(c->k_struct_Nm / ((c->m_struct_eff_kg > 1.0e-3) ? c->m_struct_eff_kg : 1.0e-3));
    double dt_stab = 0.5 / ((omega_n > 1.0) ? omega_n : 1.0);
    int sub = (int)ceil(dt_s / dt_stab);
    if (sub < 8) sub = 8;
    if (sub > 8192) sub = 8192;
    double dt_sub = dt_s / (double)sub;
    double a_s = 0.0;
    for (int s = 0; s < sub; s++) {
        a_s = (in->F_comb_impact_N - c->k_struct_Nm * st->x_struct_m
                                   - c->c_struct_Nsm * st->v_struct_ms) / c->m_struct_eff_kg;
        st->v_struct_ms += a_s * dt_sub;
        st->x_struct_m  += st->v_struct_ms * dt_sub;
    }

    o->T_block_K           = st->T_block_K;
    o->T_head_K            = st->T_head_K;
    o->Q_to_coolant_W      = Q_blk_c + Q_hd_c;
    o->Q_to_oil_W          = Q_blk_oil;
    o->Q_to_ambient_W      = Q_blk_amb + Q_hd_amb;
    o->bore_hot_m          = c->bore_nom_m + d_bore;
    o->d_bore_thermal_m    = d_bore;
    o->head_warp_m         = st->head_warp_m;
    o->gasket_leak_area_m2 = leak_a;
    o->y_mount_m           = st->y_mount_m;
    o->a_mount_ms2         = a_m;
    o->a_knock_sensor_ms2  = a_s;
    o->gasket_blown_flag   = blown;
}
