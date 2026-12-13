#include "core_oil_circuit.h"
#include <math.h>
#include <string.h>

static const double OC_PI = 3.14159265358979323846;

static double oc_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_oil_circuit_init(OilCircuitState *st, OilPumpDriveType drv) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    OilCircuitCfg *c = &st->cfg;
    c->drive_type          = drv;
    c->elec_max_omega_rads = 350.0; /* ~3340 RPM electric pump */

    switch (drv) {
        case OP_DRV_CHAIN:
            c->drive_ratio = 0.85; c->drive_eff = 0.96; break;
        case OP_DRV_GEAR:
            c->drive_ratio = 1.00; c->drive_eff = 0.97; break;
        case OP_DRV_CAM_SHAFT:
            c->drive_ratio = 0.50; c->drive_eff = 0.94; break;
        case OP_DRV_ELECTRIC:
            c->drive_ratio = 0.00; c->drive_eff = 0.85; break;
        case OP_DRV_CRANK_DIRECT:
        default:
            c->drive_ratio = 1.00; c->drive_eff = 0.99; break;
    }

    c->disp_m3_rev        = 1.50e-5;  /* 15 cc/rev */
    c->vol_eff            = 0.90;
    c->mech_eff           = 0.82;
    c->slip_c_eq          = 6.0e-13;  /* internal rotor tip slip */
    c->p_relief_crack_pa  = 4.5e5;    /* 4.5 bar relief valve */
    c->k_relief           = 2.0e-8;
    c->c_filter_clean     = 2.0e-10;  /* ~0.3 bar drop when clean */
    c->filter_clog_frac   = 0.0;
    c->dp_bypass_crack_pa = 1.0e5;    /* 1.0 bar filter bypass crack */
    c->k_bypass           = 1.5e-8;
    c->gallery_c_eq       = 1.4e-11;  /* main bearings + jets */
}

void core_oil_circuit_step(OilCircuitState *st, double omega_crank_rads,
                           double elec_cmd_duty, double mu_Pa_s, double dt_s) {
    if (!st || dt_s <= 0.0) return;
    const OilCircuitCfg *c = &st->cfg;
    double mu = (mu_Pa_s > 1.5e-3) ? mu_Pa_s : 1.5e-3;

    /* 1. Drive Type Link -> Pump Shaft Speed */
    double w_pump = 0.0;
    if (!c->fault_drive_broken) {
        if (c->drive_type == OP_DRV_ELECTRIC) {
            w_pump = oc_clamp(elec_cmd_duty, 0.0, 1.0) * c->elec_max_omega_rads;
        } else {
            w_pump = fabs(omega_crank_rads) * c->drive_ratio;
        }
    }
    st->omega_pump_rads = w_pump;

    /* 2. Pump Ideal Flow & Pickup Starvation */
    double rev_s  = w_pump / (2.0 * OC_PI);
    double starve = oc_clamp(c->fault_pickup_clog_frac, 0.0, 1.0);
    double Q_ideal = c->vol_eff * c->disp_m3_rev * rev_s * (1.0 - starve);

    /* 3. Equivalent Conductances: Slip + Filter/Bypass + Gallery */
    double G_slip   = c->slip_c_eq / mu;
    double G_gal    = c->gallery_c_eq / mu;
    double clog     = oc_clamp(c->filter_clog_frac, 0.0, 0.99);
    double G_f_med  = (c->c_filter_clean * (1.0 - clog)) / mu;

    /* Series combination of filter media + gallery (before bypass check) */
    double G_branch = (G_f_med * G_gal) / (G_f_med + G_gal);
    double G_down   = G_slip + G_branch;
    if (c->fault_relief_stuck_open) {
        G_down += c->k_relief;
    }

    /* 4. Solve Pump Outlet Pressure with Relief Valve */
    double p_unclamped = (G_down > 1e-18) ? (Q_ideal / G_down) : 0.0;
    double p_pump_tgt  = p_unclamped;
    double Q_rel       = 0.0;
    int32_t rel_open   = c->fault_relief_stuck_open ? 1 : 0;

    if (!c->fault_relief_stuck_open && !c->fault_relief_stuck_closed &&
        p_unclamped > c->p_relief_crack_pa) {
        double p_cr = c->p_relief_crack_pa;
        p_pump_tgt  = (Q_ideal + c->k_relief * p_cr) / (G_down + c->k_relief);
        Q_rel       = c->k_relief * (p_pump_tgt - p_cr);
        rel_open    = 1;
    }

    /* Hydraulic compliance lag (tau = 0.015 s) */
    double alpha = oc_clamp(dt_s / 0.015, 0.0, 1.0);
    st->p_pump_pa += alpha * (p_pump_tgt - st->p_pump_pa);
    double p_p = st->p_pump_pa;

    /* 5. Solve Filter Media vs Filter Bypass Valve -> Gallery Pressure */
    double p_gal_no_byp = p_p * (G_f_med / (G_f_med + G_gal));
    double dp_no_byp    = p_p - p_gal_no_byp;

    double p_gal   = p_gal_no_byp;
    double dp_f    = dp_no_byp;
    double Q_byp   = 0.0;
    int32_t byp_op = 0;

    if (dp_no_byp > c->dp_bypass_crack_pa) {
        /* KCL at gallery node: G_f_med*(p_p - p_gal) + k_byp*(p_p - p_gal - dp_cr) = G_gal*p_gal */
        double num = (G_f_med + c->k_bypass) * p_p - c->k_bypass * c->dp_bypass_crack_pa;
        double den = G_f_med + c->k_bypass + G_gal;
        p_gal  = (den > 1e-18) ? (num / den) : 0.0;
        if (p_gal < 0.0) p_gal = 0.0;
        dp_f   = p_p - p_gal;
        Q_byp  = c->k_bypass * (dp_f - c->dp_bypass_crack_pa);
        if (Q_byp < 0.0) Q_byp = 0.0;
        byp_op = 1;
    }

    double Q_f_med = G_f_med * dp_f;
    double Q_gal   = Q_f_med + Q_byp;
    double Q_slip  = G_slip * p_p;
    double Q_pump  = (Q_ideal > Q_slip) ? (Q_ideal - Q_slip) : 0.0;

    /* 6. Mechanical Power & Crankshaft Drag Torque */
    double P_hyd  = p_p * Q_ideal;
    double eff_t  = (c->mech_eff * c->drive_eff > 0.1) ? (c->mech_eff * c->drive_eff) : 0.1;
    double P_mech = P_hyd / eff_t;
    double tau_crk = 0.0;
    if (c->drive_type != OP_DRV_ELECTRIC && !c->fault_drive_broken && fabs(omega_crank_rads) > 1.0) {
        tau_crk = P_mech / fabs(omega_crank_rads);
    }

    st->Q_pump_m3s         = Q_pump;
    st->Q_relief_m3s       = Q_rel;
    st->Q_filter_media_m3s = Q_f_med;
    st->Q_bypass_m3s       = Q_byp;
    st->Q_gallery_m3s      = Q_gal;
    st->dp_filter_pa       = dp_f;
    st->p_gallery_pa       = p_gal;
    st->tau_crank_drag_Nm  = tau_crk;
    st->P_pump_mech_W      = P_mech;
    st->relief_open        = rel_open;
    st->bypass_open        = byp_op;
}
