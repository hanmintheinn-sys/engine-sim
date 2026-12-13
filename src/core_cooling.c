#include "core_cooling.h"
#include <math.h>
#include <string.h>

static double cl_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

double core_cooling_boil_temp(double p_gauge_pa) {
    /* Pressurized 50/50 water-glycol boiling point approximation [K]
     * 0 Pa gauge -> 373.15 K (100 C), 1.1e5 Pa gauge -> ~396.25 K (123.1 C) */
    double p_pos = (p_gauge_pa > 0.0) ? p_gauge_pa : 0.0;
    return 373.15 + 2.1e-4 * p_pos;
}

void core_cooling_init(CoolingState *st, CoolPumpDriveType drv, double T_init_K) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    CoolingCfg *c = &st->cfg;
    c->drive_type          = drv;
    c->elec_max_omega_rads = 320.0;

    switch (drv) {
        case WP_DRV_TIMING_BELT:
            c->drive_ratio = 1.05; c->drive_eff = 0.97; break;
        case WP_DRV_GEAR:
            c->drive_ratio = 1.00; c->drive_eff = 0.98; break;
        case WP_DRV_ELECTRIC:
            c->drive_ratio = 0.00; c->drive_eff = 0.85; break;
        case WP_DRV_BELT:
        default:
            c->drive_ratio = 1.15; c->drive_eff = 0.95; break;
    }

    c->k_flow_m3_per_rad      = 4.0e-6;  /* ~1.2 L/s at 2500 crank RPM */
    c->k_torque_Nms2_per_rad2 = 1.2e-5;  /* ~1.1 Nm at 300 rad/s       */

    c->T_thermo_crack_K       = 355.15;  /* 82 C */
    c->T_thermo_full_K        = 368.15;  /* 95 C */
    c->bypass_leak_frac       = 0.02;

    c->UA_rad_base_W_per_K    = 45.0;
    c->k_rad_air_W_per_Kms    = 35.0;
    c->v_fan_max_ms           = 8.0;
    c->T_fan_on_K             = 368.15;  /* 95 C */
    c->T_fan_full_K           = 375.15;  /* 102 C */

    c->rho_coolant_kg_m3      = 1040.0;
    c->cp_coolant_J_kgK       = 3800.0;
    c->m_eng_coolant_kg       = 4.5;
    c->m_rad_coolant_kg       = 3.0;
    c->p_cap_gauge_pa         = 1.1e5;   /* 1.1 bar cap */
    c->T_overheat_K           = 383.15;  /* 110 C */

    double T0 = (T_init_K > 230.0) ? T_init_K : 298.15;
    st->T_eng_K  = T0;
    st->T_rad_K  = T0;
    st->T_boil_K = core_cooling_boil_temp(c->p_cap_gauge_pa);
}

void core_cooling_step(CoolingState *st, double omega_crank_rads,
                       double elec_pump_duty, double Q_eng_heat_W,
                       double v_veh_ms, double T_amb_K, double dt_s) {
    if (!st || dt_s <= 0.0) return;
    const CoolingCfg *c = &st->cfg;

    /* 1. Water Pump Drive Link -> Speed, Flow & Crank Drag */
    double w_pump = 0.0;
    if (!c->fault_drive_broken) {
        if (c->drive_type == WP_DRV_ELECTRIC) {
            w_pump = cl_clamp(elec_pump_duty, 0.0, 1.0) * c->elec_max_omega_rads;
        } else {
            w_pump = fabs(omega_crank_rads) * c->drive_ratio;
        }
    }
    st->omega_pump_rads = w_pump;
    st->Q_pump_m3s      = c->k_flow_m3_per_rad * w_pump;

    double tau_pump = c->k_torque_Nms2_per_rad2 * w_pump * w_pump;
    double eff      = (c->drive_eff > 0.1) ? c->drive_eff : 0.1;
    st->P_pump_mech_W = (tau_pump * w_pump) / eff;

    if (c->drive_type != WP_DRV_ELECTRIC && !c->fault_drive_broken && fabs(omega_crank_rads) > 1.0) {
        st->tau_crank_drag_Nm = st->P_pump_mech_W / fabs(omega_crank_rads);
    } else {
        st->tau_crank_drag_Nm = 0.0;
    }

    /* 2. Wax Thermostat Opening Curve */
    double th_open = 0.0;
    if (c->fault_thermo_stuck_closed) {
        th_open = 0.0;
    } else if (c->fault_thermo_stuck_open) {
        th_open = 1.0;
    } else {
        double span = c->T_thermo_full_K - c->T_thermo_crack_K;
        if (span < 0.5) span = 0.5;
        double u = cl_clamp((st->T_eng_K - c->T_thermo_crack_K) / span, 0.0, 1.0);
        /* Smooth S-curve wax expansion */
        th_open = u * u * (3.0 - 2.0 * u);
    }
    st->thermo_open_frac = th_open;

    double flow_frac = c->fault_thermo_stuck_closed
                     ? 0.0
                     : (c->bypass_leak_frac + (1.0 - c->bypass_leak_frac) * th_open);
    st->Q_rad_m3s = st->Q_pump_m3s * flow_frac;

    /* 3. Electric Fan PWM Control */
    double fan_d = 0.0;
    if (!c->fault_fan_failed) {
        double fspan = c->T_fan_full_K - c->T_fan_on_K;
        if (fspan < 0.5) fspan = 0.5;
        fan_d = cl_clamp((st->T_eng_K - c->T_fan_on_K) / fspan, 0.0, 1.0);
    }
    st->fan_duty = fan_d;

    /* 4. Radiator Heat Rejection & Two-Node Thermal Balance */
    double v_air = (v_veh_ms > 0.0 ? v_veh_ms : 0.0) + fan_d * c->v_fan_max_ms;
    double UA_rad = c->UA_rad_base_W_per_K + c->k_rad_air_W_per_Kms * v_air;
    double Q_rad_air = UA_rad * (st->T_rad_K - T_amb_K);
    st->Q_rad_reject_W = Q_rad_air;

    double mdot_rad = c->rho_coolant_kg_m3 * st->Q_rad_m3s;
    double Q_exch   = mdot_rad * c->cp_coolant_J_kgK * (st->T_eng_K - st->T_rad_K);

    double C_eng = c->m_eng_coolant_kg * c->cp_coolant_J_kgK;
    double C_rad = c->m_rad_coolant_kg * c->cp_coolant_J_kgK;

    double dT_eng = (Q_eng_heat_W - Q_exch) / C_eng;
    double dT_rad = (Q_exch - Q_rad_air)    / C_rad;

    st->T_eng_K = cl_clamp(st->T_eng_K + dT_eng * dt_s, 233.15, 500.0);
    st->T_rad_K = cl_clamp(st->T_rad_K + dT_rad * dt_s, 233.15, 500.0);

    /* 5. Boiling Point & Overheat Detection */
    double p_cap = c->fault_cap_leak ? 0.0 : c->p_cap_gauge_pa;
    st->T_boil_K      = core_cooling_boil_temp(p_cap);
    st->overheat_flag = (st->T_eng_K >= c->T_overheat_K) ? 1 : 0;
    st->boiling_flag  = (st->T_eng_K >= st->T_boil_K)    ? 1 : 0;
}
