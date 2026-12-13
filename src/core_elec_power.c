#include "core_elec_power.h"
#include <math.h>
#include <string.h>

static double ep_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_elec_init_default(ElecPowerSystem *sys) {
    if (!sys) return;
    memset(sys, 0, sizeof(*sys));

    /* 12V 60Ah Lead-Acid (6S1P), SI capacity = 60 * 3600 = 216,000 C */
    sys->batt.n_series       = 6;
    sys->batt.n_parallel     = 1;
    sys->batt.q_cell_C       = 216000.0;
    sys->batt.v_cell_empty_V = 1.92;
    sys->batt.v_cell_full_V  = 2.12;
    sys->batt.r_cell_ref_Ohm = 0.0020;   /* 6 * 4 mOhm = 24 mOhm pack */
    sys->batt.r_temp_beta_K  = 1500.0;
    sys->batt.soc            = 0.85;
    sys->batt.T_batt_K       = 298.15;

    /* Starter cable: 1.5 m, 25 mm^2 (25e-6 m^2) copper */
    sys->wire_starter.length_m         = 1.5;
    sys->wire_starter.area_m2          = 25.0e-6;
    sys->wire_starter.rho_ref_Ohm_m    = 1.68e-8;
    sys->wire_starter.alpha_temp_per_K = 0.00393;
    sys->wire_starter.T_wire_K         = 298.15;

    /* Alternator B+ cable: 1.2 m, 10 mm^2 (10e-6 m^2) copper */
    sys->wire_alt.length_m         = 1.2;
    sys->wire_alt.area_m2          = 10.0e-6;
    sys->wire_alt.rho_ref_Ohm_m    = 1.68e-8;
    sys->wire_alt.alpha_temp_per_K = 0.00393;
    sys->wire_alt.T_wire_K         = 298.15;

    /* Starter solenoid switch */
    sys->sw_starter.r_on_Ohm       = 0.0020;
    sys->sw_starter.r_off_Ohm      = 1.0e7;
    sys->sw_starter.r_corroded_Ohm = 0.060;
    sys->sw_starter.v_pullin_V     = 7.5;
    sys->sw_starter.fault          = SW_OK;

    /* 12V DC Starter Motor (SI) */
    sys->starter.gear_ratio     = 13.2;
    sys->starter.gear_eff       = 0.85;
    sys->starter.R_armature_Ohm = 0.018;
    sys->starter.k_t_Nm_per_A   = 0.025;
    sys->starter.k_e_Vs_per_rad = 0.025;
    sys->starter.I_no_load_A    = 35.0;

    /* 120 A Automotive Alternator (SI) */
    sys->alt.belt_ratio        = 2.5;
    sys->alt.R_field_Ohm       = 3.5;
    sys->alt.R_stator_Ohm      = 0.06;
    sys->alt.k_react_Ohm_s_rad = 0.00012;
    sys->alt.k_emf_Vs_per_Arad = 0.014;
    sys->alt.v_diode_drop_V    = 1.4;
    sys->alt.I_max_A           = 120.0;
    sys->alt.mech_eff          = 0.65;

    /* PI Voltage Regulator (14.2 V @ 298.15 K) */
    sys->reg.v_set_ref_V         = 14.2;
    sys->reg.v_temp_comp_V_per_K = -0.024;
    sys->reg.kp                  = 0.08;
    sys->reg.ki                  = 2.0;
    sys->reg.integrator          = 0.30;
    sys->reg.duty_field          = 0.30;

    sys->v_ocv_V    = core_elec_batt_ocv(&sys->batt);
    sys->r_batt_Ohm = core_elec_batt_R(&sys->batt);
    sys->v_bus_V    = sys->v_ocv_V;
}

double core_elec_wire_R(const WireSpec *w) {
    if (!w || w->area_m2 <= 1e-12 || w->length_m <= 0.0) return 0.0;
    double rho_T = w->rho_ref_Ohm_m * (1.0 + w->alpha_temp_per_K * (w->T_wire_K - 293.15));
    if (rho_T < 1e-10) rho_T = 1e-10;
    return rho_T * (w->length_m / w->area_m2);
}

double core_elec_switch_R(const SwitchSpec *sw, int cmd, double v_coil_V) {
    if (!sw) return 1.0e7;
    if (sw->fault == SW_STUCK_OFF) return sw->r_off_Ohm;
    if (sw->fault == SW_WELDED_ON) return sw->r_on_Ohm;
    if (!cmd || v_coil_V < sw->v_pullin_V) return sw->r_off_Ohm;
    return (sw->fault == SW_CORRODED) ? sw->r_corroded_Ohm : sw->r_on_Ohm;
}

double core_elec_batt_ocv(const BatteryPack *b) {
    if (!b || b->n_series <= 0) return 0.0;
    double soc = ep_clamp(b->soc, 0.0, 1.0);
    double v_cell = b->v_cell_empty_V + soc * (b->v_cell_full_V - b->v_cell_empty_V);
    return (double)b->n_series * v_cell;
}

double core_elec_batt_R(const BatteryPack *b) {
    if (!b || b->n_series <= 0 || b->n_parallel <= 0) return 1.0;
    double T = ep_clamp(b->T_batt_K, 223.15, 353.15);
    double arrh = exp(b->r_temp_beta_K * (1.0 / T - 1.0 / 298.15));
    double soc_fac = 1.0 + 0.5 * (1.0 - ep_clamp(b->soc, 0.0, 1.0));
    double r_cell = b->r_cell_ref_Ohm * arrh * soc_fac;
    return r_cell * ((double)b->n_series / (double)b->n_parallel);
}

void core_elec_step(ElecPowerSystem *sys, int starter_cmd,
                    double omega_crank_rads, double I_veh_load_A, double dt_s) {
    if (!sys || dt_s <= 0.0) return;

    double v_ocv  = core_elec_batt_ocv(&sys->batt);
    double r_batt = core_elec_batt_R(&sys->batt);
    double r_w_st = core_elec_wire_R(&sys->wire_starter);
    double r_w_al = core_elec_wire_R(&sys->wire_alt);
    double r_sw   = core_elec_switch_R(&sys->sw_starter, starter_cmd, v_ocv);
    sys->sw_starter.closed = (r_sw < 1.0) ? 1 : 0;

    /* 1. Starter motor current & torque (coupled with battery + cable + switch) */
    double I_st = 0.0, tau_st = 0.0, v_st_term = 0.0;
    if (sys->sw_starter.closed) {
        double N = sys->starter.gear_ratio;
        double w_pin = (omega_crank_rads > 0.0 ? omega_crank_rads : 0.0) * N;
        double r_st_path = r_w_st + r_sw + sys->starter.R_armature_Ohm;
        double r_tot = r_batt + r_st_path;
        double emf_st = sys->starter.k_e_Vs_per_rad * w_pin;
        if (v_ocv > emf_st + sys->starter.I_no_load_A * r_tot) {
            I_st = (v_ocv - emf_st) / r_tot;
            double tau_m = sys->starter.k_t_Nm_per_A * (I_st - sys->starter.I_no_load_A);
            tau_st = (tau_m > 0.0) ? (tau_m * N * sys->starter.gear_eff) : 0.0;
        } else {
            I_st = sys->starter.I_no_load_A;
            tau_st = 0.0;
        }
    }

    /* 2. Alternator EMF & Bus Voltage KCL */
    double w_alt = fabs(omega_crank_rads) * sys->alt.belt_ratio;
    double df = sys->reg.duty_field;
    if (sys->reg.fault_shorted_field) df = 1.0;
    if (sys->reg.fault_open_field)    df = 0.0;

    double v_exc = (sys->v_bus_V > 4.0) ? sys->v_bus_V : v_ocv;
    double I_f = df * (v_exc / (sys->alt.R_field_Ohm > 0.1 ? sys->alt.R_field_Ohm : 0.1));
    double E_alt = sys->alt.k_emf_Vs_per_Arad * w_alt * I_f - sys->alt.v_diode_drop_V;
    if (E_alt < 0.0) E_alt = 0.0;

    double R_alt_eff = sys->alt.R_stator_Ohm + sys->alt.k_react_Ohm_s_rad * w_alt + r_w_al;
    double I_load_tot = (I_veh_load_A > 0.0 ? I_veh_load_A : 0.0) + I_st + I_f;

    double v_bus_no_alt = v_ocv - I_load_tot * r_batt;
    double I_alt = 0.0;
    double v_bus = v_bus_no_alt;

    if (E_alt > v_bus_no_alt && R_alt_eff > 1e-6) {
        double g_alt  = 1.0 / R_alt_eff;
        double r_batt_chg = 2.5 * r_batt; double g_batt = 1.0 / r_batt_chg;
        v_bus = (E_alt * g_alt + v_ocv * g_batt - I_load_tot) / (g_alt + g_batt);
        I_alt = (E_alt - v_bus) * g_alt;
        if (I_alt > sys->alt.I_max_A) {
            I_alt = sys->alt.I_max_A;
            v_bus = v_ocv + (I_alt - I_load_tot) * r_batt_chg;
        }
        if (I_alt < 0.0) {
            I_alt = 0.0;
            v_bus = v_bus_no_alt;
        }
    }

    double I_batt = I_alt - I_load_tot; /* >0 charging, <0 discharging */
    v_st_term = sys->sw_starter.closed ? (v_bus - I_st * (r_w_st + r_sw)) : 0.0;

    /* 3. Voltage Regulator PI update (temperature-compensated setpoint) */
    double v_set = sys->reg.v_set_ref_V
                 + sys->reg.v_temp_comp_V_per_K * (sys->batt.T_batt_K - 298.15);
    double err = v_set - v_bus;
    sys->reg.integrator = ep_clamp(sys->reg.integrator + sys->reg.ki * err * dt_s, 0.0, 1.0);
    sys->reg.duty_field = ep_clamp(sys->reg.kp * err + sys->reg.integrator, 0.0, 1.0);

    /* 4. Battery Coulomb Counting (SI Coulombs) */
    double q_tot_C = sys->batt.q_cell_C * (double)sys->batt.n_parallel;
    if (q_tot_C > 1.0) {
        sys->batt.soc = ep_clamp(sys->batt.soc + (I_batt * dt_s) / q_tot_C, 0.0, 1.0);
    }

    /* 5. Alternator Mechanical Drag Torque on Crankshaft [N*m] */
    double P_alt_elec = v_bus * I_alt;
    double tau_alt = 0.0;
    if (fabs(omega_crank_rads) > 1.0 && P_alt_elec > 0.0) {
        tau_alt = P_alt_elec / (sys->alt.mech_eff * fabs(omega_crank_rads));
    }

    sys->v_ocv_V         = v_ocv;
    sys->r_batt_Ohm      = r_batt;
    sys->v_bus_V         = v_bus;
    sys->v_starter_V     = v_st_term;
    sys->I_batt_A        = I_batt;
    sys->I_starter_A     = I_st;
    sys->I_alt_A         = I_alt;
    sys->I_field_A       = I_f;
    sys->tau_starter_Nm  = tau_st;
    sys->tau_alt_drag_Nm = tau_alt;
    sys->P_wire_loss_W   = I_st * I_st * r_w_st + I_alt * I_alt * r_w_al;
}
