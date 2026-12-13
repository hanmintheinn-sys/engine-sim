#include "core_flywheel_starter.h"
#include <math.h>
#include <string.h>

static const double FW_PI = 3.14159265358979323846;

void core_flywheel_init_default(FlywheelCfg *fw) {
    if (!fw) return;
    memset(fw, 0, sizeof(*fw));
    fw->outer_diameter_m  = 0.280;   /* 280 mm passenger-car flywheel */
    fw->inner_diameter_m  = 0.060;   /* 60 mm hub bore                */
    fw->thickness_m       = 0.018;   /* 18 mm effective thickness     */
    fw->ring_gear_width_m = 0.012;   /* 12 mm ring gear face width    */
    fw->ring_gear_depth_m = 0.010;   /* 10 mm radial ring rim         */
    fw->rho_steel         = 7250.0;  /* nodular cast iron             */
    fw->mass_override_kg  = 0.0;     /* 0 = compute from geometry     */
    fw->ring_gear_teeth   = 132;     /* typical 132-tooth ring gear   */
    core_flywheel_validate(fw);
}

int core_flywheel_validate(FlywheelCfg *fw) {
    if (!fw) return -1;
    if (fw->outer_diameter_m <= 0.05 || fw->inner_diameter_m < 0.0) return -1;
    if (fw->inner_diameter_m >= fw->outer_diameter_m) return -1;
    if (fw->thickness_m <= 0.0 || fw->rho_steel <= 100.0) return -1;
    if (fw->ring_gear_teeth < 20) return -1;

    double R_out = 0.5 * fw->outer_diameter_m;
    double R_in  = 0.5 * fw->inner_diameter_m;
    double R_rg  = R_out + fw->ring_gear_depth_m;

    double m_disc = fw->rho_steel * FW_PI * (R_out * R_out - R_in * R_in) * fw->thickness_m;
    double m_ring = fw->rho_steel * FW_PI * (R_rg * R_rg - R_out * R_out) * fw->ring_gear_width_m;
    double m_geom = m_disc + m_ring;

    double J_geom = 0.5 * m_disc * (R_out * R_out + R_in * R_in)
                  + 0.5 * m_ring * (R_rg * R_rg + R_out * R_out);

    if (fw->mass_override_kg > 0.0 && m_geom > 1e-9) {
        double scale = fw->mass_override_kg / m_geom;
        fw->mass_kg         = fw->mass_override_kg;
        fw->J_flywheel_kgm2 = J_geom * scale;
    } else {
        fw->mass_kg         = m_geom;
        fw->J_flywheel_kgm2 = J_geom;
    }
    return 0;
}

void core_starter_init_default(StarterMotorCfg *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->pinion_teeth        = 10;     /* 132/10 = 13.2:1 reduction */
    st->gear_eff            = 0.85;
    st->R_armature_ohm      = 0.018;  /* 1.4 kW 12V starter motor  */
    st->R_batt_internal_ohm = 0.014;  /* battery + cables          */
    st->k_t_Nm_per_A        = 0.025;
    st->k_e_V_per_rads      = 0.025;
    st->I_no_load_A         = 35.0;
    st->v_solenoid_min_V    = 7.5;
}

int core_starter_validate(const StarterMotorCfg *st) {
    if (!st) return -1;
    if (st->pinion_teeth < 5 || st->gear_eff <= 0.0 || st->gear_eff > 1.0) return -1;
    if (st->R_armature_ohm <= 1e-4 || st->k_t_Nm_per_A <= 0.0 || st->k_e_V_per_rads <= 0.0) return -1;
    return 0;
}

void core_starter_eval(const FlywheelCfg *fw, const StarterMotorCfg *st,
                       int starter_cmd, double v_batt_ocv,
                       double omega_crank_rads, StarterMotorOut *out) {
    if (!fw || !st || !out) return;
    memset(out, 0, sizeof(*out));

    double N = (double)fw->ring_gear_teeth / (double)(st->pinion_teeth > 0 ? st->pinion_teeth : 10);
    out->gear_ratio = N;

    if (!starter_cmd || v_batt_ocv < st->v_solenoid_min_V) {
        out->v_term_V = v_batt_ocv;
        return;
    }

    out->engaged = 1;
    double R_tot = st->R_armature_ohm + st->R_batt_internal_ohm;
    double w_crank_pos = (omega_crank_rads > 0.0) ? omega_crank_rads : 0.0;
    double w_pinion = w_crank_pos * N;

    /* Motor free-running speed where I = I_no_load */
    double w_free = (v_batt_ocv - st->I_no_load_A * R_tot) / st->k_e_V_per_rads;
    if (w_free < 0.0) w_free = 0.0;

    if (w_pinion >= w_free) {
        /* Bendix one-way overrunning clutch decouples from faster engine */
        out->overrunning      = 1;
        out->omega_motor_rads = w_free;
        out->I_motor_A        = st->I_no_load_A;
        out->v_term_V         = v_batt_ocv - out->I_motor_A * st->R_batt_internal_ohm;
        out->tau_crank_Nm     = 0.0;
        out->P_elec_W         = out->v_term_V * out->I_motor_A;
        return;
    }

    /* Loaded cranking: V_ocv = I * R_tot + k_e * w_pinion */
    double I_arm = (v_batt_ocv - st->k_e_V_per_rads * w_pinion) / R_tot;
    if (I_arm < st->I_no_load_A) I_arm = st->I_no_load_A;

    double tau_motor = st->k_t_Nm_per_A * (I_arm - st->I_no_load_A);
    if (tau_motor < 0.0) tau_motor = 0.0;

    out->overrunning      = 0;
    out->omega_motor_rads = w_pinion;
    out->I_motor_A        = I_arm;
    out->v_term_V         = v_batt_ocv - I_arm * st->R_batt_internal_ohm;
    out->tau_crank_Nm     = tau_motor * N * st->gear_eff;
    out->P_elec_W         = out->v_term_V * I_arm;
}
