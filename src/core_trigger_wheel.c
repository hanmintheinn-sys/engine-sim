#include "core_trigger_wheel.h"
#include <math.h>
#include <string.h>

static const double TW_PI = 3.14159265358979323846;

void core_tw_init_preset(TriggerWheelCfg *cfg, TriggerWheelPreset preset,
                         TriggerSensorType sensor_type) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));

    cfg->outer_diameter_m = 0.150;   /* 150 mm OD */
    cfg->inner_diameter_m = 0.045;   /* 45 mm bore */
    cfg->thickness_m      = 0.006;   /* 6 mm thick */
    cfg->tooth_length_m   = 0.005;   /* 5 mm radial tooth height */
    cfg->tooth_width_frac = 0.50;    /* 50% duty */
    cfg->airgap_m         = 0.0010;  /* 1.0 mm airgap */
    cfg->tdc_offset_deg   = 114.0;   /* typical Bosch 60-2 offset */
    cfg->rho_steel        = 7850.0;

    cfg->sensor_type      = sensor_type;
    cfg->vr_gain_v_per_ms = 0.60;    /* ~14 Vpk @ 3000 RPM, 150mm OD, 1mm gap */
    cfg->airgap_ref_m     = 0.0010;
    cfg->hall_v_low       = 0.10;
    cfg->hall_v_high      = 5.00;

    switch (preset) {
        case TW_PRESET_36_1:
            cfg->n_teeth = 36; cfg->n_missing = 1; cfg->tdc_offset_deg = 80.0; break;
        case TW_PRESET_24_2:
            cfg->n_teeth = 24; cfg->n_missing = 2; cfg->tdc_offset_deg = 60.0; break;
        case TW_PRESET_12_0:
            cfg->n_teeth = 12; cfg->n_missing = 0; cfg->tdc_offset_deg = 0.0;  break;
        case TW_PRESET_60_2:
        default:
            cfg->n_teeth = 60; cfg->n_missing = 2; break;
    }
    core_tw_validate(cfg);
}

int core_tw_validate(TriggerWheelCfg *cfg) {
    if (!cfg) return -1;
    if (cfg->outer_diameter_m <= 0.01 || cfg->inner_diameter_m < 0.0) return -1;
    if (cfg->inner_diameter_m >= cfg->outer_diameter_m - 2.0 * cfg->tooth_length_m) return -1;
    if (cfg->thickness_m <= 0.0 || cfg->tooth_length_m <= 0.0) return -1;
    if (cfg->n_teeth < 1 || cfg->n_missing < 0 || cfg->n_missing >= cfg->n_teeth) return -1;
    if (cfg->tooth_width_frac <= 0.05 || cfg->tooth_width_frac >= 0.95) return -1;
    if (cfg->airgap_m <= 1e-5 || cfg->airgap_ref_m <= 1e-5) return -1;

    double R_out  = 0.5 * cfg->outer_diameter_m;
    double R_root = R_out - cfg->tooth_length_m;
    double R_in   = 0.5 * cfg->inner_diameter_m;

    cfg->tooth_pitch_m = (2.0 * TW_PI * R_out) / (double)cfg->n_teeth;
    cfg->tooth_arc_m   = cfg->tooth_pitch_m * cfg->tooth_width_frac;

    /* Solid annular disc (R_in -> R_root) + teeth ring (R_root -> R_out) */
    double fill_teeth = ((double)(cfg->n_teeth - cfg->n_missing) / (double)cfg->n_teeth)
                      * cfg->tooth_width_frac;
    double m_disc  = cfg->rho_steel * TW_PI * (R_root * R_root - R_in * R_in) * cfg->thickness_m;
    double m_teeth = cfg->rho_steel * TW_PI * (R_out * R_out - R_root * R_root) * cfg->thickness_m * fill_teeth;

    cfg->mass_kg      = m_disc + m_teeth;
    cfg->J_wheel_kgm2 = 0.5 * m_disc  * (R_root * R_root + R_in * R_in)
                      + 0.5 * m_teeth * (R_out * R_out + R_root * R_root);
    return 0;
}

void core_tw_eval(const TriggerWheelCfg *cfg, double theta_crank_rad,
                  double omega_rad_s, TriggerWheelOut *out) {
    if (!cfg || !out) return;
    memset(out, 0, sizeof(*out));

    double two_pi = 2.0 * TW_PI;
    double off_rad = cfg->tdc_offset_deg * (TW_PI / 180.0);
    double th = fmod(theta_crank_rad + off_rad, two_pi);
    if (th < 0.0) th += two_pi;

    double slot_f = (th / two_pi) * (double)cfg->n_teeth;
    int32_t idx = (int32_t)floor(slot_f);
    if (idx < 0) idx = 0;
    if (idx >= cfg->n_teeth) idx = cfg->n_teeth - 1;
    double frac = slot_f - (double)idx; /* [0, 1) within current tooth slot */

    int32_t in_gap   = (idx >= (cfg->n_teeth - cfg->n_missing)) ? 1 : 0;
    int32_t on_tooth = (!in_gap && frac < cfg->tooth_width_frac) ? 1 : 0;

    double R_out = 0.5 * cfg->outer_diameter_m;
    double v_tip = omega_rad_s * R_out;

    out->tooth_index = idx;
    out->in_gap      = in_gap;
    out->on_tooth    = on_tooth;
    out->v_tip_ms    = v_tip;

    if (cfg->sensor_type == TW_SENSOR_HALL) {
        out->voltage_v = on_tooth ? cfg->hall_v_high : cfg->hall_v_low;
    } else {
        if (in_gap) {
            out->voltage_v = 0.0;
        } else {
            /* Flux modulation scales with airgap decay & tooth depth ratio */
            double gap_atten = exp(-(cfg->airgap_m - cfg->airgap_ref_m) / cfg->airgap_ref_m);
            double depth_fac = cfg->tooth_length_m / (cfg->tooth_length_m + cfg->airgap_m);
            double depth_ref = 0.005 / (0.005 + cfg->airgap_ref_m);
            double amp = cfg->vr_gain_v_per_ms * v_tip * gap_atten * (depth_fac / depth_ref);
            out->voltage_v = amp * sin(two_pi * frac);
        }
    }
}
