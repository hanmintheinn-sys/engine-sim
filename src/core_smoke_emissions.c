#include "core_smoke_emissions.h"
#include <math.h>
#include <string.h>

static const double SM_R_EXH = 288.0; /* J/(kg*K) */

static double sm_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_smoke_init(SmokeEmissionsState *st, SmokeEngineType eng_type, int has_dpf) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    SmokeEmissionsCfg *c = &st->cfg;
    c->eng_type          = eng_type;
    c->has_dpf           = has_dpf ? 1 : 0;
    c->lambda_soot_onset = (eng_type == SMOKE_ENG_DIESEL) ? 1.15 : 0.92;
    c->k_soot_yield      = (eng_type == SMOKE_ENG_DIESEL) ? 0.045 : 0.025;
    c->sigma_black_m2_kg = 8500.0;
    c->sigma_blue_m2_kg  = 3200.0;
    c->sigma_white_m2_kg = 180.0;
    c->optical_path_m    = 0.15;    /* 150 mm optical smoke-meter path */

    c->dpf_trap_eff      = 0.97;
    c->dpf_soot_max_kg   = 0.040;   /* 40 g soot capacity */
    c->dpf_k_clean       = 3.5e5;   /* Pa/(kg/s)^2 */
    c->T_regen_onset_K   = 823.15;  /* 550 C active regen threshold */
    c->k_regen_per_s     = 0.05;
}

void core_smoke_step(SmokeEmissionsState *st, const SmokeSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const SmokeEmissionsCfg *c = &st->cfg;
    SmokeSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    double p_amb = (in->p_amb_pa > 1.0e4) ? in->p_amb_pa : 101325.0;
    double T_exh = (in->T_exh_K  > 250.0) ? in->T_exh_K  : 600.0;
    double m_exh = (in->mdot_exh_kgs > 1e-5) ? in->mdot_exh_kgs : 1e-5;
    double m_f   = (in->mdot_fuel_kgs > 0.0) ? in->mdot_fuel_kgs : 0.0;
    double lam   = (in->lambda_actual > 0.1) ? in->lambda_actual : 1.0;

    /* 1. Engine-Out Black Smoke (Rich / Low-Lambda Soot) */
    double mdot_soot_raw = 0.0;
    if (lam < c->lambda_soot_onset) {
        double d_lam = c->lambda_soot_onset - lam;
        mdot_soot_raw = m_f * c->k_soot_yield * d_lam * d_lam;
    }

    /* 2. Blue Smoke (Engine Oil Burn past Rings / Valve Seals) */
    double Q_oil = (in->Q_oil_burn_m3s > 0.0) ? in->Q_oil_burn_m3s : 0.0;
    double mdot_blue = 850.0 * Q_oil; /* rho_oil ~ 850 kg/m^3 */

    /* 3. White Smoke (Head Gasket Coolant Steam + Cold-Start Unburned Fuel) */
    double mdot_white = 0.0;
    if (in->gasket_leak_area_m2 > 1e-12 && in->p_coolant_gauge_pa > 0.0) {
        /* 0.65 * A * sqrt(2 * rho_cool * dP) * 0.15 effective steam fraction */
        mdot_white += 0.10 * in->gasket_leak_area_m2 * sqrt(2.0 * 1040.0 * in->p_coolant_gauge_pa);
    }
    if (in->T_coolant_K > 200.0 && in->T_coolant_K < 313.15 && m_f > 0.0) {
        double cold_f = sm_clamp((313.15 - in->T_coolant_K) / 40.0, 0.0, 1.0);
        mdot_white += 0.08 * m_f * cold_f;
    }

    /* 4. DPF Filtration, Soot Loading, Backpressure & Active Regeneration */
    double mdot_soot_tp = mdot_soot_raw;
    double dp_dpf       = 0.0;
    int32_t regen_act   = 0;
    int32_t dpf_clog    = 0;

    if (c->has_dpf && !c->fault_dpf_removed) {
        double eff = sm_clamp(c->dpf_trap_eff, 0.0, 0.999);
        double trapped = mdot_soot_raw * eff;
        mdot_soot_tp   = mdot_soot_raw * (1.0 - eff);

        /* Active Regeneration if T_exh > T_regen_onset and excess O2 (lambda > 1.15) */
        double mdot_burn = 0.0;
        if (T_exh > c->T_regen_onset_K && lam > 1.15 && st->dpf_soot_kg > 1e-6) {
            double t_excess = (T_exh - c->T_regen_onset_K) / 100.0;
            mdot_burn = c->k_regen_per_s * st->dpf_soot_kg * t_excess;
            regen_act = 1;
        }

        st->dpf_soot_kg = sm_clamp(st->dpf_soot_kg + (trapped - mdot_burn) * dt_s,
                                   0.0, 1.5 * c->dpf_soot_max_kg);

        double load = st->dpf_soot_kg / (c->dpf_soot_max_kg > 1e-6 ? c->dpf_soot_max_kg : 0.04);
        if (c->fault_dpf_clogged && load < 1.2) load = 1.2;

        double mult = 1.0 + 18.0 * load * load;
        dp_dpf   = c->dpf_k_clean * mult * m_exh * m_exh;
        dpf_clog = (load >= 0.85 || c->fault_dpf_clogged) ? 1 : 0;
        o->dpf_load_frac = load;
    }

    /* 5. Beer-Lambert Tailpipe Opacity (%) & Smoke Color Fractions */
    double rho_exh = p_amb / (SM_R_EXH * T_exh);
    double Q_exh   = m_exh / (rho_exh > 0.05 ? rho_exh : 0.05);

    double k_blk = c->sigma_black_m2_kg * (mdot_soot_tp / Q_exh);
    double k_blu = c->sigma_blue_m2_kg  * (mdot_blue    / Q_exh);
    double k_wht = c->sigma_white_m2_kg * (mdot_white   / Q_exh);
    double k_tot = k_blk + k_blu + k_wht;

    double opacity = 100.0 * (1.0 - exp(-k_tot * c->optical_path_m));
    o->opacity_pct = sm_clamp(opacity, 0.0, 100.0);

    if (k_tot > 1e-9) {
        o->black_frac = k_blk / k_tot;
        o->blue_frac  = k_blu / k_tot;
        o->white_frac = k_wht / k_tot;
    }

    o->mdot_soot_raw_kgs      = mdot_soot_raw;
    o->mdot_soot_tailpipe_kgs = mdot_soot_tp;
    o->mdot_oil_smoke_kgs     = mdot_blue;
    o->mdot_white_smoke_kgs   = mdot_white;
    o->dpf_soot_kg            = st->dpf_soot_kg;
    o->dp_dpf_pa              = dp_dpf;
    o->dpf_regen_active       = regen_act;
    o->dpf_clogged_flag       = dpf_clog;
}
