#include "core_smoke_emissions.h"
#include <math.h>
#include <string.h>

/* M10 Task 4: species smoke from physical source terms, not demo gains.
 *  Black: carbon-balance soot formation in locally rich zones
 *         (phi > phi_onset; diesel diffusion flame onsets lean of stoich)
 *         minus Arrhenius oxidation by excess O2, plus pyrolysis of
 *         unburned HC in hot exhaust. Poor injector atomization at low
 *         supply voltage enlarges droplets and raises formation.
 *  Blue : oil mass actually transported past rings + PCV mist + turbo
 *         seal (all wired Q_oil sockets), rho_oil * Q.
 *  White: coolant orifice leak through the gasket (intake-stroke duty),
 *         combustion water condensing below the exhaust dew point in
 *         the tailpipe, and unburned HC mist (misfire/cold/atomization).
 *  DPF  : filtration, soot cake + ash load, Darcy-Forchheimer dp(T,rho),
 *         regeneration gated by T and excess O2. dp_dpf feeds
 *         core_exhaust_turbo: p_post_turb = p_amb + dp_cat + dp_dpf.
 * Non-first-principles constants carry [ASSUMED] tags (AGENTS.md);
 * no constant is tuned per demo/fault-preset mode. */

static const double SM_R_EXH = 288.0; /* J/(kg*K) */

static double sm_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Saturation pressure of water, Antoine equation (mmHg, degC)
 * [VERIFIED: standard Antoine constants for water, 1..100 C]. */
static double sm_p_sat_water_pa(double T_K) {
    double t_c = sm_clamp(T_K - 273.15, -20.0, 120.0);
    double log10_p = 8.07131 - 1730.63 / (233.426 + t_c);
    return pow(10.0, log10_p) * 133.322;
}

void core_smoke_init(SmokeEmissionsState *st, SmokeEngineType eng_type, int has_dpf) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    SmokeEmissionsCfg *c = &st->cfg;
    c->eng_type          = eng_type;
    c->has_dpf           = has_dpf ? 1 : 0;
    /* Diesel diffusion-flame rich cores soot from phi~0.55 (lambda~1.8)
     * though bulk exhaust is lean; SI premixed soots only rich of
     * phi~1.08. [ASSUMED: onset diesel phi 0.5-0.65, SI phi 1.05-1.15] */
    c->phi_soot_onset    = (eng_type == SMOKE_ENG_DIESEL) ? 0.55 : 1.08;
    /* Formation gain on fuel-carbon flux [ASSUMED: lambda=0.72 diesel
     * at 8 g/s fuel -> tens of % opacity engine-out; smoke-limited
     * diesel phi=0.8 -> faint 1-3% puff before DPF]. */
    c->k_soot_form       = (eng_type == SMOKE_ENG_DIESEL) ? 1.1e-3 : 4.0e-3;
    c->w_carbon_fuel     = (eng_type == SMOKE_ENG_DIESEL) ? 0.86 : 0.85;
    /* Mass extinction [ASSUMED: soot 7000-10000, oil mist 2500-4000,
     * water/HC mist 120-250 m2/kg]. */
    c->sigma_black_m2_kg = 8500.0;
    c->sigma_blue_m2_kg  = 3200.0;
    c->sigma_white_m2_kg = 180.0;
    c->optical_path_m    = 0.15;    /* 150 mm optical smoke-meter path */

    c->dpf_trap_eff      = 0.97;
    c->dpf_soot_max_kg   = 0.040;   /* 40 g soot capacity */
    c->dpf_k_clean       = 3.5e5;   /* Pa/(kg/s)^2 ref point at 650 K */
    c->T_regen_onset_K   = 823.15;  /* 550 C active regen threshold */
    c->k_regen_per_s     = 0.05;
}

void core_smoke_step(SmokeEmissionsState *st, const SmokeSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const SmokeEmissionsCfg *c = &st->cfg;
    SmokeSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    double p_amb = (in->p_amb_pa > 1.0e4) ? in->p_amb_pa : 101325.0;
    double T_amb = (in->T_amb_K > 200.0) ? in->T_amb_K : 298.15;
    double T_exh = (in->T_exh_K  > 250.0) ? in->T_exh_K  : 600.0;
    double m_exh = (in->mdot_exh_kgs > 1e-5) ? in->mdot_exh_kgs : 1e-5;
    double m_f   = (in->mdot_fuel_kgs > 0.0) ? in->mdot_fuel_kgs : 0.0;
    double lam   = (in->lambda_actual > 0.1) ? in->lambda_actual : 1.0;
    double m_hc  = (in->mdot_hc_unburned_kgs > 0.0) ? in->mdot_hc_unburned_kgs : 0.0;
    if (m_f > 0.0 && m_hc > m_f) m_hc = m_f; /* HC cannot exceed fuel in */

    /* Injector atomization: needle opening rate ~ V/L, droplet SMD grows
     * as supply falls [ASSUMED: SMD ratio ~(13.5/V)^0.5]. */
    double v_inj = (in->v_inj_bus_V > 1.0) ? in->v_inj_bus_V : 13.5;
    double smd_ratio = sqrt(13.5 / sm_clamp(v_inj, 6.0, 16.0));
    double poor_atom = sm_clamp(smd_ratio - 1.0, 0.0, 0.5);

    /* 1. Black soot: formation from fuel-carbon flux in rich zones
     *    (normalized excess phi, carbon-balance capped), survival after
     *    oxidation by excess O2 (Arrhenius in T_exh). */
    double phi = 1.0 / lam;
    double mdot_soot_raw = 0.0;
    if (phi > c->phi_soot_onset && m_f > 0.0) {
        double denom = (c->eng_type == SMOKE_ENG_DIESEL) ? 0.45 : 0.32;
        double x = (phi - c->phi_soot_onset) / denom;
        double y_form = c->w_carbon_fuel * c->k_soot_form * x * x
                      * (1.0 + 2.0 * poor_atom);
        if (y_form > 0.5 * c->w_carbon_fuel) y_form = 0.5 * c->w_carbon_fuel;
        double o2_frac = 0.232 * sm_clamp(1.0 - 1.0 / lam, 0.0, 1.0);
        /* [ASSUMED: A_ox=2e4 1/s, Ea/R=8000 K soot oxidation] */
        double survival = exp(-2.0e4 * exp(-8000.0 / T_exh) * o2_frac);
        mdot_soot_raw = m_f * y_form * survival;
    }
    /* Unburned HC pyrolyzes to soot only weakly in the exhaust (most
     * HC oxidizes or leaves as vapor); remainder is HC mist only where
     * it condenses (below). [ASSUMED: A_pyr=200 1/s, Ea/R=14000 K] */
    double f_pyr = 1.0 - exp(-200.0 * exp(-14000.0 / T_exh));
    mdot_soot_raw += m_hc * c->w_carbon_fuel * f_pyr;

    /* 2. Blue: oil mass transported by each real path. */
    double Q_oil = 0.0;
    if (in->Q_oil_burn_m3s  > 0.0) Q_oil += in->Q_oil_burn_m3s;
    if (in->Q_oil_pcv_m3s   > 0.0) Q_oil += in->Q_oil_pcv_m3s;
    if (in->Q_oil_turbo_m3s > 0.0) Q_oil += in->Q_oil_turbo_m3s;
    double mdot_blue = 850.0 * Q_oil; /* rho_oil ~ 850 kg/m^3 */

    /* 3. White: coolant leak + condensate + HC mist. */
    double mdot_cool_leak = 0.0;
    if (in->gasket_leak_area_m2 > 1e-12) {
        /* Coolant enters while cylinder pressure is below coolant
         * pressure (intake stroke, ~1/4 cycle), then leaves with the
         * exhaust. Orifice flow, Cd=0.65, on coolant-vs-manifold dp.
         * Vaporized share is enthalpy-limited, but liquid aerosol is
         * still white mist, so white mass = leak mass. */
        double p_cool_abs = p_amb + ((in->p_coolant_gauge_pa > 0.0)
                                     ? in->p_coolant_gauge_pa : 0.0);
        double p_exh = (in->p_exh_man_pa > 1.0e4) ? in->p_exh_man_pa : p_amb;
        double dp = p_cool_abs - p_exh;
        if (dp > 0.0) {
            mdot_cool_leak = 0.25 * 0.65 * in->gasket_leak_area_m2
                           * sqrt(2.0 * 1040.0 * dp);
        }
    }
    /* Combustion water ~9*H_frac per kg fuel burned (H~0.13 => 1.17).
     * Tailpipe gas cools toward ambient [ASSUMED: pipe UA=8 W/K];
     * below the dew point, excess over saturation condenses. */
    double mdot_cond = 0.0;
    double T_tail = T_amb + (T_exh - T_amb) * exp(-8.0 / (m_exh * 1150.0));
    {
        double m_f_burned = (m_f > m_hc) ? (m_f - m_hc) : 0.0;
        double mdot_h2o = 1.17 * m_f_burned;
        if (mdot_h2o > 0.0 && m_exh > 1e-4) {
            double y_h2o_mol = (mdot_h2o / 18.0) / (m_exh / 29.0);
            if (y_h2o_mol > 0.30) y_h2o_mol = 0.30;
            double p_h2o = y_h2o_mol * p_amb;
            double p_sat = sm_p_sat_water_pa(T_tail);
            if (p_h2o > p_sat) mdot_cond = mdot_h2o * (1.0 - p_sat / p_h2o);
        }
    }
    /* HC vapor does not scatter light; only the fraction condensed in
     * the cooling tailpipe (fuel boiling range ~350-500 K) is white
     * mist. Warm misfire HC is invisible vapor (still HC emission). */
    double f_hc_cond = sm_clamp((500.0 - T_tail) / 200.0, 0.0, 1.0);
    double mdot_white = mdot_cool_leak + mdot_cond
                      + m_hc * (1.0 - f_pyr) * f_hc_cond
                      + m_f * poor_atom * 0.01 * f_hc_cond;

    /* 4. DPF filtration, soot/ash loading, backpressure, regeneration.
     *    Removed DPF: no filtration and no dp — engine-out soot reaches
     *    the tailpipe; a physical bypass, not a yield boost. */
    double mdot_soot_tp = mdot_soot_raw;
    double dp_dpf       = 0.0;
    int32_t regen_act   = 0;
    int32_t dpf_clog    = 0;

    /* Ash/blockage is a non-regenerable load state, present while the
     * fault is set, cleared when the DPF is replaced (fault off). */
    st->dpf_ash_load_frac = c->fault_dpf_clogged ? 1.2 : 0.0;

    if (c->has_dpf && !c->fault_dpf_removed) {
        double eff = sm_clamp(c->dpf_trap_eff, 0.0, 0.999);
        double trapped = mdot_soot_raw * eff;
        mdot_soot_tp   = mdot_soot_raw * (1.0 - eff);

        double mdot_burn = 0.0;
        if (T_exh > c->T_regen_onset_K && lam > 1.15 && st->dpf_soot_kg > 1e-6) {
            double t_excess = (T_exh - c->T_regen_onset_K) / 100.0;
            double o2_frac = 0.232 * sm_clamp(1.0 - 1.0 / lam, 0.0, 1.0);
            mdot_burn = c->k_regen_per_s * st->dpf_soot_kg * t_excess
                      * sm_clamp(o2_frac / 0.05, 0.0, 2.0);
            regen_act = 1;
        }

        st->dpf_soot_kg = sm_clamp(st->dpf_soot_kg + (trapped - mdot_burn) * dt_s,
                                   0.0, 1.5 * c->dpf_soot_max_kg);

        double load = st->dpf_soot_kg
                    / (c->dpf_soot_max_kg > 1e-6 ? c->dpf_soot_max_kg : 0.04)
                    + st->dpf_ash_load_frac;

        /* Darcy-Forchheimer wall flow dp = a*mu*v + b*rho*v^2,
         * v = mdot/(rho*A), scaled from the clean reference point with
         * mu ~ T^0.7, rho = p/(R*T); soot cake cuts permeability
         * [ASSUMED: resistance multiplier 1+18*load^2]. */
        double rho_exh = p_amb / (SM_R_EXH * T_exh);
        double rho_ref = 101325.0 / (SM_R_EXH * 650.0);
        double mu_ratio = pow(T_exh / 650.0, 0.7);
        double dp_clean_ref = c->dpf_k_clean * m_exh * m_exh;
        double m_ref_ratio = 0.06 / (m_exh > 1e-4 ? m_exh : 1e-4);
        double dp_darcy = 0.6 * dp_clean_ref * mu_ratio
                        * (rho_ref / rho_exh) * m_ref_ratio;
        double dp_forch = 0.4 * dp_clean_ref * (rho_ref / rho_exh);
        double mult = 1.0 + 18.0 * load * load;
        dp_dpf   = (dp_darcy + dp_forch) * mult;
        dpf_clog = (load >= 0.85) ? 1 : 0;
        o->dpf_load_frac = load;
    }

    /* 5. Beer-Lambert tailpipe opacity & species fractions. */
    double rho_exh = p_amb / (SM_R_EXH * T_exh);
    double Q_exh   = m_exh / (rho_exh > 0.05 ? rho_exh : 0.05);

    double k_blk = c->sigma_black_m2_kg * (mdot_soot_tp / Q_exh);
    double k_blu = c->sigma_blue_m2_kg  * (mdot_blue    / Q_exh);
    double k_wht = c->sigma_white_m2_kg * (mdot_white   / Q_exh);
    double k_tot = k_blk + k_blu + k_wht;

    o->opacity_pct = sm_clamp(100.0 * (1.0 - exp(-k_tot * c->optical_path_m)),
                              0.0, 100.0);
    if (k_tot > 1e-9) {
        o->black_frac = k_blk / k_tot;
        o->blue_frac  = k_blu / k_tot;
        o->white_frac = k_wht / k_tot;
    }

    o->mdot_soot_raw_kgs      = mdot_soot_raw;
    o->mdot_soot_tailpipe_kgs = mdot_soot_tp;
    o->mdot_oil_smoke_kgs     = mdot_blue;
    o->mdot_white_smoke_kgs   = mdot_white;
    o->mdot_coolant_leak_kgs  = mdot_cool_leak;
    o->mdot_condensate_kgs    = mdot_cond;
    o->dpf_soot_kg            = st->dpf_soot_kg;
    o->dp_dpf_pa              = dp_dpf;
    o->dpf_regen_active       = regen_act;
    o->dpf_clogged_flag       = dpf_clog;
}
