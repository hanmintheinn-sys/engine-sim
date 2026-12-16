#include "core_env_clock.h"
#include <math.h>
#include <string.h>

static const double EC_R_DRY    = 287.058;   /* J/(kg*K) dry air */
static const double EC_R_VAP    = 461.495;   /* J/(kg*K) water vapor */
static const double EC_GAMMA    = 1.40;
static const double EC_LAPSE    = 0.0065;    /* K/m ISA troposphere lapse */
static const double EC_ISA_EXP  = 5.2558797; /* g*M / (R*L) */
static const double EC_O2_DRY   = 0.2314;    /* dry air O2 mass fraction */

static double ec_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* ============================================================================
 * Master Clock Implementation
 * ============================================================================ */
void core_clock_init_default(MasterClock *clk) {
    if (!clk) return;
    memset(clk, 0, sizeof(*clk));
    clk->cfg.dt_ns    = 50000ULL; /* 50 us = 20 kHz master base tick */
    clk->cfg.div_fast = 1U;       /* 50 us  */
    clk->cfg.div_med  = 20U;      /* 1.0 ms */
    clk->cfg.div_slow = 200U;     /* 10.0 ms */
    clk->cfg.div_1d   = 2U;       /* 100 us (10 kHz 1D Euler default) */
}

void core_clock_reset(MasterClock *clk) {
    if (!clk) return;
    clk->tick     = 0ULL;
    clk->cnt_fast = 0ULL;
    clk->cnt_med  = 0ULL;
    clk->cnt_slow = 0ULL;
    clk->cnt_1d   = 0ULL;
    clk->time_s   = 0.0;
}

int core_clock_set_1d_divider(MasterClock *clk, uint32_t div_1d) {
    if (!clk || div_1d < 1U || div_1d > 64U) return -1;
    clk->cfg.div_1d = div_1d;
    return 0;
}

int core_clock_set_cfg(MasterClock *clk, const MasterClockCfg *cfg) {
    if (!clk || !cfg) return -1;
    if (cfg->dt_ns == 0ULL || cfg->div_fast == 0U || cfg->div_med == 0U ||
        cfg->div_slow == 0U || cfg->div_1d < 1U || cfg->div_1d > 64U) {
        return -1;
    }
    clk->cfg = *cfg;
    return 0;
}

void core_clock_step(MasterClock *clk, ClockTickFlags *flags) {
    if (!clk || !flags) return;
    uint32_t df = (clk->cfg.div_fast > 0U) ? clk->cfg.div_fast : 1U;
    uint32_t dm = (clk->cfg.div_med  > 0U) ? clk->cfg.div_med  : 1U;
    uint32_t ds = (clk->cfg.div_slow > 0U) ? clk->cfg.div_slow : 1U;
    uint32_t d1 = (clk->cfg.div_1d   > 0U) ? clk->cfg.div_1d   : 2U;

    clk->tick += 1ULL;
    double dt_base = (double)clk->cfg.dt_ns * 1.0e-9;
    clk->time_s    = (double)clk->tick * dt_base;

    flags->tick      = clk->tick;
    flags->time_s    = clk->time_s;
    flags->dt_fast_s = dt_base * (double)df;
    flags->dt_med_s  = dt_base * (double)dm;
    flags->dt_slow_s = dt_base * (double)ds;
    flags->dt_1d_s   = dt_base * (double)d1;

    flags->run_fast = ((clk->tick % (uint64_t)df) == 0ULL) ? 1 : 0;
    flags->run_med  = ((clk->tick % (uint64_t)dm) == 0ULL) ? 1 : 0;
    flags->run_slow = ((clk->tick % (uint64_t)ds) == 0ULL) ? 1 : 0;
    flags->run_1d   = ((clk->tick % (uint64_t)d1) == 0ULL) ? 1 : 0;

    if (flags->run_fast) clk->cnt_fast++;
    if (flags->run_med)  clk->cnt_med++;
    if (flags->run_slow) clk->cnt_slow++;
    if (flags->run_1d)   clk->cnt_1d++;
}

/* ============================================================================
 * Environment & Dyno/Road-Load Boundary Implementation
 * ============================================================================ */
void core_env_init_default(EnvBoundaryState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    EnvBoundaryCfg *c = &st->cfg;
    c->g_ms2            = 9.80665;
    c->altitude_m       = 0.0;
    c->p_sea_level_pa   = 101325.0;
    c->T_sea_level_K    = 288.15; /* 15 C ISA */
    c->T_amb_override_K = 0.0;    /* 0 = derive from ISA altitude */
    c->rel_humidity     = 0.40;

    c->dyno_mode        = DYNO_FREE_NEUTRAL;
    c->dyno_kp_Nms_rad  = 4.0;
    c->dyno_ki_Nm_rad   = 20.0;
    c->dyno_tau_max_Nm  = 800.0;
    c->neutral_drag_Nms = 0.002;

    c->veh_mass_kg      = 1400.0;
    c->veh_c_rr         = 0.012;
    c->veh_cd           = 0.32;
    c->veh_area_m2      = 2.2;
    c->wheel_radius_m   = 0.32;
    c->gear_ratio_total = 4.0;
    c->driveline_eff    = 0.90;
    c->road_grade_rad   = 0.0;

    core_env_compute_air(c, &st->out);
}

void core_env_compute_air(const EnvBoundaryCfg *c, EnvSocketOut *o) {
    if (!c || !o) return;
    double h  = ec_clamp(c->altitude_m, -500.0, 11000.0);
    double T0 = (c->T_sea_level_K > 180.0) ? c->T_sea_level_K : 288.15;
    double P0 = (c->p_sea_level_pa > 1.0e4) ? c->p_sea_level_pa : 101325.0;

    double T_isa = ec_clamp(T0 - EC_LAPSE * h, 180.0, 350.0);
    double p_amb = P0 * pow(T_isa / T0, EC_ISA_EXP);
    double T_amb = (c->T_amb_override_K > 100.0)
                 ? ec_clamp(c->T_amb_override_K, 180.0, 350.0)
                 : T_isa;

    /* Magnus-Tetens saturation vapor pressure [Pa] */
    double T_c   = T_amb - 273.15;
    double p_sat = 610.94 * exp((17.625 * T_c) / (T_c + 243.04));
    double rh    = ec_clamp(c->rel_humidity, 0.0, 1.0);
    double p_v   = rh * p_sat;
    if (p_v > 0.5 * p_amb) p_v = 0.5 * p_amb;
    double p_d   = p_amb - p_v;

    double rho_d   = p_d / (EC_R_DRY * T_amb);
    double rho_v   = p_v / (EC_R_VAP * T_amb);
    double rho_air = rho_d + rho_v;
    double R_air   = p_amb / (rho_air * T_amb);
    double a_sound = sqrt(EC_GAMMA * R_air * T_amb);

    /* Sutherland air dynamic viscosity [Pa*s] */
    double mu_air  = 1.716e-5 * pow(T_amb / 273.15, 1.5) * ((273.15 + 110.4) / (T_amb + 110.4));

    o->g_ms2         = (c->g_ms2 > 0.0) ? c->g_ms2 : 9.80665;
    o->p_amb_pa      = p_amb;
    o->T_amb_K       = T_amb;
    o->p_vapor_pa    = p_v;
    o->rho_air_kg_m3 = rho_air;
    o->R_air_J_kgK   = R_air;
    o->a_sound_ms    = a_sound;
    o->mu_air_Pa_s   = mu_air;
    o->o2_mass_frac  = EC_O2_DRY * (rho_d / rho_air);
}

void core_env_step(EnvBoundaryState *st, const EnvSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const EnvBoundaryCfg *c = &st->cfg;
    EnvSocketOut *o = &st->out;

    core_env_compute_air(c, o);

    double w = (in->omega_crank_rads > 0.0) ? in->omega_crank_rads : 0.0;
    double v_veh = 0.0;
    double tau_load = c->neutral_drag_Nms * w;

    if (in->clutch_engaged && c->dyno_mode != DYNO_FREE_NEUTRAL) {
        if (c->dyno_mode == DYNO_CONST_TORQUE) {
            /* Smooth zero-speed ramp prevents reverse cranking by brake load */
            double ramp = ec_clamp(w / 5.0, 0.0, 1.0);
            tau_load = ec_clamp(in->dyno_torque_cmd_Nm, 0.0, c->dyno_tau_max_Nm) * ramp;
        } else if (c->dyno_mode == DYNO_SPEED_HOLD) {
            double w_tgt = (in->dyno_omega_tgt_rads > 1.0) ? in->dyno_omega_tgt_rads : 1.0;
            double err   = w - w_tgt;
            st->dyno_integrator_Nm = ec_clamp(st->dyno_integrator_Nm + c->dyno_ki_Nm_rad * err * dt_s,
                                              0.0, c->dyno_tau_max_Nm);
            tau_load = ec_clamp(c->dyno_kp_Nms_rad * err + st->dyno_integrator_Nm,
                                0.0, c->dyno_tau_max_Nm);
        } else if (c->dyno_mode == DYNO_VEHICLE_ROAD) {
            double gr  = (c->gear_ratio_total > 0.1) ? c->gear_ratio_total : 4.0;
            double eff = (c->driveline_eff    > 0.1) ? c->driveline_eff    : 0.9;
            double rw  = (c->wheel_radius_m   > 0.05)? c->wheel_radius_m   : 0.32;

            v_veh = (w / gr) * rw;
            double v_rel = v_veh + in->wind_head_ms;
            if (v_rel < 0.0) v_rel = 0.0;

            double F_roll  = c->veh_c_rr * c->veh_mass_kg * o->g_ms2 * cos(c->road_grade_rad);
            double F_aero  = 0.5 * o->rho_air_kg_m3 * c->veh_cd * c->veh_area_m2 * v_rel * v_rel;
            double F_grade = c->veh_mass_kg * o->g_ms2 * sin(c->road_grade_rad);
            double F_tot   = F_roll + F_aero + F_grade;

            double tau_wheel = F_tot * rw;
            double ramp = ec_clamp(w / 5.0, 0.0, 1.0);
            tau_load = (tau_wheel >= 0.0)
                     ? ((tau_wheel / (gr * eff)) * ramp)
                     : ((tau_wheel * eff / gr) * ramp); /* downhill motoring push */
        }
    } else {
        st->dyno_integrator_Nm = 0.0;
    }

    o->v_veh_ms        = v_veh;
    o->v_ram_air_ms    = (v_veh + in->wind_head_ms > 0.0) ? (v_veh + in->wind_head_ms) : 0.0;
    o->tau_load_Nm     = tau_load;
    o->P_dyno_absorb_W = tau_load * w;
}
