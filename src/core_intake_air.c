#include "core_intake_air.h"
#include <math.h>
#include <string.h>

static const double IA_PI    = 3.14159265358979323846;
static const double IA_R_AIR = 287.058; /* J/(kg*K) */
static const double IA_GAMMA = 1.4;

static double ia_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void core_intake_init(IntakeAirState *st, ThrottleType throt, IdleSysType idle,
                      FuelAirLinkType fuel_link) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    IntakeAirCfg *c = &st->cfg;
    c->throt_type       = throt;
    c->idle_type        = idle;
    c->fuel_link_type   = fuel_link;

    c->filter_k_clean   = 1.2e5;   /* ~1.2 kPa @ 0.10 kg/s clean filter */
    c->filter_clog_frac = 0.0;
    c->pipe_k_loss      = 6.0e4;

    c->throt_diam_m     = 0.060;   /* 60 mm throttle body */
    c->throt_cd         = 0.72;
    c->throt_min_deg    = 2.0;
    c->throt_max_deg    = 90.0;
    c->etc_limp_deg     = 7.0;
    c->etc_tau_s        = 0.025;
    c->etc_J            = 4.0e-4;
    c->etc_b            = 0.020;
    c->etc_k            = 0.30;
    c->etc_Km           = 0.857; /* k/Km = 0.35 duty per unit theta */

    c->iacv_max_steps   = 200;
    c->iacv_area_max_m2 = 1.2e-4;  /* ~12.4 mm equivalent bore */
    c->iacv_cd          = 0.68;
    c->wax_T_cold_K     = 283.15;  /* 10 C */
    c->wax_T_hot_K      = 348.15;  /* 75 C */
    c->screw_area_m2    = 1.5e-5;

    c->man_vol_m3       = 0.0035;  /* 3.5 L intake plenum */
    c->map_p_min_pa     = 1.0e4;   /* 10 kPa */
    c->map_p_max_pa     = 2.5e5;   /* 250 kPa (2.5 bar MAP) */

    st->p_man_pa        = 101325.0;
    /* ETC rests on its return spring at limp-home when unpowered */
    st->throt_angle_deg = (throt == THROT_DIESEL_NONE) ? 90.0
                        : (throt == THROT_ETC) ? c->etc_limp_deg : c->throt_min_deg;
    st->throt_frac      = ia_clamp((st->throt_angle_deg - c->throt_min_deg) /
                                   (c->throt_max_deg - c->throt_min_deg), 0.0, 1.0);
    st->throt_vel_frac_s = 0.0;
}

double core_intake_orifice_mdot(double cd, double area_m2, double p_up_pa,
                                double T_up_K, double p_dn_pa) {
    if (area_m2 <= 1e-12 || cd <= 0.0 || p_up_pa <= 100.0 || T_up_K <= 100.0) return 0.0;
    if (p_dn_pa >= p_up_pa) return 0.0;

    double pr = p_dn_pa / p_up_pa;
    if (pr < 0.01) pr = 0.01;

    /* Critical pressure ratio for gamma = 1.4: (2/(g+1))^(g/(g-1)) = 0.52828 */
    static const double PR_CRIT  = 0.5282817877;
    static const double PSI_CRIT = 0.6847314568;

    double psi = PSI_CRIT;
    if (pr > PR_CRIT) {
        double t1 = pow(pr, 2.0 / IA_GAMMA);
        double t2 = pow(pr, (IA_GAMMA + 1.0) / IA_GAMMA);
        double diff = t1 - t2;
        psi = (diff > 0.0) ? sqrt((2.0 * IA_GAMMA / (IA_GAMMA - 1.0)) * diff) : 0.0;
    }
    return cd * area_m2 * (p_up_pa / sqrt(IA_R_AIR * T_up_K)) * psi;
}

void core_intake_step(IntakeAirState *st, const IntakeSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const IntakeAirCfg *c = &st->cfg;
    IntakeSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    double p_amb = (in->p_amb_pa > 1.0e4) ? in->p_amb_pa : 101325.0;
    double T_amb = (in->T_amb_K  > 200.0) ? in->T_amb_K  : 298.15;
    double cmd   = ia_clamp(in->throttle_cmd, 0.0, 1.0);
    double I_act = 0.0;
    double etc_u_eff = 0.0;

    /* 1. Throttle Actuator Dynamics (Cable / ETC / Carb / Diesel-None) */
    double tgt_deg = c->throt_min_deg + cmd * (c->throt_max_deg - c->throt_min_deg);
    if (c->throt_type == THROT_DIESEL_NONE) {
        st->throt_angle_deg = c->throt_max_deg;
        st->throt_frac = 1.0;
        st->throt_vel_frac_s = 0.0;
    } else if (c->throt_type == THROT_ETC) {
        /* 2nd-order geared DC servo (normalized theta):
         *   J*th'' + b*th' + k*(th - th_limp) = Km*u_eff
         * u_eff = signed H-bridge duty, scaled by motor supply voltage.
         * Open/short-gnd/key-off/fault_etc_limp => v_bus or duty is 0 at
         * the motor, u_eff = 0 and the return spring drives th -> th_limp.
         * Hard stops at th = 0 and th = 1 (inelastic: outward vel killed). */
        double span = c->throt_max_deg - c->throt_min_deg;
        double th_limp = ia_clamp((c->etc_limp_deg - c->throt_min_deg) / span, 0.0, 1.0);
        double J  = (c->etc_J  > 1e-9) ? c->etc_J  : 4.0e-4;
        double b  = (c->etc_b  > 0.0)  ? c->etc_b  : 0.020;
        double kk = (c->etc_k  > 0.0)  ? c->etc_k  : 0.30;
        double Km = (c->etc_Km > 0.0)  ? c->etc_Km : 0.857;
        if (!c->fault_etc_limp && in->v_bus_V >= 7.0) {
            double v_scale = ia_clamp(in->v_bus_V / 13.5, 0.0, 1.15);
            etc_u_eff = ia_clamp(in->throttle_cmd, -1.0, 1.0) * v_scale;
            /* Motor current through ~3 Ohm winding [ASSUMED: harness
             * HPACT_ETC r_load = 3 Ohm] */
            I_act += fabs(etc_u_eff) * in->v_bus_V / 3.0;
        }
        int n_sub = (int)ceil(dt_s / 0.00025);
        if (n_sub < 1) n_sub = 1;
        if (n_sub > 400) n_sub = 400;
        double h = dt_s / (double)n_sub;
        for (int s = 0; s < n_sub; s++) {
            double th = st->throt_frac;
            double w  = st->throt_vel_frac_s;
            double k1a = w;
            double k1v = (Km * etc_u_eff - b * w - kk * (th - th_limp)) / J;
            double k2a = w + 0.5 * h * k1v;
            double k2v = (Km * etc_u_eff - b * k2a - kk * (th + 0.5 * h * k1a - th_limp)) / J;
            double k3a = w + 0.5 * h * k2v;
            double k3v = (Km * etc_u_eff - b * k3a - kk * (th + 0.5 * h * k2a - th_limp)) / J;
            double k4a = w + h * k3v;
            double k4v = (Km * etc_u_eff - b * k4a - kk * (th + h * k3a - th_limp)) / J;
            th += (h / 6.0) * (k1a + 2.0 * k2a + 2.0 * k3a + k4a);
            w  += (h / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
            if (th < 0.0) { th = 0.0; if (w < 0.0) w = 0.0; }
            if (th > 1.0) { th = 1.0; if (w > 0.0) w = 0.0; }
            st->throt_frac = th;
            st->throt_vel_frac_s = w;
        }
        st->throt_angle_deg = c->throt_min_deg + st->throt_frac * span;
    } else {
        st->throt_angle_deg = tgt_deg;
        st->throt_frac = cmd;
        st->throt_vel_frac_s = 0.0;
    }

    double th_rad = st->throt_angle_deg * (IA_PI / 180.0);
    double th_min_rad = c->throt_min_deg * (IA_PI / 180.0);
    double A_bore = 0.25 * IA_PI * c->throt_diam_m * c->throt_diam_m;
    double proj = 1.0 - (cos(th_rad) / (cos(th_min_rad) > 1e-4 ? cos(th_min_rad) : 1e-4));
    if (proj < 0.0) proj = 0.0;
    double A_throt = A_bore * (0.002 + 0.998 * proj);

    /* 2. Idle Air Control System Effective Area */
    double A_idle = 0.0;
    double iacv_u = c->fault_iacv_stuck_0 ? 0.0 : ia_clamp(in->iacv_cmd, 0.0, 1.0);
    switch (c->idle_type) {
        case IDLE_IACV_STEPPER: {
            int32_t steps = (int32_t)floor(iacv_u * (double)c->iacv_max_steps + 0.5);
            A_idle = c->iacv_area_max_m2 * ((double)steps / (double)(c->iacv_max_steps > 0 ? c->iacv_max_steps : 1));
            if (!c->fault_iacv_stuck_0 && in->v_bus_V >= 7.0) I_act += 0.35;
            break;
        }
        case IDLE_IACV_PWM_ROTARY:
            A_idle = c->iacv_area_max_m2 * iacv_u;
            if (!c->fault_iacv_stuck_0 && in->v_bus_V >= 7.0) I_act += 0.8 * iacv_u;
            break;
        case IDLE_WAX_THERMO: {
            double span = c->wax_T_hot_K - c->wax_T_cold_K;
            if (span < 1.0) span = 1.0;
            double cold_frac = ia_clamp((c->wax_T_hot_K - in->T_coolant_K) / span, 0.0, 1.0);
            A_idle = c->iacv_area_max_m2 * cold_frac;
            break;
        }
        case IDLE_AIR_SCREW:
            A_idle = c->screw_area_m2;
            break;
        case IDLE_NONE_ETC:
        default:
            A_idle = 0.0;
            break;
    }

    /* 3. Filter + Pipe Pressure Drop + Sub-stepped Manifold Pressure ODE */
    double clog = ia_clamp(c->filter_clog_frac, 0.0, 0.99);
    double k_filt = c->filter_k_clean / ((1.0 - clog) * (1.0 - clog));

    int sub = 8;
    double dt_sub = dt_s / (double)sub;
    double sum_m_th = 0.0, sum_m_id = 0.0, sum_m_lk = 0.0;
    double sum_dp_f = 0.0, sum_dp_p = 0.0, sum_p_pre = 0.0;
    double k_tot = k_filt + c->pipe_k_loss;

    for (int s = 0; s < sub; s++) {
        /* Solve series filter/pipe loss + throttle/IACV orifice consistently:
         * p_amb - p_pre = (k_filt + pipe_k_loss) * m(p_pre, p_man)^2
         * Avoids predictor overshoot/vacuum lock on large/unthrottled bores. */
        double p_pre_s = p_amb;
        double dp_f_s = 0.0, dp_p_s = 0.0;
        if (st->p_man_pa < p_amb && k_tot > 0.0) {
            double p_floor = 0.35 * p_amb;
            double p_lo = (st->p_man_pa > p_floor) ? st->p_man_pa : p_floor;
            double p_hi = p_amb;
            for (int it = 0; it < 10; it++) {
                double p_mid = 0.5 * (p_lo + p_hi);
                double m_mid = core_intake_orifice_mdot(c->throt_cd, A_throt, p_mid, T_amb, st->p_man_pa)
                             + core_intake_orifice_mdot(c->iacv_cd,  A_idle,  p_mid, T_amb, st->p_man_pa);
                if (k_tot * m_mid * m_mid < (p_amb - p_mid)) {
                    p_lo = p_mid;
                } else {
                    p_hi = p_mid;
                }
            }
            p_pre_s = 0.5 * (p_lo + p_hi);
            double dp_tot = p_amb - p_pre_s;
            dp_f_s = dp_tot * (k_filt / k_tot);
            dp_p_s = dp_tot * (c->pipe_k_loss / k_tot);
        }

        double m_th_s = core_intake_orifice_mdot(c->throt_cd, A_throt, p_pre_s, T_amb, st->p_man_pa);
        double m_id_s = core_intake_orifice_mdot(c->iacv_cd,  A_idle,  p_pre_s, T_amb, st->p_man_pa);
        double m_lk_s = core_intake_orifice_mdot(0.65, c->fault_vac_leak_m2, p_amb, T_amb, st->p_man_pa);
        double m_tot_in = m_th_s + m_id_s + m_lk_s;
        double m_eng    = (in->mdot_eng_demand_kgs > 0.0) ? in->mdot_eng_demand_kgs : 0.0;
        double dP = (IA_R_AIR * T_amb / (c->man_vol_m3 > 1e-5 ? c->man_vol_m3 : 1e-5))
                  * (m_tot_in - m_eng) * dt_sub;
        st->p_man_pa = ia_clamp(st->p_man_pa + dP, 1.0e4, p_amb * 3.5);

        sum_m_th  += m_th_s;
        sum_m_id  += m_id_s;
        sum_m_lk  += m_lk_s;
        sum_dp_f  += dp_f_s;
        sum_dp_p  += dp_p_s;
        sum_p_pre += p_pre_s;
    }
    double m_th  = sum_m_th  / (double)sub;
    double m_id  = sum_m_id  / (double)sub;
    double m_lk  = sum_m_lk  / (double)sub;
    double m_maf = m_th + m_id;
    double dp_f  = sum_dp_f  / (double)sub;
    double dp_p  = sum_dp_p  / (double)sub;
    double p_pre = sum_p_pre / (double)sub;

    /* 4. Sensor Electrical Socket Outputs (0..5 V) */
    double tps_norm = ia_clamp((st->throt_angle_deg - c->throt_min_deg) /
                               (c->throt_max_deg - c->throt_min_deg), 0.0, 1.0);
    double v_tps1 = 0.5 + 4.0 * tps_norm;
    double v_tps2 = 4.5 - 4.0 * tps_norm;

    double map_norm = ia_clamp((st->p_man_pa - c->map_p_min_pa) /
                               (c->map_p_max_pa - c->map_p_min_pa), 0.0, 1.0);
    double v_map = 0.5 + 4.0 * map_norm;

    /* Hot-wire MAF King's law approximation: V = 0.8 + 3.8 * (mdot / 0.15)^0.45 */
    double v_maf = c->fault_maf_open ? 0.0
                 : ia_clamp(0.8 + 3.8 * pow(m_maf / 0.15, 0.45), 0.0, 5.0);

    /* NTC IAT thermistor divider (B = 3435 K, R25 = 2200 Ohm, R_pull = 2200 Ohm) */
    double R_iat = 2200.0 * exp(3435.0 * (1.0 / T_amb - 1.0 / 298.15));
    double v_iat = 5.0 * (R_iat / (R_iat + 2200.0));

    /* Carburetor venturi signal if FAL_CARB */
    double rho_air = p_pre / (IA_R_AIR * T_amb);
    double A_vent  = 0.55 * A_bore;
    double v_vent  = (rho_air * A_vent > 1e-9) ? (m_maf / (rho_air * A_vent)) : 0.0;
    double dp_vent = (c->fuel_link_type == FAL_CARB) ? (0.5 * rho_air * v_vent * v_vent) : 0.0;

    o->p_post_filter_pa  = p_amb - dp_f;
    o->p_pre_throt_pa    = p_pre;
    o->p_man_pa          = st->p_man_pa;
    o->dp_filter_pa      = dp_f;
    o->dp_pipe_pa        = dp_p;
    o->dp_venturi_pa     = dp_vent;
    o->throt_angle_deg   = st->throt_angle_deg;
    o->throt_frac        = st->throt_frac;
    o->throt_vel_frac_s  = st->throt_vel_frac_s;
    o->etc_u_eff         = etc_u_eff;
    o->A_throt_eff_m2    = A_throt;
    o->A_idle_eff_m2     = A_idle;
    o->mdot_maf_kgs      = m_maf;
    o->mdot_throt_kgs    = m_th;
    o->mdot_idle_kgs     = m_id;
    o->mdot_leak_kgs     = m_lk;
    o->mdot_total_in_kgs = m_maf + m_lk;
    o->v_maf_V           = v_maf;
    o->v_map_V           = v_map;
    o->v_tps1_V          = v_tps1;
    o->v_tps2_V          = v_tps2;
    o->v_iat_V           = v_iat;
    o->I_act_draw_A      = I_act;
}
