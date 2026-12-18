#include "core_ecu_control.h"
#include "core_types.h"
#include <math.h>
#include <string.h>

static const double ECUC_R_AIR = 287.058; /* J/(kg*K) */

static double ecuc_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

double core_ecuc_lookup_1d(const double *ax, const double *tbl, int n, double x) {
    if (!ax || !tbl || n <= 0) return 0.0;
    if (n == 1 || x <= ax[0]) return tbl[0];
    if (x >= ax[n - 1]) return tbl[n - 1];
    for (int i = 0; i < n - 1; i++) {
        if (x <= ax[i + 1]) {
            double span = ax[i + 1] - ax[i];
            double f = (span > 1e-12) ? ((x - ax[i]) / span) : 0.0;
            return tbl[i] + f * (tbl[i + 1] - tbl[i]);
        }
    }
    return tbl[n - 1];
}

double core_ecuc_lookup_2d_n(const double *ax_y, int n_y,
                             const double *ax_x, int n_x,
                             const double tbl[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS],
                             double y, double x) {
    int iy = 0, ix = 0;
    double fy = 0.0, fx = 0.0;

    if (!ax_y || !ax_x || !tbl ||
        n_y < 2 || n_y > ECUC_MAX_LOAD_BINS ||
        n_x < 2 || n_x > ECUC_MAX_RPM_BINS) {
        return 0.0;
    }

    if (y <= ax_y[0]) {
        iy = 0; fy = 0.0;
    } else if (y >= ax_y[n_y - 1]) {
        iy = n_y - 2; fy = 1.0;
    } else {
        for (int i = 0; i < n_y - 1; i++) {
            if (y <= ax_y[i + 1]) {
                iy = i;
                double span = ax_y[i + 1] - ax_y[i];
                fy = (span > 1e-12) ? ((y - ax_y[i]) / span) : 0.0;
                break;
            }
        }
    }

    if (x <= ax_x[0]) {
        ix = 0; fx = 0.0;
    } else if (x >= ax_x[n_x - 1]) {
        ix = n_x - 2; fx = 1.0;
    } else {
        for (int j = 0; j < n_x - 1; j++) {
            if (x <= ax_x[j + 1]) {
                ix = j;
                double span = ax_x[j + 1] - ax_x[j];
                fx = (span > 1e-12) ? ((x - ax_x[j]) / span) : 0.0;
                break;
            }
        }
    }

    double v00 = tbl[iy][ix];
    double v01 = tbl[iy][ix + 1];
    double v10 = tbl[iy + 1][ix];
    double v11 = tbl[iy + 1][ix + 1];
    double v0  = v00 + fx * (v01 - v00);
    double v1  = v10 + fx * (v11 - v10);
    return v0 + fy * (v1 - v0);
}

double core_ecuc_lookup_2d(const double *ax_y, const double *ax_x,
                           const double tbl[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS],
                           double y, double x) {
    return core_ecuc_lookup_2d_n(ax_y, ECUC_LOAD_BINS, ax_x, ECUC_RPM_BINS, tbl, y, x);
}

int core_ecuc_validate_cfg(const EcuCtrlCfg *cfg) {
    if (!cfg) return (int)SIM_ERR_CONFIG;
    if (cfg->n_cyl < 1 || cfg->n_cyl > 16) return (int)SIM_ERR_CONFIG;
    if (cfg->n_rpm_bins < 2 || cfg->n_rpm_bins > ECUC_MAX_RPM_BINS) return (int)SIM_ERR_CONFIG;
    if (cfg->n_load_bins < 2 || cfg->n_load_bins > ECUC_MAX_LOAD_BINS) return (int)SIM_ERR_CONFIG;
    if (cfg->n_vbat_bins < 2 || cfg->n_vbat_bins > ECUC_MAX_VBAT_BINS) return (int)SIM_ERR_CONFIG;
    if (!isfinite(cfg->V_cyl_disp_m3) || cfg->V_cyl_disp_m3 <= 0.0) return (int)SIM_ERR_CONFIG;
    if (!isfinite(cfg->afr_stoich) || cfg->afr_stoich <= 1.0) return (int)SIM_ERR_CONFIG;
    if (!isfinite(cfg->inj_flow_ref_kgs) || cfg->inj_flow_ref_kgs <= 0.0) return (int)SIM_ERR_CONFIG;
    if (!isfinite(cfg->p_rail_ref_pa) || cfg->p_rail_ref_pa <= 0.0) return (int)SIM_ERR_CONFIG;

    for (int j = 0; j < cfg->n_rpm_bins; j++) {
        if (!isfinite(cfg->rpm_axis[j])) return (int)SIM_ERR_CONFIG;
        if (j > 0 && cfg->rpm_axis[j] <= cfg->rpm_axis[j - 1]) return (int)SIM_ERR_CONFIG;
    }
    for (int i = 0; i < cfg->n_load_bins; i++) {
        if (!isfinite(cfg->load_axis_pa[i])) return (int)SIM_ERR_CONFIG;
        if (i > 0 && cfg->load_axis_pa[i] <= cfg->load_axis_pa[i - 1]) return (int)SIM_ERR_CONFIG;
    }
    for (int i = 0; i < cfg->n_load_bins; i++) {
        for (int j = 0; j < cfg->n_rpm_bins; j++) {
            if (!isfinite(cfg->ve_map[i][j]) || cfg->ve_map[i][j] <= 0.0 ||
                !isfinite(cfg->ign_adv_map[i][j])) {
                return (int)SIM_ERR_CONFIG;
            }
        }
    }
    for (int i = 0; i < cfg->n_vbat_bins; i++) {
        if (!isfinite(cfg->vbat_axis_V[i]) ||
            !isfinite(cfg->dwell_table_s[i]) || cfg->dwell_table_s[i] < 0.0 ||
            !isfinite(cfg->inj_dead_table_s[i]) || cfg->inj_dead_table_s[i] < 0.0) {
            return (int)SIM_ERR_CONFIG;
        }
        if (i > 0 && cfg->vbat_axis_V[i] <= cfg->vbat_axis_V[i - 1]) return (int)SIM_ERR_CONFIG;
    }
    return 0;
}

void core_ecuc_init(EcuCtrlState *st, EcuCtrlEngineType eng_type) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    EcuCtrlCfg *c = &st->cfg;
    c->eng_type      = eng_type;
    c->n_cyl         = 4;
    c->n_rpm_bins    = ECUC_RPM_BINS;
    c->n_load_bins   = ECUC_LOAD_BINS;
    c->n_vbat_bins   = ECUC_VBAT_BINS;
    c->V_cyl_disp_m3 = 5.0e-4; /* 500 cc per cylinder (2.0L I4) */

    static const double rpm_def[ECUC_RPM_BINS]   = {600.0, 1200.0, 2000.0, 3500.0, 5000.0, 6500.0};
    static const double load_def[ECUC_LOAD_BINS] = {30.0e3, 60.0e3, 100.0e3, 150.0e3, 220.0e3};
    static const double ve_def[ECUC_LOAD_BINS][ECUC_RPM_BINS] = {
        {0.55, 0.60, 0.65, 0.68, 0.66, 0.62}, /* 30 kPa  */
        {0.64, 0.70, 0.76, 0.80, 0.78, 0.74}, /* 60 kPa  */
        {0.72, 0.80, 0.88, 0.94, 0.92, 0.86}, /* 100 kPa */
        {0.76, 0.84, 0.92, 0.98, 0.96, 0.90}, /* 150 kPa */
        {0.78, 0.86, 0.94, 1.00, 0.98, 0.92}  /* 220 kPa */
    };
    static const double adv_def[ECUC_LOAD_BINS][ECUC_RPM_BINS] = {
        {14.0, 22.0, 30.0, 36.0, 38.0, 38.0}, /* 30 kPa  */
        {12.0, 18.0, 26.0, 32.0, 34.0, 34.0}, /* 60 kPa  */
        {10.0, 14.0, 20.0, 25.0, 27.0, 28.0}, /* 100 kPa */
        { 8.0, 10.0, 14.0, 18.0, 20.0, 21.0}, /* 150 kPa */
        { 6.0,  8.0, 10.0, 13.0, 15.0, 16.0}  /* 220 kPa */
    };
    static const double vbat_def[ECUC_VBAT_BINS] = {8.0, 10.0, 12.0, 14.0, 16.0};
    static const double dwl_def[ECUC_VBAT_BINS]  = {5.5e-3, 4.2e-3, 3.3e-3, 2.7e-3, 2.3e-3};
    static const double dead_def[ECUC_VBAT_BINS] = {1.8e-3, 1.3e-3, 1.0e-3, 0.8e-3, 0.7e-3};

    memcpy(c->rpm_axis,         rpm_def,  sizeof(rpm_def));
    memcpy(c->load_axis_pa,     load_def, sizeof(load_def));
    for (int i = 0; i < ECUC_LOAD_BINS; i++) {
        memcpy(c->ve_map[i],      ve_def[i],  sizeof(ve_def[i]));
        memcpy(c->ign_adv_map[i], adv_def[i], sizeof(adv_def[i]));
    }
    memcpy(c->vbat_axis_V,      vbat_def, sizeof(vbat_def));
    memcpy(c->dwell_table_s,    dwl_def,  sizeof(dwl_def));
    memcpy(c->inj_dead_table_s, dead_def, sizeof(dead_def));

    if (eng_type == ECUC_ENG_CI_DIESEL) {
        static const double dead_ci[ECUC_VBAT_BINS] = {0.28e-3, 0.22e-3, 0.18e-3, 0.15e-3, 0.14e-3};
        c->afr_stoich        = 14.5;
        c->inj_flow_ref_kgs  = 0.025;  /* 25 g/s CRDI @ 1200 bar */
        c->p_rail_ref_pa     = 1.2e8;  /* 1200 bar */
        c->rpm_rev_limit     = 4600.0;
        c->p_rail_min_pa     = 3.5e7;  /* 350 bar idle */
        c->p_rail_max_pa     = 1.6e8;  /* 1600 bar WOT */
        memcpy(c->inj_dead_table_s, dead_ci, sizeof(dead_ci));
    } else {
        c->afr_stoich        = 14.7;
        c->inj_flow_ref_kgs  = 0.0050; /* ~400 cc/min gasoline @ 3.5 bar */
        c->p_rail_ref_pa     = 3.5e5;  /* 3.5 bar */
        c->rpm_rev_limit     = 6500.0;
        c->p_rail_min_pa     = 3.5e5;
        c->p_rail_max_pa     = 3.5e5;
    }

    c->knock_retard_step_deg = 3.0;
    c->knock_retard_max_deg  = 12.0;
    c->knock_recovery_deg_s  = 1.5;

    c->kp_stft        = 0.35;
    c->ki_stft        = 1.20;
    c->k_ltft_learn   = 0.25;
    c->stft_limit     = 0.25;
    c->ltft_limit     = 0.20;
    c->T_clt_cl_min_K = 333.15; /* 60 C */

    c->idle_rpm_warm  = 800.0;
    c->idle_rpm_cold  = 1200.0;
    c->idle_base_duty = 0.14;
    c->kp_idle        = 5.0e-4;
    c->ki_idle        = 1.2e-3;
    c->kd_idle        = 2.0e-5;
    st->idle_prev_err = 1.0e9;

    c->p_boost_max_pa = 2.0e5;   /* 2.0 bar abs */
    c->kp_wg_per_pa   = 1.5e-5;  /* 0.1 bar -> 0.15 duty */
    c->ki_wg_per_pas  = 3.0e-5;

    c->kp_scv_per_pa  = 2.5e-8;  /* 100 bar -> 0.25 duty */
    c->ki_scv_per_pas = 8.0e-8;

    c->rpm_rev_hyst      = 150.0;
    c->limp_rpm_limit    = 2500.0;
    c->limp_etc_max      = 0.25;
    c->limp_boost_max_pa = 1.15e5;
    c->limp_rail_max_pa  = 6.0e7; /* 600 bar */
    /* [ASSUMED gains: tuned on J=4e-4,b=0.02,k=0.30,Km=0.857 servo,
     * 1 ms ECU step + 2 ms feedback delay; WOT step overshoot ~3%] */
    c->etc_kp            = 2.5;
    c->etc_ki            = 8.0;
    c->etc_kd            = 0.04;
    c->etc_ff_per_frac   = 0.35;  /* = k/Km of core_intake_air servo */
    c->etc_theta_limp    = 0.0568;/* (7-2)/(90-2) deg */
    c->ww_x               = (eng_type == ECUC_ENG_SI_GASOLINE) ? 0.35 : 0.0;
    c->ww_tau_s           = 0.25;
    st->m_film_obs_kg     = 0.0;
    st->etc_target_slewed = c->etc_theta_limp;
    st->etc_prev_tps      = c->etc_theta_limp;
    c->ckp_tdc_offset_deg = 0.0;
    {
        static const double def_4cyl[4] = {0.0, 180.0, 540.0, 360.0};
        for (int k = 0; k < 16; k++) {
            c->fire_offset_deg[k] = (k < 4) ? def_4cyl[k] : fmod((double)k * (720.0 / 16.0), 720.0);
        }
    }
}

void core_ecuc_step(EcuCtrlState *st, const EcuCtrlSocketIn *in, double dt_s) {
    if (!st || !in || dt_s <= 0.0) return;
    const EcuCtrlCfg *c = &st->cfg;
    EcuCtrlSocketOut *o = &st->out;
    memset(o, 0, sizeof(*o));

    int32_t limp   = (in->limp_home_in != 0) ? 1 : 0;
    double  rpm    = (in->rpm > 0.0) ? in->rpm : 0.0;
    double  pedal  = ecuc_clamp(in->pedal_frac, 0.0, 1.0);
    double  p_map  = (in->p_map_pa > 1.0e4) ? in->p_map_pa : 101325.0;
    double  T_iat  = (in->T_iat_K  > 200.0) ? in->T_iat_K  : 298.15;
    double  T_clt  = (in->T_clt_K  > 200.0) ? in->T_clt_K  : 353.15;
    double  v_batt = (in->v_batt_V > 4.0)   ? in->v_batt_V : 12.0;

    /* 1. Rev Limiter with Hysteresis & Limp-Home RPM Cap */
    double rpm_cap = limp ? c->limp_rpm_limit : c->rpm_rev_limit;
    if (rpm >= rpm_cap) {
        st->rev_cut_latched = 1;
    } else if (rpm <= (rpm_cap - c->rpm_rev_hyst)) {
        st->rev_cut_latched = 0;
    }

    /* 2. Idle Speed Target & PID + ETC / IACV Command */
    double cold_f = ecuc_clamp((343.15 - T_clt) / 70.0, 0.0, 1.0);
    double idle_tgt = c->idle_rpm_warm + cold_f * (c->idle_rpm_cold - c->idle_rpm_warm);
    double idle_out = c->idle_base_duty;

    if (pedal < 0.02 && !st->rev_cut_latched) {
        double err_rpm  = idle_tgt - rpm;
        double d_err    = (fabs(st->idle_prev_err) < 1.0e8)
                          ? ((err_rpm - st->idle_prev_err) / dt_s)
                          : 0.0;
        st->idle_prev_err = err_rpm;

        double i_cand = ecuc_clamp(st->idle_i + c->ki_idle * err_rpm * dt_s, -0.10, 0.45);
        double u_raw  = c->idle_base_duty + c->kp_idle * err_rpm + i_cand + c->kd_idle * d_err;
        if ((u_raw >= 0.02 && u_raw <= 0.60) ||
            (u_raw > 0.60 && err_rpm < 0.0) ||
            (u_raw < 0.02 && err_rpm > 0.0)) {
            st->idle_i = i_cand;
        }
        idle_out = ecuc_clamp(c->idle_base_duty + c->kp_idle * err_rpm + st->idle_i + c->kd_idle * d_err,
                              0.02, 0.60);
    } else {
        st->idle_prev_err = 1.0e9;
    }

    double etc_cmd = (pedal < 0.02) ? idle_out : ecuc_clamp(idle_out + pedal * (1.0 - idle_out), 0.0, 1.0);
    if (limp && etc_cmd > c->limp_etc_max) {
        etc_cmd = c->limp_etc_max;
    }
    if (c->eng_type == ECUC_ENG_CI_DIESEL) {
        etc_cmd = 1.0; /* Unthrottled diesel intake */
    }

    /* 2b. ETC closed-loop position servo: target slew + FF/PID vs TPS.
     * etc_cmd remains the (slewed) target fraction for telemetry/tests;
     * etc_duty is the signed H-bridge duty actually sent via HPACT_ETC.
     * TPS implausible => drive cut (duty 0), spring returns to limp. */
    {
        /* Demand slew: production ETC full travel is ~100-200 ms;
         * 6.5/s up (~154 ms) matches servo capability without the
         * torque-step overshoot of an unshaped step. The previous
         * 4/s (250 ms) starved tip-in air charge vs the servo. */
        double slew = ((etc_cmd > st->etc_target_slewed) ? 6.5 : 8.0) * dt_s;
        double d_tgt = etc_cmd - st->etc_target_slewed;
        if (d_tgt > slew) d_tgt = slew;
        if (d_tgt < -slew) d_tgt = -slew;
        st->etc_target_slewed = ecuc_clamp(st->etc_target_slewed + d_tgt, 0.0, 1.0);
        if (limp && st->etc_target_slewed > c->limp_etc_max) {
            /* Safety derate bypasses demand slew; servo lag is the
             * physical smoothing, target cap applies immediately. */
            st->etc_target_slewed = c->limp_etc_max;
        }
        etc_cmd = st->etc_target_slewed;
    }
    double tps_meas = ecuc_clamp(in->tps_frac, 0.0, 1.0);
    double etc_err  = etc_cmd - tps_meas;
    double etc_duty = 0.0;
    {
        double vel_raw = (tps_meas - st->etc_prev_tps) / dt_s;
        st->etc_prev_tps = tps_meas;
        st->etc_vel_est += (dt_s / (dt_s + 0.010)) * (vel_raw - st->etc_vel_est);
        if (c->eng_type != ECUC_ENG_CI_DIESEL && in->tps_valid) {
            double u_ff = c->etc_ff_per_frac * (etc_cmd - c->etc_theta_limp);
            double u_unsat = u_ff + c->etc_kp * etc_err + st->etc_i
                           - c->etc_kd * st->etc_vel_est;
            /* Battery-voltage compensation (plant scales duty by V/13.5) */
            double v_comp = ecuc_clamp(13.5 / ecuc_clamp(v_batt, 7.0, 16.0), 0.85, 1.40);
            etc_duty = ecuc_clamp(u_unsat * v_comp, -1.0, 1.0);
            if ((etc_duty > -1.0 && etc_duty < 1.0) ||
                (etc_duty >= 1.0 && etc_err < 0.0) ||
                (etc_duty <= -1.0 && etc_err > 0.0)) {
                st->etc_i = ecuc_clamp(st->etc_i + c->etc_ki * etc_err * dt_s,
                                       -0.25, 0.25);
            }
        } else {
            st->etc_i = 0.0;
        }
    }

    /* 3. 2D VE Map & Speed-Density Trapped Air Mass */
    int n_load = (c->n_load_bins >= 2 && c->n_load_bins <= ECUC_MAX_LOAD_BINS) ? c->n_load_bins : ECUC_LOAD_BINS;
    int n_rpm  = (c->n_rpm_bins  >= 2 && c->n_rpm_bins  <= ECUC_MAX_RPM_BINS)  ? c->n_rpm_bins  : ECUC_RPM_BINS;
    int n_vbat = (c->n_vbat_bins >= 2 && c->n_vbat_bins <= ECUC_MAX_VBAT_BINS) ? c->n_vbat_bins : ECUC_VBAT_BINS;

    double ve = core_ecuc_lookup_2d_n(c->load_axis_pa, n_load, c->rpm_axis, n_rpm, c->ve_map, p_map, rpm);
    double m_air_cyl = ve * (p_map * c->V_cyl_disp_m3) / (ECUC_R_AIR * T_iat);

    /* 4. Target Lambda & Closed-Loop O2 STFT / LTFT */
    double lam_tgt = 1.0;
    if (c->eng_type == ECUC_ENG_SI_GASOLINE) {
        if (p_map > 1.25e5 || pedal > 0.80) lam_tgt = 0.85; /* WOT power enrichment */
        else lam_tgt = 1.00;
    } else {
        /* Diesel torque-demand lean lambda (smoke-limited floor 1.25) */
        lam_tgt = ecuc_clamp(3.8 - 2.55 * pedal, 1.25, 4.5);
    }

    int32_t cl_ok = (c->eng_type == ECUC_ENG_SI_GASOLINE) &&
                    in->sync_ok && !st->rev_cut_latched &&
                    (T_clt >= c->T_clt_cl_min_K) &&
                    (pedal < 0.80) && (p_map < 1.25e5) &&
                    (in->lambda_meas > 0.40 && in->lambda_meas < 2.00);

    double stft = 0.0;
    if (cl_ok) {
        double err_lam = in->lambda_meas - lam_tgt; /* +err = lean -> add fuel */
        st->stft_i = ecuc_clamp(st->stft_i + c->ki_stft * err_lam * dt_s,
                                -c->stft_limit, c->stft_limit);
        stft = ecuc_clamp(c->kp_stft * err_lam + st->stft_i,
                          -c->stft_limit, c->stft_limit);

        /* Slow LTFT adaptation with bumpless bleed from STFT integrator */
        if (fabs(st->stft_i) > 0.005) {
            double d_ltft = c->k_ltft_learn * st->stft_i * dt_s;
            double ltft_new = ecuc_clamp(st->ltft + d_ltft, -c->ltft_limit, c->ltft_limit);
            double actual_delta = ltft_new - st->ltft;
            st->ltft   = ltft_new;
            st->stft_i -= actual_delta;
        }
    }

    /* 5. Fuel Mass Command & Injector Pulse Width */
    double cold_enrich = 1.0 + 0.25 * cold_f;
    double m_fuel_cmd = 0.0;
    double inj_pw_s   = 0.0;

    if (in->sync_ok && !st->rev_cut_latched) {
        if (c->eng_type == ECUC_ENG_SI_GASOLINE) {
            double m_base = m_air_cyl / (c->afr_stoich * lam_tgt);
            m_fuel_cmd = m_base * (1.0 + stft) * (1.0 + st->ltft) * cold_enrich;
        } else {
            /* Diesel: cranking start-quantity, idle governor below 2% pedal, torque demand bounded by smoke limit */
            double eff_ped = limp ? ecuc_clamp(pedal, 0.0, 0.35) : pedal;
            double m_req   = (pedal < 0.02 && in->sync_ok)
                             ? (2.0e-6 + 5.5e-5 * idle_out) * cold_enrich
                             : (1.0e-5 + 5.5e-5 * eff_ped) * cold_enrich;
            if (rpm < 550.0) {
                double m_crank = 3.5e-5 * cold_enrich;
                if (m_req < m_crank) m_req = m_crank;
            }
            double lam_smoke = (rpm < 550.0) ? 1.05 : 1.25;
            double m_smoke = m_air_cyl / (c->afr_stoich * lam_smoke);
            m_fuel_cmd = (m_req < m_smoke) ? m_req : m_smoke;
        }

        /* X-tau transient compensation (PFI): invert the Aquino film
         * model so fuel reaching the cylinder tracks m_fuel_cmd during
         * tip-in/tip-out; observer integrates the commanded injector
         * flow with the same exact discretization as the plant film.
         * Steady state is identity (mdot_inj == mdot_des). */
        if (c->eng_type == ECUC_ENG_SI_GASOLINE && c->ww_x > 0.0 &&
            c->ww_x < 0.9 && c->ww_tau_s > 0.0) {
            double f_cyc = (rpm > 120.0) ? (rpm / 120.0) : 1.0;
            double mdot_des = m_fuel_cmd * f_cyc;
            double mdot_cmd = (mdot_des - st->m_film_obs_kg / c->ww_tau_s)
                            / (1.0 - c->ww_x);
            if (mdot_cmd < 0.0) mdot_cmd = 0.0;
            if (mdot_cmd > 3.0 * mdot_des + 1.0e-4) {
                mdot_cmd = 3.0 * mdot_des + 1.0e-4; /* injector authority cap */
            }
            m_fuel_cmd = mdot_cmd / f_cyc;
            {
                double e = exp(-dt_s / c->ww_tau_s);
                double rail_avail = (in->p_rail_pa > 0.5e5) ? 1.0
                                  : ecuc_clamp(in->p_rail_pa / 0.5e5, 0.0, 1.0);
                st->m_film_obs_kg = st->m_film_obs_kg * e
                    + c->ww_x * (mdot_cmd * rail_avail) * c->ww_tau_s * (1.0 - e);
            }
        }

        double p_rail_eff = (in->p_rail_pa > 0.5e5) ? in->p_rail_pa : c->p_rail_ref_pa;
        double flow_scale = sqrt(p_rail_eff / (c->p_rail_ref_pa > 1.0e4 ? c->p_rail_ref_pa : 3.5e5));
        double mdot_inj   = c->inj_flow_ref_kgs * flow_scale;
        double dead_s     = core_ecuc_lookup_1d(c->vbat_axis_V, c->inj_dead_table_s,
                                                n_vbat, v_batt);
        inj_pw_s = dead_s + ((mdot_inj > 1e-9) ? (m_fuel_cmd / mdot_inj) : 0.0);
    }

    /* 6. Ignition Advance, Knock Retard & Battery-Compensated Dwell */
    if (in->knock_detected) {
        st->knock_retard_deg = ecuc_clamp(st->knock_retard_deg + c->knock_retard_step_deg,
                                          0.0, c->knock_retard_max_deg);
    } else if (st->knock_retard_deg > 0.0) {
        st->knock_retard_deg -= c->knock_recovery_deg_s * dt_s;
        if (st->knock_retard_deg < 0.0) st->knock_retard_deg = 0.0;
    }

    double base_adv = core_ecuc_lookup_2d_n(c->load_axis_pa, n_load, c->rpm_axis, n_rpm, c->ign_adv_map, p_map, rpm);
    double ign_adv  = ecuc_clamp(base_adv - st->knock_retard_deg, -5.0, 45.0);
    double dwell_s  = core_ecuc_lookup_1d(c->vbat_axis_V, c->dwell_table_s, n_vbat, v_batt);
    int32_t spk_en  = (c->eng_type == ECUC_ENG_SI_GASOLINE) && in->sync_ok && !st->rev_cut_latched;

    /* 7. Turbo Wastegate Boost PID (wg_cmd: 0=closed/spool, 1=open/bleed) */
    double p_boost_tgt = 101325.0 + pedal * (c->p_boost_max_pa - 101325.0);
    if (limp && p_boost_tgt > c->limp_boost_max_pa) {
        p_boost_tgt = c->limp_boost_max_pa;
    }
    double err_boost = in->p_boost_pa - p_boost_tgt; /* +err = overboost -> open WG */
    st->wg_i = ecuc_clamp(st->wg_i + c->ki_wg_per_pas * err_boost * dt_s, 0.0, 1.0);
    double wg_cmd = ecuc_clamp(c->kp_wg_per_pa * err_boost + st->wg_i, 0.0, 1.0);

    /* 8. CRDI / GDI SCV Rail Pressure PID */
    double p_rail_tgt = c->p_rail_min_pa;
    double scv_duty   = 0.0;
    if (c->eng_type == ECUC_ENG_CI_DIESEL) {
        double rpm_norm = ecuc_clamp(rpm / 4000.0, 0.0, 1.0);
        p_rail_tgt = ecuc_clamp(c->p_rail_min_pa + 1.10e8 * pedal + 1.5e7 * rpm_norm,
                                c->p_rail_min_pa, c->p_rail_max_pa);
        if (limp && p_rail_tgt > c->limp_rail_max_pa) {
            p_rail_tgt = c->limp_rail_max_pa;
        }
        double err_rail = p_rail_tgt - in->p_rail_pa; /* +err = low rail -> increase SCV */
        st->scv_i = ecuc_clamp(st->scv_i + c->ki_scv_per_pas * err_rail * dt_s, 0.0, 1.0);
        scv_duty  = ecuc_clamp(c->kp_scv_per_pa * err_rail + st->scv_i, 0.0, 1.0);
    }

    /* 9. EGR schedule (M10 Task 5; was hard 0 in the orchestrator):
     * warm part-load only — closed at idle (stability), WOT (power/
     * smoke), cold (condensation/fouling) and in limp. Diesel runs
     * higher rates for NOx; SI moderate. Valve opening only: actual
     * EGR mass flow is the exhaust-orifice/cooler physics downstream,
     * and it displaces fresh air in the intake demand balance, so
     * excess EGR shows up as lower lambda / more soot. */
    double egr_cmd = 0.0;
    if (in->sync_ok && !limp && !st->rev_cut_latched && T_clt > 333.15) {
        double load_win = ecuc_clamp(pedal / 0.08, 0.0, 1.0)
                        * ecuc_clamp((0.75 - pedal) / 0.20, 0.0, 1.0);
        double rpm_win  = ecuc_clamp((rpm - 1100.0) / 500.0, 0.0, 1.0)
                        * ecuc_clamp((3800.0 - rpm) / 800.0, 0.0, 1.0);
        double egr_max  = (c->eng_type == ECUC_ENG_CI_DIESEL) ? 0.65 : 0.35;
        egr_cmd = egr_max * load_win * rpm_win;
    }

    /* Populate Decoupled Socket Out */
    o->ve_est             = ve;
    o->m_air_cyl_kg       = m_air_cyl;
    o->lambda_target      = lam_tgt;
    o->m_fuel_cmd_kg      = m_fuel_cmd;
    o->inj_pw_s           = inj_pw_s;
    o->ign_adv_deg        = ign_adv;
    o->dwell_s            = dwell_s;
    o->knock_retard_deg   = st->knock_retard_deg;
    o->stft               = stft;
    o->ltft               = st->ltft;
    o->idle_rpm_target    = idle_tgt;
    o->etc_cmd            = etc_cmd;
    o->etc_duty           = etc_duty;
    o->etc_err            = etc_err;
    o->pedal_est_frac     = pedal;
    o->tps_meas_frac      = tps_meas;
    o->iacv_cmd           = idle_out;
    o->p_boost_tgt_pa     = p_boost_tgt;
    o->wg_cmd             = wg_cmd;
    o->egr_cmd            = egr_cmd;
    o->p_rail_tgt_pa      = p_rail_tgt;
    o->scv_duty           = scv_duty;
    o->prv_setpoint_pa    = p_rail_tgt * 1.05;
    o->lp_pump_duty       = (in->sync_ok || in->key_crank) ? 1.0 : 0.0;
    o->closed_loop_active = cl_ok;
    o->spark_enable       = spk_en;
    o->rev_limit_active   = st->rev_cut_latched;
    o->limp_active        = limp;
}
