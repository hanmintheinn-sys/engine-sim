#include "core_ecu.h"
#include <string.h>

/* ============================================================================
 * Deterministic PRNG (xorshift64*, Vigna 2014)
 * ============================================================================ */

uint64_t core_ecu_xorshift64s(uint64_t *state)
{
    uint64_t x = (state && *state != 0u) ? *state : 0x9E3779B97F4A7C15ULL;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    if (state) {
        *state = x;
    }
    return x * 0x2545F4914F6CDD1DULL;
}

double core_ecu_rand_normal(uint64_t *state)
{
    /* Box-Muller transform using 53-bit uniform draws */
    uint64_t r1 = core_ecu_xorshift64s(state);
    uint64_t r2 = core_ecu_xorshift64s(state);
    double u1 = ((double)(r1 >> 11) + 0.5) * (1.0 / 9007199254740992.0);
    double u2 = ((double)(r2 >> 11) + 0.5) * (1.0 / 9007199254740992.0);
    return sqrt(-2.0 * log(u1)) * cos(CORE_TWO_PI * u2);
}

/* ============================================================================
 * 16x16 Bilinear Table Lookup & Speed-Density (§7.2.1)
 * ============================================================================ */

int core_ecu_table2d_validate(const Table2D16x16 *tbl)
{
    int i;
    if (!tbl) {
        return (int)SIM_ERR_CONFIG;
    }
    for (i = 0; i < ECU_TBL_N - 1; ++i) {
        if (!(tbl->x_axis[i + 1] > tbl->x_axis[i]) ||
            !(tbl->y_axis[i + 1] > tbl->y_axis[i])) {
            return (int)SIM_ERR_CONFIG;
        }
    }
    return 0;
}

static void find_axis_bracket(const double axis[ECU_TBL_N], double val,
                              int *i0_out, int *i1_out, double *t_out)
{
    int i;
    if (val <= axis[0]) {
        *i0_out = 0; *i1_out = 0; *t_out = 0.0;
        return;
    }
    if (val >= axis[ECU_TBL_N - 1]) {
        *i0_out = ECU_TBL_N - 1; *i1_out = ECU_TBL_N - 1; *t_out = 0.0;
        return;
    }
    for (i = 0; i < ECU_TBL_N - 1; ++i) {
        if (val <= axis[i + 1]) {
            *i0_out = i;
            *i1_out = i + 1;
            *t_out  = (val - axis[i]) / (axis[i + 1] - axis[i]);
            return;
        }
    }
    *i0_out = ECU_TBL_N - 1; *i1_out = ECU_TBL_N - 1; *t_out = 0.0;
}

double core_ecu_table2d_eval(const Table2D16x16 *tbl, double x, double y)
{
    int ix0, ix1, iy0, iy1;
    double tx, ty, v00, v10, v01, v11, v0, v1;

    find_axis_bracket(tbl->x_axis, x, &ix0, &ix1, &tx);
    find_axis_bracket(tbl->y_axis, y, &iy0, &iy1, &ty);

    v00 = tbl->values[iy0 * ECU_TBL_N + ix0];
    v10 = tbl->values[iy0 * ECU_TBL_N + ix1];
    v01 = tbl->values[iy1 * ECU_TBL_N + ix0];
    v11 = tbl->values[iy1 * ECU_TBL_N + ix1];

    v0 = v00 + tx * (v10 - v00);
    v1 = v01 + tx * (v11 - v01);
    return v0 + ty * (v1 - v0);
}

double core_ecu_speed_density_air(double p_map, double T_iat, double V_d, double ve)
{
    double T_safe = core_max(T_iat, CORE_T_MIN);
    return (p_map * V_d / (CORE_R_AIR * T_safe)) * ve;
}

/* ============================================================================
 * Trigger Wheel Synthesis & Missing-Tooth Decoder (§7.1, C17, C18)
 * ============================================================================ */

void core_ecu_trigger_init_pattern(TriggerConfig *cfg, int pattern_id)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->tooth0_offset_rad = 0.0;
    cfg->cam_pulse_cyc_rad = CORE_PI; /* 180 deg in [0, 360) for <= 1.0 rev lock (C18) */

    switch (pattern_id) {
    case 0: /* 60-2 */
        cfg->n_teeth = 60; cfg->n_missing = 2; cfg->n_extra = 0; cfg->extra_slot_pos = 0.0;
        break;
    case 1: /* 36-2 */
        cfg->n_teeth = 36; cfg->n_missing = 2; cfg->n_extra = 0; cfg->extra_slot_pos = 0.0;
        break;
    case 2: /* 36-1 */
        cfg->n_teeth = 36; cfg->n_missing = 1; cfg->n_extra = 0; cfg->extra_slot_pos = 0.0;
        break;
    case 3: /* 36-2+1 */
    default:
        cfg->n_teeth = 36; cfg->n_missing = 2; cfg->n_extra = 1; cfg->extra_slot_pos = 17.5;
        break;
    }
}

void core_ecu_trigger_reset(TriggerState *st)
{
    memset(st, 0, sizeof(*st));
    st->sync_state = ECU_SYNC_NONE;
}

void core_ecu_trigger_on_cam(TriggerState *st)
{
    st->cam_seen_this_rev = 1;
}

void core_ecu_trigger_on_tooth(const TriggerConfig *cfg, TriggerState *st, double t_event)
{
    double dth0 = CORE_TWO_PI / (double)cfg->n_teeth;
    int n_phys_total = (cfg->n_teeth - cfg->n_missing) + cfg->n_extra;
    double dt_cur, r, r_lo, r_hi;
    double dt_norm_new, dth_span, omega_mid, t_mid;

    st->tooth_count++;

    if (!st->has_prev_tooth) {
        st->t_last_tooth = t_event;
        st->has_prev_tooth = 1;
        return;
    }

    dt_cur = t_event - st->t_last_tooth;
    if (dt_cur <= 1.0e-12) {
        st->flags |= SIM_WARN_SYNC_LOSS;
        st->sync_loss_count++;
        st->sync_state = ECU_SYNC_NONE;
        st->in_plus_one_half = 0;
        return;
    }

    if (st->dt_last_norm <= 0.0) {
        st->dt_last_norm = dt_cur;
        omega_mid = dth0 / dt_cur;
        t_mid = t_event - 0.5 * dt_cur;
        st->omega_interval_prev = omega_mid;
        st->t_mid_prev = t_mid;
        st->has_omega_prev = 1;
        st->omega_meas = omega_mid;
        st->t_last_tooth = t_event;
        return;
    }

    r    = dt_cur / st->dt_last_norm;
    r_lo = 1.0 + 0.55 * (double)cfg->n_missing;
    r_hi = 1.0 + 1.45 * (double)cfg->n_missing;

    dt_norm_new = st->dt_last_norm;
    dth_span    = dth0;

    if (cfg->n_extra > 0 && st->in_plus_one_half) {
        /* Expect second half of the +1 extra tooth pair (C17) */
        if (r >= 0.38 && r <= 0.64) {
            st->in_plus_one_half = 0;
            dt_norm_new = 2.0 * dt_cur;
            dth_span    = 0.5 * dth0;
            if (st->sync_state != ECU_SYNC_NONE) {
                st->tooth_idx++;
            }
        } else {
            st->flags |= SIM_WARN_SYNC_LOSS;
            st->sync_loss_count++;
            st->sync_state = ECU_SYNC_NONE;
            st->in_plus_one_half = 0;
        }
    } else if (cfg->n_extra > 0 && r >= 0.38 && r <= 0.64) {
        /* First half of configured +1 extra tooth (C17) */
        st->in_plus_one_half = 1;
        dt_norm_new = 2.0 * dt_cur;
        dth_span    = 0.5 * dth0;
        if (st->sync_state != ECU_SYNC_NONE) {
            st->tooth_idx++;
        }
    } else if (r >= r_lo && r <= r_hi) {
        /* Missing-tooth gap detected (C17) */
        int expected_ok = (st->sync_state == ECU_SYNC_NONE) ||
                          (st->tooth_idx + 1 == n_phys_total);
        dt_norm_new = dt_cur / (double)(cfg->n_missing + 1);
        dth_span    = (double)(cfg->n_missing + 1) * dth0;

        if (!expected_ok) {
            st->flags |= SIM_WARN_SYNC_LOSS;
            st->sync_loss_count++;
            st->sync_state = ECU_SYNC_NONE;
        }

        if (st->sync_state == ECU_SYNC_NONE) {
            if (st->cam_seen_this_rev) {
                st->sync_state = ECU_SYNC_FULL_720;
                st->rev_half   = 1;
            } else {
                st->sync_state = ECU_SYNC_CRANK;
                st->rev_half   = 0;
            }
        } else {
            st->rev_half ^= 1;
            if (st->cam_seen_this_rev) {
                st->sync_state = ECU_SYNC_FULL_720;
                st->rev_half   = 1;
            }
        }
        st->cam_seen_this_rev = 0;
        st->tooth_idx = 0;
        st->gap_count++;
    } else if (r >= 0.65 && r <= 1.45) {
        /* Regular single-slot tooth */
        dt_norm_new = dt_cur;
        dth_span    = dth0;
        if (st->sync_state != ECU_SYNC_NONE) {
            st->tooth_idx++;
            if (st->tooth_idx >= n_phys_total) {
                /* Missed expected gap */
                st->flags |= SIM_WARN_SYNC_LOSS;
                st->sync_loss_count++;
                st->sync_state = ECU_SYNC_NONE;
                st->tooth_idx  = 0;
            }
        }
    } else {
        /* Unexpected short noise pulse or dropped tooth */
        st->flags |= SIM_WARN_SYNC_LOSS;
        st->sync_loss_count++;
        st->sync_state = ECU_SYNC_NONE;
        st->in_plus_one_half = 0;
        if (r >= 1.75) {
            /* Dropped tooth: normalize span by rounded slot count */
            double slots = floor(r + 0.5);
            if (slots < 2.0) slots = 2.0;
            dt_norm_new = dt_cur / slots;
            dth_span    = slots * dth0;
        } else if (r > 1.45) {
            /* Deceleration transient: accept period directly */
            dt_norm_new = dt_cur;
            dth_span    = dth0;
        } else {
            /* Spurious extra pulse: reject without corrupting t_last_tooth or dt_last_norm */
            return;
        }
    }

    /* Acceleration-compensated tooth-edge RPM reconstruction (§7.1.2) */
    omega_mid = dth_span / dt_cur;
    t_mid     = t_event - 0.5 * dt_cur;
    if (st->has_omega_prev && (t_mid > st->t_mid_prev + 1.0e-12)) {
        double alpha_hat = (omega_mid - st->omega_interval_prev) / (t_mid - st->t_mid_prev);
        st->omega_meas = core_max(0.0, omega_mid + 0.5 * dt_cur * alpha_hat);
    } else {
        st->omega_meas = omega_mid;
    }

    st->omega_interval_prev = omega_mid;
    st->t_mid_prev          = t_mid;
    st->has_omega_prev      = 1;
    st->dt_last_norm        = dt_norm_new;
    st->t_last_tooth        = t_event;
}

int core_ecu_trigger_step(const TriggerConfig *cfg, TriggerState *st,
                          double theta_prev, double theta_cur,
                          double t_prev, double dt)
{
    double dth_step = theta_cur - theta_prev;
    double dth0;
    int n_phys_base;
    long long rev_lo, rev_hi, rev;
    long long cyc_lo, cyc_hi, cyc;
    int emitted = 0;

    if (dth_step <= 0.0 || dt <= 0.0) {
        if (!st->has_prev_tooth) {
            st->omega_meas = 0.0;
        }
        return 0;
    }

    dth0 = CORE_TWO_PI / (double)cfg->n_teeth;
    n_phys_base = cfg->n_teeth - cfg->n_missing;

    /* Collect and process events in exact chronological order across (theta_prev, theta_cur] */
    /* Cam pulses occur once per 4*pi at cyc * 4*pi + cam_pulse_cyc_rad */
    cyc_lo = (long long)floor((theta_prev - cfg->cam_pulse_cyc_rad) / CORE_FOUR_PI);
    cyc_hi = (long long)floor((theta_cur  - cfg->cam_pulse_cyc_rad) / CORE_FOUR_PI) + 1;

    rev_lo = (long long)floor((theta_prev - cfg->tooth0_offset_rad) / CORE_TWO_PI) - 1;
    rev_hi = (long long)floor((theta_cur  - cfg->tooth0_offset_rad) / CORE_TWO_PI) + 1;

    /* Because dt is small (<= 1-2 ms), step through crank slots and interleave cam pulses */
    for (rev = rev_lo; rev <= rev_hi; ++rev) {
        int s;
        for (s = 0; s < n_phys_base; ++s) {
            double th_tooth = (double)rev * CORE_TWO_PI + cfg->tooth0_offset_rad + (double)s * dth0;

            /* Check if a cam pulse occurred right before this tooth */
            for (cyc = cyc_lo; cyc <= cyc_hi; ++cyc) {
                double th_cam = (double)cyc * CORE_FOUR_PI + cfg->cam_pulse_cyc_rad;
                if (th_cam > theta_prev && th_cam <= theta_cur &&
                    th_cam <= th_tooth && th_cam > th_tooth - dth0) {
                    core_ecu_trigger_on_cam(st);
                }
            }

            if (th_tooth > theta_prev && th_tooth <= theta_cur) {
                double frac = (th_tooth - theta_prev) / dth_step;
                double t_ev = t_prev + frac * dt;
                st->theta_last_tooth = th_tooth;
                core_ecu_trigger_on_tooth(cfg, st, t_ev);
                emitted++;
            }

            /* Check configured +1 extra tooth immediately after floor(extra_slot_pos) */
            if (cfg->n_extra > 0 && s == (int)floor(cfg->extra_slot_pos)) {
                double th_ex = (double)rev * CORE_TWO_PI + cfg->tooth0_offset_rad +
                               cfg->extra_slot_pos * dth0;
                if (th_ex > theta_prev && th_ex <= theta_cur) {
                    double frac = (th_ex - theta_prev) / dth_step;
                    double t_ev = t_prev + frac * dt;
                    st->theta_last_tooth = th_ex;
                    core_ecu_trigger_on_tooth(cfg, st, t_ev);
                    emitted++;
                }
            }
        }
        /* Check cam pulse falling inside the missing-tooth gap region */
        {
            double th_gap_lo = (double)rev * CORE_TWO_PI + cfg->tooth0_offset_rad +
                               (double)(n_phys_base - 1) * dth0;
            double th_gap_hi = (double)(rev + 1) * CORE_TWO_PI + cfg->tooth0_offset_rad;
            for (cyc = cyc_lo; cyc <= cyc_hi; ++cyc) {
                double th_cam = (double)cyc * CORE_FOUR_PI + cfg->cam_pulse_cyc_rad;
                if (th_cam > theta_prev && th_cam <= theta_cur &&
                    th_cam > th_gap_lo && th_cam < th_gap_hi) {
                    core_ecu_trigger_on_cam(st);
                }
            }
        }
    }
    return emitted;
}

/* ============================================================================
 * Aquino X-Tau Wall-Wetting & CRDI Diesel Fueling (§7.2.2 - §7.2.3)
 * ============================================================================ */

double core_ecu_aquino_step(double *m_film, double mdot_inj,
                            double X, double tau_ww, double dt)
{
    double e, m0, m1;
    if (dt <= 0.0) {
        return 0.0;
    }
    m0 = *m_film;
    if (tau_ww <= 1.0e-12) {
        *m_film = 0.0;
        return mdot_inj * dt + m0;
    }
    e = exp(-dt / tau_ww);
    m1 = m0 * e + X * mdot_inj * tau_ww * (1.0 - e);
    *m_film = m1;
    /* Exact fuel mass conservation: m_cyl + (m1 - m0) == mdot_inj * dt */
    return mdot_inj * dt - (m1 - m0);
}

double core_ecu_aquino_compensate(double mdot_des, double m_film_obs,
                                  double X, double tau_ww)
{
    double denom = 1.0 - X;
    double evap = (tau_ww > 1.0e-12) ? (m_film_obs / tau_ww) : 0.0;
    if (denom <= 1.0e-6) {
        return 0.0;
    }
    return core_max(0.0, (mdot_des - evap) / denom);
}

static double interp_1d_clamped(const double *xs, const double *ys, int n, double x)
{
    int i;
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    for (i = 0; i < n - 1; ++i) {
        if (x <= xs[i + 1]) {
            double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
            return ys[i] + t * (ys[i + 1] - ys[i]);
        }
    }
    return ys[n - 1];
}

double core_ecu_deadtime_vbatt(double v_batt)
{
    /* [ASSUMED: generic test calibration, s vs V] */
    static const double vb[5] = { 8.0, 10.0, 12.0, 14.0, 16.0 };
    static const double td[5] = { 1.60e-3, 1.15e-3, 0.85e-3, 0.65e-3, 0.55e-3 };
    return interp_1d_clamped(vb, td, 5, v_batt);
}

double core_ecu_dwell_vbatt(double v_batt, EcuFuelMode mode)
{
    /* Strictly 0.0 s in all CI diesel modes (§7.2.3, Phase 4A) */
    static const double vb[5] = { 8.0, 10.0, 12.0, 14.0, 15.0 };
    static const double dw[5] = { 5.20e-3, 4.10e-3, 3.30e-3, 2.75e-3, 2.50e-3 };
    if (core_ecu_is_ci_mode(mode)) {
        return 0.0;
    }
    return interp_1d_clamped(vb, dw, 5, v_batt);
}

void core_ecu_crdi_fuel(const CrdiParams *crdi,
                        double m_f_req, double m_air_est, double rpm,
                        double p_rail, double p_cyl, double v_batt,
                        double afr_st_diesel,
                        double *m_f_cmd_out, double *t_inj_out,
                        uint32_t *flags_io)
{
    double m_f_smoke = (m_air_est * crdi->phi_smoke) / afr_st_diesel;
    double m_f_cmd = 0.0;
    double t_inj = 0.0;

    if (rpm >= crdi->redline_rpm) {
        m_f_cmd = 0.0;
        if (flags_io) *flags_io |= (SIM_WARN_REV_LIMIT | SIM_WARN_FUEL_CUT);
    } else if (m_f_req > m_f_smoke) {
        m_f_cmd = core_max(0.0, m_f_smoke);
        if (flags_io) *flags_io |= SIM_WARN_SMOKE_LIMIT;
    } else {
        m_f_cmd = core_max(0.0, m_f_req);
    }

    if (m_f_cmd > 0.0) {
        double dp = core_max(p_rail - p_cyl, 0.0);
        double mdot_flow = crdi->Cd_inj * crdi->A_inj * sqrt(2.0 * crdi->rho_fuel * dp);
        if (mdot_flow > 1.0e-18) {
            t_inj = core_ecu_deadtime_vbatt(v_batt) + m_f_cmd / mdot_flow;
        }
    }

    if (m_f_cmd_out) *m_f_cmd_out = m_f_cmd;
    if (t_inj_out)   *t_inj_out   = t_inj;
}

double core_ecu_rail_pressure_step(double p_rail, double p_rail_tgt,
                                   double tau_rail, double dt)
{
    if (dt <= 0.0 || tau_rail <= 1.0e-12) {
        return p_rail_tgt;
    }
    return p_rail + (p_rail_tgt - p_rail) * (1.0 - exp(-dt / tau_rail));
}

/* ============================================================================
 * Universal Fuel System Defaults & Mechanical / Unit-Injector Models (Phase 4A)
 * ============================================================================ */

int core_ecu_get_fuel_sys_defaults(EcuFuelMode mode, FuelSysParams *out)
{
    const double d2r = CORE_PI / 180.0;
    if (!out) {
        return (int)SIM_ERR_CONFIG;
    }
    memset(out, 0, sizeof(*out));
    out->mode     = mode;
    out->p_ref_pa = 1000.0e5; /* [ASSUMED: 100 MPa reference pressure for Wiebe scaling] */

    switch (mode) {
    case ECU_MODE_SI_PFI:
        out->is_ci            = 0;
        out->use_wall_wetting = 1;
        out->has_pilot        = 0;
        out->p_inj_min_pa     = 3.5e5;   /* [ASSUMED: 3.5 bar port fuel rail] */
        out->p_inj_max_pa     = 3.5e5;
        out->k_p_omega2       = 0.0;
        out->Cd_inj           = 0.72;
        out->A_inj            = 1.9e-7;
        out->rho_fuel         = 740.0;   /* [VERIFIED: gasoline liquid density] */
        out->afr_st           = 15.13;   /* [VERIFIED: §5.2.2 iC8H18] */
        out->q_lhv_j_kg       = 44.4e6;  /* [VERIFIED: §5.2.2 iC8H18] */
        out->phi_smoke        = 1.25;    /* [ASSUMED: §5.4.5 SI rich limit] */
        out->redline_rpm      = 6800.0;
        out->tau_rail_s       = 0.015;
        out->dtheta_base_rad  = 48.0 * d2r; /* [ASSUMED: MPI burn duration] */
        out->dtheta_pre_rad   = 48.0 * d2r;
        out->m_pre            = 2.0;     /* [VERIFIED: standard SI Wiebe m=2.0] */
        out->m_diff           = 2.0;
        out->pilot_tau_factor = 1.0;
        out->evap_hfg_j_kg    = 0.0;     /* Port vaporization outside cylinder */
        return 0;

    case ECU_MODE_SI_GDI:
        out->is_ci            = 0;
        out->use_wall_wetting = 0;       /* Direct injection: no port film */
        out->has_pilot        = 0;
        out->p_inj_min_pa     = 50.0e5;  /* [ASSUMED: GDI rail 50-200 bar] */
        out->p_inj_max_pa     = 200.0e5;
        out->k_p_omega2       = 0.0;
        out->Cd_inj           = 0.74;
        out->A_inj            = 2.2e-7;
        out->rho_fuel         = 740.0;   /* [VERIFIED: gasoline liquid density] */
        out->afr_st           = 15.13;   /* [VERIFIED: §5.2.2 iC8H18] */
        out->q_lhv_j_kg       = 44.4e6;  /* [VERIFIED: §5.2.2 iC8H18] */
        out->phi_smoke        = 1.25;
        out->redline_rpm      = 6800.0;
        out->tau_rail_s       = 0.015;
        out->dtheta_base_rad  = 40.0 * d2r; /* [ASSUMED: faster GDI burn] */
        out->dtheta_pre_rad   = 40.0 * d2r;
        out->m_pre            = 2.2;
        out->m_diff           = 2.2;
        out->pilot_tau_factor = 1.0;
        out->evap_hfg_j_kg    = 360.0e3; /* [VERIFIED: gasoline latent heat ~360 kJ/kg] */
        return 0;

    case ECU_MODE_CRDI_DIESEL:
        out->is_ci            = 1;
        out->use_wall_wetting = 0;
        out->has_pilot        = 1;
        out->p_inj_min_pa     = 300.0e5;  /* [ASSUMED: CRDI rail 300-2200 bar] */
        out->p_inj_max_pa     = 2200.0e5;
        out->k_p_omega2       = 0.0;
        out->Cd_inj           = 0.72;
        out->A_inj            = 2.2e-7;
        out->rho_fuel         = 835.0;    /* [VERIFIED: diesel density] */
        out->afr_st           = 15.17;    /* [VERIFIED: §5.2.2 nC7H16] */
        out->q_lhv_j_kg       = 44.6e6;   /* [VERIFIED: §5.2.2 nC7H16] */
        out->phi_smoke        = 0.85;
        out->redline_rpm      = 4800.0;
        out->tau_rail_s       = 0.015;
        out->dtheta_base_rad  = 34.0 * d2r;
        out->dtheta_pre_rad   = 8.0 * d2r;
        out->m_pre            = 3.0;
        out->m_diff           = 0.90;
        out->pilot_weight     = 0.08;
        out->pilot_tau_factor = 0.45;
        out->pilot_dtheta_rad = 6.0 * d2r;
        out->pilot_lead_rad   = 10.0 * d2r;
        out->evap_hfg_j_kg    = 0.0;
        return 0;

    case ECU_MODE_CI_VE_ROTARY:
        out->is_ci            = 1;
        out->use_wall_wetting = 0;
        out->has_pilot        = 0;
        out->p_inj_min_pa     = 150.0e5;  /* [ASSUMED: Bosch VE NOP 150 bar] */
        out->p_inj_max_pa     = 700.0e5;  /* [ASSUMED: Bosch VE peak 700 bar] */
        out->k_p_omega2       = 250.0;    /* Pa*s^2/rad^2 -> 700 bar @ ~470 rad/s */
        out->Cd_inj           = 0.68;
        out->A_inj            = 2.6e-7;
        out->rho_fuel         = 835.0;
        out->afr_st           = 15.17;
        out->q_lhv_j_kg       = 44.6e6;
        out->phi_smoke        = 0.78;
        out->redline_rpm      = 4600.0;
        out->tau_rail_s       = 0.0;
        out->dtheta_base_rad  = 44.0 * d2r;
        out->dtheta_pre_rad   = 9.0 * d2r;
        out->m_pre            = 3.2;
        out->m_diff           = 0.65;
        out->pilot_tau_factor = 1.0;
        out->evap_hfg_j_kg    = 0.0;
        return 0;

    case ECU_MODE_CI_INLINE_PUMP:
        out->is_ci            = 1;
        out->use_wall_wetting = 0;
        out->has_pilot        = 0;
        out->p_inj_min_pa     = 180.0e5;  /* [ASSUMED: Bosch Inline NOP 180 bar] */
        out->p_inj_max_pa     = 1100.0e5; /* [ASSUMED: Inline pump peak 1100 bar] */
        out->k_p_omega2       = 525.0;    /* Pa*s^2/rad^2 -> 1100 bar @ ~418 rad/s */
        out->Cd_inj           = 0.70;
        out->A_inj            = 2.6e-7;
        out->rho_fuel         = 835.0;
        out->afr_st           = 15.17;
        out->q_lhv_j_kg       = 44.6e6;
        out->phi_smoke        = 0.78;
        out->redline_rpm      = 4200.0;
        out->tau_rail_s       = 0.0;
        out->dtheta_base_rad  = 42.0 * d2r;
        out->dtheta_pre_rad   = 10.0 * d2r;
        out->m_pre            = 3.0;
        out->m_diff           = 0.70;
        out->pilot_tau_factor = 1.0;
        out->evap_hfg_j_kg    = 0.0;
        return 0;

    case ECU_MODE_CI_PDE_EUI:
        out->is_ci            = 1;
        out->use_wall_wetting = 0;
        out->has_pilot        = 0;
        out->p_inj_min_pa     = 300.0e5;  /* [ASSUMED: PDE/EUI NOP 300 bar] */
        out->p_inj_max_pa     = 2050.0e5; /* [ASSUMED: PDE/EUI peak 2050 bar] */
        out->k_p_omega2       = 780.0;    /* Pa*s^2/rad^2 -> ~2050 bar @ 470 rad/s */
        out->Cd_inj           = 0.74;
        out->A_inj            = 2.4e-7;
        out->rho_fuel         = 835.0;
        out->afr_st           = 15.17;
        out->q_lhv_j_kg       = 44.6e6;
        out->phi_smoke        = 0.82;
        out->redline_rpm      = 4800.0;
        out->tau_rail_s       = 0.0;
        out->dtheta_base_rad  = 38.0 * d2r;
        out->dtheta_pre_rad   = 8.0 * d2r;
        out->m_pre            = 2.8;
        out->m_diff           = 0.85;
        out->pilot_tau_factor = 1.0;
        out->evap_hfg_j_kg    = 0.0;
        return 0;

    default:
        return (int)SIM_ERR_CONFIG;
    }
}

static void ci_apply_smoke_and_pulse(const FuelSysParams *fs,
                                     double m_f_req, double m_air_est,
                                     double rpm, double p_inj, double p_cyl,
                                     double deadtime_s,
                                     double *m_f_cmd_out, double *t_inj_out,
                                     uint32_t *flags_io)
{
    double m_f_smoke = (m_air_est * fs->phi_smoke) / core_max(fs->afr_st, 1.0);
    double m_f_cmd = 0.0;
    double t_inj = 0.0;

    if (rpm >= fs->redline_rpm) {
        m_f_cmd = 0.0;
        if (flags_io) *flags_io |= (SIM_WARN_REV_LIMIT | SIM_WARN_FUEL_CUT);
    } else if (m_f_req > m_f_smoke) {
        m_f_cmd = core_max(0.0, m_f_smoke);
        if (flags_io) *flags_io |= SIM_WARN_SMOKE_LIMIT;
    } else {
        m_f_cmd = core_max(0.0, m_f_req);
    }

    if (m_f_cmd > 0.0) {
        double dp = core_max(p_inj - p_cyl, 0.0);
        double mdot_flow = fs->Cd_inj * fs->A_inj * sqrt(2.0 * fs->rho_fuel * dp);
        if (mdot_flow > 1.0e-18) {
            t_inj = deadtime_s + m_f_cmd / mdot_flow;
        }
    }

    if (m_f_cmd_out) *m_f_cmd_out = m_f_cmd;
    if (t_inj_out)   *t_inj_out   = t_inj;
}

void core_ecu_mech_diesel_fuel(const FuelSysParams *fs,
                               double app_pedal, double idle_rpm,
                               double rpm, double omega,
                               double p_map, double m_air_est, double p_cyl,
                               double *p_inj_out, double *m_f_cmd_out,
                               double *t_inj_out, double *soi_rad_out,
                               uint32_t *flags_io)
{
    double w_pos = core_max(omega, 0.0);
    double p_inj = core_clamp(fs->p_inj_min_pa + fs->k_p_omega2 * w_pos * w_pos,
                              fs->p_inj_min_pa, fs->p_inj_max_pa);
    double pedal = core_clamp(app_pedal, 0.0, 1.0);
    double m_f_req = 0.0;
    double soi_rad = 0.0;

    if (fs->mode == ECU_MODE_CI_VE_ROTARY) {
        /* Mechanical all-speed governor droop + LDA aneroid boost fuel limiter */
        double rpm_set  = idle_rpm + pedal * core_max(fs->redline_rpm - 200.0 - idle_rpm, 100.0);
        double gov_frac = core_clamp(0.18 + (rpm_set - rpm) / 380.0, 0.0, 1.0);
        double lda_frac = core_clamp((p_map - 1.0e5) / 1.2e5, 0.0, 1.0);
        double m_f_na   = 2.8e-5; /* [ASSUMED: off-boost rack stop 28 mg/cyc] */
        double m_f_full = 6.2e-5; /* [ASSUMED: full-boost rack stop 62 mg/cyc] */
        double m_f_lda  = m_f_na + (m_f_full - m_f_na) * lda_frac;
        m_f_req = core_min(gov_frac * m_f_full, m_f_lda);
        soi_rad = -(6.0 + 10.0 * core_clamp(rpm / 4500.0, 0.0, 1.0)) * (CORE_PI / 180.0);
    } else {
        /* ECU_MODE_CI_INLINE_PUMP: mechanical flyweight min-max governor + rack limiter */
        double rack_idle = core_clamp(0.18 + (idle_rpm - rpm) / 350.0, 0.0, 1.0);
        double gov_hi    = core_clamp((fs->redline_rpm - rpm) / 300.0, 0.0, 1.0);
        double rack      = core_max(rack_idle, pedal) * gov_hi;
        double m_f_rack_max = 6.8e-5; /* [ASSUMED: inline pump full rack stop 68 mg/cyc] */
        m_f_req = rack * m_f_rack_max;
        soi_rad = -(8.0 + 8.0 * core_clamp(rpm / 4000.0, 0.0, 1.0)) * (CORE_PI / 180.0);
    }

    /* Mechanical spring nozzle pop-open delay ~0.4 ms [ASSUMED] */
    ci_apply_smoke_and_pulse(fs, m_f_req, m_air_est, rpm, p_inj, p_cyl, 0.0004,
                             m_f_cmd_out, t_inj_out, flags_io);
    if (p_inj_out)   *p_inj_out   = p_inj;
    if (soi_rad_out) *soi_rad_out = soi_rad;
}

void core_ecu_pde_eui_fuel(const FuelSysParams *fs,
                           double m_f_req, double app_pedal,
                           double rpm, double omega,
                           double m_air_est, double p_cyl, double v_batt,
                           double *p_inj_out, double *m_f_cmd_out,
                           double *t_inj_out, double *soi_rad_out,
                           uint32_t *flags_io)
{
    double w_pos = core_max(omega, 0.0);
    double load_scale = 0.65 + 0.35 * core_clamp(app_pedal, 0.0, 1.0);
    double p_inj = core_clamp(fs->p_inj_min_pa + fs->k_p_omega2 * w_pos * w_pos * load_scale,
                              fs->p_inj_min_pa, fs->p_inj_max_pa);
    double soi_rad = -(6.0 + 12.0 * core_clamp(rpm / 4500.0, 0.0, 1.0)) * (CORE_PI / 180.0);

    ci_apply_smoke_and_pulse(fs, m_f_req, m_air_est, rpm, p_inj, p_cyl,
                             core_ecu_deadtime_vbatt(v_batt),
                             m_f_cmd_out, t_inj_out, flags_io);
    if (p_inj_out)   *p_inj_out   = p_inj;
    if (soi_rad_out) *soi_rad_out = soi_rad;
}

/* ============================================================================
 * Sensor Transfer Functions, NTC, Dual-TPS & Knock Gate (§7.3)
 * ============================================================================ */

void core_ecu_sensor_init(SensorChannel *s, double tau_s,
                          double x_min, double x_max, double x_safe,
                          double v_rail, double v_op_lo, double v_op_hi,
                          double v_fault_lo, double v_fault_hi, double noise_std)
{
    memset(s, 0, sizeof(*s));
    s->tau_s      = tau_s;
    s->x_min      = x_min;
    s->x_max      = x_max;
    s->x_safe     = x_safe;
    s->v_rail     = v_rail;
    s->v_op_lo    = v_op_lo;
    s->v_op_hi    = v_op_hi;
    s->v_fault_lo = v_fault_lo;
    s->v_fault_hi = v_fault_hi;
    s->noise_std  = noise_std;
    s->y_filt     = x_safe;
    s->y_meas     = x_safe;
    s->initialized = 0;
    s->fault       = 0;
}

double core_ecu_sensor_step_voltage(SensorChannel *s, double v_forced, uint32_t *flags_io)
{
    s->v_raw = core_clamp(v_forced, 0.0, s->v_rail);
    if (s->v_raw < s->v_fault_lo || s->v_raw > s->v_fault_hi) {
        s->fault = 1;
        s->y_meas = s->x_safe;
        if (flags_io) *flags_io |= SIM_WARN_SENSOR_FAULT;
    } else {
        double frac = (s->v_raw - s->v_op_lo) / (s->v_op_hi - s->v_op_lo);
        s->fault = 0;
        s->y_meas = core_clamp(s->x_min + frac * (s->x_max - s->x_min), s->x_min, s->x_max);
    }
    return s->y_meas;
}

double core_ecu_sensor_step(SensorChannel *s, double x_true, double dt,
                            uint64_t *prng_state, uint32_t *flags_io)
{
    double x_noisy, frac, v;
    if (!s->initialized) {
        s->y_filt = x_true;
        s->initialized = 1;
    } else if (dt > 0.0 && s->tau_s > 1.0e-12) {
        s->y_filt += (1.0 - exp(-dt / s->tau_s)) * (x_true - s->y_filt);
    } else {
        s->y_filt = x_true;
    }

    x_noisy = s->y_filt;
    if (s->noise_std > 0.0) {
        x_noisy += s->noise_std * core_ecu_rand_normal(prng_state);
    }

    frac = (x_noisy - s->x_min) / (s->x_max - s->x_min);
    v = s->v_op_lo + frac * (s->v_op_hi - s->v_op_lo);
    return core_ecu_sensor_step_voltage(s, v, flags_io);
}

double core_ecu_ntc_step(SensorChannel *s, double T_true, double dt,
                         uint64_t *prng_state, uint32_t *flags_io)
{
    /* 5V NTC pull-up divider: R0=2500 ohm @ 298.15 K, beta=3435 K, R_pull=2490 ohm */
    const double R0 = 2500.0, T0 = 298.15, beta = 3435.0, R_pull = 2490.0;
    double T_noisy, R_ntc, v;

    if (!s->initialized) {
        s->y_filt = T_true;
        s->initialized = 1;
    } else if (dt > 0.0 && s->tau_s > 1.0e-12) {
        s->y_filt += (1.0 - exp(-dt / s->tau_s)) * (T_true - s->y_filt);
    } else {
        s->y_filt = T_true;
    }

    T_noisy = core_max(s->y_filt, CORE_T_MIN);
    if (s->noise_std > 0.0) {
        T_noisy = core_max(T_noisy + s->noise_std * core_ecu_rand_normal(prng_state), CORE_T_MIN);
    }

    R_ntc = R0 * exp(beta * (1.0 / T_noisy - 1.0 / T0));
    v = s->v_rail * (R_ntc / (R_ntc + R_pull));
    s->v_raw = core_clamp(v, 0.0, s->v_rail);

    if (s->v_raw < s->v_fault_lo || s->v_raw > s->v_fault_hi) {
        s->fault = 1;
        s->y_meas = s->x_safe;
        if (flags_io) *flags_io |= SIM_WARN_SENSOR_FAULT;
    } else {
        double R_meas = R_pull * s->v_raw / (s->v_rail - s->v_raw);
        double inv_T  = (1.0 / T0) + (1.0 / beta) * log(R_meas / R0);
        s->fault = 0;
        s->y_meas = core_clamp(1.0 / inv_T, s->x_min, s->x_max);
    }
    return s->y_meas;
}

double core_ecu_dual_tps_check_voltages(DualTpsSensor *tps, double v1, double v2,
                                        uint32_t *flags_io)
{
    double y1 = core_ecu_sensor_step_voltage(&tps->track1, v1, flags_io);
    double y2 = core_ecu_sensor_step_voltage(&tps->track2, v2, flags_io);
    (void)y2;

    if (tps->track1.fault || tps->track2.fault || fabs((tps->track1.v_raw + tps->track2.v_raw) - 5.0) > 0.25) {
        tps->fault = 1;
        tps->y_meas = tps->track1.x_safe;
        if (flags_io) *flags_io |= (SIM_WARN_SENSOR_FAULT | SIM_WARN_ETC_FAULT);
    } else {
        tps->fault = 0;
        tps->y_meas = y1;
    }
    return tps->y_meas;
}

double core_ecu_dual_tps_step(DualTpsSensor *tps, double tps_true, double dt,
                              uint64_t *prng_state, uint32_t *flags_io)
{
    double y1 = core_ecu_sensor_step(&tps->track1, tps_true, dt, prng_state, flags_io);
    double y2 = core_ecu_sensor_step(&tps->track2, tps_true, dt, prng_state, flags_io);
    (void)y2;
    if (tps->track1.fault || tps->track2.fault ||
        fabs((tps->track1.v_raw + tps->track2.v_raw) - 5.0) > 0.25) {
        tps->fault = 1;
        tps->y_meas = tps->track1.x_safe;
        if (flags_io) *flags_io |= (SIM_WARN_SENSOR_FAULT | SIM_WARN_ETC_FAULT);
    } else {
        tps->fault = 0;
        tps->y_meas = y1;
    }
    return tps->y_meas;
}

double core_ecu_knock_gate(double theta_cyc_rad, double raw_energy)
{
    double deg = fmod(theta_cyc_rad * (180.0 / CORE_PI), 720.0);
    if (deg < 0.0) deg += 720.0;
    if (deg >= 10.0 && deg <= 60.0) {
        return core_max(0.0, raw_energy);
    }
    return 0.0;
}

/* ============================================================================
 * Anti-Windup Filtered-Derivative PID (§7.4.2, C20)
 * ============================================================================ */

void core_ecu_pid_init(PidController *pid,
                       double kp, double ki, double kd, double tau_d,
                       double u_min, double u_max, double i_min, double i_max,
                       double kaw)
{
    memset(pid, 0, sizeof(*pid));
    pid->kp = kp; pid->ki = ki; pid->kd = kd; pid->tau_d = tau_d;
    pid->u_min = u_min; pid->u_max = u_max;
    pid->i_min = i_min; pid->i_max = i_max;
    pid->kaw = kaw;
}

void core_ecu_pid_reset(PidController *pid)
{
    pid->integral = 0.0;
    pid->y_prev = 0.0;
    pid->d_filt = 0.0;
    pid->last_u = 0.0;
    pid->initialized = 0;
}

double core_ecu_pid_step(PidController *pid, double setpoint, double meas,
                         double u_ff, double dt)
{
    double err = setpoint - meas;
    double u_unsat, u_sat;
    int sat_hi, sat_lo;

    if (!pid->initialized || dt <= 0.0) {
        pid->y_prev = meas;
        pid->d_filt = 0.0;
        pid->initialized = 1;
    } else {
        double y_dot = (meas - pid->y_prev) / dt;
        double d_raw = -pid->kd * y_dot;
        if (pid->tau_d > 1.0e-12) {
            double alpha = 1.0 - exp(-dt / pid->tau_d);
            pid->d_filt += alpha * (d_raw - pid->d_filt);
        } else {
            pid->d_filt = d_raw;
        }
        pid->y_prev = meas;
    }

    u_unsat = u_ff + pid->kp * err + pid->integral + pid->d_filt;
    u_sat   = core_clamp(u_unsat, pid->u_min, pid->u_max);

    /* Conditional integration freeze + dt-scaled back-calculation (C20) */
    sat_hi = (u_unsat > pid->u_max) && (err > 0.0);
    sat_lo = (u_unsat < pid->u_min) && (err < 0.0);
    if (!sat_hi && !sat_lo && dt > 0.0) {
        double di = (pid->ki * err + pid->kaw * (u_sat - u_unsat)) * dt;
        pid->integral = core_clamp(pid->integral + di, pid->i_min, pid->i_max);
    }

    pid->last_u = u_sat;
    return u_sat;
}

/* ============================================================================
 * ECU Default Initialization, Safe-Boot Contract & UEGO Delay Ring
 * ============================================================================ */

void core_ecu_apply_safe_boot(EcuState *ecu)
{
    ecu->enabled = 0;
    ecu->inj_pulse_s = 0.0;
    ecu->ign_dwell_s = 0.0;
    ecu->etc_duty = 0.0;
    ecu->wg_duty = 0.0;
    ecu->A_wg_cmd = 0.0;
    ecu->spark_adv_rad = 0.0;
    ecu->m_fuel_cmd_per_cyl = 0.0;
    ecu->m_fuel_delivered_per_cyl = 0.0;
    memset(&ecu->fuel_cmd, 0, sizeof(ecu->fuel_cmd));
    ecu->flags |= SIM_WARN_SAFE_BOOT;
}

void core_ecu_uego_push(EcuState *ecu, double lambda_in, int delay_slots)
{
    int slots = delay_slots;
    int read_idx;
    if (slots < 1) slots = 1;
    if (slots >= ECU_DELAY_RING) slots = ECU_DELAY_RING - 1;
    ecu->uego_ring[ecu->uego_head] = lambda_in;
    read_idx = (ecu->uego_head - slots + ECU_DELAY_RING) % ECU_DELAY_RING;
    ecu->lambda_meas = ecu->uego_ring[read_idx];
    ecu->uego_head = (ecu->uego_head + 1) % ECU_DELAY_RING;
}

void core_ecu_init_default(EcuState *ecu, EcuFuelMode mode, uint64_t seed)
{
    int i, j;
    memset(ecu, 0, sizeof(*ecu));

    ecu->cfg.fuel_mode = mode;
    core_ecu_trigger_init_pattern(&ecu->cfg.trig_cfg, 0); /* 60-2 default */
    core_ecu_trigger_reset(&ecu->trig);

    /* Generic 16x16 VE and Spark tables [ASSUMED: generic test calibration] */
    for (i = 0; i < ECU_TBL_N; ++i) {
        double rpm = 500.0 + (6500.0 - 500.0) * (double)i / (double)(ECU_TBL_N - 1);
        double map = 20000.0 + (240000.0 - 20000.0) * (double)i / (double)(ECU_TBL_N - 1);
        ecu->cfg.ve_table.x_axis[i]    = rpm;
        ecu->cfg.ve_table.y_axis[i]    = map;
        ecu->cfg.spark_table.x_axis[i] = rpm;
        ecu->cfg.spark_table.y_axis[i] = map;
    }
    for (j = 0; j < ECU_TBL_N; ++j) {
        double map_bar = ecu->cfg.ve_table.y_axis[j] * 1.0e-5;
        for (i = 0; i < ECU_TBL_N; ++i) {
            double rpm = ecu->cfg.ve_table.x_axis[i];
            double ve = 0.72 + 0.22 * exp(-0.5 * ((rpm - 4200.0) / 2200.0) * ((rpm - 4200.0) / 2200.0))
                      + 0.04 * core_clamp((map_bar - 0.5) / 1.5, 0.0, 1.0);
            double adv_deg = core_clamp(12.0 + 0.0045 * rpm - 7.5 * core_max(0.0, map_bar - 0.8),
                                        5.0, 38.0);
            ecu->cfg.ve_table.values[j * ECU_TBL_N + i]    = core_clamp(ve, 0.45, 1.05);
            ecu->cfg.spark_table.values[j * ECU_TBL_N + i] = adv_deg * (CORE_PI / 180.0);
        }
    }

    if (core_ecu_get_fuel_sys_defaults(mode, &ecu->cfg.fuel_sys) != 0) {
        core_ecu_get_fuel_sys_defaults(ECU_MODE_SI_PFI, &ecu->cfg.fuel_sys);
    }

    ecu->cfg.mdot_inj_si     = 0.0045;
    ecu->cfg.X_wet           = 0.45;
    ecu->cfg.tau_wet         = 0.25;
    ecu->cfg.idle_rpm        = 850.0;
    ecu->cfg.redline_rpm     = ecu->cfg.fuel_sys.redline_rpm;
    ecu->cfg.redline_res_rpm = ecu->cfg.redline_rpm - 200.0;

    ecu->cfg.crdi.Cd_inj      = 0.72;
    ecu->cfg.crdi.A_inj       = 2.2e-7;
    ecu->cfg.crdi.rho_fuel    = 835.0;
    ecu->cfg.crdi.phi_smoke   = 0.85;
    ecu->cfg.crdi.redline_rpm = 4800.0;
    ecu->cfg.crdi.tau_rail    = 0.015;

    /* 9 Sensor channels (§7.3, noise_std = 0.0 default for bit-determinism) */
    core_ecu_sensor_init(&ecu->sensors.map_sens,    0.004,  10e3, 300e3, 101325.0, 5.0, 0.5, 4.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.maf_sens,    0.005,   0.0,  0.25,     0.01, 5.0, 0.5, 4.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.iat_sens,    0.200, 220.0, 420.0,   298.15, 5.0, 0.2, 4.8, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.clt_sens,    2.000, 230.0, 410.0,   360.00, 5.0, 0.2, 4.8, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.tps_sens.track1, 0.002, 0.0, 1.0, 0.07, 5.0, 0.5, 4.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.tps_sens.track2, 0.002, 0.0, 1.0, 0.07, 5.0, 4.5, 0.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.uego_sens,   0.060,  0.55,  1.80,     1.00, 5.0, 0.5, 4.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.p_rail_sens, 0.003,   0.0, 220e6,    40e6,  5.0, 0.5, 4.5, 0.2, 4.8, 0.0);
    core_ecu_sensor_init(&ecu->sensors.vbatt_sens,  0.010,   0.0,  20.0,    13.8,  3.3, 0.0, 3.3, 0.132, 3.168, 0.0);

    /* PID Controllers (§7.4.2) */
    core_ecu_pid_init(&ecu->etc_pid,    7.5,  14.0, 0.18, 0.004, -1.0, 1.0, -0.30, 0.30, 4.0);
    core_ecu_pid_init(&ecu->idle_pid,   0.0025, 0.0040, 0.00015, 0.02, -0.05, 0.35, -0.05, 0.25, 2.0);
    core_ecu_pid_init(&ecu->lambda_pid, 0.12, 0.45, 0.0, 0.02, 0.75, 1.25, -0.20, 0.20, 1.0);
    core_ecu_pid_init(&ecu->boost_pid,  1.8e-9, 5.5e-9, 0.08e-9, 0.02, 0.0, 1.5e-4, -0.4e-4, 1.5e-4, 4.0);

    ecu->prng_state = (seed != 0u) ? seed : 0x123456789ABCDEF0ULL;
    for (i = 0; i < ECU_DELAY_RING; ++i) {
        ecu->uego_ring[i] = 1.0;
    }
    ecu->p_rail = (mode == ECU_MODE_SI_PFI || mode == ECU_MODE_CRDI_DIESEL)
                ? 40.0e6
                : ecu->cfg.fuel_sys.p_inj_min_pa;
    ecu->tps_actual = 0.07;
    ecu->tps_target = 0.07;
    ecu->fuel_trim  = 1.0;
    ecu->lambda_meas = 1.0;

    core_ecu_apply_safe_boot(ecu);
}
