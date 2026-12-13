#include "core_valve_kin.h"

double core_valve_kin_float_omega(double dur,
                                  double L_max,
                                  double F_preload,
                                  double k_s,
                                  double m_vt)
{
    if (dur <= 0.0 || L_max <= 0.0 || m_vt <= 0.0 || F_preload < 0.0 || k_s < 0.0) {
        return 0.0;
    }
    return dur * sqrt((F_preload + k_s * L_max) / (24.0 * m_vt * L_max));
}

int core_valve_kin_init(ValvetrainParams *vt)
{
    if (!vt) {
        return (int)SIM_ERR_CONFIG;
    }
    if (vt->dur_in <= 0.0 || vt->dur_ex <= 0.0 ||
        vt->L_max_in <= 0.0 || vt->L_max_ex <= 0.0 ||
        vt->m_vt <= 0.0 || vt->F_preload < 0.0 || vt->k_s < 0.0) {
        return (int)SIM_ERR_CONFIG;
    }
    vt->omega_float_in = core_valve_kin_float_omega(
        vt->dur_in, vt->L_max_in, vt->F_preload, vt->k_s, vt->m_vt);
    vt->omega_float_ex = core_valve_kin_float_omega(
        vt->dur_ex, vt->L_max_ex, vt->F_preload, vt->k_s, vt->m_vt);
    return 0;
}

void core_valve_kin_eval_lift(double theta_cyc,
                              double theta_open,
                              double dur,
                              double L_max,
                              double *L_out,
                              double *dL_dth_out,
                              double *d2L_dth2_out)
{
    double dth, xi, w, u, u2;

    if (dur <= 0.0 || L_max <= 0.0) {
        if (L_out) *L_out = 0.0;
        if (dL_dth_out) *dL_dth_out = 0.0;
        if (d2L_dth2_out) *d2L_dth2_out = 0.0;
        return;
    }

    dth = fmod(theta_cyc - theta_open, CORE_FOUR_PI);
    if (dth < 0.0) {
        dth += CORE_FOUR_PI;
    }

    if (dth <= 0.0 || dth >= dur) {
        if (L_out) *L_out = 0.0;
        if (dL_dth_out) *dL_dth_out = 0.0;
        if (d2L_dth2_out) *d2L_dth2_out = 0.0;
        return;
    }

    xi = dth / dur;
    w  = xi - 0.5;
    /* Use 4*xi*(1-xi) rather than 1 - 4*w^2 to avoid cancellation near xi=0,1 */
    u  = 4.0 * xi * (1.0 - xi);
    u2 = u * u;

    if (L_out) {
        *L_out = L_max * u2 * u;
    }
    if (dL_dth_out) {
        *dL_dth_out = (L_max / dur) * (-24.0 * w * u2);
    }
    if (d2L_dth2_out) {
        *d2L_dth2_out = (L_max / (dur * dur)) * (-24.0 * u2 + 384.0 * w * w * u);
    }
}

double core_valve_kin_contact_force(const ValvetrainParams *vt,
                                    double lift,
                                    double d2L_dth2,
                                    double omega)
{
    return vt->F_preload + vt->k_s * lift + vt->m_vt * omega * omega * d2L_dth2;
}

double core_valve_kin_ptv_clearance(const ValvetrainParams *vt,
                                    double s_tdc,
                                    double s_piston,
                                    double lift)
{
    return vt->recess_clear + (s_tdc - s_piston) - lift * cos(vt->cant_angle);
}


/* ============================================================================
 * Phase 5A — Editable Camshaft, Lobe, Follower & Rocker Arm Implementation
 * ============================================================================ */
void core_valve_kin_cfg_default(ValvetrainEditableCfg *ec, ValvetrainArchType arch)
{
    if (!ec) return;
    ec->arch           = arch;
    ec->lsa_deg        = 110.0;
    ec->F_preload_N    = 280.0;
    ec->k_spring_Nm    = 45000.0;
    ec->recess_clear_m = 0.0025;
    ec->cant_angle_deg = 15.0;

    ec->in_lobe.r_base_m       = 0.016;
    ec->in_lobe.dur_crank_deg  = 240.0;
    ec->in_lobe.open_crank_deg = 350.0;
    ec->in_lobe.vvt_phase_deg  = 0.0;

    ec->ex_lobe.r_base_m       = 0.016;
    ec->ex_lobe.dur_crank_deg  = 240.0;
    ec->ex_lobe.open_crank_deg = 130.0;
    ec->ex_lobe.vvt_phase_deg  = 0.0;

    if (arch == VT_OHV_INBLOCK) {
        ec->follower               = FOLLOWER_ROLLER;
        ec->in_lobe.lobe_lift_m    = 0.0065;
        ec->ex_lobe.lobe_lift_m    = 0.0062;
        ec->in_rocker.ratio        = 1.60;
        ec->ex_rocker.ratio        = 1.60;
        ec->in_rocker.m_rocker_kg  = 0.045;
        ec->in_rocker.m_pushrod_kg = 0.065;
        ec->in_rocker.m_valve_kg   = 0.095;
        ec->ex_rocker              = ec->in_rocker;
    } else if (arch == VT_SOHC) {
        ec->follower               = FOLLOWER_ROLLER;
        ec->in_lobe.lobe_lift_m    = 0.0075;
        ec->ex_lobe.lobe_lift_m    = 0.0072;
        ec->in_rocker.ratio        = 1.35;
        ec->ex_rocker.ratio        = 1.35;
        ec->in_rocker.m_rocker_kg  = 0.035;
        ec->in_rocker.m_pushrod_kg = 0.0;
        ec->in_rocker.m_valve_kg   = 0.085;
        ec->ex_rocker              = ec->in_rocker;
    } else { /* VT_DOHC */
        ec->follower               = FOLLOWER_BUCKET;
        ec->in_lobe.lobe_lift_m    = 0.0102;
        ec->ex_lobe.lobe_lift_m    = 0.0098;
        ec->in_rocker.ratio        = 1.00;
        ec->ex_rocker.ratio        = 1.00;
        ec->in_rocker.m_rocker_kg  = 0.0;
        ec->in_rocker.m_pushrod_kg = 0.0;
        ec->in_rocker.m_valve_kg   = 0.075;
        ec->ex_rocker              = ec->in_rocker;
    }
}

int core_valve_kin_apply_cfg(ValvetrainParams *vt, const ValvetrainEditableCfg *ec)
{
    static const double DEG2RAD = 3.14159265358979323846 / 180.0;
    if (!vt || !ec) return SIM_ERR_CONFIG;
    if (ec->in_rocker.ratio <= 0.0 || ec->ex_rocker.ratio <= 0.0) return SIM_ERR_CONFIG;
    if (ec->in_lobe.r_base_m <= 0.0 || ec->ex_lobe.r_base_m <= 0.0) return SIM_ERR_CONFIG;

    double R_in = ec->in_rocker.ratio;
    double R_ex = ec->ex_rocker.ratio;

    vt->theta_ivo    = (ec->in_lobe.open_crank_deg - ec->in_lobe.vvt_phase_deg) * DEG2RAD;
    vt->dur_in       = ec->in_lobe.dur_crank_deg * DEG2RAD;
    vt->L_max_in     = ec->in_lobe.lobe_lift_m * R_in;

    vt->theta_evo    = (ec->ex_lobe.open_crank_deg - ec->ex_lobe.vvt_phase_deg) * DEG2RAD;
    vt->dur_ex       = ec->ex_lobe.dur_crank_deg * DEG2RAD;
    vt->L_max_ex     = ec->ex_lobe.lobe_lift_m * R_ex;

    vt->F_preload    = ec->F_preload_N;
    vt->k_s          = ec->k_spring_Nm;
    vt->recess_clear = ec->recess_clear_m;
    vt->cant_angle   = ec->cant_angle_deg * DEG2RAD;

    /* Equivalent reciprocating mass referred to valve axis:
     * m_eq = m_valve + m_rocker + m_pushrod / R^2 */
    double m_push_ref = (ec->arch == VT_OHV_INBLOCK)
        ? (ec->in_rocker.m_pushrod_kg / (R_in * R_in)) : 0.0;
    vt->m_vt = ec->in_rocker.m_valve_kg + ec->in_rocker.m_rocker_kg + m_push_ref;

    return core_valve_kin_init(vt);
}

double core_valve_kin_lobe_radius(const CamLobeSpec *lobe, double theta_crank_rad,
                                  double *dR_dth_out, double *d2R_dth2_out)
{
    static const double DEG2RAD = 3.14159265358979323846 / 180.0;
    double L = 0.0, dL = 0.0, d2L = 0.0;
    if (!lobe) return 0.0;

    double th_open = (lobe->open_crank_deg - lobe->vvt_phase_deg) * DEG2RAD;
    double dur     = lobe->dur_crank_deg * DEG2RAD;
    core_valve_kin_eval_lift(theta_crank_rad, th_open, dur, lobe->lobe_lift_m, &L, &dL, &d2L);

    if (dR_dth_out)   *dR_dth_out   = dL;
    if (d2R_dth2_out) *d2R_dth2_out = d2L;
    return lobe->r_base_m + L;
}

