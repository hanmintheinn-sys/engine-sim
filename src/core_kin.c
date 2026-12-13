#include "core_kin.h"
#include <string.h>

static double wrap_deg_360(double deg)
{
    double w = fmod(deg, 360.0);
    if (w < 0.0) {
        w += 360.0;
    }
    return w;
}

static double deg2rad_wrapped(double deg)
{
    return wrap_deg_360(deg) * (CORE_PI / 180.0);
}

static double wrap_cycle_rad(double ang, double period)
{
    double w = fmod(ang, period);
    if (w < 0.0) {
        w += period;
    }
    return w;
}

int core_kin_validate_config(CrankConfig *cfg)
{
    int k;
    double r, l, e, sum_rot_r2;

    if (!cfg) {
        return (int)SIM_ERR_CONFIG;
    }
    if (cfg->B <= 0.0 || cfg->S <= 0.0 || cfg->l <= 0.0 || cfg->cr <= 1.0) {
        return (int)SIM_ERR_CONFIG;
    }
    if (cfg->n_cyl < 1 || cfg->n_cyl > KIN_MAX_CYL ||
        cfg->n_pins < 1 || cfg->n_pins > KIN_MAX_PINS ||
        cfg->n_cw < 0 || cfg->n_cw > KIN_MAX_CW) {
        return (int)SIM_ERR_CONFIG;
    }
    if (cfg->n_strokes != 4 && cfg->n_strokes != 2) {
        return (int)SIM_ERR_CONFIG;
    }

    r = 0.5 * cfg->S;
    l = cfg->l;
    e = cfg->e_pin;
    if (l <= r + fabs(e)) {
        return (int)SIM_ERR_CONFIG;
    }

    cfg->r   = r;
    cfg->A_p = 0.25 * CORE_PI * cfg->B * cfg->B;

    cfg->theta_tdc = asin(e / (l + r));
    cfg->s_tdc     = sqrt((l + r) * (l + r) - e * e);
    cfg->theta_bdc = CORE_PI + asin(e / (l - r));
    cfg->s_bdc     = sqrt((l - r) * (l - r) - e * e);
    cfg->S_eff     = cfg->s_tdc - cfg->s_bdc;
    cfg->V_d       = cfg->A_p * cfg->S_eff;
    cfg->V_c       = cfg->V_d / (cfg->cr - 1.0);

    cfg->m_rot   = cfg->m_rod * (1.0 - cfg->rod_com);
    cfg->m_recip = cfg->m_piston + cfg->m_rod * cfg->rod_com;

    sum_rot_r2 = 0.0;
    for (k = 0; k < cfg->n_cyl; ++k) {
        double phase_chk, dist;
        if (cfg->pin_id[k] < 0 || cfg->pin_id[k] >= cfg->n_pins) {
            return (int)SIM_ERR_CONFIG;
        }
        phase_chk = fmod(cfg->fire_offset[k] + cfg->pin_phase[k] - cfg->bank_angle[k],
                         CORE_TWO_PI);
        if (phase_chk < 0.0) {
            phase_chk += CORE_TWO_PI;
        }
        dist = core_min(phase_chk, CORE_TWO_PI - phase_chk);
        if (dist > 1.0e-9) {
            return (int)SIM_ERR_CONFIG;
        }
        sum_rot_r2 += cfg->m_rot * r * r;
    }
    cfg->J_rot = cfg->J_crank + sum_rot_r2;

    if (cfg->J_rot <= 0.0) {
        return (int)SIM_ERR_CONFIG;
    }
    return 0;
}

int core_kin_init_layout(CrankConfig *cfg,
                         EngineLayout layout,
                         double B, double S, double l, double e_pin, double cr,
                         double m_piston, double m_rod, double rod_com,
                         double J_crank, double bore_pitch, int with_cw)
{
    int k;
    double r;
    double m_rot, m_recip;

    if (!cfg) {
        return (int)SIM_ERR_CONFIG;
    }
    memset(cfg, 0, sizeof(*cfg));

    cfg->layout    = layout;
    cfg->B         = B;
    cfg->S         = S;
    cfg->l         = l;
    cfg->e_pin     = e_pin;
    cfg->cr        = cr;
    cfg->m_piston  = m_piston;
    cfg->m_rod     = m_rod;
    cfg->rod_com   = rod_com;
    cfg->J_crank   = J_crank;
    cfg->n_strokes = 4;

    r = 0.5 * S;
    m_rot   = m_rod * (1.0 - rod_com);
    m_recip = m_piston + m_rod * rod_com;

    switch (layout) {
    case LAYOUT_1CYL: {
        cfg->n_cyl = 1; cfg->n_pins = 1;
        cfg->bank_angle[0] = 0.0;
        cfg->fire_offset[0] = 0.0;
        cfg->pin_phase[0] = 0.0;
        cfg->z_pos[0] = 0.0;
        cfg->pin_id[0] = 0;
        if (with_cw) {
            cfg->n_cw = 1;
            cfg->cw_mr[0] = (m_rot + 0.5 * m_recip) * r;
            cfg->cw_phase[0] = deg2rad_wrapped(180.0);
            cfg->cw_z[0] = 0.0;
        }
        break;
    }
    case LAYOUT_I2: {
        static const double fire[2] = {0.0, 360.0};
        static const double pin[2]  = {0.0, 0.0};
        cfg->n_cyl = 2; cfg->n_pins = 2;
        for (k = 0; k < 2; ++k) {
            cfg->bank_angle[k]  = 0.0;
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)k - 0.5) * bore_pitch;
            cfg->pin_id[k]      = k;
        }
        break;
    }
    case LAYOUT_V2: {
        static const double bank[2] = {-45.0, 45.0};
        static const double fire[2] = {0.0, 450.0};
        static const double pin[2]  = {315.0, 315.0};
        cfg->n_cyl = 2; cfg->n_pins = 1;
        for (k = 0; k < 2; ++k) {
            cfg->bank_angle[k]  = bank[k] * (CORE_PI / 180.0);
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = 0.0;
            cfg->pin_id[k]      = 0;
        }
        if (with_cw) {
            cfg->n_cw = 1;
            cfg->cw_mr[0]    = (2.0 * m_rot + m_recip) * r;
            cfg->cw_phase[0] = deg2rad_wrapped(315.0 + 180.0);
            cfg->cw_z[0]     = 0.0;
        }
        break;
    }
    case LAYOUT_I3: {
        static const double fire[3] = {0.0, 240.0, 480.0};
        static const double pin[3]  = {0.0, 120.0, 240.0};
        cfg->n_cyl = 3; cfg->n_pins = 3;
        for (k = 0; k < 3; ++k) {
            cfg->bank_angle[k]  = 0.0;
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)k - 1.0) * bore_pitch;
            cfg->pin_id[k]      = k;
        }
        break;
    }
    case LAYOUT_I4: {
        static const double fire[4] = {0.0, 540.0, 180.0, 360.0};
        static const double pin[4]  = {0.0, 180.0, 180.0, 0.0};
        cfg->n_cyl = 4; cfg->n_pins = 4;
        for (k = 0; k < 4; ++k) {
            cfg->bank_angle[k]  = 0.0;
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)k - 1.5) * bore_pitch;
            cfg->pin_id[k]      = k;
        }
        break;
    }
    case LAYOUT_V4: {
        static const double bank[4] = {-45.0, 45.0, -45.0, 45.0};
        static const double fire[4] = {0.0, 90.0, 540.0, 630.0};
        static const double pin[4]  = {315.0, 315.0, 135.0, 135.0};
        static const int    pid[4]  = {0, 0, 1, 1};
        cfg->n_cyl = 4; cfg->n_pins = 2;
        for (k = 0; k < 4; ++k) {
            cfg->bank_angle[k]  = bank[k] * (CORE_PI / 180.0);
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)pid[k] - 0.5) * bore_pitch;
            cfg->pin_id[k]      = pid[k];
        }
        if (with_cw) {
            cfg->n_cw = 2;
            for (k = 0; k < 2; ++k) {
                cfg->cw_mr[k]    = (2.0 * m_rot + m_recip) * r;
                cfg->cw_phase[k] = deg2rad_wrapped(pin[2 * k] + 180.0);
                cfg->cw_z[k]     = ((double)k - 0.5) * bore_pitch;
            }
        }
        break;
    }
    case LAYOUT_I5: {
        /* Rev A.7 verified I5 (1-2-4-5-3) pin_phase: 0, 216, 144, 72, 288 */
        static const double fire[5] = {0.0, 144.0, 576.0, 288.0, 432.0};
        static const double pin[5]  = {0.0, 216.0, 144.0, 72.0, 288.0};
        cfg->n_cyl = 5; cfg->n_pins = 5;
        for (k = 0; k < 5; ++k) {
            cfg->bank_angle[k]  = 0.0;
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)k - 2.0) * bore_pitch;
            cfg->pin_id[k]      = k;
        }
        break;
    }
    case LAYOUT_I6: {
        static const double fire[6] = {0.0, 480.0, 240.0, 600.0, 120.0, 360.0};
        static const double pin[6]  = {0.0, 240.0, 120.0, 120.0, 240.0, 0.0};
        cfg->n_cyl = 6; cfg->n_pins = 6;
        for (k = 0; k < 6; ++k) {
            cfg->bank_angle[k]  = 0.0;
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)k - 2.5) * bore_pitch;
            cfg->pin_id[k]      = k;
        }
        break;
    }
    case LAYOUT_V6: {
        static const double bank[6] = {30.0, -30.0, 30.0, -30.0, 30.0, -30.0};
        static const double fire[6] = {0.0, 120.0, 240.0, 360.0, 480.0, 600.0};
        static const double pin[6]  = {30.0, 210.0, 150.0, 330.0, 270.0, 90.0};
        cfg->n_cyl = 6; cfg->n_pins = 6;
        for (k = 0; k < 6; ++k) {
            cfg->bank_angle[k]  = bank[k] * (CORE_PI / 180.0);
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)(k / 2) - 1.0) * bore_pitch;
            cfg->pin_id[k]      = k;
        }
        break;
    }
    case LAYOUT_V8: {
        static const double bank[8] = {45.0, -45.0, 45.0, -45.0, 45.0, -45.0, 45.0, -45.0};
        static const double fire[8] = {0.0, 630.0, 270.0, 180.0, 450.0, 360.0, 540.0, 90.0};
        static const double pin[8]  = {45.0, 45.0, 135.0, 135.0, 315.0, 315.0, 225.0, 225.0};
        static const int    pid[8]  = {0, 0, 1, 1, 2, 2, 3, 3};
        cfg->n_cyl = 8; cfg->n_pins = 4;
        for (k = 0; k < 8; ++k) {
            cfg->bank_angle[k]  = bank[k] * (CORE_PI / 180.0);
            cfg->fire_offset[k] = fire[k] * (CORE_PI / 180.0);
            cfg->pin_phase[k]   = deg2rad_wrapped(pin[k]);
            cfg->z_pos[k]       = ((double)pid[k] - 1.5) * bore_pitch;
            cfg->pin_id[k]      = pid[k];
        }
        if (with_cw) {
            cfg->n_cw = 4;
            for (k = 0; k < 4; ++k) {
                cfg->cw_mr[k]    = (2.0 * m_rot + m_recip) * r;
                cfg->cw_phase[k] = deg2rad_wrapped(pin[2 * k] + 180.0);
                cfg->cw_z[k]     = ((double)k - 1.5) * bore_pitch;
            }
        }
        break;
    }
    default:
        return (int)SIM_ERR_CONFIG;
    }

    return core_kin_validate_config(cfg);
}

void core_kin_reset_state(CrankState *st, double theta0, double omega0)
{
    if (!st) {
        return;
    }
    memset(st, 0, sizeof(*st));
    st->theta = theta0;
    st->omega = omega0;
}

void core_kin_eval_slider(const CrankConfig *cfg, double theta_cyl, CylinderKin *out)
{
    double r = cfg->r;
    double l = cfg->l;
    double e = cfg->e_pin;
    double sth = sin(theta_cyl);
    double cth = cos(theta_cyl);
    double u = r * sth - e;
    double D = sqrt(l * l - u * u);
    double D3 = D * D * D;
    double rc = r * cth;
    double rs = r * sth;

    out->theta_cyl  = theta_cyl;
    out->s          = r * cth + D;
    out->phi        = atan2(u, D);
    out->ds_dth     = -rs - (u * rc) / D;
    out->d2s_dth2   = -rc + (u * rs) / D - (l * l * rc * rc) / D3;
    out->dphi_dth   = rc / D;
    out->d2phi_dth2 = -rs / D + (u * rc * rc) / D3;
    out->V          = cfg->V_c + cfg->A_p * (cfg->s_tdc - out->s);
    out->dV_dth     = -cfg->A_p * out->ds_dth;
}

void core_kin_eval_state(const CrankConfig *cfg,
                         const ValvetrainParams *vt,
                         const double *p_cyl_arr,
                         double p_atm,
                         double alpha_hint,
                         CrankState *st,
                         PoseFrame *pose_out)
{
    int k, p, c;
    double omega = st->omega;
    double w2 = omega * omega;
    double cycle_period = (cfg->n_strokes == 2) ? CORE_TWO_PI : CORE_FOUR_PI;
    double lam = cfg->r / cfg->l;

    st->J_eff             = cfg->J_rot;
    st->dJ_dth            = 0.0;
    st->tau_gas_total     = 0.0;
    st->tau_inertia_total = 0.0;
    st->F1_x = 0.0; st->F1_y = 0.0;
    st->F2_x = 0.0; st->F2_y = 0.0;
    st->M1_x = 0.0; st->M1_y = 0.0;
    st->M2_x = 0.0; st->M2_y = 0.0;
    st->flags = SIM_WARN_NONE;

    for (p = 0; p < cfg->n_pins; ++p) {
        st->F_pin_sum_x[p] = 0.0;
        st->F_pin_sum_y[p] = 0.0;
    }

    for (k = 0; k < cfg->n_cyl; ++k) {
        CylinderKin *ck = &st->cyl[k];
        double th_k = st->theta + cfg->pin_phase[k] - cfg->bank_angle[k];
        double th_cyc = wrap_cycle_rad(st->theta - cfg->fire_offset[k], cycle_period);
        double p_k = p_cyl_arr ? p_cyl_arr[k] : p_atm;
        double dp = p_k - p_atm;
        double s_ddot, F_vert, cphi, tphi;
        double sth, cth, F_lx, F_ly, sb, cb, F_gx, F_gy;
        double gamma_pin, sg, cg, f1_kx, f1_ky, f2_kx, f2_ky;
        int pid = cfg->pin_id[k];

        core_kin_eval_slider(cfg, th_k, ck);
        ck->flags = SIM_WARN_NONE;

        /* Lagrangian inertia contribution */
        st->J_eff  += cfg->m_recip * ck->ds_dth * ck->ds_dth;
        st->dJ_dth += 2.0 * cfg->m_recip * ck->ds_dth * ck->d2s_dth2;

        ck->tau_gas     = -dp * cfg->A_p * ck->ds_dth;
        ck->tau_inertia = -cfg->m_recip * w2 * ck->ds_dth * ck->d2s_dth2;

        st->tau_gas_total     += ck->tau_gas;
        st->tau_inertia_total += ck->tau_inertia;

        /* Forces (exact 2D vector, §6.1.2) */
        s_ddot = ck->d2s_dth2 * w2 + ck->ds_dth * alpha_hint;
        F_vert = dp * cfg->A_p + cfg->m_recip * s_ddot;
        cphi   = cos(ck->phi);
        tphi   = tan(ck->phi);
        ck->F_rod  = F_vert / cphi;
        ck->F_side = -F_vert * tphi;

        sth = sin(th_k);
        cth = cos(th_k);
        F_lx = F_vert * tphi + cfg->m_rot * cfg->r * (w2 * sth - alpha_hint * cth);
        F_ly = -F_vert       + cfg->m_rot * cfg->r * (w2 * cth + alpha_hint * sth);

        ck->F_pin_rad = F_lx * sth + F_ly * cth;
        ck->F_pin_tan = F_lx * cth - F_ly * sth;

        sb = sin(cfg->bank_angle[k]);
        cb = cos(cfg->bank_angle[k]);
        F_gx = cb * F_lx + sb * F_ly;
        F_gy = -sb * F_lx + cb * F_ly;
        ck->F_pin_gx = F_gx;
        ck->F_pin_gy = F_gy;

        st->F_pin_sum_x[pid] += F_gx;
        st->F_pin_sum_y[pid] += F_gy;

        /* Shaking balance (§6.2.2) */
        gamma_pin = st->theta + cfg->pin_phase[k];
        sg = sin(gamma_pin);
        cg = cos(gamma_pin);

        f1_kx = cfg->m_recip * cfg->r * w2 * cth * sb + cfg->m_rot * cfg->r * w2 * sg;
        f1_ky = cfg->m_recip * cfg->r * w2 * cth * cb + cfg->m_rot * cfg->r * w2 * cg;
        f2_kx = cfg->m_recip * cfg->r * w2 * lam * cos(2.0 * th_k) * sb;
        f2_ky = cfg->m_recip * cfg->r * w2 * lam * cos(2.0 * th_k) * cb;

        st->F1_x += f1_kx;
        st->F1_y += f1_ky;
        st->F2_x += f2_kx;
        st->F2_y += f2_ky;

        st->M1_x += -cfg->z_pos[k] * f1_ky;
        st->M1_y +=  cfg->z_pos[k] * f1_kx;
        st->M2_x += -cfg->z_pos[k] * f2_ky;
        st->M2_y +=  cfg->z_pos[k] * f2_kx;

        /* Valvetrain & PTV (§6.4) */
        if (vt) {
            core_valve_kin_eval_lift(th_cyc, vt->theta_ivo, vt->dur_in, vt->L_max_in,
                                     &ck->lift_in, &ck->dL_in, &ck->d2L_in);
            core_valve_kin_eval_lift(th_cyc, vt->theta_evo, vt->dur_ex, vt->L_max_ex,
                                     &ck->lift_ex, &ck->dL_ex, &ck->d2L_ex);
            ck->F_contact_in = core_valve_kin_contact_force(vt, ck->lift_in, ck->d2L_in, omega);
            ck->F_contact_ex = core_valve_kin_contact_force(vt, ck->lift_ex, ck->d2L_ex, omega);
            ck->ptv_clear_in = core_valve_kin_ptv_clearance(vt, cfg->s_tdc, ck->s, ck->lift_in);
            ck->ptv_clear_ex = core_valve_kin_ptv_clearance(vt, cfg->s_tdc, ck->s, ck->lift_ex);

            if (ck->F_contact_in <= 0.0 || ck->F_contact_ex <= 0.0) {
                ck->flags |= SIM_WARN_VALVE_FLOAT;
            }
            if (ck->ptv_clear_in <= 0.0 || ck->ptv_clear_ex <= 0.0) {
                ck->flags |= SIM_WARN_PTV_CONTACT;
            }
            st->flags |= ck->flags;
        } else {
            ck->lift_in = ck->dL_in = ck->d2L_in = 0.0;
            ck->lift_ex = ck->dL_ex = ck->d2L_ex = 0.0;
            ck->F_contact_in = ck->F_contact_ex = 0.0;
            ck->ptv_clear_in = ck->ptv_clear_ex = 0.0;
        }

        if (pose_out) {
            pose_out[k].theta_crank = st->theta;
            pose_out[k].y_piston    = ck->s;
            pose_out[k].phi_conrod  = ck->phi;
            pose_out[k].lift_in     = ck->lift_in;
            pose_out[k].lift_ex     = ck->lift_ex;
            pose_out[k].p_cyl       = p_k;
            pose_out[k].F_pin_x     = F_gx;
            pose_out[k].F_pin_y     = F_gy;
        }
    }

    /* Counterweights contribution to primary shaking force & couple */
    for (c = 0; c < cfg->n_cw; ++c) {
        double gcw = st->theta + cfg->cw_phase[c];
        double fcx = cfg->cw_mr[c] * w2 * sin(gcw);
        double fcy = cfg->cw_mr[c] * w2 * cos(gcw);
        st->F1_x += fcx;
        st->F1_y += fcy;
        st->M1_x += -cfg->cw_z[c] * fcy;
        st->M1_y +=  cfg->cw_z[c] * fcx;
    }
}

double core_kin_starter_torque(const CrankLoadParams *ld, double omega)
{
    double ratio;
    if (!ld || !ld->starter_engaged || ld->omega_starter_max <= 0.0) {
        return 0.0;
    }
    ratio = 1.0 - core_max(omega, 0.0) / ld->omega_starter_max;
    return ld->tau_stall * core_max(0.0, ratio);
}

double core_kin_fmep_friction_torque(const CrankConfig *cfg,
                                     const CrankLoadParams *ld,
                                     double omega)
{
    double Sp, gate, fmep_bar, Vd_tot;
    if (!cfg || !ld) {
        return 0.0;
    }
    Sp = (cfg->S * omega) / CORE_PI;
    gate = (ld->omega_eps > 0.0) ? tanh(omega / ld->omega_eps) : 0.0;
    fmep_bar = (ld->fmep_a + ld->fmep_b * ld->p_max_bar) * gate
             + ld->fmep_c * Sp + ld->fmep_d * Sp * fabs(Sp);
    Vd_tot = (double)cfg->n_cyl * cfg->V_d;
    return (1.0e5 * fmep_bar * Vd_tot) / (CORE_PI * (double)cfg->n_strokes);
}

double core_kin_accessory_torque(const CrankLoadParams *ld, double omega)
{
    double gate;
    if (!ld) {
        return 0.0;
    }
    gate = (ld->omega_eps > 0.0) ? tanh(omega / ld->omega_eps) : 0.0;
    return ld->tau_acc0 * gate + ld->c_acc * omega;
}

double core_kin_dyno_torque(const CrankLoadParams *ld, double omega)
{
    double gate;
    if (!ld) {
        return 0.0;
    }
    gate = (ld->omega_eps > 0.0) ? tanh(omega / ld->omega_eps) : 0.0;
    return ld->tau_brake * gate + ld->c_visc * omega * fabs(omega);
}

void core_kin_petroff_bearing(double mu, double omega, double D, double L, double c,
                              double *T_out, double *P_out)
{
    double T = (CORE_PI * mu * omega * D * D * D * L) / (4.0 * c);
    if (T_out) *T_out = T;
    if (P_out) *P_out = T * omega;
}

static void kin_ode_rhs(const CrankConfig *cfg,
                        const CrankLoadParams *ld,
                        CoreKinPressureFn p_fn,
                        void *user_ctx,
                        double theta,
                        double omega,
                        double t_eval,
                        double *dtheta_dt,
                        double *domega_dt)
{
    int k;
    double J_eff = cfg->J_rot;
    double tau_gas_tot = 0.0;
    double tau_in_tot = 0.0;
    double w2 = omega * omega;
    double p_atm = ld ? ld->p_atm : CORE_P_ATM;
    double cycle_period = (cfg->n_strokes == 2) ? CORE_TWO_PI : CORE_FOUR_PI;
    double tau_fric, tau_acc, tau_load, tau_start, tau_net;

    for (k = 0; k < cfg->n_cyl; ++k) {
        CylinderKin ck;
        double th_k = theta + cfg->pin_phase[k] - cfg->bank_angle[k];
        double th_cyc = wrap_cycle_rad(theta - cfg->fire_offset[k], cycle_period);
        double p_k = p_fn ? p_fn(k, theta, th_cyc, t_eval, user_ctx) : p_atm;

        core_kin_eval_slider(cfg, th_k, &ck);
        J_eff       += cfg->m_recip * ck.ds_dth * ck.ds_dth;
        tau_gas_tot += -(p_k - p_atm) * cfg->A_p * ck.ds_dth;
        tau_in_tot  += -cfg->m_recip * w2 * ck.ds_dth * ck.d2s_dth2;
    }

    tau_fric  = core_kin_fmep_friction_torque(cfg, ld, omega);
    tau_acc   = core_kin_accessory_torque(ld, omega);
    tau_load  = core_kin_dyno_torque(ld, omega);
    tau_start = core_kin_starter_torque(ld, omega);

    tau_net = tau_gas_tot + tau_in_tot - tau_fric - tau_acc - tau_load + tau_start;
    *dtheta_dt = omega;
    *domega_dt = tau_net / J_eff;
}

void core_kin_step_rk4(const CrankConfig *cfg,
                       const CrankLoadParams *ld,
                       CoreKinPressureFn p_fn,
                       void *user_ctx,
                       double dt_fixed,
                       CrankState *st)
{
    double th0 = st->theta;
    double w0  = st->omega;
    double t0  = st->t_sim;
    double k1_th, k1_w, k2_th, k2_w, k3_th, k3_w, k4_th, k4_w;
    double half_dt = 0.5 * dt_fixed;

    /* Classical RK4 — NEVER clamp omega inside intermediate stages (§6.3.1) */
    kin_ode_rhs(cfg, ld, p_fn, user_ctx, th0, w0, t0, &k1_th, &k1_w);
    kin_ode_rhs(cfg, ld, p_fn, user_ctx,
                th0 + half_dt * k1_th, w0 + half_dt * k1_w, t0 + half_dt,
                &k2_th, &k2_w);
    kin_ode_rhs(cfg, ld, p_fn, user_ctx,
                th0 + half_dt * k2_th, w0 + half_dt * k2_w, t0 + half_dt,
                &k3_th, &k3_w);
    kin_ode_rhs(cfg, ld, p_fn, user_ctx,
                th0 + dt_fixed * k3_th, w0 + dt_fixed * k3_w, t0 + dt_fixed,
                &k4_th, &k4_w);

    st->theta = th0 + (dt_fixed / 6.0) * (k1_th + 2.0 * k2_th + 2.0 * k3_th + k4_th);
    st->omega = w0  + (dt_fixed / 6.0) * (k1_w  + 2.0 * k2_w  + 2.0 * k3_w  + k4_w);
    st->alpha = (1.0 / 6.0) * (k1_w + 2.0 * k2_w + 2.0 * k3_w + k4_w);
    st->starter_engaged = ld ? ld->starter_engaged : 0;
    st->tau_fric    = core_kin_fmep_friction_torque(cfg, ld, st->omega);
    st->tau_acc     = core_kin_accessory_torque(ld, st->omega);
    st->tau_load    = core_kin_dyno_torque(ld, st->omega);
    st->tau_starter = core_kin_starter_torque(ld, st->omega);
}

int core_kin_step_host_frame(const CrankConfig *cfg,
                             const CrankLoadParams *ld,
                             CoreKinPressureFn p_fn,
                             void *user_ctx,
                             double frame_dt,
                             double dt_fixed,
                             CrankState *st)
{
    double t_next, t_target;
    int count = 0;

    /* Neumaier compensated host summation (§6.3.3, C14) */
    t_next = st->t_wall + frame_dt;
    st->t_comp += (fabs(st->t_wall) >= fabs(frame_dt))
        ? (st->t_wall - t_next) + frame_dt
        : (frame_dt - t_next) + st->t_wall;
    st->t_wall = t_next;
    t_target = st->t_wall + st->t_comp;

    while (st->t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
        core_kin_step_rk4(cfg, ld, p_fn, user_ctx, dt_fixed, st);
        st->n_steps++;
        st->t_sim = (double)st->n_steps * dt_fixed;
        count++;
    }
    return count;
}

void core_kin_torsional_gershgorin(const double *J_arr,
                                   const double *k_arr,
                                   int n_masses,
                                   double *omega_max_out,
                                   double *dt_rk4_limit_out)
{
    int m;
    double w_max = 0.0;
    for (m = 0; m < n_masses - 1; ++m) {
        double val = sqrt(2.0 * k_arr[m] * (1.0 / J_arr[m] + 1.0 / J_arr[m + 1]));
        if (val > w_max) {
            w_max = val;
        }
    }
    if (omega_max_out) {
        *omega_max_out = w_max;
    }
    if (dt_rk4_limit_out) {
        *dt_rk4_limit_out = (w_max > 0.0) ? (2.0 * sqrt(2.0) / w_max) : 0.0;
    }
}


/* ============================================================================
 * Phase 5A — Editable Crankshaft Implementation
 * ============================================================================ */
void core_kin_crank_cfg_default(CrankEditableCfg *ec, const CrankConfig *base)
{
    static const double RAD2DEG = 180.0 / 3.14159265358979323846;
    if (!ec || !base) return;
    memset(ec, 0, sizeof(*ec));

    ec->d_main          = 0.055;
    ec->l_main          = 0.024;
    ec->c_main          = 2.5e-5;
    ec->d_rod           = 0.048;
    ec->l_rod           = 0.022;
    ec->c_rod           = 2.5e-5;
    ec->bore_pitch      = base->B * 1.12;
    ec->n_main_journals = base->n_cyl + 1;
    ec->n_pins          = base->n_pins > 0 ? base->n_pins : base->n_cyl;
    ec->crank_length    = ec->bore_pitch * (double)(base->n_cyl > 1 ? base->n_cyl : 1) + 0.08;
    ec->m_main_journal  = 0.45;
    ec->m_rod_pin       = 0.35;
    ec->m_web           = 0.65;
    ec->m_cw_each       = 0.85;
    ec->r_cw_com        = base->r * 0.95;
    ec->rho_steel       = 7850.0;

    for (int i = 0; i < base->n_cyl && i < KIN_MAX_CYL; i++) {
        ec->pin_angle_deg[i] = base->pin_phase[i] * RAD2DEG;
    }
    for (int i = 0; i < base->n_cw && i < KIN_MAX_CW; i++) {
        ec->cw_angle_deg[i] = base->cw_phase[i] * RAD2DEG;
    }
}

int core_kin_apply_crank_cfg(CrankConfig *cfg, const CrankEditableCfg *ec)
{
    static const double DEG2RAD = 3.14159265358979323846 / 180.0;
    if (!cfg || !ec) return SIM_ERR_CONFIG;
    if (ec->d_main <= 0.0 || ec->d_rod <= 0.0 || ec->l_main <= 0.0 || ec->l_rod <= 0.0)
        return SIM_ERR_CONFIG;
    if (ec->c_main <= 0.0 || ec->c_rod <= 0.0 || ec->crank_length <= 0.0)
        return SIM_ERR_CONFIG;

    double r_main = 0.5 * ec->d_main;
    double r_rod  = 0.5 * ec->d_rod;
    double r_str  = cfg->r;

    /* Update editable throw angles & axial z positions */
    double z_start = -0.5 * ec->bore_pitch * (double)(cfg->n_cyl - 1);
    for (int i = 0; i < cfg->n_cyl && i < KIN_MAX_CYL; i++) {
        cfg->pin_phase[i] = ec->pin_angle_deg[i] * DEG2RAD;
        cfg->z_pos[i]     = z_start + (double)i * ec->bore_pitch;
    }
    for (int i = 0; i < cfg->n_cw && i < KIN_MAX_CW; i++) {
        cfg->cw_phase[i] = ec->cw_angle_deg[i] * DEG2RAD;
        cfg->cw_mr[i]    = ec->m_cw_each * ec->r_cw_com;
    }

    /* Parallel-axis theorem for exact rotational inertia J_crank */
    double J_mains = (double)ec->n_main_journals * (0.5 * ec->m_main_journal * r_main * r_main);
    double J_pins  = (double)ec->n_pins * (0.5 * ec->m_rod_pin * r_rod * r_rod + ec->m_rod_pin * r_str * r_str);
    double J_webs  = (double)(2 * ec->n_pins) * (0.35 * ec->m_web * r_str * r_str);
    double J_cws   = (double)(cfg->n_cw > 0 ? cfg->n_cw : ec->n_pins) * (ec->m_cw_each * ec->r_cw_com * ec->r_cw_com);

    cfg->J_crank = J_mains + J_pins + J_webs + J_cws;
    cfg->J_rot   = cfg->J_crank + (double)cfg->n_cyl * cfg->m_rot * r_str * r_str;
    return 0;
}

