#include "core_balance_mount.h"

#include <math.h>
#include <string.h>

static void bm_clamp_stop(double *pos, double *vel, double lo, double hi)
{
    if (!isfinite(*pos) || !isfinite(*vel)) {
        *pos = 0.0;
        *vel = 0.0;
        return;
    }
    if (*pos >= hi) {
        *pos = hi;
        if (*vel > 0.0) {
            *vel = 0.0;
        }
    } else if (*pos <= lo) {
        *pos = lo;
        if (*vel < 0.0) {
            *vel = 0.0;
        }
    }
}

void core_bm_init(BalanceMountCfg *cfg, BalanceMountState *st,
                  const CrankConfig *crank_cfg, double m_static_kg)
{
    int k, n_cyl;
    double z_min = 0.0, z_max = 0.0, z_sum = 0.0, z_mid = 0.0, z_span = 0.20;
    double m_recip_tot, m_rot_tot, m_stat;
    double bore_pitch_est;

    if (!cfg || !st || !crank_cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    memset(st, 0, sizeof(*st));

    n_cyl = crank_cfg->n_cyl;
    if (n_cyl < 1) n_cyl = 1;
    if (n_cyl > KIN_MAX_CYL) n_cyl = KIN_MAX_CYL;

    z_min = crank_cfg->z_pos[0];
    z_max = crank_cfg->z_pos[0];
    for (k = 0; k < n_cyl; ++k) {
        double zk = crank_cfg->z_pos[k];
        if (zk < z_min) z_min = zk;
        if (zk > z_max) z_max = zk;
        z_sum += zk;
    }
    z_mid = z_sum / (double)n_cyl;
    z_span = core_max(z_max - z_min, 0.14);
    bore_pitch_est = (n_cyl > 1) ? core_max((z_max - z_min) / (double)(n_cyl - 1), 0.085) : 0.10;

    /* --- 1. Configure Layout-Appropriate Balancer Shafts (SSOT from CrankConfig) --- */
    cfg->bal.z_mid_m        = z_mid;
    cfg->bal.z_arm_m        = core_max(0.5 * z_span, 0.085);
    cfg->bal.shaft_L_x      = -0.095;
    cfg->bal.shaft_L_y      =  0.035;
    cfg->bal.shaft_R_x      =  0.095;
    cfg->bal.shaft_R_y      =  0.035; /* Equal height = pure Y force; stagger for roll-cancel */
    cfg->bal.phase_err_rad  =  0.0;
    cfg->bal.fault_belt_broken = 0;
    cfg->bal.drag_coeff_Nms =  0.0018;

    switch (crank_cfg->layout) {
    case LAYOUT_I4: {
        /* Exact Fourier amplitude of secondary vertical shaking force F2_y */
        double lam = (crank_cfg->l > 1e-9) ? (crank_cfg->r / crank_cfg->l) : 0.0;
        double c2 = 0.0, s2 = 0.0;
        for (k = 0; k < n_cyl; ++k) {
            double psi = 2.0 * (crank_cfg->pin_phase[k] - crank_cfg->bank_angle[k]);
            double amp = crank_cfg->m_recip * crank_cfg->r * lam * cos(crank_cfg->bank_angle[k]);
            c2 += amp * cos(psi);
            s2 += amp * sin(psi);
        }
        cfg->bal.mode           = BAL_MODE_2X_TWIN;
        cfg->bal.enabled        = 1;
        cfg->bal.speed_ratio    = 2.0;
        /* Each 2x shaft produces 4 * mr * w^2; twin shafts sum to 8 * mr * w^2 */
        cfg->bal.mr_per_weight  = sqrt(c2 * c2 + s2 * s2) / 8.0;
        cfg->bal.phase_base_rad = atan2(s2, c2);
        break;
    }

    case LAYOUT_1CYL: {
        /* Single 1x counter-rotating shaft cancels backward-whirling primary shaking force */
        double cf = 0.0, sf = 0.0;
        for (k = 0; k < n_cyl; ++k) {
            double beta = -crank_cfg->pin_phase[k] + 2.0 * crank_cfg->bank_angle[k];
            double amp  = 0.5 * crank_cfg->m_recip * crank_cfg->r;
            cf += amp * cos(beta);
            sf += amp * sin(beta);
        }
        cfg->bal.mode           = BAL_MODE_1X_FORCE;
        cfg->bal.enabled        = 1;
        cfg->bal.speed_ratio    = 1.0;
        cfg->bal.mr_per_weight  = sqrt(cf * cf + sf * sf);
        cfg->bal.phase_base_rad = atan2(sf, cf);
        cfg->bal.shaft_L_x      = -0.075;
        cfg->bal.shaft_L_y      =  0.0;
        /* If CrankConfig has no built-in CWs, add +1x crank-web counterweight force trim */
        if (crank_cfg->n_cw == 0) {
            double c_fwd = 0.0, s_fwd = 0.0;
            for (k = 0; k < n_cyl; ++k) {
                double amp_f = (crank_cfg->m_rot + 0.5 * crank_cfg->m_recip) * crank_cfg->r;
                c_fwd += amp_f * cos(crank_cfg->pin_phase[k]);
                s_fwd += amp_f * sin(crank_cfg->pin_phase[k]);
            }
            cfg->bal.cw_force_mr    = sqrt(c_fwd * c_fwd + s_fwd * s_fwd);
            cfg->bal.cw_force_phase = atan2(s_fwd, c_fwd);
        }
        break;
    }

    case LAYOUT_I2:
    case LAYOUT_I3:
    case LAYOUT_V4:
    case LAYOUT_V6: {
        /* Single 1x counter-rotating shaft with opposing end weights at +/-z_arm
         * cancels 100% of the backward-whirling 1st-order rocking couple (M1_bwd) */
        double cm = 0.0, sm = 0.0;
        for (k = 0; k < n_cyl; ++k) {
            double beta = -crank_cfg->pin_phase[k] + 2.0 * crank_cfg->bank_angle[k];
            double amp  = 0.5 * (crank_cfg->z_pos[k] - z_mid) * crank_cfg->m_recip * crank_cfg->r;
            cm += amp * cos(beta);
            sm += amp * sin(beta);
        }
        double A_m = sqrt(cm * cm + sm * sm);
        if (A_m > 1e-9) {
            cfg->bal.mode           = BAL_MODE_1X_COUPLE;
            cfg->bal.enabled        = 1;
            cfg->bal.speed_ratio    = 1.0;
            cfg->bal.mr_per_weight  = A_m / (2.0 * cfg->bal.z_arm_m);
            cfg->bal.phase_base_rad = atan2(sm, cm);
            cfg->bal.shaft_L_x      = -0.085;
            cfg->bal.shaft_L_y      =  0.040;
            /* If CrankConfig has no built-in CWs, add +1x crank-web counterweight couple trim */
            if (crank_cfg->n_cw == 0) {
                double cf = 0.0, sf = 0.0;
                for (k = 0; k < n_cyl; ++k) {
                    double amp_f = (crank_cfg->z_pos[k] - z_mid)
                                 * (crank_cfg->m_rot + 0.5 * crank_cfg->m_recip) * crank_cfg->r;
                    cf += amp_f * cos(crank_cfg->pin_phase[k]);
                    sf += amp_f * sin(crank_cfg->pin_phase[k]);
                }
                cfg->bal.cw_couple_mr    = sqrt(cf * cf + sf * sf) / (2.0 * cfg->bal.z_arm_m);
                cfg->bal.cw_couple_phase = atan2(sf, cf);
            }
        } else {
            cfg->bal.mode           = BAL_MODE_NONE;
            cfg->bal.enabled        = 0;
            cfg->bal.speed_ratio    = 1.0;
        }
        break;
    }

    default:
        /* I6, cross-plane V8, I5, V2: default no balancer shaft */
        cfg->bal.mode        = BAL_MODE_NONE;
        cfg->bal.enabled     = 0;
        cfg->bal.speed_ratio = 1.0;
        break;
    }

    /* --- 2. Mass, Static CG & Principal Inertia Tensor --- */
    m_recip_tot = (double)n_cyl * crank_cfg->m_recip;
    m_rot_tot   = (double)n_cyl * crank_cfg->m_rot;
    m_stat      = (m_static_kg > 20.0) ? m_static_kg : (55.0 + 18.0 * (double)n_cyl);

    cfg->m_static_kg = m_stat;
    cfg->m_total_kg  = m_stat + m_recip_tot + m_rot_tot;

    /* Realistic static CG above crank centerline */
    cfg->cg0_x = 0.0;
    cfg->cg0_y = 0.58 * crank_cfg->s_tdc;
    cfg->cg0_z = z_mid;

    /* Solid cuboid approximation of engine block/head/flywheel principal inertias */
    {
        double W = 0.34;
        double H = core_max(0.42, 2.2 * crank_cfg->s_tdc);
        double L = core_max(0.32, z_span + 2.0 * bore_pitch_est);
        double M = cfg->m_total_kg;
        cfg->I_xx = (M / 12.0) * (H * H + L * L); /* Pitch inertia */
        cfg->I_yy = (M / 12.0) * (W * W + L * L); /* Yaw inertia   */
        cfg->I_zz = (M / 12.0) * (W * W + H * H); /* Roll inertia  */
    }

    /* --- 3. Four Elastomer Engine Mounts (FL, FR, RL, RR) --- */
    {
        double mx = 0.22;
        double my = -0.02;
        double mz = core_max(0.16, 0.52 * z_span + 0.04);
        /* Tuned for ~11-15 Hz bounce/roll isolation, damping ratio ~0.18 */
        double ky_each = (cfg->m_total_kg * 7500.0) * 0.25; /* ~13.8 Hz vertical fn */
        double kx_each = ky_each * 0.75;
        double kz_each = ky_each * 0.65;
        double cy_each = 2.0 * 0.22 * sqrt(ky_each * (cfg->m_total_kg * 0.25));
        double cx_each = cy_each * 0.85;
        double cz_each = cy_each * 0.80;
        const double sx[4] = { -1.0,  1.0, -1.0,  1.0 };
        const double sz[4] = { -1.0, -1.0,  1.0,  1.0 };

        cfg->n_mounts = BM_MAX_MOUNTS;
        cfg->fault_mount_torn = 0;
        for (k = 0; k < BM_MAX_MOUNTS; ++k) {
            cfg->mounts[k].x      = sx[k] * mx;
            cfg->mounts[k].y      = my;
            cfg->mounts[k].z      = z_mid + sz[k] * mz;
            cfg->mounts[k].kx     = kx_each;
            cfg->mounts[k].ky     = ky_each;
            cfg->mounts[k].kz     = kz_each;
            cfg->mounts[k].cx     = cx_each;
            cfg->mounts[k].cy     = cy_each;
            cfg->mounts[k].cz     = cz_each;
            cfg->mounts[k].health = 1.0;
        }
    }

    core_bm_reset(cfg, st);
}

void core_bm_reset(const BalanceMountCfg *cfg, BalanceMountState *st)
{
    if (!cfg || !st) return;
    memset(st, 0, sizeof(*st));
    st->cg_x = cfg->cg0_x;
    st->cg_y = cfg->cg0_y;
    st->cg_z = cfg->cg0_z;
}

void core_bm_step(const BalanceMountCfg *cfg, BalanceMountState *st,
                  const CrankConfig *crank_cfg, const CrankState *crank_st,
                  double tau_crank_react_Nm, double dt_s)
{
    int k, c, n_cyl;
    double th, w;
    double fb_x = 0.0, fb_y = 0.0;
    double mb_x = 0.0, mb_y = 0.0, mb_z = 0.0;
    double sum_mx, sum_my, sum_mz;
    double m_tot;
    double F_net_x, F_net_y, F_net_z;
    double M_net_x, M_net_y, M_net_z;

    if (!cfg || !st || !crank_cfg || !crank_st) return;

    th    = crank_st->theta;
    w     = crank_st->omega;
    n_cyl = crank_cfg->n_cyl;
    if (n_cyl > KIN_MAX_CYL) n_cyl = KIN_MAX_CYL;

    /* ========================================================================
     * 1. Dynamic Center of Gravity (Static + Pistons + Rods + Crank + CWs)
     * ======================================================================== */
    m_tot  = cfg->m_total_kg;
    sum_mx = cfg->m_static_kg * cfg->cg0_x;
    sum_my = cfg->m_static_kg * cfg->cg0_y;
    sum_mz = cfg->m_static_kg * cfg->cg0_z;

    for (k = 0; k < n_cyl; ++k) {
        double cb  = cos(crank_cfg->bank_angle[k]);
        double sb  = sin(crank_cfg->bank_angle[k]);
        double zk  = crank_cfg->z_pos[k];
        double s_k = crank_st->cyl[k].s;
        double e_p = crank_cfg->e_pin;

        /* Reciprocating mass at wristpin in Engine Frame */
        double wp_x =  e_p * cb + s_k * sb;
        double wp_y = -e_p * sb + s_k * cb;
        sum_mx += crank_cfg->m_recip * wp_x;
        sum_my += crank_cfg->m_recip * wp_y;
        sum_mz += crank_cfg->m_recip * zk;

        /* Rotating mass at crankpin in Engine Frame */
        double gp   = th + crank_cfg->pin_phase[k];
        double cp_x = crank_cfg->r * sin(gp);
        double cp_y = crank_cfg->r * cos(gp);
        sum_mx += crank_cfg->m_rot * cp_x;
        sum_my += crank_cfg->m_rot * cp_y;
        sum_mz += crank_cfg->m_rot * zk;
    }

    for (c = 0; c < crank_cfg->n_cw; ++c) {
        double gcw = th + crank_cfg->cw_phase[c];
        sum_mx += crank_cfg->cw_mr[c] * sin(gcw);
        sum_my += crank_cfg->cw_mr[c] * cos(gcw);
    }

    /* +1x Crank-Web Counterweight Force & Couple Trim (always rotates with crankshaft) */
    if (cfg->bal.cw_force_mr > 0.0) {
        double afw = th + cfg->bal.cw_force_phase + CORE_PI;
        double ffx = cfg->bal.cw_force_mr * (w * w) * sin(afw);
        double ffy = cfg->bal.cw_force_mr * (w * w) * cos(afw);
        fb_x   += ffx;
        fb_y   += ffy;
        mb_x   += -cfg->bal.z_mid_m * ffy;
        mb_y   +=  cfg->bal.z_mid_m * ffx;
        sum_mx += cfg->bal.cw_force_mr * sin(afw);
        sum_my += cfg->bal.cw_force_mr * cos(afw);
    }
    if (cfg->bal.cw_couple_mr > 0.0) {
        double acw = th + cfg->bal.cw_couple_phase + CORE_PI;
        double fcx = cfg->bal.cw_couple_mr * (w * w) * sin(acw);
        double fcy = cfg->bal.cw_couple_mr * (w * w) * cos(acw);
        double za  = cfg->bal.z_arm_m;
        mb_x += -2.0 * za * fcy;
        mb_y +=  2.0 * za * fcx;
    }

    /* ========================================================================
     * 2. Balancer Shaft Kinematics, Centrifugal Forces, Couples & CG Shift
     * ======================================================================== */
    st->tau_bal_drag_Nm = 0.0;
    if (cfg->bal.enabled && cfg->bal.mode != BAL_MODE_NONE && !cfg->bal.fault_belt_broken) {
        double mr = cfg->bal.mr_per_weight;
        double p0 = cfg->bal.phase_base_rad;
        double pe = cfg->bal.phase_err_rad;
        double sr = cfg->bal.speed_ratio;
        double wb2 = (sr * w) * (sr * w);

        st->tau_bal_drag_Nm = cfg->bal.drag_coeff_Nms * fabs(w) * sr * sr;

        if (cfg->bal.mode == BAL_MODE_2X_TWIN) {
            /* Twin counter-rotating 2x Lanchester shafts */
            double aL =  (2.0 * th + p0) + CORE_PI + pe;
            double aR = -(2.0 * th + p0) + CORE_PI - pe;
            double fLx = mr * wb2 * sin(aL);
            double fLy = mr * wb2 * cos(aL);
            double fRx = mr * wb2 * sin(aR);
            double fRy = mr * wb2 * cos(aR);
            double fx_sum = fLx + fRx;
            double fy_sum = fLy + fRy;

            st->theta_bal_L = aL;
            st->theta_bal_R = aR;

            fb_x += fx_sum;
            fb_y += fy_sum;
            mb_x += -cfg->bal.z_mid_m * fy_sum;
            mb_y +=  cfg->bal.z_mid_m * fx_sum;
            mb_z += (cfg->bal.shaft_L_x * fLy - cfg->bal.shaft_L_y * fLx)
                  + (cfg->bal.shaft_R_x * fRy - cfg->bal.shaft_R_y * fRx);

            /* Eccentric weight contribution to instantaneous CG */
            sum_mx += mr * (sin(aL) + sin(aR));
            sum_my += mr * (cos(aL) + cos(aR));
        } else if (cfg->bal.mode == BAL_MODE_1X_FORCE) {
            /* Single 1x counter-rotating primary force shaft */
            double aL = -th + p0 + CORE_PI + pe;
            double fLx = mr * wb2 * sin(aL);
            double fLy = mr * wb2 * cos(aL);

            st->theta_bal_L = aL;
            st->theta_bal_R = 0.0;

            fb_x += fLx;
            fb_y += fLy;
            mb_x += -cfg->bal.z_mid_m * fLy;
            mb_y +=  cfg->bal.z_mid_m * fLx;
            mb_z +=  cfg->bal.shaft_L_x * fLy - cfg->bal.shaft_L_y * fLx;

            sum_mx += mr * sin(aL);
            sum_my += mr * cos(aL);
        } else if (cfg->bal.mode == BAL_MODE_1X_COUPLE) {
            /* Single 1x counter-rotating rocking-couple shaft (opposing weights at +/-z_arm) */
            double a1 = -th + p0 + CORE_PI + pe;
            double f1x = mr * wb2 * sin(a1);
            double f1y = mr * wb2 * cos(a1);
            double za  = cfg->bal.z_arm_m;

            st->theta_bal_L = a1;
            st->theta_bal_R = a1 + CORE_PI;

            /* Equal and opposite weights -> zero net force, pure rocking couple */
            mb_x += -2.0 * za * f1y;
            mb_y +=  2.0 * za * f1x;
        }
    }

    st->cg_x  = sum_mx / m_tot;
    st->cg_y  = sum_my / m_tot;
    st->cg_z  = sum_mz / m_tot;
    st->dcg_x = st->cg_x - cfg->cg0_x;
    st->dcg_y = st->cg_y - cfg->cg0_y;
    st->dcg_z = st->cg_z - cfg->cg0_z;

    /* ========================================================================
     * 3. Net Forces & CG-Referenced Moments (incl. Torque Reaction)
     * ======================================================================== */
    st->F_bal_x = fb_x;
    st->F_bal_y = fb_y;
    st->M_bal_x = mb_x;
    st->M_bal_y = mb_y;
    st->M_bal_z = mb_z;

    st->F_raw_x = crank_st->F1_x + crank_st->F2_x;
    st->F_raw_y = crank_st->F1_y + crank_st->F2_y;
    st->M_raw_x = crank_st->M1_x + crank_st->M2_x;
    st->M_raw_y = crank_st->M1_y + crank_st->M2_y;

    F_net_x = st->F_raw_x + fb_x;
    F_net_y = st->F_raw_y + fb_y;
    F_net_z = 0.0;

    /* Transfer origin-referenced rocking couples to instantaneous CG:
     * M_cg = M_origin + (r_origin - r_cg) x F_net = M_origin - r_cg x F_net */
    M_net_x = (st->M_raw_x + mb_x) - (st->cg_y * F_net_z - st->cg_z * F_net_y);
    M_net_y = (st->M_raw_y + mb_y) - (st->cg_z * F_net_x - st->cg_x * F_net_z);
    /* Crankshaft torque reaction rolls the block opposite to positive crank torque */
    M_net_z = mb_z - tau_crank_react_Nm - (st->cg_x * F_net_y - st->cg_y * F_net_x);

    st->F_net_x = F_net_x;
    st->F_net_y = F_net_y;
    st->M_net_x = M_net_x;
    st->M_net_y = M_net_y;
    st->M_net_z = M_net_z;

    /* ========================================================================
     * 4. 6-DOF Rigid-Body Mount Spring-Damper Integration (Symplectic Euler)
     * ======================================================================== */
    if (dt_s <= 0.0) return;

    {
        double dt = (dt_s > 0.002) ? 0.002 : dt_s;
        double Fmx = 0.0, Fmy = 0.0, Fmz = 0.0;
        double Mmx = 0.0, Mmy = 0.0, Mmz = 0.0;
        int n_m = cfg->n_mounts;
        if (n_m > BM_MAX_MOUNTS) n_m = BM_MAX_MOUNTS;

        for (k = 0; k < n_m; ++k) {
            const EngineMountPoint *mp = &cfg->mounts[k];
            double h = mp->health;
            /* Torn mount fault degrades Front-Right mount (index 1) asymmetrically */
            if (cfg->fault_mount_torn && k == 1) {
                h *= 0.18;
            }
            /* Lever arm from instantaneous CG to mount point */
            double rx = mp->x - st->cg_x;
            double ry = mp->y - st->cg_y;
            double rz = mp->z - st->cg_z;

            /* Mount displacement u = disp + phi x r (phi = [pitch_x, yaw_y, roll_z]) */
            double ux = st->disp_x + (st->yaw_y * rz - st->roll_z  * ry);
            double uy = st->disp_y + (st->roll_z * rx - st->pitch_x * rz);
            double uz = st->disp_z + (st->pitch_x * ry - st->yaw_y  * rx);

            /* Mount velocity v_m = vel + omega_b x r */
            double vx = st->vel_x + (st->w_yaw * rz - st->w_roll  * ry);
            double vy = st->vel_y + (st->w_roll * rx - st->w_pitch * rz);
            double vz = st->vel_z + (st->w_pitch * ry - st->w_yaw  * rx);

            double fx = -(mp->kx * h) * ux - (mp->cx * h) * vx;
            double fy = -(mp->ky * h) * uy - (mp->cy * h) * vy;
            double fz = -(mp->kz * h) * uz - (mp->cz * h) * vz;

            Fmx += fx;
            Fmy += fy;
            Fmz += fz;

            Mmx += (ry * fz - rz * fy);
            Mmy += (rz * fx - rx * fz);
            Mmz += (rx * fy - ry * fx);
        }

        st->acc_x = (F_net_x + Fmx) / m_tot;
        st->acc_y = (F_net_y + Fmy) / m_tot;
        st->acc_z = (F_net_z + Fmz) / m_tot;

        double a_pitch = (M_net_x + Mmx) / cfg->I_xx;
        double a_yaw   = (M_net_y + Mmy) / cfg->I_yy;
        double a_roll  = (M_net_z + Mmz) / cfg->I_zz;

        /* Symplectic Euler update with physical snubber bump-stop velocity arrest */
        st->vel_x   += st->acc_x * dt;
        st->vel_y   += st->acc_y * dt;
        st->vel_z   += st->acc_z * dt;
        st->disp_x  += st->vel_x * dt;
        st->disp_y  += st->vel_y * dt;
        st->disp_z  += st->vel_z * dt;
        bm_clamp_stop(&st->disp_x, &st->vel_x, -0.025, 0.025);
        bm_clamp_stop(&st->disp_y, &st->vel_y, -0.025, 0.025);
        bm_clamp_stop(&st->disp_z, &st->vel_z, -0.025, 0.025);

        st->w_pitch += a_pitch * dt;
        st->w_yaw   += a_yaw   * dt;
        st->w_roll  += a_roll  * dt;
        st->pitch_x += st->w_pitch * dt;
        st->yaw_y   += st->w_yaw   * dt;
        st->roll_z  += st->w_roll  * dt;
        bm_clamp_stop(&st->pitch_x, &st->w_pitch, -0.15, 0.15);
        bm_clamp_stop(&st->yaw_y,   &st->w_yaw,   -0.15, 0.15);
        bm_clamp_stop(&st->roll_z,  &st->w_roll,  -0.18, 0.18);

        /* Smoothed 3-axis acceleration RMS (tau = 0.05 s) */
        {
            double a2 = st->acc_x * st->acc_x + st->acc_y * st->acc_y + st->acc_z * st->acc_z;
            double alpha = 1.0 - exp(-dt / 0.05);
            st->vib_rms_sq_ema += alpha * (a2 - st->vib_rms_sq_ema);
            st->vib_rms_ms2 = sqrt(core_max(st->vib_rms_sq_ema, 0.0));
        }
    }
}
