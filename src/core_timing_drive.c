#include "core_timing_drive.h"
#include <math.h>
#include <string.h>

static const double TD_PI = 3.14159265358979323846;

void core_td_init_default(TimingDriveState *st, TimingDriveType type) {
    if (!st) return;
    memset(st, 0, sizeof(*st));

    TimingDriveCfg *c = &st->cfg;
    c->type                 = type;
    c->z_crank              = 24;
    c->z_cam                = 48;     /* exact 2:1 crank-to-cam ratio */
    c->fault_jumped_teeth   = 0;
    c->fault_tensioner_fail = 0;
    c->fault_snapped        = 0;
    c->J_cam_kgm2           = 0.0028; /* camshaft + sprocket inertia  */

    if (type == TD_BELT) {
        c->pitch_m             = 0.0080;  /* 8 mm HTD belt */
        c->tensioner_preload_N = 260.0;
        c->k_drive_Nm_rad      = 4500.0;
        c->c_drive_Nms_rad     = 1.8;
        c->mu_retention        = 1.45;
        c->backlash_rad        = 0.0005;
    } else if (type == TD_CHAIN) {
        c->pitch_m             = 0.009525;/* 3/8" roller chain */
        c->tensioner_preload_N = 320.0;
        c->k_drive_Nm_rad      = 12000.0;
        c->c_drive_Nms_rad     = 3.0;
        c->mu_retention        = 2.10;
        c->backlash_rad        = 0.0020;
    } else { /* TD_GEAR */
        c->pitch_m             = 0.009425;/* m=3mm gear */
        c->tensioner_preload_N = 0.0;
        c->k_drive_Nm_rad      = 38000.0;
        c->c_drive_Nms_rad     = 4.5;
        c->mu_retention        = 100.0;   /* gears do not jump teeth */
        c->backlash_rad        = 0.0015;
    }

    core_td_validate(c);
}

int core_td_validate(TimingDriveCfg *c) {
    if (!c) return -1;
    if (c->z_crank < 6 || c->z_cam < 6) return -1;
    if (c->pitch_m <= 0.0 || c->k_drive_Nm_rad <= 0.0 || c->J_cam_kgm2 <= 1e-6) return -1;

    c->ratio     = (double)c->z_cam / (double)c->z_crank;
    c->r_crank_m = (c->pitch_m * (double)c->z_crank) / (2.0 * TD_PI);
    c->r_cam_m   = (c->pitch_m * (double)c->z_cam)   / (2.0 * TD_PI);

    if (c->type == TD_GEAR) {
        c->tau_jump_limit_Nm = 1.0e6;
    } else {
        double pre = (c->tensioner_preload_N > 0.0) ? c->tensioner_preload_N : 0.0;
        c->tau_jump_limit_Nm = pre * c->r_cam_m * c->mu_retention;
    }
    return 0;
}

void core_td_reset(TimingDriveState *st, double theta_crank_rad, double omega_crank_rads) {
    if (!st) return;
    double r = (st->cfg.ratio > 0.0) ? st->cfg.ratio : 2.0;
    double tooth_rad = (2.0 * TD_PI) / (double)(st->cfg.z_cam > 0 ? st->cfg.z_cam : 48);

    st->jumped_teeth_accum    = 0;
    st->slip_flag             = 0;
    st->theta_cam_rad         = (theta_crank_rad / r) - (double)st->cfg.fault_jumped_teeth * tooth_rad;
    st->omega_cam_rads        = omega_crank_rads / r;
    st->tau_drive_Nm          = 0.0;
    st->P_loss_W              = 0.0;
    st->phase_error_crank_deg = -(double)st->cfg.fault_jumped_teeth * tooth_rad * r * (180.0 / TD_PI);
}

void core_td_step(TimingDriveState *st, double theta_crank_rad, double omega_crank_rads,
                  double tau_cam_load_Nm, double dt) {
    if (!st || dt <= 0.0) return;
    const TimingDriveCfg *c = &st->cfg;
    double r = (c->ratio > 0.0) ? c->ratio : 2.0;
    double tooth_rad = (2.0 * TD_PI) / (double)c->z_cam;

    if (c->fault_snapped) {
        st->slip_flag    = 1;
        st->tau_drive_Nm = 0.0;
        double tau_drag  = tau_cam_load_Nm + 0.02 * st->omega_cam_rads;
        double alpha_cam = -tau_drag / c->J_cam_kgm2;
        st->omega_cam_rads += alpha_cam * dt;
        if (st->omega_cam_rads < 0.0 && omega_crank_rads >= 0.0) st->omega_cam_rads = 0.0;
        st->theta_cam_rad += st->omega_cam_rads * dt;
        st->P_loss_W       = 0.0;
        st->phase_error_crank_deg = (st->theta_cam_rad - (theta_crank_rad + omega_crank_rads * dt) / r) * r * (180.0 / TD_PI);
        return;
    }

    int32_t total_jumped = c->fault_jumped_teeth + st->jumped_teeth_accum;
    double theta_target  = (theta_crank_rad / r) - (double)total_jumped * tooth_rad;
    double omega_target  = omega_crank_rads / r;

    double dth = theta_target - st->theta_cam_rad;
    double dw  = omega_target - st->omega_cam_rads;

    /* Backlash deadzone */
    double half_lash = 0.5 * c->backlash_rad;
    double dth_eff = 0.0;
    if (dth > half_lash)       dth_eff = dth - half_lash;
    else if (dth < -half_lash) dth_eff = dth + half_lash;

    double k_eff = c->fault_tensioner_fail ? (0.30 * c->k_drive_Nm_rad)  : c->k_drive_Nm_rad;
    double c_eff = c->fault_tensioner_fail ? (0.40 * c->c_drive_Nms_rad) : c->c_drive_Nms_rad;
    double tau_lim = c->fault_tensioner_fail ? (0.15 * c->tau_jump_limit_Nm) : c->tau_jump_limit_Nm;

    double tau_req = k_eff * dth_eff + c_eff * dw;
    double tau_drv = tau_req;
    st->slip_flag  = 0;

    if (c->type != TD_GEAR && fabs(tau_req) > tau_lim) {
        tau_drv = (tau_req > 0.0) ? tau_lim : -tau_lim;
        st->slip_flag = 1;
        /* If cam lags/leads past half a tooth pitch under slip, jump 1 tooth */
        if (dth > 0.5 * tooth_rad) {
            st->jumped_teeth_accum += 1;
        } else if (dth < -0.5 * tooth_rad) {
            st->jumped_teeth_accum -= 1;
        }
    }

    double alpha_cam = (tau_drv - tau_cam_load_Nm) / c->J_cam_kgm2;
    st->omega_cam_rads += alpha_cam * dt;
    st->theta_cam_rad  += st->omega_cam_rads * dt;

    st->tau_drive_Nm = tau_drv;
    st->P_loss_W     = fabs(tau_drv * dw);
    st->phase_error_crank_deg = (st->theta_cam_rad - (theta_crank_rad + omega_crank_rads * dt) / r) * r * (180.0 / TD_PI);
}
