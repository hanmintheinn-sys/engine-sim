#ifndef CORE_TIMING_DRIVE_H
#define CORE_TIMING_DRIVE_H

#include <stdint.h>

typedef enum {
    TD_BELT  = 0, /* Toothed rubber timing belt (quiet, elastomer compliance) */
    TD_CHAIN = 1, /* Roller/silent timing chain (stiffer, oil-damped)         */
    TD_GEAR  = 2  /* Direct timing gear train (highest stiffness, backlash)   */
} TimingDriveType;

typedef struct {
    TimingDriveType type;
    int32_t         z_crank;              /* crank sprocket/gear teeth (e.g. 24) */
    int32_t         z_cam;                /* cam sprocket/gear teeth (e.g. 48)   */
    int32_t         fault_jumped_teeth;   /* static jumped teeth (+retard/-adv)  */
    int32_t         fault_tensioner_fail; /* 1 = tensioner collapsed             */
    int32_t         fault_snapped;        /* 1 = belt/chain snapped              */

    double          pitch_m;              /* m, tooth/chain pitch (e.g. 0.008 m) */
    double          tensioner_preload_N;  /* N, static tensioner preload         */
    double          k_drive_Nm_rad;       /* N*m/rad, drive stiffness at cam     */
    double          c_drive_Nms_rad;      /* N*m*s/rad, drive damping at cam     */
    double          J_cam_kgm2;           /* kg*m^2, camshaft + sprocket inertia */
    double          mu_retention;         /* -, tooth engagement retention coeff */
    double          backlash_rad;         /* rad, gear/chain lash at cam         */

    /* Derived geometry & limits (computed by core_td_validate) */
    double          ratio;                /* -, z_cam / z_crank (2.0 for 4-strk) */
    double          r_crank_m;            /* m, crank sprocket pitch radius      */
    double          r_cam_m;              /* m, cam sprocket pitch radius        */
    double          tau_jump_limit_Nm;    /* N*m, cam torque limit before jump   */
} TimingDriveCfg;

typedef struct {
    TimingDriveCfg cfg;
    double         theta_cam_rad;         /* rad, actual camshaft angle          */
    double         omega_cam_rads;        /* rad/s, actual camshaft speed        */
    double         phase_error_crank_deg; /* deg, timing error in crank degrees  */
    double         tau_drive_Nm;          /* N*m, torque transmitted to cam      */
    double         P_loss_W;              /* W, drive damping/slip heat loss     */
    int32_t        jumped_teeth_accum;    /* dynamic jumped teeth counter        */
    int32_t        slip_flag;             /* 1 if slipping, jumped, or snapped   */
} TimingDriveState;

void core_td_init_default(TimingDriveState *st, TimingDriveType type);
int  core_td_validate(TimingDriveCfg *cfg);
void core_td_reset(TimingDriveState *st, double theta_crank_rad, double omega_crank_rads);
void core_td_step(TimingDriveState *st, double theta_crank_rad, double omega_crank_rads,
                  double tau_cam_load_Nm, double dt);

#endif /* CORE_TIMING_DRIVE_H */
