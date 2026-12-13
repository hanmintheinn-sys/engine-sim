#ifndef CORE_FLYWHEEL_STARTER_H
#define CORE_FLYWHEEL_STARTER_H

#include <stdint.h>

typedef struct {
    /* Editable flywheel geometry & ring gear */
    double  outer_diameter_m;   /* m, flywheel disc OD                       */
    double  inner_diameter_m;   /* m, crank flange inner bore                */
    double  thickness_m;        /* m, effective disc thickness               */
    double  ring_gear_width_m;  /* m, starter ring gear axial face width     */
    double  ring_gear_depth_m;  /* m, ring gear radial rim thickness         */
    double  rho_steel;          /* kg/m^3, cast iron/steel (~7200..7850)     */
    double  mass_override_kg;   /* kg, if > 0 overrides computed mass        */
    int32_t ring_gear_teeth;    /* Z_ring (e.g. 110..168, default 132)       */
    int32_t _pad0;

    /* Derived mechanical properties */
    double  mass_kg;            /* kg, total flywheel + ring gear mass       */
    double  J_flywheel_kgm2;    /* kg*m^2, rotational inertia                */
} FlywheelCfg;

typedef struct {
    /* Editable starter motor & pinion parameters */
    int32_t pinion_teeth;        /* Z_pinion (e.g. 9..12, default 10)        */
    int32_t _pad0;
    double  gear_eff;            /* -, pinion-to-ring mesh efficiency (~0.85)*/
    double  R_armature_ohm;      /* Ohm, motor winding + brush resistance    */
    double  R_batt_internal_ohm; /* Ohm, battery + cable + solenoid drop     */
    double  k_t_Nm_per_A;        /* N*m/A, motor torque constant             */
    double  k_e_V_per_rads;      /* V/(rad/s), motor back-EMF constant       */
    double  I_no_load_A;         /* A, internal motor friction/iron loss     */
    double  v_solenoid_min_V;    /* V, minimum voltage to engage Bendix      */
} StarterMotorCfg;

typedef struct {
    int32_t engaged;             /* 1 if solenoid engaged                    */
    int32_t overrunning;         /* 1 if Bendix one-way clutch freewheeling  */
    double  gear_ratio;          /* -, Z_ring / Z_pinion                     */
    double  omega_motor_rads;    /* rad/s, starter armature angular speed    */
    double  I_motor_A;           /* A, electrical current draw               */
    double  v_term_V;            /* V, terminal voltage under cranking load  */
    double  tau_crank_Nm;        /* N*m, torque delivered to crankshaft      */
    double  P_elec_W;            /* W, electrical power drawn from battery   */
} StarterMotorOut;

void core_flywheel_init_default(FlywheelCfg *fw);
int  core_flywheel_validate(FlywheelCfg *fw);

void core_starter_init_default(StarterMotorCfg *st);
int  core_starter_validate(const StarterMotorCfg *st);

void core_starter_eval(const FlywheelCfg *fw, const StarterMotorCfg *st,
                       int starter_cmd, double v_batt_ocv,
                       double omega_crank_rads, StarterMotorOut *out);

#endif /* CORE_FLYWHEEL_STARTER_H */
