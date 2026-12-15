#ifndef CORE_ENGINE_PROFILE_H
#define CORE_ENGINE_PROFILE_H

#include "core_types.h"
#include "core_kin.h"
#include "core_valve_kin.h"
#include "core_ecu.h"
#include "core_ecu_control.h"
#include "core_balance_mount.h"
#include "core_block_head.h"
#include "core_pipe1d.h"

/* ============================================================================
 * Universal Engine Profile ABI (ENGINE_SPEC_SCHEMA.json -> Static C99 POD)
 * Strict SI Units | Explicit 8-Byte Alignment | Zero Dynamic Allocation
 * ============================================================================ */

#define ENGINE_PROFILE_MAGIC        0x484D5032u /* 'HMP2' */
#define ENGINE_PROFILE_ABI_VERSION  1u

#define ENGINE_PROFILE_FLAG_BUILTIN (1u << 0)

#define ENGINE_PROFILE_ID_MAX       64
#define ENGINE_PROFILE_NAME_MAX     128
#define ENGINE_LAYOUT_CUSTOM        10

typedef enum {
    EP_FUEL_KIND_GASOLINE = 0,
    EP_FUEL_KIND_DIESEL   = 1,
    EP_FUEL_KIND_E85      = 2,
    EP_FUEL_KIND_IC8H18   = 3,
    EP_FUEL_KIND_NC7H16   = 4
} EngineProfileFuelKind;

typedef enum {
    EP_THERMO_NASA7_9SPECIES  = 0,
    EP_THERMO_VARIABLE_CV_AIR = 1
} EngineProfileThermoModel;

typedef enum {
    EP_HT_WOSCHNI   = 0,
    EP_HT_HOHENBERG = 1,
    EP_HT_NONE      = 2
} EngineProfileHtModel;

typedef enum {
    EP_ID_NONE         = 0,
    EP_ID_DOUAUD_EYZAT = 1,
    EP_ID_WOLFER       = 2,
    EP_ID_ARRHENIUS    = 3
} EngineProfileIdModel;

typedef enum {
    EP_ERR_NONE              = 0,
    EP_ERR_NULL              = 1,
    EP_ERR_MAGIC             = 2,
    EP_ERR_ABI_VERSION       = 3,
    EP_ERR_STRUCT_SIZE       = 4,
    EP_ERR_T_INIT            = 5,
    EP_ERR_LAYOUT_TYPE       = 6,
    EP_ERR_N_CYL             = 7,
    EP_ERR_N_PINS            = 8,
    EP_ERR_N_STROKES         = 9,
    EP_ERR_N_CW              = 10,
    EP_ERR_BORE_PITCH        = 11,
    EP_ERR_CYL_PIN_ID        = 12,
    EP_ERR_FIRING_ORDER      = 13,
    EP_ERR_CYL_PHASE         = 14,
    EP_ERR_CYL_Z_POS         = 15,
    EP_ERR_CW                = 16,
    EP_ERR_BORE_STROKE       = 17,
    EP_ERR_CONROD_GEOM       = 18,
    EP_ERR_COMPRESSION_RATIO = 19,
    EP_ERR_MASS_INERTIA      = 20,
    EP_ERR_PISTON_RINGS      = 21,
    EP_ERR_JOURNALS          = 22,
    EP_ERR_FLYWHEEL          = 23,
    EP_ERR_VALVETRAIN_ENUM   = 24,
    EP_ERR_VALVE_COUNT_DIAM  = 25,
    EP_ERR_VALVE_SPRING      = 26,
    EP_ERR_CAM_LOBE          = 27,
    EP_ERR_TIMING_DRIVE      = 28,
    EP_ERR_GAS_PATH_ENUM     = 29,
    EP_ERR_THROTTLE_PLENUM   = 30,
    EP_ERR_RUNNER_1D         = 31,
    EP_ERR_FUEL_ENUM         = 32,
    EP_ERR_FUEL_PROPS        = 33,
    EP_ERR_COMBUSTION_WIEBE  = 34,
    EP_ERR_TURBO             = 35,
    EP_ERR_COOLING_LUBE      = 36,
    EP_ERR_BALANCER          = 37,
    EP_ERR_MOUNTS            = 38,
    EP_ERR_TRIGGER_WHEEL     = 39,
    EP_ERR_ELECTRICAL        = 40,
    EP_ERR_HARNESS           = 41,
    EP_ERR_ECU_BINS          = 42,
    EP_ERR_ECU_AXES          = 43,
    EP_ERR_ECU_MAPS          = 44,
    EP_ERR_ECU_LIMITS        = 45
} EngineProfileErrField;

typedef struct {
    /* --- Block 0: ABI Header & Identity (240 B) --- */
    uint32_t magic;
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t profile_flags;
    uint8_t  spec_sha256[32];
    char     engine_id[ENGINE_PROFILE_ID_MAX];
    char     engine_name[ENGINE_PROFILE_NAME_MAX];

    /* --- Block 1: Integer Configuration Fields (84 x 4 B = 336 B) --- */
    int32_t  layout_type;
    int32_t  n_cyl;
    int32_t  n_pins;
    int32_t  n_strokes;
    int32_t  n_cw;
    int32_t  flywheel_ring_gear_teeth;
    int32_t  cyl_pin_id[KIN_MAX_CYL];
    int32_t  firing_order[KIN_MAX_CYL];

    int32_t  vt_arch;
    int32_t  vt_follower;
    int32_t  n_in_valves;
    int32_t  n_ex_valves;
    int32_t  td_type;
    int32_t  td_z_crank;
    int32_t  td_z_cam;

    int32_t  enable_1d_euler;
    int32_t  throttle_type;
    int32_t  idle_sys_type;
    int32_t  max_substeps;
    int32_t  in_runner_n_cells;
    int32_t  in_runner_enable_friction;
    int32_t  in_runner_enable_wall_ht;
    int32_t  ex_runner_n_cells;
    int32_t  ex_runner_enable_friction;
    int32_t  ex_runner_enable_wall_ht;

    int32_t  fuel_mode;
    int32_t  fuel_kind;
    int32_t  thermo_model;
    int32_t  ht_model;
    int32_t  id_model;
    int32_t  has_dpf;

    int32_t  turbo_enabled;
    int32_t  block_material;
    int32_t  head_material;
    int32_t  coolant_pump_drive;
    int32_t  oil_grade;
    int32_t  oil_pump_drive;

    int32_t  balancer_mode;
    int32_t  balancer_enabled;
    int32_t  n_mounts;

    int32_t  ckp_n_teeth;
    int32_t  ckp_n_missing;
    int32_t  ckp_n_extra;
    int32_t  ckp_sensor_type;
    int32_t  cmp_n_teeth;
    int32_t  cmp_n_missing;
    int32_t  cmp_sensor_type;
    int32_t  batt_n_series;
    int32_t  batt_n_parallel;
    uint32_t differential_sens_mask;

    int32_t  ecu_n_rpm_bins;
    int32_t  ecu_n_load_bins;
    int32_t  ecu_n_vbat_bins;
    int32_t  _pad_int0;

    /* --- Block 2: Double-Precision Physics & Calibration Fields (862 x 8 B = 6896 B) --- */
    double   t_init_K;

    double   bore_pitch_m;
    double   cyl_bank_angle_rad[KIN_MAX_CYL];
    double   cyl_pin_phase_rad[KIN_MAX_CYL];
    double   cyl_fire_offset_rad[KIN_MAX_CYL];
    double   cyl_z_pos_m[KIN_MAX_CYL];
    double   cw_mr_kgm[KIN_MAX_CW];
    double   cw_phase_rad[KIN_MAX_CW];
    double   cw_z_pos_m[KIN_MAX_CW];

    double   bore_m;
    double   stroke_m;
    double   conrod_length_m;
    double   wrist_pin_offset_m;
    double   compression_ratio;
    double   piston_mass_kg;
    double   rod_mass_kg;
    double   rod_com_ratio;
    double   crank_inertia_kgm2;
    double   piston_skirt_cold_diam_m;
    double   piston_cte_per_K;
    double   ring_end_gap_m;
    double   ring_tension_N;
    double   d_main_m;
    double   l_main_m;
    double   c_main_m;
    double   d_rod_m;
    double   l_rod_m;
    double   c_rod_m;
    double   flywheel_outer_diam_m;
    double   flywheel_mass_kg;
    double   flywheel_inertia_kgm2;

    double   lsa_deg;
    double   cant_angle_deg;
    double   d_in_valve_m;
    double   d_ex_valve_m;
    double   valve_discharge_coeff;
    double   spring_preload_N;
    double   spring_rate_Nm;
    double   effective_mass_kg;
    double   recess_clearance_m;
    double   in_base_circle_radius_m;
    double   in_lobe_lift_m;
    double   in_open_crank_deg;
    double   in_dur_crank_deg;
    double   in_vvt_phase_deg;
    double   in_rocker_ratio;
    double   ex_base_circle_radius_m;
    double   ex_lobe_lift_m;
    double   ex_open_crank_deg;
    double   ex_dur_crank_deg;
    double   ex_vvt_phase_deg;
    double   ex_rocker_ratio;
    double   td_k_drive_Nm_rad;
    double   td_c_drive_Nms_rad;
    double   td_j_cam_kgm2;
    double   td_backlash_rad;

    double   throttle_diam_m;
    double   throttle_cd;
    double   intake_plenum_vol_m3;
    double   exhaust_plenum_vol_m3;
    double   cfl_target;
    double   in_runner_length_m;
    double   in_runner_diam_m;
    double   in_runner_roughness_m;
    double   in_runner_wall_temp_K;
    double   ex_runner_length_m;
    double   ex_runner_diam_m;
    double   ex_runner_roughness_m;
    double   ex_runner_wall_temp_K;

    double   afr_stoich;
    double   lhv_j_kg;
    double   ron;
    double   fuel_density_kg_m3;
    double   bulk_modulus_pa;
    double   p_inj_min_pa;
    double   p_inj_max_pa;
    double   p_rail_ref_pa;
    double   inj_flow_ref_kgs;
    double   rail_vol_m3;
    double   tau_rail_s;
    double   wall_wetting_x;
    double   wall_wetting_tau_s;
    double   wiebe_a;
    double   wiebe_m;
    double   si_ign_delay_deg;
    double   si_burn_dur_deg;
    double   ci_premix_dur_deg;
    double   ci_diff_dur_deg;
    double   ci_diff_m;
    double   comb_eff;
    double   phi_smoke_limit;
    double   phi_rich_clamp;

    double   j_turbo_kgm2;
    double   a_turb_eff_m2;
    double   a_wg_max_m2;
    double   eta_turb;
    double   eta_comp;
    double   eta_intercooler;
    double   omega_pr_ref_rads;
    double   omega_max_rads;
    double   pr_comp_max;
    double   p_wg_crack_pa;
    double   p_wg_full_pa;
    double   p_overboost_pa;
    double   a_egr_max_m2;

    double   vol_block_metal_m3;
    double   vol_head_metal_m3;
    double   m_internals_kg;
    double   thermostat_crack_K;
    double   thermostat_full_K;
    double   p_cap_gauge_pa;
    double   t_overheat_K;
    double   oil_relief_crack_pa;
    double   oil_min_diag_pa;

    double   bal_speed_ratio;
    double   bal_mr_per_weight_kgm;
    double   bal_phase_base_rad;
    double   bal_z_arm_m;
    double   m_static_kg;
    double   cg0_m[3];
    double   inertia_principal_kgm2[3];
    double   mount_pos_m[BM_MAX_MOUNTS][3];
    double   mount_stiffness_nm[BM_MAX_MOUNTS][3];
    double   mount_damping_nsm[BM_MAX_MOUNTS][3];

    double   ckp_tdc_offset_deg;
    double   ckp_airgap_m;
    double   ckp_outer_diam_m;
    double   cmp_ref_rise_deg;
    double   cmp_corr_tol_deg;
    double   cmp_tdc_offset_deg;
    double   batt_cell_capacity_C;
    double   batt_r_cell_ref_Ohm;
    double   starter_gear_ratio;
    double   starter_kt_Nm_per_A;
    double   starter_ke_Vs_per_rad;
    double   starter_r_armature_Ohm;
    double   alt_belt_ratio;
    double   alt_i_max_A;
    double   alt_v_set_ref_V;
    double   gnd_strap_length_m;
    double   gnd_strap_area_m2;

    double   rpm_axis[ECUC_MAX_RPM_BINS];
    double   load_axis_pa[ECUC_MAX_LOAD_BINS];
    double   ve_map[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS];
    double   ign_adv_map_deg[ECUC_MAX_LOAD_BINS][ECUC_MAX_RPM_BINS];
    double   vbat_axis_V[ECUC_MAX_VBAT_BINS];
    double   dwell_table_s[ECUC_MAX_VBAT_BINS];
    double   inj_dead_table_s[ECUC_MAX_VBAT_BINS];
    double   idle_rpm_warm;
    double   idle_rpm_cold;
    double   rpm_rev_limit;
    double   rpm_rev_hyst;
    double   p_boost_target_max_pa;
    double   p_rail_target_min_pa;
    double   p_rail_target_max_pa;
    double   limp_rpm_limit;
    double   limp_etc_max;
    double   limp_boost_max_pa;
    double   limp_rail_max_pa;
} EngineProfilePOD;

CORE_STATIC_ASSERT(sizeof(EngineProfilePOD) == 7472u, "EngineProfilePOD exact ABI size");
CORE_STATIC_ASSERT(sizeof(EngineProfilePOD) % sizeof(double) == 0, "EngineProfilePOD stride");
CORE_STATIC_ASSERT(CORE_ALIGNOF(EngineProfilePOD) == CORE_ALIGNOF(double), "EngineProfilePOD align");
CORE_STATIC_ASSERT(offsetof(EngineProfilePOD, layout_type) == 240u, "EngineProfilePOD Block 1 offset");
CORE_STATIC_ASSERT(offsetof(EngineProfilePOD, t_init_K) == 576u, "EngineProfilePOD Block 2 offset");

void core_profile_init_builtin(EngineProfilePOD *pod, int layout, int is_diesel);
int  core_profile_validate(const EngineProfilePOD *pod, int32_t *out_err_field);

#endif /* CORE_ENGINE_PROFILE_H */
