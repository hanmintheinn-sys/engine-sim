/**
 * engine_spec_loader.js — Host-Side Zero-Dependency Engine Spec Validator & C99 POD Lowerer
 *
 * Parses and validates HM TECH ENGINE_SPEC_SCHEMA.json (hmtech.engine_spec.v1.1)
 * strictly at host init-time (NEVER in C99), computes deterministic canonical SHA-256,
 * and lowers valid specs into exact little-endian EngineProfilePOD bytes (7472 B).
 *
 * ZERO silent clamping: any out-of-range or physically inconsistent field throws
 * EngineSpecValidationError (mapped to SIM_ERR_CONFIG).
 */

export const ENGINE_SPEC_SCHEMA_VERSION = 'hmtech.engine_spec.v1.1';
export const ENGINE_PROFILE_MAGIC = 0x484D5032; // 'HMP2'
export const ENGINE_PROFILE_ABI_VERSION = 1;
export const ENGINE_PROFILE_POD_SIZE = 7472;
export const SIM_ERR_CONFIG = (1 << 25);

export const LAYOUT_ENUM = Object.freeze({
  '1CYL': 0, I2: 1, V2: 2, I3: 3, I4: 4, V4: 5, I5: 6, I6: 7, V6: 8, V8: 9, CUSTOM: 10,
});
export const VT_ARCH_ENUM = Object.freeze({ OHV_INBLOCK: 0, SOHC: 1, DOHC: 2 });
export const VT_FOLLOWER_ENUM = Object.freeze({ FLAT: 0, ROLLER: 1, BUCKET: 2 });
export const TD_TYPE_ENUM = Object.freeze({ BELT: 0, CHAIN: 1, GEAR: 2 });
export const THROTTLE_TYPE_ENUM = Object.freeze({ CABLE: 0, ETC: 1, CARB_SLIDE: 2, DIESEL_NONE: 3 });
export const IDLE_SYS_ENUM = Object.freeze({
  NONE_ETC: 0, IACV_STEPPER: 1, IACV_PWM_ROTARY: 2, WAX_THERMO: 3, AIR_SCREW: 4,
});
export const FUEL_MODE_ENUM = Object.freeze({
  SI_PFI: 0, CRDI_DIESEL: 1, SI_GDI: 2, CI_VE_ROTARY: 3, CI_INLINE_PUMP: 4, CI_PDE_EUI: 5,
});
export const FUEL_KIND_ENUM = Object.freeze({
  GASOLINE: 0, DIESEL: 1, E85: 2, IC8H18: 3, NC7H16: 4,
});
export const THERMO_MODEL_ENUM = Object.freeze({ NASA7_9SPECIES: 0, VARIABLE_CV_AIR: 1 });
export const HT_MODEL_ENUM = Object.freeze({ WOSCHNI: 0, HOHENBERG: 1, NONE: 2 });
export const ID_MODEL_ENUM = Object.freeze({ NONE: 0, DOUAUD_EYZAT: 1, WOLFER: 2, ARRHENIUS: 3 });
export const MATERIAL_ENUM = Object.freeze({
  CAST_IRON: 0, ALUMINUM_356: 1, CGI_IRON: 2, BILLET_6061: 3,
});
export const COOL_PUMP_ENUM = Object.freeze({ BELT: 0, TIMING_BELT: 1, GEAR: 2, ELECTRIC: 3 });
export const OIL_GRADE_ENUM = Object.freeze({ SAE_0W20: 0, SAE_5W30: 1, SAE_10W40: 2, SAE_15W50: 3 });
export const OIL_PUMP_ENUM = Object.freeze({
  CRANK_DIRECT: 0, CHAIN: 1, GEAR: 2, CAM_SHAFT: 3, ELECTRIC: 4,
});
export const BALANCER_MODE_ENUM = Object.freeze({
  NONE: 0, '2X_TWIN': 1, '1X_COUPLE': 2, '1X_FORCE': 3,
});
export const SENSOR_TYPE_ENUM = Object.freeze({ VR: 0, HALL: 1 });
export const HARNESS_PIN_BITS = Object.freeze({
  CKP: 0, CMP: 1, MAP: 2, TPS1: 3, TPS2: 4, CLT: 5, IAT: 6, O2: 7, KNOCK: 8, VBATT: 9,
  OIL_P: 10, RAIL_P: 11, BOOST_P: 12, APP1: 13, APP2: 14,
});

export const ENGINE_PROFILE_ERR_NAMES = Object.freeze({
  0: 'NONE',
  1: 'NULL_POINTER',
  2: 'ABI_MAGIC',
  3: 'ABI_VERSION',
  4: 'STRUCT_SIZE',
  5: 'T_INIT_K',
  6: 'layout.layoutType',
  7: 'layout.nCylinders',
  8: 'layout.nPins',
  9: 'layout.nStrokes',
  10: 'layout.counterweights',
  11: 'layout.borePitchM',
  12: 'layout.cylinders[].pinId',
  13: 'layout.firingOrder',
  14: 'layout.cylinders[].phase',
  15: 'layout.cylinders[].zPosM',
  16: 'layout.counterweights[]',
  17: 'crankConrodPiston.boreStroke',
  18: 'crankConrodPiston.conrodGeom',
  19: 'crankConrodPiston.compressionRatio',
  20: 'crankConrodPiston.massInertia',
  21: 'crankConrodPiston.pistonRings',
  22: 'crankConrodPiston.journals',
  23: 'crankConrodPiston.flywheel',
  24: 'valvetrain.enums',
  25: 'valvetrain.valveCountDiam',
  26: 'valvetrain.spring',
  27: 'valvetrain.camLobe',
  28: 'valvetrain.timingDrive',
  29: 'gasPath1D.enums',
  30: 'gasPath1D.throttlePlenum',
  31: 'gasPath1D.runners1D',
  32: 'combustionAndFuel.enums',
  33: 'combustionAndFuel.fuelProps',
  34: 'combustionAndFuel.wiebeCombustion',
  35: 'turboWastegate',
  36: 'coolingAndLubrication',
  37: 'balanceAndMounts.balancer',
  38: 'balanceAndMounts.mounts',
  39: 'electricalAndSensors.triggerWheel',
  40: 'electricalAndSensors.powertrain',
  41: 'electricalAndSensors.harness',
  42: 'ecuCalibration.binCounts',
  43: 'ecuCalibration.axes',
  44: 'ecuCalibration.maps',
  45: 'ecuCalibration.limits',
});

/**
 * Canonical C99 EngineProfilePOD memory layout descriptor.
 * Every offset matches `offsetof(EngineProfilePOD, field)` in `src/core_engine_profile.h`
 * (`sizeof(EngineProfilePOD) == 7472`, explicit 8-byte alignment).
 */
export const ENGINE_PROFILE_POD_LAYOUT = Object.freeze({
  structSize: 7472,
  fields: Object.freeze([
    { name: 'magic', type: 'u32', offset: 0, bytes: 4 },
    { name: 'abi_version', type: 'u32', offset: 4, bytes: 4 },
    { name: 'struct_size', type: 'u32', offset: 8, bytes: 4 },
    { name: 'profile_flags', type: 'u32', offset: 12, bytes: 4 },
    { name: 'spec_sha256', type: 'u8[]', offset: 16, bytes: 32, len: 32 },
    { name: 'engine_id', type: 'cstr', offset: 48, bytes: 64, len: 64 },
    { name: 'engine_name', type: 'cstr', offset: 112, bytes: 128, len: 128 },

    { name: 'layout_type', type: 'i32', offset: 240, bytes: 4 },
    { name: 'n_cyl', type: 'i32', offset: 244, bytes: 4 },
    { name: 'n_pins', type: 'i32', offset: 248, bytes: 4 },
    { name: 'n_strokes', type: 'i32', offset: 252, bytes: 4 },
    { name: 'n_cw', type: 'i32', offset: 256, bytes: 4 },
    { name: 'flywheel_ring_gear_teeth', type: 'i32', offset: 260, bytes: 4 },
    { name: 'cyl_pin_id', type: 'i32[]', offset: 264, bytes: 64, len: 16 },
    { name: 'firing_order', type: 'i32[]', offset: 328, bytes: 64, len: 16 },

    { name: 'vt_arch', type: 'i32', offset: 392, bytes: 4 },
    { name: 'vt_follower', type: 'i32', offset: 396, bytes: 4 },
    { name: 'n_in_valves', type: 'i32', offset: 400, bytes: 4 },
    { name: 'n_ex_valves', type: 'i32', offset: 404, bytes: 4 },
    { name: 'td_type', type: 'i32', offset: 408, bytes: 4 },
    { name: 'td_z_crank', type: 'i32', offset: 412, bytes: 4 },
    { name: 'td_z_cam', type: 'i32', offset: 416, bytes: 4 },

    { name: 'enable_1d_euler', type: 'i32', offset: 420, bytes: 4 },
    { name: 'throttle_type', type: 'i32', offset: 424, bytes: 4 },
    { name: 'idle_sys_type', type: 'i32', offset: 428, bytes: 4 },
    { name: 'max_substeps', type: 'i32', offset: 432, bytes: 4 },
    { name: 'in_runner_n_cells', type: 'i32', offset: 436, bytes: 4 },
    { name: 'in_runner_enable_friction', type: 'i32', offset: 440, bytes: 4 },
    { name: 'in_runner_enable_wall_ht', type: 'i32', offset: 444, bytes: 4 },
    { name: 'ex_runner_n_cells', type: 'i32', offset: 448, bytes: 4 },
    { name: 'ex_runner_enable_friction', type: 'i32', offset: 452, bytes: 4 },
    { name: 'ex_runner_enable_wall_ht', type: 'i32', offset: 456, bytes: 4 },

    { name: 'fuel_mode', type: 'i32', offset: 460, bytes: 4 },
    { name: 'fuel_kind', type: 'i32', offset: 464, bytes: 4 },
    { name: 'thermo_model', type: 'i32', offset: 468, bytes: 4 },
    { name: 'ht_model', type: 'i32', offset: 472, bytes: 4 },
    { name: 'id_model', type: 'i32', offset: 476, bytes: 4 },
    { name: 'has_dpf', type: 'i32', offset: 480, bytes: 4 },

    { name: 'turbo_enabled', type: 'i32', offset: 484, bytes: 4 },
    { name: 'block_material', type: 'i32', offset: 488, bytes: 4 },
    { name: 'head_material', type: 'i32', offset: 492, bytes: 4 },
    { name: 'coolant_pump_drive', type: 'i32', offset: 496, bytes: 4 },
    { name: 'oil_grade', type: 'i32', offset: 500, bytes: 4 },
    { name: 'oil_pump_drive', type: 'i32', offset: 504, bytes: 4 },

    { name: 'balancer_mode', type: 'i32', offset: 508, bytes: 4 },
    { name: 'balancer_enabled', type: 'i32', offset: 512, bytes: 4 },
    { name: 'n_mounts', type: 'i32', offset: 516, bytes: 4 },

    { name: 'ckp_n_teeth', type: 'i32', offset: 520, bytes: 4 },
    { name: 'ckp_n_missing', type: 'i32', offset: 524, bytes: 4 },
    { name: 'ckp_n_extra', type: 'i32', offset: 528, bytes: 4 },
    { name: 'ckp_sensor_type', type: 'i32', offset: 532, bytes: 4 },
    { name: 'cmp_n_teeth', type: 'i32', offset: 536, bytes: 4 },
    { name: 'cmp_n_missing', type: 'i32', offset: 540, bytes: 4 },
    { name: 'cmp_sensor_type', type: 'i32', offset: 544, bytes: 4 },
    { name: 'batt_n_series', type: 'i32', offset: 548, bytes: 4 },
    { name: 'batt_n_parallel', type: 'i32', offset: 552, bytes: 4 },
    { name: 'differential_sens_mask', type: 'u32', offset: 556, bytes: 4 },

    { name: 'ecu_n_rpm_bins', type: 'i32', offset: 560, bytes: 4 },
    { name: 'ecu_n_load_bins', type: 'i32', offset: 564, bytes: 4 },
    { name: 'ecu_n_vbat_bins', type: 'i32', offset: 568, bytes: 4 },
    { name: '_pad_int0', type: 'i32', offset: 572, bytes: 4 },

    { name: 't_init_K', type: 'f64', offset: 576, bytes: 8 },
    { name: 'bore_pitch_m', type: 'f64', offset: 584, bytes: 8 },
    { name: 'cyl_bank_angle_rad', type: 'f64[]', offset: 592, bytes: 128, len: 16 },
    { name: 'cyl_pin_phase_rad', type: 'f64[]', offset: 720, bytes: 128, len: 16 },
    { name: 'cyl_fire_offset_rad', type: 'f64[]', offset: 848, bytes: 128, len: 16 },
    { name: 'cyl_z_pos_m', type: 'f64[]', offset: 976, bytes: 128, len: 16 },
    { name: 'cw_mr_kgm', type: 'f64[]', offset: 1104, bytes: 128, len: 16 },
    { name: 'cw_phase_rad', type: 'f64[]', offset: 1232, bytes: 128, len: 16 },
    { name: 'cw_z_pos_m', type: 'f64[]', offset: 1360, bytes: 128, len: 16 },

    { name: 'bore_m', type: 'f64', offset: 1488, bytes: 8 },
    { name: 'stroke_m', type: 'f64', offset: 1496, bytes: 8 },
    { name: 'conrod_length_m', type: 'f64', offset: 1504, bytes: 8 },
    { name: 'wrist_pin_offset_m', type: 'f64', offset: 1512, bytes: 8 },
    { name: 'compression_ratio', type: 'f64', offset: 1520, bytes: 8 },
    { name: 'piston_mass_kg', type: 'f64', offset: 1528, bytes: 8 },
    { name: 'rod_mass_kg', type: 'f64', offset: 1536, bytes: 8 },
    { name: 'rod_com_ratio', type: 'f64', offset: 1544, bytes: 8 },
    { name: 'crank_inertia_kgm2', type: 'f64', offset: 1552, bytes: 8 },
    { name: 'piston_skirt_cold_diam_m', type: 'f64', offset: 1560, bytes: 8 },
    { name: 'piston_cte_per_K', type: 'f64', offset: 1568, bytes: 8 },
    { name: 'ring_end_gap_m', type: 'f64', offset: 1576, bytes: 8 },
    { name: 'ring_tension_N', type: 'f64', offset: 1584, bytes: 8 },
    { name: 'd_main_m', type: 'f64', offset: 1592, bytes: 8 },
    { name: 'l_main_m', type: 'f64', offset: 1600, bytes: 8 },
    { name: 'c_main_m', type: 'f64', offset: 1608, bytes: 8 },
    { name: 'd_rod_m', type: 'f64', offset: 1616, bytes: 8 },
    { name: 'l_rod_m', type: 'f64', offset: 1624, bytes: 8 },
    { name: 'c_rod_m', type: 'f64', offset: 1632, bytes: 8 },
    { name: 'flywheel_outer_diam_m', type: 'f64', offset: 1640, bytes: 8 },
    { name: 'flywheel_mass_kg', type: 'f64', offset: 1648, bytes: 8 },
    { name: 'flywheel_inertia_kgm2', type: 'f64', offset: 1656, bytes: 8 },

    { name: 'lsa_deg', type: 'f64', offset: 1664, bytes: 8 },
    { name: 'cant_angle_deg', type: 'f64', offset: 1672, bytes: 8 },
    { name: 'd_in_valve_m', type: 'f64', offset: 1680, bytes: 8 },
    { name: 'd_ex_valve_m', type: 'f64', offset: 1688, bytes: 8 },
    { name: 'valve_discharge_coeff', type: 'f64', offset: 1696, bytes: 8 },
    { name: 'spring_preload_N', type: 'f64', offset: 1704, bytes: 8 },
    { name: 'spring_rate_Nm', type: 'f64', offset: 1712, bytes: 8 },
    { name: 'effective_mass_kg', type: 'f64', offset: 1720, bytes: 8 },
    { name: 'recess_clearance_m', type: 'f64', offset: 1728, bytes: 8 },
    { name: 'in_base_circle_radius_m', type: 'f64', offset: 1736, bytes: 8 },
    { name: 'in_lobe_lift_m', type: 'f64', offset: 1744, bytes: 8 },
    { name: 'in_open_crank_deg', type: 'f64', offset: 1752, bytes: 8 },
    { name: 'in_dur_crank_deg', type: 'f64', offset: 1760, bytes: 8 },
    { name: 'in_vvt_phase_deg', type: 'f64', offset: 1768, bytes: 8 },
    { name: 'in_rocker_ratio', type: 'f64', offset: 1776, bytes: 8 },
    { name: 'ex_base_circle_radius_m', type: 'f64', offset: 1784, bytes: 8 },
    { name: 'ex_lobe_lift_m', type: 'f64', offset: 1792, bytes: 8 },
    { name: 'ex_open_crank_deg', type: 'f64', offset: 1800, bytes: 8 },
    { name: 'ex_dur_crank_deg', type: 'f64', offset: 1808, bytes: 8 },
    { name: 'ex_vvt_phase_deg', type: 'f64', offset: 1816, bytes: 8 },
    { name: 'ex_rocker_ratio', type: 'f64', offset: 1824, bytes: 8 },
    { name: 'td_k_drive_Nm_rad', type: 'f64', offset: 1832, bytes: 8 },
    { name: 'td_c_drive_Nms_rad', type: 'f64', offset: 1840, bytes: 8 },
    { name: 'td_j_cam_kgm2', type: 'f64', offset: 1848, bytes: 8 },
    { name: 'td_backlash_rad', type: 'f64', offset: 1856, bytes: 8 },

    { name: 'throttle_diam_m', type: 'f64', offset: 1864, bytes: 8 },
    { name: 'throttle_cd', type: 'f64', offset: 1872, bytes: 8 },
    { name: 'intake_plenum_vol_m3', type: 'f64', offset: 1880, bytes: 8 },
    { name: 'exhaust_plenum_vol_m3', type: 'f64', offset: 1888, bytes: 8 },
    { name: 'cfl_target', type: 'f64', offset: 1896, bytes: 8 },
    { name: 'in_runner_length_m', type: 'f64', offset: 1904, bytes: 8 },
    { name: 'in_runner_diam_m', type: 'f64', offset: 1912, bytes: 8 },
    { name: 'in_runner_roughness_m', type: 'f64', offset: 1920, bytes: 8 },
    { name: 'in_runner_wall_temp_K', type: 'f64', offset: 1928, bytes: 8 },
    { name: 'ex_runner_length_m', type: 'f64', offset: 1936, bytes: 8 },
    { name: 'ex_runner_diam_m', type: 'f64', offset: 1944, bytes: 8 },
    { name: 'ex_runner_roughness_m', type: 'f64', offset: 1952, bytes: 8 },
    { name: 'ex_runner_wall_temp_K', type: 'f64', offset: 1960, bytes: 8 },

    { name: 'afr_stoich', type: 'f64', offset: 1968, bytes: 8 },
    { name: 'lhv_j_kg', type: 'f64', offset: 1976, bytes: 8 },
    { name: 'ron', type: 'f64', offset: 1984, bytes: 8 },
    { name: 'fuel_density_kg_m3', type: 'f64', offset: 1992, bytes: 8 },
    { name: 'bulk_modulus_pa', type: 'f64', offset: 2000, bytes: 8 },
    { name: 'p_inj_min_pa', type: 'f64', offset: 2008, bytes: 8 },
    { name: 'p_inj_max_pa', type: 'f64', offset: 2016, bytes: 8 },
    { name: 'p_rail_ref_pa', type: 'f64', offset: 2024, bytes: 8 },
    { name: 'inj_flow_ref_kgs', type: 'f64', offset: 2032, bytes: 8 },
    { name: 'rail_vol_m3', type: 'f64', offset: 2040, bytes: 8 },
    { name: 'tau_rail_s', type: 'f64', offset: 2048, bytes: 8 },
    { name: 'wall_wetting_x', type: 'f64', offset: 2056, bytes: 8 },
    { name: 'wall_wetting_tau_s', type: 'f64', offset: 2064, bytes: 8 },
    { name: 'wiebe_a', type: 'f64', offset: 2072, bytes: 8 },
    { name: 'wiebe_m', type: 'f64', offset: 2080, bytes: 8 },
    { name: 'si_ign_delay_deg', type: 'f64', offset: 2088, bytes: 8 },
    { name: 'si_burn_dur_deg', type: 'f64', offset: 2096, bytes: 8 },
    { name: 'ci_premix_dur_deg', type: 'f64', offset: 2104, bytes: 8 },
    { name: 'ci_diff_dur_deg', type: 'f64', offset: 2112, bytes: 8 },
    { name: 'ci_diff_m', type: 'f64', offset: 2120, bytes: 8 },
    { name: 'comb_eff', type: 'f64', offset: 2128, bytes: 8 },
    { name: 'phi_smoke_limit', type: 'f64', offset: 2136, bytes: 8 },
    { name: 'phi_rich_clamp', type: 'f64', offset: 2144, bytes: 8 },

    { name: 'j_turbo_kgm2', type: 'f64', offset: 2152, bytes: 8 },
    { name: 'a_turb_eff_m2', type: 'f64', offset: 2160, bytes: 8 },
    { name: 'a_wg_max_m2', type: 'f64', offset: 2168, bytes: 8 },
    { name: 'eta_turb', type: 'f64', offset: 2176, bytes: 8 },
    { name: 'eta_comp', type: 'f64', offset: 2184, bytes: 8 },
    { name: 'eta_intercooler', type: 'f64', offset: 2192, bytes: 8 },
    { name: 'omega_pr_ref_rads', type: 'f64', offset: 2200, bytes: 8 },
    { name: 'omega_max_rads', type: 'f64', offset: 2208, bytes: 8 },
    { name: 'pr_comp_max', type: 'f64', offset: 2216, bytes: 8 },
    { name: 'p_wg_crack_pa', type: 'f64', offset: 2224, bytes: 8 },
    { name: 'p_wg_full_pa', type: 'f64', offset: 2232, bytes: 8 },
    { name: 'p_overboost_pa', type: 'f64', offset: 2240, bytes: 8 },
    { name: 'a_egr_max_m2', type: 'f64', offset: 2248, bytes: 8 },

    { name: 'vol_block_metal_m3', type: 'f64', offset: 2256, bytes: 8 },
    { name: 'vol_head_metal_m3', type: 'f64', offset: 2264, bytes: 8 },
    { name: 'm_internals_kg', type: 'f64', offset: 2272, bytes: 8 },
    { name: 'thermostat_crack_K', type: 'f64', offset: 2280, bytes: 8 },
    { name: 'thermostat_full_K', type: 'f64', offset: 2288, bytes: 8 },
    { name: 'p_cap_gauge_pa', type: 'f64', offset: 2296, bytes: 8 },
    { name: 't_overheat_K', type: 'f64', offset: 2304, bytes: 8 },
    { name: 'oil_relief_crack_pa', type: 'f64', offset: 2312, bytes: 8 },
    { name: 'oil_min_diag_pa', type: 'f64', offset: 2320, bytes: 8 },

    { name: 'bal_speed_ratio', type: 'f64', offset: 2328, bytes: 8 },
    { name: 'bal_mr_per_weight_kgm', type: 'f64', offset: 2336, bytes: 8 },
    { name: 'bal_phase_base_rad', type: 'f64', offset: 2344, bytes: 8 },
    { name: 'bal_z_arm_m', type: 'f64', offset: 2352, bytes: 8 },
    { name: 'm_static_kg', type: 'f64', offset: 2360, bytes: 8 },
    { name: 'cg0_m', type: 'f64[]', offset: 2368, bytes: 24, len: 3 },
    { name: 'inertia_principal_kgm2', type: 'f64[]', offset: 2392, bytes: 24, len: 3 },
    { name: 'mount_pos_m', type: 'f64[][]', offset: 2416, bytes: 96, rows: 4, cols: 3 },
    { name: 'mount_stiffness_nm', type: 'f64[][]', offset: 2512, bytes: 96, rows: 4, cols: 3 },
    { name: 'mount_damping_nsm', type: 'f64[][]', offset: 2608, bytes: 96, rows: 4, cols: 3 },

    { name: 'ckp_tdc_offset_deg', type: 'f64', offset: 2704, bytes: 8 },
    { name: 'ckp_airgap_m', type: 'f64', offset: 2712, bytes: 8 },
    { name: 'ckp_outer_diam_m', type: 'f64', offset: 2720, bytes: 8 },
    { name: 'cmp_ref_rise_deg', type: 'f64', offset: 2728, bytes: 8 },
    { name: 'cmp_corr_tol_deg', type: 'f64', offset: 2736, bytes: 8 },
    { name: 'cmp_tdc_offset_deg', type: 'f64', offset: 2744, bytes: 8 },
    { name: 'batt_cell_capacity_C', type: 'f64', offset: 2752, bytes: 8 },
    { name: 'batt_r_cell_ref_Ohm', type: 'f64', offset: 2760, bytes: 8 },
    { name: 'starter_gear_ratio', type: 'f64', offset: 2768, bytes: 8 },
    { name: 'starter_kt_Nm_per_A', type: 'f64', offset: 2776, bytes: 8 },
    { name: 'starter_ke_Vs_per_rad', type: 'f64', offset: 2784, bytes: 8 },
    { name: 'starter_r_armature_Ohm', type: 'f64', offset: 2792, bytes: 8 },
    { name: 'alt_belt_ratio', type: 'f64', offset: 2800, bytes: 8 },
    { name: 'alt_i_max_A', type: 'f64', offset: 2808, bytes: 8 },
    { name: 'alt_v_set_ref_V', type: 'f64', offset: 2816, bytes: 8 },
    { name: 'gnd_strap_length_m', type: 'f64', offset: 2824, bytes: 8 },
    { name: 'gnd_strap_area_m2', type: 'f64', offset: 2832, bytes: 8 },

    { name: 'rpm_axis', type: 'f64[]', offset: 2840, bytes: 128, len: 16 },
    { name: 'load_axis_pa', type: 'f64[]', offset: 2968, bytes: 128, len: 16 },
    { name: 've_map', type: 'f64[][]', offset: 3096, bytes: 2048, rows: 16, cols: 16 },
    { name: 'ign_adv_map_deg', type: 'f64[][]', offset: 5144, bytes: 2048, rows: 16, cols: 16 },
    { name: 'vbat_axis_V', type: 'f64[]', offset: 7192, bytes: 64, len: 8 },
    { name: 'dwell_table_s', type: 'f64[]', offset: 7256, bytes: 64, len: 8 },
    { name: 'inj_dead_table_s', type: 'f64[]', offset: 7320, bytes: 64, len: 8 },
    { name: 'idle_rpm_warm', type: 'f64', offset: 7384, bytes: 8 },
    { name: 'idle_rpm_cold', type: 'f64', offset: 7392, bytes: 8 },
    { name: 'rpm_rev_limit', type: 'f64', offset: 7400, bytes: 8 },
    { name: 'rpm_rev_hyst', type: 'f64', offset: 7408, bytes: 8 },
    { name: 'p_boost_target_max_pa', type: 'f64', offset: 7416, bytes: 8 },
    { name: 'p_rail_target_min_pa', type: 'f64', offset: 7424, bytes: 8 },
    { name: 'p_rail_target_max_pa', type: 'f64', offset: 7432, bytes: 8 },
    { name: 'limp_rpm_limit', type: 'f64', offset: 7440, bytes: 8 },
    { name: 'limp_etc_max', type: 'f64', offset: 7448, bytes: 8 },
    { name: 'limp_boost_max_pa', type: 'f64', offset: 7456, bytes: 8 },
    { name: 'limp_rail_max_pa', type: 'f64', offset: 7464, bytes: 8 },
  ]),
});

const POD_FIELD_BY_NAME = Object.freeze(
  Object.fromEntries(ENGINE_PROFILE_POD_LAYOUT.fields.map((f) => [f.name, f])),
);

export class EngineSpecValidationError extends Error {
  constructor(field, message, value = undefined, code = SIM_ERR_CONFIG) {
    super(`${field}: ${message}`);
    this.name = 'EngineSpecValidationError';
    this.field = field;
    this.messageDetail = message;
    this.value = value;
    this.code = code;
  }
}

const TWO_PI = 2.0 * Math.PI;
const PI = Math.PI;

function fail(field, msg, val) {
  throw new EngineSpecValidationError(field, msg, val, SIM_ERR_CONFIG);
}

function assertObject(val, path, allowedKeys, requiredKeys) {
  if (!val || typeof val !== 'object' || Array.isArray(val)) {
    fail(path, 'must be a JSON object', val);
  }
  const allowedSet = new Set(allowedKeys);
  for (const k of Object.keys(val)) {
    if (!allowedSet.has(k)) {
      fail(`${path}.${k}`, 'unexpected property (additionalProperties is false)', val[k]);
    }
  }
  for (const req of requiredKeys) {
    if (!(req in val) || val[req] === undefined) {
      fail(`${path}.${req}`, 'is required', undefined);
    }
  }
}

function assertInt(val, path, min, max) {
  if (typeof val !== 'number' || !Number.isFinite(val) || !Number.isInteger(val)) {
    fail(path, 'must be a finite integer', val);
  }
  if (val < min || val > max) {
    fail(path, `must be in [${min}, ${max}]`, val);
  }
  return val | 0;
}

function assertNum(val, path, min, max, opts = {}) {
  if (typeof val !== 'number' || !Number.isFinite(val)) {
    fail(path, 'must be a finite number', val);
  }
  if (opts.exMin ? !(val > min) : !(val >= min)) {
    fail(path, `must be ${opts.exMin ? '>' : '>='} ${min}`, val);
  }
  if (opts.exMax ? !(val < max) : !(val <= max)) {
    fail(path, `must be ${opts.exMax ? '<' : '<='} ${max}`, val);
  }
  return val;
}

function assertBool(val, path) {
  if (typeof val !== 'boolean') {
    fail(path, 'must be a boolean', val);
  }
  return val;
}

function assertEnum(val, path, enumMap) {
  if (typeof val !== 'string' || !Object.prototype.hasOwnProperty.call(enumMap, val)) {
    fail(path, `must be one of [${Object.keys(enumMap).join(', ')}]`, val);
  }
  return enumMap[val];
}

function assertString(val, path, opts = {}) {
  if (typeof val !== 'string') {
    fail(path, 'must be a string', val);
  }
  if (opts.constVal !== undefined && val !== opts.constVal) {
    fail(path, `must equal '${opts.constVal}'`, val);
  }
  if (opts.minLen !== undefined && val.length < opts.minLen) {
    fail(path, `length must be >= ${opts.minLen}`, val);
  }
  if (opts.maxLen !== undefined && val.length > opts.maxLen) {
    fail(path, `length must be <= ${opts.maxLen}`, val);
  }
  if (opts.pattern && !opts.pattern.test(val)) {
    fail(path, `does not match pattern ${opts.pattern}`, val);
  }
  return val;
}

function assertVec3(val, path, min, max, opts = {}) {
  if (!Array.isArray(val) || val.length !== 3) {
    fail(path, 'must be a 3-element numeric array', val);
  }
  return [
    assertNum(val[0], `${path}[0]`, min, max, opts),
    assertNum(val[1], `${path}[1]`, min, max, opts),
    assertNum(val[2], `${path}[2]`, min, max, opts),
  ];
}

function assertMonoAxis(arr, path, minLen, maxLen, minVal, maxVal) {
  if (!Array.isArray(arr) || arr.length < minLen || arr.length > maxLen) {
    fail(path, `array length must be in [${minLen}, ${maxLen}]`, arr?.length);
  }
  for (let i = 0; i < arr.length; i++) {
    assertNum(arr[i], `${path}[${i}]`, minVal, maxVal);
    if (i > 0 && !(arr[i] > arr[i - 1])) {
      fail(`${path}[${i}]`, `axis must be strictly monotonic ascending (${arr[i]} <= ${arr[i - 1]})`, arr[i]);
    }
  }
  return arr;
}

function validateCamLobe(lobe, path) {
  assertObject(
    lobe,
    path,
    ['baseCircleRadiusM', 'lobeLiftM', 'openCrankDeg', 'durCrankDeg', 'vvtPhaseDeg', 'rockerRatio'],
    ['baseCircleRadiusM', 'lobeLiftM', 'openCrankDeg', 'durCrankDeg', 'rockerRatio'],
  );
  assertNum(lobe.baseCircleRadiusM, `${path}.baseCircleRadiusM`, 0.008, 0.050);
  assertNum(lobe.lobeLiftM, `${path}.lobeLiftM`, 0.002, 0.025);
  assertNum(lobe.openCrankDeg, `${path}.openCrankDeg`, 0.0, 720.0, { exMax: true });
  assertNum(lobe.durCrankDeg, `${path}.durCrankDeg`, 80.0, 360.0);
  if (lobe.vvtPhaseDeg !== undefined) {
    assertNum(lobe.vvtPhaseDeg, `${path}.vvtPhaseDeg`, -60.0, 60.0);
  }
  assertNum(lobe.rockerRatio, `${path}.rockerRatio`, 0.5, 2.5);
}

function validateRunner1D(r, path) {
  assertObject(
    r,
    path,
    ['lengthM', 'diamM', 'nCells', 'roughnessM', 'wallTempK', 'enableFriction', 'enableWallHt'],
    ['lengthM', 'diamM', 'nCells', 'wallTempK', 'enableFriction', 'enableWallHt'],
  );
  assertNum(r.lengthM, `${path}.lengthM`, 0.05, 3.0);
  assertNum(r.diamM, `${path}.diamM`, 0.012, 0.20);
  assertInt(r.nCells, `${path}.nCells`, 4, 4096);
  if (r.roughnessM !== undefined) {
    assertNum(r.roughnessM, `${path}.roughnessM`, 0.0, 0.002);
  }
  assertNum(r.wallTempK, `${path}.wallTempK`, 220.0, 1400.0);
  assertBool(r.enableFriction, `${path}.enableFriction`);
  assertBool(r.enableWallHt, `${path}.enableWallHt`);
}

export function canonicalJsonStringify(value) {
  if (value === null || typeof value !== 'object') {
    return JSON.stringify(value);
  }
  if (Array.isArray(value)) {
    return `[${value.map((item) => canonicalJsonStringify(item)).join(',')}]`;
  }
  const keys = Object.keys(value).filter((k) => value[k] !== undefined).sort();
  return `{${keys.map((k) => `${JSON.stringify(k)}:${canonicalJsonStringify(value[k])}`).join(',')}}`;
}

// Synchronous FIPS 180-4 SHA-256 (works identically in Browser HTTP/file/Node)
const SHA256_K = new Uint32Array([
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
]);

function rotr(x, n) {
  return (x >>> n) | (x << (32 - n));
}

export function sha256Bytes(inputBytes) {
  const bytes = typeof inputBytes === 'string' ? new TextEncoder().encode(inputBytes) : inputBytes;
  const bitLen = bytes.length * 8;
  const totalLen = Math.ceil((bytes.length + 9) / 64) * 64;
  const buf = new Uint8Array(totalLen);
  buf.set(bytes, 0);
  buf[bytes.length] = 0x80;
  const dv = new DataView(buf.buffer);
  dv.setUint32(totalLen - 8, Math.floor(bitLen / 0x100000000), false);
  dv.setUint32(totalLen - 4, bitLen >>> 0, false);

  const H = new Uint32Array([
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
  ]);
  const w = new Uint32Array(64);
  for (let off = 0; off < totalLen; off += 64) {
    for (let i = 0; i < 16; i++) w[i] = dv.getUint32(off + i * 4, false);
    for (let i = 16; i < 64; i++) {
      const s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >>> 3);
      const s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >>> 10);
      w[i] = (w[i - 16] + s0 + w[i - 7] + s1) >>> 0;
    }
    let [a, b, c, d, e, f, g, h] = H;
    for (let i = 0; i < 64; i++) {
      const S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const ch = (e & f) ^ (~e & g);
      const temp1 = (h + S1 + ch + SHA256_K[i] + w[i]) >>> 0;
      const S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const maj = (a & b) ^ (a & c) ^ (b & c);
      const temp2 = (S0 + maj) >>> 0;
      h = g; g = f; f = e; e = (d + temp1) >>> 0;
      d = c; c = b; b = a; a = (temp1 + temp2) >>> 0;
    }
    H[0] = (H[0] + a) >>> 0; H[1] = (H[1] + b) >>> 0; H[2] = (H[2] + c) >>> 0; H[3] = (H[3] + d) >>> 0;
    H[4] = (H[4] + e) >>> 0; H[5] = (H[5] + f) >>> 0; H[6] = (H[6] + g) >>> 0; H[7] = (H[7] + h) >>> 0;
  }
  const out = new Uint8Array(32);
  const outDv = new DataView(out.buffer);
  for (let i = 0; i < 8; i++) outDv.setUint32(i * 4, H[i], false);
  return out;
}

export function validateEngineSpec(spec) {
  assertObject(
    spec,
    'spec',
    [
      'schemaVersion', 'engineId', 'name', 'description', 'units',
      'layout', 'crankConrodPiston', 'valvetrain', 'gasPath1D',
      'combustionAndFuel', 'turboWastegate', 'coolingAndLubrication',
      'balanceAndMounts', 'electricalAndSensors', 'ecuCalibration',
    ],
    [
      'schemaVersion', 'engineId', 'units',
      'layout', 'crankConrodPiston', 'valvetrain', 'gasPath1D',
      'combustionAndFuel', 'turboWastegate', 'coolingAndLubrication',
      'balanceAndMounts', 'electricalAndSensors', 'ecuCalibration',
    ],
  );

  assertString(spec.schemaVersion, 'spec.schemaVersion', { constVal: ENGINE_SPEC_SCHEMA_VERSION });
  assertString(spec.engineId, 'spec.engineId', { pattern: /^[a-z0-9][a-z0-9_-]{1,63}$/ });
  if (spec.name !== undefined) assertString(spec.name, 'spec.name', { minLen: 1, maxLen: 128 });
  if (spec.description !== undefined) assertString(spec.description, 'spec.description', { maxLen: 1024 });
  assertString(spec.units, 'spec.units', { constVal: 'SI' });

  // 1. layout
  const lay = spec.layout;
  assertObject(
    lay,
    'layout',
    ['layoutType', 'nCylinders', 'nPins', 'nStrokes', 'borePitchM', 'cylinders', 'counterweights'],
    ['layoutType', 'nCylinders', 'nPins', 'nStrokes', 'cylinders'],
  );
  assertEnum(lay.layoutType, 'layout.layoutType', LAYOUT_ENUM);
  const nCyl = assertInt(lay.nCylinders, 'layout.nCylinders', 1, 16);
  const nPins = assertInt(lay.nPins, 'layout.nPins', 1, 16);
  const nStrokes = assertInt(lay.nStrokes, 'layout.nStrokes', 2, 4);
  if (nStrokes !== 2 && nStrokes !== 4) fail('layout.nStrokes', 'must be 2 or 4', nStrokes);
  if (lay.borePitchM !== undefined) assertNum(lay.borePitchM, 'layout.borePitchM', 0.02, 0.50, { exMin: true });
  if (!Array.isArray(lay.cylinders) || lay.cylinders.length !== nCyl) {
    fail('layout.cylinders', `must have exact length nCylinders (${nCyl})`, lay.cylinders?.length);
  }
  const cyclePeriod = nStrokes === 2 ? TWO_PI : 2.0 * TWO_PI;
  const seenCylIdx = new Set();
  const fireByIdx = new Array(nCyl);
  for (let i = 0; i < lay.cylinders.length; i++) {
    const c = lay.cylinders[i];
    const cp = `layout.cylinders[${i}]`;
    assertObject(
      c,
      cp,
      ['cylIndex', 'pinId', 'bankAngleRad', 'pinPhaseRad', 'fireOffsetRad', 'zPosM'],
      ['cylIndex', 'pinId', 'bankAngleRad', 'pinPhaseRad', 'fireOffsetRad', 'zPosM'],
    );
    const idx = assertInt(c.cylIndex, `${cp}.cylIndex`, 0, nCyl - 1);
    if (seenCylIdx.has(idx)) fail(`${cp}.cylIndex`, `duplicate cylIndex ${idx}`, idx);
    seenCylIdx.add(idx);
    assertInt(c.pinId, `${cp}.pinId`, 0, nPins - 1);
    assertNum(c.bankAngleRad, `${cp}.bankAngleRad`, -PI, PI);
    assertNum(c.pinPhaseRad, `${cp}.pinPhaseRad`, 0.0, TWO_PI, { exMax: true });
    assertNum(c.fireOffsetRad, `${cp}.fireOffsetRad`, 0.0, cyclePeriod, { exMax: true });
    assertNum(c.zPosM, `${cp}.zPosM`, -3.0, 3.0);
    let chk = ((c.fireOffsetRad + c.pinPhaseRad - c.bankAngleRad) % TWO_PI + TWO_PI) % TWO_PI;
    chk = Math.min(chk, TWO_PI - chk);
    if (chk > 1.0e-9) {
      fail(`${cp}`, `phase inconsistency |fire+pin-bank| mod 2pi = ${chk} > 1e-9 rad`, chk);
    }
    fireByIdx[idx] = c.fireOffsetRad;
  }
  for (let i = 0; i < nCyl; i++) {
    for (let j = i + 1; j < nCyl; j++) {
      if (Math.abs(fireByIdx[i] - fireByIdx[j]) < 1.0e-6) {
        fail('layout.cylinders', `duplicate fireOffsetRad between cylinders ${i} and ${j}`, fireByIdx[i]);
      }
    }
  }
  if (lay.counterweights !== undefined) {
    if (!Array.isArray(lay.counterweights) || lay.counterweights.length > 16) {
      fail('layout.counterweights', 'must be an array with length <= 16', lay.counterweights?.length);
    }
    for (let i = 0; i < lay.counterweights.length; i++) {
      const cw = lay.counterweights[i];
      const cp = `layout.counterweights[${i}]`;
      assertObject(cw, cp, ['mrKgM', 'phaseRad', 'zPosM'], ['mrKgM', 'phaseRad', 'zPosM']);
      assertNum(cw.mrKgM, `${cp}.mrKgM`, 0.0, 5.0);
      assertNum(cw.phaseRad, `${cp}.phaseRad`, 0.0, TWO_PI, { exMax: true });
      assertNum(cw.zPosM, `${cp}.zPosM`, -3.0, 3.0);
    }
  }

  // 2. crankConrodPiston
  const ccp = spec.crankConrodPiston;
  assertObject(
    ccp,
    'crankConrodPiston',
    [
      'boreM', 'strokeM', 'conrodLengthM', 'wristPinOffsetM', 'compressionRatio',
      'pistonMassKg', 'rodMassKg', 'rodComRatio', 'crankInertiaKgM2',
      'pistonSkirtColdDiamM', 'pistonCtePerK', 'ringEndGapM', 'ringTensionN',
      'journals', 'flywheel',
    ],
    [
      'boreM', 'strokeM', 'conrodLengthM', 'wristPinOffsetM', 'compressionRatio',
      'pistonMassKg', 'rodMassKg', 'rodComRatio', 'crankInertiaKgM2',
    ],
  );
  const boreM = assertNum(ccp.boreM, 'crankConrodPiston.boreM', 0.025, 0.300);
  const strokeM = assertNum(ccp.strokeM, 'crankConrodPiston.strokeM', 0.025, 0.350);
  const conrodM = assertNum(ccp.conrodLengthM, 'crankConrodPiston.conrodLengthM', 0.050, 0.800);
  const pinOffM = assertNum(ccp.wristPinOffsetM, 'crankConrodPiston.wristPinOffsetM', -0.020, 0.020);
  if (!(conrodM > 0.5 * strokeM + Math.abs(pinOffM))) {
    fail(
      'crankConrodPiston.conrodLengthM',
      `geometric singularity: conrodLengthM (${conrodM}) must be > 0.5*strokeM + |wristPinOffsetM| (${0.5 * strokeM + Math.abs(pinOffM)})`,
      conrodM,
    );
  }
  assertNum(ccp.compressionRatio, 'crankConrodPiston.compressionRatio', 1.0, 30.0, { exMin: true });
  assertNum(ccp.pistonMassKg, 'crankConrodPiston.pistonMassKg', 0.05, 10.0);
  assertNum(ccp.rodMassKg, 'crankConrodPiston.rodMassKg', 0.08, 15.0);
  assertNum(ccp.rodComRatio, 'crankConrodPiston.rodComRatio', 0.0, 1.0, { exMin: true, exMax: true });
  assertNum(ccp.crankInertiaKgM2, 'crankConrodPiston.crankInertiaKgM2', 0.001, 20.0, { exMin: true });
  if (ccp.pistonSkirtColdDiamM !== undefined) {
    const skirt = assertNum(ccp.pistonSkirtColdDiamM, 'crankConrodPiston.pistonSkirtColdDiamM', 0.024, 0.300);
    if (!(skirt < boreM)) {
      fail('crankConrodPiston.pistonSkirtColdDiamM', `must be < boreM (${boreM})`, skirt);
    }
  }
  if (ccp.pistonCtePerK !== undefined) assertNum(ccp.pistonCtePerK, 'crankConrodPiston.pistonCtePerK', 5.0e-6, 40.0e-6);
  if (ccp.ringEndGapM !== undefined) assertNum(ccp.ringEndGapM, 'crankConrodPiston.ringEndGapM', 0.00005, 0.002);
  if (ccp.ringTensionN !== undefined) assertNum(ccp.ringTensionN, 'crankConrodPiston.ringTensionN', 2.0, 100.0);
  if (ccp.journals !== undefined) {
    assertObject(ccp.journals, 'crankConrodPiston.journals', ['dMainM', 'lMainM', 'cMainM', 'dRodM', 'lRodM', 'cRodM'], []);
    if (ccp.journals.dMainM !== undefined) assertNum(ccp.journals.dMainM, 'crankConrodPiston.journals.dMainM', 0.020, 0.200);
    if (ccp.journals.lMainM !== undefined) assertNum(ccp.journals.lMainM, 'crankConrodPiston.journals.lMainM', 0.010, 0.120);
    if (ccp.journals.cMainM !== undefined) assertNum(ccp.journals.cMainM, 'crankConrodPiston.journals.cMainM', 5.0e-6, 2.0e-4);
    if (ccp.journals.dRodM !== undefined) assertNum(ccp.journals.dRodM, 'crankConrodPiston.journals.dRodM', 0.018, 0.180);
    if (ccp.journals.lRodM !== undefined) assertNum(ccp.journals.lRodM, 'crankConrodPiston.journals.lRodM', 0.010, 0.120);
    if (ccp.journals.cRodM !== undefined) assertNum(ccp.journals.cRodM, 'crankConrodPiston.journals.cRodM', 5.0e-6, 2.0e-4);
  }
  if (ccp.flywheel !== undefined) {
    assertObject(ccp.flywheel, 'crankConrodPiston.flywheel', ['outerDiamM', 'massKg', 'inertiaKgM2', 'ringGearTeeth'], []);
    if (ccp.flywheel.outerDiamM !== undefined) assertNum(ccp.flywheel.outerDiamM, 'crankConrodPiston.flywheel.outerDiamM', 0.12, 0.70);
    if (ccp.flywheel.massKg !== undefined) assertNum(ccp.flywheel.massKg, 'crankConrodPiston.flywheel.massKg', 1.0, 80.0);
    if (ccp.flywheel.inertiaKgM2 !== undefined) assertNum(ccp.flywheel.inertiaKgM2, 'crankConrodPiston.flywheel.inertiaKgM2', 0.01, 5.0);
    if (ccp.flywheel.ringGearTeeth !== undefined) assertInt(ccp.flywheel.ringGearTeeth, 'crankConrodPiston.flywheel.ringGearTeeth', 60, 220);
  }

  // 3. valvetrain
  const vt = spec.valvetrain;
  assertObject(
    vt,
    'valvetrain',
    [
      'arch', 'follower', 'lsaDeg', 'cantAngleDeg', 'intakeValveCount', 'exhaustValveCount',
      'intakeValveDiamM', 'exhaustValveDiamM', 'valveDischargeCoeff', 'springPreloadN',
      'springRateNm', 'effectiveMassKg', 'recessClearanceM', 'intakeLobe', 'exhaustLobe', 'timingDrive',
    ],
    [
      'arch', 'follower', 'intakeLobe', 'exhaustLobe', 'intakeValveCount', 'exhaustValveCount',
      'intakeValveDiamM', 'exhaustValveDiamM', 'springPreloadN', 'springRateNm',
      'recessClearanceM', 'timingDrive',
    ],
  );
  assertEnum(vt.arch, 'valvetrain.arch', VT_ARCH_ENUM);
  assertEnum(vt.follower, 'valvetrain.follower', VT_FOLLOWER_ENUM);
  if (vt.lsaDeg !== undefined) assertNum(vt.lsaDeg, 'valvetrain.lsaDeg', 90.0, 135.0);
  if (vt.cantAngleDeg !== undefined) assertNum(vt.cantAngleDeg, 'valvetrain.cantAngleDeg', -45.0, 45.0);
  assertInt(vt.intakeValveCount, 'valvetrain.intakeValveCount', 1, 3);
  assertInt(vt.exhaustValveCount, 'valvetrain.exhaustValveCount', 1, 3);
  assertNum(vt.intakeValveDiamM, 'valvetrain.intakeValveDiamM', 0.012, 0.090);
  assertNum(vt.exhaustValveDiamM, 'valvetrain.exhaustValveDiamM', 0.010, 0.080);
  if (vt.valveDischargeCoeff !== undefined) assertNum(vt.valveDischargeCoeff, 'valvetrain.valveDischargeCoeff', 0.30, 0.90);
  assertNum(vt.springPreloadN, 'valvetrain.springPreloadN', 50.0, 1500.0);
  assertNum(vt.springRateNm, 'valvetrain.springRateNm', 5000.0, 200000.0);
  if (vt.effectiveMassKg !== undefined) assertNum(vt.effectiveMassKg, 'valvetrain.effectiveMassKg', 0.03, 0.60);
  assertNum(vt.recessClearanceM, 'valvetrain.recessClearanceM', 0.0, 0.015);
  validateCamLobe(vt.intakeLobe, 'valvetrain.intakeLobe');
  validateCamLobe(vt.exhaustLobe, 'valvetrain.exhaustLobe');
  assertObject(
    vt.timingDrive,
    'valvetrain.timingDrive',
    ['driveType', 'zCrank', 'zCam', 'kDriveNmRad', 'cDriveNmsRad', 'jCamKgM2', 'backlashRad'],
    ['driveType', 'zCrank', 'zCam', 'kDriveNmRad', 'cDriveNmsRad', 'jCamKgM2'],
  );
  assertEnum(vt.timingDrive.driveType, 'valvetrain.timingDrive.driveType', TD_TYPE_ENUM);
  assertInt(vt.timingDrive.zCrank, 'valvetrain.timingDrive.zCrank', 12, 60);
  assertInt(vt.timingDrive.zCam, 'valvetrain.timingDrive.zCam', 24, 120);
  assertNum(vt.timingDrive.kDriveNmRad, 'valvetrain.timingDrive.kDriveNmRad', 100.0, 50000.0);
  assertNum(vt.timingDrive.cDriveNmsRad, 'valvetrain.timingDrive.cDriveNmsRad', 0.01, 50.0);
  assertNum(vt.timingDrive.jCamKgM2, 'valvetrain.timingDrive.jCamKgM2', 1.0e-4, 0.2);
  if (vt.timingDrive.backlashRad !== undefined) {
    assertNum(vt.timingDrive.backlashRad, 'valvetrain.timingDrive.backlashRad', 0.0, 0.05);
  }

  // 4. gasPath1D
  const gp = spec.gasPath1D;
  assertObject(
    gp,
    'gasPath1D',
    [
      'enable1dEuler', 'throttleType', 'idleSysType', 'throttleDiamM', 'throttleCd',
      'intakePlenumVolM3', 'exhaustPlenumVolM3', 'cflTarget', 'maxSubsteps',
      'intakeRunner', 'exhaustRunner',
    ],
    [
      'enable1dEuler', 'throttleType', 'idleSysType', 'throttleDiamM',
      'intakePlenumVolM3', 'exhaustPlenumVolM3', 'intakeRunner', 'exhaustRunner',
    ],
  );
  assertBool(gp.enable1dEuler, 'gasPath1D.enable1dEuler');
  assertEnum(gp.throttleType, 'gasPath1D.throttleType', THROTTLE_TYPE_ENUM);
  assertEnum(gp.idleSysType, 'gasPath1D.idleSysType', IDLE_SYS_ENUM);
  assertNum(gp.throttleDiamM, 'gasPath1D.throttleDiamM', 0.015, 0.150);
  if (gp.throttleCd !== undefined) assertNum(gp.throttleCd, 'gasPath1D.throttleCd', 0.40, 0.95);
  assertNum(gp.intakePlenumVolM3, 'gasPath1D.intakePlenumVolM3', 0.0002, 0.050);
  assertNum(gp.exhaustPlenumVolM3, 'gasPath1D.exhaustPlenumVolM3', 0.0002, 0.050);
  if (gp.cflTarget !== undefined) assertNum(gp.cflTarget, 'gasPath1D.cflTarget', 0.10, 0.95);
  if (gp.maxSubsteps !== undefined) assertInt(gp.maxSubsteps, 'gasPath1D.maxSubsteps', 8, 64);
  validateRunner1D(gp.intakeRunner, 'gasPath1D.intakeRunner');
  validateRunner1D(gp.exhaustRunner, 'gasPath1D.exhaustRunner');

  // 5. combustionAndFuel
  const cf = spec.combustionAndFuel;
  assertObject(
    cf,
    'combustionAndFuel',
    [
      'fuelMode', 'fuelKind', 'thermoModel', 'htModel', 'afrStoich', 'lhvJKg', 'ron',
      'fuelDensityKgM3', 'bulkModulusPa', 'pInjMinPa', 'pInjMaxPa', 'pRailRefPa', 'injFlowRefKgS',
      'railVolM3', 'tauRailS', 'wallWettingX', 'wallWettingTauS',
      'wiebeA', 'wiebeM', 'siIgnDelayDeg', 'siBurnDurDeg', 'ciPremixDurDeg', 'ciDiffDurDeg',
      'ciDiffM', 'idModel', 'combEff', 'phiSmokeLimit', 'phiRichClamp', 'hasDpf',
    ],
    [
      'fuelMode', 'fuelKind', 'thermoModel', 'afrStoich', 'lhvJKg', 'fuelDensityKgM3',
      'pInjMinPa', 'pInjMaxPa', 'pRailRefPa', 'injFlowRefKgS', 'wiebeA', 'wiebeM', 'combEff',
    ],
  );
  assertEnum(cf.fuelMode, 'combustionAndFuel.fuelMode', FUEL_MODE_ENUM);
  assertEnum(cf.fuelKind, 'combustionAndFuel.fuelKind', FUEL_KIND_ENUM);
  assertEnum(cf.thermoModel, 'combustionAndFuel.thermoModel', THERMO_MODEL_ENUM);
  if (cf.htModel !== undefined) assertEnum(cf.htModel, 'combustionAndFuel.htModel', HT_MODEL_ENUM);
  assertNum(cf.afrStoich, 'combustionAndFuel.afrStoich', 5.0, 25.0);
  assertNum(cf.lhvJKg, 'combustionAndFuel.lhvJKg', 15.0e6, 60.0e6);
  if (cf.ron !== undefined) assertNum(cf.ron, 'combustionAndFuel.ron', 0.0, 120.0);
  assertNum(cf.fuelDensityKgM3, 'combustionAndFuel.fuelDensityKgM3', 600.0, 950.0);
  if (cf.bulkModulusPa !== undefined) assertNum(cf.bulkModulusPa, 'combustionAndFuel.bulkModulusPa', 0.5e9, 3.0e9);
  const pInjMin = assertNum(cf.pInjMinPa, 'combustionAndFuel.pInjMinPa', 1.0e5, 3.0e8);
  const pInjMax = assertNum(cf.pInjMaxPa, 'combustionAndFuel.pInjMaxPa', 1.0e5, 3.0e8);
  if (pInjMax < pInjMin) fail('combustionAndFuel.pInjMaxPa', 'must be >= pInjMinPa', pInjMax);
  assertNum(cf.pRailRefPa, 'combustionAndFuel.pRailRefPa', 1.0e5, 3.0e8);
  assertNum(cf.injFlowRefKgS, 'combustionAndFuel.injFlowRefKgS', 1.0e-5, 0.5, { exMin: true });
  if (cf.railVolM3 !== undefined) assertNum(cf.railVolM3, 'combustionAndFuel.railVolM3', 5.0e-6, 1.0e-3);
  if (cf.tauRailS !== undefined) assertNum(cf.tauRailS, 'combustionAndFuel.tauRailS', 0.001, 0.5);
  if (cf.wallWettingX !== undefined) assertNum(cf.wallWettingX, 'combustionAndFuel.wallWettingX', 0.0, 0.9);
  if (cf.wallWettingTauS !== undefined) assertNum(cf.wallWettingTauS, 'combustionAndFuel.wallWettingTauS', 0.005, 2.0);
  assertNum(cf.wiebeA, 'combustionAndFuel.wiebeA', 1.0, 10.0);
  assertNum(cf.wiebeM, 'combustionAndFuel.wiebeM', 0.2, 6.0);
  if (cf.siIgnDelayDeg !== undefined) assertNum(cf.siIgnDelayDeg, 'combustionAndFuel.siIgnDelayDeg', 0.0, 20.0);
  if (cf.siBurnDurDeg !== undefined) assertNum(cf.siBurnDurDeg, 'combustionAndFuel.siBurnDurDeg', 10.0, 120.0);
  if (cf.ciPremixDurDeg !== undefined) assertNum(cf.ciPremixDurDeg, 'combustionAndFuel.ciPremixDurDeg', 2.0, 40.0);
  if (cf.ciDiffDurDeg !== undefined) assertNum(cf.ciDiffDurDeg, 'combustionAndFuel.ciDiffDurDeg', 10.0, 120.0);
  if (cf.ciDiffM !== undefined) assertNum(cf.ciDiffM, 'combustionAndFuel.ciDiffM', 0.2, 4.0);
  if (cf.idModel !== undefined) assertEnum(cf.idModel, 'combustionAndFuel.idModel', ID_MODEL_ENUM);
  assertNum(cf.combEff, 'combustionAndFuel.combEff', 0.5, 1.0);
  if (cf.phiSmokeLimit !== undefined) assertNum(cf.phiSmokeLimit, 'combustionAndFuel.phiSmokeLimit', 0.4, 1.5);
  if (cf.phiRichClamp !== undefined) assertNum(cf.phiRichClamp, 'combustionAndFuel.phiRichClamp', 1.0, 3.0);
  if (cf.hasDpf !== undefined) assertBool(cf.hasDpf, 'combustionAndFuel.hasDpf');

  // 6. turboWastegate
  const tw = spec.turboWastegate;
  assertObject(
    tw,
    'turboWastegate',
    [
      'enabled', 'jTurboKgM2', 'aTurbEffM2', 'aWgMaxM2', 'etaTurb', 'etaComp',
      'etaIntercooler', 'omegaPrRefRadS', 'omegaMaxRadS', 'prCompMax',
      'pWgCrackPa', 'pWgFullPa', 'pOverboostPa', 'aEgrMaxM2',
    ],
    ['enabled', 'jTurboKgM2', 'aTurbEffM2', 'aWgMaxM2', 'etaTurb', 'etaComp', 'prCompMax', 'pOverboostPa'],
  );
  assertBool(tw.enabled, 'turboWastegate.enabled');
  assertNum(tw.jTurboKgM2, 'turboWastegate.jTurboKgM2', 1.0e-6, 0.05);
  assertNum(tw.aTurbEffM2, 'turboWastegate.aTurbEffM2', 1.0e-5, 5.0e-3);
  assertNum(tw.aWgMaxM2, 'turboWastegate.aWgMaxM2', 0.0, 5.0e-3);
  assertNum(tw.etaTurb, 'turboWastegate.etaTurb', 0.30, 0.92);
  assertNum(tw.etaComp, 'turboWastegate.etaComp', 0.30, 0.90);
  if (tw.etaIntercooler !== undefined) assertNum(tw.etaIntercooler, 'turboWastegate.etaIntercooler', 0.0, 0.98);
  const wRef = tw.omegaPrRefRadS !== undefined ? assertNum(tw.omegaPrRefRadS, 'turboWastegate.omegaPrRefRadS', 1000.0, 35000.0) : 12000.0;
  const wMax = tw.omegaMaxRadS !== undefined ? assertNum(tw.omegaMaxRadS, 'turboWastegate.omegaMaxRadS', 2000.0, 45000.0) : 18000.0;
  if (wMax < wRef) fail('turboWastegate.omegaMaxRadS', 'must be >= omegaPrRefRadS', wMax);
  assertNum(tw.prCompMax, 'turboWastegate.prCompMax', 1.0, 6.0);
  const pCrack = tw.pWgCrackPa !== undefined ? assertNum(tw.pWgCrackPa, 'turboWastegate.pWgCrackPa', 1.0e5, 5.0e5) : 1.75e5;
  const pFull = tw.pWgFullPa !== undefined ? assertNum(tw.pWgFullPa, 'turboWastegate.pWgFullPa', 1.0e5, 6.0e5) : 2.15e5;
  if (pFull < pCrack) fail('turboWastegate.pWgFullPa', 'must be >= pWgCrackPa', pFull);
  assertNum(tw.pOverboostPa, 'turboWastegate.pOverboostPa', 1.1e5, 6.0e5);
  if (tw.aEgrMaxM2 !== undefined) assertNum(tw.aEgrMaxM2, 'turboWastegate.aEgrMaxM2', 0.0, 2.0e-3);

  // 7. coolingAndLubrication
  const cl = spec.coolingAndLubrication;
  assertObject(
    cl,
    'coolingAndLubrication',
    [
      'blockMaterial', 'headMaterial', 'volBlockMetalM3', 'volHeadMetalM3', 'mInternalsKg',
      'coolantPumpDrive', 'thermostatCrackK', 'thermostatFullK', 'pCapGaugePa', 'tOverheatK',
      'oilGrade', 'oilPumpDrive', 'oilReliefCrackPa', 'oilMinDiagPa',
    ],
    ['blockMaterial', 'headMaterial', 'volBlockMetalM3', 'volHeadMetalM3', 'oilGrade', 'coolantPumpDrive', 'oilPumpDrive'],
  );
  assertEnum(cl.blockMaterial, 'coolingAndLubrication.blockMaterial', MATERIAL_ENUM);
  assertEnum(cl.headMaterial, 'coolingAndLubrication.headMaterial', MATERIAL_ENUM);
  assertNum(cl.volBlockMetalM3, 'coolingAndLubrication.volBlockMetalM3', 0.001, 0.25);
  assertNum(cl.volHeadMetalM3, 'coolingAndLubrication.volHeadMetalM3', 0.0005, 0.15);
  if (cl.mInternalsKg !== undefined) assertNum(cl.mInternalsKg, 'coolingAndLubrication.mInternalsKg', 5.0, 500.0);
  assertEnum(cl.coolantPumpDrive, 'coolingAndLubrication.coolantPumpDrive', COOL_PUMP_ENUM);
  const tCrack = cl.thermostatCrackK !== undefined ? assertNum(cl.thermostatCrackK, 'coolingAndLubrication.thermostatCrackK', 330.0, 375.0) : 355.15;
  const tFull = cl.thermostatFullK !== undefined ? assertNum(cl.thermostatFullK, 'coolingAndLubrication.thermostatFullK', 340.0, 385.0) : 368.15;
  if (tFull <= tCrack) fail('coolingAndLubrication.thermostatFullK', 'must be > thermostatCrackK', tFull);
  if (cl.pCapGaugePa !== undefined) assertNum(cl.pCapGaugePa, 'coolingAndLubrication.pCapGaugePa', 0.0, 2.5e5);
  if (cl.tOverheatK !== undefined) assertNum(cl.tOverheatK, 'coolingAndLubrication.tOverheatK', 365.0, 415.0);
  assertEnum(cl.oilGrade, 'coolingAndLubrication.oilGrade', OIL_GRADE_ENUM);
  assertEnum(cl.oilPumpDrive, 'coolingAndLubrication.oilPumpDrive', OIL_PUMP_ENUM);
  if (cl.oilReliefCrackPa !== undefined) assertNum(cl.oilReliefCrackPa, 'coolingAndLubrication.oilReliefCrackPa', 1.5e5, 10.0e5);
  if (cl.oilMinDiagPa !== undefined) assertNum(cl.oilMinDiagPa, 'coolingAndLubrication.oilMinDiagPa', 3.0e4, 3.0e5);

  // 8. balanceAndMounts
  const bm = spec.balanceAndMounts;
  assertObject(
    bm,
    'balanceAndMounts',
    [
      'balancerMode', 'balancerEnabled', 'speedRatio', 'mrPerWeightKgM', 'phaseBaseRad', 'zArmM',
      'mStaticKg', 'cg0M', 'inertiaPrincipalKgM2', 'mounts',
    ],
    ['balancerMode', 'balancerEnabled', 'mStaticKg', 'cg0M', 'inertiaPrincipalKgM2', 'mounts'],
  );
  assertEnum(bm.balancerMode, 'balanceAndMounts.balancerMode', BALANCER_MODE_ENUM);
  assertBool(bm.balancerEnabled, 'balanceAndMounts.balancerEnabled');
  if (bm.speedRatio !== undefined) assertNum(bm.speedRatio, 'balanceAndMounts.speedRatio', 0.0, 4.0);
  if (bm.mrPerWeightKgM !== undefined) assertNum(bm.mrPerWeightKgM, 'balanceAndMounts.mrPerWeightKgM', 0.0, 0.5);
  if (bm.phaseBaseRad !== undefined) assertNum(bm.phaseBaseRad, 'balanceAndMounts.phaseBaseRad', -PI, PI);
  if (bm.zArmM !== undefined) assertNum(bm.zArmM, 'balanceAndMounts.zArmM', 0.0, 1.0);
  assertNum(bm.mStaticKg, 'balanceAndMounts.mStaticKg', 10.0, 2000.0);
  assertVec3(bm.cg0M, 'balanceAndMounts.cg0M', -10.0, 10.0);
  assertObject(bm.inertiaPrincipalKgM2, 'balanceAndMounts.inertiaPrincipalKgM2', ['Ixx', 'Iyy', 'Izz'], ['Ixx', 'Iyy', 'Izz']);
  assertNum(bm.inertiaPrincipalKgM2.Ixx, 'balanceAndMounts.inertiaPrincipalKgM2.Ixx', 0.05, 500.0, { exMin: true });
  assertNum(bm.inertiaPrincipalKgM2.Iyy, 'balanceAndMounts.inertiaPrincipalKgM2.Iyy', 0.05, 500.0, { exMin: true });
  assertNum(bm.inertiaPrincipalKgM2.Izz, 'balanceAndMounts.inertiaPrincipalKgM2.Izz', 0.05, 500.0, { exMin: true });
  if (!Array.isArray(bm.mounts) || bm.mounts.length < 1 || bm.mounts.length > 4) {
    fail('balanceAndMounts.mounts', 'must have between 1 and 4 mounts', bm.mounts?.length);
  }
  for (let i = 0; i < bm.mounts.length; i++) {
    const mp = `balanceAndMounts.mounts[${i}]`;
    assertObject(bm.mounts[i], mp, ['positionM', 'stiffnessNm', 'dampingNsm'], ['positionM', 'stiffnessNm', 'dampingNsm']);
    assertVec3(bm.mounts[i].positionM, `${mp}.positionM`, -10.0, 10.0);
    assertVec3(bm.mounts[i].stiffnessNm, `${mp}.stiffnessNm`, 0.0, 1.0e9, { exMin: true });
    assertVec3(bm.mounts[i].dampingNsm, `${mp}.dampingNsm`, 0.0, 1.0e7);
  }

  // 9. electricalAndSensors
  const es = spec.electricalAndSensors;
  assertObject(
    es,
    'electricalAndSensors',
    ['ckpWheel', 'cmpWheel', 'battery', 'starter', 'alternator', 'harness'],
    ['ckpWheel', 'cmpWheel', 'battery', 'starter', 'alternator', 'harness'],
  );
  const ckp = es.ckpWheel;
  assertObject(
    ckp,
    'electricalAndSensors.ckpWheel',
    ['nTeeth', 'nMissing', 'nExtra', 'sensorType', 'tdcOffsetDeg', 'airgapM', 'outerDiamM'],
    ['nTeeth', 'nMissing', 'sensorType', 'tdcOffsetDeg', 'airgapM'],
  );
  const ckpTeeth = assertInt(ckp.nTeeth, 'electricalAndSensors.ckpWheel.nTeeth', 4, 120);
  const ckpMiss = assertInt(ckp.nMissing, 'electricalAndSensors.ckpWheel.nMissing', 0, 6);
  if (ckpMiss >= ckpTeeth) fail('electricalAndSensors.ckpWheel.nMissing', 'must be < nTeeth', ckpMiss);
  if (ckp.nExtra !== undefined) assertInt(ckp.nExtra, 'electricalAndSensors.ckpWheel.nExtra', 0, 2);
  assertEnum(ckp.sensorType, 'electricalAndSensors.ckpWheel.sensorType', SENSOR_TYPE_ENUM);
  assertNum(ckp.tdcOffsetDeg, 'electricalAndSensors.ckpWheel.tdcOffsetDeg', 0.0, 360.0, { exMax: true });
  assertNum(ckp.airgapM, 'electricalAndSensors.ckpWheel.airgapM', 0.0002, 0.005);
  if (ckp.outerDiamM !== undefined) assertNum(ckp.outerDiamM, 'electricalAndSensors.ckpWheel.outerDiamM', 0.05, 0.45);

  const cmp = es.cmpWheel;
  assertObject(
    cmp,
    'electricalAndSensors.cmpWheel',
    ['nTeeth', 'nMissing', 'sensorType', 'refRiseDeg', 'corrTolDeg'],
    ['nTeeth', 'nMissing', 'sensorType', 'refRiseDeg', 'corrTolDeg'],
  );
  const cmpTeeth = assertInt(cmp.nTeeth, 'electricalAndSensors.cmpWheel.nTeeth', 1, 24);
  const cmpMiss = assertInt(cmp.nMissing, 'electricalAndSensors.cmpWheel.nMissing', 0, 4);
  if (cmpMiss >= cmpTeeth) fail('electricalAndSensors.cmpWheel.nMissing', 'must be < nTeeth', cmpMiss);
  assertEnum(cmp.sensorType, 'electricalAndSensors.cmpWheel.sensorType', SENSOR_TYPE_ENUM);
  assertNum(cmp.refRiseDeg, 'electricalAndSensors.cmpWheel.refRiseDeg', -1.0, 720.0, { exMax: true });
  assertNum(cmp.corrTolDeg, 'electricalAndSensors.cmpWheel.corrTolDeg', 1.0, 45.0);

  const bat = es.battery;
  assertObject(bat, 'electricalAndSensors.battery', ['nSeries', 'nParallel', 'cellCapacityC', 'rCellRefOhm'], ['nSeries', 'cellCapacityC', 'rCellRefOhm']);
  assertInt(bat.nSeries, 'electricalAndSensors.battery.nSeries', 3, 24);
  if (bat.nParallel !== undefined) assertInt(bat.nParallel, 'electricalAndSensors.battery.nParallel', 1, 8);
  assertNum(bat.cellCapacityC, 'electricalAndSensors.battery.cellCapacityC', 1.0e4, 2.0e6);
  assertNum(bat.rCellRefOhm, 'electricalAndSensors.battery.rCellRefOhm', 1.0e-4, 0.1);

  const st = es.starter;
  assertObject(st, 'electricalAndSensors.starter', ['gearRatio', 'kTNmPerA', 'kEVsPerRad', 'rArmatureOhm'], ['gearRatio', 'kTNmPerA', 'kEVsPerRad', 'rArmatureOhm']);
  assertNum(st.gearRatio, 'electricalAndSensors.starter.gearRatio', 5.0, 40.0);
  assertNum(st.kTNmPerA, 'electricalAndSensors.starter.kTNmPerA', 0.005, 0.5);
  assertNum(st.kEVsPerRad, 'electricalAndSensors.starter.kEVsPerRad', 0.005, 0.5);
  assertNum(st.rArmatureOhm, 'electricalAndSensors.starter.rArmatureOhm', 0.002, 0.5);

  const alt = es.alternator;
  assertObject(alt, 'electricalAndSensors.alternator', ['beltRatio', 'iMaxA', 'vSetRefV'], ['beltRatio', 'iMaxA', 'vSetRefV']);
  assertNum(alt.beltRatio, 'electricalAndSensors.alternator.beltRatio', 1.0, 5.0);
  assertNum(alt.iMaxA, 'electricalAndSensors.alternator.iMaxA', 20.0, 350.0);
  assertNum(alt.vSetRefV, 'electricalAndSensors.alternator.vSetRefV', 11.0, 30.0);

  const har = es.harness;
  assertObject(har, 'electricalAndSensors.harness', ['gndStrapLengthM', 'gndStrapAreaM2', 'differentialSensorPins'], ['gndStrapLengthM', 'gndStrapAreaM2', 'differentialSensorPins']);
  assertNum(har.gndStrapLengthM, 'electricalAndSensors.harness.gndStrapLengthM', 0.05, 3.0);
  assertNum(har.gndStrapAreaM2, 'electricalAndSensors.harness.gndStrapAreaM2', 2.0e-6, 1.0e-4);
  if (!Array.isArray(har.differentialSensorPins)) {
    fail('electricalAndSensors.harness.differentialSensorPins', 'must be an array of pin names', har.differentialSensorPins);
  }
  const seenPins = new Set();
  for (let i = 0; i < har.differentialSensorPins.length; i++) {
    const p = har.differentialSensorPins[i];
    assertEnum(p, `electricalAndSensors.harness.differentialSensorPins[${i}]`, HARNESS_PIN_BITS);
    if (seenPins.has(p)) {
      fail(`electricalAndSensors.harness.differentialSensorPins[${i}]`, `duplicate differential pin '${p}'`, p);
    }
    seenPins.add(p);
  }

  // 10. ecuCalibration
  const ecu = spec.ecuCalibration;
  assertObject(
    ecu,
    'ecuCalibration',
    [
      'rpmAxis', 'loadAxisPa', 'veMap', 'ignAdvMapDeg', 'vbatAxisV', 'dwellTableS', 'injDeadTableS',
      'idleRpmWarm', 'idleRpmCold', 'rpmRevLimit', 'rpmRevHyst',
      'pBoostTargetMaxPa', 'pRailTargetMinPa', 'pRailTargetMaxPa', 'limpLimits',
    ],
    [
      'rpmAxis', 'loadAxisPa', 'veMap', 'ignAdvMapDeg', 'vbatAxisV', 'dwellTableS', 'injDeadTableS',
      'idleRpmWarm', 'idleRpmCold', 'rpmRevLimit', 'rpmRevHyst', 'limpLimits',
    ],
  );
  const rpmAxis = assertMonoAxis(ecu.rpmAxis, 'ecuCalibration.rpmAxis', 5, 16, 200.0, 20000.0);
  const loadAxis = assertMonoAxis(ecu.loadAxisPa, 'ecuCalibration.loadAxisPa', 5, 16, 1.0e4, 6.0e5);
  const vbatAxis = assertMonoAxis(ecu.vbatAxisV, 'ecuCalibration.vbatAxisV', 3, 8, 4.0, 32.0);
  if (!Array.isArray(ecu.veMap) || ecu.veMap.length !== loadAxis.length) {
    fail('ecuCalibration.veMap', `must have ${loadAxis.length} rows matching loadAxisPa`, ecu.veMap?.length);
  }
  if (!Array.isArray(ecu.ignAdvMapDeg) || ecu.ignAdvMapDeg.length !== loadAxis.length) {
    fail('ecuCalibration.ignAdvMapDeg', `must have ${loadAxis.length} rows matching loadAxisPa`, ecu.ignAdvMapDeg?.length);
  }
  for (let i = 0; i < loadAxis.length; i++) {
    if (!Array.isArray(ecu.veMap[i]) || ecu.veMap[i].length !== rpmAxis.length) {
      fail(`ecuCalibration.veMap[${i}]`, `row length must equal rpmAxis (${rpmAxis.length})`, ecu.veMap[i]?.length);
    }
    if (!Array.isArray(ecu.ignAdvMapDeg[i]) || ecu.ignAdvMapDeg[i].length !== rpmAxis.length) {
      fail(`ecuCalibration.ignAdvMapDeg[${i}]`, `row length must equal rpmAxis (${rpmAxis.length})`, ecu.ignAdvMapDeg[i]?.length);
    }
    for (let j = 0; j < rpmAxis.length; j++) {
      assertNum(ecu.veMap[i][j], `ecuCalibration.veMap[${i}][${j}]`, 0.05, 1.50);
      assertNum(ecu.ignAdvMapDeg[i][j], `ecuCalibration.ignAdvMapDeg[${i}][${j}]`, -15.0, 60.0);
    }
  }
  if (!Array.isArray(ecu.dwellTableS) || ecu.dwellTableS.length !== vbatAxis.length) {
    fail('ecuCalibration.dwellTableS', `length must equal vbatAxisV (${vbatAxis.length})`, ecu.dwellTableS?.length);
  }
  if (!Array.isArray(ecu.injDeadTableS) || ecu.injDeadTableS.length !== vbatAxis.length) {
    fail('ecuCalibration.injDeadTableS', `length must equal vbatAxisV (${vbatAxis.length})`, ecu.injDeadTableS?.length);
  }
  for (let i = 0; i < vbatAxis.length; i++) {
    assertNum(ecu.dwellTableS[i], `ecuCalibration.dwellTableS[${i}]`, 0.0, 0.015);
    assertNum(ecu.injDeadTableS[i], `ecuCalibration.injDeadTableS[${i}]`, 0.0, 0.010);
  }
  assertNum(ecu.idleRpmWarm, 'ecuCalibration.idleRpmWarm', 400.0, 3000.0);
  assertNum(ecu.idleRpmCold, 'ecuCalibration.idleRpmCold', 500.0, 3500.0);
  assertNum(ecu.rpmRevLimit, 'ecuCalibration.rpmRevLimit', 1500.0, 18000.0);
  assertNum(ecu.rpmRevHyst, 'ecuCalibration.rpmRevHyst', 50.0, 1000.0);
  if (ecu.pBoostTargetMaxPa !== undefined) assertNum(ecu.pBoostTargetMaxPa, 'ecuCalibration.pBoostTargetMaxPa', 1.0e5, 5.0e5);
  const pRailMin = ecu.pRailTargetMinPa !== undefined ? assertNum(ecu.pRailTargetMinPa, 'ecuCalibration.pRailTargetMinPa', 1.0e5, 1.0e8) : null;
  const pRailMax = ecu.pRailTargetMaxPa !== undefined ? assertNum(ecu.pRailTargetMaxPa, 'ecuCalibration.pRailTargetMaxPa', 1.0e5, 3.0e8) : null;
  if (pRailMin !== null && pRailMax !== null && pRailMax < pRailMin) {
    fail('ecuCalibration.pRailTargetMaxPa', 'must be >= pRailTargetMinPa', pRailMax);
  }
  assertObject(ecu.limpLimits, 'ecuCalibration.limpLimits', ['rpmLimit', 'etcMax', 'boostMaxPa', 'railMaxPa'], ['rpmLimit', 'etcMax', 'boostMaxPa', 'railMaxPa']);
  assertNum(ecu.limpLimits.rpmLimit, 'ecuCalibration.limpLimits.rpmLimit', 1000.0, 5000.0);
  assertNum(ecu.limpLimits.etcMax, 'ecuCalibration.limpLimits.etcMax', 0.05, 0.60);
  assertNum(ecu.limpLimits.boostMaxPa, 'ecuCalibration.limpLimits.boostMaxPa', 1.0e5, 2.5e5);
  assertNum(ecu.limpLimits.railMaxPa, 'ecuCalibration.limpLimits.railMaxPa', 1.0e5, 1.5e8);
}

class PodWriter {
  constructor() {
    this.buf = new ArrayBuffer(ENGINE_PROFILE_POD_SIZE);
    this.u8 = new Uint8Array(this.buf);
    this.dv = new DataView(this.buf);
  }
  setU32(name, val) {
    this.dv.setUint32(POD_FIELD_BY_NAME[name].offset, val >>> 0, true);
  }
  setI32(name, val) {
    this.dv.setInt32(POD_FIELD_BY_NAME[name].offset, val | 0, true);
  }
  setI32At(name, idx, val) {
    const f = POD_FIELD_BY_NAME[name];
    if (idx < 0 || idx >= f.len) throw new RangeError(`${name}[${idx}]`);
    this.dv.setInt32(f.offset + idx * 4, val | 0, true);
  }
  setF64(name, val) {
    this.dv.setFloat64(POD_FIELD_BY_NAME[name].offset, val, true);
  }
  setF64At(name, idx, val) {
    const f = POD_FIELD_BY_NAME[name];
    if (idx < 0 || idx >= f.len) throw new RangeError(`${name}[${idx}]`);
    this.dv.setFloat64(f.offset + idx * 8, val, true);
  }
  setF64Mat(name, row, col, val) {
    const f = POD_FIELD_BY_NAME[name];
    if (row < 0 || row >= f.rows || col < 0 || col >= f.cols) throw new RangeError(`${name}[${row}][${col}]`);
    this.dv.setFloat64(f.offset + (row * f.cols + col) * 8, val, true);
  }
  setBytes(name, srcBytes) {
    const f = POD_FIELD_BY_NAME[name];
    const n = Math.min(f.bytes, srcBytes.length);
    this.u8.set(srcBytes.subarray(0, n), f.offset);
  }
  setCstr(name, text) {
    const f = POD_FIELD_BY_NAME[name];
    const enc = new TextEncoder().encode(text ?? '');
    const n = Math.min(f.bytes - 1, enc.length);
    this.u8.set(enc.subarray(0, n), f.offset);
    this.u8[f.offset + n] = 0;
  }
}

function isDieselFuelMode(fuelMode) {
  return (
    fuelMode === 'CRDI_DIESEL' ||
    fuelMode === 'CI_VE_ROTARY' ||
    fuelMode === 'CI_INLINE_PUMP' ||
    fuelMode === 'CI_PDE_EUI'
  );
}

export function lowerEngineSpecToPOD(spec) {
  validateEngineSpec(spec);

  const canonJson = canonicalJsonStringify(spec);
  const shaBytes = sha256Bytes(canonJson);
  const shaHex = Array.from(shaBytes, (b) => b.toString(16).padStart(2, '0')).join('');

  const lay = spec.layout;
  const ccp = spec.crankConrodPiston;
  const vt = spec.valvetrain;
  const gp = spec.gasPath1D;
  const cf = spec.combustionAndFuel;
  const tw = spec.turboWastegate;
  const cl = spec.coolingAndLubrication;
  const bm = spec.balanceAndMounts;
  const es = spec.electricalAndSensors;
  const ecu = spec.ecuCalibration;
  const isDsl = isDieselFuelMode(cf.fuelMode);

  const w = new PodWriter();

  // Block 0: ABI Header & Identity
  w.setU32('magic', ENGINE_PROFILE_MAGIC);
  w.setU32('abi_version', ENGINE_PROFILE_ABI_VERSION);
  w.setU32('struct_size', ENGINE_PROFILE_POD_SIZE);
  w.setU32('profile_flags', 0);
  w.setBytes('spec_sha256', shaBytes);
  w.setCstr('engine_id', spec.engineId);
  w.setCstr('engine_name', spec.name ?? spec.engineId);

  // Block 1: Integer Configuration Fields
  w.setI32('layout_type', LAYOUT_ENUM[lay.layoutType]);
  w.setI32('n_cyl', lay.nCylinders);
  w.setI32('n_pins', lay.nPins);
  w.setI32('n_strokes', lay.nStrokes);
  const cws = lay.counterweights ?? [];
  w.setI32('n_cw', cws.length);
  w.setI32('flywheel_ring_gear_teeth', ccp.flywheel?.ringGearTeeth ?? 132);

  const sortedCyls = [...lay.cylinders].sort((a, b) => a.cylIndex - b.cylIndex);
  const fireOrder = [...sortedCyls].sort((a, b) => a.fireOffsetRad - b.fireOffsetRad).map((c) => c.cylIndex);
  for (let k = 0; k < lay.nCylinders; k++) {
    w.setI32At('cyl_pin_id', k, sortedCyls[k].pinId);
    w.setI32At('firing_order', k, fireOrder[k]);
  }

  const vtArchInt = VT_ARCH_ENUM[vt.arch];
  w.setI32('vt_arch', vtArchInt);
  w.setI32('vt_follower', VT_FOLLOWER_ENUM[vt.follower]);
  w.setI32('n_in_valves', vt.intakeValveCount);
  w.setI32('n_ex_valves', vt.exhaustValveCount);
  const tdTypeInt = TD_TYPE_ENUM[vt.timingDrive.driveType];
  w.setI32('td_type', tdTypeInt);
  w.setI32('td_z_crank', vt.timingDrive.zCrank);
  w.setI32('td_z_cam', vt.timingDrive.zCam);

  w.setI32('enable_1d_euler', gp.enable1dEuler ? 1 : 0);
  w.setI32('throttle_type', THROTTLE_TYPE_ENUM[gp.throttleType]);
  w.setI32('idle_sys_type', IDLE_SYS_ENUM[gp.idleSysType]);
  w.setI32('max_substeps', gp.maxSubsteps ?? 64);
  w.setI32('in_runner_n_cells', gp.intakeRunner.nCells);
  w.setI32('in_runner_enable_friction', gp.intakeRunner.enableFriction ? 1 : 0);
  w.setI32('in_runner_enable_wall_ht', gp.intakeRunner.enableWallHt ? 1 : 0);
  w.setI32('ex_runner_n_cells', gp.exhaustRunner.nCells);
  w.setI32('ex_runner_enable_friction', gp.exhaustRunner.enableFriction ? 1 : 0);
  w.setI32('ex_runner_enable_wall_ht', gp.exhaustRunner.enableWallHt ? 1 : 0);

  w.setI32('fuel_mode', FUEL_MODE_ENUM[cf.fuelMode]);
  w.setI32('fuel_kind', FUEL_KIND_ENUM[cf.fuelKind]);
  w.setI32('thermo_model', THERMO_MODEL_ENUM[cf.thermoModel]);
  w.setI32('ht_model', HT_MODEL_ENUM[cf.htModel ?? 'WOSCHNI']);
  w.setI32('id_model', ID_MODEL_ENUM[cf.idModel ?? (isDsl ? 'ARRHENIUS' : 'NONE')]);
  w.setI32('has_dpf', (cf.hasDpf ?? isDsl) ? 1 : 0);

  w.setI32('turbo_enabled', tw.enabled ? 1 : 0);
  w.setI32('block_material', MATERIAL_ENUM[cl.blockMaterial]);
  w.setI32('head_material', MATERIAL_ENUM[cl.headMaterial]);
  w.setI32('coolant_pump_drive', COOL_PUMP_ENUM[cl.coolantPumpDrive]);
  w.setI32('oil_grade', OIL_GRADE_ENUM[cl.oilGrade]);
  w.setI32('oil_pump_drive', OIL_PUMP_ENUM[cl.oilPumpDrive]);

  w.setI32('balancer_mode', BALANCER_MODE_ENUM[bm.balancerMode]);
  w.setI32('balancer_enabled', bm.balancerEnabled ? 1 : 0);
  w.setI32('n_mounts', bm.mounts.length);

  w.setI32('ckp_n_teeth', es.ckpWheel.nTeeth);
  w.setI32('ckp_n_missing', es.ckpWheel.nMissing);
  w.setI32('ckp_n_extra', es.ckpWheel.nExtra ?? 0);
  w.setI32('ckp_sensor_type', SENSOR_TYPE_ENUM[es.ckpWheel.sensorType]);
  w.setI32('cmp_n_teeth', es.cmpWheel.nTeeth);
  w.setI32('cmp_n_missing', es.cmpWheel.nMissing);
  w.setI32('cmp_sensor_type', SENSOR_TYPE_ENUM[es.cmpWheel.sensorType]);
  w.setI32('batt_n_series', es.battery.nSeries);
  w.setI32('batt_n_parallel', es.battery.nParallel ?? 1);
  let diffMask = 0;
  for (const pinName of es.harness.differentialSensorPins) {
    diffMask |= (1 << HARNESS_PIN_BITS[pinName]);
  }
  w.setU32('differential_sens_mask', diffMask >>> 0);

  w.setI32('ecu_n_rpm_bins', ecu.rpmAxis.length);
  w.setI32('ecu_n_load_bins', ecu.loadAxisPa.length);
  w.setI32('ecu_n_vbat_bins', ecu.vbatAxisV.length);
  w.setI32('_pad_int0', 0);

  // Block 2: Double-Precision Physics & Calibration Fields
  w.setF64('t_init_K', 358.15);
  w.setF64('bore_pitch_m', lay.borePitchM ?? 0.095);
  for (let k = 0; k < lay.nCylinders; k++) {
    w.setF64At('cyl_bank_angle_rad', k, sortedCyls[k].bankAngleRad);
    w.setF64At('cyl_pin_phase_rad', k, sortedCyls[k].pinPhaseRad);
    w.setF64At('cyl_fire_offset_rad', k, sortedCyls[k].fireOffsetRad);
    w.setF64At('cyl_z_pos_m', k, sortedCyls[k].zPosM);
  }
  for (let k = 0; k < cws.length; k++) {
    w.setF64At('cw_mr_kgm', k, cws[k].mrKgM);
    w.setF64At('cw_phase_rad', k, cws[k].phaseRad);
    w.setF64At('cw_z_pos_m', k, cws[k].zPosM);
  }

  w.setF64('bore_m', ccp.boreM);
  w.setF64('stroke_m', ccp.strokeM);
  w.setF64('conrod_length_m', ccp.conrodLengthM);
  w.setF64('wrist_pin_offset_m', ccp.wristPinOffsetM);
  w.setF64('compression_ratio', ccp.compressionRatio);
  w.setF64('piston_mass_kg', ccp.pistonMassKg);
  w.setF64('rod_mass_kg', ccp.rodMassKg);
  w.setF64('rod_com_ratio', ccp.rodComRatio);
  w.setF64('crank_inertia_kgm2', ccp.crankInertiaKgM2);
  const defaultSkirt = Math.max(0.024, ccp.boreM - Math.min(0.00014, ccp.boreM * 0.002));
  w.setF64('piston_skirt_cold_diam_m', ccp.pistonSkirtColdDiamM ?? defaultSkirt);
  w.setF64('piston_cte_per_K', ccp.pistonCtePerK ?? 22.0e-6);
  w.setF64('ring_end_gap_m', ccp.ringEndGapM ?? 0.00030);
  w.setF64('ring_tension_N', ccp.ringTensionN ?? 18.0);
  w.setF64('d_main_m', ccp.journals?.dMainM ?? 0.055);
  w.setF64('l_main_m', ccp.journals?.lMainM ?? 0.024);
  w.setF64('c_main_m', ccp.journals?.cMainM ?? 2.5e-5);
  w.setF64('d_rod_m', ccp.journals?.dRodM ?? 0.048);
  w.setF64('l_rod_m', ccp.journals?.lRodM ?? 0.022);
  w.setF64('c_rod_m', ccp.journals?.cRodM ?? 2.5e-5);
  w.setF64('flywheel_outer_diam_m', ccp.flywheel?.outerDiamM ?? 0.280);
  w.setF64('flywheel_mass_kg', ccp.flywheel?.massKg ?? 0.0);
  w.setF64('flywheel_inertia_kgm2', ccp.flywheel?.inertiaKgM2 ?? 0.0);

  const defaultEffMass = vtArchInt === 0 ? 0.145 : (vtArchInt === 1 ? 0.120 : 0.105);
  w.setF64('lsa_deg', vt.lsaDeg ?? 110.0);
  w.setF64('cant_angle_deg', vt.cantAngleDeg ?? 0.0);
  w.setF64('d_in_valve_m', vt.intakeValveDiamM);
  w.setF64('d_ex_valve_m', vt.exhaustValveDiamM);
  w.setF64('valve_discharge_coeff', vt.valveDischargeCoeff ?? 0.55);
  w.setF64('spring_preload_N', vt.springPreloadN);
  w.setF64('spring_rate_Nm', vt.springRateNm);
  w.setF64('effective_mass_kg', vt.effectiveMassKg ?? defaultEffMass);
  w.setF64('recess_clearance_m', vt.recessClearanceM);
  w.setF64('in_base_circle_radius_m', vt.intakeLobe.baseCircleRadiusM);
  w.setF64('in_lobe_lift_m', vt.intakeLobe.lobeLiftM);
  w.setF64('in_open_crank_deg', vt.intakeLobe.openCrankDeg);
  w.setF64('in_dur_crank_deg', vt.intakeLobe.durCrankDeg);
  w.setF64('in_vvt_phase_deg', vt.intakeLobe.vvtPhaseDeg ?? 0.0);
  w.setF64('in_rocker_ratio', vt.intakeLobe.rockerRatio);
  w.setF64('ex_base_circle_radius_m', vt.exhaustLobe.baseCircleRadiusM);
  w.setF64('ex_lobe_lift_m', vt.exhaustLobe.lobeLiftM);
  w.setF64('ex_open_crank_deg', vt.exhaustLobe.openCrankDeg);
  w.setF64('ex_dur_crank_deg', vt.exhaustLobe.durCrankDeg);
  w.setF64('ex_vvt_phase_deg', vt.exhaustLobe.vvtPhaseDeg ?? 0.0);
  w.setF64('ex_rocker_ratio', vt.exhaustLobe.rockerRatio);
  w.setF64('td_k_drive_Nm_rad', vt.timingDrive.kDriveNmRad);
  w.setF64('td_c_drive_Nms_rad', vt.timingDrive.cDriveNmsRad);
  w.setF64('td_j_cam_kgm2', vt.timingDrive.jCamKgM2);
  w.setF64('td_backlash_rad', vt.timingDrive.backlashRad ?? (tdTypeInt === 2 ? 0.004 : 0.0));

  w.setF64('throttle_diam_m', gp.throttleDiamM);
  w.setF64('throttle_cd', gp.throttleCd ?? 0.72);
  w.setF64('intake_plenum_vol_m3', gp.intakePlenumVolM3);
  w.setF64('exhaust_plenum_vol_m3', gp.exhaustPlenumVolM3);
  w.setF64('cfl_target', gp.cflTarget ?? 0.80);
  w.setF64('in_runner_length_m', gp.intakeRunner.lengthM);
  w.setF64('in_runner_diam_m', gp.intakeRunner.diamM);
  w.setF64('in_runner_roughness_m', gp.intakeRunner.roughnessM ?? 0.0);
  w.setF64('in_runner_wall_temp_K', gp.intakeRunner.wallTempK);
  w.setF64('ex_runner_length_m', gp.exhaustRunner.lengthM);
  w.setF64('ex_runner_diam_m', gp.exhaustRunner.diamM);
  w.setF64('ex_runner_roughness_m', gp.exhaustRunner.roughnessM ?? 0.0);
  w.setF64('ex_runner_wall_temp_K', gp.exhaustRunner.wallTempK);

  w.setF64('afr_stoich', cf.afrStoich);
  w.setF64('lhv_j_kg', cf.lhvJKg);
  w.setF64('ron', cf.ron ?? (isDsl ? 0.0 : 95.0));
  w.setF64('fuel_density_kg_m3', cf.fuelDensityKgM3);
  w.setF64('bulk_modulus_pa', cf.bulkModulusPa ?? (isDsl ? 1.60e9 : 1.30e9));
  w.setF64('p_inj_min_pa', cf.pInjMinPa);
  w.setF64('p_inj_max_pa', cf.pInjMaxPa);
  w.setF64('p_rail_ref_pa', cf.pRailRefPa);
  w.setF64('inj_flow_ref_kgs', cf.injFlowRefKgS);
  w.setF64('rail_vol_m3', cf.railVolM3 ?? (isDsl ? 3.5e-5 : 2.0e-4));
  w.setF64('tau_rail_s', cf.tauRailS ?? 0.030);
  w.setF64('wall_wetting_x', cf.wallWettingX ?? (isDsl ? 0.0 : 0.35));
  w.setF64('wall_wetting_tau_s', cf.wallWettingTauS ?? 0.25);
  w.setF64('wiebe_a', cf.wiebeA);
  w.setF64('wiebe_m', cf.wiebeM);
  w.setF64('si_ign_delay_deg', cf.siIgnDelayDeg ?? 4.0);
  w.setF64('si_burn_dur_deg', cf.siBurnDurDeg ?? 42.0);
  w.setF64('ci_premix_dur_deg', cf.ciPremixDurDeg ?? 12.0);
  w.setF64('ci_diff_dur_deg', cf.ciDiffDurDeg ?? 45.0);
  w.setF64('ci_diff_m', cf.ciDiffM ?? 1.0);
  w.setF64('comb_eff', cf.combEff);
  w.setF64('phi_smoke_limit', cf.phiSmokeLimit ?? (isDsl ? 0.80 : 1.0));
  w.setF64('phi_rich_clamp', cf.phiRichClamp ?? 1.25);

  w.setF64('j_turbo_kgm2', tw.jTurboKgM2);
  w.setF64('a_turb_eff_m2', tw.aTurbEffM2);
  w.setF64('a_wg_max_m2', tw.aWgMaxM2);
  w.setF64('eta_turb', tw.etaTurb);
  w.setF64('eta_comp', tw.etaComp);
  w.setF64('eta_intercooler', tw.etaIntercooler ?? (tw.enabled ? 0.65 : 0.0));
  w.setF64('omega_pr_ref_rads', tw.omegaPrRefRadS ?? 12000.0);
  w.setF64('omega_max_rads', tw.omegaMaxRadS ?? 18000.0);
  w.setF64('pr_comp_max', tw.prCompMax);
  w.setF64('p_wg_crack_pa', tw.pWgCrackPa ?? (tw.enabled ? 1.75e5 : 1.0e5));
  w.setF64('p_wg_full_pa', tw.pWgFullPa ?? (tw.enabled ? 2.15e5 : 1.0e5));
  w.setF64('p_overboost_pa', tw.pOverboostPa);
  w.setF64('a_egr_max_m2', tw.aEgrMaxM2 ?? 1.6e-4);

  w.setF64('vol_block_metal_m3', cl.volBlockMetalM3);
  w.setF64('vol_head_metal_m3', cl.volHeadMetalM3);
  w.setF64('m_internals_kg', cl.mInternalsKg ?? 35.0);
  w.setF64('thermostat_crack_K', cl.thermostatCrackK ?? 355.15);
  w.setF64('thermostat_full_K', cl.thermostatFullK ?? 368.15);
  w.setF64('p_cap_gauge_pa', cl.pCapGaugePa ?? 1.1e5);
  w.setF64('t_overheat_K', cl.tOverheatK ?? 383.15);
  w.setF64('oil_relief_crack_pa', cl.oilReliefCrackPa ?? 4.5e5);
  w.setF64('oil_min_diag_pa', cl.oilMinDiagPa ?? 7.5e4);

  const defSpeedRatio = bm.balancerMode === '2X_TWIN' ? 2.0 : 1.0;
  w.setF64('bal_speed_ratio', bm.speedRatio ?? defSpeedRatio);
  w.setF64('bal_mr_per_weight_kgm', bm.mrPerWeightKgM ?? 0.0);
  w.setF64('bal_phase_base_rad', bm.phaseBaseRad ?? 0.0);
  w.setF64('bal_z_arm_m', bm.zArmM ?? 0.14);
  w.setF64('m_static_kg', bm.mStaticKg);
  for (let i = 0; i < 3; i++) {
    w.setF64At('cg0_m', i, bm.cg0M[i]);
  }
  w.setF64At('inertia_principal_kgm2', 0, bm.inertiaPrincipalKgM2.Ixx);
  w.setF64At('inertia_principal_kgm2', 1, bm.inertiaPrincipalKgM2.Iyy);
  w.setF64At('inertia_principal_kgm2', 2, bm.inertiaPrincipalKgM2.Izz);
  for (let m = 0; m < bm.mounts.length; m++) {
    for (let j = 0; j < 3; j++) {
      w.setF64Mat('mount_pos_m', m, j, bm.mounts[m].positionM[j]);
      w.setF64Mat('mount_stiffness_nm', m, j, bm.mounts[m].stiffnessNm[j]);
      w.setF64Mat('mount_damping_nsm', m, j, bm.mounts[m].dampingNsm[j]);
    }
  }

  let cmpTdcOff = 268.5;
  if (es.cmpWheel.refRiseDeg >= 0.0) {
    const thetaCrankRise = (((es.cmpWheel.refRiseDeg + 360.0 - es.ckpWheel.tdcOffsetDeg) % 720.0) + 720.0) % 720.0;
    cmpTdcOff = (((360.0 - 0.5 * thetaCrankRise) % 360.0) + 360.0) % 360.0;
  }
  w.setF64('ckp_tdc_offset_deg', es.ckpWheel.tdcOffsetDeg);
  w.setF64('ckp_airgap_m', es.ckpWheel.airgapM);
  w.setF64('ckp_outer_diam_m', es.ckpWheel.outerDiamM ?? 0.150);
  w.setF64('cmp_ref_rise_deg', es.cmpWheel.refRiseDeg);
  w.setF64('cmp_corr_tol_deg', es.cmpWheel.corrTolDeg);
  w.setF64('cmp_tdc_offset_deg', cmpTdcOff);
  w.setF64('batt_cell_capacity_C', es.battery.cellCapacityC);
  w.setF64('batt_r_cell_ref_Ohm', es.battery.rCellRefOhm);
  w.setF64('starter_gear_ratio', es.starter.gearRatio);
  w.setF64('starter_kt_Nm_per_A', es.starter.kTNmPerA);
  w.setF64('starter_ke_Vs_per_rad', es.starter.kEVsPerRad);
  w.setF64('starter_r_armature_Ohm', es.starter.rArmatureOhm);
  w.setF64('alt_belt_ratio', es.alternator.beltRatio);
  w.setF64('alt_i_max_A', es.alternator.iMaxA);
  w.setF64('alt_v_set_ref_V', es.alternator.vSetRefV);
  w.setF64('gnd_strap_length_m', es.harness.gndStrapLengthM);
  w.setF64('gnd_strap_area_m2', es.harness.gndStrapAreaM2);

  for (let j = 0; j < ecu.rpmAxis.length; j++) w.setF64At('rpm_axis', j, ecu.rpmAxis[j]);
  for (let i = 0; i < ecu.loadAxisPa.length; i++) {
    w.setF64At('load_axis_pa', i, ecu.loadAxisPa[i]);
    for (let j = 0; j < ecu.rpmAxis.length; j++) {
      w.setF64Mat('ve_map', i, j, ecu.veMap[i][j]);
      w.setF64Mat('ign_adv_map_deg', i, j, ecu.ignAdvMapDeg[i][j]);
    }
  }
  for (let i = 0; i < ecu.vbatAxisV.length; i++) {
    w.setF64At('vbat_axis_V', i, ecu.vbatAxisV[i]);
    w.setF64At('dwell_table_s', i, ecu.dwellTableS[i]);
    w.setF64At('inj_dead_table_s', i, ecu.injDeadTableS[i]);
  }
  w.setF64('idle_rpm_warm', ecu.idleRpmWarm);
  w.setF64('idle_rpm_cold', ecu.idleRpmCold);
  w.setF64('rpm_rev_limit', ecu.rpmRevLimit);
  w.setF64('rpm_rev_hyst', ecu.rpmRevHyst);
  w.setF64('p_boost_target_max_pa', ecu.pBoostTargetMaxPa ?? (tw.enabled ? 2.0e5 : 1.01325e5));
  w.setF64('p_rail_target_min_pa', ecu.pRailTargetMinPa ?? (isDsl ? 3.5e7 : 3.5e5));
  w.setF64('p_rail_target_max_pa', ecu.pRailTargetMaxPa ?? (isDsl ? 1.6e8 : 3.5e5));
  w.setF64('limp_rpm_limit', ecu.limpLimits.rpmLimit);
  w.setF64('limp_etc_max', ecu.limpLimits.etcMax);
  w.setF64('limp_boost_max_pa', ecu.limpLimits.boostMaxPa);
  w.setF64('limp_rail_max_pa', ecu.limpLimits.railMaxPa);

  const dispL = (nCyl => {
    const ap = 0.25 * PI * ccp.boreM * ccp.boreM;
    const r = 0.5 * ccp.strokeM;
    const sTdc = Math.sqrt((ccp.conrodLengthM + r) ** 2 - ccp.wristPinOffsetM ** 2);
    const sBdc = Math.sqrt((ccp.conrodLengthM - r) ** 2 - ccp.wristPinOffsetM ** 2);
    return nCyl * ap * (sTdc - sBdc) * 1000.0;
  })(lay.nCylinders);

  return {
    podBytes: w.u8,
    podBuffer: w.buf,
    sha256Bytes: shaBytes,
    sha256Hex: shaHex,
    spec,
    summary: {
      engineId: spec.engineId,
      engineName: spec.name ?? spec.engineId,
      layoutType: lay.layoutType,
      layoutInt: LAYOUT_ENUM[lay.layoutType],
      nCylinders: lay.nCylinders,
      fuelMode: cf.fuelMode,
      isDiesel: isDsl ? 1 : 0,
      turboEnabled: tw.enabled,
      compressionRatio: ccp.compressionRatio,
      displacementL: Number(dispL.toFixed(3)),
      valveSummary: `${vt.intakeValveCount * lay.nCylinders + vt.exhaustValveCount * lay.nCylinders}V (${vt.intakeValveCount}I/${vt.exhaustValveCount}E per cyl)`,
      ecuMapSize: `${ecu.rpmAxis.length}x${ecu.loadAxisPa.length}`,
      balancerMode: bm.balancerMode,
      ckpDesc: `${es.ckpWheel.nTeeth}-${es.ckpWheel.nMissing} ${es.ckpWheel.sensorType}`,
    },
  };
}

export function loadEngineSpecSafe(jsonOrObj) {
  try {
    const parsed = typeof jsonOrObj === 'string' ? JSON.parse(jsonOrObj) : jsonOrObj;
    const lowered = lowerEngineSpecToPOD(parsed);
    return { ok: true, ...lowered };
  } catch (err) {
    if (err instanceof EngineSpecValidationError) {
      return {
        ok: false,
        code: err.code,
        field: err.field,
        message: err.message,
        error: err,
      };
    }
    return {
      ok: false,
      code: SIM_ERR_CONFIG,
      field: 'json',
      message: err?.message ?? String(err),
      error: err,
    };
  }
}

export function formatProfileErrField(errFieldInt) {
  return ENGINE_PROFILE_ERR_NAMES[errFieldInt | 0] ?? `ERR_CODE_${errFieldInt | 0}`;
}
