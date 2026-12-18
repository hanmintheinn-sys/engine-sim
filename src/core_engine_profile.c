#include "core_engine_profile.h"
#include "core_harness.h"
#include "core_cooling.h"
#include "core_oil.h"
#include "core_oil_circuit.h"
#include "core_timing_drive.h"
#include "core_trigger_wheel.h"
#include "core_flywheel_starter.h"
#include "core_intake_air.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int ep_fail(int32_t *out_err_field, EngineProfileErrField field)
{
    if (out_err_field) {
        *out_err_field = (int32_t)field;
    }
    return (int)SIM_ERR_CONFIG;
}

static int ep_in_range(double x, double lo, double hi)
{
    return isfinite(x) && x >= lo && x <= hi;
}

static int ep_in_range_ex_lo(double x, double lo, double hi)
{
    return isfinite(x) && x > lo && x <= hi;
}

static int ep_in_range_ex_hi(double x, double lo, double hi)
{
    return isfinite(x) && x >= lo && x < hi;
}

int core_profile_validate(const EngineProfilePOD *pod, int32_t *out_err_field)
{
    int k, j;
    int seen_fo[KIN_MAX_CYL];
    double cycle_period;

    if (out_err_field) {
        *out_err_field = (int32_t)EP_ERR_NONE;
    }
    if (!pod) {
        return ep_fail(out_err_field, EP_ERR_NULL);
    }
    if (pod->magic != ENGINE_PROFILE_MAGIC) {
        return ep_fail(out_err_field, EP_ERR_MAGIC);
    }
    if (pod->abi_version != ENGINE_PROFILE_ABI_VERSION) {
        return ep_fail(out_err_field, EP_ERR_ABI_VERSION);
    }
    if (pod->struct_size != (uint32_t)sizeof(EngineProfilePOD)) {
        return ep_fail(out_err_field, EP_ERR_STRUCT_SIZE);
    }
    if (!ep_in_range_ex_lo(pod->t_init_K, 220.0, 500.0)) {
        return ep_fail(out_err_field, EP_ERR_T_INIT);
    }

    /* 1. Layout & Firing Order */
    if (pod->layout_type < 0 || pod->layout_type > ENGINE_LAYOUT_CUSTOM) {
        return ep_fail(out_err_field, EP_ERR_LAYOUT_TYPE);
    }
    if (pod->n_cyl < 1 || pod->n_cyl > KIN_MAX_CYL) {
        return ep_fail(out_err_field, EP_ERR_N_CYL);
    }
    if (pod->n_pins < 1 || pod->n_pins > KIN_MAX_PINS) {
        return ep_fail(out_err_field, EP_ERR_N_PINS);
    }
    if (pod->n_strokes != 2 && pod->n_strokes != 4) {
        return ep_fail(out_err_field, EP_ERR_N_STROKES);
    }
    if (pod->n_cw < 0 || pod->n_cw > KIN_MAX_CW) {
        return ep_fail(out_err_field, EP_ERR_N_CW);
    }
    if (!ep_in_range_ex_lo(pod->bore_pitch_m, 0.02, 0.50)) {
        return ep_fail(out_err_field, EP_ERR_BORE_PITCH);
    }

    memset(seen_fo, 0, sizeof(seen_fo));
    cycle_period = (pod->n_strokes == 2) ? CORE_TWO_PI : CORE_FOUR_PI;

    for (k = 0; k < pod->n_cyl; ++k) {
        int32_t fo = pod->firing_order[k];
        double phase_chk, dist;

        if (fo < 0 || fo >= pod->n_cyl || seen_fo[fo]) {
            return ep_fail(out_err_field, EP_ERR_FIRING_ORDER);
        }
        seen_fo[fo] = 1;

        if (pod->cyl_pin_id[k] < 0 || pod->cyl_pin_id[k] >= pod->n_pins) {
            return ep_fail(out_err_field, EP_ERR_CYL_PIN_ID);
        }
        if (!ep_in_range(pod->cyl_bank_angle_rad[k], -CORE_PI - 1.0e-12, CORE_PI + 1.0e-12) ||
            !ep_in_range_ex_hi(pod->cyl_pin_phase_rad[k], 0.0, CORE_TWO_PI) ||
            !ep_in_range_ex_hi(pod->cyl_fire_offset_rad[k], 0.0, cycle_period)) {
            return ep_fail(out_err_field, EP_ERR_CYL_PHASE);
        }
        for (j = k + 1; j < pod->n_cyl; ++j) {
            if (fabs(pod->cyl_fire_offset_rad[k] - pod->cyl_fire_offset_rad[j]) < 1.0e-6) {
                return ep_fail(out_err_field, EP_ERR_FIRING_ORDER);
            }
        }
        phase_chk = fmod(pod->cyl_fire_offset_rad[k] + pod->cyl_pin_phase_rad[k] - pod->cyl_bank_angle_rad[k],
                         CORE_TWO_PI);
        if (phase_chk < 0.0) {
            phase_chk += CORE_TWO_PI;
        }
        dist = core_min(phase_chk, CORE_TWO_PI - phase_chk);
        if (dist > 1.0e-9) {
            return ep_fail(out_err_field, EP_ERR_CYL_PHASE);
        }
        if (!ep_in_range(pod->cyl_z_pos_m[k], -3.0, 3.0)) {
            return ep_fail(out_err_field, EP_ERR_CYL_Z_POS);
        }
    }

    for (k = 0; k < pod->n_cw; ++k) {
        if (!ep_in_range(pod->cw_mr_kgm[k], 0.0, 5.0) ||
            !ep_in_range_ex_hi(pod->cw_phase_rad[k], 0.0, CORE_TWO_PI) ||
            !ep_in_range(pod->cw_z_pos_m[k], -3.0, 3.0)) {
            return ep_fail(out_err_field, EP_ERR_CW);
        }
    }

    /* 2. Crank / Conrod / Piston / Bearings / Flywheel */
    if (!ep_in_range(pod->bore_m, 0.025, 0.300) ||
        !ep_in_range(pod->stroke_m, 0.025, 0.350)) {
        return ep_fail(out_err_field, EP_ERR_BORE_STROKE);
    }
    if (!ep_in_range(pod->conrod_length_m, 0.050, 0.800) ||
        !ep_in_range(pod->wrist_pin_offset_m, -0.020, 0.020) ||
        pod->conrod_length_m <= 0.5 * pod->stroke_m + fabs(pod->wrist_pin_offset_m)) {
        return ep_fail(out_err_field, EP_ERR_CONROD_GEOM);
    }
    if (!ep_in_range_ex_lo(pod->compression_ratio, 1.0, 30.0)) {
        return ep_fail(out_err_field, EP_ERR_COMPRESSION_RATIO);
    }
    if (!ep_in_range(pod->piston_mass_kg, 0.05, 10.0) ||
        !ep_in_range(pod->rod_mass_kg, 0.08, 15.0) ||
        !isfinite(pod->rod_com_ratio) || pod->rod_com_ratio <= 0.0 || pod->rod_com_ratio >= 1.0 ||
        !ep_in_range_ex_lo(pod->crank_inertia_kgm2, 0.001, 20.0)) {
        return ep_fail(out_err_field, EP_ERR_MASS_INERTIA);
    }
    if (!ep_in_range(pod->piston_skirt_cold_diam_m, 0.024, 0.300) ||
        pod->piston_skirt_cold_diam_m >= pod->bore_m ||
        !ep_in_range(pod->piston_cte_per_K, 5.0e-6, 40.0e-6) ||
        !ep_in_range(pod->ring_end_gap_m, 0.00005, 0.002) ||
        !ep_in_range(pod->ring_tension_N, 2.0, 100.0)) {
        return ep_fail(out_err_field, EP_ERR_PISTON_RINGS);
    }
    if (!ep_in_range(pod->d_main_m, 0.020, 0.200) ||
        !ep_in_range(pod->l_main_m, 0.010, 0.120) ||
        !ep_in_range(pod->c_main_m, 5.0e-6, 2.0e-4) ||
        !ep_in_range(pod->d_rod_m, 0.018, 0.180) ||
        !ep_in_range(pod->l_rod_m, 0.010, 0.120) ||
        !ep_in_range(pod->c_rod_m, 5.0e-6, 2.0e-4)) {
        return ep_fail(out_err_field, EP_ERR_JOURNALS);
    }
    if (!ep_in_range(pod->flywheel_outer_diam_m, 0.12, 0.70) ||
        pod->flywheel_ring_gear_teeth < 60 || pod->flywheel_ring_gear_teeth > 220 ||
        !(pod->flywheel_mass_kg == 0.0 || ep_in_range(pod->flywheel_mass_kg, 1.0, 80.0)) ||
        !(pod->flywheel_inertia_kgm2 == 0.0 || ep_in_range(pod->flywheel_inertia_kgm2, 0.01, 5.0))) {
        return ep_fail(out_err_field, EP_ERR_FLYWHEEL);
    }

    /* 3. Valvetrain & Timing Drive */
    if (pod->vt_arch < VT_OHV_INBLOCK || pod->vt_arch > VT_DOHC ||
        pod->vt_follower < FOLLOWER_FLAT || pod->vt_follower > FOLLOWER_BUCKET ||
        pod->td_type < TD_BELT || pod->td_type > TD_GEAR) {
        return ep_fail(out_err_field, EP_ERR_VALVETRAIN_ENUM);
    }
    if (pod->n_in_valves < 1 || pod->n_in_valves > 3 ||
        pod->n_ex_valves < 1 || pod->n_ex_valves > 3 ||
        !ep_in_range(pod->d_in_valve_m, 0.012, 0.090) ||
        !ep_in_range(pod->d_ex_valve_m, 0.010, 0.080) ||
        !ep_in_range(pod->valve_discharge_coeff, 0.30, 0.90)) {
        return ep_fail(out_err_field, EP_ERR_VALVE_COUNT_DIAM);
    }
    if (!ep_in_range(pod->lsa_deg, 90.0, 135.0) ||
        !ep_in_range(pod->cant_angle_deg, -45.0, 45.0) ||
        !ep_in_range(pod->spring_preload_N, 50.0, 1500.0) ||
        !ep_in_range(pod->spring_rate_Nm, 5000.0, 200000.0) ||
        !ep_in_range(pod->effective_mass_kg, 0.03, 0.60) ||
        !ep_in_range(pod->recess_clearance_m, 0.0, 0.015)) {
        return ep_fail(out_err_field, EP_ERR_VALVE_SPRING);
    }
    if (!ep_in_range(pod->in_base_circle_radius_m, 0.008, 0.050) ||
        !ep_in_range(pod->in_lobe_lift_m, 0.002, 0.025) ||
        !ep_in_range_ex_hi(pod->in_open_crank_deg, 0.0, 720.0) ||
        !ep_in_range(pod->in_dur_crank_deg, 80.0, 360.0) ||
        !ep_in_range(pod->in_vvt_phase_deg, -60.0, 60.0) ||
        !ep_in_range(pod->in_rocker_ratio, 0.5, 2.5) ||
        !ep_in_range(pod->ex_base_circle_radius_m, 0.008, 0.050) ||
        !ep_in_range(pod->ex_lobe_lift_m, 0.002, 0.025) ||
        !ep_in_range_ex_hi(pod->ex_open_crank_deg, 0.0, 720.0) ||
        !ep_in_range(pod->ex_dur_crank_deg, 80.0, 360.0) ||
        !ep_in_range(pod->ex_vvt_phase_deg, -60.0, 60.0) ||
        !ep_in_range(pod->ex_rocker_ratio, 0.5, 2.5)) {
        return ep_fail(out_err_field, EP_ERR_CAM_LOBE);
    }
    if (pod->td_z_crank < 12 || pod->td_z_crank > 60 ||
        pod->td_z_cam < 24 || pod->td_z_cam > 120 ||
        !ep_in_range(pod->td_k_drive_Nm_rad, 100.0, 50000.0) ||
        !ep_in_range(pod->td_c_drive_Nms_rad, 0.01, 50.0) ||
        !ep_in_range(pod->td_j_cam_kgm2, 1.0e-4, 0.2) ||
        !ep_in_range(pod->td_backlash_rad, 0.0, 0.05)) {
        return ep_fail(out_err_field, EP_ERR_TIMING_DRIVE);
    }

    /* 4. 1D Gas Path */
    if ((pod->enable_1d_euler != 0 && pod->enable_1d_euler != 1) ||
        pod->throttle_type < THROT_CABLE || pod->throttle_type > THROT_DIESEL_NONE ||
        pod->idle_sys_type < IDLE_NONE_ETC || pod->idle_sys_type > IDLE_AIR_SCREW) {
        return ep_fail(out_err_field, EP_ERR_GAS_PATH_ENUM);
    }
    if (!ep_in_range(pod->throttle_diam_m, 0.015, 0.150) ||
        !ep_in_range(pod->throttle_cd, 0.40, 0.95) ||
        !ep_in_range(pod->intake_plenum_vol_m3, 0.0002, 0.050) ||
        !ep_in_range(pod->exhaust_plenum_vol_m3, 0.0002, 0.050)) {
        return ep_fail(out_err_field, EP_ERR_THROTTLE_PLENUM);
    }
    if (!ep_in_range(pod->cfl_target, 0.10, 0.95) ||
        pod->max_substeps < 8 || pod->max_substeps > 64 ||
        pod->in_runner_n_cells < PIPE_MIN_RUNNER_CELLS || pod->in_runner_n_cells > PIPE_MAX_CELLS ||
        pod->ex_runner_n_cells < PIPE_MIN_RUNNER_CELLS || pod->ex_runner_n_cells > PIPE_MAX_CELLS ||
        (pod->in_runner_enable_friction != 0 && pod->in_runner_enable_friction != 1) ||
        (pod->in_runner_enable_wall_ht != 0 && pod->in_runner_enable_wall_ht != 1) ||
        (pod->ex_runner_enable_friction != 0 && pod->ex_runner_enable_friction != 1) ||
        (pod->ex_runner_enable_wall_ht != 0 && pod->ex_runner_enable_wall_ht != 1) ||
        !ep_in_range(pod->in_runner_length_m, 0.05, 3.0) ||
        !ep_in_range(pod->in_runner_diam_m, 0.012, 0.20) ||
        !ep_in_range(pod->in_runner_roughness_m, 0.0, 0.002) ||
        !ep_in_range(pod->in_runner_wall_temp_K, 220.0, 1400.0) ||
        !ep_in_range(pod->ex_runner_length_m, 0.05, 3.0) ||
        !ep_in_range(pod->ex_runner_diam_m, 0.012, 0.20) ||
        !ep_in_range(pod->ex_runner_roughness_m, 0.0, 0.002) ||
        !ep_in_range(pod->ex_runner_wall_temp_K, 220.0, 1400.0)) {
        return ep_fail(out_err_field, EP_ERR_RUNNER_1D);
    }

    /* 5. Combustion & Fuel */
    if (pod->fuel_mode < ECU_MODE_SI_PFI || pod->fuel_mode >= ECU_MODE_COUNT ||
        pod->fuel_kind < EP_FUEL_KIND_GASOLINE || pod->fuel_kind > EP_FUEL_KIND_NC7H16 ||
        pod->thermo_model < EP_THERMO_NASA7_9SPECIES || pod->thermo_model > EP_THERMO_VARIABLE_CV_AIR ||
        pod->ht_model < EP_HT_WOSCHNI || pod->ht_model > EP_HT_NONE ||
        pod->id_model < EP_ID_NONE || pod->id_model > EP_ID_ARRHENIUS ||
        (pod->has_dpf != 0 && pod->has_dpf != 1)) {
        return ep_fail(out_err_field, EP_ERR_FUEL_ENUM);
    }
    if (!ep_in_range(pod->afr_stoich, 5.0, 25.0) ||
        !ep_in_range(pod->lhv_j_kg, 15.0e6, 60.0e6) ||
        !ep_in_range(pod->ron, 0.0, 120.0) ||
        !ep_in_range(pod->fuel_density_kg_m3, 600.0, 950.0) ||
        !ep_in_range(pod->bulk_modulus_pa, 0.5e9, 3.0e9) ||
        !ep_in_range(pod->p_inj_min_pa, 1.0e5, 3.0e8) ||
        !ep_in_range(pod->p_inj_max_pa, 1.0e5, 3.0e8) ||
        pod->p_inj_max_pa < pod->p_inj_min_pa ||
        !ep_in_range(pod->p_rail_ref_pa, 1.0e5, 3.0e8) ||
        !ep_in_range_ex_lo(pod->inj_flow_ref_kgs, 1.0e-5, 0.5) ||
        !ep_in_range(pod->rail_vol_m3, 5.0e-6, 1.0e-3) ||
        !ep_in_range(pod->tau_rail_s, 0.001, 0.5) ||
        !ep_in_range(pod->wall_wetting_x, 0.0, 0.9) ||
        !ep_in_range(pod->wall_wetting_tau_s, 0.005, 2.0)) {
        return ep_fail(out_err_field, EP_ERR_FUEL_PROPS);
    }
    if (!ep_in_range(pod->wiebe_a, 1.0, 10.0) ||
        !ep_in_range(pod->wiebe_m, 0.2, 6.0) ||
        !ep_in_range(pod->si_ign_delay_deg, 0.0, 20.0) ||
        !ep_in_range(pod->si_burn_dur_deg, 10.0, 120.0) ||
        !ep_in_range(pod->ci_premix_dur_deg, 2.0, 40.0) ||
        !ep_in_range(pod->ci_diff_dur_deg, 10.0, 120.0) ||
        !ep_in_range(pod->ci_diff_m, 0.2, 4.0) ||
        !ep_in_range(pod->comb_eff, 0.5, 1.0) ||
        !ep_in_range(pod->phi_smoke_limit, 0.4, 1.5) ||
        !ep_in_range(pod->phi_rich_clamp, 1.0, 3.0)) {
        return ep_fail(out_err_field, EP_ERR_COMBUSTION_WIEBE);
    }

    /* 6. Turbocharger & Wastegate */
    if ((pod->turbo_enabled != 0 && pod->turbo_enabled != 1) ||
        !ep_in_range(pod->j_turbo_kgm2, 1.0e-6, 0.05) ||
        !ep_in_range(pod->a_turb_eff_m2, 1.0e-5, 5.0e-3) ||
        !ep_in_range(pod->a_wg_max_m2, 0.0, 5.0e-3) ||
        !ep_in_range(pod->eta_turb, 0.30, 0.92) ||
        !ep_in_range(pod->eta_comp, 0.30, 0.90) ||
        !ep_in_range(pod->eta_intercooler, 0.0, 0.98) ||
        !ep_in_range(pod->omega_pr_ref_rads, 1000.0, 35000.0) ||
        !ep_in_range(pod->omega_max_rads, 2000.0, 45000.0) ||
        pod->omega_max_rads < pod->omega_pr_ref_rads ||
        !ep_in_range(pod->pr_comp_max, 1.0, 6.0) ||
        !ep_in_range(pod->p_wg_crack_pa, 1.0e5, 5.0e5) ||
        !ep_in_range(pod->p_wg_full_pa, 1.0e5, 6.0e5) ||
        pod->p_wg_full_pa < pod->p_wg_crack_pa ||
        !ep_in_range(pod->p_overboost_pa, 1.1e5, 6.0e5) ||
        !ep_in_range(pod->a_egr_max_m2, 0.0, 2.0e-3)) {
        return ep_fail(out_err_field, EP_ERR_TURBO);
    }

    /* 7. Cooling & Lubrication */
    if (pod->block_material < MAT_CAST_IRON || pod->block_material > MAT_BILLET_6061 ||
        pod->head_material < MAT_CAST_IRON || pod->head_material > MAT_BILLET_6061 ||
        pod->coolant_pump_drive < WP_DRV_BELT || pod->coolant_pump_drive > WP_DRV_ELECTRIC ||
        pod->oil_grade < OIL_SAE_0W20 || pod->oil_grade > OIL_SAE_15W50 ||
        pod->oil_pump_drive < OP_DRV_CRANK_DIRECT || pod->oil_pump_drive > OP_DRV_ELECTRIC ||
        !ep_in_range(pod->vol_block_metal_m3, 0.001, 0.25) ||
        !ep_in_range(pod->vol_head_metal_m3, 0.0005, 0.15) ||
        !ep_in_range(pod->m_internals_kg, 5.0, 500.0) ||
        !ep_in_range(pod->thermostat_crack_K, 330.0, 375.0) ||
        !ep_in_range(pod->thermostat_full_K, 340.0, 385.0) ||
        pod->thermostat_full_K <= pod->thermostat_crack_K ||
        !ep_in_range(pod->p_cap_gauge_pa, 0.0, 2.5e5) ||
        !ep_in_range(pod->t_overheat_K, 365.0, 415.0) ||
        !ep_in_range(pod->oil_relief_crack_pa, 1.5e5, 10.0e5) ||
        !ep_in_range(pod->oil_min_diag_pa, 3.0e4, 3.0e5)) {
        return ep_fail(out_err_field, EP_ERR_COOLING_LUBE);
    }

    /* 8. Balance & Mounts */
    if (pod->balancer_mode < BAL_MODE_NONE || pod->balancer_mode > BAL_MODE_1X_FORCE ||
        (pod->balancer_enabled != 0 && pod->balancer_enabled != 1) ||
        !ep_in_range(pod->bal_speed_ratio, 0.0, 4.0) ||
        !ep_in_range(pod->bal_mr_per_weight_kgm, 0.0, 0.5) ||
        !ep_in_range(pod->bal_phase_base_rad, -CORE_PI - 1.0e-12, CORE_PI + 1.0e-12) ||
        !ep_in_range(pod->bal_z_arm_m, 0.0, 1.0) ||
        !ep_in_range(pod->m_static_kg, 10.0, 2000.0)) {
        return ep_fail(out_err_field, EP_ERR_BALANCER);
    }
    for (k = 0; k < 3; ++k) {
        if (!ep_in_range(pod->cg0_m[k], -10.0, 10.0) ||
            !ep_in_range_ex_lo(pod->inertia_principal_kgm2[k], 0.05, 500.0)) {
            return ep_fail(out_err_field, EP_ERR_BALANCER);
        }
    }
    if (pod->n_mounts < 1 || pod->n_mounts > BM_MAX_MOUNTS) {
        return ep_fail(out_err_field, EP_ERR_MOUNTS);
    }
    for (k = 0; k < pod->n_mounts; ++k) {
        for (j = 0; j < 3; ++j) {
            if (!ep_in_range(pod->mount_pos_m[k][j], -10.0, 10.0) ||
                !ep_in_range_ex_lo(pod->mount_stiffness_nm[k][j], 0.0, 1.0e9) ||
                !ep_in_range(pod->mount_damping_nsm[k][j], 0.0, 1.0e7)) {
                return ep_fail(out_err_field, EP_ERR_MOUNTS);
            }
        }
    }

    /* 9. Trigger Wheels, Electrical & Harness */
    if (pod->ckp_n_teeth < 4 || pod->ckp_n_teeth > 120 ||
        pod->ckp_n_missing < 0 || pod->ckp_n_missing > 6 ||
        pod->ckp_n_missing >= pod->ckp_n_teeth ||
        pod->ckp_n_extra < 0 || pod->ckp_n_extra > 2 ||
        (pod->ckp_sensor_type != TW_SENSOR_VR && pod->ckp_sensor_type != TW_SENSOR_HALL) ||
        !ep_in_range_ex_hi(pod->ckp_tdc_offset_deg, 0.0, 360.0) ||
        !ep_in_range(pod->ckp_airgap_m, 0.0002, 0.005) ||
        !ep_in_range(pod->ckp_outer_diam_m, 0.05, 0.45) ||
        pod->cmp_n_teeth < 1 || pod->cmp_n_teeth > 24 ||
        pod->cmp_n_missing < 0 || pod->cmp_n_missing > 4 ||
        pod->cmp_n_missing >= pod->cmp_n_teeth ||
        (pod->cmp_sensor_type != TW_SENSOR_VR && pod->cmp_sensor_type != TW_SENSOR_HALL) ||
        !ep_in_range_ex_hi(pod->cmp_ref_rise_deg, -1.0, 720.0) ||
        !ep_in_range(pod->cmp_corr_tol_deg, 1.0, 45.0) ||
        !ep_in_range_ex_hi(pod->cmp_tdc_offset_deg, 0.0, 360.0)) {
        return ep_fail(out_err_field, EP_ERR_TRIGGER_WHEEL);
    }
    if (pod->batt_n_series < 3 || pod->batt_n_series > 24 ||
        pod->batt_n_parallel < 1 || pod->batt_n_parallel > 8 ||
        !ep_in_range(pod->batt_cell_capacity_C, 1.0e4, 2.0e6) ||
        !ep_in_range(pod->batt_r_cell_ref_Ohm, 1.0e-4, 0.1) ||
        !ep_in_range(pod->starter_gear_ratio, 5.0, 40.0) ||
        !ep_in_range(pod->starter_kt_Nm_per_A, 0.005, 0.5) ||
        !ep_in_range(pod->starter_ke_Vs_per_rad, 0.005, 0.5) ||
        !ep_in_range(pod->starter_r_armature_Ohm, 0.002, 0.5) ||
        !ep_in_range(pod->alt_belt_ratio, 1.0, 5.0) ||
        !ep_in_range(pod->alt_i_max_A, 20.0, 350.0) ||
        !ep_in_range(pod->alt_v_set_ref_V, 11.0, 30.0)) {
        return ep_fail(out_err_field, EP_ERR_ELECTRICAL);
    }
    if (!ep_in_range(pod->gnd_strap_length_m, 0.05, 3.0) ||
        !ep_in_range(pod->gnd_strap_area_m2, 2.0e-6, 1.0e-4)) {
        return ep_fail(out_err_field, EP_ERR_HARNESS);
    }

    /* 10. ECU Calibration Tables & Limits */
    if (pod->ecu_n_rpm_bins < 2 || pod->ecu_n_rpm_bins > ECUC_MAX_RPM_BINS ||
        pod->ecu_n_load_bins < 2 || pod->ecu_n_load_bins > ECUC_MAX_LOAD_BINS ||
        pod->ecu_n_vbat_bins < 2 || pod->ecu_n_vbat_bins > ECUC_MAX_VBAT_BINS) {
        return ep_fail(out_err_field, EP_ERR_ECU_BINS);
    }
    for (j = 0; j < pod->ecu_n_rpm_bins; ++j) {
        if (!ep_in_range(pod->rpm_axis[j], 200.0, 20000.0) ||
            (j > 0 && pod->rpm_axis[j] <= pod->rpm_axis[j - 1])) {
            return ep_fail(out_err_field, EP_ERR_ECU_AXES);
        }
    }
    for (k = 0; k < pod->ecu_n_load_bins; ++k) {
        if (!ep_in_range(pod->load_axis_pa[k], 1.0e4, 6.0e5) ||
            (k > 0 && pod->load_axis_pa[k] <= pod->load_axis_pa[k - 1])) {
            return ep_fail(out_err_field, EP_ERR_ECU_AXES);
        }
    }
    for (k = 0; k < pod->ecu_n_vbat_bins; ++k) {
        if (!ep_in_range(pod->vbat_axis_V[k], 4.0, 32.0) ||
            (k > 0 && pod->vbat_axis_V[k] <= pod->vbat_axis_V[k - 1])) {
            return ep_fail(out_err_field, EP_ERR_ECU_AXES);
        }
    }
    for (k = 0; k < pod->ecu_n_load_bins; ++k) {
        for (j = 0; j < pod->ecu_n_rpm_bins; ++j) {
            if (!ep_in_range(pod->ve_map[k][j], 0.05, 1.50) ||
                !ep_in_range(pod->ign_adv_map_deg[k][j], -15.0, 60.0)) {
                return ep_fail(out_err_field, EP_ERR_ECU_MAPS);
            }
        }
    }
    for (k = 0; k < pod->ecu_n_vbat_bins; ++k) {
        if (!ep_in_range(pod->dwell_table_s[k], 0.0, 0.015) ||
            !ep_in_range(pod->inj_dead_table_s[k], 0.0, 0.010)) {
            return ep_fail(out_err_field, EP_ERR_ECU_MAPS);
        }
    }
    if (!ep_in_range(pod->idle_rpm_warm, 400.0, 3000.0) ||
        !ep_in_range(pod->idle_rpm_cold, 500.0, 3500.0) ||
        !ep_in_range(pod->rpm_rev_limit, 1500.0, 18000.0) ||
        !ep_in_range(pod->rpm_rev_hyst, 50.0, 1000.0) ||
        !ep_in_range(pod->p_boost_target_max_pa, 1.0e5, 5.0e5) ||
        !ep_in_range(pod->p_rail_target_min_pa, 1.0e5, 1.0e8) ||
        !ep_in_range(pod->p_rail_target_max_pa, 1.0e5, 3.0e8) ||
        pod->p_rail_target_max_pa < pod->p_rail_target_min_pa ||
        !ep_in_range(pod->limp_rpm_limit, 1000.0, 5000.0) ||
        !ep_in_range(pod->limp_etc_max, 0.05, 0.60) ||
        !ep_in_range(pod->limp_boost_max_pa, 1.0e5, 2.5e5) ||
        !ep_in_range(pod->limp_rail_max_pa, 1.0e5, 1.5e8)) {
        return ep_fail(out_err_field, EP_ERR_ECU_LIMITS);
    }

    return 0;
}

static void ep_sort_firing_order(const double *fire_offsets, int n_cyl, int32_t out_order[KIN_MAX_CYL])
{
    int i, j;
    for (i = 0; i < n_cyl; ++i) {
        out_order[i] = i;
    }
    for (i = 1; i < n_cyl; ++i) {
        int32_t key = out_order[i];
        double key_fo = fire_offsets[key];
        j = i - 1;
        while (j >= 0 && fire_offsets[out_order[j]] > key_fo) {
            out_order[j + 1] = out_order[j];
            j--;
        }
        out_order[j + 1] = key;
    }
}

void core_profile_init_builtin(EngineProfilePOD *pod, int layout, int is_diesel)
{
    CrankConfig       crank_cfg;
    BlockHeadState    bh;
    BalanceMountCfg   bm_cfg;
    BalanceMountState bm_st;
    EcuCtrlState      ecuc;
    TimingDriveState  td;
    TriggerWheelCfg   tw_ckp;
    ValvetrainEditableCfg vt_edit;
    int k, i, j;
    EngineLayout lay = (layout >= (int)LAYOUT_1CYL && layout <= (int)LAYOUT_V8)
                       ? (EngineLayout)layout : LAYOUT_I4;
    int dsl = is_diesel ? 1 : 0;

    if (!pod) {
        return;
    }
    memset(pod, 0, sizeof(*pod));

    pod->magic         = ENGINE_PROFILE_MAGIC;
    pod->abi_version   = ENGINE_PROFILE_ABI_VERSION;
    pod->struct_size   = (uint32_t)sizeof(EngineProfilePOD);
    pod->profile_flags = ENGINE_PROFILE_FLAG_BUILTIN;
    snprintf(pod->engine_id, sizeof(pod->engine_id), "builtin_l%d_%s", (int)lay, dsl ? "ci" : "si");
    snprintf(pod->engine_name, sizeof(pod->engine_name), "Built-in Layout %d (%s)",
             (int)lay, dsl ? "CI CRDI" : "SI Gasoline");

    pod->t_init_K = 358.15;

    /* Match sim_cl_reset() exact geometry & masses */
    (void)core_kin_init_layout(&crank_cfg, lay,
                               0.086, 0.086, 0.143, 0.001,
                               dsl ? 17.5 : 10.5,
                               0.38, 0.55, 0.30, 0.065, 0.095, 1);

    pod->layout_type   = (int32_t)lay;
    pod->n_cyl         = (int32_t)crank_cfg.n_cyl;
    pod->n_pins        = (int32_t)crank_cfg.n_pins;
    pod->n_strokes     = (int32_t)crank_cfg.n_strokes;
    pod->n_cw          = (int32_t)crank_cfg.n_cw;
    pod->bore_pitch_m  = 0.095;
    for (k = 0; k < crank_cfg.n_cyl; ++k) {
        pod->cyl_pin_id[k]          = (int32_t)crank_cfg.pin_id[k];
        pod->cyl_bank_angle_rad[k]  = crank_cfg.bank_angle[k];
        pod->cyl_pin_phase_rad[k]   = crank_cfg.pin_phase[k];
        pod->cyl_fire_offset_rad[k] = crank_cfg.fire_offset[k];
        pod->cyl_z_pos_m[k]         = crank_cfg.z_pos[k];
    }
    ep_sort_firing_order(crank_cfg.fire_offset, crank_cfg.n_cyl, pod->firing_order);
    for (k = 0; k < crank_cfg.n_cw; ++k) {
        pod->cw_mr_kgm[k]    = crank_cfg.cw_mr[k];
        pod->cw_phase_rad[k] = crank_cfg.cw_phase[k];
        pod->cw_z_pos_m[k]   = crank_cfg.cw_z[k];
    }

    pod->bore_m                    = 0.086;
    pod->stroke_m                  = 0.086;
    pod->conrod_length_m           = 0.143;
    pod->wrist_pin_offset_m        = 0.001;
    pod->compression_ratio         = dsl ? 17.5 : 10.5;
    pod->piston_mass_kg            = 0.38;
    pod->rod_mass_kg               = 0.55;
    pod->rod_com_ratio             = 0.30;
    pod->crank_inertia_kgm2        = 0.065;
    pod->piston_skirt_cold_diam_m  = 0.08586;
    pod->piston_cte_per_K          = 22.0e-6;
    pod->ring_end_gap_m            = 0.00030;
    pod->ring_tension_N            = 18.0;
    pod->d_main_m                  = 0.055;
    pod->l_main_m                  = 0.024;
    pod->c_main_m                  = 2.5e-5;
    pod->d_rod_m                   = 0.048;
    pod->l_rod_m                   = 0.022;
    pod->c_rod_m                   = 2.5e-5;
    pod->flywheel_outer_diam_m     = 0.280;
    pod->flywheel_mass_kg          = 0.0;
    pod->flywheel_inertia_kgm2     = 0.0;
    pod->flywheel_ring_gear_teeth  = 132;

    core_valve_kin_cfg_default(&vt_edit, VT_DOHC);
    vt_edit.in_lobe.open_crank_deg = 355.0;
    vt_edit.in_lobe.dur_crank_deg  = 215.0;
    vt_edit.ex_lobe.open_crank_deg = 140.0;
    vt_edit.ex_lobe.dur_crank_deg  = 215.0;
    core_td_init_default(&td, TD_BELT);

    pod->vt_arch                   = (int32_t)vt_edit.arch;
    pod->vt_follower               = (int32_t)vt_edit.follower;
    pod->n_in_valves               = 2;
    pod->n_ex_valves               = 2;
    pod->lsa_deg                   = vt_edit.lsa_deg;
    pod->cant_angle_deg            = vt_edit.cant_angle_deg;
    pod->d_in_valve_m              = 0.032;
    pod->d_ex_valve_m              = 0.028;
    pod->valve_discharge_coeff     = 0.55;
    pod->spring_preload_N          = vt_edit.F_preload_N;
    pod->spring_rate_Nm            = vt_edit.k_spring_Nm;
    pod->effective_mass_kg         = vt_edit.in_rocker.m_valve_kg;
    pod->recess_clearance_m        = vt_edit.recess_clear_m;
    pod->in_base_circle_radius_m   = vt_edit.in_lobe.r_base_m;
    pod->in_lobe_lift_m            = vt_edit.in_lobe.lobe_lift_m;
    pod->in_open_crank_deg         = vt_edit.in_lobe.open_crank_deg;
    pod->in_dur_crank_deg          = vt_edit.in_lobe.dur_crank_deg;
    pod->in_vvt_phase_deg          = vt_edit.in_lobe.vvt_phase_deg;
    pod->in_rocker_ratio           = vt_edit.in_rocker.ratio;
    pod->ex_base_circle_radius_m   = vt_edit.ex_lobe.r_base_m;
    pod->ex_lobe_lift_m            = vt_edit.ex_lobe.lobe_lift_m;
    pod->ex_open_crank_deg         = vt_edit.ex_lobe.open_crank_deg;
    pod->ex_dur_crank_deg          = vt_edit.ex_lobe.dur_crank_deg;
    pod->ex_vvt_phase_deg          = vt_edit.ex_lobe.vvt_phase_deg;
    pod->ex_rocker_ratio           = vt_edit.ex_rocker.ratio;
    pod->td_type                   = (int32_t)td.cfg.type;
    pod->td_z_crank                = td.cfg.z_crank;
    pod->td_z_cam                  = td.cfg.z_cam;
    pod->td_k_drive_Nm_rad         = td.cfg.k_drive_Nm_rad;
    pod->td_c_drive_Nms_rad        = td.cfg.c_drive_Nms_rad;
    pod->td_j_cam_kgm2             = td.cfg.J_cam_kgm2;
    pod->td_backlash_rad           = td.cfg.backlash_rad;

    pod->enable_1d_euler           = 1;
    pod->throttle_type             = dsl ? (int32_t)THROT_DIESEL_NONE : (int32_t)THROT_ETC;
    pod->idle_sys_type             = (int32_t)IDLE_NONE_ETC;
    pod->throttle_diam_m           = dsl ? 0.060 : 0.040;
    pod->throttle_cd               = 0.72;
    pod->intake_plenum_vol_m3      = dsl ? 0.0035 : 0.0014;
    pod->exhaust_plenum_vol_m3     = 0.0020;
    pod->cfl_target                = 0.80;
    pod->max_substeps              = 64;
    pod->in_runner_n_cells         = 8;
    pod->in_runner_enable_friction = 1;
    pod->in_runner_enable_wall_ht  = 1;
    pod->in_runner_length_m        = 0.35;
    pod->in_runner_diam_m          = 0.044;
    pod->in_runner_roughness_m     = 0.0;
    pod->in_runner_wall_temp_K     = 330.0;
    pod->ex_runner_n_cells         = 8;
    pod->ex_runner_enable_friction = 1;
    pod->ex_runner_enable_wall_ht  = 1;
    pod->ex_runner_length_m        = 0.45;
    pod->ex_runner_diam_m          = 0.040;
    pod->ex_runner_roughness_m     = 0.0;
    pod->ex_runner_wall_temp_K     = 600.0;

    pod->fuel_mode                 = dsl ? (int32_t)ECU_MODE_CRDI_DIESEL : (int32_t)ECU_MODE_SI_PFI;
    pod->fuel_kind                 = dsl ? (int32_t)EP_FUEL_KIND_DIESEL : (int32_t)EP_FUEL_KIND_GASOLINE;
    pod->thermo_model              = (int32_t)EP_THERMO_VARIABLE_CV_AIR;
    pod->ht_model                  = (int32_t)EP_HT_WOSCHNI;
    pod->id_model                  = dsl ? (int32_t)EP_ID_ARRHENIUS : (int32_t)EP_ID_NONE;
    pod->has_dpf                   = dsl ? 1 : 0;
    pod->afr_stoich                = dsl ? 14.5 : 14.7;
    pod->lhv_j_kg                  = dsl ? 42.8e6 : 43.4e6;
    pod->ron                       = dsl ? 0.0 : 95.0;
    pod->fuel_density_kg_m3        = dsl ? 835.0 : 745.0;
    pod->bulk_modulus_pa           = dsl ? 1.60e9 : 1.30e9;
    pod->p_inj_min_pa              = dsl ? 2.5e7 : 3.5e5;
    pod->p_inj_max_pa              = dsl ? 1.8e8 : 6.0e5;
    pod->p_rail_ref_pa             = dsl ? 1.2e8 : 3.5e5;
    pod->inj_flow_ref_kgs          = dsl ? 0.025 : 0.0050;
    pod->rail_vol_m3               = dsl ? 3.5e-5 : 2.0e-4;
    pod->tau_rail_s                = 0.030;
    pod->wall_wetting_x            = dsl ? 0.0 : 0.35;
    pod->wall_wetting_tau_s        = 0.25;
    pod->wiebe_a                   = 5.0;
    pod->wiebe_m                   = 2.0;
    pod->si_ign_delay_deg          = 4.0;
    pod->si_burn_dur_deg           = 42.0;
    pod->ci_premix_dur_deg         = 12.0;
    pod->ci_diff_dur_deg           = 45.0;
    pod->ci_diff_m                 = 1.0;
    pod->comb_eff                  = 0.95;
    pod->phi_smoke_limit           = dsl ? 0.80 : 1.0;
    pod->phi_rich_clamp            = 1.25;

    pod->turbo_enabled             = 1;
    pod->j_turbo_kgm2              = 2.2e-5;
    pod->a_turb_eff_m2             = 3.2e-4;
    pod->a_wg_max_m2               = 4.5e-4;
    pod->eta_turb                  = 0.72;
    pod->eta_comp                  = 0.74;
    pod->eta_intercooler           = 0.65;
    pod->omega_pr_ref_rads         = 12000.0;
    pod->omega_max_rads            = 18000.0;
    pod->pr_comp_max               = 3.2;
    pod->p_wg_crack_pa             = 1.75e5;
    pod->p_wg_full_pa              = 2.15e5;
    pod->p_overboost_pa            = 2.35e5;
    pod->a_egr_max_m2              = 1.6e-4;

    core_bh_init(&bh, MAT_CAST_IRON, MAT_ALUMINUM_356, pod->t_init_K);
    pod->block_material            = (int32_t)MAT_CAST_IRON;
    pod->head_material             = (int32_t)MAT_ALUMINUM_356;
    pod->vol_block_metal_m3        = bh.cfg.vol_block_metal_m3;
    pod->vol_head_metal_m3         = bh.cfg.vol_head_metal_m3;
    pod->m_internals_kg            = bh.cfg.m_internals_kg;
    pod->coolant_pump_drive        = (int32_t)WP_DRV_BELT;
    pod->thermostat_crack_K        = 355.15;
    pod->thermostat_full_K         = 368.15;
    pod->p_cap_gauge_pa            = 1.1e5;
    pod->t_overheat_K              = 383.15;
    pod->oil_grade                 = (int32_t)OIL_SAE_5W30;
    pod->oil_pump_drive            = (int32_t)OP_DRV_CRANK_DIRECT;
    pod->oil_relief_crack_pa       = 4.5e5;
    pod->oil_min_diag_pa           = 7.5e4;

    core_bm_init(&bm_cfg, &bm_st, &crank_cfg, bh.cfg.m_total_kg);
    pod->balancer_mode             = (int32_t)bm_cfg.bal.mode;
    pod->balancer_enabled          = (int32_t)bm_cfg.bal.enabled;
    pod->bal_speed_ratio           = bm_cfg.bal.speed_ratio;
    pod->bal_mr_per_weight_kgm     = bm_cfg.bal.mr_per_weight;
    pod->bal_phase_base_rad        = bm_cfg.bal.phase_base_rad;
    pod->bal_z_arm_m               = bm_cfg.bal.z_arm_m;
    pod->m_static_kg               = bm_cfg.m_static_kg;
    pod->cg0_m[0]                  = bm_cfg.cg0_x;
    pod->cg0_m[1]                  = bm_cfg.cg0_y;
    pod->cg0_m[2]                  = bm_cfg.cg0_z;
    pod->inertia_principal_kgm2[0] = bm_cfg.I_xx;
    pod->inertia_principal_kgm2[1] = bm_cfg.I_yy;
    pod->inertia_principal_kgm2[2] = bm_cfg.I_zz;
    pod->n_mounts                  = (int32_t)bm_cfg.n_mounts;
    for (k = 0; k < bm_cfg.n_mounts && k < BM_MAX_MOUNTS; ++k) {
        pod->mount_pos_m[k][0]       = bm_cfg.mounts[k].x;
        pod->mount_pos_m[k][1]       = bm_cfg.mounts[k].y;
        pod->mount_pos_m[k][2]       = bm_cfg.mounts[k].z;
        pod->mount_stiffness_nm[k][0] = bm_cfg.mounts[k].kx;
        pod->mount_stiffness_nm[k][1] = bm_cfg.mounts[k].ky;
        pod->mount_stiffness_nm[k][2] = bm_cfg.mounts[k].kz;
        pod->mount_damping_nsm[k][0]  = bm_cfg.mounts[k].cx;
        pod->mount_damping_nsm[k][1]  = bm_cfg.mounts[k].cy;
        pod->mount_damping_nsm[k][2]  = bm_cfg.mounts[k].cz;
    }

    core_tw_init_preset(&tw_ckp, TW_PRESET_60_2, TW_SENSOR_VR);
    pod->ckp_n_teeth               = tw_ckp.n_teeth;
    pod->ckp_n_missing             = tw_ckp.n_missing;
    pod->ckp_n_extra               = 0;
    pod->ckp_sensor_type           = (int32_t)TW_SENSOR_VR;
    pod->ckp_tdc_offset_deg        = tw_ckp.tdc_offset_deg;
    pod->ckp_airgap_m              = tw_ckp.airgap_m;
    pod->ckp_outer_diam_m          = tw_ckp.outer_diameter_m;

    pod->cmp_n_teeth               = 2;
    pod->cmp_n_missing             = 1;
    pod->cmp_sensor_type           = (int32_t)TW_SENSOR_HALL;
    pod->cmp_ref_rise_deg          = 657.0;
    pod->cmp_corr_tol_deg          = 10.0;
    pod->cmp_tdc_offset_deg        = 268.5;

    pod->batt_n_series             = 6;
    pod->batt_n_parallel           = 1;
    pod->batt_cell_capacity_C      = 216000.0;
    pod->batt_r_cell_ref_Ohm       = dsl ? 0.0010 : 0.0014;
    pod->starter_gear_ratio        = dsl ? 26.0 : 20.0;
    pod->starter_kt_Nm_per_A       = dsl ? 0.048 : 0.038;
    pod->starter_ke_Vs_per_rad     = 0.017;
    pod->starter_r_armature_Ohm    = 0.015;
    pod->alt_belt_ratio            = 2.5;
    pod->alt_i_max_A               = 120.0;
    pod->alt_v_set_ref_V           = 14.2;
    pod->gnd_strap_length_m        = 0.60;
    pod->gnd_strap_area_m2         = 16.0e-6;
    pod->differential_sens_mask    = (1u << HPIN_CKP) | (1u << HPIN_CLT) | (1u << HPIN_KNOCK);

    core_ecuc_init(&ecuc, dsl ? ECUC_ENG_CI_DIESEL : ECUC_ENG_SI_GASOLINE);
    pod->ecu_n_rpm_bins            = ecuc.cfg.n_rpm_bins;
    pod->ecu_n_load_bins           = ecuc.cfg.n_load_bins;
    pod->ecu_n_vbat_bins           = ecuc.cfg.n_vbat_bins;
    for (j = 0; j < ecuc.cfg.n_rpm_bins; ++j) {
        pod->rpm_axis[j] = ecuc.cfg.rpm_axis[j];
    }
    for (i = 0; i < ecuc.cfg.n_load_bins; ++i) {
        pod->load_axis_pa[i] = ecuc.cfg.load_axis_pa[i];
        for (j = 0; j < ecuc.cfg.n_rpm_bins; ++j) {
            pod->ve_map[i][j]          = ecuc.cfg.ve_map[i][j];
            pod->ign_adv_map_deg[i][j] = ecuc.cfg.ign_adv_map[i][j];
        }
    }
    for (i = 0; i < ecuc.cfg.n_vbat_bins; ++i) {
        pod->vbat_axis_V[i]      = ecuc.cfg.vbat_axis_V[i];
        pod->dwell_table_s[i]    = ecuc.cfg.dwell_table_s[i];
        pod->inj_dead_table_s[i] = ecuc.cfg.inj_dead_table_s[i];
    }
    pod->idle_rpm_warm             = ecuc.cfg.idle_rpm_warm;
    pod->idle_rpm_cold             = ecuc.cfg.idle_rpm_cold;
    pod->rpm_rev_limit             = ecuc.cfg.rpm_rev_limit;
    pod->rpm_rev_hyst              = ecuc.cfg.rpm_rev_hyst;
    pod->p_boost_target_max_pa     = ecuc.cfg.p_boost_max_pa;
    pod->p_rail_target_min_pa      = ecuc.cfg.p_rail_min_pa;
    pod->p_rail_target_max_pa      = ecuc.cfg.p_rail_max_pa;
    pod->limp_rpm_limit            = ecuc.cfg.limp_rpm_limit;
    pod->limp_etc_max              = ecuc.cfg.limp_etc_max;
    pod->limp_boost_max_pa         = ecuc.cfg.limp_boost_max_pa;
    pod->limp_rail_max_pa          = ecuc.cfg.limp_rail_max_pa;
}
