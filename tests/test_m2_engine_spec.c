#include "sim_orchestrator.h"
#include "core_engine_profile.h"
#include "sil_faults.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static SimClosedLoop g_cl_a;
static SimClosedLoop g_cl_b;
static SimClosedLoop g_cl_snap;
static SimState      g_sim16;

static int test_m2_1_pod_abi_and_validator(void)
{
    EngineProfilePOD valid_pod, bad_pod;
    SimClTelemetry   telem;
    int32_t          err_field = -1;
    int              rc, k;

    /* Exact static ABI size & block boundary offsets matching host JS lowerer */
    if (sizeof(EngineProfilePOD) != 7472u ||
        offsetof(EngineProfilePOD, magic) != 0u ||
        offsetof(EngineProfilePOD, abi_version) != 4u ||
        offsetof(EngineProfilePOD, struct_size) != 8u ||
        offsetof(EngineProfilePOD, layout_type) != 240u ||
        offsetof(EngineProfilePOD, t_init_K) != 576u ||
        offsetof(EngineProfilePOD, limp_rail_max_pa) != 7464u) {
        printf("  M2-1 FAIL: ABI offset/size mismatch (size=%zu)\n", sizeof(EngineProfilePOD));
        return 1;
    }

    core_profile_init_builtin(&valid_pod, (int)LAYOUT_I4, 0);
    rc = core_profile_validate(&valid_pod, &err_field);
    if (rc != 0 || err_field != EP_ERR_NONE) {
        printf("  M2-1 FAIL: valid builtin I4 SI rejected rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    rc = sim_cl_apply_profile_ex(&g_cl_a, &valid_pod, 77u, &err_field);
    if (rc != 0 || err_field != EP_ERR_NONE || sim_cl_get_profile(&g_cl_a) == NULL) {
        printf("  M2-1 FAIL: sim_cl_apply_profile_ex valid failed rc=%d\n", rc);
        return 1;
    }
    sim_cl_set_controls(&g_cl_a, 1, 1, 0.20, 0, 0.0, 0);
    for (k = 0; k < 200; ++k) {
        if (sim_cl_step_tick(&g_cl_a) != 0) {
            printf("  M2-1 FAIL: step error during baseline crank\n");
            return 1;
        }
    }
    sim_cl_get_telemetry(&g_cl_a, &telem);

    /* Snapshot running SimClosedLoop before negative rejection barrage */
    memcpy(&g_cl_snap, &g_cl_a, sizeof(g_cl_a));

    /* Case A: bad magic */
    bad_pod = valid_pod;
    bad_pod.magic = 0xDEADBEEFu;
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_MAGIC) {
        printf("  M2-1 FAIL: bad magic rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    /* Case B: geometric singularity l <= r + |e| */
    bad_pod = valid_pod;
    bad_pod.conrod_length_m = 0.5 * bad_pod.stroke_m + fabs(bad_pod.wrist_pin_offset_m);
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_CONROD_GEOM) {
        printf("  M2-1 FAIL: l<=r+|e| singularity rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    /* Case C: n_cyl = 0 and n_cyl = 17 */
    bad_pod = valid_pod;
    bad_pod.n_cyl = 0;
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_N_CYL) {
        printf("  M2-1 FAIL: n_cyl=0 rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }
    bad_pod = valid_pod;
    bad_pod.n_cyl = 17;
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_N_CYL) {
        printf("  M2-1 FAIL: n_cyl=17 rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    /* Case D: NaN injection */
    bad_pod = valid_pod;
    bad_pod.bore_m = NAN;
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_BORE_STROKE) {
        printf("  M2-1 FAIL: NaN bore_m rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    /* Case E: non-monotonic RPM axis */
    bad_pod = valid_pod;
    bad_pod.rpm_axis[3] = bad_pod.rpm_axis[2];
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_ECU_AXES) {
        printf("  M2-1 FAIL: non-monotonic rpm_axis rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    /* Case F: duplicate firing order */
    bad_pod = valid_pod;
    bad_pod.firing_order[2] = bad_pod.firing_order[1];
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_FIRING_ORDER) {
        printf("  M2-1 FAIL: duplicate firing_order rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    /* Case G: runner cells < PIPE_MIN_RUNNER_CELLS (4) */
    bad_pod = valid_pod;
    bad_pod.in_runner_n_cells = PIPE_MIN_RUNNER_CELLS - 1;
    rc = sim_cl_apply_profile_ex(&g_cl_a, &bad_pod, 77u, &err_field);
    if (rc != (int)SIM_ERR_CONFIG || err_field != EP_ERR_RUNNER_1D) {
        printf("  M2-1 FAIL: runner cells < 4 rc=%d err=%d\n", rc, (int)err_field);
        return 1;
    }

    /* Verify ZERO mutation of running SimClosedLoop across all failed applies */
    if (memcmp(&g_cl_a, &g_cl_snap, sizeof(g_cl_a)) != 0) {
        printf("  M2-1 FAIL: running SimClosedLoop was mutated on failed profile apply\n");
        return 1;
    }

    printf("  M2-1 (POD ABI/Atomic) : size=%zuB rejects=7 memcmp=0 (RPM=%.1f @ t=%.3fs) -> PASS\n",
           sizeof(EngineProfilePOD), telem.rpm, telem.time_s);
    return 0;
}

static int test_m2_2_16x16_maps_and_16cyl_faults(void)
{
    EcuCtrlState     ecuc;
    EngineProfilePOD pod16;
    int32_t          err_field = 0;
    int              i, j, k;
    double           v1, v2, exp1, exp2;

    if (FAULT_MAX_CYL != 16 || KIN_MAX_CYL != 16 || ECUC_MAX_RPM_BINS != 16 || ECUC_MAX_LOAD_BINS != 16) {
        printf("  M2-2 FAIL: capacity constants mismatch\n");
        return 1;
    }

    /* 16x16 exact bilinear lookup verification */
    core_ecuc_init(&ecuc, ECUC_ENG_SI_GASOLINE);
    ecuc.cfg.n_rpm_bins  = 16;
    ecuc.cfg.n_load_bins = 16;
    for (j = 0; j < 16; ++j) {
        ecuc.cfg.rpm_axis[j] = 600.0 + 500.0 * (double)j; /* 600..8100 RPM */
    }
    for (i = 0; i < 16; ++i) {
        ecuc.cfg.load_axis_pa[i] = 20000.0 + 20000.0 * (double)i; /* 20..320 kPa */
    }
    for (i = 0; i < 16; ++i) {
        for (j = 0; j < 16; ++j) {
            ecuc.cfg.ve_map[i][j]      = 0.30 + 0.00004 * ecuc.cfg.rpm_axis[j] + 1.5e-6 * ecuc.cfg.load_axis_pa[i];
            ecuc.cfg.ign_adv_map[i][j] = 32.0 - 0.0010 * ecuc.cfg.rpm_axis[j] - 3.0e-5 * ecuc.cfg.load_axis_pa[i];
        }
    }
    if (core_ecuc_validate_cfg(&ecuc.cfg) != 0) {
        printf("  M2-2 FAIL: 16x16 EcuCtrlCfg validation failed\n");
        return 1;
    }
    v1   = core_ecuc_lookup_2d_n(ecuc.cfg.load_axis_pa, ecuc.cfg.n_load_bins,
                                 ecuc.cfg.rpm_axis, ecuc.cfg.n_rpm_bins,
                                 ecuc.cfg.ve_map, 75000.0, 1250.0);
    exp1 = 0.30 + 0.00004 * 1250.0 + 1.5e-6 * 75000.0;
    v2   = core_ecuc_lookup_2d_n(ecuc.cfg.load_axis_pa, ecuc.cfg.n_load_bins,
                                 ecuc.cfg.rpm_axis, ecuc.cfg.n_rpm_bins,
                                 ecuc.cfg.ign_adv_map, 295000.0, 7850.0);
    exp2 = 32.0 - 0.0010 * 7850.0 - 3.0e-5 * 295000.0;
    if (fabs(v1 - exp1) > 1.0e-12 || fabs(v2 - exp2) > 1.0e-12) {
        printf("  M2-2 FAIL: 16x16 bilinear err (%.15f vs %.15f, %.15f vs %.15f)\n",
               v1, exp1, v2, exp2);
        return 1;
    }

    /* 16-cylinder CUSTOM POD + 16-cylinder fault capacity without overflow */
    core_profile_init_builtin(&pod16, (int)LAYOUT_I4, 0);
    pod16.layout_type = ENGINE_LAYOUT_CUSTOM;
    pod16.n_cyl       = 16;
    pod16.n_pins      = 16;
    pod16.n_strokes   = 4;
    for (k = 0; k < 16; ++k) {
        double fire_deg = 45.0 * (double)k;
        double fire_rad = fire_deg * (CORE_PI / 180.0);
        double pin_rad  = fmod(CORE_TWO_PI - fmod(fire_rad, CORE_TWO_PI), CORE_TWO_PI);
        if (fabs(pin_rad - CORE_TWO_PI) < 1.0e-12) {
            pin_rad = 0.0;
        }
        pod16.cyl_pin_id[k]          = k;
        pod16.firing_order[k]        = k;
        pod16.cyl_bank_angle_rad[k]  = 0.0;
        pod16.cyl_fire_offset_rad[k] = fire_rad;
        pod16.cyl_pin_phase_rad[k]   = pin_rad;
        pod16.cyl_z_pos_m[k]         = ((double)k - 7.5) * 0.095;
    }
    pod16.ecu_n_rpm_bins  = 16;
    pod16.ecu_n_load_bins = 16;
    memcpy(pod16.rpm_axis, ecuc.cfg.rpm_axis, sizeof(pod16.rpm_axis));
    memcpy(pod16.load_axis_pa, ecuc.cfg.load_axis_pa, sizeof(pod16.load_axis_pa));
    memcpy(pod16.ve_map, ecuc.cfg.ve_map, sizeof(pod16.ve_map));
    memcpy(pod16.ign_adv_map_deg, ecuc.cfg.ign_adv_map, sizeof(pod16.ign_adv_map_deg));

    if (sim_cl_apply_profile_ex(&g_cl_a, &pod16, 11u, &err_field) != 0) {
        printf("  M2-2 FAIL: 16-cyl profile apply failed err=%d\n", (int)err_field);
        return 1;
    }
    sim_cl_set_controls(&g_cl_a, 1, 1, 0.25, 0, 0.0, 0);
    for (k = 0; k < 100; ++k) {
        if (sim_cl_step_tick(&g_cl_a) != 0) {
            printf("  M2-2 FAIL: 16-cyl step failure\n");
            return 1;
        }
    }

    /* Inject per-cylinder faults across all 16 slots (0..15) in SimState */
    if (sim_init(&g_sim16, LAYOUT_I4, ECU_MODE_SI_PFI, 1u) != 0) {
        printf("  M2-2 FAIL: sim_init failed\n");
        return 1;
    }
    for (k = 0; k < FAULT_MAX_CYL; ++k) {
        g_sim16.part_faults.inj_clog_frac[k] = 0.05 * (double)(k + 1);
        g_sim16.part_faults.ring_blowby_cda_m2[k] = 1.0e-7 * (double)k;
    }
    for (k = 0; k < 100; ++k) {
        if (sim_step_fixed(&g_sim16, 0.00025) != 0) {
            printf("  M2-2 FAIL: sim_step_fixed failed with FAULT_MAX_CYL=16\n");
            return 1;
        }
    }
    if (fabs(g_sim16.part_faults.inj_clog_frac[15] - 0.80) > 1.0e-12) {
        printf("  M2-2 FAIL: cyl 15 fault slot corrupted\n");
        return 1;
    }

    printf("  M2-2 (16x16 & 16-Cyl) : VE=%.4f(exp=%.4f) ADV=%.2f Fault15=%.2f nCyl=%d -> PASS\n",
           v1, exp1, v2, g_sim16.part_faults.inj_clog_frac[15], (int)g_cl_a.crank_cfg.n_cyl);
    return 0;
}

typedef struct {
    double disp_L;
    double pk_p_bar;
    double end_rpm;
    double a_int_peak_cm2;
    int    n_cyl;
    int    bal_mode;
} ProfileRunMetrics;

static int run_profile_metrics(const EngineProfilePOD *pod, ProfileRunMetrics *out)
{
    int i, k;
    double pk_p = 0.0;
    double pk_a_int = 0.0;
    int rc_a, rc_b;
    const double run_s = 1.1;
    const int n_ticks = (int)(run_s / 5.0e-5); /* 22000 ticks */

    rc_a = sim_cl_apply_profile(&g_cl_a, pod, 101u);
    rc_b = sim_cl_apply_profile(&g_cl_b, pod, 101u);
    if (rc_a != 0 || rc_b != 0) {
        return 1;
    }

    /* Crank 0.50 s then open throttle slightly so all profiles catch & build manifold/comb dynamics */
    for (i = 0; i < n_ticks; ++i) {
        int crank = (i < 10000) ? 1 : 0;
        double ped = (i < 10000) ? 0.12 : 0.45;
        sim_cl_set_controls(&g_cl_a, 1, crank, ped, 0, 10.0, 1);
        sim_cl_set_controls(&g_cl_b, 1, crank, ped, 0, 10.0, 1);
        if (sim_cl_step_tick(&g_cl_a) != 0 || sim_cl_step_tick(&g_cl_b) != 0) {
            return 1;
        }
        if (g_cl_a.sock_next.A_int_eff_m2[0] > pk_a_int) {
            pk_a_int = g_cl_a.sock_next.A_int_eff_m2[0];
        }
        for (k = 0; k < g_cl_a.crank_cfg.n_cyl; ++k) {
            double pbar = g_cl_a.sock_next.p_cyl_pa[k] * 1.0e-5;
            if (pbar > pk_p) {
                pk_p = pbar;
            }
        }
    }

    if (memcmp(&g_cl_a, &g_cl_b, sizeof(g_cl_a)) != 0) {
        printf("  M2-3 FAIL: non-deterministic execution memcmp != 0 for %s\n", pod->engine_id);
        return 1;
    }

    out->n_cyl          = g_cl_a.crank_cfg.n_cyl;
    out->disp_L         = g_cl_a.crank_cfg.V_d * (double)out->n_cyl * 1000.0;
    out->pk_p_bar       = pk_p;
    out->end_rpm        = g_cl_a.crank.omega * (60.0 / CORE_TWO_PI);
    out->a_int_peak_cm2 = pk_a_int * 1.0e4;
    out->bal_mode       = (int)g_cl_a.bal_mount_cfg.bal.mode;
    return 0;
}

static int test_m2_3_physics_differentiation_and_determinism(void)
{
    EngineProfilePOD  p_si_i4, p_ci_i4, p_v6;
    ProfileRunMetrics m_si, m_ci, m_v6;

    core_profile_init_builtin(&p_si_i4, (int)LAYOUT_I4, 0);
    p_si_i4.d_in_valve_m = 0.032;

    core_profile_init_builtin(&p_ci_i4, (int)LAYOUT_I4, 1);

    core_profile_init_builtin(&p_v6, (int)LAYOUT_V6, 0);
    p_v6.bore_m        = 0.089;
    p_v6.stroke_m      = 0.0795;
    p_v6.piston_skirt_cold_diam_m = 0.08885;
    p_v6.d_in_valve_m  = 0.038;
    p_v6.n_in_valves   = 2;
    p_v6.turbo_enabled = 0;
    p_v6.pr_comp_max   = 1.0;

    if (run_profile_metrics(&p_si_i4, &m_si) != 0 ||
        run_profile_metrics(&p_ci_i4, &m_ci) != 0 ||
        run_profile_metrics(&p_v6, &m_v6) != 0) {
        return 1;
    }

    /* Check profile-driven physical differences */
    if (!(m_v6.n_cyl == 6 && m_v6.disp_L > m_si.disp_L + 0.3)) {
        printf("  M2-3 FAIL: V6 displacement=%.3fL vs I4=%.3fL\n", m_v6.disp_L, m_si.disp_L);
        return 1;
    }
    if (!(m_ci.pk_p_bar > m_si.pk_p_bar + 10.0)) {
        printf("  M2-3 FAIL: CI CRDI pk_p=%.1f bar vs SI pk_p=%.1f bar\n", m_ci.pk_p_bar, m_si.pk_p_bar);
        return 1;
    }
    if (!(m_v6.a_int_peak_cm2 > m_si.a_int_peak_cm2 * 1.15)) {
        printf("  M2-3 FAIL: V6 larger valve diam peak area %.3f <= I4 %.3f cm2\n",
               m_v6.a_int_peak_cm2, m_si.a_int_peak_cm2);
        return 1;
    }
    if (m_si.bal_mode != (int)BAL_MODE_2X_TWIN || m_v6.bal_mode != (int)BAL_MODE_1X_COUPLE) {
        printf("  M2-3 FAIL: balancer modes %d / %d\n", m_si.bal_mode, m_v6.bal_mode);
        return 1;
    }

    printf("  M2-3 (Phys Diff/Det)  : SI_I4(%.2fL,Ppk=%.1fbar,A=%.2fcm2,RPM=%.0f) "
           "CI_I4(Ppk=%.1fbar,RPM=%.0f) V6_NA(%.2fL,A=%.2fcm2,Bal=%d) memcmp=(0,0,0) -> PASS\n",
           m_si.disp_L, m_si.pk_p_bar, m_si.a_int_peak_cm2, m_si.end_rpm,
           m_ci.pk_p_bar, m_ci.end_rpm,
           m_v6.disp_L, m_v6.a_int_peak_cm2, m_v6.bal_mode);
    return 0;
}

int main(void)
{
    int errs = 0;
    printf("=== M2 Engine Profile POD, Validator, 16x16 Maps & Physics Verification ===\n");
    errs += test_m2_1_pod_abi_and_validator();
    errs += test_m2_2_16x16_maps_and_16cyl_faults();
    errs += test_m2_3_physics_differentiation_and_determinism();
    printf("M2 Engine Spec C99 Summary: %d/3 PASS | OVERALL: %s\n",
           3 - errs, (errs == 0) ? "PASS" : "FAIL");
    return (errs == 0) ? 0 : 1;
}
