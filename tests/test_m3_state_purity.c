#include "sim_orchestrator.h"
#include "core_engine_profile.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static SimClosedLoop g_cl;
static SimClosedLoop g_cl_b;
static SimClosedLoop g_cl_snap;

static int crank_engine(SimClosedLoop *cl, EcuCtrlEngineType eng, uint64_t seed)
{
    if (sim_cl_init(cl, LAYOUT_I4, eng, 358.15, seed) != 0) return -1;
    sim_cl_set_controls(cl, 1, 1, 0.05, 0, 0.0, 0);
    if (sim_cl_step_duration(cl, 0.50) != 0) return -1;
    sim_cl_set_controls(cl, 1, 0, 0.0, 0, 0.0, 0);
    if (sim_cl_step_duration(cl, 0.60) != 0) return -1;
    return 0;
}

static int find_event(const SimClosedLoop *cl, uint16_t type, int want_flags, uint32_t flags_val)
{
    uint32_t n = sim_cl_event_count(cl);
    for (uint32_t i = 0u; i < n; ++i) {
        const SimEvent *e = sim_cl_event_get(cl, i);
        if (!e || e->type != type) continue;
        if (!want_flags || e->flags == flags_val) return 1;
    }
    return 0;
}

static int test_m3_1_tick64_and_events(void)
{
    EngineProfilePOD pod;
    int32_t err_field = -1;
    int got_prof = 0, got_sync_lock = 0, got_sync_loss = 0;
    int got_dtc_pend = 0, got_dtc_conf = 0, got_dtc_clr = 0;
    int got_mil_on = 0, got_mil_clr = 0, got_knock = 0, got_cfl = 0;

    /* 1. Profile Apply Event + Determinism memcmp */
    core_profile_init_builtin(&pod, (int)LAYOUT_I4, 0);
    if (sim_cl_apply_profile_ex(&g_cl, &pod, 123u, &err_field) != 0 || err_field != EP_ERR_NONE) {
        printf("  M3-1 FAIL: profile apply failed rc!=0 err=%d\n", (int)err_field);
        return 0;
    }
    if (sim_cl_apply_profile_ex(&g_cl_b, &pod, 123u, &err_field) != 0) return 0;

    got_prof = find_event(&g_cl, (uint16_t)EVENT_PROFILE_APPLIED, 0, 0u);
    sim_cl_set_controls(&g_cl, 1, 1, 0.08, 0, 0.0, 0);
    sim_cl_set_controls(&g_cl_b, 1, 1, 0.08, 0, 0.0, 0);
    for (int i = 0; i < 4000; ++i) {
        if (sim_cl_step_tick(&g_cl) != 0 || sim_cl_step_tick(&g_cl_b) != 0) return 0;
    }
    if (memcmp(&g_cl, &g_cl_b, sizeof(g_cl)) != 0) {
        printf("  M3-1 FAIL: determinism memcmp!=0 with SimEventRing\n");
        return 0;
    }

    /* 2. 64-bit Tick Crossing > 2^32 Boundary + (prev, curr) Pose Continuity */
    g_cl.clk.tick      = 0xFFFFFFFFULL - 3ULL;
    g_cl.clk.time_s    = (double)g_cl.clk.tick * 5.0e-5;
    g_cl.tick_curr_u64 = g_cl.clk.tick;
    g_cl.t_curr_s      = g_cl.clk.time_s;
    g_cl.tick_prev_u64 = g_cl.tick_curr_u64 - 1ULL;
    g_cl.t_prev_s      = g_cl.t_curr_s - 5.0e-5;

    for (int i = 0; i < 10; ++i) {
        memcpy(&g_cl_snap, &g_cl, sizeof(g_cl));
        if (sim_cl_step_tick(&g_cl) != 0) return 0;
        if (g_cl.tick_curr_u64 != g_cl_snap.tick_curr_u64 + 1ULL ||
            g_cl.tick_prev_u64 != g_cl_snap.tick_curr_u64 ||
            g_cl.t_curr_s <= g_cl.t_prev_s ||
            memcmp(g_cl.pose_prev, g_cl_snap.pose, sizeof(g_cl.pose_prev)) != 0) {
            printf("  M3-1 FAIL: 64-bit tick or prevPose snapshot mismatch at i=%d\n", i);
            return 0;
        }
    }
    int tick64_ok = ((uint32_t)g_cl.tick_curr_u64 == 6u) &&
                    (g_cl.tick_curr_u64 == 0x100000006ULL);

    /* 3. Sync Lock/Loss + DTC PENDING/CONFIRMED/CLEARED + MIL/LIMP Events */
    if (crank_engine(&g_cl, ECUC_ENG_SI_GASOLINE, 0x3101ULL) != 0) return 0;
    got_sync_lock = find_event(&g_cl, (uint16_t)SIM_EVT_SYNC_TRANS, 1, SIM_EVT_SYNC_LOCK);
    sim_cl_event_clear(&g_cl);
    if (sim_cl_event_count(&g_cl) != 0u) {
        printf("  M3-1 FAIL: sim_cl_event_clear did not drain ring\n");
        return 0;
    }

    sim_cl_set_harness_sens_fault(&g_cl, HPIN_TPS1, WIRE_FAULT_OPEN);
    sim_cl_step_duration(&g_cl, 0.12);
    got_dtc_pend = find_event(&g_cl, (uint16_t)SIM_EVT_DTC_TRANS, 1, SIM_EVT_DTC_PENDING);
    got_dtc_conf = find_event(&g_cl, (uint16_t)SIM_EVT_DTC_TRANS, 1, SIM_EVT_DTC_CONFIRMED);
    got_mil_on   = find_event(&g_cl, (uint16_t)SIM_EVT_MIL_LIMP, 1,
                              SIM_EVT_FLAG_MIL | SIM_EVT_FLAG_LIMP);

    sim_cl_set_harness_sens_fault(&g_cl, HPIN_TPS1, WIRE_FAULT_NONE);
    sim_cl_step_duration(&g_cl, 0.05);
    sim_cl_clear_dtcs(&g_cl);
    got_dtc_clr = find_event(&g_cl, (uint16_t)SIM_EVT_DTC_TRANS, 1, SIM_EVT_DTC_CLEARED);
    got_mil_clr = find_event(&g_cl, (uint16_t)SIM_EVT_MIL_LIMP, 1, 0u);

    sim_cl_set_harness_sens_fault(&g_cl, HPIN_CKP, WIRE_FAULT_OPEN);
    sim_cl_step_duration(&g_cl, 0.30);
    got_sync_loss = find_event(&g_cl, (uint16_t)SIM_EVT_SYNC_TRANS, 1, SIM_EVT_SYNC_LOSS);

    /* 4. Knock Threshold Exceeded Event */
    if (crank_engine(&g_cl, ECUC_ENG_SI_GASOLINE, 0x3102ULL) != 0) return 0;
    sim_cl_event_clear(&g_cl);
    for (int k = 0; k < g_cl.crank_cfg.n_cyl; ++k) g_cl.comb[k].cfg.fuel_ron = 60.0;
    sim_cl_set_controls(&g_cl, 1, 0, 1.0, 0, 20.0, 0);
    for (int s = 0; s < 30 && !got_knock; ++s) {
        sim_cl_step_duration(&g_cl, 0.05);
        got_knock = find_event(&g_cl, (uint16_t)SIM_EVT_KNOCK_ONSET, 0, 0u);
    }

    /* 5. SIM_WARN_CFL_SAT Event (1D Euler substep ceiling triggered) */
    sim_cl_set_1d_euler(&g_cl, 1);
    g_cl.run_max_substeps = 8;
    g_cl.run_cfl_target   = 0.90;
    g_cl.pipe_in[0].dx    = 0.001;
    sim_cl_step_duration(&g_cl, 0.005);
    got_cfl = find_event(&g_cl, (uint16_t)SIM_EVT_CFL_SAT, 1, SIM_WARN_CFL_SAT) ||
              ((g_cl.flags & SIM_WARN_CFL_SAT) != 0 &&
               find_event(&g_cl, (uint16_t)SIM_EVT_CFL_SAT, 0, 0u));

    int pass = got_prof && tick64_ok && got_sync_lock && got_sync_loss &&
               got_dtc_pend && got_dtc_conf && got_dtc_clr &&
               got_mil_on && got_mil_clr && got_knock && got_cfl;
    printf("  M3-1 (64b Tick/Events): u64=%d prof=%d sync=(%d/%d) dtc=(P:%d/C:%d/Clr:%d) mil=(%d/%d) knk=%d cfl=%d -> %s\n",
           tick64_ok, got_prof, got_sync_lock, got_sync_loss,
           got_dtc_pend, got_dtc_conf, got_dtc_clr,
           got_mil_on, got_mil_clr, got_knock, got_cfl,
           pass ? "PASS" : "FAIL");
    return pass;
}

static int test_m3_2_layer4_signal_purity(void)
{
    int rail_ok = 0, oil_ok = 0, boost_ok = 0, dpf_ok = 0, app_ok = 0, knock_ok = 0;

    /* 1. HPIN_RAIL_P purity (CRDI): short to GND alters ADC, triggers P0087, saturates SCV despite real rail >300 bar */
    if (crank_engine(&g_cl, ECUC_ENG_CI_DIESEL, 0x3201ULL) != 0) return 0;
    sim_cl_set_controls(&g_cl, 1, 0, 0.25, 0, 10.0, 0);
    sim_cl_step_duration(&g_cl, 0.30);
    double p_rail_real_pre = g_cl.fuel.out.p_rail_pa;
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_RAIL_P, WIRE_FAULT_SHORT_GND);
    sim_cl_step_duration(&g_cl, 0.15);
    rail_ok = (p_rail_real_pre > 2.5e7) &&
              (g_cl.ecu_fnd.adc[ECU_ADC_RAIL_P].v_filt_V < 0.15) &&
              (g_cl.ecu_fnd.adc[ECU_ADC_RAIL_P].fault_range == 1) &&
              (g_cl.ecu_fnd.diag.status[DTC_RAIL_PRESS_LOW] == DTC_ST_CONFIRMED) &&
              (g_cl.ecu_ctrl.out.scv_duty > 0.90);

    /* 2. HPIN_OIL_P purity: open HPIN_OIL_P trips P0524 + Limp despite healthy physical gallery pressure */
    if (crank_engine(&g_cl, ECUC_ENG_SI_GASOLINE, 0x3202ULL) != 0) return 0;
    double p_oil_pre = g_cl.sock_next.oil_p_gallery_pa;
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_OIL_P, WIRE_FAULT_OPEN);
    sim_cl_step_duration(&g_cl, 0.15);
    oil_ok = (p_oil_pre > 1.2e5) &&
             (g_cl.ecu_fnd.adc[ECU_ADC_OIL_P].fault_range == 1) &&
             (g_cl.ecu_fnd.diag.status[DTC_OIL_PRESS_LOW] == DTC_ST_CONFIRMED) &&
             (g_cl.ecu_fnd.out.limp_home == 1);

    /* 3. HPIN_BOOST_P purity: short to VBATT triggers P0234 + Limp without physical overboost */
    if (crank_engine(&g_cl, ECUC_ENG_SI_GASOLINE, 0x3203ULL) != 0) return 0;
    sim_cl_set_controls(&g_cl, 1, 0, 0.60, 0, 15.0, 0);
    sim_cl_step_duration(&g_cl, 0.25);
    double p_bst_phys = g_cl.exh.out.p_boost_pa;
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_BOOST_P, WIRE_FAULT_SHORT_VBATT);
    sim_cl_step_duration(&g_cl, 0.15);
    boost_ok = (p_bst_phys < 2.2e5) &&
               (g_cl.ecu_fnd.adc[ECU_ADC_BOOST_P].v_filt_V > 4.85) &&
               (g_cl.ecu_fnd.diag.status[DTC_OVERBOOST] == DTC_ST_CONFIRMED) &&
               (g_cl.ecu_fnd.out.limp_home == 1);

    /* 4. HPIN_DPF_DP purity (Diesel): open HPIN_DPF_DP trips P2002 despite clean physical DPF */
    if (crank_engine(&g_cl, ECUC_ENG_CI_DIESEL, 0x3204ULL) != 0) return 0;
    int dpf_clean_pre = (g_cl.smoke.out.dpf_clogged_flag == 0);
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_DPF_DP, WIRE_FAULT_OPEN);
    sim_cl_step_duration(&g_cl, 0.15);
    dpf_ok = dpf_clean_pre &&
             (g_cl.ecu_fnd.adc[ECU_ADC_DPF_DP].fault_range == 1) &&
             (g_cl.ecu_fnd.diag.status[DTC_DPF_CLOGGED] == DTC_ST_CONFIRMED);

    /* 5. HPIN_APP1/2 purity: shorting APP1 to GND drops ETC & trips DTC_TPS_CORR despite pedal=0.8 */
    if (crank_engine(&g_cl, ECUC_ENG_SI_GASOLINE, 0x3205ULL) != 0) return 0;
    sim_cl_set_controls(&g_cl, 1, 0, 0.80, 0, 20.0, 0);
    sim_cl_step_duration(&g_cl, 0.15);
    double etc_ok = g_cl.ecu_ctrl.out.etc_cmd;
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_APP1, WIRE_FAULT_SHORT_GND);
    sim_cl_step_duration(&g_cl, 0.12);
    double etc_flt = g_cl.ecu_ctrl.out.etc_cmd;
    app_ok = (etc_ok > 0.65) && (etc_flt <= 0.251) &&
             (g_cl.ecu_fnd.adc[ECU_ADC_APP1].fault_range == 1) &&
             (g_cl.ecu_fnd.diag.status[DTC_TPS_CORR] == DTC_ST_CONFIRMED) &&
             (g_cl.ecu_fnd.out.limp_home == 1);

    /* 6. HPIN_KNOCK purity: ZERO physical knock-force bypass when HPIN_KNOCK OPEN or SHORT_VBATT */
    if (crank_engine(&g_cl, ECUC_ENG_SI_GASOLINE, 0x3206ULL) != 0) return 0;
    for (int k = 0; k < g_cl.crank_cfg.n_cyl; ++k) g_cl.comb[k].cfg.fuel_ron = 60.0;
    g_cl.ecu_ctrl.knock_retard_deg = 0.0;
    g_cl.ecu_ctrl.out.knock_retard_deg = 0.0;
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_KNOCK, WIRE_FAULT_OPEN);
    sim_cl_set_controls(&g_cl, 1, 0, 1.0, 0, 20.0, 0);
    double max_phys_knock_open = 0.0;
    int knock_det_open = 0;
    for (int i = 0; i < 16000; ++i) {
        if (sim_cl_step_tick(&g_cl) != 0) return 0;
        if (g_cl.comb[0].out.F_knock_impact_N > max_phys_knock_open) {
            max_phys_knock_open = g_cl.comb[0].out.F_knock_impact_N;
        }
        if (i >= 40 && g_cl.sock_next.knock_detected) knock_det_open++;
    }
    double ret_open = g_cl.ecu_ctrl.out.knock_retard_deg;

    /* Healthy wire must detect knock & retard spark */
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_KNOCK, WIRE_FAULT_NONE);
    double max_ret_live = 0.0;
    for (int i = 0; i < 16000; ++i) {
        if (sim_cl_step_tick(&g_cl) != 0) return 0;
        if (g_cl.ecu_ctrl.out.knock_retard_deg > max_ret_live) {
            max_ret_live = g_cl.ecu_ctrl.out.knock_retard_deg;
        }
    }

    /* SHORT_VBATT on HPIN_KNOCK must NOT trigger knock detection via DC rail stuck at 12V */
    g_cl.ecu_ctrl.knock_retard_deg = 0.0;
    sim_cl_set_harness_sens_fault(&g_cl, HPIN_KNOCK, WIRE_FAULT_SHORT_VBATT);
    sim_cl_step_duration(&g_cl, 0.25);
    double ret_vbat = g_cl.ecu_ctrl.out.knock_retard_deg;

    knock_ok = (max_phys_knock_open > 100.0) && (knock_det_open == 0) &&
               (ret_open == 0.0) && (max_ret_live >= 3.0) && (ret_vbat == 0.0);

    int pass = rail_ok && oil_ok && boost_ok && dpf_ok && app_ok && knock_ok;
    printf("  M3-2 (Layer 4 Purity): rail=%d oil=%d boost=%d dpf=%d app=(%.2f->%.2f:%d) knock=(open:%.1f/live:%.1f/vbat:%.1f:%d) -> %s\n",
           rail_ok, oil_ok, boost_ok, dpf_ok, etc_ok, etc_flt, app_ok,
           ret_open, max_ret_live, ret_vbat, knock_ok,
           pass ? "PASS" : "FAIL");
    return pass;
}

int main(void)
{
    printf("=== M3 Canonical State Contract & Layer 4 Signal Purity (C99) ===\n");
    int p1 = test_m3_1_tick64_and_events();
    int p2 = test_m3_2_layer4_signal_purity();
    int ok = p1 && p2;
    printf("M3 C99 Summary: M3-1=%s M3-2=%s | OVERALL: %s\n",
           p1 ? "PASS" : "FAIL", p2 ? "PASS" : "FAIL", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
