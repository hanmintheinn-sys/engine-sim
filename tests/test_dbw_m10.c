#include <stdio.h>
#include <math.h>
#include "../src/sim_orchestrator.h"

/* M10 Task 1: drive-by-wire chain APP -> harness -> ADC -> ECU ETC PID ->
 * HPACT_ETC signed duty -> 2nd-order servo -> TPS1/2 feedback. */
static SimClosedLoop g_cl;

static int crank_to_idle(SimClosedLoop *cl, uint64_t seed) {
    if (sim_cl_init(cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, seed) != 0) return 0;
    for (int i = 0; i < 15000; ++i) {
        double rpm = cl->sock_next.omega_crank * (30.0 / CORE_PI);
        int crank = (cl->clk.time_s < 0.75 &&
                     !(cl->sock_next.ecu_fnd_out.sync_mode == ECU_SYNC_FULL_720 && rpm > 480.0)) ? 1 : 0;
        sim_cl_set_controls(cl, 1, crank, 0.0, 0, 0.0, 0);
        if (sim_cl_step_tick(cl) != 0) return 0;
    }
    sim_cl_set_controls(cl, 1, 0, 0.0, 0, 0.0, 0);
    return sim_cl_step_duration(cl, 1.0) == 0;
}

int main(void) {
    int pass_all = 1;
    printf("=== M10 DBW Chain (APP/ETC Servo/TPS) Verification ===\n");

    /* DBW-1: servo plant alone — hold duty, hard stop, spring return, Vbat */
    {
        IntakeAirState s;
        core_intake_init(&s, THROT_ETC, IDLE_NONE_ETC, FAL_PORT_EFI);
        IntakeSocketIn in = { .p_amb_pa = 101325.0, .T_amb_K = 298.15,
            .T_coolant_K = 363.15, .v_bus_V = 13.5, .throttle_cmd = 0.103,
            .iacv_cmd = 0.0, .mdot_eng_demand_kgs = 0.01 };
        double th_limp = s.throt_frac;
        for (int i = 0; i < 500; i++) core_intake_step(&s, &in, 0.001);
        double th_hold = s.throt_frac; /* expect ~0.35 */
        in.throttle_cmd = 1.0;
        for (int i = 0; i < 500; i++) core_intake_step(&s, &in, 0.001);
        double th_stop = s.throt_frac; /* hard stop = 1 */
        in.throttle_cmd = 0.0; in.v_bus_V = 0.0; /* key-off: spring return */
        for (int i = 0; i < 500; i++) core_intake_step(&s, &in, 0.001);
        double th_spring = s.throt_frac;
        /* Vbat scaling: same duty at 9 V holds a smaller angle than 13.5 V */
        IntakeAirState s9;
        core_intake_init(&s9, THROT_ETC, IDLE_NONE_ETC, FAL_PORT_EFI);
        in.v_bus_V = 9.0; in.throttle_cmd = 0.103;
        for (int i = 0; i < 500; i++) core_intake_step(&s9, &in, 0.001);
        int ok = (fabs(th_hold - 0.35) < 0.02) && (th_stop > 0.999) &&
                 (fabs(th_spring - th_limp) < 0.01) &&
                 (s9.throt_frac < th_hold - 0.05) &&
                 (fabs((s.out.v_tps1_V + s.out.v_tps2_V) - 5.0) < 1e-6);
        pass_all &= ok;
        printf("  DBW-1 (Servo)      : limp=%.3f hold=%.3f stop=%.3f spring=%.3f th@9V=%.3f -> %s\n",
               th_limp, th_hold, th_stop, th_spring, s9.throt_frac, ok ? "PASS" : "FAIL");
    }

    /* DBW-2: CL tracking APP 60% -> ETC target -> TPS, voltages plausible */
    {
        SimClTelemetry tel;
        int ok0 = crank_to_idle(&g_cl, 0xDB01ULL);
        sim_cl_set_controls(&g_cl, 1, 0, 0.60, 0, 20.0, 0);
        sim_cl_step_duration(&g_cl, 0.8);
        sim_cl_get_telemetry(&g_cl, &tel);
        int ok = ok0 && (fabs(tel.app_frac - 0.60) < 0.03) &&
                 (fabs(tel.etc_cmd - tel.tps_frac) < 0.05) &&
                 (tel.tps_frac > 0.45) &&
                 (fabs((tel.v_app1_V + tel.v_app2_V) - 5.0) < 0.1) &&
                 (fabs((tel.v_tps1_V + tel.v_tps2_V) - 5.0) < 0.45) /* +2*Vgnd lift */ &&
                 (tel.dtc_count == 0);
        pass_all &= ok;
        printf("  DBW-2 (CL Track)   : APP=%.0f%% tgt=%.0f%% TPS=%.0f%% duty=%+.2f Vapp=%.2f/%.2f Vtps=%.2f/%.2f DTC=%d -> %s\n",
               tel.app_frac * 100, tel.etc_cmd * 100, tel.tps_frac * 100, tel.etc_duty,
               tel.v_app1_V, tel.v_app2_V, tel.v_tps1_V, tel.v_tps2_V, tel.dtc_count,
               ok ? "PASS" : "FAIL");
    }

    /* DBW-3: APP1 open -> derate (pedal_est 0, target capped) + DTC + limp */
    {
        SimClTelemetry tel;
        crank_to_idle(&g_cl, 0xDB02ULL);
        sim_cl_set_controls(&g_cl, 1, 0, 0.80, 0, 20.0, 0);
        sim_cl_step_duration(&g_cl, 0.4);
        sim_cl_set_harness_sens_fault(&g_cl, HPIN_APP1, WIRE_FAULT_OPEN);
        sim_cl_step_duration(&g_cl, 0.4);
        sim_cl_get_telemetry(&g_cl, &tel);
        int ok = (tel.app_frac < 0.02) && (tel.etc_cmd <= 0.251) &&
                 (g_cl.ecu_fnd.diag.app_fault == 1) &&
                 (g_cl.ecu_fnd.diag.status[DTC_TPS_CORR] == DTC_ST_CONFIRMED) &&
                 (tel.limp_home == 1);
        pass_all &= ok;
        printf("  DBW-3 (APP Open)   : APPest=%.0f%% tgt=%.0f%% TPS=%.0f%% app_fault=%d limp=%d -> %s\n",
               tel.app_frac * 100, tel.etc_cmd * 100, tel.tps_frac * 100,
               g_cl.ecu_fnd.diag.app_fault, tel.limp_home, ok ? "PASS" : "FAIL");
    }

    /* DBW-4: HPACT_ETC open at pedal -> spring to limp + stuck DTC + limp */
    {
        SimClTelemetry tel;
        crank_to_idle(&g_cl, 0xDB03ULL);
        sim_cl_set_controls(&g_cl, 1, 0, 0.60, 0, 20.0, 0);
        sim_cl_step_duration(&g_cl, 0.5);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_ETC, WIRE_FAULT_OPEN);
        sim_cl_step_duration(&g_cl, 0.9);
        sim_cl_get_telemetry(&g_cl, &tel);
        /* stuck flag itself clears once derate drops target to idle;
         * DTC + limp latch (that latch is the fail-safe assertion) */
        int ok = (tel.tps_frac < 0.12) &&
                 (g_cl.ecu_fnd.diag.status[DTC_TPS_CORR] == DTC_ST_CONFIRMED) &&
                 (tel.limp_home == 1) && (tel.etc_cmd <= 0.251);
        pass_all &= ok;
        printf("  DBW-4 (ETC Open)   : TPS=%.0f%% tgt=%.0f%% stuck=%d limp=%d -> %s\n",
               tel.tps_frac * 100, tel.etc_cmd * 100,
               g_cl.ecu_fnd.diag.etc_stuck_fault, tel.limp_home, ok ? "PASS" : "FAIL");
    }

    /* DBW-5: HPACT_ETC short-vbatt -> full drive WOT + stuck DTC;
     *        key-off -> spring return to limp, APP/TPS volts 0 */
    {
        SimClTelemetry tel, tel_off;
        crank_to_idle(&g_cl, 0xDB04ULL);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_ETC, WIRE_FAULT_SHORT_VBATT);
        sim_cl_step_duration(&g_cl, 0.9);
        sim_cl_get_telemetry(&g_cl, &tel);
        int ok_short = (tel.tps_frac > 0.95) &&
                       (g_cl.ecu_fnd.diag.etc_stuck_fault == 1) &&
                       (tel.limp_home == 1);
        sim_cl_set_harness_act_fault(&g_cl, HPACT_ETC, WIRE_FAULT_NONE);
        sim_cl_set_controls(&g_cl, 0, 0, 0.0, 0, 0.0, 0);
        sim_cl_step_duration(&g_cl, 0.6);
        sim_cl_get_telemetry(&g_cl, &tel_off);
        int ok_off = (tel_off.tps_frac < 0.12) && (tel_off.v_app1_V < 0.1) &&
                     (tel_off.v_tps1_V < 0.1);
        int ok = ok_short && ok_off;
        pass_all &= ok;
        printf("  DBW-5 (Short/KeyOff): short TPS=%.0f%% stuck=%d limp=%d | keyoff TPS=%.0f%% Vapp1=%.2f Vtps1=%.2f -> %s\n",
               tel.tps_frac * 100, g_cl.ecu_fnd.diag.etc_stuck_fault, tel.limp_home,
               tel_off.tps_frac * 100, tel_off.v_app1_V, tel_off.v_tps1_V,
               ok ? "PASS" : "FAIL");
    }

    printf("DBW M10 Summary: %s\n", pass_all ? "5/5 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}
