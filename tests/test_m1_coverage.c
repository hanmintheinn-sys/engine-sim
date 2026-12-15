#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim_orchestrator.h"

static SimClosedLoop g_cl_a;
static SimClosedLoop g_cl_b;

static void check_cond(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        exit(1);
    }
}

static void crank_and_warm_start(SimClosedLoop *cl)
{
    int i;
    for (i = 0; i < 15000; ++i) {
        double rpm = cl->sock_next.omega_crank * (30.0 / CORE_PI);
        int crank_on = (cl->clk.time_s < 0.75 &&
                        !(cl->sock_next.ecu_fnd_out.sync_mode == ECU_SYNC_FULL_720 && rpm > 480.0)) ? 1 : 0;
        sim_cl_set_controls(cl, 1, crank_on, 0.0, 0, 0.0, 0);
        check_cond(sim_cl_step_tick(cl) == 0, "step_tick failed during crank");
    }
    sim_cl_set_controls(cl, 1, 0, 0.0, 0, 0.0, 0);
    check_cond(sim_cl_step_duration(cl, 0.80) == 0, "step_duration idle settle failed");
}

int main(void)
{
    printf("=== M1 Architectural & Runtime Coverage Verification ===\n");

    /* M1-1: DR-006 Single Authoritative Mount Solver in SimClosedLoop */
    {
        double vib_ok, vib_torn;
        check_cond(sim_cl_init(&g_cl_a, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 99ULL) == 0,
                   "M1-1 cl_init");
        check_cond(g_cl_a.block_head.cfg.mount_external == 1 &&
                   g_cl_a.pulley.cfg.mount_external == 1,
                   "M1-1 mount_external flags must be enabled in SimClosedLoop");

        crank_and_warm_start(&g_cl_a);
        sim_cl_set_balancer_enabled(&g_cl_a, 0);
        sim_cl_set_controls(&g_cl_a, 1, 0, 0.30, 0, 0.0, 0);
        check_cond(sim_cl_step_duration(&g_cl_a, 0.40) == 0, "M1-1 baseline run");
        vib_ok = g_cl_a.bal_mount.vib_rms_ms2;

        check_cond(g_cl_a.block_head.y_mount_m == 0.0 &&
                   g_cl_a.block_head.out.y_mount_m == 0.0 &&
                   g_cl_a.block_head.out.a_mount_ms2 == 0.0,
                   "M1-1 block_head must have zero duplicate mount integration");
        check_cond(g_cl_a.pulley.y_mount_m == 0.0 &&
                   g_cl_a.pulley.v_mount_ms == 0.0 &&
                   g_cl_a.pulley.a_mount_ms2 == 0.0,
                   "M1-1 pulley must have zero duplicate mount integration");
        check_cond(fabs(g_cl_a.pulley.theta_snout_rad) > 1e-6 &&
                   g_cl_a.block_head.out.T_head_K > 330.0,
                   "M1-1 pulley torsional & block_head thermal must remain active");

        sim_cl_set_engine_fault(&g_cl_a, CL_FAULT_MOUNT_TORN, 1.0);
        check_cond(sim_cl_step_duration(&g_cl_a, 0.40) == 0, "M1-1 torn mount run");
        vib_torn = g_cl_a.bal_mount.vib_rms_ms2;
        check_cond(vib_torn > vib_ok * 1.15 &&
                   g_cl_a.block_head.y_mount_m == 0.0 &&
                   g_cl_a.pulley.y_mount_m == 0.0,
                   "M1-1 CL_FAULT_MOUNT_TORN must drive bal_mount only");

        printf("  M1-1 (DR-006 Mount Auth) : vib=%.2f->%.2fm/s2 bh_y=%.1e pul_y=%.1e -> PASS\n",
               vib_ok, vib_torn, g_cl_a.block_head.out.y_mount_m, g_cl_a.pulley.y_mount_m);
    }

    /* M1-2: DYNO_SPEED_HOLD Closed-Loop Verification & Bit-Exact Determinism */
    {
        double w_tgt = 220.0; /* ~2100.8 RPM */
        int pass;
        for (pass = 0; pass < 2; ++pass) {
            SimClosedLoop *cl = (pass == 0) ? &g_cl_a : &g_cl_b;
            check_cond(sim_cl_init(cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 101ULL) == 0,
                       "M1-2 cl_init");
            crank_and_warm_start(cl);
            cl->env.cfg.dyno_mode = DYNO_SPEED_HOLD;
            cl->ctrl_dyno_omega_tgt_rads = w_tgt;
            sim_cl_set_controls(cl, 1, 0, 0.55, 0, 0.0, 1);
            check_cond(sim_cl_step_duration(cl, 2.50) == 0, "M1-2 dyno speed hold run");
        }
        check_cond(memcmp(&g_cl_a, &g_cl_b, sizeof(SimClosedLoop)) == 0,
                   "M1-2 DYNO_SPEED_HOLD determinism failed");
        check_cond(g_cl_a.env.cfg.dyno_mode == DYNO_SPEED_HOLD, "M1-2 dyno_mode preserved");
        check_cond(fabs(g_cl_a.sock_next.omega_crank - w_tgt) < 12.0,
                   "M1-2 omega did not hold target speed");
        check_cond(g_cl_a.sock_next.env_out.tau_load_Nm > 10.0 &&
                   g_cl_a.sock_next.env_out.P_dyno_absorb_W > 2000.0,
                   "M1-2 dyno did not absorb positive power");

        printf("  M1-2 (DYNO_SPEED_HOLD)   : w=%.2f/%.2frad/s tau=%.1fNm P=%.1fkW memcmp=0 -> PASS\n",
               g_cl_a.sock_next.omega_crank, w_tgt,
               g_cl_a.sock_next.env_out.tau_load_Nm,
               g_cl_a.sock_next.env_out.P_dyno_absorb_W * 1e-3);
    }

    /* M1-3: DYNO_VEHICLE_ROAD (Flat vs 8% Uphill Grade) & Bit-Exact Determinism */
    {
        static SimClosedLoop cl_flat_dup;
        /* Flat run A and duplicate B */
        for (int pass = 0; pass < 2; ++pass) {
            SimClosedLoop *cl = (pass == 0) ? &g_cl_a : &cl_flat_dup;
            check_cond(sim_cl_init(cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 202ULL) == 0,
                       "M1-3 flat init");
            crank_and_warm_start(cl);
            sim_cl_set_controls(cl, 1, 0, 0.30, 0, 0.0, 0);
            check_cond(sim_cl_step_duration(cl, 0.40) == 0, "M1-3 flat pre-rev");
            cl->env.cfg.dyno_mode = DYNO_VEHICLE_ROAD;
            cl->env.cfg.gear_ratio_total = 4.5;
            cl->env.cfg.road_grade_rad = 0.0;
            sim_cl_set_controls(cl, 1, 0, 0.30, 0, 0.0, 1);
            check_cond(sim_cl_step_duration(cl, 1.50) == 0, "M1-3 flat road run");
        }
        check_cond(memcmp(&g_cl_a, &cl_flat_dup, sizeof(SimClosedLoop)) == 0,
                   "M1-3 DYNO_VEHICLE_ROAD determinism failed");

        /* Uphill 8% grade run */
        check_cond(sim_cl_init(&g_cl_b, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 202ULL) == 0,
                   "M1-3 hill init");
        crank_and_warm_start(&g_cl_b);
        sim_cl_set_controls(&g_cl_b, 1, 0, 0.30, 0, 0.0, 0);
        check_cond(sim_cl_step_duration(&g_cl_b, 0.40) == 0, "M1-3 hill pre-rev");
        g_cl_b.env.cfg.dyno_mode = DYNO_VEHICLE_ROAD;
        g_cl_b.env.cfg.gear_ratio_total = 4.5;
        g_cl_b.env.cfg.road_grade_rad = 0.08;
        sim_cl_set_controls(&g_cl_b, 1, 0, 0.30, 0, 0.0, 1);
        check_cond(sim_cl_step_duration(&g_cl_b, 1.50) == 0, "M1-3 hill road run");

        check_cond(g_cl_a.sock_next.env_out.v_veh_ms > 5.0 &&
                   g_cl_a.sock_next.env_out.v_ram_air_ms > 5.0 &&
                   g_cl_b.sock_next.env_out.v_veh_ms > 5.0,
                   "M1-3 vehicle speed / ram air invalid");
        check_cond(g_cl_b.sock_next.env_out.tau_load_Nm > 1.5 * g_cl_a.sock_next.env_out.tau_load_Nm &&
                   g_cl_b.sock_next.omega_crank < g_cl_a.sock_next.omega_crank,
                   "M1-3 uphill grade must increase road torque and reduce engine speed");

        printf("  M1-3 (DYNO_VEHICLE_ROAD) : v=%.1fm/s Flat=%.1fNm(%.0fRPM) Hill=%.1fNm(%.0fRPM) memcmp=0 -> PASS\n",
               g_cl_a.sock_next.env_out.v_veh_ms,
               g_cl_a.sock_next.env_out.tau_load_Nm, g_cl_a.sock_next.omega_crank * 30.0 / CORE_PI,
               g_cl_b.sock_next.env_out.tau_load_Nm, g_cl_b.sock_next.omega_crank * 30.0 / CORE_PI);
    }

    /* M1-4: 2-Stroke Path Boundary & Deterministic Zero-NaN Stepping in SimClosedLoop */
    {
        double tau_fmep_4 = 0.0, tau_fmep_2 = 0.0;
        int spark_edges[2] = {0, 0};
        double rev_count = 0.0;

        /* Verify core_kin accepts n_strokes=2 and doubles FMEP torque per cycle */
        {
            CrankConfig c4, c2;
            CrankLoadParams ld;
            memset(&ld, 0, sizeof(ld));
            ld.p_max_bar = 40.0;
            ld.fmep_a = 0.85;
            ld.fmep_b = 4.0e-3;
            ld.fmep_c = 0.045;
            ld.fmep_d = 1.0e-3;
            ld.omega_eps = 10.0;
            check_cond(core_kin_init_layout(&c4, LAYOUT_1CYL, 0.086, 0.086, 0.143, 0.0, 10.5,
                                            0.35, 0.50, 0.30, 0.10, 0.095, 1) == 0, "M1-4 c4");
            c2 = c4;
            c2.n_strokes = 2;
            check_cond(core_kin_validate_config(&c2) == 0, "M1-4 c2 validate");
            tau_fmep_4 = core_kin_fmep_friction_torque(&c4, &ld, 150.0);
            tau_fmep_2 = core_kin_fmep_friction_torque(&c2, &ld, 150.0);
            check_cond(fabs(tau_fmep_2 - 2.0 * tau_fmep_4) < 1e-12, "M1-4 2-stroke FMEP ratio");
        }

        /* Step SimClosedLoop with n_strokes=2 and document exact 4-stroke orchestrator boundary */
        for (int pass = 0; pass < 2; ++pass) {
            SimClosedLoop *cl = (pass == 0) ? &g_cl_a : &g_cl_b;
            int prev_spk = 0;
            double th0 = 0.0;
            check_cond(sim_cl_init(cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 303ULL) == 0,
                       "M1-4 cl_init");
            cl->crank_cfg.n_strokes = 2;
            check_cond(core_kin_validate_config(&cl->crank_cfg) == 0, "M1-4 cl crank validate");
            crank_and_warm_start(cl);
            sim_cl_set_controls(cl, 1, 0, 0.30, 0, 0.0, 0);
            th0 = cl->crank.theta;
            spark_edges[pass] = 0;
            for (int i = 0; i < 20000; ++i) {
                int spk_now;
                check_cond(sim_cl_step_tick(cl) == 0, "M1-4 2-stroke tick failed");
                spk_now = cl->sock_next.ign_out[0].spark_fired ? 1 : 0;
                if (spk_now && !prev_spk) {
                    spark_edges[pass]++;
                }
                prev_spk = spk_now;
            }
            if (pass == 0) {
                rev_count = (cl->crank.theta - th0) / CORE_TWO_PI;
            }
        }
        check_cond(memcmp(&g_cl_a, &g_cl_b, sizeof(SimClosedLoop)) == 0,
                   "M1-4 2-stroke determinism failed");
        check_cond((g_cl_a.flags & SIM_ERR_NAN) == 0, "M1-4 2-stroke NaN flag set");

        /* Current SimClosedLoop orchestrator hardcodes 720-deg (4-stroke) sync/comb -> ~0.5 sparks/rev/cyl */
        double sparks_per_rev = (rev_count > 1.0) ? ((double)spark_edges[0] / rev_count) : 0.0;
        check_cond(sparks_per_rev > 0.35 && sparks_per_rev < 0.65,
                   "M1-4 unexpected firing cadence for current 720-deg SimClosedLoop boundary");

        printf("  M1-4 (2-Stroke Boundary) : FMEP_2/4=%.2f rev=%.1f spk/rev=%.3f (720-deg bound) memcmp=0 -> PASS\n",
               tau_fmep_2 / tau_fmep_4, rev_count, sparks_per_rev);
    }

    printf("M1 Coverage Summary: 4/4 PASS | OVERALL: PASS\n");
    return 0;
}
