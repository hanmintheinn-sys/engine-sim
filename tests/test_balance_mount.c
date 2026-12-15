#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core_kin.h"
#include "core_balance_mount.h"
#include "sim_orchestrator.h"

/* Static .bss instances (zero stack overflow, zero malloc) */
static SimClosedLoop g_cl_a;
static SimClosedLoop g_cl_b;

static void check(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        exit(1);
    }
}

static void eval_kin_at(const CrankConfig *cfg, CrankState *st, double theta, double omega)
{
    double p_zero[KIN_MAX_CYL] = {0};
    st->theta = theta;
    st->omega = omega;
    core_kin_eval_state(cfg, NULL, p_zero, CORE_P_ATM, 0.0, st, NULL);
}

int main(void)
{
    printf("=== Balancer Shaft, Dynamic CG & 6-DOF Mount Verification (B1-B5) ===\n");

    /* ---------- B1: I4 Twin 2x Lanchester Cancellation & 180-deg Timing Fault ---------- */
    {
        CrankConfig cfg;
        CrankState st;
        BalanceMountCfg bcfg;
        BalanceMountState bst;
        double w = 4000.0 * CORE_TWO_PI / 60.0;
        double max_raw_y = 0.0, max_net_on = 0.0, max_net_180 = 0.0, max_bal_x = 0.0;
        int i;

        check(core_kin_init_layout(&cfg, LAYOUT_I4, 0.086, 0.086, 0.143, 0.0, 10.5,
                                   0.42, 0.58, 0.30, 0.18, 0.096, 1) == 0, "B1 I4 layout");
        core_bm_init(&bcfg, &bst, &cfg, 120.0);
        check(bcfg.bal.mode == BAL_MODE_2X_TWIN && bcfg.bal.enabled == 1, "B1 mode == 2X_TWIN");

        for (i = 0; i < 360; ++i) {
            double th = (double)i * CORE_TWO_PI / 360.0;
            eval_kin_at(&cfg, &st, th, w);

            bcfg.bal.enabled = 1;
            bcfg.bal.phase_err_rad = 0.0;
            core_bm_step(&bcfg, &bst, &cfg, &st, 0.0, 0.0);
            if (fabs(bst.F_raw_y) > max_raw_y) max_raw_y = fabs(bst.F_raw_y);
            if (fabs(bst.F_net_y) > max_net_on) max_net_on = fabs(bst.F_net_y);
            if (fabs(bst.F_bal_x) > max_bal_x) max_bal_x = fabs(bst.F_bal_x);

            /* 180-deg out-of-phase belt fault -> vibration must DOUBLE */
            bcfg.bal.phase_err_rad = CORE_PI;
            core_bm_step(&bcfg, &bst, &cfg, &st, 0.0, 0.0);
            if (fabs(bst.F_net_y) > max_net_180) max_net_180 = fabs(bst.F_net_y);
        }
        check(max_raw_y > 3000.0, "B1 I4 raw F2_y must be significant at 4000 RPM");
        check(max_net_on < max_raw_y * 0.01 && max_net_on < 1e-8, "B1 I4 twin 2x balancer must cancel >99% F2_y");
        check(max_bal_x < 1e-8, "B1 I4 twin shafts must cancel lateral F_bal_x");
        check(fabs(max_net_180 / max_raw_y - 2.0) < 1e-9, "B1 180-deg fault must double F2_y");
        printf("  B1 (I4 2x Lanchester)       : raw=%.1fN balON=%.2eN fault180=%.1fN (2.00x) -> PASS\n",
               max_raw_y, max_net_on, max_net_180);
    }

    /* ---------- B2: I3 & V6 1x Rocking Couple + 1CYL 1x Primary Force (with & without CW) ---------- */
    {
        CrankConfig cfg3, cfg6, cfg1, cfg1_nocw;
        CrankState st3, st6, st1, st1_nocw;
        BalanceMountCfg bcfg3, bcfg6, bcfg1, bcfg1_nocw;
        BalanceMountState bst3, bst6, bst1, bst1_nocw;
        double w = 3000.0 * CORE_TWO_PI / 60.0;
        double rms_m3_raw = 0.0, rms_m3_bal = 0.0, max_m3_1st_res = 0.0;
        double rms_m6_raw = 0.0, rms_m6_bal = 0.0, max_m6_1st_res = 0.0;
        double rms_f1_raw = 0.0, rms_f1_bal = 0.0, max_f1_1st_res = 0.0, max_f1_nocw_res = 0.0;
        int i;

        /* I3 */
        check(core_kin_init_layout(&cfg3, LAYOUT_I3, 0.082, 0.084, 0.140, 0.0, 10.5,
                                   0.38, 0.52, 0.30, 0.15, 0.092, 1) == 0, "B2 I3 layout");
        core_bm_init(&bcfg3, &bst3, &cfg3, 95.0);
        check(bcfg3.bal.mode == BAL_MODE_1X_COUPLE, "B2 I3 mode == 1X_COUPLE");

        for (i = 0; i < 360; ++i) {
            double th = (double)i * CORE_TWO_PI / 360.0;
            eval_kin_at(&cfg3, &st3, th, w);
            core_bm_step(&bcfg3, &bst3, &cfg3, &st3, 0.0, 0.0);
            rms_m3_raw += bst3.M_raw_x * bst3.M_raw_x + bst3.M_raw_y * bst3.M_raw_y;
            rms_m3_bal += (bst3.M_raw_x + bst3.M_bal_x) * (bst3.M_raw_x + bst3.M_bal_x)
                        + (bst3.M_raw_y + bst3.M_bal_y) * (bst3.M_raw_y + bst3.M_bal_y);
            double res1 = hypot(st3.M1_x + bst3.M_bal_x, st3.M1_y + bst3.M_bal_y);
            if (res1 > max_m3_1st_res) max_m3_1st_res = res1;
        }
        rms_m3_raw = sqrt(rms_m3_raw / 360.0);
        rms_m3_bal = sqrt(rms_m3_bal / 360.0);
        check(max_m3_1st_res < 1e-9, "B2 I3 must cancel M1_fwd + M1_bwd to machine precision");
        check(rms_m3_raw > 50.0 && rms_m3_bal < rms_m3_raw * 0.25, "B2 I3 total rocking couple drop");

        /* V6 (60 deg) */
        check(core_kin_init_layout(&cfg6, LAYOUT_V6, 0.086, 0.086, 0.143, 0.0, 10.5,
                                   0.38, 0.55, 0.30, 0.18, 0.095, 1) == 0, "B2 V6 layout");
        core_bm_init(&bcfg6, &bst6, &cfg6, 130.0);
        check(bcfg6.bal.mode == BAL_MODE_1X_COUPLE, "B2 V6 mode == 1X_COUPLE");

        for (i = 0; i < 360; ++i) {
            double th = (double)i * CORE_TWO_PI / 360.0;
            eval_kin_at(&cfg6, &st6, th, w);
            core_bm_step(&bcfg6, &bst6, &cfg6, &st6, 0.0, 0.0);
            rms_m6_raw += bst6.M_raw_x * bst6.M_raw_x + bst6.M_raw_y * bst6.M_raw_y;
            rms_m6_bal += (bst6.M_raw_x + bst6.M_bal_x) * (bst6.M_raw_x + bst6.M_bal_x)
                        + (bst6.M_raw_y + bst6.M_bal_y) * (bst6.M_raw_y + bst6.M_bal_y);
            double res1 = hypot(st6.M1_x + bst6.M_bal_x, st6.M1_y + bst6.M_bal_y);
            if (res1 > max_m6_1st_res) max_m6_1st_res = res1;
        }
        rms_m6_raw = sqrt(rms_m6_raw / 360.0);
        rms_m6_bal = sqrt(rms_m6_bal / 360.0);
        check(max_m6_1st_res < 1e-9, "B2 V6 must cancel M1_fwd + M1_bwd to machine precision");
        check(rms_m6_raw > 200.0 && rms_m6_bal < rms_m6_raw * 0.35, "B2 V6 total rocking couple drop");

        /* 1CYL (with_cw=1 and with_cw=0) */
        check(core_kin_init_layout(&cfg1, LAYOUT_1CYL, 0.086, 0.086, 0.143, 0.0, 10.0,
                                   0.42, 0.58, 0.30, 0.06, 0.096, 1) == 0, "B2 1CYL layout");
        core_bm_init(&bcfg1, &bst1, &cfg1, 45.0);
        check(bcfg1.bal.mode == BAL_MODE_1X_FORCE, "B2 1CYL mode == 1X_FORCE");

        check(core_kin_init_layout(&cfg1_nocw, LAYOUT_1CYL, 0.086, 0.086, 0.143, 0.0, 10.0,
                                   0.42, 0.58, 0.30, 0.06, 0.096, 0) == 0, "B2 1CYL no-CW layout");
        core_bm_init(&bcfg1_nocw, &bst1_nocw, &cfg1_nocw, 45.0);
        check(bcfg1_nocw.bal.mode == BAL_MODE_1X_FORCE && bcfg1_nocw.bal.cw_force_mr > 0.0, "B2 1CYL no-CW +1x trim");

        for (i = 0; i < 360; ++i) {
            double th = (double)i * CORE_TWO_PI / 360.0;
            eval_kin_at(&cfg1, &st1, th, w);
            core_bm_step(&bcfg1, &bst1, &cfg1, &st1, 0.0, 0.0);
            rms_f1_raw += bst1.F_raw_x * bst1.F_raw_x + bst1.F_raw_y * bst1.F_raw_y;
            rms_f1_bal += bst1.F_net_x * bst1.F_net_x + bst1.F_net_y * bst1.F_net_y;
            double res1 = hypot(st1.F1_x + bst1.F_bal_x, st1.F1_y + bst1.F_bal_y);
            if (res1 > max_f1_1st_res) max_f1_1st_res = res1;

            eval_kin_at(&cfg1_nocw, &st1_nocw, th, w);
            core_bm_step(&bcfg1_nocw, &bst1_nocw, &cfg1_nocw, &st1_nocw, 0.0, 0.0);
            double res_nocw = hypot(st1_nocw.F1_x + bst1_nocw.F_bal_x, st1_nocw.F1_y + bst1_nocw.F_bal_y);
            if (res_nocw > max_f1_nocw_res) max_f1_nocw_res = res_nocw;
        }
        rms_f1_raw = sqrt(rms_f1_raw / 360.0);
        rms_f1_bal = sqrt(rms_f1_bal / 360.0);
        check(max_f1_1st_res < 1e-9 && max_f1_nocw_res < 1e-9, "B2 1CYL must cancel F1_fwd + F1_bwd");
        check(rms_f1_bal < rms_f1_raw * 0.72, "B2 1CYL 1x balancer must cut shaking force");
        printf("  B2 (I3/V6 & 1CYL 1x Bal)    : I3=%.1f->%.1fNm V6=%.1f->%.1fNm 1CYL=%.0f->%.0fN (M1/F1_res=%.1e) -> PASS\n",
               rms_m3_raw, rms_m3_bal, rms_m6_raw, rms_m6_bal, rms_f1_raw, rms_f1_bal, max_f1_nocw_res);
    }

    /* ---------- B3: Dynamic CG Newton Consistency (-M * d2(r_cg)/dt2 == F_shaking) ---------- */
    {
        CrankConfig cfg;
        CrankState st_m, st_0, st_p;
        BalanceMountCfg bcfg;
        BalanceMountState bst_m, bst_0, bst_p;
        double w = 3000.0 * CORE_TWO_PI / 60.0;
        double h = 1e-4; /* rad */
        double th = 0.35;
        double f_fd_x, f_fd_y, rel_err_y, rel_err_x;

        check(core_kin_init_layout(&cfg, LAYOUT_1CYL, 0.086, 0.086, 0.143, 0.0, 10.0,
                                   0.42, 0.58, 0.30, 0.06, 0.096, 0) == 0, "B3 layout");
        core_bm_init(&bcfg, &bst_0, &cfg, 50.0);
        bcfg.bal.enabled = 1;

        eval_kin_at(&cfg, &st_m, th - h, w);
        eval_kin_at(&cfg, &st_0, th,     w);
        eval_kin_at(&cfg, &st_p, th + h, w);
        core_bm_step(&bcfg, &bst_m, &cfg, &st_m, 0.0, 0.0);
        core_bm_step(&bcfg, &bst_0, &cfg, &st_0, 0.0, 0.0);
        core_bm_step(&bcfg, &bst_p, &cfg, &st_p, 0.0, 0.0);

        /* -M * d2(cg)/dth2 * w^2 vs F_net (differs only by O(lam^3) 4th harmonic) */
        f_fd_x = -bcfg.m_total_kg * ((bst_p.cg_x - 2.0 * bst_0.cg_x + bst_m.cg_x) / (h * h)) * w * w;
        f_fd_y = -bcfg.m_total_kg * ((bst_p.cg_y - 2.0 * bst_0.cg_y + bst_m.cg_y) / (h * h)) * w * w;
        rel_err_x = fabs(f_fd_x - bst_0.F_net_x) / core_max(fabs(bst_0.F_net_x), 100.0);
        rel_err_y = fabs(f_fd_y - bst_0.F_net_y) / core_max(fabs(bst_0.F_net_y), 100.0);
        check(rel_err_x < 0.01 && rel_err_y < 0.05, "B3 Dynamic CG -M*a_cg must match F_net");
        printf("  B3 (Dynamic CG Newton Check): dCG=(%.3f,%.3f)mm relErr=(%.3f%%,%.3f%%) -> PASS\n",
               bst_0.dcg_x * 1e3, bst_0.dcg_y * 1e3, rel_err_x * 100.0, rel_err_y * 100.0);
    }

    /* ---------- B4: 6-DOF Mounts, Belt-Broken, Torn-Mount RMS & Bump-Stop Velocity Arrest ---------- */
    {
        CrankConfig cfg;
        CrankState st;
        BalanceMountCfg bcfg;
        BalanceMountState bst_on, bst_belt, bst_torn, bst_stop;
        double w = 3600.0 * CORE_TWO_PI / 60.0;
        double dt = 0.0005;
        double tau_load = 120.0;
        double peak_y_on = 0.0, peak_y_belt = 0.0, peak_pitch_torn = 0.0, peak_pitch_ok = 0.0;
        int i;

        check(core_kin_init_layout(&cfg, LAYOUT_I4, 0.086, 0.086, 0.143, 0.0, 10.5,
                                   0.42, 0.58, 0.30, 0.18, 0.096, 1) == 0, "B4 I4 layout");

        /* Case A: I4 Balancer ON + Intact Mounts */
        core_bm_init(&bcfg, &bst_on, &cfg, 120.0);
        for (i = 0; i < 2000; ++i) {
            eval_kin_at(&cfg, &st, w * (double)i * dt, w);
            core_bm_step(&bcfg, &bst_on, &cfg, &st, tau_load, dt);
            if (i > 1200 && fabs(bst_on.disp_y) > peak_y_on) peak_y_on = fabs(bst_on.disp_y);
        }

        /* Case B: I4 Balance Belt Broken -> drag drops to 0, RMS accel spikes */
        core_bm_init(&bcfg, &bst_belt, &cfg, 120.0);
        bcfg.bal.fault_belt_broken = 1;
        for (i = 0; i < 2000; ++i) {
            eval_kin_at(&cfg, &st, w * (double)i * dt, w);
            core_bm_step(&bcfg, &bst_belt, &cfg, &st, tau_load, dt);
            if (i > 1200) {
                if (fabs(bst_belt.disp_y) > peak_y_belt) peak_y_belt = fabs(bst_belt.disp_y);
                if (fabs(bst_belt.pitch_x) > peak_pitch_ok) peak_pitch_ok = fabs(bst_belt.pitch_x);
            }
        }

        /* Case C: I4 Belt Broken + Torn FR Mount -> asymmetric pitch + higher RMS */
        core_bm_init(&bcfg, &bst_torn, &cfg, 120.0);
        bcfg.bal.fault_belt_broken = 1;
        bcfg.fault_mount_torn = 1;
        for (i = 0; i < 2000; ++i) {
            eval_kin_at(&cfg, &st, w * (double)i * dt, w);
            core_bm_step(&bcfg, &bst_torn, &cfg, &st, tau_load, dt);
            if (i > 1200 && fabs(bst_torn.pitch_x) > peak_pitch_torn) {
                peak_pitch_torn = fabs(bst_torn.pitch_x);
            }
        }

        check(bst_on.roll_z < -0.001, "B4 positive crank torque must roll block negatively about Z");
        check(bst_on.tau_bal_drag_Nm > 0.5 && bst_belt.tau_bal_drag_Nm == 0.0, "B4 belt broken drag must drop to 0");
        check(peak_y_belt > peak_y_on * 10.0, "B4 belt broken must spike vertical mount shake");
        check(bst_belt.vib_rms_ms2 > bst_on.vib_rms_ms2 * 10.0, "B4 RMS accel must spike on broken belt");
        check(peak_pitch_torn > peak_pitch_ok * 2.0, "B4 torn mount must induce asymmetric pitch coupling");

        /* Case D: Severe fault + shock pushing into +/-0.025m & +/-0.18rad bump stops -> outward velocity arrested */
        core_bm_init(&bcfg, &bst_stop, &cfg, 120.0);
        bcfg.bal.phase_err_rad = CORE_PI;
        bcfg.fault_mount_torn = 1;
        bst_stop.vel_y = 5.0; /* Vertical shock into +0.025m top snubber stop */
        double w_hi = 4000.0 * CORE_TWO_PI / 60.0;
        int hit_disp_stop = 0, hit_roll_stop = 0;
        for (i = 0; i < 1000; ++i) {
            eval_kin_at(&cfg, &st, w_hi * (double)i * dt, w_hi);
            core_bm_step(&bcfg, &bst_stop, &cfg, &st, 12000.0, dt);
            check(fabs(bst_stop.disp_x) <= 0.025 + 1e-12 &&
                  fabs(bst_stop.disp_y) <= 0.025 + 1e-12 &&
                  fabs(bst_stop.disp_z) <= 0.025 + 1e-12, "B4 disp bump-stop bound");
            check(fabs(bst_stop.pitch_x) <= 0.15 + 1e-12 &&
                  fabs(bst_stop.yaw_y)   <= 0.15 + 1e-12 &&
                  fabs(bst_stop.roll_z)  <= 0.18 + 1e-12, "B4 angle bump-stop bound");
            if (bst_stop.disp_y >= 0.025 - 1e-12) {
                hit_disp_stop = 1;
                check(bst_stop.vel_y <= 0.0, "B4 outward +Y vel must be arrested at +0.025 stop");
            } else if (bst_stop.disp_y <= -0.025 + 1e-12) {
                hit_disp_stop = 1;
                check(bst_stop.vel_y >= 0.0, "B4 outward -Y vel must be arrested at -0.025 stop");
            }
            if (bst_stop.roll_z <= -0.18 + 1e-12) {
                hit_roll_stop = 1;
                check(bst_stop.w_roll >= 0.0, "B4 outward roll velocity must be arrested at -0.18 stop");
            }
        }
        check(hit_disp_stop && hit_roll_stop, "B4 severe fault must hit both disp & roll bump-stops");
        printf("  B4 (Mounts/Belt/Torn/Stop)  : y=%.3f->%.3fmm vib=%.2f->%.2f rollStop=%.3frad(w=%.2f) -> PASS\n",
               peak_y_on * 1e3, peak_y_belt * 1e3, bst_on.vib_rms_ms2, bst_belt.vib_rms_ms2,
               bst_stop.roll_z, bst_stop.w_roll);
    }

    /* ---------- B5: Closed-Loop End-to-End Integration, Faults & Bit-Exact Determinism ---------- */
    {
        double vib_on, vib_belt, vib_180, vib_torn;
        double drag_on, drag_off;

        check(sim_cl_init(&g_cl_a, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 99ULL) == 0, "B5 cl_init");
        sim_cl_set_controls(&g_cl_a, 1, 1, 0.25, 0, 0.0, 0);
        sim_cl_step_duration(&g_cl_a, 0.55);
        sim_cl_set_controls(&g_cl_a, 1, 0, 0.20, 0, 10.0, 1);
        sim_cl_step_duration(&g_cl_a, 0.80);
        vib_on  = g_cl_a.bal_mount.vib_rms_ms2;
        drag_on = g_cl_a.bal_mount.tau_bal_drag_Nm;
        check(drag_on > 0.3 && g_cl_a.sock_next.tau_bal_drag_Nm == drag_on, "B5 balancer drag wired to socket");

        /* Fault: belt broken */
        sim_cl_set_engine_fault(&g_cl_a, CL_FAULT_BAL_BELT_BROKEN, 1.0);
        sim_cl_step_duration(&g_cl_a, 0.35);
        vib_belt = g_cl_a.bal_mount.vib_rms_ms2;
        drag_off = g_cl_a.bal_mount.tau_bal_drag_Nm;
        check(drag_off == 0.0 && vib_belt > vib_on * 2.0, "B5 CL_FAULT_BAL_BELT_BROKEN must zero drag & spike vib");
        sim_cl_set_engine_fault(&g_cl_a, CL_FAULT_BAL_BELT_BROKEN, 0.0);
        sim_cl_step_duration(&g_cl_a, 0.25);

        /* Fault: 180-deg phase error */
        sim_cl_set_engine_fault(&g_cl_a, CL_FAULT_BAL_PHASE_180, 1.0);
        sim_cl_step_duration(&g_cl_a, 0.35);
        vib_180 = g_cl_a.bal_mount.vib_rms_ms2;
        check(vib_180 > vib_belt * 1.5, "B5 CL_FAULT_BAL_PHASE_180 must exceed belt-broken vib");
        sim_cl_set_engine_fault(&g_cl_a, CL_FAULT_BAL_PHASE_180, 0.0);

        /* Fault: torn FR mount (synced across bal_mount_cfg, block_head, pulley) */
        sim_cl_set_engine_fault(&g_cl_a, CL_FAULT_MOUNT_TORN, 1.0);
        check(g_cl_a.bal_mount_cfg.fault_mount_torn == 1 &&
              g_cl_a.block_head.cfg.fault_mount_torn == 1 &&
              g_cl_a.pulley.cfg.fault_mount_torn == 1, "B5 torn mount fault must sync across subsystems");
        sim_cl_set_balancer_enabled(&g_cl_a, 0);
        sim_cl_step_duration(&g_cl_a, 0.35);
        vib_torn = g_cl_a.bal_mount.vib_rms_ms2;
        check(vib_torn > vib_on * 2.0, "B5 balancer disabled + torn mount must raise vib RMS");

        /* Bit-exact determinism across two independent closed-loop trajectories */
        for (int pass = 0; pass < 2; ++pass) {
            SimClosedLoop *cl = (pass == 0) ? &g_cl_a : &g_cl_b;
            check(sim_cl_init(cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 777ULL) == 0, "B5 det init");
            sim_cl_set_controls(cl, 1, 1, 0.25, 0, 0.0, 0);
            sim_cl_step_duration(cl, 0.40);
            sim_cl_set_engine_fault(cl, CL_FAULT_BAL_PHASE_180, 1.0);
            sim_cl_set_engine_fault(cl, CL_FAULT_MOUNT_TORN, 1.0);
            sim_cl_step_duration(cl, 0.25);
            sim_cl_set_balancer_enabled(cl, 0);
            sim_cl_step_duration(cl, 0.15);
        }
        check(memcmp(&g_cl_a, &g_cl_b, sizeof(SimClosedLoop)) == 0, "B5 bit-exact determinism failed");
        printf("  B5 (ClosedLoop+Faults+Det)  : vib(on=%.2f belt=%.2f 180=%.2f torn=%.2f) drag=%.2fNm memcmp=0 -> PASS\n",
               vib_on, vib_belt, vib_180, vib_torn, drag_on);
    }

    printf("Balancer Shaft, Dynamic CG & 6-DOF Mount Gate (B1-B5): PASS\n");
    return 0;
}
