#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "core_kin.h"
#include "core_valve_kin.h"

/* ---------- K1: Geometry & 4th-order Central Finite-Difference Check ---------- */
static int run_k1(FILE *jf)
{
    const double offsets[2] = {0.0, 0.0015};
    const char *names[2] = {"e_0", "e_1p5mm"};
    int c, i, all_ok = 1;
    const double h = 1.0e-3;

    if (jf) fprintf(jf, "  \"K1\": {\n    \"cases\": {\n");

    for (c = 0; c < 2; ++c) {
        CrankConfig cfg;
        CylinderKin ck, cp1, cm1, cp2, cm2;
        double max_ds = 0.0, max_d2s = 0.0, max_dphi = 0.0, max_d2phi = 0.0, max_geom = 0.0;
        double cr_meas, cr_err, ds_tdc, ds_bdc;
        int ok;

        if (core_kin_init_layout(&cfg, LAYOUT_1CYL, 0.086, 0.086, 0.143,
                                 offsets[c], 10.5, 0.35, 0.50, 0.30, 0.05, 0.095, 0) != 0) {
            return 0;
        }
        core_kin_eval_slider(&cfg, cfg.theta_tdc, &ck);
        ds_tdc = fabs(ck.ds_dth);
        double V_min = ck.V;
        core_kin_eval_slider(&cfg, cfg.theta_bdc, &ck);
        ds_bdc = fabs(ck.ds_dth);
        double V_max = ck.V;
        cr_meas = V_max / V_min;
        cr_err = fabs(cr_meas - 10.5) / 10.5;

        for (i = 0; i < 720; ++i) {
            double th = (CORE_TWO_PI * (double)i) / 720.0;
            double ds_fd, d2s_fd, dphi_fd, d2phi_fd, dx, dy, geom;
            core_kin_eval_slider(&cfg, th, &ck);
            core_kin_eval_slider(&cfg, th + h, &cp1);
            core_kin_eval_slider(&cfg, th - h, &cm1);
            core_kin_eval_slider(&cfg, th + 2.0 * h, &cp2);
            core_kin_eval_slider(&cfg, th - 2.0 * h, &cm2);

            ds_fd    = (-cp2.s   + 8.0 * cp1.s   - 8.0 * cm1.s   + cm2.s)   / (12.0 * h);
            d2s_fd   = (-cp2.ds_dth + 8.0 * cp1.ds_dth - 8.0 * cm1.ds_dth + cm2.ds_dth) / (12.0 * h);
            dphi_fd  = (-cp2.phi + 8.0 * cp1.phi - 8.0 * cm1.phi + cm2.phi) / (12.0 * h);
            d2phi_fd = (-cp2.dphi_dth + 8.0 * cp1.dphi_dth - 8.0 * cm1.dphi_dth + cm2.dphi_dth) / (12.0 * h);

            max_ds    = core_max(max_ds,    fabs(ck.ds_dth    - ds_fd)    / cfg.r);
            max_d2s   = core_max(max_d2s,   fabs(ck.d2s_dth2  - d2s_fd)   / cfg.r);
            max_dphi  = core_max(max_dphi,  fabs(ck.dphi_dth  - dphi_fd));
            max_d2phi = core_max(max_d2phi, fabs(ck.d2phi_dth2 - d2phi_fd));

            dx = cfg.e_pin - cfg.r * sin(th);
            dy = ck.s - cfg.r * cos(th);
            geom = fabs(dx * dx + dy * dy - cfg.l * cfg.l) / (cfg.l * cfg.l);
            max_geom = core_max(max_geom, geom);
        }

        ok = (cr_err <= 1.0e-12) && (ds_tdc <= 1.0e-13) && (ds_bdc <= 1.0e-13) &&
             (max_ds <= 1.0e-10) && (max_d2s <= 1.0e-10) &&
             (max_dphi <= 1.0e-10) && (max_d2phi <= 1.0e-10) && (max_geom <= 1.0e-14);
        if (!ok) all_ok = 0;

        printf("  K1 %-7s: CR=%.12f (err=%.2e) ds_fd=%.2e d2s_fd=%.2e dphi_fd=%.2e -> %s\n",
               names[c], cr_meas, cr_err, max_ds, max_d2s, max_dphi, ok ? "PASS" : "FAIL");
        if (jf) {
            fprintf(jf,
                    "      \"%s\": {\"cr_rel_err\": %.6e, \"max_ds_fd4_err\": %.6e, "
                    "\"max_d2s_fd4_err\": %.6e, \"max_dphi_fd4_err\": %.6e, "
                    "\"max_d2phi_fd4_err\": %.6e, \"pass\": %s}%s\n",
                    names[c], cr_err, max_ds, max_d2s, max_dphi, max_d2phi,
                    ok ? "true" : "false", (c == 0) ? "," : "");
        }
    }
    if (jf) fprintf(jf, "    },\n    \"pass\": %s\n  },\n", all_ok ? "true" : "false");
    return all_ok;
}

/* ---------- K2: Constant-omega Inertia Work & Free-Spin Energy Conservation ---------- */
static int run_k2(FILE *jf)
{
    CrankConfig cfg;
    CrankState st;
    CrankLoadParams ld;
    int i, ok_a = 1, ok_b = 1;
    double omega_c = 4000.0 * CORE_TWO_PI / 60.0;
    double int_e0 = 0.0, int_e15 = 0.0;
    const double offsets[2] = {0.0, 0.0015};
    double ints[2] = {0.0, 0.0};

    /* K2a: constant omega integral == 0.0 J */
    for (int c = 0; c < 2; ++c) {
        double dth = CORE_TWO_PI / 720.0;
        double sum = 0.0;
        core_kin_init_layout(&cfg, LAYOUT_1CYL, 0.086, 0.086, 0.143,
                             offsets[c], 10.5, 0.35, 0.50, 0.30, 0.05, 0.095, 0);
        for (i = 0; i < 720; ++i) {
            CylinderKin ck;
            double th = (double)i * dth;
            core_kin_eval_slider(&cfg, th, &ck);
            sum += (-cfg.m_recip * omega_c * omega_c * ck.ds_dth * ck.d2s_dth2) * dth;
        }
        ints[c] = sum;
        if (fabs(sum) > 1.0e-12) ok_a = 0;
    }
    int_e0  = ints[0];
    int_e15 = ints[1];

    /* K2b: free-spin frictionless slider-crank over 10 rev */
    core_kin_init_layout(&cfg, LAYOUT_1CYL, 0.086, 0.086, 0.143,
                         0.0015, 10.5, 0.38, 0.52, 0.30, 0.0035, 0.095, 0);
    memset(&ld, 0, sizeof(ld));
    ld.p_atm = CORE_P_ATM;
    core_kin_reset_state(&st, 0.0, 200.0);
    core_kin_eval_state(&cfg, NULL, NULL, CORE_P_ATM, 0.0, &st, NULL);

    double E0 = 0.5 * st.J_eff * st.omega * st.omega;
    double max_e_err = 0.0, w_min = st.omega, w_max = st.omega;
    double dt = 5.0e-5;
    int steps = 0;
    while (st.theta < 10.0 * CORE_TWO_PI && steps < 20000) {
        core_kin_step_rk4(&cfg, &ld, NULL, NULL, dt, &st);
        core_kin_eval_state(&cfg, NULL, NULL, CORE_P_ATM, st.alpha, &st, NULL);
        double Ek = 0.5 * st.J_eff * st.omega * st.omega;
        max_e_err = core_max(max_e_err, fabs(Ek - E0) / E0);
        w_min = core_min(w_min, st.omega);
        w_max = core_max(w_max, st.omega);
        steps++;
    }
    double osc_frac = (w_max - w_min) / 200.0;

    /* Negative control: drop -0.5*(dJ/dth)*w^2 (omega stays constant at 200 while J_eff varies) */
    double neg_err = 0.0;
    for (i = 0; i < 360; ++i) {
        CylinderKin ck;
        core_kin_eval_slider(&cfg, CORE_TWO_PI * (double)i / 360.0, &ck);
        double Jk = cfg.J_rot + cfg.m_recip * ck.ds_dth * ck.ds_dth;
        double Ek_bad = 0.5 * Jk * 200.0 * 200.0;
        neg_err = core_max(neg_err, fabs(Ek_bad - E0) / E0);
    }

    ok_b = (max_e_err <= 1.0e-9) && (osc_frac >= 0.05) && (neg_err > 0.05);
    int ok = ok_a && ok_b;

    printf("  K2 work_e0=%.2e J, work_e15=%.2e J | freespin E_err=%.3e (osc=%.2f%%, neg=%.2f%%) -> %s\n",
           fabs(int_e0), fabs(int_e15), max_e_err, 100.0 * osc_frac, 100.0 * neg_err,
           ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"K2\": {\"abs_int_e0\": %.6e, \"abs_int_e15\": %.6e, \"E0_J\": %.6f, "
                "\"max_rel_energy_err\": %.6e, \"omega_osc_frac\": %.6f, "
                "\"neg_ctrl_err\": %.6f, \"pass\": %s},\n",
                fabs(int_e0), fabs(int_e15), E0, max_e_err, osc_frac, neg_err,
                ok ? "true" : "false");
    }
    return ok;
}

/* Smooth synthetic fired 720-deg pressure trace for K3 */
static double synth_fired_p(double theta_cyc, double p_man, int fired)
{
    double th = fmod(theta_cyc, CORE_FOUR_PI);
    if (th < 0.0) th += CORE_FOUR_PI;
    double p = p_man;
    /* Compression/expansion bump around 0 / 4*pi */
    double d0 = th;
    if (d0 > CORE_TWO_PI) d0 -= CORE_FOUR_PI;
    double mot = 1.0 + 18.0 * exp(-0.5 * (d0 / 0.48) * (d0 / 0.48));
    p = p_man * mot;
    if (fired) {
        double df = d0 - 0.24; /* ~13.8 deg ATDC peak */
        p += 3.6e6 * exp(-0.5 * (df / 0.30) * (df / 0.30));
    }
    return p;
}

/* ---------- K3: 4-Stroke IMEP-Torque-Power & V8 Shared-Pin Vector Sum ---------- */
static int run_k3(FILE *jf)
{
    CrankConfig cfg;
    const double offsets[2] = {0.0, 0.0015};
    double omega = 3000.0 * CORE_TWO_PI / 60.0;
    int ok_a = 1, ok_b = 1;
    double max_tau_err = 0.0, max_pow_err = 0.0;

    for (int c = 0; c < 2; ++c) {
        int N = 1440;
        double dth = CORE_FOUR_PI / (double)N;
        double W_ind = 0.0, tau_sum = 0.0;
        core_kin_init_layout(&cfg, LAYOUT_1CYL, 0.086, 0.086, 0.143,
                             offsets[c], 10.5, 0.35, 0.50, 0.30, 0.05, 0.095, 0);
        for (int i = 0; i < N; ++i) {
            CylinderKin ck;
            double th = (double)i * dth;
            double p = synth_fired_p(th, CORE_P_ATM, 1);
            core_kin_eval_slider(&cfg, th, &ck);
            double dp = p - CORE_P_ATM;
            W_ind   += dp * ck.dV_dth * dth;
            tau_sum += (-dp * cfg.A_p * ck.ds_dth);
        }
        double imep = W_ind / cfg.V_d;
        double mean_tau = tau_sum / (double)N;
        double tau_from_imep = (imep * cfg.V_d) / CORE_FOUR_PI;
        double P_ind = W_ind * (omega / CORE_FOUR_PI);
        double tau_err = fabs(mean_tau - tau_from_imep) / fabs(tau_from_imep);
        double pow_err = fabs(P_ind - mean_tau * omega) / fabs(P_ind);
        max_tau_err = core_max(max_tau_err, tau_err);
        max_pow_err = core_max(max_pow_err, pow_err);
        if (tau_err > 1.0e-10 || pow_err > 1.0e-10) ok_a = 0;
    }

    /* K3b: Shared-pin 90-deg V8 vector sum vs scalar negative control */
    CrankConfig v8;
    CrankState st;
    double p_arr[KIN_MAX_CYL];
    double w_v8 = 6000.0 * CORE_TWO_PI / 60.0;
    double F_vec_peak = 0.0, F_sca_peak = 0.0, max_ang_over = 0.0, max_tq_err = 0.0;

    core_kin_init_layout(&v8, LAYOUT_V8, 0.092, 0.086, 0.152,
                         0.0, 10.5, 0.38, 0.54, 0.30, 0.12, 0.105, 1);
    core_kin_reset_state(&st, 0.0, w_v8);

    for (int i = 0; i < 720; ++i) {
        double th = CORE_FOUR_PI * (double)i / 720.0;
        st.theta = th;
        st.omega = w_v8;
        for (int k = 0; k < 8; ++k) {
            double tc = fmod(th - v8.fire_offset[k], CORE_FOUR_PI);
            if (tc < 0.0) tc += CORE_FOUR_PI;
            p_arr[k] = synth_fired_p(tc, CORE_P_ATM, 1);
        }
        core_kin_eval_state(&v8, NULL, p_arr, CORE_P_ATM, 0.0, &st, NULL);

        double f0 = hypot(st.cyl[0].F_pin_gx, st.cyl[0].F_pin_gy);
        double f1 = hypot(st.cyl[1].F_pin_gx, st.cyl[1].F_pin_gy);
        double fvec = hypot(st.F_pin_sum_x[0], st.F_pin_sum_y[0]);
        double fsca = f0 + f1;
        F_vec_peak = core_max(F_vec_peak, fvec);
        F_sca_peak = core_max(F_sca_peak, fsca);
        if (fvec > 1.0) {
            max_ang_over = core_max(max_ang_over, 100.0 * (fsca - fvec) / fvec);
        }
        /* Pin tangential torque consistency on pin 0 (cyl 0 + cyl 1) */
        double gamma_pin = th + v8.pin_phase[0];
        double t_pin = v8.r * (st.F_pin_sum_x[0] * cos(gamma_pin) -
                               st.F_pin_sum_y[0] * sin(gamma_pin));
        double t_sum = (st.cyl[0].tau_gas + st.cyl[0].tau_inertia) +
                       (st.cyl[1].tau_gas + st.cyl[1].tau_inertia);
        double tq_err = fabs(t_pin - t_sum) / (fabs(t_sum) + 1.0);
        max_tq_err = core_max(max_tq_err, tq_err);
    }

    double peak_over_pct = 100.0 * (F_sca_peak - F_vec_peak) / F_vec_peak;
    ok_b = (peak_over_pct > 2.0) && (max_ang_over > 25.0) && (max_tq_err <= 1.0e-11);
    int ok = ok_a && ok_b;

    printf("  K3 tau_err=%.2e pow_err=%.2e | V8 vec=%.1f N vs sca=%.1f N (+%.2f%% peak, +%.1f%% max ang) tq=%.2e -> %s\n",
           max_tau_err, max_pow_err, F_vec_peak, F_sca_peak, peak_over_pct, max_ang_over, max_tq_err,
           ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"K3\": {\"max_tau_err\": %.6e, \"max_pow_err\": %.6e, "
                "\"v8_vec_peak_N\": %.3f, \"v8_scalar_peak_N\": %.3f, "
                "\"scalar_overstate_pct\": %.4f, \"max_pin_tq_err\": %.6e, \"pass\": %s},\n",
                max_tau_err, max_pow_err, F_vec_peak, F_sca_peak, peak_over_pct, max_tq_err,
                ok ? "true" : "false");
    }
    return ok;
}

/* ---------- K4: Multi-Cylinder Shaking Balance & Torsional Gershgorin Bound ---------- */
static int run_k4(FILE *jf)
{
    int l_idx, i, ok = 1;
    CrankConfig cfg;
    CrankState st;
    double w = 75.0;

    /* Verify all 10 layouts pass phase consistency validation */
    for (l_idx = 0; l_idx <= (int)LAYOUT_V8; ++l_idx) {
        if (core_kin_init_layout(&cfg, (EngineLayout)l_idx, 0.086, 0.072, 0.200,
                                 0.0, 10.5, 0.35, 0.45, 0.30, 0.10, 0.095, 1) != 0) {
            ok = 0;
        }
    }

    /* I6 balance */
    double i6_f1 = 0.0, i6_f2 = 0.0, i6_m1 = 0.0, i6_m2 = 0.0;
    core_kin_init_layout(&cfg, LAYOUT_I6, 0.086, 0.072, 0.200,
                         0.0, 10.5, 0.35, 0.45, 0.30, 0.12, 0.095, 0);
    core_kin_reset_state(&st, 0.0, w);
    for (i = 0; i < 360; ++i) {
        st.theta = CORE_TWO_PI * (double)i / 360.0;
        core_kin_eval_state(&cfg, NULL, NULL, CORE_P_ATM, 0.0, &st, NULL);
        i6_f1 = core_max(i6_f1, hypot(st.F1_x, st.F1_y));
        i6_f2 = core_max(i6_f2, hypot(st.F2_x, st.F2_y));
        i6_m1 = core_max(i6_m1, hypot(st.M1_x, st.M1_y));
        i6_m2 = core_max(i6_m2, hypot(st.M2_x, st.M2_y));
    }

    /* I4 balance */
    double i4_f1 = 0.0, i4_f2_peak = 0.0, i4_exact_peak = 0.0, i4_m1 = 0.0, i4_m2 = 0.0;
    core_kin_init_layout(&cfg, LAYOUT_I4, 0.086, 0.072, 0.200,
                         0.0, 10.5, 0.35, 0.45, 0.30, 0.10, 0.095, 0);
    core_kin_reset_state(&st, 0.0, w);
    double f2_analytic = 4.0 * cfg.m_recip * cfg.r * w * w * (cfg.r / cfg.l);
    for (i = 0; i < 360; ++i) {
        double exact_y = 0.0;
        st.theta = CORE_TWO_PI * (double)i / 360.0;
        core_kin_eval_state(&cfg, NULL, NULL, CORE_P_ATM, 0.0, &st, NULL);
        i4_f1      = core_max(i4_f1, hypot(st.F1_x, st.F1_y));
        i4_f2_peak = core_max(i4_f2_peak, fabs(st.F2_y));
        i4_m1      = core_max(i4_m1, hypot(st.M1_x, st.M1_y));
        i4_m2      = core_max(i4_m2, hypot(st.M2_x, st.M2_y));
        for (int k = 0; k < 4; ++k) {
            exact_y += -cfg.m_recip * st.cyl[k].d2s_dth2 * w * w;
        }
        i4_exact_peak = core_max(i4_exact_peak, fabs(exact_y));
    }
    double i4_f2_rel = fabs(i4_f2_peak - f2_analytic) / f2_analytic;
    double i4_ex_rel = fabs(i4_exact_peak - f2_analytic) / f2_analytic;

    /* V8 balance with and without counterweights */
    double v8_f1 = 0.0, v8_f2 = 0.0, v8_m1_cw = 0.0, v8_m1_nocw = 0.0;
    core_kin_init_layout(&cfg, LAYOUT_V8, 0.086, 0.072, 0.200,
                         0.0, 10.5, 0.35, 0.45, 0.30, 0.14, 0.095, 1);
    core_kin_reset_state(&st, 0.0, w);
    for (i = 0; i < 360; ++i) {
        st.theta = CORE_TWO_PI * (double)i / 360.0;
        core_kin_eval_state(&cfg, NULL, NULL, CORE_P_ATM, 0.0, &st, NULL);
        v8_f1    = core_max(v8_f1, hypot(st.F1_x, st.F1_y));
        v8_f2    = core_max(v8_f2, hypot(st.F2_x, st.F2_y));
        v8_m1_cw = core_max(v8_m1_cw, hypot(st.M1_x, st.M1_y));
    }
    core_kin_init_layout(&cfg, LAYOUT_V8, 0.086, 0.072, 0.200,
                         0.0, 10.5, 0.35, 0.45, 0.30, 0.14, 0.095, 0);
    core_kin_reset_state(&st, 0.0, w);
    for (i = 0; i < 360; ++i) {
        st.theta = CORE_TWO_PI * (double)i / 360.0;
        core_kin_eval_state(&cfg, NULL, NULL, CORE_P_ATM, 0.0, &st, NULL);
        v8_m1_nocw = core_max(v8_m1_nocw, hypot(st.M1_x, st.M1_y));
    }

    /* Phase-2 torsional Gershgorin bound */
    double J_t[5] = {0.008, 0.008, 0.008, 0.008, 0.14};
    double k_t[4] = {3.5e5, 3.5e5, 3.5e5, 4.2e5};
    double w_tors = 0.0, dt_tors = 0.0;
    core_kin_torsional_gershgorin(J_t, k_t, 5, &w_tors, &dt_tors);

    if (i6_f1 > 1.0e-12 || i6_f2 > 1.0e-12 || i6_m1 > 1.0e-12 || i6_m2 > 1.0e-12) ok = 0;
    if (i4_f1 > 1.0e-12 || i4_m1 > 1.0e-12 || i4_m2 > 1.0e-12 ||
        i4_f2_rel > 1.0e-12 || i4_ex_rel > 0.02) ok = 0;
    if (v8_f1 > 1.0e-12 || v8_f2 > 1.0e-12 || v8_m1_cw > 1.0e-12 || v8_m1_nocw < 50.0) ok = 0;
    if (w_tors <= 0.0 || dt_tors <= 0.0) ok = 0;

    printf("  K4 I6_max=%.2e | I4 F2=%.4f (exact=%.4f, +%.2f%%) | V8_cw=%.2e (nocw=%.2f Nm) | tors=%.1f rad/s -> %s\n",
           core_max(core_max(i6_f1, i6_f2), core_max(i6_m1, i6_m2)),
           i4_f2_peak, i4_exact_peak, 100.0 * i4_ex_rel, v8_m1_cw, v8_m1_nocw, w_tors,
           ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"K4\": {\"i6_max_F1\": %.6e, \"i4_F2_analytic\": %.4f, "
                "\"i4_exact_peak\": %.4f, \"v8_M1_cw\": %.6e, \"v8_M1_nocw\": %.4f, "
                "\"tors_omega_max\": %.4f, \"pass\": %s},\n",
                i6_f1, f2_analytic, i4_exact_peak, v8_m1_cw, v8_m1_nocw, w_tors,
                ok ? "true" : "false");
    }
    return ok;
}

/* ---------- K5: Valvetrain C^2 Smoothness, Float RPM & PTV Overlap ---------- */
static int run_k5(FILE *jf)
{
    ValvetrainParams vt;
    CrankConfig cfg;
    double L, dL, d2L, max_ep = 0.0, min_L = 1.0;
    const double eps = 1.0e-15;
    int i;

    vt.theta_ivo    = 365.0 * (CORE_PI / 180.0);
    vt.dur_in       = 215.0 * (CORE_PI / 180.0);
    vt.L_max_in     = 0.010;
    vt.theta_evo    = 140.0 * (CORE_PI / 180.0);
    vt.dur_ex       = 215.0 * (CORE_PI / 180.0);
    vt.L_max_ex     = 0.0095;
    vt.F_preload    = 280.0;
    vt.k_s          = 45000.0;
    vt.m_vt         = 0.110;
    vt.recess_clear = 0.0022;
    vt.cant_angle   = 0.0;
    if (core_valve_kin_init(&vt) != 0) return 0;

    /* Check endpoints just inside open/close */
    double check_pts[4] = {
        vt.theta_ivo + eps, vt.theta_ivo + vt.dur_in - eps,
        vt.theta_evo + eps, vt.theta_evo + vt.dur_ex - eps
    };
    for (i = 0; i < 4; ++i) {
        double open = (i < 2) ? vt.theta_ivo : vt.theta_evo;
        double dur  = (i < 2) ? vt.dur_in    : vt.dur_ex;
        double lmax = (i < 2) ? vt.L_max_in  : vt.L_max_ex;
        core_valve_kin_eval_lift(check_pts[i], open, dur, lmax, &L, &dL, &d2L);
        max_ep = core_max(max_ep, core_max(fabs(L), core_max(fabs(dL), fabs(d2L))));
    }
    for (i = 0; i <= 2880; ++i) {
        double th = CORE_FOUR_PI * (double)i / 2880.0;
        core_valve_kin_eval_lift(th, vt.theta_ivo, vt.dur_in, vt.L_max_in, &L, &dL, &d2L);
        min_L = core_min(min_L, L);
    }

    /* Numerical bisection for valve float RPM on 0.25 deg grid */
    double rpm_lo = 1000.0, rpm_hi = 15000.0;
    for (int it = 0; it < 60; ++it) {
        double rpm_mid = 0.5 * (rpm_lo + rpm_hi);
        double w_mid = rpm_mid * CORE_TWO_PI / 60.0;
        double min_fc = 1.0e9;
        for (i = 0; i <= 860; ++i) {
            double th = vt.theta_ivo + vt.dur_in * (double)i / 860.0;
            core_valve_kin_eval_lift(th, vt.theta_ivo, vt.dur_in, vt.L_max_in, &L, &dL, &d2L);
            min_fc = core_min(min_fc, core_valve_kin_contact_force(&vt, L, d2L, w_mid));
        }
        if (min_fc > 0.0) rpm_lo = rpm_mid;
        else              rpm_hi = rpm_mid;
    }
    double rpm_num = 0.5 * (rpm_lo + rpm_hi);
    double rpm_ana = vt.omega_float_in * 30.0 / CORE_PI;
    double rpm_err = fabs(rpm_num - rpm_ana) / rpm_ana;

    /* Active 50 deg overlap PTV check + zero-recess negative control */
    core_kin_init_layout(&cfg, LAYOUT_1CYL, 0.086, 0.086, 0.143,
                         0.0, 10.5, 0.35, 0.50, 0.30, 0.05, 0.095, 0);
    ValvetrainParams vt_ov = vt;
    vt_ov.theta_ivo = 335.0 * (CORE_PI / 180.0);
    vt_ov.theta_evo = 170.0 * (CORE_PI / 180.0);
    double min_ptv = 1.0, min_ptv_neg = 1.0;
    for (i = 0; i < 2880; ++i) {
        CylinderKin ck;
        double th = CORE_FOUR_PI * (double)i / 2880.0;
        double l_in, l_ex;
        core_kin_eval_slider(&cfg, th, &ck);
        core_valve_kin_eval_lift(th, vt_ov.theta_ivo, vt_ov.dur_in, vt_ov.L_max_in, &l_in, NULL, NULL);
        core_valve_kin_eval_lift(th, vt_ov.theta_evo, vt_ov.dur_ex, vt_ov.L_max_ex, &l_ex, NULL, NULL);
        double c_in = core_valve_kin_ptv_clearance(&vt_ov, cfg.s_tdc, ck.s, l_in);
        double c_ex = core_valve_kin_ptv_clearance(&vt_ov, cfg.s_tdc, ck.s, l_ex);
        min_ptv = core_min(min_ptv, core_min(c_in, c_ex));
        ValvetrainParams vt_zero = vt_ov;
        vt_zero.recess_clear = 0.0;
        double n_in = core_valve_kin_ptv_clearance(&vt_zero, cfg.s_tdc, ck.s, l_in);
        double n_ex = core_valve_kin_ptv_clearance(&vt_zero, cfg.s_tdc, ck.s, l_ex);
        min_ptv_neg = core_min(min_ptv_neg, core_min(n_in, n_ex));
    }

    int ok = (max_ep <= 1.0e-12) && (min_L >= 0.0) && (rpm_err <= 1.0e-3) &&
             (min_ptv > 0.0 && min_ptv < vt_ov.recess_clear) && (min_ptv_neg < 0.0);
    printf("  K5 ep=%.2e | float=%.4f vs %.4f rpm (err=%.2e) | PTV=%.3f mm (neg=%.3f mm) -> %s\n",
           max_ep, rpm_ana, rpm_num, rpm_err, 1000.0 * min_ptv, 1000.0 * min_ptv_neg,
           ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"K5\": {\"max_endpoint_err\": %.6e, \"rpm_float_analytic\": %.6f, "
                "\"rpm_float_numeric\": %.6f, \"rel_rpm_err\": %.6e, "
                "\"min_ptv_m\": %.6f, \"min_ptv_neg_m\": %.6f, \"pass\": %s},\n",
                max_ep, rpm_ana, rpm_num, rpm_err, min_ptv, min_ptv_neg,
                ok ? "true" : "false");
    }
    return ok;
}

/* ---------- K6: Crankshaft Transient, 30/60/144 Hz Determinism & Petroff ---------- */
typedef struct {
    double t_fuel_on;
    double t_fuel_off;
    double p_man_idle;
    double p_man_coast;
    const CrankState *st;
} K6Ctx;

static double k6_pressure_fn(int cyl_idx, double theta_master, double theta_cyc,
                             double t_eval, void *user_ctx)
{
    const K6Ctx *ctx = (const K6Ctx *)user_ctx;
    int fired = (t_eval >= ctx->t_fuel_on && t_eval < ctx->t_fuel_off) ? 1 : 0;
    double p_man = fired ? ctx->p_man_idle : ctx->p_man_coast;
    double p_raw = synth_fired_p(theta_cyc, p_man, fired);
    (void)cyl_idx;
    (void)theta_master;
    if (!fired && ctx->st) {
        /* Physical piston-ring blowby equalizes trapped gas to p_atm near 0 RPM */
        double blowby = tanh(fabs(ctx->st->omega) / 30.0);
        return CORE_P_ATM + blowby * (p_raw - CORE_P_ATM);
    }
    return p_raw;
}

static void run_k6_schedule(const CrankConfig *cfg, int mode,
                            CrankState *st_out, double rpm_chk[4],
                            int *zero_cross_out, int *nan_out)
{
    static const double jitter_pat[5] = {1.0/45.0, 1.0/90.0, 1.0/50.0, 1.0/120.0, 1.0/36.0};
    CrankLoadParams ld;
    K6Ctx ctx = {0.45, 5.00, 0.42e5, 0.32e5, st_out};
    double dt_fixed = 0.0005;
    double T_total = 10.0;
    double t_pushed = 0.0;
    int idx = 0, zcross = 0, nans = 0;
    double prev_w = 0.0;
    int got_chk[4] = {0, 0, 0, 0};
    const double chk_t[4] = {0.5, 3.0, 5.0, 10.0};

    memset(&ld, 0, sizeof(ld));
    ld.p_atm             = CORE_P_ATM;
    ld.p_max_bar         = 22.0;
    ld.fmep_a            = 0.50;
    ld.fmep_b            = 5.0e-3;
    ld.fmep_c            = 0.060;
    ld.fmep_d            = 1.5e-3;
    ld.omega_eps         = 10.0;
    ld.tau_stall         = 120.0;
    ld.omega_starter_max = 45.0;
    ld.tau_acc0          = 3.0;
    ld.c_acc             = 0.05;

    core_kin_reset_state(st_out, 0.0, 0.0);

    while ((st_out->t_wall + st_out->t_comp) < T_total - 1.0e-12) {
        double fdt;
        double t_cur = st_out->t_wall + st_out->t_comp;
        if (mode == 0)      fdt = 1.0 / 30.0;
        else if (mode == 1) fdt = 1.0 / 60.0;
        else if (mode == 2) fdt = 1.0 / 144.0;
        else                fdt = jitter_pat[idx % 5];

        if (t_cur + fdt > T_total) {
            fdt = T_total - t_cur;
        }
        t_pushed = t_cur + fdt;
        (void)t_pushed;
        idx++;

        /* Schedule controls based on current simulation time */
        ld.starter_engaged = (st_out->t_sim < 0.85) ? 1 : 0;
        if (st_out->t_sim >= 3.0 && st_out->t_sim < 5.0) {
            ld.tau_brake = 14.0;
            ld.c_visc    = 0.0008;
        } else {
            ld.tau_brake = 0.0;
            ld.c_visc    = 0.0;
        }

        /* Step via Neumaier host accumulator — step-by-step schedule accuracy */
        double t_next = st_out->t_wall + fdt;
        st_out->t_comp += (fabs(st_out->t_wall) >= fabs(fdt))
            ? (st_out->t_wall - t_next) + fdt
            : (fdt - t_next) + st_out->t_wall;
        st_out->t_wall = t_next;
        double t_target = st_out->t_wall + st_out->t_comp;

        while (st_out->t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
            ld.starter_engaged = (st_out->t_sim < 0.85) ? 1 : 0;
            if (st_out->t_sim >= 3.0 && st_out->t_sim < 5.0) {
                ld.tau_brake = 14.0;
                ld.c_visc    = 0.0008;
            } else {
                ld.tau_brake = 0.0;
                ld.c_visc    = 0.0;
            }
            prev_w = st_out->omega;
            core_kin_step_rk4(cfg, &ld, k6_pressure_fn, &ctx, dt_fixed, st_out);
            st_out->n_steps++;
            st_out->t_sim = (double)st_out->n_steps * dt_fixed;

            if (!isfinite(st_out->theta) || !isfinite(st_out->omega)) nans++;
            if (st_out->t_sim >= 5.5 && prev_w > 0.0 && st_out->omega < 0.0) zcross++;

            for (int c = 0; c < 4; ++c) {
                if (!got_chk[c] && st_out->t_sim >= chk_t[c] - 1.0e-9) {
                    rpm_chk[c] = st_out->omega * 30.0 / CORE_PI;
                    got_chk[c] = 1;
                }
            }
        }
    }
    *zero_cross_out = zcross;
    *nan_out = nans;
}

static int run_k6(FILE *jf)
{
    CrankConfig cfg;
    CrankState st[4];
    PoseFrame pose[4];
    double rpm_chk[4][4];
    int zc[4], nans[4];
    double max_dth = 0.0, max_dw = 0.0;

    core_kin_init_layout(&cfg, LAYOUT_I4, 0.086, 0.086, 0.143,
                         0.001, 10.5, 0.35, 0.50, 0.30, 0.16, 0.095, 0);

    for (int m = 0; m < 4; ++m) {
        run_k6_schedule(&cfg, m, &st[m], rpm_chk[m], &zc[m], &nans[m]);
    }
    for (int m = 1; m < 4; ++m) {
        max_dth = core_max(max_dth, fabs(st[m].theta - st[0].theta));
        max_dw  = core_max(max_dw,  fabs(st[m].omega - st[0].omega));
    }

    /* Petroff identity check */
    double T_pet = 0.0, P_pet = 0.0;
    double mu = 0.012, w_p = 200.0, D_p = 0.052, L_p = 0.024, c_p = 30.0e-6;
    core_kin_petroff_bearing(mu, w_p, D_p, L_p, c_p, &T_pet, &P_pet);
    double N_rps = w_p / CORE_TWO_PI;
    double P_alt = CORE_PI * CORE_PI * CORE_PI * mu * N_rps * N_rps * D_p * D_p * D_p * L_p / c_p;
    double pet_err = fabs(P_pet - P_alt) / P_alt;

    /* PoseFrame export */
    core_kin_eval_state(&cfg, NULL, NULL, CORE_P_ATM, 0.0, &st[0], pose);
    int pose_doubles = (int)((size_t)sizeof(pose) / (size_t)sizeof(double));

    int ok = (st[0].n_steps == 20000) &&
             (max_dth == 0.0) && (max_dw == 0.0) &&
             (zc[0] == 0) && (nans[0] == 0) &&
             (rpm_chk[0][0] > 150.0) && (rpm_chk[0][1] > 900.0) &&
             (rpm_chk[0][1] - rpm_chk[0][2] > 100.0) && (rpm_chk[0][2] > 100.0) &&
             (rpm_chk[0][3] < 1.0) &&
             (pet_err <= 1.0e-14) && (pose_doubles == 32);

    printf("  K6 steps=%lld RPM(0.5/3/5/10s)=(%.1f/%.1f/%.1f/%.2e) diff=(%.1e,%.1e) pet=%.2e -> %s\n",
           st[0].n_steps, rpm_chk[0][0], rpm_chk[0][1], rpm_chk[0][2], rpm_chk[0][3],
           max_dth, max_dw, pet_err, ok ? "PASS" : "FAIL");
    if (jf) {
        fprintf(jf,
                "  \"K6\": {\"steps\": %lld, \"rpm_0p5\": %.3f, \"rpm_3p0\": %.3f, "
                "\"rpm_5p0\": %.3f, \"rpm_10p0\": %.6e, \"max_theta_diff\": %.6e, "
                "\"max_omega_diff\": %.6e, \"petroff_T_Nm\": %.6f, \"petroff_rel_err\": %.6e, "
                "\"pose_doubles\": %d, \"pass\": %s}\n",
                st[0].n_steps, rpm_chk[0][0], rpm_chk[0][1], rpm_chk[0][2], rpm_chk[0][3],
                max_dth, max_dw, T_pet, pet_err, pose_doubles, ok ? "true" : "false");
    }
    return ok;
}

int main(int argc, char **argv)
{
    const char *json_path = NULL;
    FILE *jf = NULL;
    int p1, p2, p3, p4, p5, p6, all_ok;

    for (int i = 1; i < argc - 1; ++i) {
        if (strcmp(argv[i], "--json") == 0) {
            json_path = argv[i + 1];
        }
    }
    if (json_path) {
        jf = fopen(json_path, "w");
        if (jf) fprintf(jf, "{\n");
    }

    printf("=== C99 K-Series Verification (Workstream C) ===\n");
    p1 = run_k1(jf);
    p2 = run_k2(jf);
    p3 = run_k3(jf);
    p4 = run_k4(jf);
    p5 = run_k5(jf);
    p6 = run_k6(jf);
    all_ok = p1 && p2 && p3 && p4 && p5 && p6;

    if (jf) {
        fprintf(jf, "}\n");
        fclose(jf);
    }

    printf("K-Series Summary: %d/6 PASS | OVERALL: %s\n",
           p1 + p2 + p3 + p4 + p5 + p6, all_ok ? "PASS" : "FAIL");
    return all_ok ? 0 : 1;
}
