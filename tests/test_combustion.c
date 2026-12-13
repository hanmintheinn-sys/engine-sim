#include <stdio.h>
#include <math.h>
#include "../src/core_combustion.h"

static const double T_PI = 3.14159265358979323846;

/* Exact slider-crank volume helper for standalone verification */
static void slider_crank(double theta_deg, double omega, double bore, double stroke,
                         double l_rod, double V_clear, double *V_out, double *dV_out) {
    double th = theta_deg * (T_PI / 180.0);
    double r  = 0.5 * stroke;
    double lam = r / l_rod;
    double s  = sin(th), c = cos(th);
    double sq = sqrt(1.0 - lam * lam * s * s);
    /* x = distance from TDC (0 at 0/360 deg, stroke at 180/540 deg) */
    double x  = r * (1.0 - c) + l_rod * (1.0 - sq);
    double dx_dth = r * s + (r * lam * s * c) / sq;
    double A  = 0.25 * T_PI * bore * bore;
    *V_out  = V_clear + A * x;
    *dV_out = A * dx_dth * omega;
}

static double valve_area(double theta_deg, double open_deg, double close_deg, double A_max) {
    if (theta_deg <= open_deg || theta_deg >= close_deg) return 0.0;
    double u = (theta_deg - open_deg) / (close_deg - open_deg);
    double s = sin(T_PI * u);
    return A_max * s * s;
}

int main(void) {
    int pass_all = 1;
    printf("=== In-Cylinder Combustion & Gas Exchange (SI + Socket Links) Verification ===\n");

    /* CB-1: SI Gasoline 4-Stroke Cycle (Wiebe, Woschni, Gas Exchange, Lambda, No Knock) */
    {
        CombustionState cb;
        core_comb_init(&cb, COMB_MODE_SI_GASOLINE, 0.086, 0.086, 10.5);

        double rpm = 2500.0;
        double omega = rpm * 2.0 * T_PI / 60.0;
        double dt = 5.0e-5;
        double deg_per_step = (omega * dt) * (180.0 / T_PI);
        double theta = 0.0;

        double p_max = 0.0, q_wall_sum = 0.0;
        int steps_c2 = 0, sparked = 0;

        for (int i = 0; i < 2000; i++) {
            double V, dV;
            slider_crank(theta, omega, 0.086, 0.086, 0.145, cb.cfg.V_clear_m3, &V, &dV);

            CombSocketIn in = {0};
            in.theta_720_deg    = theta;
            in.omega_crank_rads = omega;
            in.V_cyl_m3         = V;
            in.dV_dt_m3s        = dV;
            in.A_int_eff_m2     = valve_area(theta, 0.0, 190.0, 5.5e-4);
            in.A_exh_eff_m2     = valve_area(theta, 520.0, 720.0, 4.5e-4);
            in.p_int_pa         = 101325.0;
            in.T_int_K          = 300.0;
            in.p_exh_pa         = 105000.0;
            in.T_exh_port_K     = 850.0;
            in.T_wall_K         = 420.0;

            /* Inject ~37 mg gasoline over 30..120 deg (6 ms @ 2500 RPM) */
            if (theta >= 30.0 && theta < 120.0) in.mdot_fuel_in_kgs = 0.0048;
            if (theta < 180.0) sparked = 0;
            if (!sparked && theta >= 342.0) { in.spark_fired = 1; sparked = 1; }

            core_comb_step(&cb, &in, dt);
            if (i >= 960) {
                if (cb.out.p_cyl_pa > p_max) p_max = cb.out.p_cyl_pa;
                q_wall_sum += cb.out.Q_wall_W;
                steps_c2++;
            }
            theta = fmod(theta + deg_per_step, 720.0);
        }
        double q_wall_avg = q_wall_sum / (double)(steps_c2 > 0 ? steps_c2 : 1);
        int ok = (p_max >= 4.0e6 && p_max <= 9.0e6) &&
                 (cb.out.imep_pa > 6.5e5) &&
                 (q_wall_avg > 1500.0) &&
                 (cb.out.x_res_trapped > 0.01 && cb.out.x_res_trapped < 0.25) &&
                 (cb.out.lambda_actual > 0.85 && cb.out.lambda_actual < 1.15) &&
                 (cb.out.knock_flag == 0);
        pass_all &= ok;
        printf("  CB-1 (SI 4-Stroke): Pmax=%.1fbar IMEP=%.2fbar Qw=%.0fW lam=%.2f xres=%.2f knock=%d -> %s\n",
               p_max * 1e-5, cb.out.imep_pa * 1e-5, q_wall_avg,
               cb.out.lambda_actual, cb.out.x_res_trapped, cb.out.knock_flag,
               ok ? "PASS" : "FAIL");
    }

    /* CB-2: Livengood-Wu Knock Onset (78 RON Boosted) & Burnt Exhaust Valve Leak */
    {
        CombustionState cb_k, cb_ok, cb_lk;
        core_comb_init(&cb_k,  COMB_MODE_SI_GASOLINE, 0.086, 0.086, 10.5);
        core_comb_init(&cb_ok, COMB_MODE_SI_GASOLINE, 0.086, 0.086, 10.5);
        core_comb_init(&cb_lk, COMB_MODE_SI_GASOLINE, 0.086, 0.086, 10.5);
        cb_k.cfg.fuel_ron            = 78.0;
        cb_lk.cfg.fault_valve_leak_m2 = 2.0e-5; /* 20 mm^2 burnt valve */

        /* Part A: Knocking cycle (boosted 1.5 bar, 345 K, over-advanced 32 BTDC) */
        double omega = 2200.0 * 2.0 * T_PI / 60.0;
        double dt = 5.0e-5;
        double dth = (omega * dt) * (180.0 / T_PI);
        double theta = 0.0;
        int sparked = 0, knock_seen = 0;
        double f_knock_pk = 0.0;

        for (int i = 0; i < 2200; i++) {
            double V, dV;
            slider_crank(theta, omega, 0.086, 0.086, 0.145, cb_k.cfg.V_clear_m3, &V, &dV);
            CombSocketIn in = {
                .theta_720_deg = theta, .omega_crank_rads = omega,
                .V_cyl_m3 = V, .dV_dt_m3s = dV,
                .A_int_eff_m2 = valve_area(theta, 0.0, 190.0, 5.5e-4),
                .A_exh_eff_m2 = valve_area(theta, 520.0, 720.0, 4.5e-4),
                .p_int_pa = 1.5e5, .T_int_K = 345.0,
                .p_exh_pa = 1.3e5, .T_exh_port_K = 900.0, .T_wall_K = 450.0
            };
            if (theta >= 30.0 && theta < 120.0) in.mdot_fuel_in_kgs = 0.0075;
            if (theta < 180.0) sparked = 0;
            if (!sparked && theta >= 328.0) { in.spark_fired = 1; sparked = 1; }
            core_comb_step(&cb_k, &in, dt);
            if (cb_k.out.knock_flag) knock_seen = 1;
            if (cb_k.out.F_knock_impact_N > f_knock_pk) f_knock_pk = cb_k.out.F_knock_impact_N;
            theta = fmod(theta + dth, 720.0);
        }

        /* Part B: Cranking compression test @ 250 RPM (Healthy vs Burnt Valve) */
        double w_crk = 250.0 * 2.0 * T_PI / 60.0;
        double dt_c  = 5.0e-4;
        double dth_c = (w_crk * dt_c) * (180.0 / T_PI);
        double th_c  = 0.0, p_comp_ok = 0.0, p_comp_lk = 0.0;

        for (int i = 0; i < 1000; i++) {
            double V, dV;
            slider_crank(th_c, w_crk, 0.086, 0.086, 0.145, cb_ok.cfg.V_clear_m3, &V, &dV);
            CombSocketIn in = {
                .theta_720_deg = th_c, .omega_crank_rads = w_crk,
                .V_cyl_m3 = V, .dV_dt_m3s = dV,
                .A_int_eff_m2 = valve_area(th_c, 0.0, 190.0, 5.5e-4),
                .A_exh_eff_m2 = valve_area(th_c, 520.0, 720.0, 4.5e-4),
                .p_int_pa = 101325.0, .T_int_K = 298.15,
                .p_exh_pa = 101325.0, .T_exh_port_K = 298.15, .T_wall_K = 300.0
            };
            core_comb_step(&cb_ok, &in, dt_c);
            core_comb_step(&cb_lk, &in, dt_c);
            if (cb_ok.out.p_cyl_pa > p_comp_ok) p_comp_ok = cb_ok.out.p_cyl_pa;
            if (cb_lk.out.p_cyl_pa > p_comp_lk) p_comp_lk = cb_lk.out.p_cyl_pa;
            th_c = fmod(th_c + dth_c, 720.0);
        }

        int ok = (knock_seen == 1) && (f_knock_pk > 1200.0) &&
                 (p_comp_ok > 1.2e6) && (p_comp_lk < 0.65 * p_comp_ok);
        pass_all &= ok;
        printf("  CB-2 (Knock/Leak) : Knock=%d(F=%.0fN) Comp(OK=%.1fbar BurntValve=%.1fbar) -> %s\n",
               knock_seen, f_knock_pk, p_comp_ok * 1e-5, p_comp_lk * 1e-5,
               ok ? "PASS" : "FAIL");
    }

    /* CB-3: CI Diesel Auto-Ignition Delay + Double-Wiebe + Lean Lambda (No Spark) */
    {
        CombustionState cb;
        core_comb_init(&cb, COMB_MODE_CI_DIESEL, 0.086, 0.086, 17.5);

        double rpm = 2000.0;
        double omega = rpm * 2.0 * T_PI / 60.0;
        double dt = 5.0e-5;
        double dth = (omega * dt) * (180.0 / T_PI);
        double theta = 0.0;

        double p_max = 0.0, id_deg = 0.0;
        int ignited = 0;

        for (int i = 0; i < 2500; i++) {
            double V, dV;
            slider_crank(theta, omega, 0.086, 0.086, 0.145, cb.cfg.V_clear_m3, &V, &dV);
            CombSocketIn in = {
                .theta_720_deg = theta, .omega_crank_rads = omega,
                .V_cyl_m3 = V, .dV_dt_m3s = dV,
                .A_int_eff_m2 = valve_area(theta, 0.0, 190.0, 5.5e-4),
                .A_exh_eff_m2 = valve_area(theta, 520.0, 720.0, 4.5e-4),
                .p_int_pa = 1.6e5, .T_int_K = 320.0,
                .p_exh_pa = 1.4e5, .T_exh_port_K = 750.0, .T_wall_K = 430.0,
                .spark_fired = 0 /* No spark in CI Diesel */
            };
            /* Direct injection ~30 mg diesel over 350..366 deg (1.33 ms) */
            if (theta >= 350.0 && theta < 366.0) in.mdot_fuel_in_kgs = 0.0225;

            core_comb_step(&cb, &in, dt);
            if (i >= 1200) {
                if (cb.out.p_cyl_pa > p_max) p_max = cb.out.p_cyl_pa;
                if (cb.out.auto_ignited) {
                    ignited = 1;
                    id_deg  = cb.out.ci_ign_delay_deg;
                }
            }
            theta = fmod(theta + dth, 720.0);
        }
        int ok = (ignited == 1) && (id_deg > 1.0 && id_deg < 20.0) &&
                 (p_max > 8.5e6) && (cb.out.imep_pa > 7.5e5) &&
                 (cb.out.lambda_actual > 1.3);
        pass_all &= ok;
        printf("  CB-3 (CI Diesel)  : AutoIgn=%d(delay=%.1fdeg) Pmax=%.1fbar IMEP=%.2fbar lam=%.2f -> %s\n",
               ignited, id_deg, p_max * 1e-5, cb.out.imep_pa * 1e-5, cb.out.lambda_actual,
               ok ? "PASS" : "FAIL");
    }

    printf("Combustion Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}
