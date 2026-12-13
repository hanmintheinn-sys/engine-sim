#include <stdio.h>
#include <math.h>
#include "../src/core_pulley_damper.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Main Pulley, Harmonic Damper & Vibration Verification ===\n");

    /* PD-1: Editable Pulley Geometry, Inertia & Tuned Absorber Frequency */
    {
        PulleyDamperState s_std, s_heavy;
        core_pulley_init_default(&s_std);
        core_pulley_init_default(&s_heavy);
        s_heavy.cfg.ring_od_m = 0.190;
        int rc = core_pulley_validate(&s_heavy.cfg);

        int ok = (rc == 0) &&
                 (s_std.cfg.f_damper_hz > 150.0 && s_std.cfg.f_damper_hz < 500.0) &&
                 (s_heavy.cfg.J_ring_kgm2 > s_std.cfg.J_ring_kgm2) &&
                 (s_heavy.cfg.f_damper_hz < s_std.cfg.f_damper_hz);
        pass_all &= ok;
        printf("  PD-1 (Pulley/Tuned)  : Std(J_ring=%.5f fn=%.1fHz) Heavy(J_ring=%.5f fn=%.1fHz) -> %s\n",
               s_std.cfg.J_ring_kgm2, s_std.cfg.f_damper_hz,
               s_heavy.cfg.J_ring_kgm2, s_heavy.cfg.f_damper_hz, ok ? "PASS" : "FAIL");
    }

    /* PD-2: Torsional Resonance Suppression (Healthy TVD vs Delaminated TVD) */
    {
        PulleyDamperState s_ok, s_fail;
        core_pulley_init_default(&s_ok);
        core_pulley_init_default(&s_fail);
        s_fail.cfg.fault_delaminated = 1;

        /* Excite at crank snout resonant frequency */
        double J_snout = s_ok.cfg.J_hub_kgm2 + 0.008;
        double w_res = sqrt(s_ok.cfg.k_crank_snout_Nm_rad / J_snout);
        double dt = 5e-5;
        double pk_ok = 0.0, pk_fail = 0.0, p_el_max = 0.0;

        for (int i = 0; i < 6000; i++) {
            double t = i * dt;
            double tau_exc = 35.0 * sin(w_res * t);
            core_pulley_step(&s_ok,   tau_exc, 5.0, 0.0, dt);
            core_pulley_step(&s_fail, tau_exc, 5.0, 0.0, dt);
            if (i >= 3000) {
                double a_ok   = fabs(s_ok.theta_snout_rad)   * 180.0 / PI;
                double a_fail = fabs(s_fail.theta_snout_rad) * 180.0 / PI;
                if (a_ok   > pk_ok)   pk_ok   = a_ok;
                if (a_fail > pk_fail) pk_fail = a_fail;
                if (s_ok.P_elastomer_W > p_el_max) p_el_max = s_ok.P_elastomer_W;
            }
        }
        int ok = (pk_ok < 0.50 * pk_fail) && (p_el_max > 5.0);
        pass_all &= ok;
        printf("  PD-2 (TVD Damping)   : Twist(OK=%.2fdeg vs Delam=%.2fdeg) P_el=%.1fW -> %s\n",
               pk_ok, pk_fail, p_el_max, ok ? "PASS" : "FAIL");
    }

    /* PD-3: Engine Block Mount Vibration (Healthy vs Torn Mount) */
    {
        PulleyDamperState s_ok, s_torn;
        core_pulley_init_default(&s_ok);
        core_pulley_init_default(&s_torn);
        s_torn.cfg.fault_mount_torn = 1;

        double dt = 5e-4;
        double w_vib = 2.0 * PI * 6.3; /* 10 Hz low-RPM shaking */
        double ymax_ok = 0.0, ymax_torn = 0.0;

        for (int i = 0; i < 2000; i++) {
            double F_shake = 1200.0 * sin(w_vib * (i * dt));
            core_pulley_step(&s_ok,   0.0, 0.0, F_shake, dt);
            core_pulley_step(&s_torn, 0.0, 0.0, F_shake, dt);
            if (i >= 1000) {
                if (fabs(s_ok.y_mount_m)   > ymax_ok)   ymax_ok   = fabs(s_ok.y_mount_m);
                if (fabs(s_torn.y_mount_m) > ymax_torn) ymax_torn = fabs(s_torn.y_mount_m);
            }
        }
        int ok = (ymax_torn > 2.5 * ymax_ok) && (ymax_ok > 0.0);
        pass_all &= ok;
        printf("  PD-3 (Mount Vib)     : Disp(OK=%.2fmm vs Torn=%.2fmm) -> %s\n",
               ymax_ok * 1e3, ymax_torn * 1e3, ok ? "PASS" : "FAIL");
    }

    printf("Pulley/Damper Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}
