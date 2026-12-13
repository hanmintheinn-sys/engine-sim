#include <stdio.h>
#include <math.h>
#include "../src/core_flywheel_starter.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Flywheel & Starter Motor Verification ===\n");

    /* FS-1: Editable Flywheel Mass, Inertia & Ring Gear Ratio */
    {
        FlywheelCfg fw_std, fw_light;
        core_flywheel_init_default(&fw_std);
        core_flywheel_init_default(&fw_light);
        fw_light.mass_override_kg = 4.5;
        fw_light.ring_gear_teeth  = 110;
        int rc = core_flywheel_validate(&fw_light);

        int ok = (rc == 0) &&
                 (fw_std.mass_kg > 6.0 && fw_std.mass_kg < 12.0) &&
                 (fw_std.J_flywheel_kgm2 > fw_light.J_flywheel_kgm2) &&
                 (fabs(fw_light.mass_kg - 4.5) < 1e-12);
        pass_all &= ok;
        printf("  FS-1 (Flywheel Mass/J) : Std(m=%.2fkg J=%.4f) Light(m=%.2fkg J=%.4f) -> %s\n",
               fw_std.mass_kg, fw_std.J_flywheel_kgm2,
               fw_light.mass_kg, fw_light.J_flywheel_kgm2, ok ? "PASS" : "FAIL");
    }

    /* FS-2: Starter Stall & Cranking Torque + Battery Voltage Sag */
    {
        FlywheelCfg fw;
        StarterMotorCfg st;
        StarterMotorOut o_stall, o_crank;
        core_flywheel_init_default(&fw);
        core_starter_init_default(&st);

        double w_220 = 220.0 * 2.0 * PI / 60.0;
        core_starter_eval(&fw, &st, 1, 12.6, 0.0,   &o_stall);
        core_starter_eval(&fw, &st, 1, 12.6, w_220, &o_crank);

        int ok = (o_stall.engaged == 1) &&
                 (o_stall.I_motor_A > 250.0) &&
                 (o_stall.v_term_V < 10.0) &&
                 (o_stall.tau_crank_Nm > 100.0) &&
                 (o_crank.tau_crank_Nm > 15.0) &&
                 (o_crank.I_motor_A < o_stall.I_motor_A);
        pass_all &= ok;
        printf("  FS-2 (Crank/Sag)       : Stall(I=%.0fA V=%.2fV T=%.1fNm) @220RPM(I=%.0fA T=%.1fNm) -> %s\n",
               o_stall.I_motor_A, o_stall.v_term_V, o_stall.tau_crank_Nm,
               o_crank.I_motor_A, o_crank.tau_crank_Nm, ok ? "PASS" : "FAIL");
    }

    /* FS-3: Bendix Overrunning Clutch at 1500 RPM (Engine Fired) */
    {
        FlywheelCfg fw;
        StarterMotorCfg st;
        StarterMotorOut o_run;
        core_flywheel_init_default(&fw);
        core_starter_init_default(&st);

        double w_1500 = 1500.0 * 2.0 * PI / 60.0;
        core_starter_eval(&fw, &st, 1, 12.6, w_1500, &o_run);

        int ok = (o_run.engaged == 1) && (o_run.overrunning == 1) &&
                 (fabs(o_run.tau_crank_Nm) < 1e-12);
        pass_all &= ok;
        printf("  FS-3 (Bendix Overrun)  : @1500RPM overrun=%d T=%.2fNm I=%.1fA -> %s\n",
               o_run.overrunning, o_run.tau_crank_Nm, o_run.I_motor_A, ok ? "PASS" : "FAIL");
    }

    printf("Flywheel/Starter Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}
