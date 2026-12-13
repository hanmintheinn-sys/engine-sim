#include <stdio.h>
#include <math.h>
#include "../src/core_timing_drive.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Timing Drive (Belt/Chain/Gear) Verification ===\n");

    /* TD-1: 2:1 Crank-to-Cam Ratio & Steady Tracking at 3000 RPM */
    {
        TimingDriveState sb, sc, sg;
        core_td_init_default(&sb, TD_BELT);
        core_td_init_default(&sc, TD_CHAIN);
        core_td_init_default(&sg, TD_GEAR);

        double w_crank = 3000.0 * 2.0 * PI / 60.0;
        core_td_reset(&sb, 0.0, w_crank);
        double dt = 1e-4;
        for (int i = 0; i < 2000; i++) {
            double th = w_crank * ((double)i * dt);
            core_td_step(&sb, th, w_crank, 8.0, dt);
        }
        double ratio_err = fabs((sb.omega_cam_rads / w_crank) - 0.5);
        int ok = (fabs(sb.cfg.ratio - 2.0) < 1e-12) &&
                 (fabs(sc.cfg.ratio - 2.0) < 1e-12) &&
                 (fabs(sg.cfg.ratio - 2.0) < 1e-12) &&
                 (ratio_err < 1e-3) && (sb.slip_flag == 0);
        pass_all &= ok;
        printf("  TD-1 (2:1 Tracking) : ratio=%.2f w_cam/w_crk=%.4f err=%.2fdeg -> %s\n",
               sb.cfg.ratio, sb.omega_cam_rads / w_crank, sb.phase_error_crank_deg,
               ok ? "PASS" : "FAIL");
    }

    /* TD-2: Jumped-Tooth Fault (2 teeth on 48T cam = 30.0 crank deg retard) */
    {
        TimingDriveState st;
        core_td_init_default(&st, TD_BELT);
        st.cfg.fault_jumped_teeth = 2;
        double w_crank = 2000.0 * 2.0 * PI / 60.0;
        core_td_reset(&st, 0.0, w_crank);
        double dt = 1e-4;
        for (int i = 0; i < 1000; i++) {
            double th = w_crank * ((double)i * dt);
            core_td_step(&st, th, w_crank, 5.0, dt);
        }
        int ok = fabs(st.phase_error_crank_deg - (-30.0)) < 0.5;
        pass_all &= ok;
        printf("  TD-2 (Jumped 2T)    : phase_err=%.2f crank deg (expected -30.0) -> %s\n",
               st.phase_error_crank_deg, ok ? "PASS" : "FAIL");
    }

    /* TD-3: Tensioner Collapse (Dynamic Slip/Jump) & Snapped Belt */
    {
        TimingDriveState s_fail, s_snap;
        core_td_init_default(&s_fail, TD_BELT);
        core_td_init_default(&s_snap, TD_BELT);
        s_fail.cfg.fault_tensioner_fail = 1;
        s_snap.cfg.fault_snapped        = 1;

        double w_crank = 3000.0 * 2.0 * PI / 60.0;
        core_td_reset(&s_fail, 0.0, w_crank);
        core_td_reset(&s_snap, 0.0, w_crank);

        double dt = 1e-4;
        int saw_slip = 0;
        for (int i = 0; i < 1000; i++) {
            double th = w_crank * ((double)i * dt);
            core_td_step(&s_fail, th, w_crank, 25.0, dt);
            core_td_step(&s_snap, th, w_crank, 10.0, dt);
            if (s_fail.slip_flag) saw_slip = 1;
        }
        int ok = saw_slip && (s_fail.jumped_teeth_accum > 0) &&
                 (fabs(s_snap.tau_drive_Nm) < 1e-12) && (s_snap.omega_cam_rads < 0.5 * (w_crank * 0.5));
        pass_all &= ok;
        printf("  TD-3 (Slip & Snap)  : slip=%d jumped=%dT snap_w_cam=%.1frad/s -> %s\n",
               saw_slip, s_fail.jumped_teeth_accum, s_snap.omega_cam_rads,
               ok ? "PASS" : "FAIL");
    }

    printf("Timing Drive Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}
