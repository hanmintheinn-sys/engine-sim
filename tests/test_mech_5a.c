#include <stdio.h>
#include <math.h>
#include "../src/core_kin.h"
#include "../src/core_valve_kin.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Phase 5A Editable Crankshaft & Valvetrain Verification ===\n");

    /* M5A-1: Editable Crankshaft (angles, journals, length, mass -> exact J_crank) */
    {
        CrankConfig cfg;
        CrankEditableCfg ec;
        core_kin_init_layout(&cfg, LAYOUT_I4, 0.086, 0.086, 0.143, 0.0, 10.5, 0.38, 0.55, 0.30, 0.015, 0.096, 1);
        core_kin_crank_cfg_default(&ec, &cfg);

        /* Edit into custom cross-plane I4 with heavier counterweights & larger journals */
        ec.pin_angle_deg[0] = 0.0;
        ec.pin_angle_deg[1] = 90.0;
        ec.pin_angle_deg[2] = 270.0;
        ec.pin_angle_deg[3] = 180.0;
        ec.d_main = 0.062;
        ec.d_rod  = 0.052;
        ec.m_cw_each = 1.25;
        ec.bore_pitch = 0.100;

        double J_before = cfg.J_crank;
        int rc = core_kin_apply_crank_cfg(&cfg, &ec);
        double ang1_deg = cfg.pin_phase[1] * 180.0 / PI;
        double pitch_ok = fabs((cfg.z_pos[1] - cfg.z_pos[0]) - 0.100) < 1e-12;
        int ok = (rc == 0) && (fabs(ang1_deg - 90.0) < 1e-12) && pitch_ok && (cfg.J_crank > 0.0) && (cfg.J_crank != J_before);
        pass_all &= ok;
        printf("  M5A-1 (Editable Crank) : rc=%d ang1=%.1fdeg pitch=%.3fm J_crank=%.5fkg*m^2 -> %s\n",
               rc, ang1_deg, cfg.z_pos[1] - cfg.z_pos[0], cfg.J_crank, ok ? "PASS" : "FAIL");
    }

    /* M5A-2: OHV (In-block) vs SOHC vs DOHC — Rocker Ratio & Valve-Float Hierarchy */
    {
        ValvetrainEditableCfg ec_ohv, ec_sohc, ec_dohc;
        ValvetrainParams vt_ohv, vt_sohc, vt_dohc;

        core_valve_kin_cfg_default(&ec_ohv,  VT_OHV_INBLOCK);
        core_valve_kin_cfg_default(&ec_sohc, VT_SOHC);
        core_valve_kin_cfg_default(&ec_dohc, VT_DOHC);

        int r1 = core_valve_kin_apply_cfg(&vt_ohv,  &ec_ohv);
        int r2 = core_valve_kin_apply_cfg(&vt_sohc, &ec_sohc);
        int r3 = core_valve_kin_apply_cfg(&vt_dohc, &ec_dohc);

        double rpm_ohv  = vt_ohv.omega_float_in  * 60.0 / (2.0 * PI);
        double rpm_sohc = vt_sohc.omega_float_in * 60.0 / (2.0 * PI);
        double rpm_dohc = vt_dohc.omega_float_in * 60.0 / (2.0 * PI);

        double lift_ohv_exp = ec_ohv.in_lobe.lobe_lift_m * ec_ohv.in_rocker.ratio;
        int lift_ok = fabs(vt_ohv.L_max_in - lift_ohv_exp) < 1e-12;
        int hier_ok = (rpm_dohc > rpm_sohc) && (rpm_sohc > rpm_ohv);
        int ok = (r1 == 0 && r2 == 0 && r3 == 0) && lift_ok && hier_ok;
        pass_all &= ok;
        printf("  M5A-2 (OHV/SOHC/DOHC)  : LiftOHV=%.2fmm FloatRPM=(OHV:%.0f < SOHC:%.0f < DOHC:%.0f) -> %s\n",
               vt_ohv.L_max_in * 1e3, rpm_ohv, rpm_sohc, rpm_dohc, ok ? "PASS" : "FAIL");
    }

    /* M5A-3: Cam Lobe Profile (Base Circle -> Nose) & VVT Phaser Shift */
    {
        ValvetrainEditableCfg ec;
        core_valve_kin_cfg_default(&ec, VT_DOHC);
        double dR = 0.0, d2R = 0.0;

        /* Base circle check (theta = 0 deg, well outside [350, 590]) */
        double r_base = core_valve_kin_lobe_radius(&ec.in_lobe, 0.0, &dR, &d2R);

        /* Nose check at midpoint: 350 + 240/2 = 470 deg */
        double r_nose = core_valve_kin_lobe_radius(&ec.in_lobe, 470.0 * PI / 180.0, &dR, &d2R);

        /* Advance VVT by +20 deg -> nose shifts to 450 deg */
        ec.in_lobe.vvt_phase_deg = 20.0;
        double r_vvt = core_valve_kin_lobe_radius(&ec.in_lobe, 450.0 * PI / 180.0, &dR, &d2R);

        int ok = (fabs(r_base - 0.016) < 1e-12) &&
                 (fabs(r_nose - (0.016 + 0.0102)) < 1e-12) &&
                 (fabs(r_vvt  - (0.016 + 0.0102)) < 1e-12);
        pass_all &= ok;
        printf("  M5A-3 (Lobe & VVT)     : r_base=%.2fmm r_nose=%.2fmm r_vvt(+20)=%.2fmm -> %s\n",
               r_base * 1e3, r_nose * 1e3, r_vvt * 1e3, ok ? "PASS" : "FAIL");
    }

    printf("Phase 5A Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}
