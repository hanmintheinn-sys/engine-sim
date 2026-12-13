#include <stdio.h>
#include <math.h>
#include "../src/core_trigger_wheel.h"

int main(void) {
    static const double PI = 3.14159265358979323846;
    int pass_all = 1;
    printf("=== Editable Trigger Wheel Verification ===\n");

    /* TW-1: Editable Diameter, Teeth & Tooth Length -> Pitch, Arc, Mass, Inertia */
    {
        TriggerWheelCfg w60, w36;
        core_tw_init_preset(&w60, TW_PRESET_60_2, TW_SENSOR_VR);
        core_tw_init_preset(&w36, TW_PRESET_36_1, TW_SENSOR_VR);
        w36.outer_diameter_m = 0.180;
        w36.tooth_length_m   = 0.008;
        w36.tooth_width_frac = 0.40;
        int rc = core_tw_validate(&w36);

        double exp_pitch = (PI * 0.180) / 36.0;
        double exp_arc   = exp_pitch * 0.40;
        int ok = (rc == 0) &&
                 (fabs(w36.tooth_pitch_m - exp_pitch) < 1e-12) &&
                 (fabs(w36.tooth_arc_m - exp_arc) < 1e-12) &&
                 (w36.mass_kg > w60.mass_kg) &&
                 (w36.J_wheel_kgm2 > w60.J_wheel_kgm2);
        pass_all &= ok;
        printf("  TW-1 (Geom/Inertia) : 36-1 OD=180mm pitch=%.2fmm arc=%.2fmm m=%.3fkg J=%.5f -> %s\n",
               w36.tooth_pitch_m * 1e3, w36.tooth_arc_m * 1e3, w36.mass_kg, w36.J_wheel_kgm2,
               ok ? "PASS" : "FAIL");
    }

    /* TW-2: VR Voltage vs Diameter & Airgap + Missing-Tooth Gap */
    {
        TriggerWheelCfg w_small, w_large;
        TriggerWheelOut o_sm, o_lg, o_gap;
        double w_3000 = 3000.0 * 2.0 * PI / 60.0;

        core_tw_init_preset(&w_small, TW_PRESET_60_2, TW_SENSOR_VR);
        w_small.tdc_offset_deg = 0.0;
        w_small.outer_diameter_m = 0.120;
        core_tw_validate(&w_small);

        core_tw_init_preset(&w_large, TW_PRESET_60_2, TW_SENSOR_VR);
        w_large.tdc_offset_deg = 0.0;
        w_large.outer_diameter_m = 0.180;
        core_tw_validate(&w_large);

        /* Quarter-slot into tooth #0 -> sin(pi/2) = 1.0 peak */
        double th_pk  = (0.25 / 60.0) * 2.0 * PI;
        /* Inside missing tooth #59 */
        double th_gap = (59.5 / 60.0) * 2.0 * PI;

        core_tw_eval(&w_small, th_pk,  w_3000, &o_sm);
        core_tw_eval(&w_large, th_pk,  w_3000, &o_lg);
        core_tw_eval(&w_large, th_gap, w_3000, &o_gap);

        int ok = (o_lg.voltage_v > 1.4 * o_sm.voltage_v) &&
                 (o_gap.in_gap == 1) && (fabs(o_gap.voltage_v) < 1e-12);
        pass_all &= ok;
        printf("  TW-2 (VR & Gap)     : Vpk(120mm)=%.2fV vs Vpk(180mm)=%.2fV GapV=%.2fV -> %s\n",
               o_sm.voltage_v, o_lg.voltage_v, o_gap.voltage_v, ok ? "PASS" : "FAIL");
    }

    /* TW-3: Hall Sensor Square Wave (Tooth vs Valley vs Gap) */
    {
        TriggerWheelCfg wh;
        TriggerWheelOut o_hi, o_lo, o_gap;
        core_tw_init_preset(&wh, TW_PRESET_36_1, TW_SENSOR_HALL);
        wh.tdc_offset_deg = 0.0;
        core_tw_validate(&wh);

        core_tw_eval(&wh, (0.20 / 36.0) * 2.0 * PI, 100.0, &o_hi);
        core_tw_eval(&wh, (0.80 / 36.0) * 2.0 * PI, 100.0, &o_lo);
        core_tw_eval(&wh, (35.5 / 36.0) * 2.0 * PI, 100.0, &o_gap);

        int ok = (o_hi.on_tooth == 1 && fabs(o_hi.voltage_v - 5.0) < 1e-9) &&
                 (o_lo.on_tooth == 0 && fabs(o_lo.voltage_v - 0.1) < 1e-9) &&
                 (o_gap.in_gap  == 1 && fabs(o_gap.voltage_v - 0.1) < 1e-9);
        pass_all &= ok;
        printf("  TW-3 (Hall Logic)   : Tooth=%.1fV Valley=%.1fV Gap=%.1fV -> %s\n",
               o_hi.voltage_v, o_lo.voltage_v, o_gap.voltage_v, ok ? "PASS" : "FAIL");
    }

    printf("Trigger Wheel Summary: %s\n", pass_all ? "3/3 PASS | OVERALL: PASS" : "FAIL");
    return pass_all ? 0 : 1;
}
