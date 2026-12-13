#include <stdio.h>
#include <string.h>
#include <math.h>
#include "sim_orchestrator.h"
#include "sensor/sensor_core.h"

static SimState g_sim1;
static SimState g_sim2;
static SimState g_sim3;
static SilBench g_bench;

/* ---------- S4B-1: OEM 60-2 (0.8mm) vs Custom 36-1 (1.6mm) CKP_VR ---------- */
static int run_s4b_1(void)
{
    int32_t s_crank, s_oem, s_cust;
    int32_t p_oem, p_cust;
    double cfg_oem[7]  = { 60.0, 2.0, 0.8, 0.10, 850.0, 0.025, 24.0 };
    double cfg_cust[7] = { 36.0, 1.0, 1.6, 0.10, 850.0, 0.025, 24.0 };
    const double omega = 3000.0 * (CORE_PI / 30.0); /* 3000 RPM */
    const double dt = 0.0001;                       /* 10 kHz sampling */
    const int n_steps = 250;                        /* 25 ms = 1.25 rev */
    double vpk_oem = 0.0, vpk_cust = 0.0;
    double max_tooth_oem = 0.0, max_tooth_cust = 0.0;
    double min_gap_oem = 1e9, min_gap_cust = 1e9;
    int gap_hits_oem = 0, gap_hits_cust = 0;
    int i;

    sil_bench_init(&g_bench);
    sensor_core_register_all(&g_bench);

    s_crank = sil_bus_alloc_socket(&g_bench.bus, SOCK_MECH_ROT);
    s_oem   = sil_bus_alloc_socket(&g_bench.bus, SOCK_ELEC_SIG);
    s_cust  = sil_bus_alloc_socket(&g_bench.bus, SOCK_ELEC_SIG);

    p_oem  = sil_reg_add_part(&g_bench, "sensor.ckp_vr", &s_crank, 1, &s_oem,  1, cfg_oem);
    p_cust = sil_reg_add_part(&g_bench, "sensor.ckp_vr", &s_crank, 1, &s_cust, 1, cfg_cust);

    if (s_crank < 0 || s_oem < 0 || s_cust < 0 || p_oem < 0 || p_cust < 0) {
        printf("  S4B-1 FAIL: socket/part allocation failed\n");
        return 0;
    }

    for (i = 0; i < n_steps; ++i) {
        double theta = omega * ((double)i * dt);
        double th_rev = fmod(theta, CORE_TWO_PI);
        double tooth60 = th_rev * (60.0 / CORE_TWO_PI);
        double tooth36 = th_rev * (36.0 / CORE_TWO_PI);
        double v_oem, v_cust;

        g_bench.bus.sockets[s_crank].effort = omega;
        g_bench.bus.sockets[s_crank].aux0   = theta;
        sil_bench_step(&g_bench, dt);

        v_oem   = g_bench.bus.sockets[s_oem].effort;
        v_cust  = g_bench.bus.sockets[s_cust].effort;
        vpk_oem  = g_bench.bus.sockets[s_oem].aux1;
        vpk_cust = g_bench.bus.sockets[s_cust].aux1;

        if (tooth60 >= 58.2 && tooth60 < 59.8) {
            min_gap_oem = core_min(min_gap_oem, fabs(v_oem));
            if (fabs(v_oem) < 0.5) gap_hits_oem++;
        } else if (tooth60 < 57.5) {
            max_tooth_oem = core_max(max_tooth_oem, fabs(v_oem));
        }

        if (tooth36 >= 35.2 && tooth36 < 35.8) {
            min_gap_cust = core_min(min_gap_cust, fabs(v_cust));
            if (fabs(v_cust) < 0.5) gap_hits_cust++;
        } else if (tooth36 < 34.5) {
            max_tooth_cust = core_max(max_tooth_cust, fabs(v_cust));
        }
    }

    int ok = isfinite(vpk_oem) && isfinite(vpk_cust) &&
             (vpk_oem > vpk_cust) && (vpk_cust > 2.0) &&
             (max_tooth_oem > 5.0) && (max_tooth_cust > 3.0) &&
             (gap_hits_oem >= 3) && (gap_hits_cust >= 2) &&
             (min_gap_oem < 0.2) && (min_gap_cust < 0.2);

    printf("  S4B-1 (OEM 60-2 vs Custom 36-1 @3000RPM): OEM_Vpk=%.2fV Cust_Vpk=%.2fV gap_min=(%.3f,%.3f)V hits=(%d,%d) -> %s\n",
           vpk_oem, vpk_cust, min_gap_oem, min_gap_cust, gap_hits_oem, gap_hits_cust,
           ok ? "PASS" : "FAIL");
    return ok;
}

/* ---------- S4B-2: All 6 Sensors on I4 COUPLED_0D_1D (1.0 s / 4000 steps) ---------- */
static int run_s4b_2(void)
{
    const double dt_fixed = 0.00025;
    const int n_steps = 4000;
    int i, nans = 0;
    double ckp_vpk_max = 0.0;
    double cmp_min = 1e9, cmp_max = -1e9;
    double map_min = 1e9, map_max = -1e9;
    double clt_min = 1e9, clt_max = -1e9;
    double rail_min = 1e9, rail_max = -1e9;
    double o2_min = 1e9, o2_max = -1e9;

    if (sim_init(&g_sim1, LAYOUT_I4, ECU_MODE_SI_PFI, 99ULL) != 0) {
        printf("  S4B-2 INIT_FAIL\n");
        return 0;
    }
    sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
    g_sim1.ecu.enabled = 1;

    for (i = 0; i < n_steps; ++i) {
        double t = g_sim1.t_sim;
        const PhysSocket *socks;
        double ckp_v, ckp_vpk, cmp_v, map_v, clt_v, rail_v, o2_v;

        g_sim1.starter_on    = (t < 0.35) ? 1 : 0;
        g_sim1.app_pedal     = (t < 0.35) ? 0.25 : 0.45;
        g_sim1.dyno_brake_Nm = 0.0;
        g_sim1.dyno_visc     = 0.0002;

        if (sim_step_fixed(&g_sim1, dt_fixed) != 0) {
            nans++;
        }

        socks   = g_sim1.sil_bench.bus.sockets;
        ckp_v   = socks[g_sim1.sock_ckp_v].effort;
        ckp_vpk = socks[g_sim1.sock_ckp_v].aux1;
        cmp_v   = socks[g_sim1.sock_cmp_v].effort;
        map_v   = socks[g_sim1.sock_map_v].effort;
        clt_v   = socks[g_sim1.sock_clt_v].effort;
        rail_v  = socks[g_sim1.sock_rail_v].effort;
        o2_v    = socks[g_sim1.sock_o2_v].effort;

        if (!isfinite(ckp_v) || !isfinite(ckp_vpk) || !isfinite(cmp_v) ||
            !isfinite(map_v) || !isfinite(clt_v) || !isfinite(rail_v) || !isfinite(o2_v)) {
            nans++;
            continue;
        }

        ckp_vpk_max = core_max(ckp_vpk_max, ckp_vpk);
        cmp_min  = core_min(cmp_min, cmp_v);   cmp_max  = core_max(cmp_max, cmp_v);
        map_min  = core_min(map_min, map_v);   map_max  = core_max(map_max, map_v);
        clt_min  = core_min(clt_min, clt_v);   clt_max  = core_max(clt_max, clt_v);
        rail_min = core_min(rail_min, rail_v); rail_max = core_max(rail_max, rail_v);
        o2_min   = core_min(o2_min, o2_v);     o2_max   = core_max(o2_max, o2_v);
    }

    double ckp_end_vpk = g_sim1.sil_bench.bus.sockets[g_sim1.sock_ckp_v].aux1;
    int ok = (nans == 0) &&
             (g_sim1.sil_bench.n_parts == 6) &&
             (ckp_end_vpk > 2.0) &&
             (cmp_min < 0.5 && cmp_max > 4.5) &&
             (map_min >= 0.5 && map_max <= 4.5) &&
             (clt_min >= 0.2 && clt_max <= 4.8) &&
             (rail_min >= 0.5 && rail_max <= 4.5) &&
             (o2_min >= 0.5 && o2_max <= 4.5);

    printf("  S4B-2 (All 6 Sensors @1.0s): parts=%d nans=%d CKP_Vpk=%.2fV CMP=[%.2f,%.2f]V MAP=[%.2f,%.2f]V CLT=[%.2f,%.2f]V RAIL=[%.2f,%.2f]V O2=[%.2f,%.2f]V -> %s\n",
           g_sim1.sil_bench.n_parts, nans, ckp_end_vpk,
           cmp_min, cmp_max, map_min, map_max,
           clt_min, clt_max, rail_min, rail_max, o2_min, o2_max,
           ok ? "PASS" : "FAIL");
    return ok;
}

/* ---------- S4B-3: Fault Injection, Recovery & 30Hz vs 60Hz Determinism ---------- */
static void run_s4b_3_frame_loop(SimState *sim, double frame_hz, double out_sens[7])
{
    const double dt_fixed = 0.00025;
    const double frame_dt = 1.0 / frame_hz;
    const double T_total  = 1.0;

    sim_init(sim, LAYOUT_I4, ECU_MODE_SI_PFI, 99ULL);
    sim_set_physics_mode(sim, SIM_PHYS_COUPLED_0D_1D);
    sim->ecu.enabled = 1;

    while ((sim->t_wall + sim->t_comp) < T_total - 1.0e-12) {
        double fdt = frame_dt;
        double t_cur = sim->t_wall + sim->t_comp;
        double t_next, t_target;
        if (t_cur + fdt > T_total) {
            fdt = T_total - t_cur;
        }
        t_next = sim->t_wall + fdt;
        sim->t_comp += (fabs(sim->t_wall) >= fabs(fdt))
            ? (sim->t_wall - t_next) + fdt
            : (fdt - t_next) + sim->t_wall;
        sim->t_wall = t_next;
        t_target = sim->t_wall + sim->t_comp;

        while (sim->t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
            double t = sim->t_sim;
            sim->starter_on    = (t < 0.35) ? 1 : 0;
            sim->app_pedal     = (t < 0.35) ? 0.25 : 0.45;
            sim->dyno_brake_Nm = 0.0;
            sim->dyno_visc     = 0.0002;
            (void)sim_step_fixed(sim, dt_fixed);
        }
    }

    out_sens[0] = sim->sil_bench.bus.sockets[sim->sock_ckp_v].effort;
    out_sens[1] = sim->sil_bench.bus.sockets[sim->sock_ckp_v].aux1;
    out_sens[2] = sim->sil_bench.bus.sockets[sim->sock_cmp_v].effort;
    out_sens[3] = sim->sil_bench.bus.sockets[sim->sock_map_v].effort;
    out_sens[4] = sim->sil_bench.bus.sockets[sim->sock_clt_v].effort;
    out_sens[5] = sim->sil_bench.bus.sockets[sim->sock_rail_v].effort;
    out_sens[6] = sim->sil_bench.bus.sockets[sim->sock_o2_v].effort;
}

static int run_s4b_3(void)
{
    double sens60[7], sens30[7];
    double max_diff = 0.0;
    double v_map_nom, v_map_gnd, v_map_vbatt, v_map_open, r_map_open, v_map_rec;
    double v_ckp_gnd, vpk_ckp_gnd, v_ckp_vbatt, vpk_ckp_vbatt, vpk_ckp_rec;
    int i, fault_ok, det_ok, ok;

    /* 1. Fault Injection & Recovery on running SimState */
    sim_init(&g_sim1, LAYOUT_I4, ECU_MODE_SI_PFI, 99ULL);
    g_sim1.ecu.enabled = 1;
    for (i = 0; i < 400; ++i) {
        g_sim1.starter_on = 1;
        g_sim1.app_pedal  = 0.30;
        (void)sim_step_fixed(&g_sim1, 0.00025);
    }
    v_map_nom = g_sim1.sil_bench.bus.sockets[g_sim1.sock_map_v].effort;

    sil_bus_set_fault(&g_sim1.sil_bench.bus, g_sim1.sock_map_v, SOCK_FAULT_SHORT_GND);
    sil_bus_set_fault(&g_sim1.sil_bench.bus, g_sim1.sock_ckp_v, SOCK_FAULT_SHORT_GND);
    (void)sim_step_fixed(&g_sim1, 0.00025);
    v_map_gnd   = g_sim1.sil_bench.bus.sockets[g_sim1.sock_map_v].effort;
    v_ckp_gnd   = g_sim1.sil_bench.bus.sockets[g_sim1.sock_ckp_v].effort;
    vpk_ckp_gnd = g_sim1.sil_bench.bus.sockets[g_sim1.sock_ckp_v].aux1;

    sil_bus_set_fault(&g_sim1.sil_bench.bus, g_sim1.sock_map_v, SOCK_FAULT_SHORT_VBATT);
    sil_bus_set_fault(&g_sim1.sil_bench.bus, g_sim1.sock_ckp_v, SOCK_FAULT_SHORT_VBATT);
    (void)sim_step_fixed(&g_sim1, 0.00025);
    v_map_vbatt   = g_sim1.sil_bench.bus.sockets[g_sim1.sock_map_v].effort;
    v_ckp_vbatt   = g_sim1.sil_bench.bus.sockets[g_sim1.sock_ckp_v].effort;
    vpk_ckp_vbatt = g_sim1.sil_bench.bus.sockets[g_sim1.sock_ckp_v].aux1;

    sil_bus_set_fault(&g_sim1.sil_bench.bus, g_sim1.sock_map_v, SOCK_FAULT_OPEN);
    (void)sim_step_fixed(&g_sim1, 0.00025);
    v_map_open = g_sim1.sil_bench.bus.sockets[g_sim1.sock_map_v].effort;
    r_map_open = g_sim1.sil_bench.bus.sockets[g_sim1.sock_map_v].aux0;

    sil_bus_set_fault(&g_sim1.sil_bench.bus, g_sim1.sock_map_v, SOCK_FAULT_NONE);
    sil_bus_set_fault(&g_sim1.sil_bench.bus, g_sim1.sock_ckp_v, SOCK_FAULT_NONE);
    (void)sim_step_fixed(&g_sim1, 0.00025);
    v_map_rec   = g_sim1.sil_bench.bus.sockets[g_sim1.sock_map_v].effort;
    vpk_ckp_rec = g_sim1.sil_bench.bus.sockets[g_sim1.sock_ckp_v].aux1;

    fault_ok = (v_map_nom >= 0.5 && v_map_nom <= 4.5) &&
               (v_map_gnd == 0.0) && (v_ckp_gnd == 0.0) && (vpk_ckp_gnd == 0.0) &&
               (v_map_vbatt == 12.6) && (v_ckp_vbatt == 12.6) && (vpk_ckp_vbatt == 12.6) &&
               (v_map_open == 5.0) && (r_map_open == 1.0e7) &&
               (v_map_rec >= 0.5 && v_map_rec <= 4.5) && (vpk_ckp_rec > 0.5);

    /* 2. 30 Hz vs 60 Hz Determinism across all 6 sensors */
    run_s4b_3_frame_loop(&g_sim2, 60.0, sens60);
    run_s4b_3_frame_loop(&g_sim3, 30.0, sens30);
    for (i = 0; i < 7; ++i) {
        max_diff = core_max(max_diff, fabs(sens60[i] - sens30[i]));
    }
    det_ok = (g_sim2.n_steps == 4000) && (g_sim3.n_steps == 4000) && (max_diff == 0.0);

    ok = fault_ok && det_ok;
    printf("  S4B-3 (Faults & 30/60Hz Determinism): gnd=(%.1f,%.1f) vbatt=(%.1f,%.1f) open=%.1fV/%.0e rec=%.2fV max_diff=%.1f -> %s\n",
           v_map_gnd, v_ckp_gnd, v_map_vbatt, v_ckp_vbatt,
           v_map_open, r_map_open, v_map_rec, max_diff,
           ok ? "PASS" : "FAIL");
    return ok;
}

int main(void)
{
    int p1, p2, p3, all_ok;

    printf("=== Phase 4B SIL Physical Socket Bus & Sensor Physics Verification ===\n");
    p1 = run_s4b_1();
    p2 = run_s4b_2();
    p3 = run_s4b_3();
    all_ok = p1 && p2 && p3;

    printf("Phase 4B Summary: S4B-1=%s S4B-2=%s S4B-3=%s | OVERALL: %s\n",
           p1 ? "PASS" : "FAIL",
           p2 ? "PASS" : "FAIL",
           p3 ? "PASS" : "FAIL",
           all_ok ? "PASS" : "FAIL");
    return all_ok ? 0 : 1;
}
