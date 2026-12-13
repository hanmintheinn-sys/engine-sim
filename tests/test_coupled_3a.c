#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 199309L
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "sim_orchestrator.h"

/* Static SimState instances in .bss (never on stack) */
static SimState g_sim1;
static SimState g_sim2;
static SimState g_sim3;

/* ---------- Compact Dependency-Free C99 SHA-256 (FIPS 180-4) ---------- */
typedef struct {
    uint32_t h[8];
    uint32_t k[64];
    uint8_t  buf[64];
    size_t   buflen;
    uint64_t total_bytes;
} MiniSha256;

static uint32_t rotr32(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32u - n));
}

static int is_prime_int(int n)
{
    int d;
    if (n < 2) return 0;
    for (d = 2; d * d <= n; ++d) {
        if ((n % d) == 0) return 0;
    }
    return 1;
}

static void sha256_init(MiniSha256 *ctx)
{
    int p = 2, cnt = 0;
    memset(ctx, 0, sizeof(*ctx));
    while (cnt < 64) {
        if (is_prime_int(p)) {
            double c = cbrt((double)p);
            double cf = c - floor(c);
            ctx->k[cnt] = (uint32_t)(cf * 4294967296.0);
            if (cnt < 8) {
                double s = sqrt((double)p);
                double sf = s - floor(s);
                ctx->h[cnt] = (uint32_t)(sf * 4294967296.0);
            }
            cnt++;
        }
        p++;
    }
}

static void sha256_compress(MiniSha256 *ctx, const uint8_t blk[64])
{
    uint32_t w[64];
    uint32_t a, b, c, d, e, f, g, h;
    int i;

    for (i = 0; i < 16; ++i) {
        w[i] = ((uint32_t)blk[4 * i] << 24) | ((uint32_t)blk[4 * i + 1] << 16) |
               ((uint32_t)blk[4 * i + 2] << 8) | (uint32_t)blk[4 * i + 3];
    }
    for (i = 16; i < 64; ++i) {
        uint32_t s0 = rotr32(w[i - 15], 7u) ^ rotr32(w[i - 15], 18u) ^ (w[i - 15] >> 3u);
        uint32_t s1 = rotr32(w[i - 2], 17u) ^ rotr32(w[i - 2], 19u) ^ (w[i - 2] >> 10u);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    a = ctx->h[0]; b = ctx->h[1]; c = ctx->h[2]; d = ctx->h[3];
    e = ctx->h[4]; f = ctx->h[5]; g = ctx->h[6]; h = ctx->h[7];

    for (i = 0; i < 64; ++i) {
        uint32_t S1  = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        uint32_t ch  = (e & f) ^ ((~e) & g);
        uint32_t t1  = h + S1 + ch + ctx->k[i] + w[i];
        uint32_t S0  = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2  = S0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    ctx->h[0] += a; ctx->h[1] += b; ctx->h[2] += c; ctx->h[3] += d;
    ctx->h[4] += e; ctx->h[5] += f; ctx->h[6] += g; ctx->h[7] += h;
}

static void sha256_update(MiniSha256 *ctx, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    size_t i;
    for (i = 0; i < len; ++i) {
        ctx->buf[ctx->buflen++] = p[i];
        ctx->total_bytes++;
        if (ctx->buflen == 64u) {
            sha256_compress(ctx, ctx->buf);
            ctx->buflen = 0u;
        }
    }
}

static void sha256_final_hex(MiniSha256 *ctx, char hex_out[65])
{
    uint64_t bits = ctx->total_bytes * 8ULL;
    uint8_t pad = 0x80u;
    uint8_t zero = 0x00u;
    uint8_t len_be[8];
    int i;

    sha256_update(ctx, &pad, 1u);
    while (ctx->buflen != 56u) {
        sha256_update(ctx, &zero, 1u);
    }
    for (i = 0; i < 8; ++i) {
        len_be[i] = (uint8_t)((bits >> (56 - 8 * i)) & 0xFFu);
    }
    sha256_update(ctx, len_be, 8u);
    for (i = 0; i < 8; ++i) {
        sprintf(hex_out + 8 * i, "%08x", ctx->h[i]);
    }
    hex_out[64] = '\0';
}

/* ---------- C3A-1: SI I4 Coupled 0D+1D Run (2.0 s, 8000 steps) ---------- */
static int run_c3a_1(double *us_per_step_out, double *rt_factor_out)
{
    const double dt_fixed = 0.00025;
    const int n_steps = 8000;
    double peak_p_cyl = 0.0;
    double p_ex_min = 1.0e12, p_ex_max = 0.0;
    double p_in_min = 1.0e12, p_in_max = 0.0;
    int nans = 0, i, k;
    clock_t t0, t1;

    sim_init(&g_sim1, LAYOUT_I4, ECU_MODE_SI_PFI, 99ULL);
    sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
    g_sim1.ecu.enabled = 1;

    t0 = clock();
    for (i = 0; i < n_steps; ++i) {
        double t = g_sim1.t_sim;
        double r, u, p_in, p_ex, T, a;

        if (t < 0.60) {
            g_sim1.starter_on    = 1;
            g_sim1.app_pedal     = 0.0;
            g_sim1.dyno_brake_Nm = 0.0;
            g_sim1.dyno_visc     = 0.0;
        } else if (t < 1.20) {
            g_sim1.starter_on    = 0;
            g_sim1.app_pedal     = 0.0;
            g_sim1.dyno_brake_Nm = 0.0;
            g_sim1.dyno_visc     = 0.0;
        } else {
            g_sim1.starter_on    = 0;
            g_sim1.app_pedal     = 0.60;
            g_sim1.dyno_brake_Nm = 10.0;
            g_sim1.dyno_visc     = 0.0004;
        }

        if (sim_step_fixed(&g_sim1, dt_fixed) != 0) {
            nans++;
        }

        for (k = 0; k < g_sim1.crank_cfg.n_cyl; ++k) {
            if (!isfinite(g_sim1.p_cyl_cur[k])) nans++;
            peak_p_cyl = core_max(peak_p_cyl, g_sim1.p_cyl_cur[k]);
        }

        core_pipe1d_cell_prim(&g_sim1.pipes[0], g_sim1.pipes[0].U, GHI(&g_sim1.pipes[0]),
                              &r, &u, &p_in, &T, &a);
        core_pipe1d_cell_prim(&g_sim1.pipes[1], g_sim1.pipes[1].U, GLO(&g_sim1.pipes[1]),
                              &r, &u, &p_ex, &T, &a);
        p_in_min = core_min(p_in_min, p_in);
        p_in_max = core_max(p_in_max, p_in);
        p_ex_min = core_min(p_ex_min, p_ex);
        p_ex_max = core_max(p_ex_max, p_ex);
    }
    t1 = clock();

    double elapsed_s   = (double)(t1 - t0) / (double)CLOCKS_PER_SEC;
    double us_per_step = (elapsed_s * 1.0e6) / (double)n_steps;
    double rt_factor   = (elapsed_s > 0.0) ? (2.0 / elapsed_s) : 0.0;
    double wave_in     = p_in_max - p_in_min;
    double wave_ex     = p_ex_max - p_ex_min;
    double final_rpm   = g_sim1.crank.omega * (30.0 / CORE_PI);

    int ok = (nans == 0) &&
             (peak_p_cyl >= 25.0e5 && peak_p_cyl <= 130.0e5) &&
             (g_sim1.T_exh >= 500.0 && g_sim1.T_exh <= 1400.0) &&
             (wave_ex > 2000.0) &&
             (final_rpm > 700.0);

    if (us_per_step_out) *us_per_step_out = us_per_step;
    if (rt_factor_out)   *rt_factor_out   = rt_factor;

    printf("  C3A-1 (SI I4 0D+1D)   : nans=%d peak_p=%.2f bar T_exh=%.1f K wave_in=%.0f Pa wave_ex=%.0f Pa RPM=%.1f | %.2f us/step (%.2fx RT) -> %s\n",
           nans, peak_p_cyl * 1.0e-5, g_sim1.T_exh, wave_in, wave_ex, final_rpm,
           us_per_step, rt_factor, ok ? "PASS" : "FAIL");
    return ok;
}

/* ---------- C3A-2: CRDI Diesel Coupled 0D+1D Run ---------- */
static int run_c3a_2(void)
{
    const double dt_fixed = 0.00025;
    const int n_steps = 8000;
    double peak_p_cyl = 0.0;
    double max_dwell = 0.0;
    double p_ex_min = 1.0e12, p_ex_max = 0.0;
    int nans = 0, i, k;

    sim_init(&g_sim1, LAYOUT_I4, ECU_MODE_CRDI_DIESEL, 99ULL);
    sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
    g_sim1.ecu.enabled = 1;

    for (i = 0; i < n_steps; ++i) {
        double t = g_sim1.t_sim;
        double r, u, p_ex, T, a;

        if (t < 0.60) {
            g_sim1.starter_on    = 1;
            g_sim1.app_pedal     = 0.0;
            g_sim1.dyno_brake_Nm = 0.0;
            g_sim1.dyno_visc     = 0.0;
        } else if (t < 1.10) {
            g_sim1.starter_on    = 0;
            g_sim1.app_pedal     = 0.0;
            g_sim1.dyno_brake_Nm = 0.0;
            g_sim1.dyno_visc     = 0.0;
        } else {
            g_sim1.starter_on    = 0;
            g_sim1.app_pedal     = 0.55;
            g_sim1.dyno_brake_Nm = 15.0;
            g_sim1.dyno_visc     = 0.0005;
        }

        if (sim_step_fixed(&g_sim1, dt_fixed) != 0) {
            nans++;
        }

        max_dwell = core_max(max_dwell, fabs(g_sim1.ecu.ign_dwell_s));
        for (k = 0; k < g_sim1.crank_cfg.n_cyl; ++k) {
            if (!isfinite(g_sim1.p_cyl_cur[k])) nans++;
            peak_p_cyl = core_max(peak_p_cyl, g_sim1.p_cyl_cur[k]);
        }
        core_pipe1d_cell_prim(&g_sim1.pipes[1], g_sim1.pipes[1].U, GLO(&g_sim1.pipes[1]),
                              &r, &u, &p_ex, &T, &a);
        p_ex_min = core_min(p_ex_min, p_ex);
        p_ex_max = core_max(p_ex_max, p_ex);
    }

    double final_rpm = g_sim1.crank.omega * (30.0 / CORE_PI);
    double wave_ex   = p_ex_max - p_ex_min;
    int ok = (nans == 0) &&
             (max_dwell == 0.0) &&
             (peak_p_cyl > 45.0e5) &&
             (final_rpm > 700.0);

    printf("  C3A-2 (CRDI 0D+1D)    : nans=%d dwell=%.1f s peak_p=%.2f bar T_exh=%.1f K wave_ex=%.0f Pa RPM=%.1f -> %s\n",
           nans, max_dwell, peak_p_cyl * 1.0e-5, g_sim1.T_exh, wave_ex, final_rpm,
           ok ? "PASS" : "FAIL");
    return ok;
}

/* ---------- C3A-3: Bit-Determinism 30 Hz vs 60 Hz in SIM_PHYS_COUPLED_0D_1D ---------- */
static void run_c3a_3_frame_loop(SimState *sim, double frame_hz,
                                 double trace_last[16], char hash_out[65],
                                 int *nan_cnt_out)
{
    MiniSha256 sha;
    const double dt_fixed = 0.00025;
    const double frame_dt = 1.0 / frame_hz;
    const double T_total  = 1.0;
    int nans = 0;

    sim_init(sim, LAYOUT_I4, ECU_MODE_SI_PFI, 99ULL);
    sim_set_physics_mode(sim, SIM_PHYS_COUPLED_0D_1D);
    sim->ecu.enabled = 1;
    sha256_init(&sha);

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
            sim->starter_on = (t < 0.50) ? 1 : 0;
            if (t < 0.50) {
                sim->app_pedal = 0.0; sim->dyno_brake_Nm = 0.0; sim->dyno_visc = 0.0;
            } else {
                sim->app_pedal = 0.45; sim->dyno_brake_Nm = 5.0; sim->dyno_visc = 0.0002;
            }
            if (sim_step_fixed(sim, dt_fixed) != 0) {
                nans++;
            }
            if ((sim->n_steps % 100) == 0) {
                double tr[16];
                sim_pack_trace16(sim, tr);
                sha256_update(&sha, tr, sizeof(tr));
            }
        }
    }

    sim_pack_trace16(sim, trace_last);
    sha256_update(&sha, trace_last, 16 * sizeof(double));
    sha256_final_hex(&sha, hash_out);
    if (nan_cnt_out) *nan_cnt_out = nans;
}

static int run_c3a_3(void)
{
    double tr60[16], tr30[16];
    char h60[65], h30[65];
    int nan60 = 0, nan30 = 0, i;
    double max_diff = 0.0;

    run_c3a_3_frame_loop(&g_sim2, 60.0, tr60, h60, &nan60);
    run_c3a_3_frame_loop(&g_sim3, 30.0, tr30, h30, &nan30);

    for (i = 0; i < 16; ++i) {
        max_diff = core_max(max_diff, fabs(tr60[i] - tr30[i]));
    }
    int hash_ok = (strcmp(h60, h30) == 0);
    int ok = (nan60 == 0) && (nan30 == 0) &&
             (g_sim2.n_steps == 4000) && (g_sim3.n_steps == 4000) &&
             (max_diff == 0.0) && hash_ok;

    printf("  C3A-3 (30Hz vs 60Hz)  : steps=(%lld,%lld) max_diff=%.1f hash_ok=%d sha256=%.16s... -> %s\n",
           g_sim2.n_steps, g_sim3.n_steps, max_diff, hash_ok, h60, ok ? "PASS" : "FAIL");
    return ok;
}

static double host_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1.0e9 + (double)ts.tv_nsec;
}

static void apply_c3a_controls(SimState *sim, double t)
{
    if (t < 0.60) {
        sim->starter_on    = 1;
        sim->app_pedal     = 0.0;
        sim->dyno_brake_Nm = 0.0;
        sim->dyno_visc     = 0.0;
    } else if (t < 1.20) {
        sim->starter_on    = 0;
        sim->app_pedal     = 0.0;
        sim->dyno_brake_Nm = 0.0;
        sim->dyno_visc     = 0.0;
    } else {
        sim->starter_on    = 0;
        sim->app_pedal     = 0.60;
        sim->dyno_brake_Nm = 10.0;
        sim->dyno_visc     = 0.0004;
    }
}

static void run_profile_case(const char *label, EngineLayout layout, int n_steps)
{
    const double dt_fixed = 0.00025;
    SimProfile prof_coarse, prof_detail;
    double t0, t1, wall_us_step, rt_factor;
    int i;

    /* 1. Unprofiled wall-clock timing */
    sim_init(&g_sim1, layout, ECU_MODE_SI_PFI, 99ULL);
    sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
    g_sim1.ecu.enabled = 1;

    t0 = host_now_ns();
    for (i = 0; i < n_steps; ++i) {
        apply_c3a_controls(&g_sim1, g_sim1.t_sim);
        sim_step_fixed(&g_sim1, dt_fixed);
    }
    t1 = host_now_ns();
    wall_us_step = (t1 - t0) / (1000.0 * (double)n_steps);
    rt_factor = ((double)n_steps * dt_fixed) / ((t1 - t0) * 1.0e-9);

    /* 2. Coarse 4-bucket profile (minimal timer overhead) */
    memset(&prof_coarse, 0, sizeof(prof_coarse));
    prof_coarse.now_ns = host_now_ns;
    prof_coarse.detailed = 0;

    sim_init(&g_sim1, layout, ECU_MODE_SI_PFI, 99ULL);
    sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
    g_sim1.ecu.enabled = 1;
    for (i = 0; i < n_steps; ++i) {
        apply_c3a_controls(&g_sim1, g_sim1.t_sim);
        sim_step_fixed_profiled(&g_sim1, dt_fixed, &prof_coarse);
    }

    /* 3. Detailed 1D sub-step profile */
    memset(&prof_detail, 0, sizeof(prof_detail));
    prof_detail.now_ns = host_now_ns;
    prof_detail.detailed = 1;

    sim_init(&g_sim1, layout, ECU_MODE_SI_PFI, 99ULL);
    sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
    g_sim1.ecu.enabled = 1;
    for (i = 0; i < n_steps; ++i) {
        apply_c3a_controls(&g_sim1, g_sim1.t_sim);
        sim_step_fixed_profiled(&g_sim1, dt_fixed, &prof_detail);
    }

    double sum_ns = prof_coarse.bucket_ns[0] + prof_coarse.bucket_ns[1]
                  + prof_coarse.bucket_ns[2] + prof_coarse.bucket_ns[3];
    double inv_steps_us = 1.0 / (1000.0 * (double)n_steps);
    double avg_sub = (double)prof_coarse.n_substeps / (double)n_steps;
    double final_rpm = g_sim1.crank.omega * (30.0 / CORE_PI);

    printf("\n--- Profile: %s (%d steps, avg_substeps=%.2f, final_RPM=%.1f) ---\n",
           label, n_steps, avg_sub, final_rpm);
    printf("  Unprofiled total         : %7.2f us/step (%.2fx RT)\n", wall_us_step, rt_factor);
    printf("  [1] 1D Pipe + Plenum     : %7.2f us/step (%5.1f%%)\n",
           prof_coarse.bucket_ns[0] * inv_steps_us, 100.0 * prof_coarse.bucket_ns[0] / sum_ns);
    printf("  [2] 0D Cylinder RK4      : %7.2f us/step (%5.1f%%)\n",
           prof_coarse.bucket_ns[1] * inv_steps_us, 100.0 * prof_coarse.bucket_ns[1] / sum_ns);
    printf("  [3] Crank RK4 + VT + Pose: %7.2f us/step (%5.1f%%)\n",
           prof_coarse.bucket_ns[2] * inv_steps_us, 100.0 * prof_coarse.bucket_ns[2] / sum_ns);
    printf("  [4] ECU + Turbo + Sensors: %7.2f us/step (%5.1f%%)\n",
           prof_coarse.bucket_ns[3] * inv_steps_us, 100.0 * prof_coarse.bucket_ns[3] / sum_ns);
    printf("  Profiled sum             : %7.2f us/step\n", sum_ns * inv_steps_us);
    printf("  1D Detail (us/step): setup=%.2f valve_bc=%.2f cfl_dt=%.2f pipe_step=%.2f junction=%.2f\n",
           prof_detail.sub_setup_ns * inv_steps_us,
           prof_detail.sub_valve_bc_ns * inv_steps_us,
           prof_detail.sub_cfl_dt_ns * inv_steps_us,
           prof_detail.sub_pipe_step_ns * inv_steps_us,
           prof_detail.sub_junction_ns * inv_steps_us);
}

int main(int argc, char **argv)
{
    double us_per_step = 0.0, rt_factor = 0.0;
    int p1, p2, p3, all_ok;
    int do_profile = 0;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--profile") == 0) {
            do_profile = 1;
        }
    }

    printf("=== Phase 3A Verification (Full Coupled 0D NASA-7/Wiebe/Woschni + 1D Euler Runners) ===\n");
    p1 = run_c3a_1(&us_per_step, &rt_factor);
    p2 = run_c3a_2();
    p3 = run_c3a_3();
    all_ok = p1 && p2 && p3;

    printf("Phase 3A Summary: %d/3 PASS | C99 COUPLED_0D_1D: %.2f us/step (%.2fx RT) | OVERALL: %s\n",
           p1 + p2 + p3, us_per_step, rt_factor, all_ok ? "PASS" : "FAIL");

    if (do_profile) {
        run_profile_case("I4 (C3A-1)", LAYOUT_I4, 8000);
        run_profile_case("V8 (2000-step probe)", LAYOUT_V8, 2000);
        run_profile_case("V8 (8000-step full)", LAYOUT_V8, 8000);
    }

    return all_ok ? 0 : 1;
}
