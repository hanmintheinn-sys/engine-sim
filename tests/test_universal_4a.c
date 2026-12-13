#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "sim_orchestrator.h"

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

/* ---------- U4A-1: All 10 Cylinder Layouts in COUPLED_0D_1D ---------- */
static int run_u4a_1(void)
{
    static const char *names[10] = {
        "1CYL", "I2", "V2", "I3", "I4", "V4", "I5", "I6", "V6", "V8"
    };
    const double dt_fixed = 0.00025;
    const int n_steps = 2000; /* 0.5 s */
    int l, i, k, all_ok = 1;

    printf("--- U4A-1: All 10 Cylinder Layouts (0.5 s / 2000 steps, COUPLED_0D_1D) ---\n");
    printf("  %-6s %-4s %-10s %-10s %-10s %-6s %-6s\n",
           "Layout", "Cyl", "PeakP[bar]", "Pinj[bar]", "FinalRPM", "NaNs", "Status");

    for (l = 0; l <= (int)LAYOUT_V8; ++l) {
        double peak_p = 0.0;
        int nans = 0;

        if (sim_init(&g_sim1, (EngineLayout)l, ECU_MODE_SI_PFI, 99ULL) != 0) {
            printf("  %-6s INIT_FAIL\n", names[l]);
            all_ok = 0;
            continue;
        }
        sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
        g_sim1.ecu.enabled = 1;

        for (i = 0; i < n_steps; ++i) {
            double t = g_sim1.t_sim;
            g_sim1.starter_on    = (t < 0.30) ? 1 : 0;
            g_sim1.app_pedal     = (t < 0.30) ? 0.35 : 0.45;
            g_sim1.dyno_brake_Nm = 0.0;
            g_sim1.dyno_visc     = 0.0001;

            if (sim_step_fixed(&g_sim1, dt_fixed) != 0) {
                nans++;
            }
            for (k = 0; k < g_sim1.crank_cfg.n_cyl; ++k) {
                if (!isfinite(g_sim1.p_cyl_cur[k])) {
                    nans++;
                } else {
                    peak_p = core_max(peak_p, g_sim1.p_cyl_cur[k]);
                }
            }
        }

        double final_rpm = g_sim1.crank.omega * (30.0 / CORE_PI);
        double p_inj_bar = g_sim1.ecu.fuel_cmd.p_inj_pa * 1.0e-5;
        int ok = (nans == 0) &&
                 (g_sim1.crank_cfg.n_cyl <= 8) &&
                 isfinite(peak_p) && (peak_p > 15.0e5) &&
                 (final_rpm > 600.0);
        if (!ok) {
            all_ok = 0;
        }

        printf("  %-6s %-4d %-10.2f %-10.2f %-10.1f %-6d %s\n",
               names[l], g_sim1.crank_cfg.n_cyl,
               peak_p * 1.0e-5, p_inj_bar, final_rpm, nans,
               ok ? "PASS" : "FAIL");
    }

    return all_ok;
}

/* ---------- U4A-2: All 6 Fuel Systems + Multi-Wiebe Invariants ---------- */
static int run_u4a_2(void)
{
    typedef struct {
        EcuFuelMode mode;
        const char *name;
        int         is_ci;
        int         min_terms;
    } FuelCase;

    static const FuelCase cases[6] = {
        { ECU_MODE_SI_PFI,         "SI MPI (PFI)",   0, 1 },
        { ECU_MODE_SI_GDI,         "SI GDI",         0, 1 },
        { ECU_MODE_CI_VE_ROTARY,   "CI VE Rotary",   1, 2 },
        { ECU_MODE_CI_INLINE_PUMP, "CI Inline Pump", 1, 2 },
        { ECU_MODE_CI_PDE_EUI,     "CI PDE / EUI",   1, 2 },
        { ECU_MODE_CRDI_DIESEL,    "CI CRDI",        1, 3 },
    };

    const double dt_fixed = 0.00025;
    const int n_steps = 4000; /* 1.0 s */
    int c_idx, i, k, all_ok = 1;

    /* Unit check: Multi-Wiebe [0,1] bounds, monotonicity, 0-div guard, CRDI 0.45x tau_id */
    {
        CombMultiWiebe mw_zero, mw_crdi, mw_ve;
        FuelSysParams fs_crdi, fs_ve;
        FuelDeliveryCmd cmd;
        double prev_xb = 0.0;
        int mono_ok = 1;

        memset(&mw_zero, 0, sizeof(mw_zero));
        if (core_comb_multi_wiebe_xb(&mw_zero, 0.1) != 0.0 ||
            core_comb_multi_wiebe_dxb_dtheta(&mw_zero, 0.1) != 0.0) {
            all_ok = 0;
        }

        core_ecu_get_fuel_sys_defaults(ECU_MODE_CRDI_DIESEL, &fs_crdi);
        core_ecu_get_fuel_sys_defaults(ECU_MODE_CI_VE_ROTARY, &fs_ve);
        memset(&cmd, 0, sizeof(cmd));
        cmd.m_fuel_kg = 3.5e-5;
        cmd.m_air_kg  = 6.0e-4;
        cmd.p_inj_pa  = 1600.0e5;
        cmd.soi_rad   = -10.0 * (CORE_PI / 180.0);
        cmd.pilot_active = 1;
        core_comb_build_multi_wiebe(&mw_crdi, &cmd, &fs_crdi, 250.0, 1.0e-3);

        cmd.p_inj_pa = 500.0e5;
        cmd.pilot_active = 0;
        core_comb_build_multi_wiebe(&mw_ve, &cmd, &fs_ve, 250.0, 1.0e-3);

        if (mw_crdi.n_terms != 3 || fabs(mw_crdi.tau_id_s - 0.45e-3) > 1.0e-9) {
            printf("  U4A-2 Multi-Wiebe unit check FAIL (crdi terms=%d tau=%.6f)\n",
                   mw_crdi.n_terms, mw_crdi.tau_id_s);
            all_ok = 0;
        }
        for (i = -60; i <= 180; ++i) {
            double th = (double)i * (CORE_PI / 180.0);
            double xb = core_comb_multi_wiebe_xb(&mw_crdi, th);
            double dxb = core_comb_multi_wiebe_dxb_dtheta(&mw_crdi, th);
            if (!isfinite(xb) || !isfinite(dxb) || xb < -1e-12 || xb > 1.0 + 1e-12 ||
                dxb < 0.0 || xb < prev_xb - 1e-12) {
                mono_ok = 0;
            }
            prev_xb = xb;
        }
        if (!mono_ok || prev_xb < 0.98) {
            printf("  U4A-2 Multi-Wiebe monotonicity/burn FAIL (xb_end=%.4f)\n", prev_xb);
            all_ok = 0;
        }
        (void)mw_ve;
    }

    printf("\n--- U4A-2: All 6 Fuel Systems on I4 (1.0 s / 4000 steps, COUPLED_0D_1D) ---\n");
    printf("  %-15s %-10s %-10s %-10s %-7s %-7s %-8s %-6s\n",
           "FuelSystem", "PeakP[bar]", "Pinj[bar]", "FinalRPM", "Dwell", "Terms", "dT_evap", "Status");

    for (c_idx = 0; c_idx < 6; ++c_idx) {
        const FuelCase *fc = &cases[c_idx];
        double peak_p = 0.0, max_dwell = 0.0, max_evap_dT = 0.0;
        double p_inj_lo_rpm = 1.0e12, p_inj_hi_rpm = 0.0;
        double rpm_at_lo = 1.0e9, rpm_at_hi = 0.0;
        int nans = 0;

        if (sim_init(&g_sim1, LAYOUT_I4, fc->mode, 99ULL) != 0) {
            printf("  %-15s INIT_FAIL\n", fc->name);
            all_ok = 0;
            continue;
        }
        sim_set_physics_mode(&g_sim1, SIM_PHYS_COUPLED_0D_1D);
        g_sim1.ecu.enabled = 1;

        for (i = 0; i < n_steps; ++i) {
            double t = g_sim1.t_sim;
            double rpm_cur, p_inj_cur;

            if (t < 0.35) {
                g_sim1.starter_on    = 1;
                g_sim1.app_pedal     = 0.20;
                g_sim1.dyno_brake_Nm = 0.0;
                g_sim1.dyno_visc     = 0.0;
            } else {
                g_sim1.starter_on    = 0;
                g_sim1.app_pedal     = 0.65;
                g_sim1.dyno_brake_Nm = 5.0;
                g_sim1.dyno_visc     = 0.0003;
            }

            if (sim_step_fixed(&g_sim1, dt_fixed) != 0) {
                nans++;
            }

            max_dwell = core_max(max_dwell, fabs(g_sim1.ecu.ign_dwell_s));
            for (k = 0; k < g_sim1.crank_cfg.n_cyl; ++k) {
                if (!isfinite(g_sim1.p_cyl_cur[k])) {
                    nans++;
                } else {
                    peak_p = core_max(peak_p, g_sim1.p_cyl_cur[k]);
                }
                max_evap_dT = core_max(max_evap_dT, g_sim1.cyl[k].multi_wiebe.evap_cool_dT_k);
            }

            rpm_cur = g_sim1.crank.omega * (30.0 / CORE_PI);
            p_inj_cur = g_sim1.ecu.fuel_cmd.p_inj_pa;
            if (i >= 100 && rpm_cur > 100.0) {
                if (rpm_cur < rpm_at_lo) {
                    rpm_at_lo = rpm_cur;
                    p_inj_lo_rpm = p_inj_cur;
                }
                if (rpm_cur > rpm_at_hi) {
                    rpm_at_hi = rpm_cur;
                    p_inj_hi_rpm = p_inj_cur;
                }
            }
        }

        double final_rpm = g_sim1.crank.omega * (30.0 / CORE_PI);
        double p_inj_bar = g_sim1.ecu.fuel_cmd.p_inj_pa * 1.0e-5;
        int terms = (int)g_sim1.cyl[0].multi_wiebe.n_terms;

        int ok = (nans == 0) &&
                 isfinite(peak_p) && (peak_p > 20.0e5) &&
                 (final_rpm > 600.0) &&
                 (terms >= fc->min_terms);

        if (fc->is_ci) {
            if (max_dwell != 0.0) ok = 0;
        } else {
            if (max_dwell <= 0.0) ok = 0;
        }
        if (fc->mode == ECU_MODE_SI_GDI && max_evap_dT <= 5.0) {
            ok = 0;
        }
        if ((fc->mode == ECU_MODE_CI_VE_ROTARY || fc->mode == ECU_MODE_CI_PDE_EUI) &&
            !(rpm_at_hi > rpm_at_lo + 200.0 && p_inj_hi_rpm > p_inj_lo_rpm + 1.0e5)) {
            ok = 0;
        }

        if (!ok) {
            all_ok = 0;
        }

        printf("  %-15s %-10.2f %-10.2f %-10.1f %-7.4f %-7d %-8.2f %s\n",
               fc->name, peak_p * 1.0e-5, p_inj_bar, final_rpm,
               max_dwell, terms, max_evap_dT, ok ? "PASS" : "FAIL");
    }

    return all_ok;
}

/* ---------- U4A-3: 30 Hz vs 60 Hz Determinism on I5 + VE Rotary ---------- */
static void run_u4a_3_frame_loop(SimState *sim, double frame_hz,
                                 double trace_last[16], char hash_out[65],
                                 int *nan_cnt_out)
{
    MiniSha256 sha;
    const double dt_fixed = 0.00025;
    const double frame_dt = 1.0 / frame_hz;
    const double T_total  = 1.0;
    int nans = 0;

    sim_init(sim, LAYOUT_I5, ECU_MODE_CI_VE_ROTARY, 99ULL);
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
            sim->starter_on = (t < 0.40) ? 1 : 0;
            if (t < 0.40) {
                sim->app_pedal = 0.15; sim->dyno_brake_Nm = 0.0; sim->dyno_visc = 0.0;
            } else {
                sim->app_pedal = 0.55; sim->dyno_brake_Nm = 5.0; sim->dyno_visc = 0.0002;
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

static int run_u4a_3(void)
{
    double tr60[16], tr30[16];
    char h60[65], h30[65];
    int nan60 = 0, nan30 = 0, i;
    double max_diff = 0.0;

    run_u4a_3_frame_loop(&g_sim2, 60.0, tr60, h60, &nan60);
    run_u4a_3_frame_loop(&g_sim3, 30.0, tr30, h30, &nan30);

    for (i = 0; i < 16; ++i) {
        max_diff = core_max(max_diff, fabs(tr60[i] - tr30[i]));
    }
    int hash_ok = (strcmp(h60, h30) == 0);
    double final_rpm = g_sim2.crank.omega * (30.0 / CORE_PI);
    int ok = (nan60 == 0) && (nan30 == 0) &&
             (g_sim2.n_steps == 4000) && (g_sim3.n_steps == 4000) &&
             (max_diff == 0.0) && hash_ok && (final_rpm > 600.0);

    printf("\n--- U4A-3: Determinism (I5 + CI VE Rotary, COUPLED_0D_1D, 30Hz vs 60Hz) ---\n");
    printf("  steps=(%lld,%lld) max_diff=%.1f hash_ok=%d RPM=%.1f sha256=%.16s... -> %s\n",
           g_sim2.n_steps, g_sim3.n_steps, max_diff, hash_ok, final_rpm, h60,
           ok ? "PASS" : "FAIL");
    return ok;
}

int main(void)
{
    int p1, p2, p3, all_ok;

    printf("=== Phase 4A Universal ICE Engine Core Verification ===\n\n");
    p1 = run_u4a_1();
    p2 = run_u4a_2();
    p3 = run_u4a_3();
    all_ok = p1 && p2 && p3;

    printf("\nPhase 4A Summary: U4A-1=%s U4A-2=%s U4A-3=%s | OVERALL: %s\n",
           p1 ? "PASS" : "FAIL",
           p2 ? "PASS" : "FAIL",
           p3 ? "PASS" : "FAIL",
           all_ok ? "PASS" : "FAIL");
    return all_ok ? 0 : 1;
}
