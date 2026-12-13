#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include "sim_orchestrator.h"

/* Static .bss state instances (zero heap allocation, zero stack overflow) */
static SimClosedLoop g_cl1;
static SimClosedLoop g_cl2;

/* ---------- Compact Dependency-Free C99 SHA-256 (FIPS 180-4 From Primes) ---------- */
typedef struct {
    uint32_t h[8];
    uint32_t k[64];
    uint8_t  buf[64];
    size_t   buflen;
    uint64_t total_bytes;
} ClSha256;

static uint32_t cl_rotr32(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32u - n));
}

static int cl_is_prime(int n)
{
    int d;
    if (n < 2) return 0;
    for (d = 2; d * d <= n; ++d) {
        if ((n % d) == 0) return 0;
    }
    return 1;
}

static void cl_sha256_init(ClSha256 *ctx)
{
    int p = 2, cnt = 0;
    memset(ctx, 0, sizeof(*ctx));
    while (cnt < 64) {
        if (cl_is_prime(p)) {
            double c  = cbrt((double)p);
            double cf = c - floor(c);
            ctx->k[cnt] = (uint32_t)(cf * 4294967296.0);
            if (cnt < 8) {
                double s  = sqrt((double)p);
                double sf = s - floor(s);
                ctx->h[cnt] = (uint32_t)(sf * 4294967296.0);
            }
            cnt++;
        }
        p++;
    }
}

static void cl_sha256_compress(ClSha256 *ctx, const uint8_t blk[64])
{
    uint32_t w[64];
    uint32_t a, b, c, d, e, f, g, h;
    int i;

    for (i = 0; i < 16; ++i) {
        w[i] = ((uint32_t)blk[4 * i] << 24) | ((uint32_t)blk[4 * i + 1] << 16) |
               ((uint32_t)blk[4 * i + 2] << 8) | (uint32_t)blk[4 * i + 3];
    }
    for (i = 16; i < 64; ++i) {
        uint32_t s0 = cl_rotr32(w[i - 15], 7u) ^ cl_rotr32(w[i - 15], 18u) ^ (w[i - 15] >> 3u);
        uint32_t s1 = cl_rotr32(w[i - 2], 17u) ^ cl_rotr32(w[i - 2], 19u) ^ (w[i - 2] >> 10u);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    a = ctx->h[0]; b = ctx->h[1]; c = ctx->h[2]; d = ctx->h[3];
    e = ctx->h[4]; f = ctx->h[5]; g = ctx->h[6]; h = ctx->h[7];

    for (i = 0; i < 64; ++i) {
        uint32_t S1  = cl_rotr32(e, 6u) ^ cl_rotr32(e, 11u) ^ cl_rotr32(e, 25u);
        uint32_t ch  = (e & f) ^ ((~e) & g);
        uint32_t t1  = h + S1 + ch + ctx->k[i] + w[i];
        uint32_t S0  = cl_rotr32(a, 2u) ^ cl_rotr32(a, 13u) ^ cl_rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2  = S0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    ctx->h[0] += a; ctx->h[1] += b; ctx->h[2] += c; ctx->h[3] += d;
    ctx->h[4] += e; ctx->h[5] += f; ctx->h[6] += g; ctx->h[7] += h;
}

static void cl_sha256_update(ClSha256 *ctx, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    size_t i;
    for (i = 0; i < len; ++i) {
        ctx->buf[ctx->buflen++] = p[i];
        ctx->total_bytes++;
        if (ctx->buflen == 64u) {
            cl_sha256_compress(ctx, ctx->buf);
            ctx->buflen = 0u;
        }
    }
}

static void cl_sha256_final_hex(ClSha256 *ctx, char hex_out[65])
{
    uint64_t bits = ctx->total_bytes * 8ULL;
    uint8_t pad   = 0x80u;
    uint8_t zero  = 0x00u;
    uint8_t len_be[8];
    int i;

    cl_sha256_update(ctx, &pad, 1u);
    while (ctx->buflen != 56u) {
        cl_sha256_update(ctx, &zero, 1u);
    }
    for (i = 0; i < 8; ++i) {
        len_be[i] = (uint8_t)((bits >> (56 - 8 * i)) & 0xFFu);
    }
    cl_sha256_update(ctx, len_be, 8u);
    for (i = 0; i < 8; ++i) {
        sprintf(hex_out + 8 * i, "%08x", ctx->h[i]);
    }
    hex_out[64] = '\0';
}

/* ---------- CL5C-1: Crank -> 60-2/CMP 720-deg Sync -> Idle (~800 RPM) -> A/C Load ---------- */
static int run_cl5c_1(void)
{
    SimClTelemetry tel;
    double t_sync_s    = -1.0;
    double rpm_crank_max = 0.0;
    double rpm_idle_pre = 0.0, etc_pre = 0.0, map_pre = 0.0, lam_pre = 0.0;
    double p_rail_idle = 0.0, p_oil_idle = 0.0;
    double rpm_ac_dip  = 1e9, rpm_ac_rec = 0.0, etc_ac = 0.0, tau_ac = 0.0;
    int spark_seen = 0, fuel_seen = 0, nans = 0;
    int i;

    if (sim_cl_init(&g_cl1, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 99ULL) != 0) {
        printf("  CL5C-1 INIT FAIL\n");
        return 0;
    }

    /* Phase A: Starter crank up to 0.75 s (release once synced & firing > 450 RPM) */
    for (i = 0; i < 15000; ++i) {
        double t = g_cl1.clk.time_s;
        int crank_on = (t < 0.75 && !(t_sync_s > 0.0 && g_cl1.sock_next.omega_crank * (30.0 / CORE_PI) > 480.0)) ? 1 : 0;
        sim_cl_set_controls(&g_cl1, 1, crank_on, 0.0, 0, 0.0, 0);
        if (sim_cl_step_tick(&g_cl1) != 0) {
            nans++;
        }
        sim_cl_get_telemetry(&g_cl1, &tel);
        if (t_sync_s < 0.0 && tel.sync_mode == (int32_t)ECU_SYNC_FULL_720) {
            t_sync_s = tel.time_s;
        }
        if (tel.rpm > rpm_crank_max) {
            rpm_crank_max = tel.rpm;
        }
        if (g_cl1.sock_next.ign_out[0].spark_fired) {
            spark_seen = 1;
        }
        if (g_cl1.sock_next.fuel_mdot_avg_kgs > 1.0e-5) {
            fuel_seen = 1;
        }
    }

    /* Phase B: Self-sustained idle for 4.0 s (80,000 ticks @ 50 us) */
    sim_cl_set_controls(&g_cl1, 1, 0, 0.0, 0, 0.0, 0);
    for (i = 0; i < 80000; ++i) {
        if (sim_cl_step_tick(&g_cl1) != 0) {
            nans++;
        }
        if (g_cl1.sock_next.ign_out[0].spark_fired) spark_seen = 1;
        if (g_cl1.sock_next.fuel_mdot_avg_kgs > 1.0e-5) fuel_seen = 1;
    }
    sim_cl_get_telemetry(&g_cl1, &tel);
    rpm_idle_pre = tel.rpm;
    etc_pre      = tel.etc_cmd;
    map_pre      = tel.map_pa;
    lam_pre      = tel.lambda;
    p_rail_idle  = tel.p_rail_pa;
    p_oil_idle   = tel.p_oil_pa;

    /* Phase C: Engage A/C Compressor Clutch load for 3.5 s (70,000 ticks @ 50 us) */
    sim_cl_set_controls(&g_cl1, 1, 0, 0.0, 1, 0.0, 0);
    for (i = 0; i < 70000; ++i) {
        if (sim_cl_step_tick(&g_cl1) != 0) {
            nans++;
        }
        sim_cl_get_telemetry(&g_cl1, &tel);
        if (tel.rpm < rpm_ac_dip) {
            rpm_ac_dip = tel.rpm;
        }
    }
    rpm_ac_rec = tel.rpm;
    etc_ac     = tel.etc_cmd;
    tau_ac     = g_cl1.sock_next.pcv_out.tau_ac_crank_Nm;

    int ok = (nans == 0) &&
             (t_sync_s > 0.0 && t_sync_s < 0.70) &&
             (spark_seen == 1) && (fuel_seen == 1) &&
             (tel.sync_mode == (int32_t)ECU_SYNC_FULL_720) &&
             (rpm_idle_pre >= 750.0 && rpm_idle_pre <= 850.0) &&
             (p_rail_idle > 3.0e5) && (p_oil_idle > 0.8e5) &&
             (lam_pre > 0.85 && lam_pre < 1.15) &&
             (tel.ac_engaged == 1) && (tau_ac > 10.0) &&
             (rpm_ac_dip > 550.0) &&
             (rpm_ac_rec >= 750.0 && rpm_ac_rec <= 850.0) &&
             (etc_ac > etc_pre + 0.015) &&
             (tel.mil_on == 0 && tel.dtc_count == 0 && tel.limp_home == 0);

    printf("  CL5C-1 (Crank-to-Idle) : sync@%.2fs Idle=%.1fRPM(MAP=%.1fkPa Prail=%.2fbar Poil=%.2fbar lam=%.3f) A/C(dip=%.0f->rec=%.1fRPM tau=%.1fNm ETC=%.3f->%.3f) -> %s\n",
           t_sync_s, rpm_idle_pre, map_pre * 1e-3, p_rail_idle * 1e-5, p_oil_idle * 1e-5,
           lam_pre, rpm_ac_dip, rpm_ac_rec, tau_ac, etc_pre, etc_ac,
           ok ? "PASS" : "FAIL");
    return ok;
}

/* ---------- CL5C-2: Harness Fault (CLT Open + TPS1/TPS2 Corr) -> DTC, MIL, Limp ---------- */
static int run_cl5c_2(void)
{
    SimClTelemetry tel_pre, tel_wot_ok, tel_fault, tel_limp, tel_clr;
    double ff_rpm_fault;
    int dtc_clt_ok, dtc_tps_ok;
    int i;

    if (sim_cl_init(&g_cl1, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, 99ULL) != 0) {
        printf("  CL5C-2 INIT FAIL\n");
        return 0;
    }

    /* Crank to self-sustained idle */
    for (i = 0; i < 15000; ++i) {
        double rpm_cur = g_cl1.sock_next.omega_crank * (30.0 / CORE_PI);
        int crank_on = (g_cl1.clk.time_s < 0.75 &&
                        !(g_cl1.sock_next.ecu_fnd_out.sync_mode == ECU_SYNC_FULL_720 && rpm_cur > 480.0)) ? 1 : 0;
        sim_cl_set_controls(&g_cl1, 1, crank_on, 0.0, 0, 0.0, 0);
        sim_cl_step_tick(&g_cl1);
    }
    sim_cl_set_controls(&g_cl1, 1, 0, 0.0, 0, 0.0, 0);
    sim_cl_step_duration(&g_cl1, 1.5);
    sim_cl_get_telemetry(&g_cl1, &tel_pre);

    /* Brief WOT baseline before faults -> must exceed limp limits (>25% ETC, >2600 RPM) */
    sim_cl_set_controls(&g_cl1, 1, 0, 0.85, 0, 0.0, 0);
    sim_cl_step_duration(&g_cl1, 0.6);
    sim_cl_get_telemetry(&g_cl1, &tel_wot_ok);

    /* Return to idle momentarily, then inject WIRE_FAULT_OPEN on CLT and SHORT_GND on TPS1 */
    sim_cl_set_controls(&g_cl1, 1, 0, 0.0, 0, 0.0, 0);
    sim_cl_step_duration(&g_cl1, 0.5);

    sim_cl_set_harness_sens_fault(&g_cl1, HPIN_CLT,  WIRE_FAULT_OPEN);
    sim_cl_set_harness_sens_fault(&g_cl1, HPIN_TPS1, WIRE_FAULT_SHORT_GND);

    /* Step 0.25 s (25 slow 10ms diag cycles) -> debounce=5 confirms both DTCs + MIL + Limp */
    sim_cl_step_duration(&g_cl1, 0.25);
    sim_cl_get_telemetry(&g_cl1, &tel_fault);
    ff_rpm_fault = g_cl1.ecu_fnd.diag.ff_rpm;
    dtc_clt_ok = (g_cl1.ecu_fnd.diag.status[DTC_CLT_RANGE] == DTC_ST_CONFIRMED);
    dtc_tps_ok = (g_cl1.ecu_fnd.diag.status[DTC_TPS_CORR]  == DTC_ST_CONFIRMED);

    /* Apply 100% pedal under Limp-Home derate for 1.5 s: verify ETC <= 0.25 and RPM capped <= 2550 */
    sim_cl_set_controls(&g_cl1, 1, 0, 1.0, 0, 0.0, 0);
    sim_cl_step_duration(&g_cl1, 1.5);
    sim_cl_get_telemetry(&g_cl1, &tel_limp);

    /* Restore harness wires & clear DTCs -> verify recovery */
    sim_cl_set_harness_sens_fault(&g_cl1, HPIN_CLT,  WIRE_FAULT_NONE);
    sim_cl_set_harness_sens_fault(&g_cl1, HPIN_TPS1, WIRE_FAULT_NONE);
    sim_cl_set_controls(&g_cl1, 1, 0, 0.0, 0, 0.0, 0);
    sim_cl_step_duration(&g_cl1, 0.20);
    sim_cl_clear_dtcs(&g_cl1);
    sim_cl_step_duration(&g_cl1, 0.20);
    sim_cl_get_telemetry(&g_cl1, &tel_clr);

    int ok = (tel_pre.mil_on == 0 && tel_pre.dtc_count == 0 && tel_pre.limp_home == 0) &&
             (tel_wot_ok.etc_cmd > 0.75 && tel_wot_ok.rpm > 2800.0) &&
             dtc_clt_ok && dtc_tps_ok &&
             (tel_fault.mil_on == 1) && (tel_fault.dtc_count == 2) && (tel_fault.limp_home == 1) &&
             (ff_rpm_fault > 500.0) &&
             (tel_limp.limp_home == 1) &&
             (tel_limp.etc_cmd <= 0.2501) &&
             (tel_limp.rpm <= 2600.0) &&
             (tel_clr.mil_on == 0 && tel_clr.dtc_count == 0 && tel_clr.limp_home == 0);

    printf("  CL5C-2 (Harness/DTC)   : Pre(MIL=%d WOT=%.0fRPM) Fault(DTC=%d CLT=%d TPS=%d MIL=%d Limp=%d FF=%.0fRPM) Derate(ETC=%.2f RPM=%.0f) Clr(MIL=%d) -> %s\n",
           tel_pre.mil_on, tel_wot_ok.rpm, tel_fault.dtc_count, dtc_clt_ok, dtc_tps_ok,
           tel_fault.mil_on, tel_fault.limp_home, ff_rpm_fault,
           tel_limp.etc_cmd, tel_limp.rpm, tel_clr.mil_on,
           ok ? "PASS" : "FAIL");
    return ok;
}

/* ---------- CL5C-3: Bit-Identical Determinism (2.0 s Trajectory, SHA-256 + Raw Diff) ---------- */
static void run_determinism_traj(SimClosedLoop *cl, uint64_t seed, char hex_out[65], SimClTelemetry *final_tel)
{
    ClSha256 sha;
    int frame;

    sim_cl_init(cl, LAYOUT_I4, ECUC_ENG_SI_GASOLINE, 358.15, seed);
    sim_cl_reset(cl, seed);
    cl_sha256_init(&sha);

    /* 200 x 10ms frames = 2.000 s (40,000 ticks @ 50 us) */
    for (frame = 0; frame < 200; ++frame) {
        double t = cl->clk.time_s;
        int crank_on = (t < 0.70) ? 1 : 0;
        double pedal = (t < 1.20) ? 0.0 : ((t < 1.60) ? 0.35 : 0.0);
        int ac_on    = (t >= 1.50) ? 1 : 0;
        SimClTelemetry tel;

        sim_cl_set_controls(cl, 1, crank_on, pedal, ac_on, 0.0, 0);
        sim_cl_step_duration(cl, 0.010);
        sim_cl_get_telemetry(cl, &tel);
        cl_sha256_update(&sha, &tel, sizeof(tel));
    }
    sim_cl_get_telemetry(cl, final_tel);
    cl_sha256_update(&sha, cl, sizeof(*cl));
    cl_sha256_final_hex(&sha, hex_out);
}

static int run_cl5c_3(void)
{
    char sha_a[65], sha_b[65], sha_c[65];
    SimClTelemetry tel_a, tel_b, tel_c;
    int mem_diff_ab, mem_diff_ac;

    run_determinism_traj(&g_cl1, 42ULL, sha_a, &tel_a);
    run_determinism_traj(&g_cl2, 42ULL, sha_b, &tel_b);
    mem_diff_ab = memcmp(&g_cl1, &g_cl2, sizeof(SimClosedLoop));

    /* Also test reset-and-replay on the same instance g_cl1 */
    run_determinism_traj(&g_cl1, 42ULL, sha_c, &tel_c);
    mem_diff_ac = memcmp(&g_cl1, &g_cl2, sizeof(SimClosedLoop));

    int clock_ok = (g_cl1.clk.tick == 40000ULL) &&
                   (g_cl1.clk.cnt_fast == 40000ULL) &&
                   (g_cl1.clk.cnt_med  == 2000ULL) &&
                   (g_cl1.clk.cnt_slow == 200ULL);

    int ok = clock_ok &&
             (strcmp(sha_a, sha_b) == 0) &&
             (strcmp(sha_a, sha_c) == 0) &&
             (mem_diff_ab == 0) && (mem_diff_ac == 0) &&
             (tel_a.rpm == tel_b.rpm) && (tel_a.rpm > 600.0);

    printf("  CL5C-3 (Determinism)   : ticks=%" PRIu64 " (f=%" PRIu64 "/m=%" PRIu64 "/s=%" PRIu64 ") RPM=%.4f memcmp=(%d,%d) sha256=%.16s... -> %s\n",
           g_cl1.clk.tick, g_cl1.clk.cnt_fast, g_cl1.clk.cnt_med, g_cl1.clk.cnt_slow,
           tel_a.rpm, mem_diff_ab, mem_diff_ac, sha_a, ok ? "PASS" : "FAIL");
    return ok;
}

int main(void)
{
    int p1, p2, p3, all_ok;

    printf("=== Phase 5C Full Closed-Loop System Integration Verification ===\n");
    p1 = run_cl5c_1();
    p2 = run_cl5c_2();
    p3 = run_cl5c_3();
    all_ok = p1 && p2 && p3;

    printf("Phase 5C Summary: CL5C-1=%s CL5C-2=%s CL5C-3=%s | OVERALL: %s\n",
           p1 ? "PASS" : "FAIL",
           p2 ? "PASS" : "FAIL",
           p3 ? "PASS" : "FAIL",
           all_ok ? "PASS" : "FAIL");
    return all_ok ? 0 : 1;
}
