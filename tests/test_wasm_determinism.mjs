import assert from 'node:assert/strict';
import crypto from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import createEngineCore from '../web/engine_core.mjs';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const ROOT_DIR = path.resolve(__dirname, '..');

const LAYOUT_I4 = 4;
const ECU_MODE_SI_PFI = 0;
const SEED_E5 = 99;
const DT_FIXED = 0.00025;
const SIM_WARN_SAFE_BOOT = 1 << 16;
const ECU_SYNC_NONE = 0;
const ECU_SYNC_FULL_720 = 2;
const SIM_ERR_NAN = 1 << 24;

function ulpDiff64(a, b) {
    if (Object.is(a, b)) return 0n;
    if (Number.isNaN(a) || Number.isNaN(b)) return BigInt(Number.MAX_SAFE_INTEGER);
    const buf = new ArrayBuffer(16);
    const dv = new DataView(buf);
    dv.setFloat64(0, a, true);
    dv.setFloat64(8, b, true);
    let ia = dv.getBigInt64(0, true);
    let ib = dv.getBigInt64(8, true);
    if (ia < 0n) ia = (0x8000000000000000n - ia) * -1n;
    if (ib < 0n) ib = (0x8000000000000000n - ib) * -1n;
    const d = ia - ib;
    return d < 0n ? -d : d;
}

function relDiff(a, b) {
    if (a === b) return 0.0;
    const denom = Math.max(Math.abs(a), Math.abs(b), 1e-30);
    return Math.abs(a - b) / denom;
}

function checkSafeBoot(wasm) {
    const rc = wasm._wasm_sim_init(LAYOUT_I4, ECU_MODE_SI_PFI, SEED_E5);
    assert.equal(rc, 0, 'wasm_sim_init should return 0');
    assert.equal(wasm._wasm_get_n_cyl(), 4, 'LAYOUT_I4 should have 4 cylinders');
    assert.equal(wasm._wasm_get_rpm(), 0.0, 'Initial RPM at Safe-Boot must be 0.0');
    assert.notEqual((wasm._wasm_get_flags() >>> 0) & SIM_WARN_SAFE_BOOT, 0, 'Initial flags must include SIM_WARN_SAFE_BOOT');

    let safeBootOk = true;
    for (let i = 0; i < 40; i++) {
        const stepRc = wasm._wasm_sim_step_fixed(DT_FIXED);
        assert.equal(stepRc, 0, `Safe-Boot step ${i} returned non-zero`);
        const rpm = wasm._wasm_get_rpm();
        const flags = wasm._wasm_get_flags() >>> 0;
        const sync = wasm._wasm_get_sync_state();
        const inj = wasm._wasm_get_inj_pulse_s();
        const dwell = wasm._wasm_get_ign_dwell_s();
        const etc = wasm._wasm_get_etc_duty();
        const wg = wasm._wasm_get_wg_duty();

        if (
            Math.abs(rpm) >= 5.0 ||
            (flags & SIM_WARN_SAFE_BOOT) === 0 ||
            sync !== ECU_SYNC_NONE ||
            inj !== 0.0 ||
            dwell !== 0.0 ||
            etc !== 0.0 ||
            wg !== 0.0
        ) {
            safeBootOk = false;
        }
    }
    assert.equal(safeBootOk, true, 'Safe-Boot OFF verification failed');
    return safeBootOk;
}

function runE5Scenario(wasm, frameHz) {
    const frameDt = 1.0 / frameHz;
    const T_total = 5.0;
    const sha = crypto.createHash('sha256');

    wasm._wasm_sim_reset(SEED_E5);

    const traceRingPtr = wasm._wasm_get_trace_ring_ptr();
    const traceRingCap = wasm._wasm_get_trace_ring_cap();
    const traceSamples = [];
    let nanFlagged = false;

    const t0 = process.hrtime.bigint();

    while (wasm._wasm_get_wall_time() < T_total - 1e-12) {
        const tCur = wasm._wasm_get_wall_time();
        const fdt = (tCur + frameDt > T_total) ? (T_total - tCur) : frameDt;
        const t = wasm._wasm_get_sim_time();

        const starterOn = (t < 0.80) ? 1 : 0;
        let pedal = 0.0;
        let brakeNm = 0.0;
        let visc = 0.0;
        if (t < 1.8) {
            pedal = 0.0;
            brakeNm = 0.0;
            visc = 0.0;
        } else if (t < 3.0) {
            pedal = 0.0;
            brakeNm = 10.0;
            visc = 0.0;
        } else {
            pedal = 0.75;
            brakeNm = 15.0;
            visc = 0.0006;
        }
        wasm._wasm_sim_set_controls(1, starterOn, pedal, brakeNm, visc, 1.60);

        const prevSteps = wasm._wasm_get_n_steps() >>> 0;
        const executed = wasm._wasm_sim_step_frame(fdt, DT_FIXED);
        const curSteps = wasm._wasm_get_n_steps() >>> 0;
        assert.equal(curSteps - prevSteps, executed, 'step_frame count mismatch');

        if ((wasm._wasm_get_flags() >>> 0) & SIM_ERR_NAN) {
            nanFlagged = true;
        }

        const latestIdx = wasm._wasm_get_trace_latest_idx();
        for (let s = prevSteps + 1; s <= curSteps; s++) {
            if (s % 200 === 0) {
                const back = curSteps - s;
                assert.ok(back < traceRingCap, 'ring buffer overrun inside single frame');
                const slot = ((latestIdx - back) % traceRingCap + traceRingCap) % traceRingCap;
                const byteOff = traceRingPtr + slot * 16 * 8;
                const bytes = new Uint8Array(wasm.HEAPF64.buffer, byteOff, 16 * 8);
                sha.update(bytes);
                traceSamples.push(Array.from(new Float64Array(wasm.HEAPF64.buffer, byteOff, 16)));
            }
        }
    }

    const t1 = process.hrtime.bigint();

    const lastPtr = wasm._wasm_get_trace_ptr();
    const lastBytes = new Uint8Array(wasm.HEAPF64.buffer, lastPtr, 16 * 8);
    sha.update(lastBytes);
    const lastTrace = Array.from(new Float64Array(wasm.HEAPF64.buffer, lastPtr, 16));
    traceSamples.push(lastTrace);

    wasm._wasm_pack_pose_f32();
    const nCyl = wasm._wasm_get_n_cyl();
    const pose64 = new Float64Array(wasm.HEAPF64.buffer, wasm._wasm_get_pose_ptr(), nCyl * 8);
    const pose32 = new Float32Array(wasm.HEAPF32.buffer, wasm._wasm_get_pose_f32_ptr(), nCyl * 8);
    for (let i = 0; i < nCyl * 8; i++) {
        assert.equal(Number.isFinite(pose64[i]), true, `pose64[${i}] non-finite`);
        assert.equal(pose32[i], Math.fround(pose64[i]), `pose32[${i}] float32 mirror mismatch`);
    }

    const steps = wasm._wasm_get_n_steps() >>> 0;
    const elapsedS = Number(t1 - t0) / 1e9;
    const usPerStep = (elapsedS * 1e6) / steps;
    const rtFactor = elapsedS > 0 ? 5.0 / elapsedS : 0;

    return {
        frameHz,
        steps,
        nanFlagged,
        syncState: wasm._wasm_get_sync_state(),
        finalRpm: wasm._wasm_get_rpm(),
        sha256: sha.digest('hex'),
        lastTrace,
        traceSamples,
        elapsedS,
        usPerStep,
        rtFactor,
    };
}

function getNativeTraceReferenceIfNeeded() {
    const cSrc = `
#include <stdio.h>
#include "sim_orchestrator.h"
static SimState g_sim;
int main(void) {
    double dt_fixed = 0.00025, frame_dt = 1.0 / 60.0, T_total = 5.0;
    double tr[16];
    int i;
    sim_init(&g_sim, LAYOUT_I4, ECU_MODE_SI_PFI, 99ULL);
    sim_reset(&g_sim, 99ULL);
    g_sim.ecu.enabled = 1;
    while ((g_sim.t_wall + g_sim.t_comp) < T_total - 1.0e-12) {
        double fdt = frame_dt, t_cur = g_sim.t_wall + g_sim.t_comp;
        if (t_cur + fdt > T_total) fdt = T_total - t_cur;
        double t_next = g_sim.t_wall + fdt;
        g_sim.t_comp += (fabs(g_sim.t_wall) >= fabs(fdt))
            ? (g_sim.t_wall - t_next) + fdt : (fdt - t_next) + g_sim.t_wall;
        g_sim.t_wall = t_next;
        double t_target = g_sim.t_wall + g_sim.t_comp;
        while (g_sim.t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed) {
            double t = g_sim.t_sim;
            g_sim.starter_on = (t < 0.80) ? 1 : 0;
            if (t < 1.8) { g_sim.app_pedal = 0.0; g_sim.dyno_brake_Nm = 0.0; g_sim.dyno_visc = 0.0; }
            else if (t < 3.0) { g_sim.app_pedal = 0.0; g_sim.dyno_brake_Nm = 10.0; g_sim.dyno_visc = 0.0; }
            else { g_sim.app_pedal = 0.75; g_sim.dyno_brake_Nm = 15.0; g_sim.dyno_visc = 0.0006; }
            sim_step_fixed(&g_sim, dt_fixed);
        }
    }
    sim_pack_trace16(&g_sim, tr);
    for (i = 0; i < 16; ++i) printf("%.17g%s", tr[i], (i == 15) ? "\\n" : ",");
    return 0;
}
`;
    const coreObjs = [
        'core_pipe1d.o', 'core_thermo.o', 'core_comb.o', 'core_ht.o',
        'core_cyl0d.o', 'core_turbo.o', 'core_valve_kin.o', 'core_kin.o',
        'core_ecu.o', 'core_env_clock.o', 'core_trigger_wheel.o',
        'core_flywheel_starter.o', 'core_pulley_damper.o', 'core_timing_drive.o',
        'core_elec_power.o', 'core_elec_signal.o', 'core_ignition.o',
        'core_fuel_delivery.o', 'core_combustion.o', 'core_intake_air.o',
        'core_exhaust_turbo.o', 'core_piston_ring.o', 'core_pcv_ac.o',
        'core_oil.o', 'core_oil_circuit.o', 'core_bearing.o',
        'core_cooling.o', 'core_block_head.o', 'core_balance_mount.o', 'core_smoke_emissions.o',
        'core_harness.o', 'core_ecu_foundation.o', 'core_ecu_control.o',
        'core_engine_profile.o', 'sim_orchestrator.o',
    ].map((f) => path.join(ROOT_DIR, 'build', f));

    if (!coreObjs.every((p) => fs.existsSync(p))) {
        return null;
    }

    const tmpBin = '/tmp/e5_native_ref_probe';
    execFileSync(
        'gcc',
        ['-O2', '-std=c99', '-fno-fast-math', '-ffp-contract=off', '-fexcess-precision=standard',
            '-I', path.join(ROOT_DIR, 'src'), '-x', 'c', '-', '-x', 'none', ...coreObjs, '-lm', '-o', tmpBin],
        { input: cSrc, stdio: ['pipe', 'pipe', 'pipe'] }
    );
    const out = execFileSync(tmpBin, [], { encoding: 'utf8' }).trim();
    fs.rmSync(tmpBin, { force: true });
    return out.split(',').map(Number);
}

async function main() {
    const nativeJsonPath = path.join(ROOT_DIR, 'verification', 'e_results_c99.json');
    const nativeResults = JSON.parse(fs.readFileSync(nativeJsonPath, 'utf8'));
    const nativeE5 = nativeResults.E5;

    const wasm = await createEngineCore();

    const safeBootOk = checkSafeBoot(wasm);
    const run60a = runE5Scenario(wasm, 60.0);
    const run60b = runE5Scenario(wasm, 60.0);
    const run30 = runE5Scenario(wasm, 30.0);

    assert.equal(run60a.nanFlagged, false, 'WASM 60Hz run1 flagged NaN');
    assert.equal(run60b.nanFlagged, false, 'WASM 60Hz run2 flagged NaN');
    assert.equal(run30.nanFlagged, false, 'WASM 30Hz run flagged NaN');
    assert.equal(run60a.steps, 20000, 'Expected 20000 steps in 60Hz run');
    assert.equal(run30.steps, 20000, 'Expected 20000 steps in 30Hz run');
    assert.equal(run60a.syncState, ECU_SYNC_FULL_720, 'Expected ECU_SYNC_FULL_720');
    assert.ok(run60a.finalRpm > 1500.0, `Expected final RPM > 1500, got ${run60a.finalRpm}`);

    let maxDiffRepeat = 0.0;
    let maxDiff30_60 = 0.0;
    for (let s = 0; s < run60a.traceSamples.length; s++) {
        for (let i = 0; i < 16; i++) {
            maxDiffRepeat = Math.max(maxDiffRepeat, Math.abs(run60a.traceSamples[s][i] - run60b.traceSamples[s][i]));
            maxDiff30_60 = Math.max(maxDiff30_60, Math.abs(run60a.traceSamples[s][i] - run30.traceSamples[s][i]));
        }
    }

    assert.equal(maxDiffRepeat, 0.0, `Repeat WASM run max_diff expected 0.0, got ${maxDiffRepeat}`);
    assert.equal(maxDiff30_60, 0.0, `30/60Hz WASM max_diff expected 0.0, got ${maxDiff30_60}`);
    assert.equal(run60a.sha256, run60b.sha256, 'Repeat WASM SHA-256 mismatch');
    assert.equal(run60a.sha256, run30.sha256, '30Hz vs 60Hz WASM SHA-256 mismatch');

    const exactHashMatch = (run60a.sha256 === nativeE5.sha256);
    let maxUlpState = 0n;
    let maxUlpAll = 0n;
    let stateMaxRelDiff = 0.0;
    let allMaxRelDiff = 0.0;
    let rpmRelDiff = relDiff(run60a.finalRpm, nativeE5.final_rpm);
    let nativeCompareNote = 'exact SHA-256 bit-identical';

    if (!exactHashMatch) {
        const nativeTrace = getNativeTraceReferenceIfNeeded();
        if (nativeTrace) {
            /* Channels [0..10, 12..15] are integrated states/flows/RPM; col[11] is instantaneous tau_gas_total */
            const stateCols = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 14, 15];
            for (let i = 0; i < 16; i++) {
                const u = ulpDiff64(run60a.lastTrace[i], nativeTrace[i]);
                const rd = relDiff(run60a.lastTrace[i], nativeTrace[i]);
                if (u > maxUlpAll) maxUlpAll = u;
                if (rd > allMaxRelDiff) allMaxRelDiff = rd;
                if (stateCols.includes(i)) {
                    if (u > maxUlpState) maxUlpState = u;
                    if (rd > stateMaxRelDiff) stateMaxRelDiff = rd;
                }
            }
            rpmRelDiff = relDiff(run60a.lastTrace[15] * (30.0 / Math.PI), nativeTrace[15] * (30.0 / Math.PI));
            nativeCompareNote =
                `glibc-vs-musl libm ULP delta (state_max_ulp=${maxUlpState}, state_max_rel=${stateMaxRelDiff.toExponential(3)}, ` +
                `tau_gas_rel=${relDiff(run60a.lastTrace[11], nativeTrace[11]).toExponential(3)}, all16_max_ulp=${maxUlpAll})`;
        } else {
            stateMaxRelDiff = rpmRelDiff;
            allMaxRelDiff = rpmRelDiff;
            nativeCompareNote = `native JSON RPM rel_diff=${rpmRelDiff.toExponential(3)} (build/*.o unavailable for full trace)`;
        }
        assert.ok(
            stateMaxRelDiff <= 1e-12,
            `Cross-platform Native-vs-WASM state rel diff ${stateMaxRelDiff} exceeded 1e-12`
        );
        assert.ok(
            rpmRelDiff <= 1e-12,
            `Cross-platform Native-vs-WASM RPM rel diff ${rpmRelDiff} exceeded 1e-12`
        );
        assert.ok(
            allMaxRelDiff <= 1e-10,
            `Cross-platform Native-vs-WASM full trace rel diff ${allMaxRelDiff} exceeded 1e-10`
        );
    }

    console.log('=== WASM E5 Determinism & Performance Gate ===');
    console.log(`  Safe-Boot OFF        : ${safeBootOk ? 'PASS' : 'FAIL'} (rpm@t0=0, |rpm|<5 over 40 steps, SIM_WARN_SAFE_BOOT=1, sync=0)`);
    console.log(`  WASM 60Hz SHA-256    : ${run60a.sha256}`);
    console.log(`  WASM Repeat SHA-256  : ${run60b.sha256} (max_diff=${maxDiffRepeat.toFixed(1)})`);
    console.log(`  WASM 30Hz SHA-256    : ${run30.sha256} (max_diff=${maxDiff30_60.toFixed(1)})`);
    console.log(`  Native C99 SHA-256   : ${nativeE5.sha256}`);
    console.log(`  Native vs WASM       : ${exactHashMatch ? 'EXACT BIT-IDENTICAL' : nativeCompareNote}`);
    console.log(`  WASM Final RPM       : ${run60a.finalRpm.toFixed(6)} (Native JSON: ${nativeE5.final_rpm}, rpm_rel_diff=${rpmRelDiff.toExponential(3)})`);
    console.log(`  WASM Timing (20k)    : ${run60a.elapsedS.toFixed(4)} s (${run60a.usPerStep.toFixed(3)} us/step, ${run60a.rtFactor.toFixed(2)}x RT)`);
    console.log(`  Native C99 Timing    : ${nativeE5.elapsed_s.toFixed(6)} s (${nativeE5.us_per_step_c99.toFixed(3)} us/step, ${nativeE5.rt_factor_c99.toFixed(2)}x RT)`);
    console.log('WASM Determinism Gate: PASS');
}

main().catch((err) => {
    console.error('WASM Determinism Gate: FAIL', err);
    process.exit(1);
});
