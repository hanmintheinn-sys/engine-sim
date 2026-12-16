import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { performance } from 'node:perf_hooks';
import createEngineModule from '../web/engine_core.mjs';
import { createNativeWsModule } from '../web/ws_bridge.js';
import {
  DeterministicReplayController,
  TelemetryRingBuffer,
  validateReplayFile,
  compareCheckpoints,
  syncReplayStateFromModule,
} from '../web/telemetry_recorder.js';

const SERVER_BIN = process.argv[2] || '/tmp/engine_ws_server';
const PORT = 18988;

async function waitForServer(url, retries = 40) {
  for (let i = 0; i < retries; i++) {
    try {
      const mod = await createNativeWsModule(url, 800);
      return mod;
    } catch {
      await new Promise((r) => setTimeout(r, 100));
    }
  }
  throw new Error(`Native WS server did not start on ${url}`);
}

async function stepWsTicks(wsMod, nTicks) {
  wsMod._wasm_cl_step_ticks(nTicks >>> 0);
  return await wsMod._ws_replay_sync(30000);
}

async function main() {
  console.log('=== M8 Multi-Rate Synchronization, Telemetry Recorder & Deterministic Replay E2E ===');
  const wasm = await createEngineModule();

  // ---------------------------------------------------------------------------
  // M8-1: Parameterized MasterClock 1D Divider + WASM Digest Repeatability
  // ---------------------------------------------------------------------------
  wasm._wasm_cl_init(4, 0, 358.15, 77);
  assert.equal(wasm._wasm_cl_get_1d_divider(), 2, 'M8-1 default div_1d must be 2 (100 us)');
  assert.equal(wasm._wasm_cl_set_1d_divider(0) !== 0, true, 'M8-1 div_1d=0 must be rejected');
  assert.equal(wasm._wasm_cl_set_1d_divider(4), 0, 'M8-1 div_1d=4 must succeed');
  assert.equal(wasm._wasm_cl_get_1d_divider(), 4, 'M8-1 div_1d readback mismatch');
  wasm._wasm_cl_set_1d_euler(1);
  wasm._wasm_cl_set_controls(1, 1, 0.15, 0, 0.0, 0);
  wasm._wasm_cl_step_ticks(2000);
  const d1 = await syncReplayStateFromModule(wasm);

  wasm._wasm_cl_init(4, 0, 358.15, 77);
  wasm._wasm_cl_set_1d_divider(4);
  wasm._wasm_cl_set_1d_euler(1);
  wasm._wasm_cl_set_controls(1, 1, 0.15, 0, 0.0, 0);
  wasm._wasm_cl_step_ticks(2000);
  const d2 = await syncReplayStateFromModule(wasm);
  assert.equal(d1.liveDigest.sha256, d2.liveDigest.sha256, 'M8-1 WASM digest not repeatable');
  assert.equal(d1.liveDigest.fnv64, d2.liveDigest.fnv64, 'M8-1 WASM fnv64 not repeatable');
  console.log(`  M8-1 (1D Divider & WASM Digest) : div=2->4, sha256=${d1.liveDigest.sha256.slice(0, 16)}.. -> PASS`);

  // ---------------------------------------------------------------------------
  // M8-2: 30-Second Transient Sweep in Native ARM64 WS -> Bit-Identical WASM Replay
  //   600,000 ticks @ 50 us/tick = 30.000 s, 30 checkpoints (every 1.0 s = 20,000 ticks)
  //   Includes: starter crank, throttle chirp, gear/load change, A/C load,
  //             wire fault injection (TPS1 open -> DTC), fault heal & DTC clear
  // ---------------------------------------------------------------------------
  const srv = spawn(SERVER_BIN, [String(PORT)], { stdio: 'ignore' });
  let wsMod = null;
  let recordedDoc = null;
  try {
    wsMod = await waitForServer(`ws://127.0.0.1:${PORT}/ws`);
    wsMod._ws_set_paused(1);
    await wsMod._ws_replay_sync(10000);

    const tRec0 = performance.now();
    const recCtrl = new DeterministicReplayController(4096);
    await recCtrl.startRecording(wsMod, {
      layoutId: 4,      // I4
      engType: 0,       // SI Gasoline
      initTempK: 358.15,
      seed: 1337,
      div1d: 2,         // default 100 us
      enable1dEuler: 0,
      checkpointIntervalTicks: 20000, // every 1.0 s -> 30 checkpoints
      initialControls: {
        keyRun: true,
        keyCrank: true,
        pedal: 0.06,
        acClutch: false,
        dynoTorqueNm: 0.0,
        clutchEngaged: false,
      },
    });
    await wsMod._ws_replay_sync(10000);

    // 0.0s -> 1.0s: Starter cranking
    let sync = await stepWsTicks(wsMod, 20000);
    recCtrl.sampleTelemetryIfRecording(wsMod);
    assert.equal(sync.liveDigest.tick_u64, '20000');

    // 1.0s -> 3.0s: Release starter, warm idle + clutch engaged
    wsMod._wasm_cl_set_controls(1, 0, 0.03, 0, 5.0, 1);
    sync = await stepWsTicks(wsMod, 40000);
    recCtrl.sampleTelemetryIfRecording(wsMod);
    assert.equal(sync.liveDigest.tick_u64, '60000');

    // 3.0s -> 6.0s: Throttle chirp ramp up
    wsMod._wasm_cl_set_controls(1, 0, 0.55, 0, 25.0, 1);
    sync = await stepWsTicks(wsMod, 60000);
    recCtrl.sampleTelemetryIfRecording(wsMod);

    // 6.0s -> 10.0s: High-load throttle chirp peak (gear/load change)
    wsMod._wasm_cl_set_controls(1, 0, 0.85, 0, 65.0, 1);
    sync = await stepWsTicks(wsMod, 80000);
    recCtrl.sampleTelemetryIfRecording(wsMod);

    // 10.0s -> 14.0s: Gear upshift load + A/C clutch ON
    wsMod._wasm_cl_set_controls(1, 0, 0.42, 1, 90.0, 1);
    sync = await stepWsTicks(wsMod, 80000);
    recCtrl.sampleTelemetryIfRecording(wsMod);

    // 14.0s -> 18.0s: Inject TPS1 open wire fault (triggers DTC + MIL/Limp)
    wsMod._wasm_set_harness_sens_fault(3, 1);
    sync = await stepWsTicks(wsMod, 80000);
    recCtrl.sampleTelemetryIfRecording(wsMod);
    const dtcDuringFault = wsMod._wasm_cl_get_dtc_count();
    assert.ok(dtcDuringFault >= 1, `M8-2 expected DTC latch during TPS1 open fault, got ${dtcDuringFault}`);

    // 18.0s -> 20.0s: Heal wire fault
    wsMod._wasm_set_harness_sens_fault(3, 0);
    sync = await stepWsTicks(wsMod, 40000);
    recCtrl.sampleTelemetryIfRecording(wsMod);

    // 20.0s -> 25.0s: Clear DTCs + mid-load sweep
    wsMod._wasm_clear_dtcs();
    wsMod._wasm_cl_set_controls(1, 0, 0.65, 0, 45.0, 1);
    sync = await stepWsTicks(wsMod, 100000);
    recCtrl.sampleTelemetryIfRecording(wsMod);

    // 25.0s -> 30.0s: Coast-down back to idle
    wsMod._wasm_cl_set_controls(1, 0, 0.05, 0, 10.0, 1);
    sync = await stepWsTicks(wsMod, 100000);
    recCtrl.sampleTelemetryIfRecording(wsMod);

    recordedDoc = await recCtrl.stopRecording(wsMod);
    const wsEndRpm = wsMod._wasm_get_rpm();
    const wsEndMap = wsMod._wasm_cl_get_map_pa();
    const tRecMs = performance.now() - tRec0;

    assert.equal(recordedDoc.endTickU64, '600000', `M8-2 expected 600000 ticks (30s), got ${recordedDoc.endTickU64}`);
    assert.equal(recordedDoc.checkpoints.length, 30, `M8-2 expected 30 checkpoints, got ${recordedDoc.checkpoints.length}`);
    assert.ok(recordedDoc.cmdLog.length >= 9, `M8-2 expected >= 9 recorded commands, got ${recordedDoc.cmdLog.length}`);

    // Validate exported .hmreplay.json schema
    const jsonText = JSON.stringify(recordedDoc);
    const val = validateReplayFile(jsonText);
    assert.equal(val.ok, true, `M8-2 exported .hmreplay.json schema invalid: ${val.errors.join('; ')}`);

    // Replay the EXACT Native WS command log inside Emscripten WASM
    const tRep0 = performance.now();
    const wasmReplay = new DeterministicReplayController(4096);
    await wasmReplay.prepareReplay(wasm, jsonText);
    wasm._wasm_cl_step_to_tick(600000, 0);
    const verifyRes = await wasmReplay.verifyLiveAgainstReplay(wasm);
    const tRepMs = performance.now() - tRep0;

    assert.equal(verifyRes.ok, true, `M8-2 WASM replay mismatch: ${JSON.stringify(verifyRes.firstMismatch)}`);
    assert.equal(verifyRes.matched, 30, `M8-2 expected 30/30 SHA-256 checkpoint matches, got ${verifyRes.matched}`);
    assert.equal(verifyRes.liveHash, recordedDoc.sha256, 'M8-2 final SHA-256 mismatch between Native ARM64 WS and WASM');

    const rpmDiff = Math.abs(wasm._wasm_get_rpm() - wsEndRpm);
    const mapDiff = Math.abs(wasm._wasm_cl_get_map_pa() - wsEndMap);
    assert.equal(rpmDiff, 0.0, `M8-2 final RPM diff != 0.0: ${rpmDiff}`);
    assert.equal(mapDiff, 0.0, `M8-2 final MAP diff != 0.0: ${mapDiff}`);

    console.log(
      `  M8-2 (30s WS->WASM SHA-256)     : 600k ticks (30.0s), cmds=${recordedDoc.cmdLog.length}, ` +
      `ckpts=30/30 MATCH, diff=0.0, ws=${(tRecMs / 1000).toFixed(2)}s wasm=${(tRepMs / 1000).toFixed(2)}s ` +
      `sha256=${recordedDoc.sha256.slice(0, 16)}.. -> PASS`
    );

    // -------------------------------------------------------------------------
    // M8-3: Telemetry CSV/JSON, Time-Scrubbing & Tampered Checkpoint Detection
    // -------------------------------------------------------------------------
    const csv = recCtrl.ring.toCSV();
    const csvLines = csv.trim().split('\n');
    assert.equal(csvLines.length, 1 + recCtrl.ring.count, 'M8-3 CSV row count mismatch');
    assert.ok(csvLines[0].startsWith('tick_u64,sim_time_s,rpm,'), 'M8-3 CSV header invalid');
    const jsonObj = recCtrl.ring.toJSONObject();
    assert.equal(jsonObj.count, recCtrl.ring.count, 'M8-3 JSON telemetry count mismatch');

    // Bounded ring wrap verification
    const smallRing = new TelemetryRingBuffer(16);
    for (let i = 0; i < 40; i++) {
      smallRing.pushSample(BigInt(i * 100), i * 0.005, 900 + i, 50, 100, 1.0, 5, 360, 380, 370, 650, 20, 14.1, 0, 0);
    }
    assert.equal(smallRing.count, 16);
    assert.equal(smallRing.dropped, 24);

    // Time-scrub to t = 15.0 s (tick 300,000) -> 15 checkpoints matched
    const scrubRes = await wasmReplay.scrubToTick(wasm, 300000n);
    assert.equal(scrubRes.ok, true, 'M8-3 time-scrub to tick 300000 failed verification');
    assert.equal(scrubRes.matched, 15, `M8-3 expected 15 checkpoints at t=15.0s, got ${scrubRes.matched}`);

    // Tamper detection: corrupt checkpoint #10 SHA-256 and assert MISMATCH at tick 200000
    const tamperedDoc = JSON.parse(jsonText);
    const origHash = tamperedDoc.checkpoints[9].sha256;
    tamperedDoc.checkpoints[9].sha256 = (origHash[0] === 'a' ? 'b' : 'a') + origHash.slice(1);
    const tamperCmp = compareCheckpoints(tamperedDoc.checkpoints, verifyRes.synced.checkpoints);
    assert.equal(tamperCmp.ok, false, 'M8-3 tampered checkpoint must be rejected');
    assert.equal(tamperCmp.firstMismatch.tick_u64, '200000', 'M8-3 wrong tamper tick detected');

    // Negative schema rejection
    const badSchema = validateReplayFile({ schemaVersion: 'bad.v0', cmdLog: 'nope' });
    assert.equal(badSchema.ok, false, 'M8-3 invalid schema must be rejected');

    console.log(
      `  M8-3 (CSV/Scrub/Tamper Guard)   : csvRows=${csvLines.length - 1}, ringWrap=40->16, ` +
      `scrub@15s=15/15 MATCH, tamper@200k=DETECTED -> PASS`
    );
  } finally {
    if (wsMod && wsMod._ws_close) wsMod._ws_close();
    if (!srv.killed) srv.kill('SIGTERM');
  }

  console.log('M8 Multi-Rate Sync & Deterministic Replay Summary: 3/3 PASS | OVERALL: PASS');
}

main().catch((err) => {
  console.error('M8 Replay Determinism E2E FAIL:', err);
  process.exit(1);
});
