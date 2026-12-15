import assert from 'node:assert/strict';
import fs from 'node:fs';
import { spawn } from 'node:child_process';
import createEngineCore from '../web/engine_core.mjs';
import { createNativeWsModule } from '../web/ws_bridge.js';
import { PhysicsPoseMapper } from '../web/geom_physics_mapper.js';
import {
  PhysicsStateBuffer,
  TWO_PI,
  FOUR_PI,
  SIM_EVT,
  wrapAngle,
  interpAngleWrapSafe,
} from '../web/physics_state_buffer.js';
import { ENGINE_PROFILE_POD_SIZE, loadEngineSpecSafe } from '../web/engine_spec_loader.js';

const PORT = 18092;
const BIN  = process.argv[2] || '/tmp/engine_ws_server';

function sleep(ms) {
  return new Promise((r) => setTimeout(r, ms));
}

async function waitUntil(pred, timeoutMs = 4000, pollMs = 15, label = 'condition') {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    if (pred()) return;
    await sleep(pollMs);
  }
  throw new Error(`Timeout waiting for: ${label}`);
}

function stepWasmSeconds(m, seconds) {
  const dtFrame = 1.0 / 60.0;
  let rem = seconds;
  while (rem > 1e-9) {
    const f = Math.min(dtFrame, rem);
    m._wasm_cl_step_scope_frame(f);
    rem -= f;
  }
}

function readPoseF64(m) {
  const ptr = m._wasm_get_pose_ptr();
  const n = m._wasm_get_n_cyl();
  const s = m._wasm_get_pose_stride();
  return new Float64Array(m.HEAPF64.buffer, ptr, n * s);
}

async function main() {
  console.log('=== M3 Canonical State Contract, SIM5 v2 & Layer 5 StateBuffer E2E ===');

  // -------------------------------------------------------------------------
  // M3-E2E-1: Pure Layer 5 PhysicsStateBuffer Unit Invariants & [0, 4*pi) Seam
  // -------------------------------------------------------------------------
  {
    const buf = new PhysicsStateBuffer();

    // Verify 64-bit tick crossing above 2^32 boundary & monotonic enforcement
    assert.equal(buf.pushSnapshot({
      tickU64: 0xFFFFFFFFn,
      simTimeS: 1.0,
      nCyl: 4,
      thetaCrank: FOUR_PI - 0.1,
      camInRad: TWO_PI - 0.05,
      flywheelRad: TWO_PI - 0.1,
      rpm: 1200,
      pistonY: [0.18, 0.10, 0.10, 0.18],
      valveInLift: [0.001, 0.0, 0.0, 0.002],
      mountY: -0.002,
      mountRollZ: 0.01,
    }), true);

    assert.equal(buf.pushSnapshot({
      tickU64: 0x100000005n,
      simTimeS: 1.02,
      nCyl: 4,
      thetaCrank: 0.2,
      camInRad: 0.1,
      flywheelRad: 0.2,
      rpm: 1200,
      pistonY: [0.22, 0.14, 0.14, 0.22],
      valveInLift: [0.005, 0.0, 0.0, 0.006],
      mountY: 0.002,
      mountRollZ: 0.02,
    }), true);

    assert.equal(buf.curr.tickHi, 1);
    assert.equal(buf.curr.tickLo, 5);

    // Reject backwards tick & time + reject NaN / non-SI
    assert.equal(buf.pushSnapshot({ tickU64: 0x100000004n, simTimeS: 1.03, thetaCrank: 0.3 }), false);
    assert.equal(buf.pushSnapshot({ tickU64: 0x100000006n, simTimeS: 1.01, thetaCrank: 0.3 }), false);
    assert.equal(buf.pushSnapshot({ tickU64: 0x100000006n, simTimeS: 1.03, thetaCrank: Number.NaN }), false);
    assert.equal(buf.pushSnapshot({ tickU64: 0x100000006n, simTimeS: 1.03, thetaCrank: 0.3, pistonY: [Number.POSITIVE_INFINITY, 0, 0, 0] }), false);
    assert.ok(buf.monotonicRejectCount === 2 && buf.unitRejectCount === 2);

    // Wrap-safe [0, 4*pi) seam interpolation across alpha = 0, 0.25, 0.5, 0.75, 1.0
    const alphas = [0.0, 0.25, 0.5, 0.75, 1.0];
    let prevAngle = null;
    for (const a of alphas) {
      const s = buf.sampleInterpolated(a);
      assert.ok(s.thetaCrank >= 0.0 && s.thetaCrank < FOUR_PI, `thetaCrank out of [0,4pi): ${s.thetaCrank}`);
      assert.ok(s.camInRad >= 0.0 && s.camInRad < TWO_PI, `camInRad out of [0,2pi): ${s.camInRad}`);
      assert.ok(s.flywheelRad >= 0.0 && s.flywheelRad < TWO_PI, `flywheelRad out of [0,2pi): ${s.flywheelRad}`);

      const expected = wrapAngle((FOUR_PI - 0.1) + a * 0.3, FOUR_PI);
      assert.ok(Math.abs(s.thetaCrank - expected) < 1e-12, `seam mismatch @ ${a}: got=${s.thetaCrank} exp=${expected}`);
      if (prevAngle !== null) {
        // Shortest forward step over 4*pi seam must always be +0.075 rad (never backward!)
        const forwardStep = wrapAngle(s.thetaCrank - prevAngle, FOUR_PI);
        assert.ok(Math.abs(forwardStep - 0.075) < 1e-12, `backward seam jump @ ${a}: step=${forwardStep}`);
      }
      prevAngle = s.thetaCrank;

      // Verify linear position interpolation
      assert.ok(Math.abs(s.pistonY[0] - (0.18 + a * 0.04)) < 1e-12);
      assert.ok(Math.abs(s.valveInLift[0] - (0.001 + a * 0.004)) < 1e-12);
      assert.ok(Math.abs(s.mountY - (-0.002 + a * 0.004)) < 1e-12);
      assert.ok(Math.abs(s.mountRollZ - (0.01 + a * 0.01)) < 1e-12);
    }

    // Check direct helper edge cases
    assert.ok(Math.abs(interpAngleWrapSafe(FOUR_PI - 0.1, 0.2, 0.5, FOUR_PI) - 0.05) < 1e-12);
    assert.ok(Math.abs(interpAngleWrapSafe(TWO_PI - 0.1, 0.1, 0.5, TWO_PI) - 0.0) < 1e-12);
    console.log('  M3-E2E-1 (Layer 5 Wrap [0,4pi) & Validation): PASS (seam step=+0.0750 rad, 0 backward jumps)');
  }

  // -------------------------------------------------------------------------
  // M3-E2E-2: SIM5 v2 Binary Streaming + Native WS vs WASM Contract Parity
  // -------------------------------------------------------------------------
  const srv = spawn(BIN, [String(PORT), 'web'], { stdio: ['ignore', 'pipe', 'pipe'] });
  let wsMod = null;
  try {
    let up = false;
    for (let i = 0; i < 60; i++) {
      try {
        const res = await fetch(`http://127.0.0.1:${PORT}/`);
        if (res.ok) { up = true; break; }
      } catch (_) {}
      await sleep(50);
    }
    assert.ok(up, 'Native WS HTTP endpoint failed to boot');

    // Check raw WebSocket SIM5 v2 header directly BEFORE opening wsMod (single g_ws_fd slot)
    const rawHeaderOk = await new Promise((resolve) => {
      const sock = new WebSocket(`ws://127.0.0.1:${PORT}/ws`);
      sock.binaryType = 'arraybuffer';
      const to = setTimeout(() => { try { sock.close(); } catch (_) {} resolve(false); }, 2000);
      sock.onmessage = (ev) => {
        if (!(ev.data instanceof ArrayBuffer) || ev.data.byteLength < 1936) return;
        const u32 = new Uint32Array(ev.data, 0, 20);
        clearTimeout(to);
        try { sock.close(); } catch (_) {}
        resolve(u32[0] === 0x53494D35 && u32[1] === 2 && u32[8] === 8);
      };
    });
    assert.equal(rawHeaderOk, true, 'Raw WS SIM5 frame must have magic=SIM5 version=2 pstride=8 and len>=1936');
    await sleep(60);

    const wasmMod = await createEngineCore();
    wsMod = await createNativeWsModule(`ws://127.0.0.1:${PORT}/ws`, 3000);

    // Init & apply identical profile spec on WASM + Native WS, verify EVENT_PROFILE_APPLIED
    const specRaw = fs.readFileSync('profiles/i4_20l_si_turbo.json', 'utf8');
    const loaded = loadEngineSpecSafe(specRaw);
    assert.equal(loaded.ok, true);

    new Uint8Array(wasmMod.HEAPF64.buffer, wasmMod._wasm_get_profile_pod_ptr(), ENGINE_PROFILE_POD_SIZE).set(loaded.podBytes);
    assert.equal(wasmMod._wasm_apply_profile_pod_seed(42), 0);

    const wsBuf = new PhysicsStateBuffer();
    const wsEvents = [];
    wsBuf.subscribeEvents((ev) => wsEvents.push({ type: ev.type, code: ev.code, flags: ev.flags }));

    const wasmBuf = new PhysicsStateBuffer();
    const wasmEvents = [];
    wasmBuf.subscribeEvents((ev) => wasmEvents.push({ type: ev.type, code: ev.code, flags: ev.flags }));

    // Clear initial events from boot on WS, then apply profile POD and check EVENT_PROFILE_APPLIED
    wsMod._wasm_clear_events();
    new Uint8Array(wsMod.HEAPF64.buffer, wsMod._wasm_get_profile_pod_ptr(), ENGINE_PROFILE_POD_SIZE).set(loaded.podBytes);
    const ack = await wsMod._ws_apply_profile_pod(42);
    assert.equal(ack.rc, 0);
    await sleep(120);

    wasmBuf.ingestFromBridge(wasmMod, readPoseF64(wasmMod), 0.016);
    wsBuf.ingestFromBridge(wsMod, readPoseF64(wsMod), 0.016);
    assert.ok(wasmEvents.some((e) => e.type === SIM_EVT.PROFILE_APPLIED), 'WASM missing EVENT_PROFILE_APPLIED');
    assert.ok(wsEvents.some((e) => e.type === SIM_EVT.PROFILE_APPLIED), 'Native WS missing EVENT_PROFILE_APPLIED');

    // Crank & run both backends, verify SYNC_TRANS event, 64-bit tick, prevPose, currPose
    wasmMod._wasm_cl_set_controls(1, 1, 0.08, 0, 0.0, 0);
    wsMod._wasm_cl_set_controls(1, 1, 0.08, 0, 0.0, 0);
    stepWasmSeconds(wasmMod, 0.55);
    await waitUntil(() => wsMod._wasm_get_sync_state() === 2 && wsMod._wasm_get_rpm() > 450, 3500, 20, 'WS sync lock');

    wasmBuf.ingestFromBridge(wasmMod, readPoseF64(wasmMod), 0.016);
    wsBuf.ingestFromBridge(wsMod, readPoseF64(wsMod), 0.016);

    assert.ok(wasmEvents.some((e) => e.type === SIM_EVT.SYNC_TRANS && e.flags === 1), 'WASM missing SYNC_LOCK');
    assert.ok(wsEvents.some((e) => e.type === SIM_EVT.SYNC_TRANS && e.flags === 1), 'Native WS missing SYNC_LOCK');
    assert.ok(wsBuf.curr.tickU64 > 0n && wsBuf.prev.tickU64 <= wsBuf.curr.tickU64);
    assert.ok(wsBuf.curr.simTimeS >= wsBuf.prev.simTimeS && wsBuf.prev.simTimeS >= 0);
    assert.ok(wsMod._wasm_get_prev_pose_f32_ptr() > 0 && wasmMod._wasm_get_prev_pose_f32_ptr() > 0);
    assert.notEqual(wsBuf.curr.thetaCrankRaw, wsBuf.prev.thetaCrankRaw, 'prevPose and currPose must differ after multi-tick WS frame');

    // Verify Layer 4 HPIN_RAIL_P harness fault propagates through SIL sensor getter on BOTH WASM & WS
    wasmMod._wasm_sil_set_fault(4, 1); // SOCK_FAULT_OPEN -> HPIN_RAIL_P
    stepWasmSeconds(wasmMod, 0.05);
    wsMod._wasm_sil_set_fault(4, 1);
    await waitUntil(() => wsMod._wasm_sil_get_sensor_v(4) < 0.1, 2000, 20, 'WS HPIN_RAIL_P open voltage drop');
    assert.ok(wasmMod._wasm_sil_get_sensor_v(4) < 0.1 && wsMod._wasm_sil_get_sensor_v(4) < 0.1);
    wasmMod._wasm_sil_set_fault(4, 0);
    wsMod._wasm_sil_set_fault(4, 0);

    // Trigger DTC + clear events on both backends
    wasmMod._wasm_set_harness_sens_fault(3, 1); // TPS1 OPEN -> P2135 + MIL/Limp
    stepWasmSeconds(wasmMod, 0.12);
    wsMod._wasm_set_harness_sens_fault(3, 1);
    await waitUntil(() => wsMod._wasm_get_dtc_count() >= 1, 2500, 20, 'WS DTC latch');
    wasmBuf.ingestFromBridge(wasmMod, readPoseF64(wasmMod), 0.016);
    wsBuf.ingestFromBridge(wsMod, readPoseF64(wsMod), 0.016);
    assert.ok(wasmEvents.some((e) => e.type === SIM_EVT.DTC_TRANS));
    assert.ok(wsEvents.some((e) => e.type === SIM_EVT.MIL_LIMP));

    console.log(`  M3-E2E-2 (SIM5 v2 WS/WASM Parity): ver=2 tick=${wsBuf.curr.tickU64} events(wasm=${wasmEvents.length}/ws=${wsEvents.length}) -> PASS`);

    // -------------------------------------------------------------------------
    // M3-E2E-3: Zero Hot-Path Allocation Benchmark (10,000 frames)
    // -------------------------------------------------------------------------
    const mapper = new PhysicsPoseMapper().configureFromBridge(wasmMod);
    const poseWasm = readPoseF64(wasmMod);
    wasmBuf.ingestFromBridge(wasmMod, poseWasm, 0.016);

    // Warmup past V8 Sparkplug/TurboFan tier so JIT stubs don't pollute heap delta
    for (let i = 0; i < 3000; i++) {
      const smp = wasmBuf.sampleInterpolated((i % 10) * 0.1);
      mapper.updateFromSample(smp);
    }

    const memBefore = process.memoryUsage().heapUsed;
    const t0 = performance.now();
    for (let i = 0; i < 10000; i++) {
      const smp = wasmBuf.sampleInterpolated((i % 100) * 0.01);
      mapper.updateFromSample(smp);
    }
    const dtMs = performance.now() - t0;
    const memDeltaKb = (process.memoryUsage().heapUsed - memBefore) / 1024.0;
    const usPerFrame = (dtMs * 1000.0) / 10000.0;
    assert.ok(usPerFrame < 50.0, `StateBuffer+Mapper too slow: ${usPerFrame.toFixed(2)} us/frame`);
    assert.ok(mapper.maxClosureErrM < 5e-4, `Interpolated chord closure bound exceeded: ${mapper.maxClosureErrM}`);
    mapper.updateFromSample(wasmBuf.sampleInterpolated(1.0));
    assert.ok(mapper.maxClosureErrM < 1e-12, `Exact boundary kinematic closure mismatch: ${mapper.maxClosureErrM}`);
    assert.ok(memDeltaKb < 128.0, `Unexpected hot-path allocation: +${memDeltaKb.toFixed(1)} KB`);

    console.log(`  M3-E2E-3 (10k Zero-Alloc Bench): ${dtMs.toFixed(2)}ms (${usPerFrame.toFixed(2)}us/frame) heapDelta=${memDeltaKb.toFixed(1)}KB err=${mapper.maxClosureErrM.toExponential(2)} -> PASS`);
  } finally {
    if (wsMod && wsMod._ws_close) wsMod._ws_close();
    if (!srv.killed) srv.kill('SIGTERM');
  }
  console.log('M3 State Contract E2E Summary: 3/3 PASS | OVERALL: PASS');
}

main().catch((err) => {
  console.error('M3 State Contract E2E FAIL:', err);
  process.exit(1);
});
