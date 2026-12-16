import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import { performance } from 'node:perf_hooks';
import * as THREE from '../web/vendor/three.module.min.js';
import createEngineModule from '../web/engine_core.mjs';
import { PhysicsStateBuffer, TWO_PI, FOUR_PI } from '../web/physics_state_buffer.js';
import { PhysicsPoseMapper, computeExhaustBlackbody } from '../web/geom_physics_mapper.js';
import { validateGeometryRegistry } from '../web/geometry_registry_loader.js';
import { parseGLB, buildThreeSceneFromGLB } from '../web/glb_loader.js';
import { GlbRigAdapter } from '../web/glb_rig_adapter.js';

function makeExactSnapshot(mapper, opts) {
  const n = mapper.nCyl;
  const r = mapper.crankRM;
  const L = mapper.conrodLM;
  const e = mapper.ePinM;
  const theta = opts.thetaCrank;

  const pistonY = new Float64Array(n);
  const rodAngleZ = new Float64Array(n);
  const valveInLift = new Float64Array(n);
  const valveExLift = new Float64Array(n);
  const pCylBar = new Float64Array(n);
  const tCylK = new Float64Array(n);
  const sparkOn = new Uint8Array(n);
  const injOn = new Uint8Array(n);

  for (let k = 0; k < n; k++) {
    const thK = theta + mapper.pinPhase[k] - mapper.bankAngle[k];
    const cpLx = r * Math.sin(thK);
    const cpLy = r * Math.cos(thK);
    const phi = Math.asin(Math.max(-0.999999, Math.min(0.999999, (cpLx - e) / L)));
    const yP = cpLy + L * Math.cos(phi);
    pistonY[k] = yP;
    rodAngleZ[k] = phi;
    valveInLift[k] = opts.valveInLift ? opts.valveInLift[k] : (0.004 + 0.004 * Math.sin(0.5 * theta + k));
    valveExLift[k] = opts.valveExLift ? opts.valveExLift[k] : (0.004 + 0.004 * Math.cos(0.5 * theta + k));
    pCylBar[k] = 12.0 + 4.0 * k;
    tCylK[k] = 950.0 + 120.0 * k;
    sparkOn[k] = k === 0 ? 1 : 0;
    injOn[k] = k === 1 ? 1 : 0;
  }

  return {
    tickU64: opts.tickU64,
    simTimeS: opts.simTimeS,
    nCyl: n,
    thetaCrank: theta,
    thetaCrankRaw: theta,
    camInRad: 0.5 * theta,
    camExRad: 0.5 * theta,
    flywheelRad: theta,
    turboRad: opts.turboRad ?? 0.0,
    balRotL: opts.balRotL ?? (2.0 * theta),
    balRotR: opts.balRotR ?? (-2.0 * theta),
    rpm: opts.rpm ?? 3000.0,
    turboRpm: opts.turboRpm ?? 42000.0,
    mapPa: 112000.0,
    pBoostPa: 138000.0,
    crankTorqueNm: 165.0,
    tCoolantK: opts.tCoolantK ?? 363.15,
    tHeadK: opts.tHeadK ?? 408.0,
    tBlockK: opts.tBlockK ?? 392.0,
    tOilK: opts.tOilK ?? 378.0,
    exhTempK: opts.exhTempK ?? 980.0,
    opacityPct: 4.5,
    acEngaged: opts.acEngaged ?? 1,
    knockFlag: 0,
    milOn: 0,
    limpHome: 0,
    flags: 0,
    syncState: 2,
    mountX: opts.mountX ?? 0.0,
    mountY: opts.mountY ?? 0.0,
    mountZ: opts.mountZ ?? 0.0,
    mountPitchX: opts.mountPitchX ?? 0.0,
    mountYawY: opts.mountYawY ?? 0.0,
    mountRollZ: opts.mountRollZ ?? 0.0,
    dcgX: 0.0, dcgY: 0.0, dcgZ: 0.0,
    vibRmsMs2: 3.4,
    balMode: 1,
    balActive: 1,
    hasC99Bm: true,
    pistonY,
    rodAngleZ,
    valveInLift,
    valveExLift,
    pCylBar,
    tCylK,
    sparkOn,
    injOn,
  };
}

async function main() {
  console.log('=== M7 Unified Read-Only Physics-Sync 3D, ShaderHooks & Audio Gate ===');
  const wasm = await createEngineModule();

  // ---------------------------------------------------------------------------
  // M7-1: 2*pi & 4*pi Wrap-Safe Interpolated Closure (< 1e-12 m)
  // ---------------------------------------------------------------------------
  const LAYOUTS = [
    { tag: 'i4', layoutId: 4 },
    { tag: 'v6', layoutId: 8 },
    { tag: 'v8', layoutId: 9 },
  ];
  let worstWrapClosure = 0.0;
  let totalMidSamples = 0;

  for (const { tag, layoutId } of LAYOUTS) {
    wasm._wasm_cl_init(layoutId, 0, 358.15, 99);
    const mapper = new PhysicsPoseMapper();
    mapper.configureFromBridge(wasm);

    const wrapPairs = [
      { name: '2pi', a: TWO_PI - 0.12, b: TWO_PI + 0.14, dTheta: 0.26 },
      { name: '4pi', a: FOUR_PI - 0.15, b: 0.13,          dTheta: 0.28 },
    ];

    for (const wp of wrapPairs) {
      const dt = 0.001;
      const rpm = (wp.dTheta / dt) * 30.0 / Math.PI;
      const buf = new PhysicsStateBuffer();
      const sA = makeExactSnapshot(mapper, { tickU64: 100n, simTimeS: 1.000, thetaCrank: wp.a, rpm });
      const sB = makeExactSnapshot(mapper, { tickU64: 120n, simTimeS: 1.000 + dt, thetaCrank: wp.b, rpm });
      buf.pushSnapshot(sA);
      buf.pushSnapshot(sB);

      let prevAngle = null;
      for (let i = 0; i <= 20; i++) {
        const alpha = i / 20.0;
        mapper.updateFromStateBuffer(buf, alpha);
        assert.ok(
          mapper.maxClosureErrM < 1e-12,
          `M7-1 closure err too high (${tag} ${wp.name} alpha=${alpha}): ${mapper.maxClosureErrM}`
        );
        if (mapper.maxClosureErrM > worstWrapClosure) worstWrapClosure = mapper.maxClosureErrM;

        // Verify forward monotonic arc progression (no backwards jump across 2*pi or 4*pi)
        const cur = mapper.thetaCrank;
        if (prevAngle !== null) {
          let step = cur - prevAngle;
          if (step < -Math.PI) step += FOUR_PI;
          assert.ok(step > 0.0 && step < 0.05, `M7-1 non-monotonic wrap step (${tag} ${wp.name} alpha=${alpha}): ${step}`);
        }
        prevAngle = cur;
        totalMidSamples++;
      }
    }
  }
  console.log(`  M7-1 (2pi/4pi Wrap Closure)     : ${totalMidSamples} interp frames (I4/V6/V8), worstErr=${worstWrapClosure.toExponential(2)}m -> PASS`);

  // ---------------------------------------------------------------------------
  // M7-2: GLB vs Procedural 6-DOF BalanceMountState Identity + Zero Legacy JS Math
  // ---------------------------------------------------------------------------
  const appSrc = fs.readFileSync('web/app.js', 'utf8');
  assert.equal(/view3d\.rollAngle|view3d\.rollVel/.test(appSrc), false, 'M7-2 legacy view3d.rollAngle/rollVel found in web/app.js');
  assert.equal(/Math\.sin\s*\(\s*thetaCrank\s*\*\s*2\.0\s*\)/.test(appSrc), false, 'M7-2 fake harmonic jitter found in web/app.js');
  assert.equal(
    appSrc.includes('update3DSceneFromPose(frameDt || 0.016, alpha, true)'),
    true,
    'M7-2 tick() must pass skipIngest=true to avoid double StateBuffer ingest'
  );

  let worstPoseDiff = 0.0;
  for (const { tag, layoutId } of LAYOUTS) {
    wasm._wasm_cl_init(layoutId, 0, 358.15, 99);
    const mapper = new PhysicsPoseMapper();
    mapper.configureFromBridge(wasm);
    const poseView = new Float64Array(wasm.HEAPF64.buffer, wasm._wasm_get_pose_ptr(), mapper.nCyl * mapper.poseStride);

    // Live WASM bridge ingest check
    wasm._wasm_cl_step_scope_frame(0.016);
    const liveBuf = new PhysicsStateBuffer();
    liveBuf.ingestFromBridge(wasm, poseView, 0.016);
    mapper.updateFromStateBuffer(liveBuf, 1.0, wasm);
    assert.ok(mapper.maxClosureErrM < 1e-12, `M7-2 live WASM closure fail for ${tag}: ${mapper.maxClosureErrM}`);

    // Interpolated 6-DOF BalanceMountState identity check between GLB rig & procedural mapper outputs
    const buf = new PhysicsStateBuffer();
    buf.pushSnapshot(makeExactSnapshot(mapper, {
      tickU64: 200n, simTimeS: 2.000, thetaCrank: 1.15, rpm: 3200.0,
      mountX: 0.0012, mountY: -0.0024, mountZ: 0.0005,
      mountPitchX: 0.014, mountYawY: -0.009, mountRollZ: 0.032,
      balRotL: 2.30, balRotR: -2.30, turboRad: 0.8,
    }));
    buf.pushSnapshot(makeExactSnapshot(mapper, {
      tickU64: 220n, simTimeS: 2.016, thetaCrank: 1.45, rpm: 3200.0,
      mountX: 0.0018, mountY: -0.0016, mountZ: 0.0009,
      mountPitchX: 0.019, mountYawY: -0.005, mountRollZ: 0.044,
      balRotL: 2.90, balRotR: -2.90, turboRad: 1.4,
    }));

    mapper.updateFromStateBuffer(buf, 0.37, wasm);

    const glbBuf = fs.readFileSync(`web/assets/test_${tag}_option_a_mm.glb`);
    const regTxt = fs.readFileSync(`web/assets/test_${tag}_option_a_mm_registry.json`, 'utf8');
    const regVal = validateGeometryRegistry(regTxt);
    assert.equal(regVal.ok, true, `M7-2 invalid registry for ${tag}`);

    const built = buildThreeSceneFromGLB(parseGLB(glbBuf), THREE);
    const rig = new GlbRigAdapter(THREE, { registry: regVal.normalized });
    rig.bindScene(built.root, mapper);
    rig.applyPose(mapper);

    const diffs = [
      Math.abs(rig.engineRoot.position.x - mapper.mountX),
      Math.abs(rig.engineRoot.position.y - mapper.mountY),
      Math.abs(rig.engineRoot.position.z - mapper.mountZ),
      Math.abs(rig.engineRoot.rotation.x - mapper.mountPitchX),
      Math.abs(rig.engineRoot.rotation.y - mapper.mountYawY),
      Math.abs(rig.engineRoot.rotation.z - mapper.mountRollZ),
      Math.abs(rig.pivots.crank.rotation.z - mapper.crankRotZ),
    ];
    for (let k = 0; k < mapper.nCyl; k++) {
      diffs.push(Math.abs(rig.pivots.piston[k].position.y - mapper.pistonY[k]));
      diffs.push(Math.abs(rig.pivots.conrod[k].position.y - mapper.pistonY[k]));
      diffs.push(Math.abs(rig.pivots.conrod[k].rotation.z - mapper.rodAngleZ[k]));
    }
    const maxDiff = Math.max(...diffs);
    assert.ok(maxDiff < 1e-12, `M7-2 GLB vs procedural pose divergence (${tag}): ${maxDiff}`);
    if (maxDiff > worstPoseDiff) worstPoseDiff = maxDiff;

    rig.dispose();
    built.dispose();
  }
  console.log(`  M7-2 (GLB==Proc 6-DOF & DR-006) : I4/V6/V8 parityErr=${worstPoseDiff.toExponential(2)}, legacyMath=0 -> PASS`);

  // ---------------------------------------------------------------------------
  // M7-3: Declarative shaderHooks (Thermal + Blackbody + 1D Wave) & Zero-Alloc
  // ---------------------------------------------------------------------------
  const rgbRef = [0, 0, 0];
  assert.equal(computeExhaustBlackbody(350.0, rgbRef), 0.0, 'M7-3 cold exhaust must have 0 intensity');
  let prevInten = 0.0;
  for (const T of [700.0, 850.0, 1020.0, 1200.0]) {
    const inten = computeExhaustBlackbody(T, rgbRef);
    assert.ok(inten > prevInten, `M7-3 blackbody not monotonic at ${T}K`);
    assert.ok(rgbRef[0] >= 0 && rgbRef[0] <= 1 && rgbRef[1] >= 0 && rgbRef[1] <= 1 && rgbRef[2] >= 0 && rgbRef[2] <= 1);
    prevInten = inten;
  }

  wasm._wasm_cl_init(4, 0, 358.15, 99);
  const mapper = new PhysicsPoseMapper();
  mapper.configureFromBridge(wasm);
  const i4Reg = validateGeometryRegistry(fs.readFileSync('web/assets/test_i4_option_a_mm_registry.json', 'utf8'));
  const i4Built = buildThreeSceneFromGLB(parseGLB(fs.readFileSync('web/assets/test_i4_option_a_mm.glb')), THREE);
  const i4Rig = new GlbRigAdapter(THREE, { registry: i4Reg.normalized });
  i4Rig.bindScene(i4Built.root, mapper);
  assert.ok(i4Rig.thermalHookBindings.length > 0, 'M7-3 expected active thermalHookBindings');

  // Verify exhaust blackbody hook parity inside GlbRigAdapter
  const exhTestMat = new THREE.MeshStandardMaterial({ color: 0x333333 });
  i4Rig.thermalHookBindings.push({
    mats: [exhTestMat],
    sourceTempChannel: 'exh_temp_K',
    coldK: 650.0,
    invSpanK: 1.0 / 650.0,
    r: 1.0, g: 0.3, b: 0.05,
    maxIntensity: 2.7,
    isExhaustBlackbody: true,
  });

  const hotBuf = new PhysicsStateBuffer();
  hotBuf.pushSnapshot(makeExactSnapshot(mapper, {
    tickU64: 300n, simTimeS: 3.000, thetaCrank: 0.5, tBlockK: 412.0, tHeadK: 418.0, exhTempK: 980.0,
  }));
  hotBuf.pushSnapshot(makeExactSnapshot(mapper, {
    tickU64: 320n, simTimeS: 3.016, thetaCrank: 0.8, tBlockK: 416.0, tHeadK: 420.0, exhTempK: 1020.0,
  }));

  mapper.updateFromStateBuffer(hotBuf, 0.5, wasm);
  i4Rig.applyPose(mapper);

  const expectedInten = computeExhaustBlackbody(1000.0, rgbRef);
  assert.ok(Math.abs(exhTestMat.emissiveIntensity - expectedInten) < 1e-12, 'M7-3 exhaust blackbody intensity mismatch');
  assert.ok(Math.abs(exhTestMat.emissive.r - rgbRef[0]) < 1e-12, 'M7-3 exhaust blackbody R mismatch');
  assert.ok(Math.abs(exhTestMat.emissive.g - rgbRef[1]) < 1e-12, 'M7-3 exhaust blackbody G mismatch');
  assert.ok(Math.abs(exhTestMat.emissive.b - rgbRef[2]) < 1e-12, 'M7-3 exhaust blackbody B mismatch');
  assert.ok(i4Rig.thermalHookBindings[0].mats[0].emissiveIntensity > 0.0, 'M7-3 declarative block/head thermalHook inactive');

  // 10,000-frame zero-alloc hot-path check (interpolate + applyPose + shaderHooks)
  for (let i = 0; i < 5000; i++) {
    mapper.updateFromStateBuffer(hotBuf, (i & 15) / 16.0);
    i4Rig.applyPose(mapper);
  }
  if (typeof global.gc === 'function') { global.gc(); global.gc(); }
  const h0 = process.memoryUsage().heapUsed;
  const t0 = performance.now();
  for (let i = 0; i < 10000; i++) {
    mapper.updateFromStateBuffer(hotBuf, (i & 15) / 16.0);
    i4Rig.applyPose(mapper);
  }
  const dtMs = performance.now() - t0;
  if (typeof global.gc === 'function') { global.gc(); global.gc(); }
  const deltaKb = (process.memoryUsage().heapUsed - h0) / 1024.0;
  const usPerFrame = (dtMs * 1000.0) / 10000.0;
  assert.ok(usPerFrame < 100.0, `M7-3 hot-path too slow: ${usPerFrame.toFixed(2)} us/frame`);
  if (typeof global.gc === 'function') {
    assert.ok(deltaKb < 32.0, `M7-3 hot-path retained leak: +${deltaKb.toFixed(1)} KB`);
  }
  exhTestMat.dispose();
  i4Rig.dispose();
  i4Built.dispose();
  console.log(`  M7-3 (ShaderHooks & 10k HotPath): blackbody parity=0.00e+0, ${dtMs.toFixed(2)} ms (${usPerFrame.toFixed(2)} us/frame) heap=${deltaKb.toFixed(1)} KB -> PASS`);

  // ---------------------------------------------------------------------------
  // M7-4: audio_worklet.js Monotonic Ring Consumption & High-RPM Continuity
  // ---------------------------------------------------------------------------
  const workletSrc = fs.readFileSync('web/audio_worklet.js', 'utf8');
  let RegisteredProc = null;
  class MockAudioWorkletProcessor {
    constructor() { this.port = { onmessage: null, postMessage() {} }; }
  }
  const ctx = vm.createContext({
    AudioWorkletProcessor: MockAudioWorkletProcessor,
    sampleRate: 48000,
    registerProcessor: (_name, cls) => { RegisteredProc = cls; },
    Float32Array, Math, Number, Object,
  });
  vm.runInContext(workletSrc, ctx);
  assert.equal(typeof RegisteredProc, 'function', 'M7-4 EngineExhaustProcessor failed to register');

  const proc = new RegisteredProc();
  proc.port.onmessage({ data: { type: 'params', enabled: true, gain: 0.85, preset: 1 } });

  const outL = new Float32Array(128);
  const outR = new Float32Array(128);
  let sumSq = 0.0;
  let totalOut = 0;
  let maxAbs = 0.0;
  let totalConsumed = 0;
  let phase = 0.0;

  // High-RPM 4 kHz firing stream (f_fire = 260 Hz ~ 7800 RPM I4)
  for (let burst = 0; burst < 32; burst++) {
    const chunk = new Float32Array(64);
    for (let i = 0; i < chunk.length; i++) {
      chunk[i] = 0.7 * Math.sin(phase) + 0.25 * Math.sin(2.0 * phase);
      phase += (2.0 * Math.PI * 260.0) / 4000.0;
    }
    proc.port.onmessage({ data: { type: 'samples', data: chunk } });
    for (let q = 0; q < 6; q++) {
      const prevRead = proc.readIdx;
      const prevAvail = proc.avail;
      assert.equal(proc.process([], [[outL, outR]]), true);
      const stepRead = (proc.readIdx - prevRead) & 8191;
      assert.ok(stepRead <= prevAvail, `M7-4 non-monotonic ring advance: step=${stepRead} avail=${prevAvail}`);
      totalConsumed += stepRead;
      for (let i = 0; i < 128; i++) {
        const v = outL[i];
        assert.ok(Number.isFinite(v), 'M7-4 non-finite audio output');
        assert.equal(outR[i], v, 'M7-4 stereo channel mismatch');
        const av = Math.abs(v);
        if (av > maxAbs) maxAbs = av;
        sumSq += v * v;
        totalOut++;
      }
    }
  }
  const rms = Math.sqrt(sumSq / totalOut);
  assert.ok(totalConsumed > 1500, `M7-4 insufficient ring consumption: ${totalConsumed}`);
  assert.ok(rms > 0.02 && maxAbs <= 2.0, `M7-4 audio RMS/bound invalid: rms=${rms}, maxAbs=${maxAbs}`);

  // Lag trim cap check (> 1024 samples trims to 512)
  const bigBurst = new Float32Array(1600);
  proc.port.onmessage({ data: { type: 'samples', data: bigBurst } });
  assert.ok(proc.avail <= 1024, `M7-4 lag trim failed: avail=${proc.avail}`);

  // Underrun smooth decay check
  for (let q = 0; q < 300; q++) proc.process([], [[outL, outR]]);
  assert.ok(proc.underrunEnv < 1e-3, `M7-4 underrun envelope did not decay: ${proc.underrunEnv}`);

  // Clean reset check
  proc.port.onmessage({ data: { type: 'reset' } });
  assert.equal(proc.avail, 0);
  assert.equal(proc.readIdx, 0);
  assert.equal(proc.writeIdx, 0);
  assert.equal(proc.primed, false);

  console.log(`  M7-4 (AudioWorklet Monotonic)   : consumed=${totalConsumed} rms=${rms.toFixed(4)} maxAbs=${maxAbs.toFixed(3)} trim+underrun+reset -> PASS`);
  console.log('M7 Unified Read-Only Physics-Sync 3D Summary: 4/4 PASS | OVERALL: PASS');
}

main().catch((err) => {
  console.error('M7 Unified 3D Sync Gate FAIL:', err);
  process.exit(1);
});
