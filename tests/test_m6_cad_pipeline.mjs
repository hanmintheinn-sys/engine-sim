import assert from 'node:assert/strict';
import fs from 'node:fs';
import { execFileSync } from 'node:child_process';
import { performance } from 'node:perf_hooks';
import * as THREE from '../web/vendor/three.module.min.js';
import createEngineModule from '../web/engine_core.mjs';
import { PhysicsPoseMapper } from '../web/geom_physics_mapper.js';
import { validateGeometryRegistry, validateBasisMatrixSO3 } from '../web/geometry_registry_loader.js';
import { parseGLB, buildThreeSceneFromGLB, verifyGlbSha256 } from '../web/glb_loader.js';
import { GlbRigAdapter } from '../web/glb_rig_adapter.js';

const FIXTURES = [
  { tag: 'i4',     layoutId: 4,    nCyl: 4 },
  { tag: 'v6',     layoutId: 8,    nCyl: 6 },
  { tag: 'v8',     layoutId: 9,    nCyl: 8 },
  { tag: 'boxer4', layoutId: null, nCyl: 4 },
];

function configureBoxer4Mapper(mapper) {
  const deg = Math.PI / 180.0;
  const pitch = 0.113;
  const banks = [90.0, -90.0, 90.0, -90.0];
  const pins  = [0.0, 180.0, 180.0, 0.0];
  const zs    = [-1.5 * pitch, -0.5 * pitch, 0.5 * pitch, 1.5 * pitch];

  mapper.nCyl = 4;
  mapper.crankRM = 0.075 * 0.5;
  mapper.conrodLM = 0.130;
  mapper.ePinM = 0.001;
  mapper.mountX = mapper.mountY = mapper.mountZ = 0;
  mapper.mountPitchX = mapper.mountYawY = mapper.mountRollZ = 0;

  for (let k = 0; k < 4; k++) {
    const b = banks[k] * deg;
    const p = pins[k] * deg;
    mapper.bankAngle[k] = b;
    mapper.bankCos[k] = Math.cos(b);
    mapper.bankSin[k] = Math.sin(b);
    mapper.pinPhase[k] = p;
    mapper.zPos[k] = zs[k];

    const th0 = p - b;
    const cpX0 = mapper.crankRM * Math.sin(th0);
    const cpY0 = mapper.crankRM * Math.cos(th0);
    const phi0 = Math.asin((cpX0 - mapper.ePinM) / mapper.conrodLM);
    const yP0  = cpY0 + mapper.conrodLM * Math.cos(phi0);
    mapper.restPistonY[k] = yP0;
    mapper.restRodAngleZ[k] = phi0;
    mapper.pistonY[k] = yP0;
    mapper.rodAngleZ[k] = phi0;
    mapper.valveInLift[k] = 0;
    mapper.valveExLift[k] = 0;
  }
}

function sweep720AndCheckClosure(mapper, rig, steps = 72) {
  let maxErr = 0.0;
  let bank0MinX = Infinity, bank1MaxX = -Infinity;
  const r = mapper.crankRM;
  const L = mapper.conrodLM;
  const e = mapper.ePinM;

  for (let s = 0; s <= steps; s++) {
    const theta = (s * 4.0 * Math.PI) / steps;
    mapper.thetaCrank = theta;
    mapper.crankRotZ = -theta;
    mapper.flywheelRotZ = -theta;
    mapper.camRotZ = -0.5 * theta;

    let stepErr = 0.0;
    for (let k = 0; k < mapper.nCyl; k++) {
      const thK = theta + mapper.pinPhase[k] - mapper.bankAngle[k];
      const cpLx = r * Math.sin(thK);
      const cpLy = r * Math.cos(thK);
      const phi = Math.asin((cpLx - e) / L);
      const yP = cpLy + L * Math.cos(phi);
      mapper.pistonY[k] = yP;
      mapper.rodAngleZ[k] = phi;
      mapper.valveInLift[k] = Math.max(0, Math.sin(theta * 0.5 + k)) * 0.009;
      mapper.valveExLift[k] = Math.max(0, Math.cos(theta * 0.5 + k)) * 0.009;
      stepErr = mapper._computeCylJoints(k, theta, yP, phi, stepErr);
    }
    if (stepErr > maxErr) maxErr = stepErr;
    mapper.maxClosureErrM = stepErr;
    rig.applyPose(mapper);

    if (mapper.nCyl === 4 && Math.abs(Math.abs(mapper.bankAngle[0]) - Math.PI * 0.5) < 1e-3) {
      if (mapper.wristPinWorldX[0] < bank0MinX) bank0MinX = mapper.wristPinWorldX[0];
      if (mapper.wristPinWorldX[1] > bank1MaxX) bank1MaxX = mapper.wristPinWorldX[1];
    }
  }
  return { maxErr, bank0MinX, bank1MaxX };
}

async function main() {
  console.log('=== M6 End-to-End CAD/GLB Pipeline & Multi-Layout Asset Integration ===');
  const loaded = new Map();

  // M6-1: SHA-256 & Multi-Layout Registry Validation + Tamper Rejection
  let tamperRejected = 0;
  for (const fx of FIXTURES) {
    const glbPath = `web/assets/test_${fx.tag}_option_a_mm.glb`;
    const regPath = `web/assets/test_${fx.tag}_option_a_mm_registry.json`;
    const glbBuf = fs.readFileSync(glbPath);
    const regTxt = fs.readFileSync(regPath, 'utf8');

    const v = validateGeometryRegistry(regTxt);
    assert.equal(v.ok, true, `M6-1 registry invalid for ${fx.tag}: ${v.errors.join('; ')}`);
    const so3 = validateBasisMatrixSO3(v.normalized.coordinateMapping.basisMatrix3x3);
    assert.equal(so3.ok, true, `M6-1 SO(3) invalid for ${fx.tag}`);
    assert.ok(Math.abs(so3.det - 1.0) < 1e-6, `M6-1 det != +1 for ${fx.tag}`);

    const shaOk = verifyGlbSha256(glbBuf, v.normalized.assetMetadata.glbSha256);
    assert.equal(shaOk.ok, true, `M6-1 SHA-256 mismatch for ${fx.tag}`);

    const tampered = Uint8Array.from(glbBuf);
    tampered[Math.min(32, tampered.length - 1)] ^= 0x01;
    const shaBad = verifyGlbSha256(tampered, v.normalized.assetMetadata.glbSha256);
    assert.equal(shaBad.ok, false, `M6-1 failed to reject tampered GLB for ${fx.tag}`);
    tamperRejected++;

    loaded.set(fx.tag, { glbBuf, parsed: parseGLB(glbBuf), registry: v.normalized });
  }
  console.log(`  M6-1 (SHA-256 & 4-Layout Schema): ${FIXTURES.length}/${FIXTURES.length} Option-A det=+1 valid + ${tamperRejected}/${FIXTURES.length} tamper rejected -> PASS`);

  // M6-2: Multi-Layout Zero-Regex Mounting & 720-deg Closure
  const wasm = await createEngineModule();
  let worstClosure = 0.0;
  for (const fx of FIXTURES) {
    const mapper = new PhysicsPoseMapper();
    if (fx.layoutId !== null) {
      wasm._wasm_cl_init(fx.layoutId, 0);
      mapper.configureFromBridge(wasm);
      const pF64 = new Float64Array(wasm.HEAPF64.buffer, wasm._wasm_get_pose_ptr(), mapper.nCyl * mapper.poseStride);
      mapper.updateFromBridge(wasm, pF64, 0.001);
    } else {
      configureBoxer4Mapper(mapper);
    }

    const { parsed, registry } = loaded.get(fx.tag);
    const built = buildThreeSceneFromGLB(parsed, THREE);
    const rig = new GlbRigAdapter(THREE, { registry });
    const rpt = rig.bindScene(built.root, mapper);

    assert.equal(rpt.bindingMode, 'registry', `M6-2 expected registry mode for ${fx.tag}, got ${rpt.bindingMode}`);
    assert.equal((rpt.missingComponents || []).length, 0, `M6-2 missing components for ${fx.tag}: ${JSON.stringify(rpt.missingComponents)}`);
    assert.equal((rpt.conflicts || []).length, 0, `M6-2 conflicts for ${fx.tag}`);
    assert.ok(Math.abs(rpt.coordDet - 1.0) < 1e-6, `M6-2 det != +1 for ${fx.tag}`);
    assert.equal(rpt.cylinders.piston, fx.nCyl, `M6-2 piston count mismatch for ${fx.tag}`);
    assert.equal(rpt.cylinders.conrod, fx.nCyl, `M6-2 conrod count mismatch for ${fx.tag}`);

    const { maxErr, bank0MinX, bank1MaxX } = sweep720AndCheckClosure(mapper, rig, 72);
    assert.ok(maxErr < 1e-12, `M6-2 720-deg closure err too high for ${fx.tag}: ${maxErr}`);
    if (fx.tag === 'boxer4') {
      assert.ok(bank0MinX > 0.05 && bank1MaxX < -0.05, `M6-2 boxer4 opposed banks invalid: b0=${bank0MinX}, b1=${bank1MaxX}`);
    }
    if (maxErr > worstClosure) worstClosure = maxErr;
    rig.dispose();
    built.dispose();
  }
  console.log(`  M6-2 (4-Layout 0-Regex & 720deg): I4+V6+V8+BOXER4 bound, worstClosure=${worstClosure.toExponential(2)}m -> PASS`);

  // M6-3: Repeated Asset Swap & WebGL Disposal Leak Check (12 swaps)
  const scene = new THREE.Scene();
  const activeGpu = new Set();
  const track = (d) => {
    if (!d || typeof d.dispose !== 'function' || d.__m6Tracked) return;
    d.__m6Tracked = true;
    activeGpu.add(d);
    const orig = d.dispose.bind(d);
    d.dispose = () => {
      activeGpu.delete(d);
      return orig();
    };
  };

  let curBuilt = null, curRig = null;
  let swaps = 0;
  for (let cycle = 0; cycle < 3; cycle++) {
    for (const fx of FIXTURES) {
      if (curRig) {
        curRig.dispose();
        assert.equal(curRig.engineRoot.parent, null, 'M6-3 engineRoot still attached after dispose()');
        curRig = null;
      }
      if (curBuilt) {
        curBuilt.dispose();
        curBuilt = null;
      }
      assert.equal(activeGpu.size, 0, `M6-3 leaked ${activeGpu.size} GPU resources before swap #${swaps + 1}`);

      const mapper = new PhysicsPoseMapper();
      if (fx.layoutId !== null) {
        wasm._wasm_cl_init(fx.layoutId, 0);
        mapper.configureFromBridge(wasm);
      } else {
        configureBoxer4Mapper(mapper);
      }
      const { parsed, registry } = loaded.get(fx.tag);
      curBuilt = buildThreeSceneFromGLB(parsed, THREE);
      curRig = new GlbRigAdapter(THREE, { registry });
      curRig.bindScene(curBuilt.root, mapper);
      scene.add(curRig.engineRoot);

      for (const d of curBuilt.disposables) track(d);
      for (const d of curRig._ownedDisposables) track(d);
      track(curRig.waveTex);
      assert.ok(activeGpu.size > 0, 'M6-3 expected active GPU resources after mount');
      swaps++;
    }
  }
  if (curRig) curRig.dispose();
  if (curBuilt) curBuilt.dispose();
  assert.equal(activeGpu.size, 0, `M6-3 leaked ${activeGpu.size} GPU resources after final teardown`);
  assert.equal(scene.children.length, 0, 'M6-3 scene still holds detached rig root');
  console.log(`  M6-3 (12x Swap GPU Disposal)    : ${swaps} swaps (I4->V6->V8->BOXER4 x3), retainedGPU=0 -> PASS`);

  // M6-4: External GLB Package CLI Round-Trip + Hot-Path Zero-Alloc Check
  const tmpReg = '/tmp/m6_packaged_i4_registry.json';
  try {
    execFileSync('python3', [
      'tools/cad_to_glb_pipeline.py', 'package',
      '--glb', 'web/assets/test_i4_option_a_mm.glb',
      '--out-registry', tmpReg,
      '--frame', 'FACTORY_OPTION_A_X_AXIAL',
      '--units', 'mm',
      '--ncyl', '4',
    ], { stdio: 'pipe' });
    execFileSync('python3', [
      'tools/cad_to_glb_pipeline.py', 'verify',
      'web/assets/test_i4_option_a_mm.glb', tmpReg,
    ], { stdio: 'pipe' });

    const pkgTxt = fs.readFileSync(tmpReg, 'utf8');
    const pkgVal = validateGeometryRegistry(pkgTxt);
    assert.equal(pkgVal.ok, true, `M6-4 packaged manifest invalid: ${pkgVal.errors.join('; ')}`);

    const { glbBuf, parsed } = loaded.get('i4');
    assert.equal(verifyGlbSha256(glbBuf, pkgVal.normalized.assetMetadata.glbSha256).ok, true, 'M6-4 packaged SHA-256 mismatch');

    wasm._wasm_cl_init(4, 0);
    const mapper = new PhysicsPoseMapper();
    mapper.configureFromBridge(wasm);
    const pF64 = new Float64Array(wasm.HEAPF64.buffer, wasm._wasm_get_pose_ptr(), mapper.nCyl * mapper.poseStride);
    mapper.updateFromBridge(wasm, pF64, 0.001);

    const built = buildThreeSceneFromGLB(parsed, THREE);
    const rig = new GlbRigAdapter(THREE, { registry: pkgVal.normalized });
    const rpt = rig.bindScene(built.root, mapper);
    assert.equal(rpt.bindingMode, 'registry', 'M6-4 packaged rig did not bind in registry mode');

    for (let i = 0; i < 5000; i++) rig.applyPose(mapper);
    if (typeof global.gc === 'function') { global.gc(); global.gc(); }
    const h0 = process.memoryUsage().heapUsed;
    const t0 = performance.now();
    for (let i = 0; i < 10000; i++) rig.applyPose(mapper);
    const dtMs = performance.now() - t0;
    if (typeof global.gc === 'function') { global.gc(); global.gc(); }
    const deltaKb = (process.memoryUsage().heapUsed - h0) / 1024.0;
    const usPerFrame = (dtMs * 1000.0) / 10000.0;

    assert.ok(usPerFrame < 100.0, `M6-4 packaged applyPose too slow: ${usPerFrame.toFixed(2)} us/frame`);
    if (typeof global.gc === 'function') {
      assert.ok(deltaKb < 32.0, `M6-4 packaged applyPose retained leak: +${deltaKb.toFixed(1)} KB`);
    }
    console.log(`  M6-4 (CLI Package & 10k HotPath): ${dtMs.toFixed(2)} ms (${usPerFrame.toFixed(2)} us/frame) applyPose=${deltaKb.toFixed(1)} KB -> PASS`);
    rig.dispose();
    built.dispose();
  } finally {
    if (fs.existsSync(tmpReg)) fs.unlinkSync(tmpReg);
  }

  console.log('M6 CAD/GLB Pipeline & Multi-Layout Summary: 4/4 PASS | OVERALL: PASS');
}

main().catch((err) => {
  console.error('M6 CAD Pipeline Gate FAIL:', err);
  process.exit(1);
});
