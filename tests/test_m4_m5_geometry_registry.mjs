import assert from 'node:assert/strict';
import fs from 'node:fs';
import { performance } from 'node:perf_hooks';
import * as THREE from '../web/vendor/three.module.min.js';
import createEngineModule from '../web/engine_core.mjs';
import { COORD_PRESETS, CoordAdapter, PhysicsPoseMapper } from '../web/geom_physics_mapper.js';
import { parseGLB, buildThreeSceneFromGLB } from '../web/glb_loader.js';
import { GlbRigAdapter } from '../web/glb_rig_adapter.js';
import {
  COORDINATE_PRESETS,
  validateBasisMatrixSO3,
  validateGeometryRegistry,
  buildAssetToEngineMatrix4,
  transformPointToEngine,
  transformAxisToEngine,
} from '../web/geometry_registry_loader.js';

function measureNodeWorldCenter(node, mCad2Eng) {
  const box = new THREE.Box3();
  const v = new THREE.Vector3();
  const m = new THREE.Matrix4().multiplyMatrices(mCad2Eng, node.matrixWorld);
  node.traverse((sub) => {
    if (!sub.isMesh || !sub.geometry) return;
    const pos = sub.geometry.getAttribute('position');
    if (!pos) return;
    for (let i = 0; i < pos.count; i++) {
      v.fromBufferAttribute(pos, i).applyMatrix4(m);
      box.expandByPoint(v);
    }
  });
  return box.getCenter(new THREE.Vector3());
}

function measureNodeRawBox(node) {
  const box = new THREE.Box3();
  const v = new THREE.Vector3();
  node.traverse((sub) => {
    if (!sub.isMesh || !sub.geometry) return;
    const pos = sub.geometry.getAttribute('position');
    if (!pos) return;
    for (let i = 0; i < pos.count; i++) {
      v.fromBufferAttribute(pos, i);
      box.expandByPoint(v);
    }
  });
  return box;
}

async function main() {
  console.log('=== M4 + M5 Declarative Geometry Registry & SO(3) Coordinate Authority ===');

  // -------------------------------------------------------------------------
  // M4-1: Registry Schema & SO(3) Validator
  // -------------------------------------------------------------------------
  const regPaths = [
    'web/assets/test_i4_registry.json',
    'web/assets/test_v6_registry.json',
    'web/assets/test_i4_option_a_mm_registry.json',
  ];
  const registries = {};
  for (const p of regPaths) {
    const rawText = fs.readFileSync(p, 'utf8');
    const res = validateGeometryRegistry(rawText);
    assert.equal(res.ok, true, `Reference registry failed validation (${p}): ${res.errors.join('; ')}`);
    const reval = validateGeometryRegistry(res.normalized);
    assert.equal(reval.ok, true, `Normalized registry re-validation failed (${p}): ${reval.errors.join('; ')}`);
    registries[p] = res.normalized;
  }

  for (const [k, preset] of Object.entries(COORDINATE_PRESETS)) {
    const chk = validateBasisMatrixSO3(Array.from(preset.basisMatrix3x3), 1e-12);
    assert.equal(chk.ok, true, `COORDINATE_PRESETS.${k} SO(3) check failed: ${chk.errors.join('; ')}`);
    assert.ok(Math.abs(chk.det - 1.0) < 1e-12);
  }
  assert.ok(COORD_PRESETS.FACTORY_OPTION_A_X_AXIAL, 'COORD_PRESETS missing FACTORY_OPTION_A_X_AXIAL');

  const regOptA = registries['web/assets/test_i4_option_a_mm_registry.json'];
  const m16 = buildAssetToEngineMatrix4(regOptA);
  assert.equal(m16.length, 16);
  const ptEng = transformPointToEngine([100.0, 200.0, 50.0], regOptA);
  assert.ok(Math.abs(ptEng[0] - 0.05) < 1e-12 && Math.abs(ptEng[1] - 0.2) < 1e-12 && Math.abs(ptEng[2] + 0.1) < 1e-12);
  const axEng = transformAxisToEngine([1.0, 0.0, 0.0], regOptA);
  assert.ok(Math.abs(axEng[0]) < 1e-12 && Math.abs(axEng[1]) < 1e-12 && Math.abs(axEng[2] + 1.0) < 1e-12);

  // Negative validation cases (must strictly reject without silent fixing)
  assert.equal(validateBasisMatrixSO3([-1, 0, 0,  0, 1, 0,  0, 0, 1]).ok, false, 'Must reject det=-1 reflection');
  assert.equal(validateBasisMatrixSO3([1, 0.2, 0,  0, 1, 0,  0, 0, 1]).ok, false, 'Must reject sheared matrix');

  const baseReg = JSON.parse(fs.readFileSync('web/assets/test_i4_registry.json', 'utf8'));

  const negScale = structuredClone(baseReg);
  negScale.assetMetadata.unitScaleToMeters = -0.001;
  assert.equal(validateGeometryRegistry(negScale).ok, false, 'Must reject negative unitScaleToMeters');

  const zeroScale = structuredClone(baseReg);
  zeroScale.assetMetadata.unitScaleToMeters = 0.0;
  assert.equal(validateGeometryRegistry(zeroScale).ok, false, 'Must reject zero unitScaleToMeters');

  const badPivot = structuredClone(baseReg);
  badPivot.components[0].pivotMode = 'arbitrary_magic_pivot';
  assert.equal(validateGeometryRegistry(badPivot).ok, false, 'Must reject unknown pivotMode');

  const dupRole = structuredClone(baseReg);
  dupRole.components.push({
    componentId: 'CRANK_DUP',
    glbNodeName: 'CRANK_DUP_NODE',
    role: 'CRANK_SHAFT',
    parentComponentId: null,
    pivotMode: 'origin',
  });
  assert.equal(validateGeometryRegistry(dupRole).ok, false, 'Must reject duplicate component role');

  const badBinding = structuredClone(baseReg);
  badBinding.physicsBindings[0].readOnly = false;
  assert.equal(validateGeometryRegistry(badBinding).ok, false, 'Must reject non-readonly physicsBinding');

  console.log('  M4-1 (Registry Schema & SO(3)): 3/3 manifests valid + 6/6 negative rejections -> PASS');

  // -------------------------------------------------------------------------
  // M4-2: Registry-Driven Binding (Zero Regex, incl. Opaque Renamed Nodes)
  // -------------------------------------------------------------------------
  const wasm = await createEngineModule();
  const parsedI4 = parseGLB(fs.readFileSync('web/assets/test_i4_autocad_zup_mm.glb'));
  const parsedV6 = parseGLB(fs.readFileSync('web/assets/test_v6_autocad_zup_mm.glb'));

  // Bind I4 & V6 strictly via registry manifests
  assert.equal(wasm._wasm_cl_init(4, 0, 358.15, 99), 0);
  const mapperI4 = new PhysicsPoseMapper().configureFromBridge(wasm);
  const builtI4Reg = buildThreeSceneFromGLB(parsedI4, THREE);
  const rigI4Reg = new GlbRigAdapter(THREE, { registry: registries['web/assets/test_i4_registry.json'] });
  const rptI4Reg = rigI4Reg.bindScene(builtI4Reg.root, mapperI4);
  assert.equal(rptI4Reg.bindingMode, 'registry');
  assert.equal(rptI4Reg.conflicts.length, 0);
  assert.equal(rptI4Reg.missingComponents.length, 0);
  assert.equal(rptI4Reg.cylinders.piston, 4);
  assert.equal(rptI4Reg.cylinders.conrod, 4);
  assert.ok(Math.hypot(rigI4Reg.pivots.balL.position.x + 0.095, rigI4Reg.pivots.balL.position.y - 0.035) < 1e-12);
  assert.ok(Math.hypot(rigI4Reg.pivots.balR.position.x - 0.095, rigI4Reg.pivots.balR.position.y - 0.035) < 1e-12);

  // Synthetic non-regex rename override: regex adapter fails (0 parts), registry adapter binds 100%
  const opaqueNames = new Map();
  const opaqueParsedI4 = {
    ...parsedI4,
    nodes: parsedI4.nodes.map((nd, idx) => {
      const op = `OEM_CAD_PART_${String(idx).padStart(3, '0')}`;
      opaqueNames.set(nd.name, op);
      return { ...nd, name: op };
    }),
  };
  const builtOpaqueFail = buildThreeSceneFromGLB(opaqueParsedI4, THREE);
  const rptFail = new GlbRigAdapter(THREE).bindScene(builtOpaqueFail.root, mapperI4);
  assert.equal(rptFail.bindingMode, 'legacy_regex');
  assert.equal(rptFail.cylinders.piston, 0);
  builtOpaqueFail.dispose();

  const opaqueReg = structuredClone(baseReg);
  for (const comp of opaqueReg.components) {
    comp.glbNodeName = opaqueNames.get(comp.glbNodeName);
  }
  const builtOpaqueReg = buildThreeSceneFromGLB(opaqueParsedI4, THREE);
  const rigOpaque = new GlbRigAdapter(THREE, { registry: opaqueReg });
  const rptOpaque = rigOpaque.bindScene(builtOpaqueReg.root, mapperI4);
  assert.equal(rptOpaque.bindingMode, 'registry');
  assert.equal(rptOpaque.cylinders.piston, 4);
  assert.equal(rptOpaque.cylinders.conrod, 4);
  assert.equal(rptOpaque.cylinders.valveIn, 4);
  assert.equal(rptOpaque.cylinders.valveEx, 4);

  const posePtrI4 = wasm._wasm_get_pose_ptr() >>> 3;
  const strideI4 = wasm._wasm_get_pose_stride();
  const poseI4 = wasm.HEAPF64.subarray(posePtrI4, posePtrI4 + 4 * strideI4);
  wasm._wasm_cl_set_controls(1, 1, 0.35, 0, 0.0, 0);

  const vW = new THREE.Vector3();
  const vL = new THREE.Vector3();
  const mInv = new THREE.Matrix4();
  const rodEnd = new THREE.Vector3(0, -mapperI4.conrodLM, 0);
  let m4MaxClosureErr = 0.0;

  for (let f = 0; f < 30; f++) {
    wasm._wasm_cl_step_frame(0.016);
    mapperI4.updateFromBridge(wasm, poseI4, 0.016);
    rigOpaque.applyPose(mapperI4);
    rigOpaque.engineRoot.updateMatrixWorld(true);
    mInv.copy(rigOpaque.engineRoot.matrixWorld).invert();
    for (let k = 0; k < 4; k++) {
      rigOpaque.pivots.piston[k].getWorldPosition(vW);
      vL.copy(vW).applyMatrix4(mInv);
      const pe = Math.hypot(vL.x - mapperI4.wristPinWorldX[k], vL.y - mapperI4.wristPinWorldY[k], vL.z - mapperI4.wristPinWorldZ[k]);
      vW.copy(rodEnd).applyMatrix4(rigOpaque.pivots.conrod[k].matrixWorld);
      vL.copy(vW).applyMatrix4(mInv);
      const re = Math.hypot(vL.x - mapperI4.crankPinWorldX[k], vL.y - mapperI4.crankPinWorldY[k], vL.z - mapperI4.crankPinWorldZ[k]);
      if (pe > m4MaxClosureErr) m4MaxClosureErr = pe;
      if (re > m4MaxClosureErr) m4MaxClosureErr = re;
    }
  }
  assert.ok(m4MaxClosureErr < 1e-12, `M4-2 opaque registry closure err=${m4MaxClosureErr}`);
  builtOpaqueReg.dispose();

  // Also bind V6 via test_v6_registry.json
  assert.equal(wasm._wasm_cl_init(8, 0, 358.15, 99), 0);
  const mapperV6 = new PhysicsPoseMapper().configureFromBridge(wasm);
  const builtV6Reg = buildThreeSceneFromGLB(parsedV6, THREE);
  const rigV6Reg = new GlbRigAdapter(THREE, { registry: registries['web/assets/test_v6_registry.json'] });
  const rptV6Reg = rigV6Reg.bindScene(builtV6Reg.root, mapperV6);
  assert.equal(rptV6Reg.bindingMode, 'registry');
  assert.equal(rptV6Reg.cylinders.piston, 6);
  assert.equal(rptV6Reg.cylinders.valveIn, 6);
  assert.ok(rptV6Reg.singles.camInB1 && rptV6Reg.singles.camExB2 && rptV6Reg.singles.balL);
  builtV6Reg.dispose();

  console.log(`  M4-2 (Registry Binding 0-Regex): I4(opaque)+V6 bound, closureErr=${m4MaxClosureErr.toExponential(2)}m -> PASS`);

  // -------------------------------------------------------------------------
  // M5-1: Option-A (+X Axial mm) -> Engine (+Z Axial m) SO(3) Parity
  // -------------------------------------------------------------------------
  const parsedOptA = parseGLB(fs.readFileSync('web/assets/test_i4_option_a_mm.glb'));
  const builtOptA = buildThreeSceneFromGLB(parsedOptA, THREE);
  const builtNativeCad = buildThreeSceneFromGLB(parsedI4, THREE);

  // Verify raw Option-A authoring axes before transform
  builtOptA.root.updateMatrixWorld(true);
  const rawNodeMap = new Map();
  builtOptA.root.traverse((n) => { if (n.name) rawNodeMap.set(n.name, n); });
  const boxP1 = measureNodeRawBox(rawNodeMap.get('PISTON_01'));
  const boxP4 = measureNodeRawBox(rawNodeMap.get('PISTON_04'));
  const boxFw = measureNodeRawBox(rawNodeMap.get('FLYWHEEL'));
  const boxIn1 = measureNodeRawBox(rawNodeMap.get('RUNNER_IN_01'));
  const boxEx1 = measureNodeRawBox(rawNodeMap.get('RUNNER_EX_01'));
  const cP1 = boxP1.getCenter(new THREE.Vector3());
  const cP4 = boxP4.getCenter(new THREE.Vector3());
  const cFw = boxFw.getCenter(new THREE.Vector3());
  const cIn1 = boxIn1.getCenter(new THREE.Vector3());
  const cEx1 = boxEx1.getCenter(new THREE.Vector3());
  assert.ok(cP1.x > 100.0 && cP4.x < -100.0 && cFw.x < -200.0, 'Option-A raw +X=front / -X=rear flywheel mismatch');
  assert.ok(cP1.y > 100.0, 'Option-A raw +Y cylinder up mismatch');
  assert.ok(cIn1.z < -20.0 && cEx1.z > 20.0, 'Option-A raw -Z=intake / +Z=exhaust mismatch');

  // Verify Engine-Frame geometry equivalence between AutoCAD Z-up mm and Option-A +X axial mm
  const mOptA2Eng = new THREE.Matrix4().fromArray(buildAssetToEngineMatrix4(regOptA));
  const mAuto2Eng = new THREE.Matrix4().fromArray(buildAssetToEngineMatrix4(registries['web/assets/test_i4_registry.json']));
  const autoNodeMap = new Map();
  builtNativeCad.root.updateMatrixWorld(true);
  builtNativeCad.root.traverse((n) => { if (n.name) autoNodeMap.set(n.name, n); });

  let maxCadCenterDiff = 0.0;
  for (const [name, optNode] of rawNodeMap.entries()) {
    const autoNode = autoNodeMap.get(name);
    if (!autoNode || !optNode.isMesh) continue;
    const cA = measureNodeWorldCenter(optNode, mOptA2Eng);
    const cB = measureNodeWorldCenter(autoNode, mAuto2Eng);
    const d = cA.distanceTo(cB);
    if (d > maxCadCenterDiff) maxCadCenterDiff = d;
  }
  assert.ok(maxCadCenterDiff < 1e-4, `Option-A vs AutoCAD Engine-Frame geometry mismatch: ${maxCadCenterDiff}`);

  // Bind both Option-A and AutoCAD rigs to identical live C99 I4 physics across 720 deg cycle
  assert.equal(wasm._wasm_sim_init(4, 0, 42), 0);
  const mapperParity = new PhysicsPoseMapper().configureFromBridge(wasm);
  const rigOptA = new GlbRigAdapter(THREE, { registry: regOptA });
  const rptOptA = rigOptA.bindScene(builtOptA.root, mapperParity);
  assert.equal(Math.abs(rptOptA.coordDet - 1.0) < 1e-12, true, `Option-A det != +1: ${rptOptA.coordDet}`);
  assert.equal(rptOptA.coordPreset, 'FACTORY_OPTION_A_X_AXIAL');

  const pPtr = wasm._wasm_get_pose_ptr() >>> 3;
  const pStride = wasm._wasm_get_pose_stride();
  const pF64 = wasm.HEAPF64.subarray(pPtr, pPtr + 4 * pStride);
  wasm._wasm_sim_set_controls(1, 1, 0.35, 0.0, 0.0, 1.0);

  let maxTheta = 0.0;
  let m5MaxJointErr = 0.0;
  let m5MaxParityErr = 0.0;
  const vW2 = new THREE.Vector3();
  const mInvOpt = new THREE.Matrix4();
  const mInvNat = new THREE.Matrix4();

  // Step through > 720 deg (4*pi rad) crank rotation
  for (let s = 0; s < 1500 && maxTheta < 4.0 * Math.PI + 0.5; s++) {
    wasm._wasm_sim_step_fixed(0.001);
    mapperParity.updateFromBridge(wasm, pF64, 0.001);
    if (mapperParity.thetaCrank > maxTheta) maxTheta = mapperParity.thetaCrank;

    rigOptA.applyPose(mapperParity);
    rigI4Reg.applyPose(mapperParity);
    rigOptA.engineRoot.updateMatrixWorld(true);
    rigI4Reg.engineRoot.updateMatrixWorld(true);
    mInvOpt.copy(rigOptA.engineRoot.matrixWorld).invert();
    mInvNat.copy(rigI4Reg.engineRoot.matrixWorld).invert();

    for (let k = 0; k < 4; k++) {
      rigOptA.pivots.piston[k].getWorldPosition(vW);
      vL.copy(vW).applyMatrix4(mInvOpt);
      const pe = Math.hypot(vL.x - mapperParity.wristPinWorldX[k], vL.y - mapperParity.wristPinWorldY[k], vL.z - mapperParity.wristPinWorldZ[k]);

      rigI4Reg.pivots.piston[k].getWorldPosition(vW2);
      vW2.applyMatrix4(mInvNat);
      const pDiff = vL.distanceTo(vW2);

      vW.copy(rodEnd).applyMatrix4(rigOptA.pivots.conrod[k].matrixWorld);
      vL.copy(vW).applyMatrix4(mInvOpt);
      const re = Math.hypot(vL.x - mapperParity.crankPinWorldX[k], vL.y - mapperParity.crankPinWorldY[k], vL.z - mapperParity.crankPinWorldZ[k]);

      vW2.copy(rodEnd).applyMatrix4(rigI4Reg.pivots.conrod[k].matrixWorld);
      vW2.applyMatrix4(mInvNat);
      const rDiff = vL.distanceTo(vW2);

      if (pe > m5MaxJointErr) m5MaxJointErr = pe;
      if (re > m5MaxJointErr) m5MaxJointErr = re;
      if (pDiff > m5MaxParityErr) m5MaxParityErr = pDiff;
      if (rDiff > m5MaxParityErr) m5MaxParityErr = rDiff;
    }
  }
  assert.ok(maxTheta > 4.0 * Math.PI, `Expected full 720-deg sweep, got ${maxTheta}`);
  assert.ok(m5MaxJointErr < 1e-12, `M5-1 Option-A closure err=${m5MaxJointErr}`);
  assert.ok(m5MaxParityErr < 1e-12, `M5-1 Option-A vs Native parity err=${m5MaxParityErr}`);
  console.log(`  M5-1 (Option-A +X mm SO(3))   : det=+1.00 cadDiff=${maxCadCenterDiff.toExponential(2)}m closureErr=${m5MaxJointErr.toExponential(2)}m parityErr=${m5MaxParityErr.toExponential(2)}m -> PASS`);

  // -------------------------------------------------------------------------
  // M5-2: Zero-Alloc Hot-Path Check (10,000 frames on Option-A Registry Rig)
  // -------------------------------------------------------------------------
  for (let i = 0; i < 2000; i++) {
    mapperParity.updateFromBridge(wasm, pF64, 0.001);
    rigOptA.applyPose(mapperParity);
  }
  if (typeof global.gc === 'function') global.gc();
  const mem0 = process.memoryUsage().heapUsed;
  const t0 = performance.now();
  for (let i = 0; i < 10000; i++) {
    mapperParity.updateFromBridge(wasm, pF64, 0.001);
    rigOptA.applyPose(mapperParity);
  }
  const dtMs = performance.now() - t0;
  const usPerFrame = (dtMs * 1000.0) / 10000.0;
  if (typeof global.gc === 'function') global.gc();
  const heapDeltaKb = (process.memoryUsage().heapUsed - mem0) / 1024.0;

  if (typeof global.gc === 'function') global.gc();
  const apMem0 = process.memoryUsage().heapUsed;
  for (let i = 0; i < 10000; i++) {
    rigOptA.applyPose(mapperParity);
  }
  if (typeof global.gc === 'function') global.gc();
  const apDeltaKb = (process.memoryUsage().heapUsed - apMem0) / 1024.0;

  assert.ok(usPerFrame < 100.0, `M5-2 Option-A applyPose too slow: ${usPerFrame.toFixed(2)} us/frame`);
  if (typeof global.gc === 'function') {
    assert.ok(heapDeltaKb < 128.0, `M5-2 unexpected retained hot-path allocation: +${heapDeltaKb.toFixed(1)} KB`);
    assert.ok(apDeltaKb < 32.0, `M5-2 unexpected applyPose retained allocation: +${apDeltaKb.toFixed(1)} KB`);
  } else {
    assert.ok(apDeltaKb < 1024.0, `M5-2 unexpected applyPose allocation (no-gc): +${apDeltaKb.toFixed(1)} KB`);
  }
  console.log(`  M5-2 (Option-A 10k Hot-Path)   : ${dtMs.toFixed(2)} ms (${usPerFrame.toFixed(2)} us/frame) heapDelta=${heapDeltaKb.toFixed(1)} KB applyPose=${apDeltaKb.toFixed(1)} KB -> PASS`);

  builtI4Reg.dispose();
  builtNativeCad.dispose();
  builtOptA.dispose();
  console.log('M4+M5 Geometry Registry & SO(3) Summary: 4/4 PASS | OVERALL: PASS');
}

main().catch((err) => {
  console.error('M4+M5 Geometry Registry FAIL:', err);
  process.exit(1);
});
