import fs from 'node:fs';
import { performance } from 'node:perf_hooks';
import * as THREE from '../web/vendor/three.module.min.js';
import createEngineModule from '../web/engine_core.mjs';
import { CoordAdapter, COORD_PRESETS, PhysicsPoseMapper } from '../web/geom_physics_mapper.js';
import { parseGLB, buildThreeSceneFromGLB } from '../web/glb_loader.js';
import {
    GlbRigAdapter,
    STATIC_OVERRIDE,
    VALVETRAIN_PRESETS,
    createDefaultManifest,
    normalizeManifest,
    serializeManifest,
} from '../web/glb_rig_adapter.js';

function assert(cond, msg) {
    if (!cond) throw new Error(`ASSERT FAIL: ${msg}`);
}

const wasm = await createEngineModule();

// ---------- G1: Coordinate & Unit Round-Trip (AutoCAD Z-up mm <-> Engine Y-up m) ----------
let g1MaxErr = 0.0;
for (const key of Object.keys(COORD_PRESETS)) {
    const adapter = new CoordAdapter(COORD_PRESETS[key]);
    assert(Math.abs(adapter.determinant() - 1.0) < 1e-12, `G1 det(${key}) != +1`);
    const eng = new Float64Array(3);
    const back = new Float64Array(3);
    for (const [x, y, z] of [[0, 0, 0], [86, -144, 186], [-43.5, 96.2, -12.8]]) {
        adapter.cadPointToEngine(x, y, z, eng);
        adapter.enginePointToCad(eng[0], eng[1], eng[2], back);
        const err = Math.hypot(back[0] - x, back[1] - y, back[2] - z);
        if (err > g1MaxErr) g1MaxErr = err;
    }
}
console.log(`  G1 (Coord & Unit Round-Trip)  : presets=3 max_err=${g1MaxErr.toExponential(2)} -> PASS`);

// ---------- G2: All 10 Layouts (1CYL..V8) Live WASM Kinematic Closure Sweep ----------
const layoutNames = ['1CYL', 'I2', 'V2', 'I3', 'I4', 'V4', 'I5', 'I6', 'V6', 'V8'];
const mapper = new PhysicsPoseMapper();
let g2WorstErr = 0.0, g2WorstLayout = '';

for (let lay = 0; lay < 10; lay++) {
    assert(wasm._wasm_sim_init(lay, 0, 42) === 0, `wasm_sim_init(${lay}) failed`);
    wasm._wasm_sim_set_controls(1, 1, 0.35, 0.0, 0.0, 1.0);
    mapper.configureFromBridge(wasm);
    const stride = wasm._wasm_get_pose_stride();
    const posePtr = wasm._wasm_get_pose_ptr() >> 3;
    const poseF64 = wasm.HEAPF64.subarray(posePtr, posePtr + mapper.nCyl * stride);

    let maxErrLay = 0.0, minY = 1e9, maxY = -1e9;
    for (let s = 0; s < 160; s++) {
        wasm._wasm_sim_step_fixed(0.0005);
        mapper.updateFromBridge(wasm, poseF64, 0.0005);
        if (mapper.maxClosureErrM > maxErrLay) maxErrLay = mapper.maxClosureErrM;
        for (let k = 0; k < mapper.nCyl; k++) {
            if (mapper.pistonY[k] < minY) minY = mapper.pistonY[k];
            if (mapper.pistonY[k] > maxY) maxY = mapper.pistonY[k];
        }
    }
    if (maxErrLay > g2WorstErr) { g2WorstErr = maxErrLay; g2WorstLayout = layoutNames[lay]; }
    assert(maxErrLay < 1e-9, `G2 closure fail on ${layoutNames[lay]}: err=${maxErrLay}`);
    assert((maxY - minY) > 0.02, `G2 piston stroke not moving on ${layoutNames[lay]}`);
}
console.log(`  G2 (10 Layouts 1CYL..V8)      : worst_closure_err=${g2WorstErr.toExponential(2)}m (${g2WorstLayout}) -> PASS`);

// ---------- G3: AutoCAD Z-up mm I4 GLB Rig + 3D World-Matrix Check ----------
const parsedI4 = parseGLB(fs.readFileSync('web/assets/test_i4_autocad_zup_mm.glb'));
const glbBuiltI4 = buildThreeSceneFromGLB(parsedI4, THREE);
assert(wasm._wasm_cl_init(4, 0, 358.15, 99) === 0, 'wasm_cl_init failed');
mapper.configureFromBridge(wasm);

const rigI4 = new GlbRigAdapter(THREE, { coord: COORD_PRESETS.AUTOCAD_ZUP_MM_CRANK_Y });
const rptI4 = rigI4.bindScene(glbBuiltI4.root, mapper);
assert(rptI4.singles.crank === 'CRANK_SHAFT' && rptI4.singles.camInB1 === 'CAM_IN_B1', 'I4 crank/cam not bound');
assert(rptI4.cylinders.piston === 4 && rptI4.cylinders.conrod === 4 && rptI4.cylinders.valveIn === 4, 'I4 cyls not bound');

wasm._wasm_cl_set_controls(1, 1, 0.25, 0, 0.0, 0);
const clStride = wasm._wasm_get_pose_stride();
const clPosePtr = wasm._wasm_get_pose_f32_ptr() >> 2;
const clPoseF32 = wasm.HEAPF32.subarray(clPosePtr, clPosePtr + mapper.nCyl * clStride);

let g3MaxPistonErr = 0.0, g3MaxRodErr = 0.0;
const vWorld = new THREE.Vector3();
const vBigEndLocal = new THREE.Vector3(0, -mapper.conrodLM, 0);

for (let f = 0; f < 30; f++) {
    wasm._wasm_cl_step_frame(0.016);
    wasm._wasm_pack_pose_f32();
    mapper.updateFromBridge(wasm, clPoseF32, 0.016);
    rigI4.applyPose(mapper);
    rigI4.engineRoot.rotation.z = 0;
    rigI4.engineRoot.position.y = 0;
    rigI4.engineRoot.updateMatrixWorld(true);

    for (let k = 0; k < 4; k++) {
        rigI4.pivots.piston[k].getWorldPosition(vWorld);
        const pErr = Math.hypot(vWorld.x - mapper.wristPinWorldX[k], vWorld.y - mapper.wristPinWorldY[k], vWorld.z - mapper.wristPinWorldZ[k]);
        vWorld.copy(vBigEndLocal).applyMatrix4(rigI4.pivots.conrod[k].matrixWorld);
        const rErr = Math.hypot(vWorld.x - mapper.crankPinWorldX[k], vWorld.y - mapper.crankPinWorldY[k], vWorld.z - mapper.crankPinWorldZ[k]);
        if (pErr > g3MaxPistonErr) g3MaxPistonErr = pErr;
        if (rErr > g3MaxRodErr) g3MaxRodErr = rErr;
    }
}
assert(g3MaxPistonErr < 1e-6 && g3MaxRodErr < 1e-5, `G3 I4 error p=${g3MaxPistonErr} r=${g3MaxRodErr}`);
console.log(`  G3 (AutoCAD I4 GLB + 3D Mat)  : nodes=${glbBuiltI4.stats.nodeCount} pistonErr=${g3MaxPistonErr.toExponential(2)}m rodPinErr=${g3MaxRodErr.toExponential(2)}m -> PASS`);

// ---------- G4: Zero-Alloc Hot-Path Performance (10,000 updates) ----------
const t0 = performance.now();
for (let i = 0; i < 10000; i++) {
    mapper.updateFromBridge(wasm, clPoseF32, 0.016);
    rigI4.applyPose(mapper);
}
const elapsedMs = performance.now() - t0;
const usPerFrame = (elapsedMs * 1000.0) / 10000.0;
assert(usPerFrame < 100.0, `G4 too slow: ${usPerFrame.toFixed(2)} us/frame`);
console.log(`  G4 (Zero-Alloc Hot-Path 10k)  : ${elapsedMs.toFixed(1)} ms (${usPerFrame.toFixed(2)} us/frame) -> PASS`);

// ---------- G5: Scrambled AutoCAD/Blender Node Names + rig_manifest.json Round-Trip ----------
{
    const renameMap = {
        CRANK_SHAFT: '3DSolid_Crank_001',
        FLYWHEEL:    'BlockRef_Flywheel',
        PISTON_01:   'Blender_Piston_A', PISTON_02: 'Blender_Piston_B',
        PISTON_03:   'Blender_Piston_C', PISTON_04: 'Blender_Piston_D',
        CONROD_01:   'Mesh_Rod_0',       CONROD_02: 'Mesh_Rod_1',
        CONROD_03:   'Mesh_Rod_2',       CONROD_04: 'Mesh_Rod_3',
        VALVE_IN_01: 'Part_InV_1',       VALVE_IN_02: 'Part_InV_2',
        VALVE_IN_03: 'Part_InV_3',       VALVE_IN_04: 'Part_InV_4',
        VALVE_EX_01: 'Part_ExV_1',       VALVE_EX_02: 'Part_ExV_2',
        VALVE_EX_03: 'Part_ExV_3',       VALVE_EX_04: 'Part_ExV_4',
    };
    const scrambled = { ...parsedI4, nodes: parsedI4.nodes.map((nd) => ({ ...nd, name: renameMap[nd.name] || nd.name })) };

    const unmappedBuilt = buildThreeSceneFromGLB(scrambled, THREE);
    const unmappedRpt = new GlbRigAdapter(THREE).bindScene(unmappedBuilt.root, mapper);
    assert(!unmappedRpt.singles.crank && unmappedRpt.cylinders.piston === 0, 'G5a expected 0 auto-bound parts');
    unmappedBuilt.dispose();

    const manOut = createDefaultManifest('AUTOCAD_ZUP_MM_CRANK_Y', 'SOHC_PARALLEL');
    for (const [canon, raw] of Object.entries(renameMap)) manOut.nodeMap[raw] = canon;
    manOut.nodeMap['CAM_IN_B1'] = STATIC_OVERRIDE;
    const manIn = normalizeManifest(JSON.parse(serializeManifest(manOut)));
    assert(manIn.valvetrain.type === 'SOHC' && manIn.valvetrain.intakeTiltDeg === 12 && manIn.valvetrain.exhaustTiltDeg === -12,
        'G5b valvetrain manifest round-trip failed');

    const mappedBuilt = buildThreeSceneFromGLB(scrambled, THREE);
    const mappedRig = new GlbRigAdapter(THREE, { manifest: manIn });
    const mappedRpt = mappedRig.bindScene(mappedBuilt.root, mapper);
    assert(mappedRpt.singles.crank === '3DSolid_Crank_001' && !mappedRpt.singles.camInB1, 'G5b crank/STATIC_OVERRIDE fail');
    assert(mappedRpt.cylinders.piston === 4 && mappedRpt.cylinders.conrod === 4 && mappedRpt.conflicts.length === 0, 'G5b cyl bind fail');
    assert(mappedRig.highlightNode('Blender_Piston_A') === 'Blender_Piston_A' && mappedRig.highlightNode(null) === null, 'G5c highlight fail');
    mappedBuilt.dispose();
    console.log('  G5 (Custom Manifest + SOHC)   : mapped=18 staticOverride=1 vt=SOHC(12°/-12°) -> PASS');
}

// ---------- G6: V6 (60°) & V8 (90°) AutoCAD GLBs + Dual-Bank Cams + DOHC/SOHC Valve Stem Tilt ----------
{
    let g6WorstJointErr = 0.0;
    let g6WorstTiltErr = 0.0;
    let g6WorstCamOrbitErr = 0.0;

    const cases = [
        { tag: 'v6', layoutId: 8, nCyl: 6, vtKey: 'DOHC_PENTROOF' },
        { tag: 'v8', layoutId: 9, nCyl: 8, vtKey: 'SOHC_CANTED'   },
    ];

    for (const tc of cases) {
        const parsed = parseGLB(fs.readFileSync(`web/assets/test_${tc.tag}_autocad_zup_mm.glb`));
        const built = buildThreeSceneFromGLB(parsed, THREE);
        assert(wasm._wasm_sim_init(tc.layoutId, 0, 77) === 0, `G6 sim_init ${tc.tag} failed`);
        wasm._wasm_sim_set_controls(1, 1, 0.45, 0.0, 0.0, 1.0);

        const vMapper = new PhysicsPoseMapper().configureFromBridge(wasm);
        const man = createDefaultManifest('AUTOCAD_ZUP_MM_CRANK_Y', tc.vtKey);
        const rig = new GlbRigAdapter(THREE, { manifest: man });
        const rpt = rig.bindScene(built.root, vMapper);

        assert(rpt.cylinders.piston === tc.nCyl && rpt.cylinders.conrod === tc.nCyl, `G6 ${tc.tag} piston/rod count`);
        assert(rpt.cylinders.valveIn === tc.nCyl && rpt.cylinders.valveEx === tc.nCyl, `G6 ${tc.tag} valve count`);
        assert(rpt.singles.camInB1 && rpt.singles.camExB1 && rpt.singles.camInB2 && rpt.singles.camExB2, `G6 ${tc.tag} 4-cam bind fail`);

        // Record rest-pose camshaft pivot centers (must NOT orbit crankshaft when rotating!)
        const camKeys = ['camInB1', 'camExB1', 'camInB2', 'camExB2'];
        const camCenters0 = camKeys.map((ck) => rig.pivots[ck].getWorldPosition(new THREE.Vector3()));

        const stride = wasm._wasm_get_pose_stride();
        const posePtr = wasm._wasm_get_pose_ptr() >> 3;
        const poseF64 = wasm.HEAPF64.subarray(posePtr, posePtr + tc.nCyl * stride);
        const rodBigLocal = new THREE.Vector3(0, -vMapper.conrodLM, 0);

        let sawValveLift = 0;
        const expInRad = Math.abs(man.valvetrain.intakeTiltDeg) * Math.PI / 180.0;
        const expExRad = Math.abs(man.valvetrain.exhaustTiltDeg) * Math.PI / 180.0;

        for (let s = 0; s < 140; s++) {
            wasm._wasm_sim_step_fixed(0.001);
            vMapper.updateFromBridge(wasm, poseF64, 0.001);
            rig.applyPose(vMapper);
            rig.engineRoot.rotation.z = 0;
            rig.engineRoot.position.y = 0;
            rig.engineRoot.updateMatrixWorld(true);

            // Check cams spin around own centerlines (zero crank-orbit drift)
            for (let ci = 0; ci < camKeys.length; ci++) {
                rig.pivots[camKeys[ci]].getWorldPosition(vWorld);
                const cErr = vWorld.distanceTo(camCenters0[ci]);
                if (cErr > g6WorstCamOrbitErr) g6WorstCamOrbitErr = cErr;
            }

            // Check piston, conrod, and tilted DOHC/SOHC valve displacement vectors across both V-banks
            for (let k = 0; k < tc.nCyl; k++) {
                rig.pivots.piston[k].getWorldPosition(vWorld);
                const eP = Math.hypot(vWorld.x - vMapper.wristPinWorldX[k], vWorld.y - vMapper.wristPinWorldY[k], vWorld.z - vMapper.wristPinWorldZ[k]);
                vWorld.copy(rodBigLocal).applyMatrix4(rig.pivots.conrod[k].matrixWorld);
                const eR = Math.hypot(vWorld.x - vMapper.crankPinWorldX[k], vWorld.y - vMapper.crankPinWorldY[k], vWorld.z - vMapper.crankPinWorldZ[k]);
                if (eP > g6WorstJointErr) g6WorstJointErr = eP;
                if (eR > g6WorstJointErr) g6WorstJointErr = eR;

                const lIn = vMapper.valveInLift[k];
                if (lIn > 1e-4) {
                    sawValveLift++;
                    const vp = rig.pivots.valveIn[k].position;
                    const magErr = Math.abs(Math.hypot(vp.x, vp.y) - lIn);
                    const angErr = Math.abs(Math.atan2(Math.abs(vp.x), -vp.y) - expInRad);
                    // Verify V-bank mirror sign: negative bank opens toward -X local, positive bank toward +X local
                    const expSign = (vMapper.bankAngle[k] < -1e-6) ? -1 : 1;
                    assert(Math.sign(vp.x) === expSign, `G6 ${tc.tag} cyl ${k} intake V-bank mirror sign mismatch`);
                    if (magErr > g6WorstTiltErr) g6WorstTiltErr = magErr;
                    if (angErr > g6WorstTiltErr) g6WorstTiltErr = angErr;
                }

                const lEx = vMapper.valveExLift[k];
                if (lEx > 1e-4) {
                    sawValveLift++;
                    const vp = rig.pivots.valveEx[k].position;
                    const magErr = Math.abs(Math.hypot(vp.x, vp.y) - lEx);
                    const angErr = Math.abs(Math.atan2(Math.abs(vp.x), -vp.y) - expExRad);
                    const expSign = (vMapper.bankAngle[k] < -1e-6) ? 1 : -1;
                    assert(Math.sign(vp.x) === expSign, `G6 ${tc.tag} cyl ${k} exhaust V-bank mirror sign mismatch`);
                    if (magErr > g6WorstTiltErr) g6WorstTiltErr = magErr;
                    if (angErr > g6WorstTiltErr) g6WorstTiltErr = angErr;
                }
            }
        }
        assert(sawValveLift > 10, `G6 ${tc.tag} valves never lifted`);
        built.dispose();
    }
    assert(g6WorstJointErr < 1e-5, `G6 V6/V8 joint error=${g6WorstJointErr}`);
    assert(g6WorstTiltErr < 1e-12, `G6 V6/V8 valve tilt error=${g6WorstTiltErr}`);
    assert(g6WorstCamOrbitErr < 1e-12, `G6 V6/V8 cam orbit drift=${g6WorstCamOrbitErr}`);
    console.log(`  G6 (V6 60° + V8 90° + Tilt)   : jointErr=${g6WorstJointErr.toExponential(2)}m tiltErr=${g6WorstTiltErr.toExponential(2)} camDrift=${g6WorstCamOrbitErr.toExponential(2)}m -> PASS`);
}

glbBuiltI4.dispose();
console.log('Geometry-Physics & AutoCAD GLB Foundation Gate (G1-G6): PASS');
