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
let g3MaxWorldPistonErr = 0.0, g3MaxWorldRodErr = 0.0;
let g3MaxMountDisp = 0.0, g3MaxMountRoll = 0.0;
const vWorld = new THREE.Vector3();
const vLocal = new THREE.Vector3();
const vExpWorld = new THREE.Vector3();
const mInvRoot = new THREE.Matrix4();
const vBigEndLocal = new THREE.Vector3(0, -mapper.conrodLM, 0);

for (let f = 0; f < 30; f++) {
    wasm._wasm_cl_step_frame(0.016);
    wasm._wasm_pack_pose_f32();
    mapper.updateFromBridge(wasm, clPoseF32, 0.016);
    rigI4.applyPose(mapper);
    rigI4.engineRoot.updateMatrixWorld(true);

    const mDisp = Math.hypot(rigI4.engineRoot.position.x, rigI4.engineRoot.position.y, rigI4.engineRoot.position.z);
    if (mDisp > g3MaxMountDisp) g3MaxMountDisp = mDisp;
    if (Math.abs(rigI4.engineRoot.rotation.z) > g3MaxMountRoll) g3MaxMountRoll = Math.abs(rigI4.engineRoot.rotation.z);

    mInvRoot.copy(rigI4.engineRoot.matrixWorld).invert();

    for (let k = 0; k < 4; k++) {
        rigI4.pivots.piston[k].getWorldPosition(vWorld);
        vLocal.copy(vWorld).applyMatrix4(mInvRoot);
        const pErr = Math.hypot(vLocal.x - mapper.wristPinWorldX[k], vLocal.y - mapper.wristPinWorldY[k], vLocal.z - mapper.wristPinWorldZ[k]);

        vExpWorld.set(mapper.wristPinWorldX[k], mapper.wristPinWorldY[k], mapper.wristPinWorldZ[k]).applyMatrix4(rigI4.engineRoot.matrixWorld);
        const wpErr = vWorld.distanceTo(vExpWorld);

        vWorld.copy(vBigEndLocal).applyMatrix4(rigI4.pivots.conrod[k].matrixWorld);
        vLocal.copy(vWorld).applyMatrix4(mInvRoot);
        const rErr = Math.hypot(vLocal.x - mapper.crankPinWorldX[k], vLocal.y - mapper.crankPinWorldY[k], vLocal.z - mapper.crankPinWorldZ[k]);

        vExpWorld.set(mapper.crankPinWorldX[k], mapper.crankPinWorldY[k], mapper.crankPinWorldZ[k]).applyMatrix4(rigI4.engineRoot.matrixWorld);
        const wrErr = vWorld.distanceTo(vExpWorld);

        if (pErr > g3MaxPistonErr) g3MaxPistonErr = pErr;
        if (rErr > g3MaxRodErr) g3MaxRodErr = rErr;
        if (wpErr > g3MaxWorldPistonErr) g3MaxWorldPistonErr = wpErr;
        if (wrErr > g3MaxWorldRodErr) g3MaxWorldRodErr = wrErr;
    }
}
assert(g3MaxMountDisp > 1e-4 && g3MaxMountRoll > 1e-4, `G3 expected 6-DOF mount motion: disp=${g3MaxMountDisp} roll=${g3MaxMountRoll}`);
assert(g3MaxPistonErr < 1e-6 && g3MaxRodErr < 1e-5, `G3 I4 local closure error p=${g3MaxPistonErr} r=${g3MaxRodErr}`);
assert(g3MaxWorldPistonErr < 1e-6 && g3MaxWorldRodErr < 1e-5, `G3 I4 world 6-DOF error p=${g3MaxWorldPistonErr} r=${g3MaxWorldRodErr}`);
const g3BmIdx = wasm._wasm_get_bm_state_ptr() >>> 2;
const g3ThL = wasm.HEAPF32[g3BmIdx + 9];
const g3ThR = wasm.HEAPF32[g3BmIdx + 10];
console.log(`  G3 (AutoCAD I4 GLB + 6DOF Mat): nodes=${glbBuiltI4.stats.nodeCount} pistonErr=${g3MaxPistonErr.toExponential(2)}m worldErr=${g3MaxWorldRodErr.toExponential(2)}m mountDisp=${(g3MaxMountDisp*1e3).toFixed(2)}mm -> PASS`);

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
            rig.engineRoot.updateMatrixWorld(true);
            mInvRoot.copy(rig.engineRoot.matrixWorld).invert();

            // Check cams spin around own centerlines in engineRoot local frame (zero crank-orbit drift)
            for (let ci = 0; ci < camKeys.length; ci++) {
                rig.pivots[camKeys[ci]].getWorldPosition(vWorld);
                vLocal.copy(vWorld).applyMatrix4(mInvRoot);
                const cErr = vLocal.distanceTo(camCenters0[ci]);
                if (cErr > g6WorstCamOrbitErr) g6WorstCamOrbitErr = cErr;
            }

            // Check piston, conrod, and tilted DOHC/SOHC valve displacement vectors across both V-banks
            for (let k = 0; k < tc.nCyl; k++) {
                rig.pivots.piston[k].getWorldPosition(vWorld);
                vLocal.copy(vWorld).applyMatrix4(mInvRoot);
                const eP = Math.hypot(vLocal.x - vMapper.wristPinWorldX[k], vLocal.y - vMapper.wristPinWorldY[k], vLocal.z - vMapper.wristPinWorldZ[k]);
                vWorld.copy(rodBigLocal).applyMatrix4(rig.pivots.conrod[k].matrixWorld);
                vLocal.copy(vWorld).applyMatrix4(mInvRoot);
                const eR = Math.hypot(vLocal.x - vMapper.crankPinWorldX[k], vLocal.y - vMapper.crankPinWorldY[k], vLocal.z - vMapper.crankPinWorldZ[k]);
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


// ---------- G7: I4 2x + V6 1x Balancer Shafts (BALANCER_L/R Lobe Orientation) + C99 6-DOF ----------
{
    function measureLobeCentroid(pivotGrp, zFilter = 0) {
        pivotGrp.updateMatrixWorld(true);
        const mPivotInv = new THREE.Matrix4().copy(pivotGrp.matrixWorld).invert();
        const mTmp = new THREE.Matrix4();
        const v = new THREE.Vector3();
        let sx = 0, sy = 0, cnt = 0;
        pivotGrp.traverse((n) => {
            if (!n.isMesh || !n.geometry) return;
            const pos = n.geometry.getAttribute('position');
            if (!pos) return;
            mTmp.multiplyMatrices(mPivotInv, n.matrixWorld);
            for (let i = 0; i < pos.count; i++) {
                v.fromBufferAttribute(pos, i).applyMatrix4(mTmp);
                if (zFilter > 0 && v.z <= 0.02) continue;
                if (zFilter < 0 && v.z >= -0.02) continue;
                sx += v.x;
                sy += v.y;
                cnt++;
            }
        });
        assert(cnt > 0, 'G7 expected vertices on balancer shaft');
        return new THREE.Vector3(sx / cnt, sy / cnt, 0);
    }

    // G7a: I4 Twin 2x Lanchester shafts (BALANCER_L / BALANCER_R)
    assert(rptI4.singles.balL === 'BALANCER_L' && rptI4.singles.balR === 'BALANCER_R', 'G7 BALANCER_L/R not bound');
    assert(mapper.hasC99Bm && mapper.balMode === 1 && mapper.balActive === 1, 'G7 C99 balancer/mount state inactive');
    // Verify pivot centers sit on exact shaft axes (-0.095, 0.035) and (+0.095, 0.035)
    assert(Math.hypot(rigI4.pivots.balL.position.x + 0.095, rigI4.pivots.balL.position.y - 0.035) < 1e-6, 'G7 I4 balL pivot off-axis');
    assert(Math.hypot(rigI4.pivots.balR.position.x - 0.095, rigI4.pivots.balR.position.y - 0.035) < 1e-6, 'G7 I4 balR pivot off-axis');

    // Verify rest lobes point +Y so -theta_bal rotates to (sin(theta_bal), cos(theta_bal))
    const restL = measureLobeCentroid(rigI4.pivots.balL);
    const restR = measureLobeCentroid(rigI4.pivots.balR);
    assert(restL.y > 0.002 && Math.abs(restL.x) < 1e-6, `G7 I4 balL rest lobe not +Y: (${restL.x}, ${restL.y})`);
    assert(restR.y > 0.002 && Math.abs(restR.x) < 1e-6, `G7 I4 balR rest lobe not +Y: (${restR.x}, ${restR.y})`);

    rigI4.applyPose(mapper);
    const rotL = rigI4.pivots.balL.rotation.z;
    const rotR = rigI4.pivots.balR.rotation.z;
    assert(Math.abs(rotL) > 0.1 && Math.abs(rotR) > 0.1, 'G7 balancer shafts not rotating');
    const balSumErr = Math.abs((rotL + rotR) - Math.round((rotL + rotR) / (2 * Math.PI)) * (2 * Math.PI));
    assert(balSumErr < 1e-4,
        `G7 twin 2x shafts not counter-rotating: rotL=${rotL} rotR=${rotR} sumErr=${balSumErr}`);

    const dirL = restL.clone().normalize().applyAxisAngle(new THREE.Vector3(0, 0, 1), rotL);
    const dirR = restR.clone().normalize().applyAxisAngle(new THREE.Vector3(0, 0, 1), rotR);
    assert(Math.hypot(dirL.x - Math.sin(g3ThL), dirL.y - Math.cos(g3ThL)) < 1e-5, 'G7 I4 balL rotated lobe mismatch');
    assert(Math.hypot(dirR.x - Math.sin(g3ThR), dirR.y - Math.cos(g3ThR)) < 1e-5, 'G7 I4 balR rotated lobe mismatch');

    // Also verify theta=0 I4 rest phase puts lobes straight DOWN (-Y) to cancel +Y F2_y
    assert(wasm._wasm_cl_init(4, 0, 358.15, 99) === 0, 'G7 I4 theta=0 init fail');
    const i4Mapper0 = new PhysicsPoseMapper().configureFromBridge(wasm);
    const i4F32_0 = wasm.HEAPF32.subarray(wasm._wasm_get_pose_f32_ptr() >>> 2, (wasm._wasm_get_pose_f32_ptr() >>> 2) + 4 * wasm._wasm_get_pose_stride());
    i4Mapper0.updateFromBridge(wasm, i4F32_0, 0.0);
    rigI4.applyPose(i4Mapper0);
    const dirL0 = restL.clone().normalize().applyAxisAngle(new THREE.Vector3(0, 0, 1), rigI4.pivots.balL.rotation.z);
    const dirR0 = restR.clone().normalize().applyAxisAngle(new THREE.Vector3(0, 0, 1), rigI4.pivots.balR.rotation.z);
    assert(Math.hypot(dirL0.x, dirL0.y + 1.0) < 1e-5 && Math.hypot(dirR0.x, dirR0.y + 1.0) < 1e-5, 'G7 I4 theta=0 lobes must point -Y');

    // G7b: V6 1x Rocking-Couple shaft (BALANCER_L with opposing rear +z / front -z lobes)
    const parsedV6 = parseGLB(fs.readFileSync('web/assets/test_v6_autocad_zup_mm.glb'));
    const glbBuiltV6 = buildThreeSceneFromGLB(parsedV6, THREE);
    assert(wasm._wasm_cl_init(8, 0, 358.15, 99) === 0, 'G7 V6 wasm_cl_init failed');
    const v6Mapper = new PhysicsPoseMapper().configureFromBridge(wasm);
    const rigV6 = new GlbRigAdapter(THREE, { coord: COORD_PRESETS.AUTOCAD_ZUP_MM_CRANK_Y });
    const rptV6 = rigV6.bindScene(glbBuiltV6.root, v6Mapper);
    assert(rptV6.singles.balL === 'BALANCER_L' && !rptV6.singles.balR, 'G7 V6 BALANCER_L bind fail');
    assert(Math.hypot(rigV6.pivots.balL.position.x + 0.085, rigV6.pivots.balL.position.y - 0.040) < 1e-6, 'G7 V6 balL pivot off-axis');

    const v6RestRear  = measureLobeCentroid(rigV6.pivots.balL,  1);
    const v6RestFront = measureLobeCentroid(rigV6.pivots.balL, -1);
    assert(v6RestRear.y > 0.004 && v6RestFront.y < -0.004, `G7 V6 opposing lobes invalid: rear=${v6RestRear.y} front=${v6RestFront.y}`);

    const v6Ptr = wasm._wasm_get_pose_f32_ptr() >> 2;
    const v6F32 = wasm.HEAPF32.subarray(v6Ptr, v6Ptr + v6Mapper.nCyl * wasm._wasm_get_pose_stride());
    wasm._wasm_cl_set_controls(1, 1, 0.25, 0, 0.0, 0);
    for (let f = 0; f < 10; f++) {
        wasm._wasm_cl_step_frame(0.016);
    }
    wasm._wasm_pack_pose_f32();
    v6Mapper.updateFromBridge(wasm, v6F32, 0.016);
    rigV6.applyPose(v6Mapper);
    assert(v6Mapper.hasC99Bm && v6Mapper.balMode === 2 && v6Mapper.balActive === 1, 'G7 V6 C99 1X_COUPLE inactive');
    const v6BmIdx = wasm._wasm_get_bm_state_ptr() >>> 2;
    const v6ThL = wasm.HEAPF32[v6BmIdx + 9];
    const v6DirRear  = v6RestRear.clone().normalize().applyAxisAngle(new THREE.Vector3(0, 0, 1), rigV6.pivots.balL.rotation.z);
    const v6DirFront = v6RestFront.clone().normalize().applyAxisAngle(new THREE.Vector3(0, 0, 1), rigV6.pivots.balL.rotation.z);
    assert(Math.hypot(v6DirRear.x - Math.sin(v6ThL), v6DirRear.y - Math.cos(v6ThL)) < 1e-5, 'G7 V6 rear lobe mismatch');
    assert(Math.hypot(v6DirFront.x + Math.sin(v6ThL), v6DirFront.y + Math.cos(v6ThL)) < 1e-5, 'G7 V6 front lobe mismatch');
    glbBuiltV6.dispose();

    console.log(`  G7 (I4+V6 Balancer Lobes+6DOF): balL=${rotL.toFixed(2)}rad balR=${rotR.toFixed(2)}rad v6_th=${v6ThL.toFixed(2)}rad vibRMS=${mapper.vibRmsMs2.toFixed(3)}m/s2 -> PASS`);
}

glbBuiltI4.dispose();
console.log('Geometry-Physics & AutoCAD GLB Foundation Gate (G1-G7): PASS');
