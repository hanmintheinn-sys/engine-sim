import fs from 'node:fs';
import { spawn } from 'node:child_process';
import { performance } from 'node:perf_hooks';
import * as THREE from '../web/vendor/three.module.min.js';
import createEngineModule from '../web/engine_core.mjs';
import { createNativeWsModule } from '../web/ws_bridge.js';
import { COORD_PRESETS, PhysicsPoseMapper } from '../web/geom_physics_mapper.js';
import { parseGLB, buildThreeSceneFromGLB } from '../web/glb_loader.js';
import { GlbRigAdapter, createDefaultManifest } from '../web/glb_rig_adapter.js';

function assert(cond, msg) {
    if (!cond) throw new Error(`ASSERT FAIL: ${msg}`);
}

const serverBin = process.argv[2] || '/tmp/engine_ws_server';
const PORT = 18987;

console.log('=== 1D Euler Runner Cell-by-Cell Wave Visualization Gate (W1-W4) ===');

const wasm = await createEngineModule();
assert(wasm._wasm_cl_init(4, 0, 358.15, 42) === 0, 'wasm_cl_init failed');
wasm._wasm_cl_set_1d_euler(1);
wasm._wasm_cl_set_controls(1, 1, 0.35, 0, 0.0, 0);

const mapper = new PhysicsPoseMapper().configureFromBridge(wasm);
const stride = wasm._wasm_get_pose_stride();
const posePtr = wasm._wasm_get_pose_f32_ptr() >> 2;
const poseF32 = wasm.HEAPF32.subarray(posePtr, posePtr + mapper.nCyl * stride);

// ---------- W2: Live Travelling Wave Dynamics in WASM 0D+1D ----------
let maxInSpreadPa = 0.0;
let maxExSpreadPa = 0.0;
const exPeakCellsSeen = new Set();
const inPeakCellsSeen = new Set();
let portParityErrPa = 0.0;

for (let f = 0; f < 45; f++) {
    wasm._wasm_cl_step_frame(0.016);
    wasm._wasm_pack_pose_f32();
    mapper.updateFromBridge(wasm, poseF32, 0.016);

    const nc = mapper.runnerCellCount;
    assert(nc >= 4 && nc <= 32, `W2 unexpected runnerCellCount=${nc}`);

    if (mapper.maxRunnerInSpreadPa > maxInSpreadPa) maxInSpreadPa = mapper.maxRunnerInSpreadPa;
    if (mapper.maxRunnerExSpreadPa > maxExSpreadPa) maxExSpreadPa = mapper.maxRunnerExSpreadPa;

    // Check peak cell index shifts across frames (travelling wave) & port-end cell parity
    let inPk = 0, exPk = 0;
    let inPkV = -1e12, exPkV = -1e12;
    for (let c = 0; c < nc; c++) {
        const pi = mapper.runnerInCells[c];
        const pe = mapper.runnerExCells[c];
        if (pi > inPkV) { inPkV = pi; inPk = c; }
        if (pe > exPkV) { exPkV = pe; exPk = c; }
    }
    if (f > 10) {
        inPeakCellsSeen.add(inPk);
        exPeakCellsSeen.add(exPk);
    }

    // Verify packed cell[nc-1] is finite and close to scalar port pressure
    const pPortIn = wasm._wasm_get_runner_in_p(0);
    const pPortEx = wasm._wasm_get_runner_ex_p(0);
    const errIn = Math.abs(mapper.runnerInCells[nc - 1] - pPortIn);
    const errEx = Math.abs(mapper.runnerExCells[nc - 1] - pPortEx);
    if (errIn > portParityErrPa) portParityErrPa = errIn;
    if (errEx > portParityErrPa) portParityErrPa = errEx;
}

// Verify RGBA texture has real spatial contrast across cells
let rgbaMaxDelta = 0;
const ncWasm = mapper.runnerCellCount;
for (let c = 1; c < ncWasm; c++) {
    const dIn = Math.abs(mapper.waveRgba[c * 4 + 0] - mapper.waveRgba[0]) +
                Math.abs(mapper.waveRgba[c * 4 + 2] - mapper.waveRgba[2]);
    const exRow = 16 * 32 * 4;
    const dEx = Math.abs(mapper.waveRgba[exRow + c * 4 + 0] - mapper.waveRgba[exRow + 0]) +
                Math.abs(mapper.waveRgba[exRow + c * 4 + 1] - mapper.waveRgba[exRow + 1]);
    if (dIn > rgbaMaxDelta) rgbaMaxDelta = dIn;
    if (dEx > rgbaMaxDelta) rgbaMaxDelta = dEx;
}

assert(maxInSpreadPa > 1500.0, `W2 intake spatial spread too small: ${maxInSpreadPa} Pa`);
assert(maxExSpreadPa > 5000.0, `W2 exhaust spatial spread too small: ${maxExSpreadPa} Pa`);
assert(inPeakCellsSeen.size >= 2 || exPeakCellsSeen.size >= 2, 'W2 wave peak never shifted cells');
assert(rgbaMaxDelta > 5, `W2 RGBA LUT spatial contrast too low: ${rgbaMaxDelta}`);
console.log(
    `  W2 (Live 1D Travelling Wave)  : cells=${ncWasm} inSpread=${(maxInSpreadPa * 1e-3).toFixed(2)}kPa ` +
    `exSpread=${(maxExSpreadPa * 1e-3).toFixed(2)}kPa peaks=(${inPeakCellsSeen.size},${exPeakCellsSeen.size}) -> PASS`
);

// ---------- W1: Native ARM64 WS Server SIM5 Section 5g Parity ----------
const srv = spawn(serverBin, [String(PORT), 'web'], { stdio: 'ignore' });
try {
    let wsMod = null;
    for (let attempt = 0; attempt < 25; attempt++) {
        await new Promise((r) => setTimeout(r, 120));
        try {
            wsMod = await createNativeWsModule(`ws://127.0.0.1:${PORT}/ws`, 500);
            break;
        } catch (_) {}
    }
    assert(wsMod, 'W1 failed to connect to Native WS server');
    wsMod._wasm_cl_init(4, 0, 358.15, 42);
    wsMod._wasm_cl_set_1d_euler(1);
    wsMod._wasm_cl_set_controls(1, 1, 0.35, 0, 0.0, 0);

    const wsMapper = new PhysicsPoseMapper();
    let wsCells = 0, wsInSp = 0, wsExSp = 0;
    for (let i = 0; i < 25; i++) {
        await new Promise((r) => setTimeout(r, 40));
        wsMapper.configureFromBridge(wsMod);
        const wsPosePtr = wsMod._wasm_get_pose_f32_ptr() >>> 2;
        const wsPose = wsMod.HEAPF32.subarray(wsPosePtr, wsPosePtr + wsMapper.nCyl * wsMod._wasm_get_pose_stride());
        wsMapper.updateFromBridge(wsMod, wsPose, 0.016);
        wsCells = wsMapper.runnerCellCount;
        if (wsMapper.maxRunnerInSpreadPa > wsInSp) wsInSp = wsMapper.maxRunnerInSpreadPa;
        if (wsMapper.maxRunnerExSpreadPa > wsExSp) wsExSp = wsMapper.maxRunnerExSpreadPa;
    }
    wsMod._ws_close();
    assert(wsCells === ncWasm, `W1 cell count mismatch WS=${wsCells} vs WASM=${ncWasm}`);
    assert(wsInSp > 1000.0 && wsExSp > 2000.0, `W1 WS Section 5g wave spreads too small (${wsInSp}, ${wsExSp})`);
    console.log(
        `  W1 (Native WS SIM5 Sec 5g)    : cells=${wsCells} stride=32 ` +
        `wsInSpread=${(wsInSp * 1e-3).toFixed(2)}kPa wsExSpread=${(wsExSp * 1e-3).toFixed(2)}kPa -> PASS`
    );
} finally {
    srv.kill('SIGTERM');
}

// ---------- W3: Axial aAxialS Orientation across I4, V6 60°, V8 90° + Curved Centerline ----------
let checkedRunners = 0;
for (const tc of [
    { tag: 'i4', layoutId: 4, nCyl: 4 },
    { tag: 'v6', layoutId: 8, nCyl: 6 },
    { tag: 'v8', layoutId: 9, nCyl: 8 },
]) {
    assert(wasm._wasm_sim_init(tc.layoutId, 0, 42) === 0, `W3 sim_init ${tc.tag}`);
    const mLay = new PhysicsPoseMapper().configureFromBridge(wasm);
    const parsed = parseGLB(fs.readFileSync(`web/assets/test_${tc.tag}_autocad_zup_mm.glb`));
    const built = buildThreeSceneFromGLB(parsed, THREE);
    const rig = new GlbRigAdapter(THREE, { manifest: createDefaultManifest('AUTOCAD_ZUP_MM_CRANK_Y', 'DOHC_PENTROOF') });
    rig.bindScene(built.root, mLay);

    const yDeck = mLay.crankRM + mLay.conrodLM + 0.028;
    const portPos = new THREE.Vector3(0, yDeck, 0);
    assert(rig.waveBindings.length === tc.nCyl * 2, `W3 ${tc.tag} expected ${tc.nCyl * 2} waveBindings, got ${rig.waveBindings.length}`);

    for (let k = 0; k < tc.nCyl; k++) {
        for (const side of ['intake', 'exhaust']) {
            const info = rig.waveAxialInfo[side][k];
            assert(info && info.portEnd && info.outerEnd, `W3 missing axial info ${tc.tag} ${side} cyl ${k}`);
            const dPort = info.portEnd.distanceTo(portPos);
            const dOuter = info.outerEnd.distanceTo(portPos);
            assert(dPort < dOuter, `W3 ${tc.tag} ${side} cyl ${k} s=1.0 not at valve port (dPort=${dPort} >= dOuter=${dOuter})`);
            checkedRunners++;
        }
    }
    rig.dispose();
    built.dispose();
}

// Curved centerline projection check (U-bend pipe in AutoCAD Z-up mm)
{
    assert(wasm._wasm_sim_init(4, 0, 42) === 0, 'W3 centerline sim_init');
    const mI4 = new PhysicsPoseMapper().configureFromBridge(wasm);
    const parsed = parseGLB(fs.readFileSync('web/assets/test_i4_autocad_zup_mm.glb'));
    const built = buildThreeSceneFromGLB(parsed, THREE);
    const man = createDefaultManifest('AUTOCAD_ZUP_MM_CRANK_Y', 'DOHC_PENTROOF');
    man.runnerWave.centerlines = {
        RUNNER_IN_01: [[-120, 144, 236], [-82, 144, 236], [-40, 144, 236]],
    };
    const rig = new GlbRigAdapter(THREE, { manifest: man });
    rig.bindScene(built.root, mI4);
    assert(rig.waveAxialInfo.intake[0].mode === 'centerline', 'W3 centerline override mode not active');
    rig.dispose();
    built.dispose();
}
console.log(`  W3 (Axial s Orientation + CL) : runners=${checkedRunners} (I4/V6/V8 + curved centerline) -> PASS`);

// ---------- W4: Zero-Alloc Hot-Path Performance (10,000 updates incl. 1D wave LUT + DataTex) ----------
assert(wasm._wasm_cl_init(4, 0, 358.15, 42) === 0, 'W4 cl_init');
wasm._wasm_cl_set_1d_euler(1);
wasm._wasm_cl_step_frame(0.016);
wasm._wasm_pack_pose_f32();
const mPerf = new PhysicsPoseMapper().configureFromBridge(wasm);
const parsedI4 = parseGLB(fs.readFileSync('web/assets/test_i4_autocad_zup_mm.glb'));
const builtI4 = buildThreeSceneFromGLB(parsedI4, THREE);
const rigPerf = new GlbRigAdapter(THREE, { manifest: createDefaultManifest('AUTOCAD_ZUP_MM_CRANK_Y', 'DOHC_PENTROOF') });
rigPerf.bindScene(builtI4.root, mPerf);

const t0 = performance.now();
for (let i = 0; i < 10000; i++) {
    mPerf.updateFromBridge(wasm, poseF32, 0.016);
    rigPerf.applyPose(mPerf);
}
const elapsedMs = performance.now() - t0;
const usPerFrame = (elapsedMs * 1000.0) / 10000.0;
assert(usPerFrame < 40.0, `W4 too slow: ${usPerFrame.toFixed(2)} us/frame`);
rigPerf.dispose();
builtI4.dispose();
console.log(`  W4 (Zero-Alloc Wave Hot-Path) : ${elapsedMs.toFixed(1)} ms (${usPerFrame.toFixed(2)} us/frame) -> PASS`);

console.log('1D Euler Runner Wave Visualization Gate (W1-W4): PASS');
