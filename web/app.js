import createEngineCore from './engine_core.mjs';
import { createNativeWsModule } from './ws_bridge.js';
import * as THREE from './vendor/three.module.min.js';
import {
    loadEngineSpecSafe,
    ENGINE_PROFILE_POD_SIZE,
    formatProfileErrField,
} from './engine_spec_loader.js';
/* === HMTECH_GLB_IMPORTS_BEGIN === */
import { PhysicsStateBuffer } from './physics_state_buffer.js';
import { DeterministicReplayController } from './telemetry_recorder.js';
import { CoordAdapter, COORD_PRESETS, PhysicsPoseMapper , computeExhaustBlackbody } from './geom_physics_mapper.js';
import { parseGLB, buildThreeSceneFromGLB, verifyGlbSha256 } from './glb_loader.js';
import { GlbRigAdapter, createDefaultManifest, normalizeManifest } from './glb_rig_adapter.js';
import { createGlbNodeMapperUI } from './glb_node_mapper_ui.js';
import { validateGeometryRegistry } from './geometry_registry_loader.js';

const glbState = {
    mapper: new PhysicsPoseMapper(),
    rig: null,
    built: null,
    lastParsed: null,
    label: '',
    manifest: createDefaultManifest('AUTOCAD_ZUP_MM_CRANK_Y', 'DOHC_PENTROOF'),
    registry: null,
    mode: 'procedural',
    mapperUI: null,
    lastHudMs: 0,
};
/* === HMTECH_GLB_IMPORTS_END === */


const DT_LEGACY = 0.00025;
const DT_PHASE5C = 0.00005;
const TRACE_STRIDE = 16;
const POSE_STRIDE = 8;
const SMOKE_POOL_SIZE = 200;

const LAYOUT_NAMES = {
    0: '1CYL',
    1: 'I2',
    2: 'V2',
    3: 'I3',
    4: 'I4',
    5: 'V4',
    6: 'I5',
    7: 'I6',
    8: 'V6',
    9: 'V8',
    10: 'CUSTOM',
};

const FUEL_NAMES = {
    0: 'SI MPI (PFI)',
    1: 'CI CRDI',
    2: 'SI GDI',
    3: 'CI VE Rotary',
    4: 'CI Inline Pump',
    5: 'CI PDE / EUI',
};

const FUEL_REDLINES = {
    0: 6800,
    1: 4800,
    2: 6800,
    3: 4600,
    4: 4200,
    5: 4800,
};

const SYNC_NAMES = ['NONE', 'CRANK', 'FULL_720'];

const FLAG_DEFS = [
    { bit: 1 << 16, name: 'SAFE_BOOT', sev: 'warn' },
    { bit: 1 << 13, name: 'REV_LIMIT', sev: 'warn' },
    { bit: 1 << 14, name: 'FUEL_CUT', sev: 'warn' },
    { bit: 1 << 8, name: 'VALVE_FLOAT', sev: 'danger' },
    { bit: 1 << 9, name: 'PTV_CONTACT', sev: 'danger' },
    { bit: 1 << 10, name: 'SYNC_LOSS', sev: 'danger' },
    { bit: 1 << 11, name: 'SENSOR_FAULT', sev: 'danger' },
    { bit: 1 << 12, name: 'KNOCK', sev: 'warn' },
    { bit: 1 << 5, name: 'TURBO_SURGE', sev: 'warn' },
    { bit: 1 << 4, name: 'SMOKE_LIMIT', sev: 'warn' },
    { bit: 1 << 15, name: 'ETC_FAULT', sev: 'danger' },
    { bit: 1 << 24, name: 'NAN_ABORT', sev: 'danger' },
];

const OSC_CH_META = [
    { name: 'CKP (V)', min: -12, max: 12, color: '#facc15' },
    { name: 'CMP (V)', min: -1, max: 6, color: '#38bdf8' },
    { name: 'IGN1 (V)', min: -1, max: 16, color: '#f87171' },
    { name: 'INJ1 (V)', min: -1, max: 16, color: '#4ade80' },
    { name: 'P_cyl1 (bar)', min: 0, max: 80, color: '#fb923c' },
    { name: 'MAP (V)', min: 0, max: 5.5, color: '#c084fc' },
    { name: 'TPS1 (V)', min: 0, max: 5.5, color: '#2dd4bf' },
    { name: 'O2 (V)', min: 0, max: 5.5, color: '#e879f9' },
];

const PCODE_DESC = {
    16: 'Crankshaft/Camshaft Position Correlation (Bank 1 Sensor A)',
    87: 'Fuel Rail/System Pressure - Too Low',
    106: 'MAP/BARO Circuit Range/Performance',
    107: 'MAP Sensor Circuit Low Input (Short GND)',
    108: 'MAP Sensor Circuit High Input (Short VBATT)',
    112: 'IAT Sensor 1 Circuit Low Input (Short GND)',
    113: 'IAT Sensor 1 Circuit High Input (Open)',
    117: 'ECT/CLT Sensor Circuit Low Input (Short GND)',
    118: 'ECT/CLT Sensor Circuit High Input (Open)',
    122: 'TPS Sensor A Circuit Low Input (Short GND)',
    123: 'TPS Sensor A Circuit High Input (Short VBATT)',
    130: 'O2 Sensor Circuit Performance / Short VBATT',
    134: 'O2 Sensor Circuit No Activity Detected (Open/Low)',
    201: 'Injector Circuit/Open - Cylinder 1',
    217: 'Engine Coolant Over Temperature Condition (Thermal Limp)',
    234: 'Turbocharger Overboost Condition (Boost Limp)',
    335: 'Crankshaft Position Sensor A Circuit / Sync Lost',
    340: 'Camshaft Position Sensor A Circuit / Signal Loss',
    351: 'Ignition Coil A Primary/Secondary Circuit',
    524: 'Engine Oil Pressure Too Low (Lubrication Limp)',
    562: 'System Voltage Low (Charging/Battery)',
    606: 'ECM/PCM Processor Watchdog Timeout',
    2002: 'Diesel Particulate Filter Efficiency Below Threshold (Clogged)',
    2135: 'TPS Sensor A/B Voltage Correlation (Limp-Home)',
};

const SENS_PINS = ['CKP', 'CMP', 'MAP', 'TPS1', 'TPS2', 'CLT', 'IAT', 'O2', 'KNOCK', 'VBATT'];
const ACT_PINS = ['INJ1', 'IGN1', 'ETC', 'IACV', 'WG', 'SCV', 'LP_PUMP', 'STARTER'];
const WIRE_FAULTS = ['NONE', 'OPEN', 'SHORT_GND', 'SHORT_VBAT', 'HIGH_RES'];
const ENG_FAULTS = [
    { id: 0, name: 'CL_FAULT_RING_STUCK_CYL0' },
    { id: 1, name: 'CL_FAULT_VALVE_LEAK_CYL0' },
    { id: 2, name: 'CL_FAULT_ETC_LIMP' },
    { id: 3, name: 'CL_FAULT_VAC_LEAK' },
    { id: 4, name: 'CL_FAULT_WG_STUCK_CLOSED' },
    { id: 5, name: 'CL_FAULT_WG_STUCK_OPEN' },
    { id: 6, name: 'CL_FAULT_O2_OPEN' },
    { id: 7, name: 'CL_FAULT_HEAD_GASKET_BLOWN' },
    { id: 8, name: 'CL_FAULT_COOL_PUMP_BROKEN' },
    { id: 9, name: 'CL_FAULT_COOL_THERMO_CLOSED' },
    { id: 10, name: 'CL_FAULT_OIL_STARVE' },
    { id: 11, name: 'CL_FAULT_FUEL_LP_DEAD' },
    { id: 12, name: 'CL_FAULT_FUEL_FILTER_CLOG' },
    { id: 13, name: 'CL_FAULT_IGN_OPEN_PRI_CYL0' },
    { id: 14, name: 'CL_FAULT_PLUG_FOULED_CYL0' },
    { id: 15, name: 'CL_FAULT_PCV_STUCK_OPEN' },
    { id: 16, name: 'CL_FAULT_AC_SEIZED' },
    { id: 17, name: 'CL_FAULT_TIMING_JUMPED_TEETH' },
    { id: 18, name: 'CL_FAULT_DPF_CLOGGED' },
    { id: 19, name: 'CL_FAULT_TIMING_SNAPPED' },
    { id: 20, name: 'CL_FAULT_PULLEY_DELAM' },
    { id: 21, name: 'CL_FAULT_BAL_BELT_BROKEN' },
    { id: 22, name: 'CL_FAULT_BAL_PHASE_180' },
    { id: 23, name: 'CL_FAULT_MOUNT_TORN' },
    { id: 24, name: 'CL_FAULT_AIR_FILTER_CLOG' },
    { id: 25, name: 'CL_FAULT_TURBO_SEAL_LEAK' },
    { id: 26, name: 'CL_FAULT_DPF_REMOVED' },
];

const ui = {
    runDot: document.getElementById('run-dot'),
    subMeta: document.getElementById('sub-meta'),
    pillRenderer: document.getElementById('pill-renderer'),
    pillSync: document.getElementById('pill-sync'),
    pillMil: document.getElementById('pill-mil'),
    pillLimp: document.getElementById('pill-limp'),
    pillDtc: document.getElementById('pill-dtc'),
    pillAc: document.getElementById('pill-ac'),
    pillPinj: document.getElementById('pill-pinj'),
    pillWiebe: document.getElementById('pill-wiebe'),
    pillRt: document.getElementById('pill-rt'),
    pillTime: document.getElementById('pill-time'),
    hudLayout: document.getElementById('hud-layout'),
    hudCrank: document.getElementById('hud-crank'),
    hudP5cLive: document.getElementById('hud-p5c-live'),
    cylStrip: document.getElementById('cyl-strip'),
    viewportWrap: document.getElementById('viewport-wrap'),
    viewportCanvas: document.getElementById('viewport-canvas'),
    scopePanelStrip: document.getElementById('scope-panel-strip'),
    scopePanelOsc20k: document.getElementById('scope-panel-osc20k'),
    stripCanvas: document.getElementById('strip-canvas'),
    pvCanvas: document.getElementById('pv-canvas'),
    oscCanvas: document.getElementById('osc-canvas'),
    oscChLegend: document.getElementById('osc-ch-legend'),
    btnOscHold: document.getElementById('btn-osc-hold'),
    selOscTimebase: document.getElementById('sel-osc-timebase'),
    selOscTrigCh: document.getElementById('sel-osc-trig-ch'),
    inpOscTrigLvl: document.getElementById('inp-osc-trig-lvl'),
    oscModeNote: document.getElementById('osc-mode-note'),
    selLayout: document.getElementById('sel-layout'),
    selFuel: document.getElementById('sel-fuel'),
    selPhysics: document.getElementById('sel-physics'),
    selSpecProfile: document.getElementById('sel-spec-profile'),
    btnUploadSpec: document.getElementById('btn-upload-spec'),
    inpSpecFile: document.getElementById('inp-spec-file'),
    specStatusBanner: document.getElementById('spec-status-banner'),
    runnerBar: document.getElementById('runner-bar'),
    runnerInVal: document.getElementById('runner-in-val'),
    runnerExVal: document.getElementById('runner-ex-val'),
    runnerWaveVal: document.getElementById('runner-wave-val'),
    pvLegend: document.getElementById('pv-legend'),
    btnEcu: document.getElementById('btn-ecu'),
    btnStarter: document.getElementById('btn-starter'),
    chkStarterLatch: document.getElementById('chk-starter-latch'),
    btnAutostart: document.getElementById('btn-autostart'),
    btnPause: document.getElementById('btn-pause'),
    btnStep: document.getElementById('btn-step'),
    btnReset: document.getElementById('btn-reset'),
    btnCutaway: document.getElementById('btn-cutaway'),
    sldPedal: document.getElementById('sld-pedal'),
    sldBrake: document.getElementById('sld-brake'),
    sldBoost: document.getElementById('sld-boost'),
    wrapBoostSlider: document.getElementById('wrap-boost-slider'),
    valPedal: document.getElementById('val-pedal'),
    valBrake: document.getElementById('val-brake'),
    valBoost: document.getElementById('val-boost'),
    p5cCtrlSection: document.getElementById('p5c-ctrl-section'),
    btnP5cSi: document.getElementById('btn-p5c-si'),
    btnP5cCi: document.getElementById('btn-p5c-ci'),
    btnP5cAc: document.getElementById('btn-p5c-ac'),
    btnP5cBal: document.getElementById('btn-p5c-bal'),
    p5cSmokeReadout: document.getElementById('p5c-smoke-readout'),
    smokeBarBlk: document.getElementById('smoke-bar-blk'),
    smokeBarBlu: document.getElementById('smoke-bar-blu'),
    smokeBarWht: document.getElementById('smoke-bar-wht'),
    btnAudio: document.getElementById('btn-audio'),
    selMuffler: document.getElementById('sel-muffler'),
    sldVolume: document.getElementById('sld-volume'),
    valVolume: document.getElementById('val-volume'),
    gaugeModeTag: document.getElementById('gauge-mode-tag'),
    gRpm: document.getElementById('g-rpm'),
    gOmega: document.getElementById('g-omega'),
    barRpm: document.getElementById('bar-rpm'),
    gMap: document.getElementById('g-map'),
    gMapKpa: document.getElementById('g-map-kpa'),
    barMap: document.getElementById('bar-map'),
    gTurbo: document.getElementById('g-turbo'),
    barTurbo: document.getElementById('bar-turbo'),
    gTps: document.getElementById('g-tps'),
    gEtc: document.getElementById('g-etc'),
    dbwDiag: document.getElementById('dbw-diag'),
    barTps: document.getElementById('bar-tps'),
    gFpin: document.getElementById('g-fpin'),
    gFpinPk: document.getElementById('g-fpin-pk'),
    barFpin: document.getElementById('bar-fpin'),
    gPcyl: document.getElementById('g-pcyl'),
    gInj: document.getElementById('g-inj'),
    barPcyl: document.getElementById('bar-pcyl'),
    p5cExtraKpis: document.getElementById('p5c-extra-kpis'),
    kP5cLam: document.getElementById('k-p5c-lam'),
    kP5cPress: document.getElementById('k-p5c-press'),
    kP5cTemp: document.getElementById('k-p5c-temp'),
    kP5cVolt: document.getElementById('k-p5c-volt'),
    p5cDiagCard: document.getElementById('p5c-diag-card'),
    p5cDiagBody: document.getElementById('p5c-diag-body'),
    btnP5cCollapse: document.getElementById('btn-p5c-collapse'),
    diagTabObd: document.getElementById('diag-tab-obd'),
    diagTabFaults: document.getElementById('diag-tab-faults'),
    diagTabSil: document.getElementById('diag-tab-sil'),
    obdMilPill: document.getElementById('obd-mil-pill'),
    obdLimpPill: document.getElementById('obd-limp-pill'),
    obdDtcPill: document.getElementById('obd-dtc-pill'),
    btnReadDtc: document.getElementById('btn-read-dtc'),
    btnClearDtc: document.getElementById('btn-clear-dtc'),
    obdTbody: document.getElementById('obd-tbody'),
    ffTrigger: document.getElementById('ff-trigger'),
    ffRpm: document.getElementById('ff-rpm'),
    ffMap: document.getElementById('ff-map'),
    ffClt: document.getElementById('ff-clt'),
    ffVbat: document.getElementById('ff-vbat'),
    ffLam: document.getElementById('ff-lam'),
    ffTime: document.getElementById('ff-time'),
    btnGndCorr: document.getElementById('btn-gnd-corr'),
    btnSwapTps: document.getElementById('btn-swap-tps'),
    btnClearAllFaults: document.getElementById('btn-clear-all-faults'),
    p5cSensGrid: document.getElementById('p5c-sens-grid'),
    p5cActGrid: document.getElementById('p5c-act-grid'),
    selEngFault: document.getElementById('sel-eng-fault'),
    inpEngFaultVal: document.getElementById('inp-eng-fault-val'),
    btnApplyEngFault: document.getElementById('btn-apply-eng-fault'),
    btnZeroEngFault: document.getElementById('btn-zero-eng-fault'),
    activeFaultLog: document.getElementById('active-fault-log'),
    flagsHex: document.getElementById('flags-hex'),
    flagsWrap: document.getElementById('flags-wrap'),
    silPartCount: document.getElementById('sil-part-count'),
    silCkpV: document.getElementById('sil-ckp-v'),
    silCmpV: document.getElementById('sil-cmp-v'),
    silMapV: document.getElementById('sil-map-v'),
    silCltV: document.getElementById('sil-clt-v'),
    silRailV: document.getElementById('sil-rail-v'),
    silO2V: document.getElementById('sil-o2-v'),
    silCellCkp: document.getElementById('sil-cell-ckp'),
    silCellMap: document.getElementById('sil-cell-map'),
    legacySilFaults: document.getElementById('legacy-sil-faults'),
};

const state = {
    wasm: null,
    poseView: null,
    stateBuffer: new PhysicsStateBuffer(),
    lastSnapTickU64: 0n,
    lastSnapPerfMs: 0,
    snapPeriodMs: 16.6667,
    traceRingView: null,
    traceRingCap: 1024,
    layoutId: 4,
    fuelMode: 0,
    physicsMode: 2, // SimClosedLoop only; legacy SimState modes are not selectable in the UI
    enable1dEuler: 1, // 1 = Unified Full (1D Euler), 0 = Unified 0D Fast
    backendLabel: '', // 'WASM' | 'Native WS', set at boot for #sub-meta
    clEngType: 0,   // 0 = SI Gasoline, 1 = CI Diesel
    nCyl: 4,
    activeProfile: null,
    runnerHistIn: [],
    runnerHistEx: [],
    geom: {
        B: 0.086,
        S: 0.086,
        r: 0.043,
        l: 0.143,
        sTdc: 0.186,
        ePin: 0.001,
        cr: 10.5,
        cyl: [],
    },
    ecuEnabled: true,
    starterHold: false,
    starterLatch: false,
    autoCrank: true,
    autoCrankStartTime: 0,
    pedal: 0.0,
    brakeNm: 0.0,
    visc: 0.0002,
    boostBar: 1.60,
    acClutchCmd: 0,
    smokeFaultPreset: 0,
    gndCorroded: 0,
    tpsSwapped: 0,
    activeEngFaults: new Map(),
    paused: false,
    glassLiners: true,
    peakCylBar: 1.01,
    peakFpinKn: 0.0,
    rtFactorSmoothed: 1.0,
    lastFrameMs: 0,
    audioCtx: null,
    audioNode: null,
    audioEnabled: false,
    audioInitializing: false,
    audioPreset: 1,
    audioVolume: 0.65,
    audioRingPtr: 0,
    audioRingLen: 4096,
    lastAudioIdx: 0,
    silSocks: { ckp: -1, cmp: -1, map: -1, clt: -1, rail: -1, o2: -1 },
    silFaults: { map: 0, ckp: 0 },
    scopeTab: 'strip',
    oscHold: false,
    oscChannels: [0, 1, 2, 4],
    diagTab: 'obd',
    diagCollapsed: false,
    obdTickCounter: 0,
};

function isPhase5C() {
    return state.physicsMode === 2;
}

/* #sel-physics only toggles enable_1d_euler inside SimClosedLoop;
 * it never selects a legacy SimState physics mode. */
function syncEnable1dEulerFromSelector() {
    const opt = ui.selPhysics && ui.selPhysics.selectedOptions
        ? ui.selPhysics.selectedOptions[0]
        : null;
    state.enable1dEuler = (opt && opt.dataset.enable1dEuler === '0') ? 0 : 1;
    state.physicsMode = 2;
}

/* Same call on both backends: WASM export wasm_cl_set_1d_euler, and
 * web/ws_bridge.js maps _wasm_cl_set_1d_euler to native WS CMD 5
 * (CMD_CL_SET_1D_EULER -> wasm_cl_set_1d_euler in native_ws_server.c). */
function applyEnable1dEulerToPlant() {
    if (state.wasm && typeof state.wasm._wasm_cl_set_1d_euler === 'function') {
        state.wasm._wasm_cl_set_1d_euler(state.enable1dEuler ? 1 : 0);
    }
}

function isDieselActive() {
    if (isPhase5C()) return state.clEngType === 1;
    return state.fuelMode !== 0 && state.fuelMode !== 2;
}

/* ---------- Procedural Offline Canvas Textures ---------- */
const procTextures = {
    smoke: null,
    spark: null,
    belt: null,
};

function getSmokeTexture() {
    if (procTextures.smoke) return procTextures.smoke;
    const c = document.createElement('canvas');
    c.width = 256;
    c.height = 256;
    const ctx = c.getContext('2d');
    const img = ctx.createImageData(256, 256);
    // Deterministic value-noise fBm billow (M10 Task 4): 5 octaves of
    // hashed lattice noise, radial falloff so sprite edges vanish.
    // Init-time only; the per-frame plume path allocates nothing.
    function hash2(ix, iy) {
        let h = (ix * 374761393 + iy * 668265263) | 0;
        h = (h ^ (h >> 13)) | 0;
        h = Math.imul(h, 1274126177);
        return ((h ^ (h >> 16)) >>> 0) / 4294967295.0;
    }
    function vnoise(x, y) {
        const ix = Math.floor(x), iy = Math.floor(y);
        const fx = x - ix, fy = y - iy;
        const ux = fx * fx * (3 - 2 * fx), uy = fy * fy * (3 - 2 * fy);
        const a = hash2(ix, iy), b = hash2(ix + 1, iy);
        const cc = hash2(ix, iy + 1), d = hash2(ix + 1, iy + 1);
        return a + (b - a) * ux + (cc - a) * uy + (a - b - cc + d) * ux * uy;
    }
    for (let y = 0; y < 256; y++) {
        for (let x = 0; x < 256; x++) {
            const nx = x / 256, ny = y / 256;
            let f = 0, amp = 0.55, fr = 3.0;
            for (let o = 0; o < 5; o++) {
                f += amp * vnoise(nx * fr + o * 17.3, ny * fr + o * 9.1);
                amp *= 0.52; fr *= 2.13;
            }
            const dx = nx - 0.5, dy = ny - 0.5;
            const r2 = (dx * dx + dy * dy) * 4.0;
            const fall = Math.max(0, 1 - r2);
            const alpha = Math.pow(fall, 1.35) * Math.min(1, Math.max(0, (f - 0.18) * 1.9));
            const idx = (y * 256 + x) * 4;
            img.data[idx] = 255; img.data[idx + 1] = 255; img.data[idx + 2] = 255;
            img.data[idx + 3] = Math.round(255 * alpha);
        }
    }
    ctx.putImageData(img, 0, 0);
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    procTextures.smoke = tex;
    return tex;
}

function getSparkTexture() {
    if (procTextures.spark) return procTextures.spark;
    const c = document.createElement('canvas');
    c.width = 96;
    c.height = 96;
    const ctx = c.getContext('2d');
    ctx.clearRect(0, 0, 96, 96);

    const g = ctx.createRadialGradient(48, 48, 1, 48, 48, 44);
    g.addColorStop(0.0, 'rgba(255,255,255,1.0)');
    g.addColorStop(0.22, 'rgba(186,230,253,0.95)');
    g.addColorStop(0.50, 'rgba(56,189,248,0.45)');
    g.addColorStop(1.0, 'rgba(56,189,248,0.0)');
    ctx.fillStyle = g;
    ctx.beginPath();
    ctx.arc(48, 48, 44, 0, Math.PI * 2);
    ctx.fill();

    ctx.strokeStyle = 'rgba(224,242,254,0.92)';
    ctx.lineWidth = 2.0;
    const rays = 8;
    for (let i = 0; i < rays; i++) {
        const ang = (i / rays) * Math.PI * 2 + 0.15;
        const rMid = 18 + (i % 2) * 8;
        const rEnd = 34 + (i % 3) * 5;
        ctx.beginPath();
        ctx.moveTo(48, 48);
        ctx.lineTo(48 + Math.cos(ang + 0.12) * rMid, 48 + Math.sin(ang + 0.12) * rMid);
        ctx.lineTo(48 + Math.cos(ang) * rEnd, 48 + Math.sin(ang) * rEnd);
        ctx.stroke();
    }

    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    procTextures.spark = tex;
    return tex;
}

function getBeltTexture() {
    if (procTextures.belt) return procTextures.belt;
    const c = document.createElement('canvas');
    c.width = 128;
    c.height = 32;
    const ctx = c.getContext('2d');
    ctx.fillStyle = '#181c24';
    ctx.fillRect(0, 0, 128, 32);

    for (let x = 0; x < 128; x += 16) {
        ctx.fillStyle = '#2b3340';
        ctx.fillRect(x, 0, 6, 32);
        ctx.fillStyle = '#0f131a';
        ctx.fillRect(x + 6, 0, 3, 32);
    }
    ctx.fillStyle = '#475569';
    ctx.fillRect(2, 13, 22, 6);

    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.ClampToEdgeWrapping;
    tex.repeat.set(14, 1);
    tex.colorSpace = THREE.SRGBColorSpace;
    procTextures.belt = tex;
    return tex;
}

/* ---------- 3D WebGL Twin + Zero-GC Exhaust Smoke System ---------- */
const view3d = {
    useWebGL: false,
    renderer: null,
    scene: null,
    camera: null,
    engineRoot: null,
    crankGroup: null,
    camTriggerGroup: null,
    acPulleyGroup: null,
    acClutchGroup: null,
    idlerPulleyGroup: null,
    turboTurbineWheel: null,
    turboCompWheel: null,
    tailpipeAnchor: null,
    exhaustHotMat: null,
    acCoilMat: null,
    ckpProbeMat: null,
    cmpProbeMat: null,
    cylObjects: [],
    linerMaterials: [],
    disposables: [],
    target: null,
    shaftMid: 0,
    camTheta: 0.68,
    camPhi: 1.15,
    camRadius: 0.68,
    pointers: new Map(),
    prevPinchDist: null,
    ctx2d: null,
    // Dynamic motion & flame tracking (zero per-frame heap alloc)
    turboAngle: 0,
    acClutchAngle: 0,
    acClutchZBase: 0,
    cylPeakSmooth: new Float32Array(16),
    cylCyclePeak: new Float32Array(16),
    cylSparkAlpha: new Float32Array(16),
    cylInjAlpha: new Float32Array(16),
    cylPrev720: new Float32Array(16),
    lastExhTempK: 300,
    manifoldSkinTempK: 298.15,
    lastOpacityPct: 0,
};

// Pre-allocated scratch math objects (zero GC)
const tmpVecPos = new THREE.Vector3();
const tmpVecDir = new THREE.Vector3();
const tmpQuat = new THREE.Quaternion();

// Zero-GC Pooled 3D Exhaust Smoke Plume (200 procedural sprites)
const smokeSys = {
    group: null,
    initialized: false,
    spawnAccum: 0,
    rngState: 1337,
    sprites: new Array(SMOKE_POOL_SIZE),
    mats: new Array(SMOKE_POOL_SIZE),
    active: new Uint8Array(SMOKE_POOL_SIZE),
    age: new Float32Array(SMOKE_POOL_SIZE),
    life: new Float32Array(SMOKE_POOL_SIZE),
    px: new Float32Array(SMOKE_POOL_SIZE),
    py: new Float32Array(SMOKE_POOL_SIZE),
    pz: new Float32Array(SMOKE_POOL_SIZE),
    vx: new Float32Array(SMOKE_POOL_SIZE),
    vy: new Float32Array(SMOKE_POOL_SIZE),
    vz: new Float32Array(SMOKE_POOL_SIZE),
    size0: new Float32Array(SMOKE_POOL_SIZE),
    rotSpeed: new Float32Array(SMOKE_POOL_SIZE),
    cr: new Float32Array(SMOKE_POOL_SIZE),
    cg: new Float32Array(SMOKE_POOL_SIZE),
    cb: new Float32Array(SMOKE_POOL_SIZE),
    alpha0: new Float32Array(SMOKE_POOL_SIZE),
    species: new Uint8Array(SMOKE_POOL_SIZE), /* 0 black, 1 blue, 2 white */
    tempK: new Float32Array(SMOKE_POOL_SIZE),
    size: new Float32Array(SMOKE_POOL_SIZE),
    seed: new Float32Array(SMOKE_POOL_SIZE),
};

function fastRand() {
    let x = smokeSys.rngState | 0;
    x ^= x << 13;
    x ^= x >>> 17;
    x ^= x << 5;
    smokeSys.rngState = x;
    return ((x >>> 0) & 0xffffff) / 16777216.0;
}

function initSmokePool(scene) {
    if (smokeSys.initialized) return;
    const tex = getSmokeTexture();
    const grp = new THREE.Group();
    grp.name = 'ExhaustSmokePool';
    for (let i = 0; i < SMOKE_POOL_SIZE; i++) {
        const mat = new THREE.SpriteMaterial({
            map: tex,
            color: 0xffffff,
            transparent: true,
            opacity: 0,
            depthWrite: false,
        });
        const sp = new THREE.Sprite(mat);
        sp.visible = false;
        sp.scale.set(0.04, 0.04, 1);
        grp.add(sp);
        smokeSys.mats[i] = mat;
        smokeSys.sprites[i] = sp;
    }
    scene.add(grp);
    smokeSys.group = grp;
    smokeSys.initialized = true;
}

function resetSmokePool() {
    smokeSys.spawnAccum = 0;
    for (let i = 0; i < SMOKE_POOL_SIZE; i++) {
        smokeSys.active[i] = 0;
        if (smokeSys.sprites[i]) {
            smokeSys.sprites[i].visible = false;
        }
    }
}

function spawnSmokeParticle(exX, exY, exZ, dirX, dirY, dirZ, vJet, species, alpha, tempK) {
    let slot = -1;
    let oldestAge = -1;
    let oldestIdx = 0;
    for (let i = 0; i < SMOKE_POOL_SIZE; i++) {
        if (smokeSys.active[i] === 0) { slot = i; break; }
        if (smokeSys.age[i] > oldestAge) { oldestAge = smokeSys.age[i]; oldestIdx = i; }
    }
    if (slot < 0) slot = oldestIdx;

    // Turbulent jet spread: lateral velocity dispersion ~8% of jet speed.
    const spread = 0.08 * vJet + 0.01;
    const speed = vJet * (0.85 + 0.30 * fastRand());
    smokeSys.active[slot] = 1;
    smokeSys.age[slot] = 0;
    smokeSys.life[slot] = 1.8 + 1.4 * fastRand();
    smokeSys.px[slot] = exX + (fastRand() - 0.5) * 0.012;
    smokeSys.py[slot] = exY + (fastRand() - 0.5) * 0.012;
    smokeSys.pz[slot] = exZ + (fastRand() - 0.5) * 0.012;
    smokeSys.vx[slot] = dirX * speed + (fastRand() - 0.5) * spread;
    smokeSys.vy[slot] = dirY * speed + (fastRand() - 0.5) * spread;
    smokeSys.vz[slot] = dirZ * speed + (fastRand() - 0.5) * spread;
    smokeSys.size0[slot] = 0.030 + 0.014 * fastRand();
    smokeSys.size[slot] = smokeSys.size0[slot];
    smokeSys.rotSpeed[slot] = (fastRand() - 0.5) * 1.2;
    smokeSys.species[slot] = species;
    smokeSys.tempK[slot] = tempK;
    smokeSys.seed[slot] = fastRand() * 6.2831853;
    // Species albedo: soot near-black, oil mist blue-grey, steam/HC white.
    if (species === 0) { smokeSys.cr[slot] = 0.07; smokeSys.cg[slot] = 0.07; smokeSys.cb[slot] = 0.08; }
    else if (species === 1) { smokeSys.cr[slot] = 0.38; smokeSys.cg[slot] = 0.52; smokeSys.cb[slot] = 0.72; }
    else { smokeSys.cr[slot] = 0.93; smokeSys.cg[slot] = 0.95; smokeSys.cb[slot] = 0.98; }
    smokeSys.alpha0[slot] = alpha * (0.85 + 0.30 * fastRand());

    const sp = smokeSys.sprites[slot];
    const mat = smokeSys.mats[slot];
    mat.color.setRGB(smokeSys.cr[slot], smokeSys.cg[slot], smokeSys.cb[slot]);
    mat.opacity = 0;
    mat.rotation = fastRand() * Math.PI * 2;
    sp.position.set(smokeSys.px[slot], smokeSys.py[slot], smokeSys.pz[slot]);
    sp.scale.set(smokeSys.size0[slot], smokeSys.size0[slot], 1);
    sp.visible = true;
}

/* Exhaust plume driven only by plant physics (M10 Task 4): ejection
 * velocity mdot/(rho_exh*A_tail) pulsed by the 1D collector wave,
 * species sampled from extinction fractions, per-particle temperature
 * buoyancy g*(T_p-T_amb)/T_amb, size-dependent drag, entrainment
 * growth with alpha dilution ~(size0/size)^2, deterministic curl.
 * VIS_SCALE maps real m/s to scene units (engine ~0.6 units); it is a
 * declared display scaling, not a physics input. Zero per-frame alloc:
 * preallocated typed arrays, no objects/closures created here. */
const PLUME_VIS_SCALE = 0.055;
const PLUME_A_TAIL_M2 = Math.PI * 0.03 * 0.03; /* 60 mm tailpipe */
function updateSmokeSystem(dt, exhMdot, exhTempK, tAmbK, opacityPct,
                           blackFrac, blueFrac, whiteFrac, wavePa,
                           mdotSoot, mdotOil, mdotWhite) {
    if (!smokeSys.initialized || !view3d.tailpipeAnchor) return;
    const stepDt = Math.min(0.05, Math.max(0.0005, dt));
    const tAmb = (tAmbK > 200) ? tAmbK : 298.15;
    const tExh = (exhTempK > 250) ? exhTempK : tAmb;

    view3d.tailpipeAnchor.getWorldPosition(tmpVecPos);
    view3d.tailpipeAnchor.getWorldQuaternion(tmpQuat);
    tmpVecDir.set(0, 0.14, -1.0).normalize().applyQuaternion(tmpQuat);

    const mdot = Math.max(0, exhMdot);
    if (mdot > 1e-5) {
        const rhoExh = 101325.0 / (288.0 * tExh);
        let vJet = (mdot / (rhoExh * PLUME_A_TAIL_M2)) * PLUME_VIS_SCALE;
        // Collector pressure wave pulses the jet (exhaust blowdown).
        const pulse = 1.0 + Math.max(-0.5, Math.min(1.5, wavePa / 20000.0)) * 0.6;
        vJet *= pulse;
        if (vJet > 2.2) vJet = 2.2;
        const opNorm = Math.min(1, Math.max(0, opacityPct / 100.0));
        // Spawn rate from carrier flow; clean exhaust still emits faint
        // condensate carrier particles, aerosol load raises the rate.
        const aerosol = Math.max(0, mdotSoot) + Math.max(0, mdotOil) + Math.max(0, mdotWhite);
        let emitRate = mdot / 0.0012 * (0.30 + 0.70 * opNorm) + aerosol * 4000.0;
        if (emitRate > 110) emitRate = 110;
        const sumFrac = blackFrac + blueFrac + whiteFrac;
        const pBlack = (sumFrac > 0.02) ? blackFrac / sumFrac : 0;
        const pBlue = (sumFrac > 0.02) ? blueFrac / sumFrac : 0;
        // Per-particle alpha from Beer-Lambert opacity, species-weighted.
        const baseAlpha = 0.03 + 0.75 * Math.pow(opNorm, 0.7);
        smokeSys.spawnAccum += emitRate * stepDt;
        let spawned = 0;
        while (smokeSys.spawnAccum >= 1.0 && spawned < 8) {
            smokeSys.spawnAccum -= 1.0;
            const u = fastRand();
            const species = (u < pBlack) ? 0 : ((u < pBlack + pBlue) ? 1 : 2);
            const spAlpha = baseAlpha * (species === 0 ? 1.0 : (species === 1 ? 0.75 : 0.55));
            spawnSmokeParticle(tmpVecPos.x, tmpVecPos.y, tmpVecPos.z,
                tmpVecDir.x, tmpVecDir.y, tmpVecDir.z,
                vJet, species, spAlpha, tExh);
            spawned++;
        }
        if (smokeSys.spawnAccum > 8.0) smokeSys.spawnAccum = 8.0;
    }

    for (let i = 0; i < SMOKE_POOL_SIZE; i++) {
        if (smokeSys.active[i] === 0) continue;
        const newAge = smokeSys.age[i] + stepDt;
        const life = smokeSys.life[i];
        if (newAge >= life) {
            smokeSys.active[i] = 0;
            smokeSys.sprites[i].visible = false;
            continue;
        }
        smokeSys.age[i] = newAge;
        const t = newAge / life;
        const size = smokeSys.size[i];
        const vx = smokeSys.vx[i], vy = smokeSys.vy[i], vz = smokeSys.vz[i];
        const speed = Math.sqrt(vx * vx + vy * vy + vz * vz);

        // Particle temperature relaxes to ambient (entrainment mixing).
        const tauMix = 0.30 + 2.2 * size;
        smokeSys.tempK[i] += (tAmb - smokeSys.tempK[i]) * (1 - Math.exp(-stepDt / tauMix));
        // Buoyancy from density deficit of the hot parcel.
        const buoy = 9.81 * (smokeSys.tempK[i] - tAmb) / tAmb * PLUME_VIS_SCALE * 6.0;
        // Drag: smaller parcels decelerate faster (area/mass ~ 1/size).
        const dragK = 0.55 / (size * 8.0 + 0.35);
        const drag = Math.exp(-dragK * stepDt);
        // Deterministic curl: divergence-free-ish swirl growing with age.
        const ph = smokeSys.seed[i];
        const curlA = 0.30 * t * stepDt;
        const curlX = Math.sin(3.1 * smokeSys.py[i] * 8.0 + newAge * 2.3 + ph) * curlA;
        const curlY = Math.sin(2.7 * smokeSys.pz[i] * 8.0 + newAge * 1.9 + ph * 1.7) * curlA * 0.6;
        const curlZ = Math.cos(3.4 * smokeSys.px[i] * 8.0 + newAge * 2.6 + ph) * curlA;

        smokeSys.vx[i] = vx * drag + curlX;
        smokeSys.vy[i] = vy * drag + buoy * stepDt + curlY;
        smokeSys.vz[i] = vz * drag + curlZ;
        smokeSys.px[i] += smokeSys.vx[i] * stepDt;
        smokeSys.py[i] += smokeSys.vy[i] * stepDt;
        smokeSys.pz[i] += smokeSys.vz[i] * stepDt;

        // Entrainment growth: dR/dt ~ 0.10*|v_rel| + turbulent diffusion.
        const newSize = size + (0.10 * speed + 0.018) * stepDt;
        smokeSys.size[i] = newSize;
        const fadeIn = Math.min(1, t / 0.08);
        const fadeOut = Math.pow(1 - t, 1.2);
        const dilution = Math.pow(smokeSys.size0[i] / newSize, 1.6);
        const sp = smokeSys.sprites[i];
        const mat = smokeSys.mats[i];
        sp.position.set(smokeSys.px[i], smokeSys.py[i], smokeSys.pz[i]);
        sp.scale.set(newSize, newSize, 1);
        mat.rotation += smokeSys.rotSpeed[i] * stepDt;
        mat.opacity = smokeSys.alpha0[i] * fadeIn * fadeOut * Math.max(0.12, dilution);
    }
}

/* ---------- Procedural Mechanical Geometry Helpers ---------- */
function trackDisposable(obj) {
    view3d.disposables.push(obj);
    return obj;
}

function disposeSceneObjects() {
    if (view3d.engineRoot && view3d.scene) {
        view3d.scene.remove(view3d.engineRoot);
    }
    for (const obj of view3d.disposables) {
        if (obj && typeof obj.dispose === 'function') {
            obj.dispose();
        }
    }
    view3d.disposables = [];
    view3d.cylObjects = [];
    view3d.linerMaterials = [];
    view3d.crankGroup = null;
    view3d.camTriggerGroup = null;
    view3d.acPulleyGroup = null;
    view3d.acClutchGroup = null;
    view3d.idlerPulleyGroup = null;
    view3d.turboTurbineWheel = null;
    view3d.turboCompWheel = null;
    view3d.tailpipeAnchor = null;
    view3d.exhaustHotMat = null;
    view3d.acCoilMat = null;
    view3d.ckpProbeMat = null;
    view3d.cmpProbeMat = null;
    view3d.engineRoot = null;
    resetSmokePool();
}

function create60Minus2Geometry(rBase, rTip, depth) {
    const nTeeth = 60;
    const shape = new THREE.Shape();
    const step = (Math.PI * 2) / nTeeth;
    for (let i = 0; i < nTeeth; i++) {
        const a0 = i * step;
        const a1 = a0 + step * 0.22;
        const a2 = a0 + step * 0.56;
        const a3 = a0 + step * 0.78;
        const isMissing = i >= 58;
        const rOut = isMissing ? rBase : rTip;
        if (i === 0) {
            shape.moveTo(Math.cos(a0) * rBase, Math.sin(a0) * rBase);
        } else {
            shape.lineTo(Math.cos(a0) * rBase, Math.sin(a0) * rBase);
        }
        shape.lineTo(Math.cos(a1) * rOut, Math.sin(a1) * rOut);
        shape.lineTo(Math.cos(a2) * rOut, Math.sin(a2) * rOut);
        shape.lineTo(Math.cos(a3) * rBase, Math.sin(a3) * rBase);
    }
    shape.closePath();

    const hole = new THREE.Path();
    hole.absarc(0, 0, rBase * 0.78, 0, Math.PI * 2, true);
    shape.holes.push(hole);

    const geo = new THREE.ExtrudeGeometry(shape, {
        depth,
        bevelEnabled: false,
        curveSegments: 1,
    });
    geo.translate(0, 0, -0.5 * depth);
    return geo;
}

function createSerpentineBeltCurve(pulleys, zPlane) {
    // pulleys ordered CCW around belt loop: { x, y, r }
    const pts = [];
    const n = pulleys.length;
    for (let i = 0; i < n; i++) {
        const pPrev = pulleys[(i - 1 + n) % n];
        const pCur = pulleys[i];
        const pNext = pulleys[(i + 1) % n];
        const aIn = Math.atan2(pCur.y - pPrev.y, pCur.x - pPrev.x) - Math.PI * 0.5;
        const aOut = Math.atan2(pNext.y - pCur.y, pNext.x - pCur.x) - Math.PI * 0.5;
        let dAng = aOut - aIn;
        while (dAng < 0) dAng += Math.PI * 2;
        while (dAng > Math.PI * 2) dAng -= Math.PI * 2;
        const segs = 5;
        for (let s = 0; s <= segs; s++) {
            const a = aIn + (dAng * s) / segs;
            pts.push(new THREE.Vector3(
                pCur.x + Math.cos(a) * pCur.r,
                pCur.y + Math.sin(a) * pCur.r,
                zPlane
            ));
        }
    }
    return new THREE.CatmullRomCurve3(pts, true, 'centripetal', 0.2);
}

function createTurbineWheelGroup(rOuter, hubMat, bladeMat) {
    const grp = new THREE.Group();
    const hubGeo = trackDisposable(new THREE.CylinderGeometry(rOuter * 0.28, rOuter * 0.36, 0.016, 14));
    hubGeo.rotateX(Math.PI * 0.5);
    grp.add(new THREE.Mesh(hubGeo, hubMat));

    const bladeGeo = trackDisposable(new THREE.BoxGeometry(rOuter * 0.72, 0.0022, 0.011));
    const nBlades = 9;
    for (let i = 0; i < nBlades; i++) {
        const b = new THREE.Mesh(bladeGeo, bladeMat);
        const ang = (i / nBlades) * Math.PI * 2;
        b.position.set(Math.cos(ang) * rOuter * 0.52, Math.sin(ang) * rOuter * 0.52, 0);
        b.rotation.z = ang;
        b.rotation.x = 0.42;
        grp.add(b);
    }
    return grp;
}

function computeCylinderZDrawOffsets(cylList) {
    const zDraws = cylList.map((c) => c.z);
    for (let i = 0; i < cylList.length; i++) {
        for (let j = i + 1; j < cylList.length; j++) {
            if (Math.abs(cylList[i].z - cylList[j].z) < 0.005) {
                zDraws[i] = cylList[i].z + (cylList[i].bank >= 0 ? 0.011 : -0.011);
                zDraws[j] = cylList[j].z + (cylList[j].bank >= 0 ? 0.011 : -0.011);
            }
        }
    }
    return zDraws;
}

function updateCameraFromSpherical() {
    if (!view3d.camera) return;
    const sinPhi = Math.sin(view3d.camPhi);
    const cosPhi = Math.cos(view3d.camPhi);
    const sinTh = Math.sin(view3d.camTheta);
    const cosTh = Math.cos(view3d.camTheta);
    const r = view3d.camRadius;
    const t = view3d.target;
    view3d.camera.position.set(
        t.x + r * sinPhi * sinTh,
        t.y + r * cosPhi,
        t.z + r * sinPhi * cosTh
    );
    view3d.camera.lookAt(t);
}

function setCameraPreset(preset) {
    const span = Math.max(0.32, (state.nCyl * 0.068) + 0.30);
    const baseDist = Math.min(1.45, Math.max(0.54, span));
    if (preset === 'iso') {
        view3d.camTheta = 0.72;
        view3d.camPhi = 1.15;
        view3d.camRadius = baseDist;
    } else if (preset === 'front') {
        view3d.camTheta = 0.0;
        view3d.camPhi = 1.42;
        view3d.camRadius = baseDist * 0.92;
    } else if (preset === 'side') {
        view3d.camTheta = Math.PI * 0.5;
        view3d.camPhi = 1.36;
        view3d.camRadius = baseDist * 1.12;
    } else if (preset === 'rear') {
        view3d.camTheta = Math.PI - 0.38;
        view3d.camPhi = 1.24;
        view3d.camRadius = baseDist * 1.05;
    } else if (preset === 'top') {
        view3d.camTheta = 0.0;
        view3d.camPhi = 0.22;
        view3d.camRadius = baseDist * 1.08;
    }
    updateCameraFromSpherical();
}

function buildWebGLEngineScene() {
    if (!view3d.useWebGL) return;
    disposeSceneObjects();

    const g = state.geom;
    const nCyl = state.nCyl;
    const zDraws = computeCylinderZDrawOffsets(g.cyl);
    const isDiesel = isDieselActive();

    const root = new THREE.Group();
    view3d.engineRoot = root;
    syncGlbMapperAndRig();

    const crankMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x6c7a8e,
        metalness: 0.85,
        roughness: 0.28,
    }));
    const pinMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0xd1d8e0,
        metalness: 0.92,
        roughness: 0.16,
    }));
    const cwMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x3b4658,
        metalness: 0.72,
        roughness: 0.44,
    }));
    const darkMetalMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x242c38,
        metalness: 0.78,
        roughness: 0.42,
    }));
    const alloyMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0xaab7c8,
        metalness: 0.88,
        roughness: 0.24,
    }));
    const pistonMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0xc9d4e3,
        metalness: 0.82,
        roughness: 0.24,
    }));
    const ringMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0xf59e0b,
        metalness: 0.85,
        roughness: 0.25,
    }));
    const rodMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x94a3b8,
        metalness: 0.78,
        roughness: 0.34,
    }));
    const valveInMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        metalness: 0.65,
        roughness: 0.25,
        emissive: 0x082f49,
        emissiveIntensity: 0.4,
    }));
    const valveExMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0xf97316,
        metalness: 0.65,
        roughness: 0.25,
        emissive: 0x431407,
        emissiveIntensity: 0.4,
    }));
    const deckMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x334155,
        metalness: 0.6,
        roughness: 0.45,
        transparent: true,
        opacity: 0.42,
    }));
    const ceramicMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0xe2e8f0,
        metalness: 0.1,
        roughness: 0.35,
    }));
    const exhaustHotMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x433b38,
        metalness: 0.72,
        roughness: 0.52,
        emissive: 0x000000,
        emissiveIntensity: 0.0,
    }));
    view3d.exhaustHotMat = exhaustHotMat;

    const beltMat = trackDisposable(new THREE.MeshStandardMaterial({
        map: getBeltTexture(),
        color: 0xd1d5db,
        metalness: 0.12,
        roughness: 0.86,
    }));
    const acCoilMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x1e293b,
        metalness: 0.5,
        roughness: 0.4,
        emissive: 0x10b981,
        emissiveIntensity: 0.0,
    }));
    view3d.acCoilMat = acCoilMat;

    const ckpProbeMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x22c55e,
        emissive: 0x22c55e,
        emissiveIntensity: 0.2,
    }));
    view3d.ckpProbeMat = ckpProbeMat;

    const cmpProbeMat = trackDisposable(new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        emissive: 0x38bdf8,
        emissiveIntensity: 0.2,
    }));
    view3d.cmpProbeMat = cmpProbeMat;

    let zMin = 0;
    let zMax = 0;
    for (let k = 0; k < nCyl; k++) {
        zMin = Math.min(zMin, zDraws[k]);
        zMax = Math.max(zMax, zDraws[k]);
    }
    const shaftLen = (zMax - zMin) + 0.16;
    const shaftMid = 0.5 * (zMin + zMax);
    view3d.shaftMid = shaftMid;

    /* --- Crankshaft + Rear 60-2 Flywheel + Front Crank Pulley --- */
    const crankGroup = new THREE.Group();
    view3d.crankGroup = crankGroup;

    const mainShaftGeo = trackDisposable(new THREE.CylinderGeometry(0.017, 0.017, shaftLen, 20));
    mainShaftGeo.rotateX(Math.PI * 0.5);
    const mainShaft = new THREE.Mesh(mainShaftGeo, crankMat);
    mainShaft.position.set(0, 0, shaftMid);
    crankGroup.add(mainShaft);

    const zFly = zMin - 0.068;
    const fwGeo = trackDisposable(new THREE.CylinderGeometry(0.079, 0.079, 0.012, 36));
    fwGeo.rotateX(Math.PI * 0.5);
    const flywheel = new THREE.Mesh(fwGeo, cwMat);
    flywheel.position.set(0, 0, zFly);
    crankGroup.add(flywheel);

    // 6 flywheel bolts to make rotation visually crisp
    const fwBoltGeo = trackDisposable(new THREE.CylinderGeometry(0.004, 0.004, 0.015, 8));
    fwBoltGeo.rotateX(Math.PI * 0.5);
    for (let b = 0; b < 6; b++) {
        const ang = (b / 6) * Math.PI * 2;
        const bolt = new THREE.Mesh(fwBoltGeo, pinMat);
        bolt.position.set(Math.cos(ang) * 0.032, Math.sin(ang) * 0.032, zFly - 0.001);
        crankGroup.add(bolt);
    }

    // Rear 60-2 Toothed Trigger Ring
    const teeth60_2Geo = trackDisposable(create60Minus2Geometry(0.079, 0.088, 0.008));
    const trigRing = new THREE.Mesh(teeth60_2Geo, ringMat);
    trigRing.position.set(0, 0, zFly);
    crankGroup.add(trigRing);

    // Front Crank Harmonic Damper / Serpentine Pulley
    const zFront = zMax + 0.064;
    const pulleyGeo = trackDisposable(new THREE.CylinderGeometry(0.036, 0.036, 0.018, 28));
    pulleyGeo.rotateX(Math.PI * 0.5);
    const frontPulley = new THREE.Mesh(pulleyGeo, darkMetalMat);
    frontPulley.position.set(0, 0, zFront);
    crankGroup.add(frontPulley);

    const damperHubGeo = trackDisposable(new THREE.CylinderGeometry(0.022, 0.022, 0.020, 20));
    damperHubGeo.rotateX(Math.PI * 0.5);
    const damperHub = new THREE.Mesh(damperHubGeo, alloyMat);
    damperHub.position.set(0, 0, zFront + 0.001);
    crankGroup.add(damperHub);

    const timingMarkGeo = trackDisposable(new THREE.BoxGeometry(0.005, 0.012, 0.004));
    const timingMark = new THREE.Mesh(timingMarkGeo, ringMat);
    timingMark.position.set(0, 0.028, zFront + 0.009);
    crankGroup.add(timingMark);

    const pinGeo = trackDisposable(new THREE.CylinderGeometry(0.0145, 0.0145, 0.026, 20));
    pinGeo.rotateX(Math.PI * 0.5);
    const webGeo = trackDisposable(new THREE.BoxGeometry(0.032, g.r + 0.030, 0.008));
    const cwGeo = trackDisposable(new THREE.CylinderGeometry(0.046, 0.046, 0.011, 20, 1, false, -0.85, 1.7));
    cwGeo.rotateX(Math.PI * 0.5);

    for (let k = 0; k < nCyl; k++) {
        const pinPhase = g.cyl[k].pin;
        const z = zDraws[k];
        const px = g.r * Math.sin(pinPhase);
        const py = g.r * Math.cos(pinPhase);

        const pinMesh = new THREE.Mesh(pinGeo, pinMat);
        pinMesh.position.set(px, py, z);
        crankGroup.add(pinMesh);

        for (const wz of [-0.016, 0.016]) {
            const web = new THREE.Mesh(webGeo, crankMat);
            web.position.set(0.5 * px, 0.5 * py, z + wz);
            web.rotation.z = -pinPhase;
            crankGroup.add(web);
        }

        const cw = new THREE.Mesh(cwGeo, cwMat);
        cw.position.set(0, 0, z);
        cw.rotation.z = -pinPhase + Math.PI;
        crankGroup.add(cw);
    }

    root.add(crankGroup);

    /* --- Rear CKP Probe + CMP Half-Speed Cam Wheel & Probe --- */
    const boreR = 0.5 * g.B;
    const pistonH = 0.044;
    const crownTopOffset = 0.018;
    const headDeckY = g.sTdc + crownTopOffset + 0.011;
    const linerLen = (g.S + pistonH + 0.022);
    const linerCenterY = 0.5 * (g.sTdc + (g.sTdc - g.S)) + 0.002;

    const ckpBodyGeo = trackDisposable(new THREE.CylinderGeometry(0.0055, 0.0055, 0.030, 12));
    ckpBodyGeo.rotateZ(Math.PI * 0.5);
    const ckpProbe = new THREE.Group();
    ckpProbe.position.set(0.104, -0.016, zFly);
    ckpProbe.rotation.z = -0.15;
    ckpProbe.add(new THREE.Mesh(ckpBodyGeo, darkMetalMat));
    const ckpLedGeo = trackDisposable(new THREE.SphereGeometry(0.004, 10, 10));
    const ckpLed = new THREE.Mesh(ckpLedGeo, ckpProbeMat);
    ckpLed.position.set(0.016, 0, 0);
    ckpProbe.add(ckpLed);
    root.add(ckpProbe);

    // CMP Camshaft 2:1 trigger wheel & Hall sensor at rear of head
    const cmpCenterY = headDeckY + 0.046;
    const cmpCenterX = (g.cyl[0].bank !== 0) ? 0.0 : -0.018;
    const camTriggerGroup = new THREE.Group();
    camTriggerGroup.position.set(cmpCenterX, cmpCenterY, zFly + 0.028);
    const camHubGeo = trackDisposable(new THREE.CylinderGeometry(0.022, 0.022, 0.007, 20));
    camHubGeo.rotateX(Math.PI * 0.5);
    camTriggerGroup.add(new THREE.Mesh(camHubGeo, cwMat));
    const camToothGeo = trackDisposable(new THREE.BoxGeometry(0.008, 0.010, 0.007));
    const camTooth = new THREE.Mesh(camToothGeo, ringMat);
    camTooth.position.set(0, 0.024, 0);
    camTriggerGroup.add(camTooth);
    view3d.camTriggerGroup = camTriggerGroup;
    root.add(camTriggerGroup);

    const cmpProbe = new THREE.Group();
    cmpProbe.position.set(cmpCenterX, cmpCenterY + 0.042, zFly + 0.028);
    const cmpBodyGeo = trackDisposable(new THREE.CylinderGeometry(0.0045, 0.0045, 0.024, 10));
    cmpProbe.add(new THREE.Mesh(cmpBodyGeo, darkMetalMat));
    const cmpLed = new THREE.Mesh(ckpLedGeo, cmpProbeMat);
    cmpLed.position.set(0, 0.013, 0);
    cmpProbe.add(cmpLed);
    root.add(cmpProbe);

    /* --- Front Serpentine Belt, Idler/Alternator & A/C Compressor + Clutch --- */
    const acX = -0.122;
    const acY = -0.014;
    const idlerX = 0.112;
    const idlerY = 0.062;

    // Upper Idler / Alternator Pulley
    const idlerGroup = new THREE.Group();
    idlerGroup.position.set(idlerX, idlerY, zFront);
    const idlerGeo = trackDisposable(new THREE.CylinderGeometry(0.025, 0.025, 0.016, 22));
    idlerGeo.rotateX(Math.PI * 0.5);
    idlerGroup.add(new THREE.Mesh(idlerGeo, alloyMat));
    const idlerMark = new THREE.Mesh(
        trackDisposable(new THREE.BoxGeometry(0.004, 0.014, 0.004)),
        darkMetalMat
    );
    idlerMark.position.set(0, 0.012, 0.009);
    idlerGroup.add(idlerMark);
    view3d.idlerPulleyGroup = idlerGroup;
    root.add(idlerGroup);

    // A/C Compressor Stationary Body & Bracket
    const acBodyGeo = trackDisposable(new THREE.CylinderGeometry(0.034, 0.034, 0.068, 20));
    acBodyGeo.rotateX(Math.PI * 0.5);
    const acBody = new THREE.Mesh(acBodyGeo, alloyMat);
    acBody.position.set(acX, acY, zFront - 0.046);
    root.add(acBody);

    const acBracketGeo = trackDisposable(new THREE.BoxGeometry(0.095, 0.018, 0.024));
    const acBracket = new THREE.Mesh(acBracketGeo, darkMetalMat);
    acBracket.position.set(acX * 0.52, acY + 0.008, zFront - 0.036);
    root.add(acBracket);

    // Electromagnetic clutch coil ring
    const acCoilGeo = trackDisposable(new THREE.TorusGeometry(0.024, 0.0032, 8, 24));
    const acCoil = new THREE.Mesh(acCoilGeo, acCoilMat);
    acCoil.position.set(acX, acY, zFront + 0.009);
    root.add(acCoil);

    // Spinning A/C Belt Pulley Sheave (always driven by belt)
    const acPulleyGroup = new THREE.Group();
    acPulleyGroup.position.set(acX, acY, zFront);
    const acPulleyGeo = trackDisposable(new THREE.CylinderGeometry(0.030, 0.030, 0.015, 24));
    acPulleyGeo.rotateX(Math.PI * 0.5);
    acPulleyGroup.add(new THREE.Mesh(acPulleyGeo, darkMetalMat));
    const acRimBolt = new THREE.Mesh(
        trackDisposable(new THREE.BoxGeometry(0.004, 0.010, 0.003)),
        alloyMat
    );
    acRimBolt.position.set(0, 0.024, 0.008);
    acPulleyGroup.add(acRimBolt);
    view3d.acPulleyGroup = acPulleyGroup;
    root.add(acPulleyGroup);

    // A/C Clutch Pressure Plate (3-arm hub, pulls inward & locks with pulley when engaged)
    const acClutchGroup = new THREE.Group();
    view3d.acClutchZBase = zFront + 0.0135;
    acClutchGroup.position.set(acX, acY, view3d.acClutchZBase);
    const hubDiscGeo = trackDisposable(new THREE.CylinderGeometry(0.022, 0.022, 0.004, 18));
    hubDiscGeo.rotateX(Math.PI * 0.5);
    acClutchGroup.add(new THREE.Mesh(hubDiscGeo, crankMat));
    const armGeo = trackDisposable(new THREE.BoxGeometry(0.007, 0.022, 0.004));
    for (let a = 0; a < 3; a++) {
        const ang = (a / 3) * Math.PI * 2;
        const arm = new THREE.Mesh(armGeo, pinMat);
        arm.position.set(Math.cos(ang) * 0.011, Math.sin(ang) * 0.011, 0.002);
        arm.rotation.z = ang - Math.PI * 0.5;
        acClutchGroup.add(arm);
    }
    const centerNutGeo = trackDisposable(new THREE.CylinderGeometry(0.006, 0.006, 0.008, 6));
    centerNutGeo.rotateX(Math.PI * 0.5);
    acClutchGroup.add(new THREE.Mesh(centerNutGeo, ringMat));
    view3d.acClutchGroup = acClutchGroup;
    root.add(acClutchGroup);

    // Serpentine Belt Curve around Crank -> Idler -> A/C
    const beltCurve = createSerpentineBeltCurve([
        { x: 0, y: 0, r: 0.0375 },
        { x: idlerX, y: idlerY, r: 0.0265 },
        { x: acX, y: acY, r: 0.0315 },
    ], 0);
    const beltGeo = trackDisposable(new THREE.TubeGeometry(beltCurve, 64, 0.0048, 6, true));
    const beltMesh = new THREE.Mesh(beltGeo, beltMat);
    beltMesh.scale.set(1, 1, 1.6);
    beltMesh.position.z = zFront;
    root.add(beltMesh);

    /* --- Cylinders, Pistons, Rods, Glass Liners, Spark/Inj/Flame --- */
    const pistonGeo = trackDisposable(new THREE.CylinderGeometry(boreR * 0.94, boreR * 0.94, pistonH, 28));
    const compRingGeo = trackDisposable(new THREE.TorusGeometry(boreR * 0.955, 0.0014, 8, 28));
    compRingGeo.rotateX(Math.PI * 0.5);
    const wristGeo = trackDisposable(new THREE.CylinderGeometry(0.009, 0.009, boreR * 1.4, 14));
    wristGeo.rotateX(Math.PI * 0.5);
    const rodBeamGeo = trackDisposable(new THREE.BoxGeometry(0.013, g.l, 0.011));
    const rodEndGeo = trackDisposable(new THREE.CylinderGeometry(0.019, 0.019, 0.016, 20));
    rodEndGeo.rotateX(Math.PI * 0.5);
    const rodSmallGeo = trackDisposable(new THREE.CylinderGeometry(0.012, 0.012, 0.015, 16));
    rodSmallGeo.rotateX(Math.PI * 0.5);
    const linerGeo = trackDisposable(new THREE.CylinderGeometry(boreR * 1.03, boreR * 1.03, linerLen, 28, 1, true));
    const gasGeo = trackDisposable(new THREE.CylinderGeometry(boreR * 0.91, boreR * 0.91, 1.0, 24));
    const valveHeadGeo = trackDisposable(new THREE.CylinderGeometry(0.013, 0.011, 0.004, 18));
    const valveStemGeo = trackDisposable(new THREE.CylinderGeometry(0.003, 0.003, 0.046, 10));
    const headRailGeo = trackDisposable(new THREE.BoxGeometry(g.B * 1.15, 0.014, 0.068));

    const plugInsGeo = trackDisposable(new THREE.CylinderGeometry(0.0045, 0.0045, 0.022, 12));
    const plugHexGeo = trackDisposable(new THREE.CylinderGeometry(0.007, 0.007, 0.008, 6));
    const plugTipGeo = trackDisposable(new THREE.CylinderGeometry(0.0022, 0.0022, 0.010, 10));
    const injBodyGeo = trackDisposable(new THREE.CylinderGeometry(0.0055, 0.004, 0.024, 12));
    const sprayConeGeo = trackDisposable(new THREE.ConeGeometry(boreR * 0.36, 0.042, 18, 1, true));
    const sparkCoreGeo = trackDisposable(new THREE.SphereGeometry(0.0055, 10, 10));
    const sparkTex = getSparkTexture();

    for (let k = 0; k < nCyl; k++) {
        const cylGroup = new THREE.Group();
        cylGroup.position.set(0, 0, zDraws[k]);
        cylGroup.rotation.z = -g.cyl[k].bank;

        const linerMat = trackDisposable(new THREE.MeshStandardMaterial({
            color: 0x64748b,
            metalness: 0.4,
            roughness: 0.25,
            transparent: true,
            opacity: state.glassLiners ? 0.16 : 0.68,
            side: THREE.DoubleSide,
            depthWrite: false,
        }));
        view3d.linerMaterials.push(linerMat);

        const liner = new THREE.Mesh(linerGeo, linerMat);
        liner.position.set(g.ePin, linerCenterY, 0);
        cylGroup.add(liner);

        const headRail = new THREE.Mesh(headRailGeo, deckMat);
        headRail.position.set(g.ePin, headDeckY + 0.007, 0);
        cylGroup.add(headRail);

        const pistonGroup = new THREE.Group();
        pistonGroup.position.set(g.ePin, g.sTdc, 0);
        const pistonBody = new THREE.Mesh(pistonGeo, pistonMat);
        pistonBody.position.y = -0.004;
        pistonGroup.add(pistonBody);

        for (const ry of [0.007, 0.012]) {
            const ring = new THREE.Mesh(compRingGeo, ringMat);
            ring.position.y = ry;
            pistonGroup.add(ring);
        }
        const wrist = new THREE.Mesh(wristGeo, pinMat);
        pistonGroup.add(wrist);
        cylGroup.add(pistonGroup);

        const rodPivot = new THREE.Group();
        rodPivot.position.set(g.ePin, g.sTdc, 0);
        const beam = new THREE.Mesh(rodBeamGeo, rodMat);
        beam.position.y = -0.5 * g.l;
        rodPivot.add(beam);
        const smallEnd = new THREE.Mesh(rodSmallGeo, rodMat);
        rodPivot.add(smallEnd);
        const bigEnd = new THREE.Mesh(rodEndGeo, rodMat);
        bigEnd.position.y = -g.l;
        rodPivot.add(bigEnd);
        cylGroup.add(rodPivot);

        const gasMat = trackDisposable(new THREE.MeshStandardMaterial({
            color: 0x38bdf8,
            emissive: 0x38bdf8,
            emissiveIntensity: 0.25,
            transparent: true,
            opacity: 0.18,
            depthWrite: false,
        }));
        const gasMesh = new THREE.Mesh(gasGeo, gasMat);
        gasMesh.position.set(g.ePin, headDeckY - 0.01, 0);
        cylGroup.add(gasMesh);

        const valveInSlot = new THREE.Group();
        valveInSlot.position.set(g.ePin - 0.22 * g.B, headDeckY, 0);
        valveInSlot.rotation.z = 0.16;
        const valveInMesh = new THREE.Group();
        const vInHead = new THREE.Mesh(valveHeadGeo, valveInMat);
        const vInStem = new THREE.Mesh(valveStemGeo, valveInMat);
        vInStem.position.y = 0.023;
        valveInMesh.add(vInHead, vInStem);
        valveInSlot.add(valveInMesh);
        cylGroup.add(valveInSlot);

        const valveExSlot = new THREE.Group();
        valveExSlot.position.set(g.ePin + 0.22 * g.B, headDeckY, 0);
        valveExSlot.rotation.z = -0.16;
        const valveExMesh = new THREE.Group();
        const vExHead = new THREE.Mesh(valveHeadGeo, valveExMat);
        const vExStem = new THREE.Mesh(valveStemGeo, valveExMat);
        vExStem.position.y = 0.023;
        valveExMesh.add(vExHead, vExStem);
        valveExSlot.add(valveExMesh);
        cylGroup.add(valveExSlot);

        // Spark Plug + Tip Arc Flash
        const plugGroup = new THREE.Group();
        plugGroup.position.set(g.ePin, headDeckY + 0.008, 0);
        const plugIns = new THREE.Mesh(plugInsGeo, isDiesel ? darkMetalMat : ceramicMat);
        plugIns.position.y = 0.018;
        const plugHex = new THREE.Mesh(plugHexGeo, alloyMat);
        plugHex.position.y = 0.006;
        const plugTip = new THREE.Mesh(plugTipGeo, pinMat);
        plugTip.position.y = -0.009;
        plugGroup.add(plugIns, plugHex, plugTip);
        cylGroup.add(plugGroup);

        const sparkMat = trackDisposable(new THREE.SpriteMaterial({
            map: sparkTex,
            color: 0xe0f2fe,
            transparent: true,
            opacity: 0,
            blending: THREE.AdditiveBlending,
            depthWrite: false,
        }));
        const sparkSprite = new THREE.Sprite(sparkMat);
        sparkSprite.position.set(g.ePin, headDeckY - 0.004, 0);
        sparkSprite.scale.set(0.036, 0.036, 1);
        sparkSprite.visible = false;
        cylGroup.add(sparkSprite);

        const sparkCoreMat = trackDisposable(new THREE.MeshBasicMaterial({
            color: 0xe0f2fe,
            transparent: true,
            opacity: 0,
            blending: THREE.AdditiveBlending,
            depthWrite: false,
        }));
        const sparkCore = new THREE.Mesh(sparkCoreGeo, sparkCoreMat);
        sparkCore.position.set(g.ePin, headDeckY - 0.004, 0);
        sparkCore.visible = false;
        cylGroup.add(sparkCore);

        // Fuel Injector + Translucent Spray Cone
        const injSlot = new THREE.Group();
        if (isDiesel) {
            injSlot.position.set(g.ePin - 0.09 * g.B, headDeckY + 0.003, 0);
            injSlot.rotation.z = -0.20;
        } else {
            injSlot.position.set(g.ePin - 0.34 * g.B, headDeckY + 0.008, 0);
            injSlot.rotation.z = -0.42;
        }
        const injBody = new THREE.Mesh(injBodyGeo, darkMetalMat);
        injBody.position.y = 0.014;
        injSlot.add(injBody);

        const sprayMat = trackDisposable(new THREE.MeshBasicMaterial({
            color: isDiesel ? 0xfde68a : 0x7dd3fc,
            transparent: true,
            opacity: 0,
            side: THREE.DoubleSide,
            blending: THREE.AdditiveBlending,
            depthWrite: false,
        }));
        const sprayCone = new THREE.Mesh(sprayConeGeo, sprayMat);
        sprayCone.position.y = -0.022;
        sprayCone.visible = false;
        injSlot.add(sprayCone);
        cylGroup.add(injSlot);

        root.add(cylGroup);
        view3d.cylObjects.push({
            pistonGroup,
            rodPivot,
            gasMesh,
            gasMat,
            valveInMesh,
            valveExMesh,
            sparkSprite,
            sparkMat,
            sparkCore,
            sparkCoreMat,
            sprayCone,
            sprayMat,
            crownTopOffset,
            headDeckY,
        });
    }

    /* --- Procedural Exhaust Manifold, Collector, Turbocharger & Tailpipe --- */
    const hasV = g.cyl.some((c) => Math.abs(c.bank) > 0.05);
    const turboPos = hasV
        ? new THREE.Vector3(0.11, 0.125, zMin - 0.105)
        : new THREE.Vector3(0.148, headDeckY - 0.068, Math.min(zMin - 0.025, shaftMid - 0.02));

    const cylWorldPorts = [];
    for (let k = 0; k < nCyl; k++) {
        const bank = g.cyl[k].bank;
        const lx = g.ePin + 0.30 * g.B;
        const ly = headDeckY + 0.015;
        const cb = Math.cos(bank);
        const sb = Math.sin(bank);
        const wx = lx * cb + ly * sb;
        const wy = -lx * sb + ly * cb;
        cylWorldPorts.push({ wx, wy, wz: zDraws[k], bank });
    }

    const flangeGeo = trackDisposable(new THREE.CylinderGeometry(0.016, 0.016, 0.008, 12));
    flangeGeo.rotateZ(Math.PI * 0.5);

    if (!hasV) {
        // Inline manifold collector + curved primary runners
        const zColStart = Math.min(...zDraws) - 0.01;
        const zColEnd = Math.max(...zDraws) + 0.01;
        const colY = turboPos.y + 0.012;
        const colX = turboPos.x;

        const colPts = [
            new THREE.Vector3(colX, colY, zColEnd),
            new THREE.Vector3(colX, colY, shaftMid),
            new THREE.Vector3(colX, colY, zColStart),
            new THREE.Vector3(turboPos.x, turboPos.y + 0.015, turboPos.z + 0.022),
        ];
        const colCurve = new THREE.CatmullRomCurve3(colPts);
        const colGeo = trackDisposable(new THREE.TubeGeometry(colCurve, 28, 0.0175, 12, false));
        root.add(new THREE.Mesh(colGeo, exhaustHotMat));

        for (let k = 0; k < nCyl; k++) {
            const p = cylWorldPorts[k];
            const fl = new THREE.Mesh(flangeGeo, exhaustHotMat);
            fl.position.set(p.wx, p.wy, p.wz);
            root.add(fl);

            const rPts = [
                new THREE.Vector3(p.wx, p.wy, p.wz),
                new THREE.Vector3(p.wx + 0.048, p.wy + 0.004, p.wz),
                new THREE.Vector3(colX - 0.008, colY + 0.028, p.wz * 0.88 + turboPos.z * 0.12),
                new THREE.Vector3(colX, colY, p.wz * 0.72 + turboPos.z * 0.28),
            ];
            const rCurve = new THREE.CatmullRomCurve3(rPts);
            const rGeo = trackDisposable(new THREE.TubeGeometry(rCurve, 16, 0.012, 10, false));
            root.add(new THREE.Mesh(rGeo, exhaustHotMat));
        }
    } else {
        // V-engine: separate +X and -X bank collectors merging behind flywheel into turbo
        const rightPorts = cylWorldPorts.filter((p) => p.bank >= 0);
        const leftPorts = cylWorldPorts.filter((p) => p.bank < 0);

        if (rightPorts.length > 0) {
            const rx = 0.205;
            const ry = 0.105;
            const rzMax = Math.max(...rightPorts.map((p) => p.wz));
            const rColCurve = new THREE.CatmullRomCurve3([
                new THREE.Vector3(rx, ry, rzMax + 0.01),
                new THREE.Vector3(rx, ry, zMin - 0.02),
                new THREE.Vector3(turboPos.x + 0.025, turboPos.y + 0.015, turboPos.z + 0.028),
            ]);
            root.add(new THREE.Mesh(
                trackDisposable(new THREE.TubeGeometry(rColCurve, 24, 0.016, 10, false)),
                exhaustHotMat
            ));
            for (const p of rightPorts) {
                const runner = new THREE.CatmullRomCurve3([
                    new THREE.Vector3(p.wx, p.wy, p.wz),
                    new THREE.Vector3(p.wx + 0.040, p.wy - 0.010, p.wz),
                    new THREE.Vector3(rx, ry + 0.012, p.wz * 0.85 + zMin * 0.15),
                ]);
                root.add(new THREE.Mesh(
                    trackDisposable(new THREE.TubeGeometry(runner, 14, 0.0115, 8, false)),
                    exhaustHotMat
                ));
            }
        }
        if (leftPorts.length > 0) {
            const lxCol = -0.205;
            const lyCol = 0.115;
            const lzMax = Math.max(...leftPorts.map((p) => p.wz));
            const lColCurve = new THREE.CatmullRomCurve3([
                new THREE.Vector3(lxCol, lyCol, lzMax + 0.01),
                new THREE.Vector3(lxCol, lyCol, zMin - 0.05),
                new THREE.Vector3(-0.08, 0.11, zMin - 0.105),
                new THREE.Vector3(turboPos.x - 0.01, turboPos.y + 0.018, turboPos.z + 0.024),
            ]);
            root.add(new THREE.Mesh(
                trackDisposable(new THREE.TubeGeometry(lColCurve, 28, 0.016, 10, false)),
                exhaustHotMat
            ));
            for (const p of leftPorts) {
                const runner = new THREE.CatmullRomCurve3([
                    new THREE.Vector3(p.wx, p.wy, p.wz),
                    new THREE.Vector3(p.wx - 0.042, p.wy - 0.012, p.wz),
                    new THREE.Vector3(lxCol, lyCol + 0.015, p.wz * 0.85 + zMin * 0.15),
                ]);
                root.add(new THREE.Mesh(
                    trackDisposable(new THREE.TubeGeometry(runner, 14, 0.0115, 8, false)),
                    exhaustHotMat
                ));
            }
        }
    }

    // Turbocharger Assembly (Turbine Hot-Side + CHRA + Compressor Cold-Side)
    const turboGroup = new THREE.Group();
    turboGroup.position.copy(turboPos);

    const turbScrollGeo = trackDisposable(new THREE.TorusGeometry(0.028, 0.013, 12, 24));
    const turbScroll = new THREE.Mesh(turbScrollGeo, exhaustHotMat);
    turbScroll.position.set(0, 0, -0.014);
    turboGroup.add(turbScroll);

    const turbWheel = createTurbineWheelGroup(0.022, exhaustHotMat, pinMat);
    turbWheel.position.set(0, 0, -0.018);
    view3d.turboTurbineWheel = turbWheel;
    turboGroup.add(turbWheel);

    const chraGeo = trackDisposable(new THREE.CylinderGeometry(0.013, 0.013, 0.026, 14));
    chraGeo.rotateX(Math.PI * 0.5);
    turboGroup.add(new THREE.Mesh(chraGeo, darkMetalMat));

    const compScrollGeo = trackDisposable(new THREE.TorusGeometry(0.030, 0.014, 12, 24));
    const compScroll = new THREE.Mesh(compScrollGeo, alloyMat);
    compScroll.position.set(0, 0, 0.018);
    turboGroup.add(compScroll);

    const compBellGeo = trackDisposable(new THREE.CylinderGeometry(0.021, 0.016, 0.018, 18, 1, true));
    compBellGeo.rotateX(Math.PI * 0.5);
    const compBell = new THREE.Mesh(compBellGeo, alloyMat);
    compBell.position.set(0, 0, 0.027);
    turboGroup.add(compBell);

    const compWheel = createTurbineWheelGroup(0.019, alloyMat, pinMat);
    compWheel.position.set(0, 0, 0.024);
    view3d.turboCompWheel = compWheel;
    turboGroup.add(compWheel);
    root.add(turboGroup);

    // Downpipe + Tailpipe + Beveled Tip + Smoke Emitter Anchor
    const tailExit = new THREE.Vector3(turboPos.x - 0.012, 0.012, zFly - 0.19);
    const downpipeCurve = new THREE.CatmullRomCurve3([
        new THREE.Vector3(turboPos.x, turboPos.y, turboPos.z - 0.022),
        new THREE.Vector3(turboPos.x, turboPos.y - 0.035, turboPos.z - 0.075),
        new THREE.Vector3(tailExit.x, tailExit.y + 0.012, zFly - 0.11),
        tailExit,
    ]);
    const downpipeGeo = trackDisposable(new THREE.TubeGeometry(downpipeCurve, 24, 0.0165, 12, false));
    root.add(new THREE.Mesh(downpipeGeo, exhaustHotMat));

    const tipGeo = trackDisposable(new THREE.CylinderGeometry(0.021, 0.018, 0.044, 22, 1, true));
    tipGeo.rotateX(Math.PI * 0.5);
    const tipMesh = new THREE.Mesh(tipGeo, alloyMat);
    tipMesh.position.copy(tailExit).add(new THREE.Vector3(0, 0.002, -0.018));
    tipMesh.rotation.x = 0.12;
    root.add(tipMesh);

    const borePlugGeo = trackDisposable(new THREE.CylinderGeometry(0.017, 0.017, 0.006, 16));
    borePlugGeo.rotateX(Math.PI * 0.5);
    const borePlug = new THREE.Mesh(borePlugGeo, darkMetalMat);
    borePlug.position.copy(tailExit).add(new THREE.Vector3(0, 0.001, -0.008));
    root.add(borePlug);

    const tailpipeAnchor = new THREE.Object3D();
    tailpipeAnchor.position.copy(tailExit).add(new THREE.Vector3(0, 0.005, -0.040));
    view3d.tailpipeAnchor = tailpipeAnchor;
    root.add(tailpipeAnchor);

    root.position.set(0, 0, -shaftMid);
    view3d.scene.add(root);
}

function initRenderer() {
    const canvas = ui.viewportCanvas;
    try {
        const renderer = new THREE.WebGLRenderer({
            canvas,
            antialias: true,
            alpha: false,
            powerPreference: 'high-performance',
        });
        renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
        renderer.outputColorSpace = THREE.SRGBColorSpace;
        renderer.toneMapping = THREE.ACESFilmicToneMapping;
        renderer.toneMappingExposure = 1.15;

        const scene = new THREE.Scene();
        scene.background = new THREE.Color(0x0b0f17);

        const camera = new THREE.PerspectiveCamera(42, 1.5, 0.01, 25);
        view3d.target = new THREE.Vector3(0, 0.13, 0);

        const hemi = new THREE.HemisphereLight(0xcbe5ff, 0x1e293b, 1.05);
        scene.add(hemi);

        const dirMain = new THREE.DirectionalLight(0xffffff, 1.9);
        dirMain.position.set(1.2, 2.0, 1.6);
        scene.add(dirMain);

        const dirRim = new THREE.DirectionalLight(0x38bdf8, 0.9);
        dirRim.position.set(-1.4, 0.8, -1.2);
        scene.add(dirRim);

        const grid = new THREE.GridHelper(1.4, 28, 0x334155, 0x1e293b);
        grid.position.y = -0.105;
        scene.add(grid);

        initSmokePool(scene);

        view3d.useWebGL = true;
        view3d.renderer = renderer;
        view3d.scene = scene;
        view3d.camera = camera;

        ui.pillRenderer.textContent = '3D: WebGL (Three.js Offline)';
        ui.pillRenderer.className = 'pill ok';
    } catch (err) {
        view3d.useWebGL = false;
        view3d.ctx2d = canvas.getContext('2d');
        ui.pillRenderer.textContent = '3D: Isometric Canvas Fallback';
        ui.pillRenderer.className = 'pill warn';
    }

    attachViewportControls();
    resizeViewport();
}

function resizeViewport() {
    const rect = ui.viewportWrap.getBoundingClientRect();
    const w = Math.max(1, Math.floor(rect.width));
    const h = Math.max(1, Math.floor(rect.height));
    if (view3d.useWebGL && view3d.renderer && view3d.camera) {
        view3d.renderer.setSize(w, h, false);
        view3d.camera.aspect = w / h;
        view3d.camera.updateProjectionMatrix();
    } else if (view3d.ctx2d) {
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        ui.viewportCanvas.width = Math.floor(w * dpr);
        ui.viewportCanvas.height = Math.floor(h * dpr);
    }
}

function attachViewportControls() {
    const canvas = ui.viewportCanvas;
    canvas.addEventListener('pointerdown', (ev) => {
        canvas.setPointerCapture(ev.pointerId);
        view3d.pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
        view3d.prevPinchDist = null;
    });

    canvas.addEventListener('pointermove', (ev) => {
        if (!view3d.pointers.has(ev.pointerId)) return;
        const prev = view3d.pointers.get(ev.pointerId);
        const dx = ev.clientX - prev.x;
        const dy = ev.clientY - prev.y;
        view3d.pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });

        if (view3d.pointers.size === 1) {
            view3d.camTheta -= dx * 0.0085;
            view3d.camPhi = Math.max(0.12, Math.min(Math.PI - 0.12, view3d.camPhi - dy * 0.0085));
            updateCameraFromSpherical();
        } else if (view3d.pointers.size === 2) {
            const pts = Array.from(view3d.pointers.values());
            const dist = Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y);
            if (view3d.prevPinchDist !== null) {
                const delta = view3d.prevPinchDist - dist;
                view3d.camRadius = Math.max(0.24, Math.min(2.4, view3d.camRadius + delta * 0.0022));
                updateCameraFromSpherical();
            }
            view3d.prevPinchDist = dist;
        }
    });

    const release = (ev) => {
        view3d.pointers.delete(ev.pointerId);
        view3d.prevPinchDist = null;
    };
    canvas.addEventListener('pointerup', release);
    canvas.addEventListener('pointercancel', release);

    canvas.addEventListener('wheel', (ev) => {
        ev.preventDefault();
        view3d.camRadius = Math.max(0.24, Math.min(2.4, view3d.camRadius * (1 + ev.deltaY * 0.001)));
        updateCameraFromSpherical();
    }, { passive: false });
}

const _exhBlackbodyRgb = [0.0, 0.0, 0.0];
function updateExhaustThermalGlow(tempK) {
    const mat = view3d.exhaustHotMat;
    if (!mat) return;
    const inten = computeExhaustBlackbody(tempK, _exhBlackbodyRgb);
    mat.emissive.setRGB(_exhBlackbodyRgb[0], _exhBlackbodyRgb[1], _exhBlackbodyRgb[2]);
    mat.emissiveIntensity = inten;
}

function updateCombustionVisual(co, k, thetaCrank, yPiston, liftIn, liftEx, pBar, tCylK, sparkNow, injNow, isDiesel, dt) {
    const crownTop = yPiston + co.crownTopOffset;
    const hGas = Math.max(0.002, co.headDeckY - crownTop);
    co.gasMesh.position.y = crownTop + 0.5 * hGas;
    co.gasMesh.scale.y = hGas;

    const fireOff = state.geom.cyl[k] ? state.geom.cyl[k].fire : 0.0;
    const twoCycle = 4.0 * Math.PI;
    let thCyc = (thetaCrank - fireOff) % twoCycle;
    if (thCyc < 0) thCyc += twoCycle;
    const th720 = ((thCyc * 180.0 / Math.PI) + 360.0) % 720.0;

    // Track per-cylinder peak cycle pressure for misfire detection
    if (th720 < view3d.cylPrev720[k]) {
        view3d.cylPeakSmooth[k] = 0.65 * view3d.cylPeakSmooth[k] + 0.35 * view3d.cylCyclePeak[k];
        view3d.cylCyclePeak[k] = pBar;
    } else if (pBar > view3d.cylCyclePeak[k]) {
        view3d.cylCyclePeak[k] = pBar;
    }
    view3d.cylPrev720[k] = th720;

    // Spark plug arc flash decay
    if (!isDiesel && sparkNow) {
        view3d.cylSparkAlpha[k] = 1.0;
    } else {
        view3d.cylSparkAlpha[k] = Math.max(0.0, view3d.cylSparkAlpha[k] - dt * 16.0);
    }
    const spA = state.glassLiners ? view3d.cylSparkAlpha[k] : 0.0;
    co.sparkSprite.visible = spA > 0.03;
    co.sparkCore.visible = spA > 0.03;
    if (co.sparkSprite.visible) {
        co.sparkMat.opacity = spA;
        co.sparkCoreMat.opacity = spA;
        const sScale = 0.026 + 0.020 * spA;
        co.sparkSprite.scale.set(sScale, sScale, 1);
    }

    // Translucent injector spray cone
    if (injNow) {
        view3d.cylInjAlpha[k] = 1.0;
    } else {
        view3d.cylInjAlpha[k] = Math.max(0.0, view3d.cylInjAlpha[k] - dt * 14.0);
    }
    const injA = state.glassLiners ? view3d.cylInjAlpha[k] : 0.0;
    co.sprayCone.visible = injA > 0.03;
    if (co.sprayCone.visible) {
        co.sprayMat.opacity = 0.44 * injA;
        co.sprayCone.scale.set(1, 0.85 + 0.25 * injA, 1);
    }

    const gasMat = co.gasMat;
    if (!state.glassLiners) {
        gasMat.opacity = 0.08;
        gasMat.emissiveIntensity = 0.1;
        return;
    }

    // Stroke-phase + thermal/pressure gas glow
    const hotComb = tCylK > 1150.0 || pBar > 22.0;
    if (view3d.cylSparkAlpha[k] > 0.25 && !isDiesel) {
        // Intense white-blue SI spark ignition flash
        gasMat.color.setHex(0xe0f2fe);
        gasMat.emissive.setHex(0xbae6fd);
        gasMat.emissiveIntensity = 2.6;
        gasMat.opacity = 0.85;
    } else if (th720 >= 335 && th720 <= 450 && hotComb) {
        const flashT = Math.min(1.0, Math.max(0.0, (tCylK - 1050.0) / 1400.0));
        if (isDiesel) {
            // Bright yellow-orange CI compression flame
            gasMat.color.setRGB(1.0, 0.72 + 0.22 * flashT, 0.12 + 0.25 * flashT);
            gasMat.emissive.setRGB(1.0, 0.58 + 0.30 * flashT, 0.05 + 0.20 * flashT);
            gasMat.emissiveIntensity = 1.6 + 1.5 * flashT;
            gasMat.opacity = 0.65 + 0.28 * flashT;
        } else {
            // SI flame propagation: white-blue kernel transitioning to golden-orange
            const u = Math.min(1.0, Math.max(0.0, (th720 - 355.0) / 55.0));
            gasMat.color.setRGB(0.85 + 0.15 * u, 0.90 - 0.35 * u, 1.0 - 0.82 * u);
            gasMat.emissive.setRGB(0.75 + 0.25 * u, 0.82 - 0.36 * u, 1.0 - 0.88 * u);
            gasMat.emissiveIntensity = 1.5 + 1.4 * flashT;
            gasMat.opacity = 0.62 + 0.28 * flashT;
        }
    } else if (liftEx > 0.0004 || th720 > 450) {
        // Orange exhaust blowdown fading to warm residual
        const exhHeat = Math.min(1.0, Math.max(0.12, (tCylK - 450.0) / 1100.0));
        gasMat.color.setRGB(0.95, 0.42, 0.12);
        gasMat.emissive.setRGB(0.92, 0.34, 0.06);
        gasMat.emissiveIntensity = 0.25 + 0.95 * exhHeat;
        gasMat.opacity = 0.22 + 0.32 * exhHeat;
    } else if (liftIn > 0.0004 || th720 < 185) {
        // Cool cyan intake charge mist (brighter during port/DI spray)
        const mistBoost = injA * 0.20;
        gasMat.color.setHex(0x38bdf8);
        gasMat.emissive.setHex(0x0284c7);
        gasMat.emissiveIntensity = 0.28 + mistBoost;
        gasMat.opacity = 0.22 + mistBoost;
    } else {
        // Compression stroke: cyan-blue warming to compressed amber
        const u = Math.min(1.0, Math.max(0.0, (pBar - 1.2) / 18.0));
        gasMat.color.setRGB(0.24 + 0.72 * u, 0.72 - 0.14 * u, 0.96 - 0.78 * u);
        gasMat.emissive.setRGB(0.08 + 0.75 * u, 0.28 + 0.12 * u, 0.45 * (1.0 - u));
        gasMat.emissiveIntensity = 0.24 + 0.68 * u;
        gasMat.opacity = 0.20 + 0.34 * u;
    }
}

function render2DFallback() {
    const ctx = view3d.ctx2d;
    const canvas = ui.viewportCanvas;
    if (!ctx) return;
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    const pose = state.poseView;
    const g = state.geom;
    const nCyl = state.nCyl;
    const scale = Math.min(w, h) * 1.7;
    const cx = w * 0.5;
    const cy = h * 0.68;

    const project = (x, y, z) => {
        const c = Math.cos(view3d.camTheta);
        const s = Math.sin(view3d.camTheta);
        const xr = x * c + z * s;
        const zr = -x * s + z * c;
        const tilt = 0.35 * Math.cos(view3d.camPhi - 1.2);
        return [cx + xr * scale, cy - (y + zr * (0.28 + tilt)) * scale];
    };

    const zDraws = computeCylinderZDrawOffsets(g.cyl);
    let zMid = 0;
    for (const z of zDraws) zMid += z;
    zMid /= Math.max(1, zDraws.length);

    for (let k = 0; k < nCyl; k++) {
        const base = k * POSE_STRIDE;
        const theta = pose[base + 0];
        const yPis = pose[base + 1];
        const liftIn = pose[base + 3];
        const liftEx = pose[base + 4];
        const pBar = pose[base + 5] / 1e5;
        const z = zDraws[k] - zMid;
        const bank = g.cyl[k].bank;
        const pinPhase = g.cyl[k].pin;

        const sb = Math.sin(bank);
        const cb = Math.cos(bank);
        const toGlobal = (lx, ly) => [cb * lx + sb * ly, -sb * lx + cb * ly];

        const pinGx = g.r * Math.sin(theta + pinPhase);
        const pinGy = g.r * Math.cos(theta + pinPhase);
        const [pisGx, pisGy] = toGlobal(g.ePin, yPis);
        const [topGx, topGy] = toGlobal(g.ePin, g.sTdc + 0.029);

        const pCrank0 = project(0, 0, z);
        const pPin = project(pinGx, pinGy, z);
        const pPis = project(pisGx, pisGy, z);
        const pTop = project(topGx, topGy, z);

        ctx.strokeStyle = '#64748b';
        ctx.lineWidth = 5;
        ctx.beginPath();
        ctx.moveTo(pCrank0[0], pCrank0[1]);
        ctx.lineTo(pPin[0], pPin[1]);
        ctx.stroke();

        ctx.strokeStyle = '#cbd5e1';
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.moveTo(pPin[0], pPin[1]);
        ctx.lineTo(pPis[0], pPis[1]);
        ctx.stroke();

        const glowAlpha = Math.min(0.85, Math.max(0.1, (pBar - 0.8) / 45));
        ctx.fillStyle = pBar > 12 ? `rgba(249,115,22,${glowAlpha})` : 'rgba(56,189,248,0.22)';
        ctx.beginPath();
        ctx.arc(pTop[0], pTop[1], 14, 0, Math.PI * 2);
        ctx.fill();

        ctx.fillStyle = '#e2e8f0';
        ctx.beginPath();
        ctx.arc(pPis[0], pPis[1], 12, 0, Math.PI * 2);
        ctx.fill();

        ctx.fillStyle = liftIn > 0.0005 ? '#38bdf8' : '#334155';
        ctx.fillRect(pTop[0] - 12, pTop[1] - 12 + liftIn * 900, 8, 5);
        ctx.fillStyle = liftEx > 0.0005 ? '#f97316' : '#334155';
        ctx.fillRect(pTop[0] + 4, pTop[1] - 12 + liftEx * 900, 8, 5);
    }
}

function update3DSceneFromPose(dt = 0.016, alpha = 1.0, skipIngest = false) {
    const pose = state.poseView;
    const wasm = state.wasm;
    if (!pose || pose.length < POSE_STRIDE || !wasm) return;

    if (!skipIngest) {
        state.stateBuffer.ingestFromBridge(wasm, pose, dt);
    }
    if (!view3d.useWebGL) {
        render2DFallback();
        return;
    }

    const sample = state.stateBuffer.sampleInterpolated(alpha);
    const m = glbState.mapper;
    m.updateFromSample(sample, wasm, dt);

    const p5c = isPhase5C();
    const isDiesel = isDieselActive();
    const thetaCrank = m.thetaCrank;
    const rpm = m.rpm;

    // Unified read-only PhysicsPoseMapper transforms (identical to GlbRigAdapter)
    if (view3d.crankGroup) {
        view3d.crankGroup.rotation.z = m.crankRotZ;
    }
    if (view3d.camTriggerGroup) {
        view3d.camTriggerGroup.rotation.z = m.camRotZ;
    }
    if (view3d.idlerPulleyGroup) {
        view3d.idlerPulleyGroup.rotation.z = m.idlerRotZ;
    }
    if (view3d.acPulleyGroup) {
        view3d.acPulleyGroup.rotation.z = m.acPulleyRotZ;
    }
    if (procTextures.belt) {
        procTextures.belt.offset.x = m.beltOffsetU;
    }

    // A/C Electromagnetic Clutch visual pull-in & lockup (read-only from PhysicsPoseMapper)
    const acEngaged = m.acEngaged === 1;
    if (view3d.acClutchGroup) {
        view3d.acClutchGroup.position.z = (view3d.acClutchZBase || 0.0) + m.acClutchAxialZ;
        view3d.acClutchGroup.rotation.z = m.acClutchRotZ;
    }
    if (view3d.acCoilMat) {
        view3d.acCoilMat.emissiveIntensity = acEngaged ? 1.4 : 0.0;
    }

    // CKP / CMP pickup probe activity LEDs (pure read-only angle/RPM indicators)
    if (view3d.ckpProbeMat) {
        const toothPulse = Math.abs(Math.sin(thetaCrank * 30.0));
        view3d.ckpProbeMat.emissiveIntensity = rpm > 20 ? (0.35 + 1.15 * toothPulse) : 0.15;
    }
    if (view3d.cmpProbeMat) {
        const camPulse = Math.sin(thetaCrank * 0.5) > 0 ? 1.1 : 0.25;
        view3d.cmpProbeMat.emissiveIntensity = rpm > 20 ? camPulse : 0.15;
    }

    // Turbocharger wheels driven strictly by PhysicsPoseMapper (wrap-safe interpolated)
    if (view3d.turboTurbineWheel) view3d.turboTurbineWheel.rotation.z = m.turboRotZ;
    if (view3d.turboCompWheel) view3d.turboCompWheel.rotation.z = m.turboRotZ;

    // Update each cylinder's piston, rod, valves, spark, injector spray, and gas glow from unified PhysicsPoseMapper
    for (let k = 0; k < view3d.cylObjects.length; k++) {
        const co = view3d.cylObjects[k];
        const yPiston = m.pistonY[k];
        const phiRod = m.rodAngleZ[k];
        const liftIn = m.valveInLift[k];
        const liftEx = m.valveExLift[k];
        const pBar = m.pCylBar[k];
        const tCylK = m.tCylK[k];
        const sparkNow = m.sparkOn[k] > 0;
        const injNow = m.injOn[k] > 0;

        co.pistonGroup.position.y = yPiston;
        co.rodPivot.position.y = yPiston;
        co.rodPivot.rotation.z = phiRod;
        co.valveInMesh.position.y = -liftIn;
        co.valveExMesh.position.y = -liftEx;
        updateCombustionVisual(co, k, thetaCrank, yPiston, liftIn, liftEx, pBar, tCylK, sparkNow, injNow, isDiesel, dt);
    }

    // Thermal Blackbody Glow & Telemetry for Exhaust + Smoke (from interpolated snapshot)
    const exhTempK = m.exhTempK;
    const exhMdot = p5c ? wasm._wasm_cl_get_exh_mdot_kgs() : 0.0;
    const opacityPct = p5c ? wasm._wasm_get_opacity_pct() : 0.0;
    const blackFrac = p5c ? wasm._wasm_cl_get_extra_telem(2) : 0.0;
    const blueFrac = p5c ? wasm._wasm_cl_get_extra_telem(3) : 0.0;
    const whiteFrac = p5c ? wasm._wasm_cl_get_extra_telem(4) : 0.0;
    const wavePa = p5c ? wasm._wasm_cl_get_extra_telem(10) : 0.0;
    const tAmbK = p5c ? wasm._wasm_cl_get_extra_telem(11) : 298.15;
    const mdotSoot = p5c ? wasm._wasm_cl_get_extra_telem(12) : 0.0;
    const mdotOil = p5c ? wasm._wasm_cl_get_extra_telem(13) : 0.0;
    const mdotWhite = p5c ? wasm._wasm_cl_get_extra_telem(14) : 0.0;

    view3d.lastExhTempK = exhTempK;
    view3d.lastOpacityPct = opacityPct;
    // Physically-damped manifold skin thermal balance driven by wasm_cl_get_exh_temp_k() + mdot
    {
        const flow = Math.max(0.0, exhMdot);
        const hGas = 0.88 * Math.pow(flow + 1e-5, 0.65);
        const hAmb = 0.052;
        const tEq = 298.15 + (hGas / (hGas + hAmb)) * Math.max(0.0, exhTempK - 298.15);
        const alpha = 1.0 - Math.exp(-Math.min(0.05, dt) / 1.4);
        view3d.manifoldSkinTempK += alpha * (tEq - view3d.manifoldSkinTempK);
    }
    updateExhaustThermalGlow(view3d.manifoldSkinTempK);

    // Authoritative C99 6-DOF Rigid-Body Mount Pose via PhysicsPoseMapper (read-only)
    if (view3d.engineRoot) {
        view3d.engineRoot.position.set(
            glbState.mapper.mountX,
            glbState.mapper.mountY,
            glbState.mapper.mountZ - (view3d.shaftMid || 0)
        );
        view3d.engineRoot.rotation.set(
            glbState.mapper.mountPitchX,
            glbState.mapper.mountYawY,
            glbState.mapper.mountRollZ
        );
        view3d.engineRoot.updateMatrixWorld();
    }

    if (!state.paused) {
        updateSmokeSystem(dt, exhMdot, exhTempK, tAmbK, opacityPct, blackFrac, blueFrac, whiteFrac, wavePa, mdotSoot, mdotOil, mdotWhite);
    }

    updateGlbRigFromPose(dt);
    view3d.renderer.render(view3d.scene, view3d.camera);
}

/* ---------- Real-time Scopes (Strip Chart, p-V Loop, 20 kHz 4-Ch Scope) ---------- */
function syncCanvasDpr(canvas) {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const targetW = Math.max(1, Math.floor(rect.width * dpr));
    const targetH = Math.max(1, Math.floor(rect.height * dpr));
    if (canvas.width !== targetW || canvas.height !== targetH) {
        canvas.width = targetW;
        canvas.height = targetH;
    }
    return { w: targetW, h: targetH, dpr };
}

function drawStripChart() {
    const wasm = state.wasm;
    const ring = state.traceRingView;
    if (!wasm || !ring) return;

    const canvas = ui.stripCanvas;
    const { w, h, dpr } = syncCanvasDpr(canvas);
    const ctx = canvas.getContext('2d');
    ctx.clearRect(0, 0, w, h);

    const padL = 34 * dpr;
    const padR = 10 * dpr;
    const padT = 10 * dpr;
    const padB = 18 * dpr;
    const plotW = Math.max(1, w - padL - padR);
    const plotH = Math.max(1, h - padT - padB);

    const cap = state.traceRingCap;
    const latestIdx = wasm._wasm_get_trace_latest_idx();
    const totalSamples = wasm._wasm_get_trace_sample_count
        ? (wasm._wasm_get_trace_sample_count() >>> 0)
        : (wasm._wasm_get_n_steps() >>> 0);
    const nSamples = Math.min(cap, Math.max(2, totalSamples));

    let pMaxBar = 10.0;
    for (let i = 0; i < nSamples; i += 2) {
        const slot = ((latestIdx - nSamples + 1 + i) % cap + cap) % cap;
        const pBar = ring[slot * TRACE_STRIDE + 2] / 1e5;
        if (pBar > pMaxBar) pMaxBar = pBar;
    }
    const yCeil = Math.ceil(pMaxBar / 10.0) * 10.0;

    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    ctx.font = `${10 * dpr}px monospace`;
    ctx.fillStyle = '#64748b';
    for (let g = 0; g <= 4; g++) {
        const frac = g / 4;
        const y = padT + (1 - frac) * plotH;
        ctx.beginPath();
        ctx.moveTo(padL, y);
        ctx.lineTo(w - padR, y);
        ctx.stroke();
        ctx.fillText((frac * yCeil).toFixed(0), 4 * dpr, y + 3 * dpr);
    }

    const drawSeries = (colIdx, scalePa, color, lineW) => {
        ctx.strokeStyle = color;
        ctx.lineWidth = lineW * dpr;
        ctx.beginPath();
        for (let i = 0; i < nSamples; i++) {
            const slot = ((latestIdx - nSamples + 1 + i) % cap + cap) % cap;
            const valBar = ring[slot * TRACE_STRIDE + colIdx] / scalePa;
            const x = padL + (i / (nSamples - 1)) * plotW;
            const y = padT + (1 - Math.min(1, Math.max(0, valBar / yCeil))) * plotH;
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
        }
        ctx.stroke();
    };

    drawSeries(9, 1e5, '#a855f7', 1.2);
    drawSeries(7, 1e5, '#38bdf8', 1.4);
    drawSeries(2, 1e5, '#fb923c', 1.8);
}

function drawPVDiagram() {
    const wasm = state.wasm;
    const ring = state.traceRingView;
    if (!wasm || !ring) return;

    const canvas = ui.pvCanvas;
    const { w, h, dpr } = syncCanvasDpr(canvas);
    const ctx = canvas.getContext('2d');
    ctx.clearRect(0, 0, w, h);

    const padL = 34 * dpr;
    const padR = 10 * dpr;
    const padT = 10 * dpr;
    const padB = 18 * dpr;
    const plotW = Math.max(1, w - padL - padR);
    const plotH = Math.max(1, h - padT - padB);

    const g = state.geom;
    const Ap = Math.PI * 0.25 * g.B * g.B;
    const Vd = Ap * g.S;
    const Vc = Vd / Math.max(0.5, g.cr - 1.0);
    const vMin = Vc;
    const vMax = Vc + Vd;

    const cap = state.traceRingCap;
    const latestIdx = wasm._wasm_get_trace_latest_idx();
    const totalSamples = wasm._wasm_get_trace_sample_count
        ? (wasm._wasm_get_trace_sample_count() >>> 0)
        : (wasm._wasm_get_n_steps() >>> 0);
    const nSamples = Math.min(cap, Math.max(2, totalSamples));

    let pMaxBar = 10.0;
    const pts = [];
    const thLatest = ring[latestIdx * TRACE_STRIDE + 0];
    for (let i = 0; i < nSamples; i++) {
        const slot = ((latestIdx - nSamples + 1 + i) % cap + cap) % cap;
        const th = ring[slot * TRACE_STRIDE + 0];
        if (Math.abs(thLatest - th) > 4 * Math.PI + 0.05) continue;
        const pBar = ring[slot * TRACE_STRIDE + 2] / 1e5;
        if (pBar > pMaxBar) pMaxBar = pBar;
        const u = g.r * Math.sin(th) - g.ePin;
        const D = Math.sqrt(Math.max(1e-9, g.l * g.l - u * u));
        const s = g.r * Math.cos(th) + D;
        const V = Vc + Ap * (g.sTdc - s);
        pts.push({ vNorm: (V - vMin) / Math.max(1e-9, vMax - vMin), pBar });
    }
    const yCeil = Math.ceil(pMaxBar / 10.0) * 10.0;

    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    ctx.font = `${10 * dpr}px monospace`;
    ctx.fillStyle = '#64748b';
    for (let k = 0; k <= 4; k++) {
        const frac = k / 4;
        const y = padT + (1 - frac) * plotH;
        ctx.beginPath();
        ctx.moveTo(padL, y);
        ctx.lineTo(w - padR, y);
        ctx.stroke();
        ctx.fillText((frac * yCeil).toFixed(0), 4 * dpr, y + 3 * dpr);
    }

    if (pts.length >= 2) {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.6 * dpr;
        ctx.beginPath();
        for (let i = 0; i < pts.length; i++) {
            const x = padL + Math.min(1, Math.max(0, pts[i].vNorm)) * plotW;
            const y = padT + (1 - Math.min(1, Math.max(0, pts[i].pBar / yCeil))) * plotH;
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
        }
        ctx.stroke();

        const last = pts[pts.length - 1];
        const lx = padL + Math.min(1, Math.max(0, last.vNorm)) * plotW;
        const ly = padT + (1 - Math.min(1, Math.max(0, last.pBar / yCeil))) * plotH;
        ctx.fillStyle = '#f97316';
        ctx.beginPath();
        ctx.arc(lx, ly, 3.2 * dpr, 0, Math.PI * 2);
        ctx.fill();
    }
}

function buildOscChannelLegend() {
    if (!ui.oscChLegend) return;
    ui.oscChLegend.innerHTML = '';
    for (let slot = 0; slot < 4; slot++) {
        const box = document.createElement('div');
        box.className = 'osc-ch-box';
        const sel = document.createElement('select');
        OSC_CH_META.forEach((c, ci) => {
            const o = document.createElement('option');
            o.value = ci;
            o.textContent = `CH${slot + 1}: ${c.name}`;
            if (ci === state.oscChannels[slot]) o.selected = true;
            sel.appendChild(o);
        });
        const stat = document.createElement('div');
        stat.id = `osc-ch-stat-${slot}`;
        stat.style.marginTop = '3px';
        stat.style.color = OSC_CH_META[state.oscChannels[slot]].color;
        stat.textContent = 'min:0.00 max:0.00';
        sel.addEventListener('change', () => {
            state.oscChannels[slot] = parseInt(sel.value, 10);
            stat.style.color = OSC_CH_META[state.oscChannels[slot]].color;
            drawOsc20kScope();
        });
        box.appendChild(sel);
        box.appendChild(stat);
        ui.oscChLegend.appendChild(box);
    }
}

function drawOsc20kScope() {
    const wasm = state.wasm;
    const canvas = ui.oscCanvas;
    if (!wasm || !canvas) return;
    const { w, h, dpr } = syncCanvasDpr(canvas);
    const ctx = canvas.getContext('2d');
    ctx.fillStyle = '#05080c';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = '#14202e';
    ctx.lineWidth = 1;
    for (let i = 1; i < 10; i++) {
        const x = (w * i) / 10;
        ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
    }
    for (let j = 1; j < 8; j++) {
        const y = (h * j) / 8;
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
    }

    if (!isPhase5C()) {
        ctx.fillStyle = '#94a3b8';
        ctx.font = `${12 * dpr}px monospace`;
        ctx.fillText('20 kHz 8-Channel Scope active in Phase 5C Closed-Loop mode', 16 * dpr, h * 0.5);
        return;
    }

    const ptr = wasm._wasm_cl_get_scope_ptr() >> 2;
    const cap = wasm._wasm_cl_get_scope_cap();
    const nCh = wasm._wasm_cl_get_scope_ch();
    const wIdx = wasm._wasm_cl_get_scope_write_idx() >>> 0;
    const heap = wasm.HEAPF32;

    const winSamples = Math.min(parseInt(ui.selOscTimebase.value, 10) || 1000, cap - 2);
    const trigCh = parseInt(ui.selOscTrigCh.value, 10) || 0;
    const trigLvl = parseFloat(ui.inpOscTrigLvl.value) || 0;

    let startOff = wIdx - winSamples;
    const searchLen = Math.min(cap - winSamples - 2, 800);
    for (let back = winSamples; back < winSamples + searchLen; back++) {
        const idx1 = ((wIdx - back) >>> 0) % cap;
        const idx0 = ((wIdx - back - 1) >>> 0) % cap;
        const v1 = heap[ptr + idx1 * nCh + trigCh];
        const v0 = heap[ptr + idx0 * nCh + trigCh];
        if (v0 < trigLvl && v1 >= trigLvl) {
            startOff = wIdx - back;
            break;
        }
    }

    for (let slot = 0; slot < 4; slot++) {
        const ch = state.oscChannels[slot];
        const meta = OSC_CH_META[ch];
        const bandTop = (h / 4) * slot + 5 * dpr;
        const bandH = (h / 4) - 10 * dpr;

        let vmin = 1e9;
        let vmax = -1e9;
        ctx.strokeStyle = meta.color;
        ctx.lineWidth = 1.5 * dpr;
        ctx.beginPath();
        for (let i = 0; i < winSamples; i++) {
            const sIdx = ((startOff + i) >>> 0) % cap;
            const v = heap[ptr + sIdx * nCh + ch];
            if (v < vmin) vmin = v;
            if (v > vmax) vmax = v;
            const norm = Math.max(0, Math.min(1, (v - meta.min) / (meta.max - meta.min)));
            const x = (i / (winSamples - 1)) * w;
            const y = bandTop + bandH * (1.0 - norm);
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
        }
        ctx.stroke();

        ctx.fillStyle = meta.color;
        ctx.font = `${10 * dpr}px monospace`;
        ctx.fillText(`CH${slot + 1} ${meta.name}`, 6 * dpr, bandTop + 10 * dpr);
        const statEl = document.getElementById(`osc-ch-stat-${slot}`);
        if (statEl) statEl.textContent = `min:${vmin.toFixed(2)} max:${vmax.toFixed(2)}`;
    }
}

/* ---------- Phase 5C OBD-II Scanner & Fault Grids ---------- */
function fmtPcode(code) {
    return code > 0 ? ('P' + String(code).padStart(4, '0')) : '—';
}

function updateObdScanner() {
    const wasm = state.wasm;
    if (!wasm || !isPhase5C() || !ui.obdTbody) return;

    const maxDtc = wasm._wasm_cl_get_dtc_max();
    const rows = [];
    for (let i = 1; i < maxDtc; i++) {
        const st = wasm._wasm_cl_get_dtc_status(i);
        if (st === 0) continue;
        const pcode = wasm._wasm_cl_get_dtc_pcode(i);
        const cnt = wasm._wasm_cl_get_dtc_debounce(i);
        const stBadge = st === 2
            ? '<span class="pill danger">CONFIRMED</span>'
            : '<span class="pill warn">PENDING</span>';
        const desc = PCODE_DESC[pcode] || `ECU Diagnostic Fault Slot #${i}`;
        rows.push(`<tr><td style="font-weight:700;color:#fca5a5;">${fmtPcode(pcode)}</td><td>${stBadge}</td><td>${cnt}</td><td>${desc}</td></tr>`);
    }
    ui.obdTbody.innerHTML = rows.length
        ? rows.join('')
        : '<tr><td colspan="4" style="color:var(--ok);">No DTCs Stored (System Pass)</td></tr>';

    if (wasm._wasm_cl_get_ff_valid()) {
        ui.ffTrigger.textContent = `Trigger: ${fmtPcode(wasm._wasm_cl_get_ff_pcode())}`;
        ui.ffRpm.textContent = `${wasm._wasm_cl_get_ff_rpm().toFixed(0)} RPM`;
        ui.ffMap.textContent = `${(wasm._wasm_cl_get_ff_map_pa() * 1e-3).toFixed(1)} kPa`;
        ui.ffClt.textContent = `${(wasm._wasm_cl_get_ff_clt_k() - 273.15).toFixed(1)} °C`;
        ui.ffVbat.textContent = `${wasm._wasm_cl_get_ff_vbatt_v().toFixed(2)} V`;
        ui.ffLam.textContent = `${wasm._wasm_cl_get_ff_lambda().toFixed(3)}`;
        ui.ffTime.textContent = `${wasm._wasm_cl_get_ff_time_s().toFixed(2)} s`;
    } else {
        ui.ffTrigger.textContent = 'No Freeze-Frame';
        ui.ffRpm.textContent = '—';
        ui.ffMap.textContent = '—';
        ui.ffClt.textContent = '—';
        ui.ffVbat.textContent = '—';
        ui.ffLam.textContent = '—';
        ui.ffTime.textContent = '—';
    }
}

function buildPhase5CPinGrids() {
    const build = (container, pins, isAct) => {
        if (!container) return;
        container.innerHTML = '';
        pins.forEach((name, idx) => {
            const div = document.createElement('div');
            div.className = 'pin-item';
            const span = document.createElement('span');
            span.textContent = name;
            const sel = document.createElement('select');
            WIRE_FAULTS.forEach((f, fi) => {
                const o = document.createElement('option');
                o.value = fi;
                o.textContent = f;
                sel.appendChild(o);
            });
            sel.addEventListener('change', () => {
                if (!state.wasm || !isPhase5C()) return;
                const v = parseInt(sel.value, 10);
                div.classList.toggle('faulted', v !== 0);
                if (isAct) state.wasm._wasm_set_harness_act_fault(idx, v);
                else state.wasm._wasm_set_harness_sens_fault(idx, v);
            });
            div.appendChild(span);
            div.appendChild(sel);
            container.appendChild(div);
        });
    };
    build(ui.p5cSensGrid, SENS_PINS, false);
    build(ui.p5cActGrid, ACT_PINS, true);
}

function syncPhase5CControlButtonsUI() {
    const p5c = isPhase5C();
    if (ui.p5cCtrlSection) ui.p5cCtrlSection.style.display = 'flex';
    if (ui.p5cExtraKpis) ui.p5cExtraKpis.style.display = 'grid';
    /* Legacy-only controls stay in the DOM (refs/listeners intact) but hidden. */
    if (ui.wrapBoostSlider) ui.wrapBoostSlider.style.display = 'none';
    if (ui.legacySilFaults) ui.legacySilFaults.style.display = 'none';
    if (ui.subMeta) {
        const plant = state.enable1dEuler
            ? 'Unified High-Fidelity Closed-Loop Plant (NASA-7 + 1D Euler + Map Turbo + OBD-II)'
            : 'Unified Closed-Loop Plant (NASA-7 + 0D Fast + Map Turbo + OBD-II)';
        ui.subMeta.textContent = state.backendLabel ? `${state.backendLabel} · ${plant}` : plant;
    }
    if (ui.oscModeNote) {
        ui.oscModeNote.textContent = '50 µs Triggered Capture (Live)';
    }
    if (ui.btnP5cSi && ui.btnP5cCi) {
        ui.btnP5cSi.classList.toggle('active', state.clEngType === 0);
        ui.btnP5cCi.classList.toggle('active', state.clEngType === 1);
    }
    if (ui.btnP5cAc) {
        ui.btnP5cAc.classList.toggle('active', state.acClutchCmd === 1);
        ui.btnP5cAc.textContent = state.acClutchCmd ? 'A/C Clutch: ON' : 'A/C Clutch: OFF';
    }
    if (ui.btnP5cBal && state.wasm) {
        const balEn = p5c && state.wasm._wasm_cl_get_balancer_enabled
            ? state.wasm._wasm_cl_get_balancer_enabled() === 1
            : false;
        const bmPtr = (p5c && state.wasm._wasm_get_bm_state_ptr && state.wasm.HEAPF32)
            ? (state.wasm._wasm_get_bm_state_ptr() >>> 2) : -1;
        const bmMode = (bmPtr >= 0) ? (state.wasm.HEAPF32[bmPtr + 14] | 0) : 0;
        ui.btnP5cBal.disabled = !p5c || (bmMode === 0);
        ui.btnP5cBal.classList.toggle('active', balEn && bmMode !== 0);
        ui.btnP5cBal.textContent = (bmMode === 0) ? 'Balancer: N/A' : (balEn ? 'Balancer: ON' : 'Balancer: OFF');
    }
    if (ui.btnGndCorr) {
        ui.btnGndCorr.classList.toggle('danger', state.gndCorroded === 1);
        ui.btnGndCorr.textContent = state.gndCorroded ? 'GND Strap: CORRODED' : 'GND Strap: OK';
    }
    if (ui.btnSwapTps) {
        ui.btnSwapTps.classList.toggle('danger', state.tpsSwapped === 1);
        ui.btnSwapTps.textContent = state.tpsSwapped ? 'TPS1↔TPS2: SWAPPED' : 'Swap TPS1↔TPS2';
    }
    document.querySelectorAll('button[data-smoke-fault]').forEach((btn) => {
        const id = Number(btn.dataset.smokeFault);
        btn.classList.remove('active', 'warn-btn', 'danger');
        if (id === state.smokeFaultPreset) {
            btn.classList.add(id === 0 ? 'active' : (id === 3 ? 'danger' : 'warn-btn'));
        }
    });
}

/* ---------- Engine / WASM Lifecycle ---------- */
function readGeometryFromWasm() {
    const wasm = state.wasm;
    state.nCyl = wasm._wasm_get_n_cyl();
    state.geom.B = wasm._wasm_get_geom_bore();
    state.geom.S = wasm._wasm_get_geom_stroke();
    state.geom.r = 0.5 * state.geom.S;
    state.geom.l = wasm._wasm_get_geom_conrod();
    state.geom.sTdc = wasm._wasm_get_geom_s_tdc();
    state.geom.ePin = wasm._wasm_get_geom_e_pin();
    state.geom.cr = wasm._wasm_get_geom_cr();
    state.geom.cyl = [];
    for (let k = 0; k < state.nCyl; k++) {
        state.geom.cyl.push({
            bank: wasm._wasm_get_cyl_bank_angle(k),
            pin: wasm._wasm_get_cyl_pin_phase(k),
            z: wasm._wasm_get_cyl_z_pos(k),
            fire: wasm._wasm_get_cyl_fire_offset(k),
        });
    }

    const posePtr = wasm._wasm_get_pose_ptr();
    state.poseView = new Float64Array(wasm.HEAPF64.buffer, posePtr, state.nCyl * POSE_STRIDE);

    const ringPtr = wasm._wasm_get_trace_ring_ptr();
    state.traceRingCap = wasm._wasm_get_trace_ring_cap();
    state.traceRingView = new Float64Array(wasm.HEAPF64.buffer, ringPtr, state.traceRingCap * TRACE_STRIDE);

    state.audioRingPtr = wasm._wasm_get_audio_ring_ptr();
    state.audioRingLen = wasm._wasm_get_audio_ring_len();
    state.lastAudioIdx = wasm._wasm_get_audio_write_idx() >>> 0;

    state.silSocks = {
        ckp: wasm._wasm_sil_get_default_sock_id(0),
        cmp: wasm._wasm_sil_get_default_sock_id(1),
        map: wasm._wasm_sil_get_default_sock_id(2),
        clt: wasm._wasm_sil_get_default_sock_id(3),
        rail: wasm._wasm_sil_get_default_sock_id(4),
        o2: wasm._wasm_sil_get_default_sock_id(5),
    };
    state.silFaults = { map: 0, ckp: 0 };
    syncSilFaultButtonsUI();

    view3d.cylPeakSmooth.fill(0);
    view3d.cylCyclePeak.fill(0);
    view3d.cylSparkAlpha.fill(0);
    view3d.cylInjAlpha.fill(0);
    view3d.cylPrev720.fill(0);
    view3d.manifoldSkinTempK = 298.15;

    glbState.mapper.configureFromBridge(wasm);
    state.stateBuffer.reset();
    state.lastSnapTickU64 = 0n;
    state.lastSnapPerfMs = performance.now();
    state.stateBuffer.ingestFromBridge(wasm, state.poseView, 0.016);
    rebuildCylinderCards();
}

function syncSilFaultButtonsUI() {
    document.querySelectorAll('button[data-fault-sensor]').forEach((btn) => {
        const sensor = btn.dataset.faultSensor;
        const flag = Number(btn.dataset.fault);
        const cur = state.silFaults[sensor] || 0;
        btn.classList.remove('active', 'danger');
        if (cur === flag) {
            btn.classList.add(flag === 0 ? 'active' : 'danger');
        }
    });
    if (ui.silCellMap) ui.silCellMap.classList.toggle('faulted', state.silFaults.map !== 0);
    if (ui.silCellCkp) ui.silCellCkp.classList.toggle('faulted', state.silFaults.ckp !== 0);
}

function rebuildCylinderCards() {
    ui.cylStrip.innerHTML = '';
    for (let k = 0; k < state.nCyl; k++) {
        const div = document.createElement('div');
        div.className = 'cyl-cell';
        div.id = `cyl-cell-${k}`;
        div.innerHTML = `
            <span class="cyl-id">CYL ${k + 1}<span><span class="cyl-dot" id="cyl-inj-dot-${k}" title="Injector"></span><span class="cyl-dot" id="cyl-spk-dot-${k}" title="Spark"></span></span></span>
            <span id="cyl-p-${k}">1.01 bar</span>
            <span id="cyl-v-${k}">IN 0.0 / EX 0.0</span>
            <span id="cyl-run-${k}" style="color:#94a3b8;display:none;">T 298 K</span>
        `;
        ui.cylStrip.appendChild(div);
    }
}

function syncPhysicsModeUI() {
    const wave1d = state.enable1dEuler === 1;
    const physLabel = wave1d
        ? 'Unified High-Fidelity (1D Euler)'
        : 'Unified Closed-Loop (0D Fast)';
    const fuelLabel = state.clEngType === 1 ? 'CI Diesel CRDI' : 'SI Gasoline';
    const profPrefix = state.activeProfile ? `[${state.activeProfile.engineId}] · ` : '';
    ui.hudLayout.textContent = `${profPrefix}${LAYOUT_NAMES[state.layoutId] || state.layoutId} · ${state.nCyl} CYL · ${fuelLabel} · ${physLabel}`;
    ui.gaugeModeTag.textContent =
        `${wave1d ? 'UNIFIED 1D' : 'UNIFIED 0D'} · ${state.clEngType === 1 ? 'CI CRDI' : 'SI'}`;
    if (ui.pvLegend) {
        ui.pvLegend.textContent = 'NASA-7 P [bar] vs V/Vd';
    }
    if (ui.runnerBar) {
        ui.runnerBar.style.display = wave1d ? 'flex' : 'none';
    }
    for (let k = 0; k < state.nCyl; k++) {
        const rEl = document.getElementById(`cyl-run-${k}`);
        if (rEl) rEl.style.display = 'block';
    }
    syncPhase5CControlButtonsUI();
}

function setSpecStatusBanner(kind, message) {
    if (!ui.specStatusBanner) return;
    ui.specStatusBanner.className = kind ? `spec-banner ${kind}` : 'spec-banner';
    ui.specStatusBanner.textContent = message;
}

async function applyEngineSpecFromJsonText(rawText, sourceLabel = 'JSON spec') {
    if (!state.wasm) return false;
    const res = loadEngineSpecSafe(rawText);
    if (!res.ok) {
        setSpecStatusBanner('err', `Validation failed (${sourceLabel}): ${res.message}`);
        return false;
    }

    const podPtr = state.wasm._wasm_get_profile_pod_ptr();
    const podSz = state.wasm._wasm_get_profile_pod_size();
    const abiVer = state.wasm._wasm_get_profile_abi_version();
    if (!podPtr || podSz !== ENGINE_PROFILE_POD_SIZE || abiVer !== 1) {
        setSpecStatusBanner('err', `POD ABI mismatch (size=${podSz}, abi=${abiVer}); running engine preserved.`);
        return false;
    }

    new Uint8Array(state.wasm.HEAPF64.buffer, podPtr, podSz).set(res.podBytes);

    let rc = 0;
    let errField = 0;
    if (typeof state.wasm._ws_apply_profile_pod === 'function') {
        const ack = await state.wasm._ws_apply_profile_pod(99);
        rc = ack.rc;
        errField = ack.errField;
    } else {
        rc = state.wasm._wasm_apply_profile_pod_seed(99);
        errField = state.wasm._wasm_get_last_profile_err();
    }

    if (rc !== 0) {
        setSpecStatusBanner(
            'err',
            `C99 core rejected profile (${sourceLabel}): rc=${rc}, field=${formatProfileErrField(errField)}; running engine preserved.`,
        );
        return false;
    }

    state.physicsMode = 2;
    if (ui.selPhysics) ui.selPhysics.value = state.enable1dEuler ? 'unified-1d' : 'unified-0d';
    applyEnable1dEulerToPlant();
    state.activeProfile = { ...res.summary, sha256Hex: res.sha256Hex };
    state.layoutId = res.summary.layoutInt;
    state.clEngType = res.summary.isDiesel;
    state.fuelMode = res.summary.isDiesel ? 1 : 0;
    if (ui.selLayout && res.summary.layoutInt <= 9) ui.selLayout.value = String(res.summary.layoutInt);
    if (ui.selFuel) ui.selFuel.value = String(state.fuelMode);

    state.peakCylBar = 1.01;
    state.peakFpinKn = 0.0;
    state.runnerHistIn = [];
    state.runnerHistEx = [];
    state.acClutchCmd = 0;
    state.smokeFaultPreset = 0;
    state.gndCorroded = 0;
    state.tpsSwapped = 0;
    state.activeEngFaults.clear();
    if (ui.activeFaultLog) ui.activeFaultLog.textContent = 'No active engine faults injected.';

    if (typeof state.wasm._ws_apply_profile_pod !== 'function') {
        state.wasm._wasm_cl_scope_reset();
    }
    readGeometryFromWasm();
    buildPhase5CPinGrids();
    if (state.audioNode) {
        state.audioNode.port.postMessage({ type: 'reset' });
    }
    buildWebGLEngineScene();
    setCameraPreset('iso');

    state.ecuEnabled = true;
    state.autoCrank = true;
    state.autoCrankStartTime = 0;

    syncPhysicsModeUI();
    syncControlButtonsUI();
    if (typeof state.wasm?._ws_set_paused === 'function') {
        state.wasm._ws_set_paused(state.paused ? 1 : 0);
    }
    pushControlsToWasm();
    update3DSceneFromPose(0.016);
    updateTelemetryUI(0);
    updateObdScanner();

    setSpecStatusBanner(
        'ok',
        `Active: ${res.summary.engineName} | ${res.summary.displacementL}L ${res.summary.layoutType}, CR ${res.summary.compressionRatio}:1, ${res.summary.valveSummary}, Map ${res.summary.ecuMapSize}, SHA ${res.sha256Hex.slice(0, 8)}`,
    );
    return true;
}

async function loadBuiltinProfileFile(fileName) {
    const urls = [`./profiles/${fileName}`, `../profiles/${fileName}`];
    let lastErr = null;
    for (const url of urls) {
        try {
            const resp = await fetch(url, { cache: 'no-store' });
            if (resp.ok) {
                const txt = await resp.text();
                return await applyEngineSpecFromJsonText(txt, fileName);
            }
            lastErr = new Error(`HTTP ${resp.status} for ${url}`);
        } catch (err) {
            lastErr = err;
        }
    }
    setSpecStatusBanner('err', `Failed to fetch profile ${fileName}: ${lastErr?.message || 'unavailable'}`);
    return false;
}

function resetActiveSpecPresetBanner() {
    state.activeProfile = null;
    if (ui.selSpecProfile) ui.selSpecProfile.value = '__builtin__';
    setSpecStatusBanner('', 'Active: Built-in preset');
}

function initEngine(layoutId, fuelMode, triggerAutoCrank = true) {
    resetActiveSpecPresetBanner();
    state.layoutId = layoutId;
    state.fuelMode = fuelMode;
    state.clEngType = (fuelMode === 0 || fuelMode === 2) ? 0 : 1;
    state.peakCylBar = 1.01;
    state.peakFpinKn = 0.0;
    state.runnerHistIn = [];
    state.runnerHistEx = [];
    state.acClutchCmd = 0;
    state.smokeFaultPreset = 0;
    state.gndCorroded = 0;
    state.tpsSwapped = 0;
    state.activeEngFaults.clear();
    if (ui.activeFaultLog) ui.activeFaultLog.textContent = 'No active engine faults injected.';

    state.physicsMode = 2;
    const rc = state.wasm._wasm_cl_init(layoutId, state.clEngType, 358.15, 99);
    if (rc === 0) {
        /* _wasm_cl_init defaults enable_1d_euler=1; restore the UI selection
         * (matters for Unified 0D Fast across layout/fuel/reset). */
        applyEnable1dEulerToPlant();
        state.wasm._wasm_cl_scope_reset();
    }
    if (rc !== 0) {
        console.error('Engine init failed with code:', rc);
        return;
    }

    readGeometryFromWasm();
    buildPhase5CPinGrids();
    if (state.audioNode) {
        state.audioNode.port.postMessage({ type: 'reset' });
    }
    buildWebGLEngineScene();
    setCameraPreset('iso');

    if (triggerAutoCrank) {
        state.ecuEnabled = true;
        state.autoCrank = true;
        state.autoCrankStartTime = 0;
    }

    syncPhysicsModeUI();
    syncControlButtonsUI();
    if (typeof state.wasm?._ws_set_paused === 'function') {
        state.wasm._ws_set_paused(state.paused ? 1 : 0);
    }
    pushControlsToWasm();
    update3DSceneFromPose(0.016);
    updateTelemetryUI(0);
    if (isPhase5C()) {
        updateObdScanner();
    }
}

function pushControlsToWasm() {
    if (!state.wasm) return;
    const starterActive = state.starterHold || state.starterLatch || state.autoCrank;
    if (isPhase5C()) {
        state.wasm._wasm_cl_set_controls(
            state.ecuEnabled ? 1 : 0,
            starterActive ? 1 : 0,
            state.pedal,
            state.acClutchCmd ? 1 : 0,
            state.brakeNm,
            state.brakeNm > 0.5 ? 1 : 0
        );
    } else {
        state.wasm._wasm_sim_set_controls(
            state.ecuEnabled ? 1 : 0,
            starterActive ? 1 : 0,
            state.pedal,
            state.brakeNm,
            state.visc,
            state.boostBar
        );
    }
}

function syncControlButtonsUI() {
    if (state.ecuEnabled) {
        ui.btnEcu.textContent = isPhase5C() ? 'Key Run / ECU: ON' : 'ECU / Ignition: ON';
        ui.btnEcu.className = 'primary';
    } else {
        ui.btnEcu.textContent = isPhase5C() ? 'Key Run / ECU: OFF' : 'ECU / Ignition: OFF (Safe-Boot)';
        ui.btnEcu.className = 'danger';
    }

    const cranking = state.starterHold || state.starterLatch || state.autoCrank;
    ui.btnStarter.classList.toggle('cranking', cranking);
    ui.btnStarter.textContent = state.autoCrank
        ? 'Starter: AUTO-CRANKING...'
        : (cranking ? 'Starter: CRANKING' : 'Starter (Hold / Tap)');

    ui.btnPause.textContent = state.paused ? 'Resume' : 'Pause';
    ui.btnPause.classList.toggle('active', state.paused);
    ui.runDot.style.background = state.paused ? '#f59e0b' : '#22c55e';
    ui.runDot.style.boxShadow = state.paused ? '0 0 8px #f59e0b' : '0 0 10px #22c55e';
}

function syncAudioControlsUI() {
    if (!ui.btnAudio) return;
    if (state.audioEnabled) {
        ui.btnAudio.textContent = 'Audio: ON';
        ui.btnAudio.className = 'primary';
    } else {
        ui.btnAudio.textContent = 'Audio: OFF';
        ui.btnAudio.className = '';
    }
}

function postAudioParams() {
    if (!state.audioNode) return;
    state.audioNode.port.postMessage({
        type: 'params',
        gain: state.audioVolume,
        preset: state.audioPreset,
        enabled: state.audioEnabled,
    });
}

async function toggleAudio() {
    if (state.audioInitializing) return;
    if (state.audioEnabled) {
        state.audioEnabled = false;
        postAudioParams();
        syncAudioControlsUI();
        return;
    }

    state.audioInitializing = true;
    try {
        if (!state.audioCtx) {
            const AudioCtx = window.AudioContext || window.webkitAudioContext;
            if (!AudioCtx || !AudioWorkletNode) {
                throw new Error('WebAudio AudioWorklet unsupported in this browser');
            }
            state.audioCtx = new AudioCtx();
            await state.audioCtx.audioWorklet.addModule('./audio_worklet.js');
            state.audioNode = new AudioWorkletNode(state.audioCtx, 'engine-exhaust-processor', {
                numberOfInputs: 0,
                numberOfOutputs: 1,
                outputChannelCount: [2],
            });
            state.audioNode.connect(state.audioCtx.destination);
        }
        if (state.audioCtx.state === 'suspended') {
            await state.audioCtx.resume();
        }
        if (state.wasm) {
            state.lastAudioIdx = state.wasm._wasm_get_audio_write_idx() >>> 0;
        }
        state.audioEnabled = true;
        postAudioParams();
        syncAudioControlsUI();
    } catch (err) {
        console.error('Failed to enable Exhaust Audio:', err);
        state.audioEnabled = false;
        if (ui.btnAudio) {
            ui.btnAudio.textContent = 'Audio: Error';
            ui.btnAudio.className = 'danger';
        }
    } finally {
        state.audioInitializing = false;
    }
}

function pumpAudioSamples() {
    const wasm = state.wasm;
    if (!wasm || !state.audioEnabled || !state.audioNode || !state.audioRingPtr) return;

    const writeIdx = wasm._wasm_get_audio_write_idx() >>> 0;
    let count = (writeIdx - state.lastAudioIdx) >>> 0;
    if (count === 0) return;

    const ringLen = state.audioRingLen;
    if (count > ringLen) {
        state.lastAudioIdx = (writeIdx - ringLen) >>> 0;
        count = ringLen;
    }

    const heapF32 = wasm.HEAPF32;
    const baseFloatIdx = state.audioRingPtr >>> 2;
    const mask = ringLen - 1;
    const start = state.lastAudioIdx & mask;
    const chunk = new Float32Array(count);
    const firstPart = Math.min(count, ringLen - start);
    chunk.set(heapF32.subarray(baseFloatIdx + start, baseFloatIdx + start + firstPart), 0);
    if (firstPart < count) {
        chunk.set(heapF32.subarray(baseFloatIdx, baseFloatIdx + (count - firstPart)), firstPart);
    }

    state.lastAudioIdx = writeIdx;
    state.audioNode.port.postMessage({ type: 'samples', data: chunk }, [chunk.buffer]);
}

function updateTelemetryUI(executedSteps) {
    const wasm = state.wasm;
    const pose = state.poseView;
    if (!wasm || !pose) return;

    const p5c = isPhase5C();
    const rpm = wasm._wasm_get_rpm();
    const omega = rpm * (Math.PI / 30.0);
    const mapPa = wasm._wasm_get_map_pa();
    const mapBar = mapPa / 1e5;
    const turboRpm = wasm._wasm_get_turbo_rpm();
    const tpsPct = wasm._wasm_get_tps() * 100.0;
    const simTime = wasm._wasm_get_sim_time();
    const syncState = wasm._wasm_get_sync_state();
    const flags = wasm._wasm_get_flags() >>> 0;
    const injMs = wasm._wasm_get_inj_pulse_s() * 1e3;
    const pInjBar = wasm._wasm_get_p_inj_pa() / 1e5;
    const wiebeTerms = wasm._wasm_get_wiebe_terms();
    const wave1d = state.enable1dEuler === 1;

    const redlineRpm = FUEL_REDLINES[state.fuelMode] || 6800;

    let fPinMax = 0.0;
    for (let k = 0; k < state.nCyl; k++) {
        const base = k * POSE_STRIDE;
        const pBar = p5c ? wasm._wasm_cl_get_cyl_p_bar(k) : (pose[base + 5] / 1e5);
        const fx = pose[base + 6];
        const fy = pose[base + 7];
        const fKn = Math.hypot(fx, fy) / 1000.0;
        if (fKn > fPinMax) fPinMax = fKn;

        const pEl = document.getElementById(`cyl-p-${k}`);
        const vEl = document.getElementById(`cyl-v-${k}`);
        const rEl = document.getElementById(`cyl-run-${k}`);
        const spkDot = document.getElementById(`cyl-spk-dot-${k}`);
        const injDot = document.getElementById(`cyl-inj-dot-${k}`);
        if (pEl) pEl.textContent = `${pBar.toFixed(1)} bar`;
        if (vEl) vEl.textContent = `IN ${(pose[base + 3] * 1e3).toFixed(1)} / EX ${(pose[base + 4] * 1e3).toFixed(1)}`;
        if (spkDot) spkDot.style.background = view3d.cylSparkAlpha[k] > 0.15 ? '#e0f2fe' : '#334155';
        if (injDot) injDot.style.background = view3d.cylInjAlpha[k] > 0.15 ? '#38bdf8' : '#334155';
        if (rEl) {
            if (p5c) {
                rEl.style.display = 'block';
                rEl.textContent = `T ${wasm._wasm_cl_get_cyl_t_k(k).toFixed(0)} K`;
            } else if (wave1d) {
                const pinBar = wasm._wasm_get_runner_in_p(k) / 1e5;
                const pexBar = wasm._wasm_get_runner_ex_p(k) / 1e5;
                rEl.style.display = 'block';
                rEl.textContent = `IN ${pinBar.toFixed(2)} / EX ${pexBar.toFixed(2)}`;
            } else {
                rEl.style.display = 'none';
            }
        }
    }

    if (wave1d && ui.runnerInVal && ui.runnerExVal && ui.runnerWaveVal) {
        const pIn0 = wasm._wasm_get_runner_in_p(0);
        const pEx0 = wasm._wasm_get_runner_ex_p(0);
        state.runnerHistIn.push(pIn0);
        state.runnerHistEx.push(pEx0);
        if (state.runnerHistIn.length > 120) state.runnerHistIn.shift();
        if (state.runnerHistEx.length > 120) state.runnerHistEx.shift();
        const waveInKpa = (Math.max(...state.runnerHistIn) - Math.min(...state.runnerHistIn)) / 1e3;
        const waveExKpa = (Math.max(...state.runnerHistEx) - Math.min(...state.runnerHistEx)) / 1e3;
        ui.runnerInVal.textContent = `IN ${(pIn0 / 1e5).toFixed(3)} bar`;
        ui.runnerExVal.textContent = `EX ${(pEx0 / 1e5).toFixed(3)} bar`;
        ui.runnerWaveVal.textContent = `Wave ΔP: IN ${waveInKpa.toFixed(1)} kPa · EX ${waveExKpa.toFixed(1)} kPa`;
    }

    const pCyl1Bar = p5c ? wasm._wasm_cl_get_cyl_p_bar(0) : (pose[5] / 1e5);
    state.peakCylBar = Math.max(state.peakCylBar * 0.985, pCyl1Bar);
    state.peakFpinKn = Math.max(state.peakFpinKn * 0.985, fPinMax);

    ui.gRpm.textContent = Math.round(rpm).toString();
    ui.gOmega.textContent = `${omega.toFixed(1)} rad/s`;
    ui.barRpm.style.width = `${Math.min(100, Math.max(0, (rpm / redlineRpm) * 100))}%`;

    ui.gMap.textContent = `${mapBar.toFixed(3)} bar`;
    ui.gMapKpa.textContent = `${(mapPa / 1e3).toFixed(1)} kPa`;
    ui.barMap.style.width = `${Math.min(100, Math.max(0, (mapBar / 2.8) * 100))}%`;

    ui.gTurbo.textContent = Math.round(turboRpm).toLocaleString();
    ui.barTurbo.style.width = `${Math.min(100, Math.max(0, (turboRpm / 180000) * 100))}%`;

    const diesel = isDieselActive();
    const hasDbw = typeof wasm._wasm_cl_get_dbw === 'function';
    const appPct = hasDbw ? (wasm._wasm_cl_get_dbw(0) * 100.0) : (state.pedal * 100.0);
    const barPct = diesel ? appPct : tpsPct;
    const lblTps = ui.lblTps || (ui.lblTps = document.getElementById('lbl-tps'));
    if (lblTps) lblTps.textContent = diesel ? 'Accelerator (APP)' : 'Throttle (TPS)';
    ui.gTps.textContent = `${barPct.toFixed(1)}%`;
    ui.barTps.style.width = `${Math.min(100, Math.max(0, barPct))}%`;
    if (hasDbw) {
        if (diesel) {
            const gov = `APP ${appPct.toFixed(0)}% → Rail ${pInjBar.toFixed(0)} bar · Inj ${injMs.toFixed(2)} ms`;
            if (ui.gEtc) ui.gEtc.textContent = `${gov} (Unthrottled)`;
            if (ui.dbwDiag) {
                ui.dbwDiag.textContent = `${gov} · APP ${wasm._wasm_cl_get_dbw(4).toFixed(2)}/${wasm._wasm_cl_get_dbw(5).toFixed(2)} V · Intake 100%`;
            }
        } else {
            const tgtPct = wasm._wasm_cl_get_dbw(1) * 100.0;
            const duty = wasm._wasm_cl_get_dbw(2);
            const chain = `APP ${appPct.toFixed(0)}% → ETC tgt ${tgtPct.toFixed(0)}% → TPS ${tpsPct.toFixed(0)}%`;
            if (ui.gEtc) ui.gEtc.textContent = `${chain} · duty ${duty >= 0 ? '+' : ''}${duty.toFixed(2)}`;
            if (ui.dbwDiag) {
                ui.dbwDiag.textContent = `${chain} · APP ${wasm._wasm_cl_get_dbw(4).toFixed(2)}/${wasm._wasm_cl_get_dbw(5).toFixed(2)} V · TPS ${wasm._wasm_cl_get_dbw(6).toFixed(2)}/${wasm._wasm_cl_get_dbw(7).toFixed(2)} V`;
            }
        }
    }

    const fPinCyl1 = Math.hypot(pose[6], pose[7]) / 1000.0;
    ui.gFpin.textContent = `${fPinCyl1.toFixed(2)} kN`;
    ui.gFpinPk.textContent = `Peak ${state.peakFpinKn.toFixed(2)} kN`;
    ui.barFpin.style.width = `${Math.min(100, Math.max(0, (fPinCyl1 / 35.0) * 100))}%`;

    ui.gPcyl.textContent = `${state.peakCylBar.toFixed(1)} bar`;
    ui.gInj.textContent = `Inj ${injMs.toFixed(2)} ms · ${pInjBar.toFixed(0)} bar`;
    ui.barPcyl.style.width = `${Math.min(100, Math.max(0, (state.peakCylBar / 90.0) * 100))}%`;

    if (ui.pillPinj) ui.pillPinj.textContent = `P_inj: ${pInjBar.toFixed(1)} bar`;
    if (ui.pillWiebe) ui.pillWiebe.textContent = `Wiebe: ${wiebeTerms} Term${wiebeTerms === 1 ? '' : 's'}`;

    const deg = (((pose[0] * 180) / Math.PI) % 720 + 720) % 720;
    ui.hudCrank.textContent = `θ = ${deg.toFixed(1)}°`;
    ui.pillTime.textContent = `t = ${simTime.toFixed(3)} s`;

    const syncLabel = SYNC_NAMES[syncState] || 'NONE';
    ui.pillSync.textContent = `SYNC: ${syncLabel}`;
    ui.pillSync.className = syncState === 2 ? 'pill ok' : (syncState === 1 ? 'pill warn' : 'pill');

    if (executedSteps > 0) {
        ui.pillRt.textContent = `RT: ${state.rtFactorSmoothed.toFixed(2)}x (${executedSteps} steps/f)`;
    }

    if (p5c) {
        const mil = wasm._wasm_cl_get_mil();
        const limp = wasm._wasm_cl_get_limp_home();
        const dtc = wasm._wasm_cl_get_dtc_count();
        const acEng = wasm._wasm_cl_get_ac_engaged();
        const lam = wasm._wasm_cl_get_lambda();
        const stft = wasm._wasm_cl_get_stft() * 100.0;
        const pOilBar = wasm._wasm_cl_get_p_oil_pa() * 1e-5;
        const tCltC = wasm._wasm_cl_get_t_coolant_k() - 273.15;
        const exhTempK = wasm._wasm_cl_get_exh_temp_k();
        const vBatt = wasm._wasm_cl_get_v_batt_v();
        const vGndMv = wasm._wasm_cl_get_extra_telem(6) * 1e3;
        const opac = wasm._wasm_cl_get_opacity_pct();
        const sBlk = wasm._wasm_cl_get_extra_telem(2) * 100.0;
        const sBlu = wasm._wasm_cl_get_extra_telem(3) * 100.0;
        const sWht = wasm._wasm_cl_get_extra_telem(4) * 100.0;
        const dpfPct = wasm._wasm_cl_get_extra_telem(5) * 100.0;
        const torqueNm = wasm._wasm_cl_get_crank_torque_nm();

        const bmPtr = (wasm._wasm_get_bm_state_ptr && wasm.HEAPF32) ? (wasm._wasm_get_bm_state_ptr() >>> 2) : -1;
        const vibRms = (bmPtr >= 0) ? wasm.HEAPF32[bmPtr + 11] : 0.0;
        if (ui.hudP5cLive) {
            ui.hudP5cLive.textContent = `Exh: ${exhTempK.toFixed(0)} K · τ: ${torqueNm.toFixed(1)} N·m · Smoke: ${opac.toFixed(1)}% · Vib: ${vibRms.toFixed(2)} m/s²`;
        }
        const applyPill = (el, txt, cls) => {
            if (!el) return;
            el.textContent = txt;
            el.className = cls;
        };
        applyPill(ui.pillMil, mil ? 'MIL: ON' : 'MIL: OFF', `pill ${mil ? 'danger' : 'ok'}`);
        applyPill(ui.pillLimp, limp ? 'LIMP: ACTIVE' : 'LIMP: OFF', `pill ${limp ? 'danger' : ''}`);
        applyPill(ui.pillDtc, `DTC: ${dtc}`, `pill ${dtc > 0 ? 'warn' : ''}`);
        applyPill(ui.pillAc, acEng ? 'A/C: ENGAGED' : 'A/C: OFF', `pill ${acEng ? 'ok' : ''}`);

        applyPill(ui.obdMilPill, mil ? 'MIL: ON' : 'MIL: OFF', `pill ${mil ? 'danger' : 'ok'}`);
        applyPill(ui.obdLimpPill, limp ? 'LIMP: ACTIVE' : 'LIMP: OFF', `pill ${limp ? 'danger' : ''}`);
        applyPill(ui.obdDtcPill, `DTC: ${dtc}`, `pill ${dtc > 0 ? 'warn' : ''}`);

        if (ui.kP5cLam) ui.kP5cLam.textContent = `${lam.toFixed(2)} / ${stft >= 0 ? '+' : ''}${stft.toFixed(0)}%`;
        if (ui.kP5cPress) ui.kP5cPress.textContent = `${pInjBar.toFixed(1)} / ${pOilBar.toFixed(1)} b`;
        if (ui.kP5cTemp) ui.kP5cTemp.textContent = `${tCltC.toFixed(0)} / ${(exhTempK - 273.15).toFixed(0)} °C`;
        if (ui.kP5cVolt) ui.kP5cVolt.textContent = `${vBatt.toFixed(1)}V / ${vGndMv.toFixed(0)}mV`;

        if (ui.p5cSmokeReadout) {
            ui.p5cSmokeReadout.textContent = `Opacity ${opac.toFixed(1)}% · DPF ${dpfPct.toFixed(0)}%`;
        }
        if (ui.smokeBarBlk) ui.smokeBarBlk.style.width = `${sBlk.toFixed(0)}%`;
        if (ui.smokeBarBlu) ui.smokeBarBlu.style.width = `${sBlu.toFixed(0)}%`;
        if (ui.smokeBarWht) ui.smokeBarWht.style.width = `${sWht.toFixed(0)}%`;
    } else if (ui.hudP5cLive) {
        ui.hudP5cLive.textContent = `Exh: ${view3d.lastExhTempK.toFixed(0)} K · Legacy Mode`;
    }

    ui.flagsHex.textContent = `0x${flags.toString(16).padStart(8, '0')}`;
    ui.flagsWrap.innerHTML = '';

    if (ui.silPartCount && wasm._wasm_sil_get_part_count) {
        const partCount = wasm._wasm_sil_get_part_count();
        ui.silPartCount.textContent = `${partCount} parts`;
    }
    if (ui.silCkpV && state.silSocks.ckp >= 0) {
        ui.silCkpV.textContent = `${wasm._wasm_sil_get_sensor_aux1(state.silSocks.ckp).toFixed(2)} V`;
    }
    if (ui.silCmpV && state.silSocks.cmp >= 0) {
        ui.silCmpV.textContent = `${wasm._wasm_sil_get_sensor_v(state.silSocks.cmp).toFixed(2)} V`;
    }
    if (ui.silMapV && state.silSocks.map >= 0) {
        ui.silMapV.textContent = `${wasm._wasm_sil_get_sensor_v(state.silSocks.map).toFixed(2)} V`;
    }
    if (ui.silCltV && state.silSocks.clt >= 0) {
        ui.silCltV.textContent = `${wasm._wasm_sil_get_sensor_v(state.silSocks.clt).toFixed(2)} V`;
    }
    if (ui.silRailV && state.silSocks.rail >= 0) {
        ui.silRailV.textContent = `${wasm._wasm_sil_get_sensor_v(state.silSocks.rail).toFixed(2)} V`;
    }
    if (ui.silO2V && state.silSocks.o2 >= 0) {
        ui.silO2V.textContent = `${wasm._wasm_sil_get_sensor_v(state.silSocks.o2).toFixed(2)} V`;
    }

    let activeCount = 0;
    for (const f of FLAG_DEFS) {
        if ((flags & f.bit) !== 0) {
            activeCount++;
            const span = document.createElement('span');
            span.className = `pill ${f.sev}`;
            span.textContent = f.name;
            ui.flagsWrap.appendChild(span);
        }
    }
    if (activeCount === 0) {
        const okSpan = document.createElement('span');
        okSpan.className = 'pill ok';
        okSpan.textContent = 'NOMINAL (ALL CLEAR)';
        ui.flagsWrap.appendChild(okSpan);
    }

    if (state.scopeTab === 'strip') {
        drawStripChart();
        drawPVDiagram();
    } else if (!state.oscHold) {
        drawOsc20kScope();
    }
}

/* ---------- UI Event Bindings ---------- */
function bindUIEvents() {
    ui.selLayout.addEventListener('change', () => {
        initEngine(Number(ui.selLayout.value), Number(ui.selFuel.value), true);
    });

    ui.selFuel.addEventListener('change', () => {
        initEngine(Number(ui.selLayout.value), Number(ui.selFuel.value), true);
    });

    if (ui.selSpecProfile) {
        let prevSpecVal = ui.selSpecProfile.value;
        ui.selSpecProfile.addEventListener('change', async () => {
            const val = ui.selSpecProfile.value;
            if (val === '__builtin__') {
                prevSpecVal = '__builtin__';
                initEngine(Number(ui.selLayout.value), Number(ui.selFuel.value), true);
            } else {
                const ok = await loadBuiltinProfileFile(val);
                if (ok) {
                    prevSpecVal = val;
                } else if (!state.activeProfile) {
                    ui.selSpecProfile.value = '__builtin__';
                } else {
                    ui.selSpecProfile.value = prevSpecVal;
                }
            }
        });
    }

    if (ui.btnUploadSpec && ui.inpSpecFile) {
        ui.btnUploadSpec.addEventListener('click', () => {
            ui.inpSpecFile.value = '';
            ui.inpSpecFile.click();
        });
        ui.inpSpecFile.addEventListener('change', async () => {
            const file = ui.inpSpecFile.files && ui.inpSpecFile.files[0];
            if (!file) return;
            try {
                const txt = await file.text();
                const ok = await applyEngineSpecFromJsonText(txt, file.name);
                if (ok && ui.selSpecProfile) {
                    ui.selSpecProfile.value = '__builtin__';
                }
            } catch (err) {
                setSpecStatusBanner('err', `Failed reading ${file.name}: ${err?.message || err}`);
            }
        });
    }

    ui.selPhysics.addEventListener('change', () => {
        /* Unified plant only: toggle enable_1d_euler live in SimClosedLoop
         * (sim_cl_set_1d_euler re-inits runners / seeds port pressures, so
         * no engine re-init or auto-crank). Works for WASM and Native WS
         * via _wasm_cl_set_1d_euler (see applyEnable1dEulerToPlant). */
        syncEnable1dEulerFromSelector();
        state.runnerHistIn = [];
        state.runnerHistEx = [];
        state.peakCylBar = 1.01;
        applyEnable1dEulerToPlant();
        syncPhysicsModeUI();
        update3DSceneFromPose(0.016);
        updateTelemetryUI(0);
    });

    if (ui.btnP5cSi) {
        ui.btnP5cSi.addEventListener('click', () => {
            ui.selFuel.value = '0';
            initEngine(Number(ui.selLayout.value), 0, true);
        });
    }
    if (ui.btnP5cCi) {
        ui.btnP5cCi.addEventListener('click', () => {
            ui.selFuel.value = '1';
            initEngine(Number(ui.selLayout.value), 1, true);
        });
    }
    if (ui.btnP5cAc) {
        ui.btnP5cAc.addEventListener('click', () => {
            state.acClutchCmd = state.acClutchCmd ? 0 : 1;
            syncPhase5CControlButtonsUI();
            pushControlsToWasm();
        });
    }
    if (ui.btnP5cBal) {
        ui.btnP5cBal.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            const cur = state.wasm._wasm_cl_get_balancer_enabled();
            state.wasm._wasm_cl_set_balancer_enabled(cur ? 0 : 1);
            syncPhase5CControlButtonsUI();
        });
    }

    document.querySelectorAll('button[data-smoke-fault]').forEach((btn) => {
        btn.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            const presetId = Number(btn.dataset.smokeFault);
            state.smokeFaultPreset = presetId;
            state.wasm._wasm_cl_set_smoke_demo(presetId);
            syncPhase5CControlButtonsUI();
        });
    });

    document.querySelectorAll('button[data-scope-tab]').forEach((btn) => {
        btn.addEventListener('click', () => {
            document.querySelectorAll('button[data-scope-tab]').forEach((b) => b.classList.remove('active'));
            btn.classList.add('active');
            state.scopeTab = btn.dataset.scopeTab;
            if (ui.scopePanelStrip) ui.scopePanelStrip.style.display = state.scopeTab === 'strip' ? 'block' : 'none';
            if (ui.scopePanelOsc20k) ui.scopePanelOsc20k.style.display = state.scopeTab === 'osc20k' ? 'flex' : 'none';
            if (state.scopeTab === 'strip') {
                drawStripChart();
                drawPVDiagram();
            } else {
                drawOsc20kScope();
            }
        });
    });

    if (ui.btnOscHold) {
        ui.btnOscHold.addEventListener('click', () => {
            state.oscHold = !state.oscHold;
            ui.btnOscHold.textContent = state.oscHold ? 'HOLD' : 'RUN';
            ui.btnOscHold.classList.toggle('danger', state.oscHold);
        });
    }

    document.querySelectorAll('button[data-diag-tab]').forEach((btn) => {
        btn.addEventListener('click', () => {
            document.querySelectorAll('button[data-diag-tab]').forEach((b) => b.classList.remove('active'));
            btn.classList.add('active');
            state.diagTab = btn.dataset.diagTab;
            if (ui.diagTabObd) ui.diagTabObd.style.display = state.diagTab === 'obd' ? 'flex' : 'none';
            if (ui.diagTabFaults) ui.diagTabFaults.style.display = state.diagTab === 'faults' ? 'flex' : 'none';
            if (ui.diagTabSil) ui.diagTabSil.style.display = state.diagTab === 'sil' ? 'flex' : 'none';
            if (state.diagCollapsed && ui.p5cDiagBody) {
                state.diagCollapsed = false;
                ui.p5cDiagBody.style.display = 'flex';
                if (ui.btnP5cCollapse) ui.btnP5cCollapse.textContent = 'Collapse';
            }
        });
    });

    if (ui.btnP5cCollapse) {
        ui.btnP5cCollapse.addEventListener('click', () => {
            state.diagCollapsed = !state.diagCollapsed;
            if (ui.p5cDiagBody) ui.p5cDiagBody.style.display = state.diagCollapsed ? 'none' : 'flex';
            ui.btnP5cCollapse.textContent = state.diagCollapsed ? 'Expand' : 'Collapse';
        });
    }

    if (ui.btnReadDtc) {
        ui.btnReadDtc.addEventListener('click', updateObdScanner);
    }
    if (ui.btnClearDtc) {
        ui.btnClearDtc.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            state.wasm._wasm_clear_dtcs();
            updateTelemetryUI(0);
            updateObdScanner();
        });
    }
    if (ui.btnGndCorr) {
        ui.btnGndCorr.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            state.gndCorroded = state.gndCorroded ? 0 : 1;
            state.wasm._wasm_set_harness_gnd_corroded(state.gndCorroded);
            syncPhase5CControlButtonsUI();
        });
    }
    if (ui.btnSwapTps) {
        ui.btnSwapTps.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            state.tpsSwapped = state.tpsSwapped ? 0 : 1;
            state.wasm._wasm_swap_harness_sens_pins(3, 4);
            syncPhase5CControlButtonsUI();
        });
    }
    if (ui.btnClearAllFaults) {
        ui.btnClearAllFaults.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            SENS_PINS.forEach((_, i) => state.wasm._wasm_set_harness_sens_fault(i, 0));
            ACT_PINS.forEach((_, i) => state.wasm._wasm_set_harness_act_fault(i, 0));
            ENG_FAULTS.forEach((f) => state.wasm._wasm_set_engine_fault(f.id, 0.0));
            state.wasm._wasm_set_harness_gnd_corroded(0);
            if (state.tpsSwapped) {
                state.wasm._wasm_swap_harness_sens_pins(3, 4);
                state.tpsSwapped = 0;
            }
            state.gndCorroded = 0;
            state.smokeFaultPreset = 0;
            state.wasm._wasm_cl_set_smoke_demo(0);
            state.activeEngFaults.clear();
            if (ui.activeFaultLog) ui.activeFaultLog.textContent = 'All faults cleared.';
            buildPhase5CPinGrids();
            syncPhase5CControlButtonsUI();
            updateObdScanner();
        });
    }

    if (ui.selEngFault) {
        ui.selEngFault.innerHTML = '';
        ENG_FAULTS.forEach((f) => {
            const o = document.createElement('option');
            o.value = f.id;
            o.textContent = `[${f.id}] ${f.name}`;
            ui.selEngFault.appendChild(o);
        });
    }
    if (ui.btnApplyEngFault) {
        ui.btnApplyEngFault.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            const id = parseInt(ui.selEngFault.value, 10);
            const val = parseFloat(ui.inpEngFaultVal.value) || 0;
            const nm = ui.selEngFault.options[ui.selEngFault.selectedIndex].textContent;
            state.wasm._wasm_set_engine_fault(id, val);
            state.activeEngFaults.set(nm, val);
            ui.activeFaultLog.textContent = [...state.activeEngFaults.entries()].map(([k, v]) => `${k}=${v}`).join(' | ');
        });
    }
    if (ui.btnZeroEngFault) {
        ui.btnZeroEngFault.addEventListener('click', () => {
            if (!state.wasm || !isPhase5C()) return;
            const id = parseInt(ui.selEngFault.value, 10);
            const nm = ui.selEngFault.options[ui.selEngFault.selectedIndex].textContent;
            state.wasm._wasm_set_engine_fault(id, 0.0);
            state.activeEngFaults.delete(nm);
            ui.activeFaultLog.textContent = state.activeEngFaults.size
                ? [...state.activeEngFaults.entries()].map(([k, v]) => `${k}=${v}`).join(' | ')
                : 'No active engine faults injected.';
        });
    }

    ui.btnEcu.addEventListener('click', () => {
        state.ecuEnabled = !state.ecuEnabled;
        if (!state.ecuEnabled) {
            state.autoCrank = false;
        }
        syncControlButtonsUI();
        pushControlsToWasm();
    });

    const startHold = (ev) => {
        ev.preventDefault();
        state.starterHold = true;
        state.autoCrank = false;
        syncControlButtonsUI();
        pushControlsToWasm();
    };
    const endHold = () => {
        state.starterHold = false;
        syncControlButtonsUI();
        pushControlsToWasm();
    };
    ui.btnStarter.addEventListener('pointerdown', startHold);
    ui.btnStarter.addEventListener('pointerup', endHold);
    ui.btnStarter.addEventListener('pointerleave', endHold);
    ui.btnStarter.addEventListener('pointercancel', endHold);

    ui.chkStarterLatch.addEventListener('change', () => {
        state.starterLatch = ui.chkStarterLatch.checked;
        if (state.starterLatch) state.autoCrank = false;
        syncControlButtonsUI();
        pushControlsToWasm();
    });

    ui.btnAutostart.addEventListener('click', () => {
        state.ecuEnabled = true;
        state.starterLatch = false;
        ui.chkStarterLatch.checked = false;
        state.autoCrank = true;
        state.autoCrankStartTime = state.wasm._wasm_get_sim_time();
        syncControlButtonsUI();
        pushControlsToWasm();
    });

    ui.btnPause.addEventListener('click', () => {
        state.paused = !state.paused;
        if (typeof state.wasm?._ws_set_paused === 'function') {
            state.wasm._ws_set_paused(state.paused ? 1 : 0);
        }
        syncControlButtonsUI();
    });

    ui.btnStep.addEventListener('click', () => {
        if (!state.paused) {
            state.paused = true;
            if (typeof state.wasm?._ws_set_paused === 'function') {
                state.wasm._ws_set_paused(1);
            }
        }
        syncControlButtonsUI();
        pushControlsToWasm();
        if (isPhase5C()) {
            state.wasm._wasm_cl_step_tick();
            updateObdScanner();
        } else {
            state.wasm._wasm_sim_step_fixed(DT_LEGACY);
        }
        state.lastAudioIdx = state.wasm._wasm_get_audio_write_idx() >>> 0;
        update3DSceneFromPose(isPhase5C() ? DT_PHASE5C : DT_LEGACY);
        updateTelemetryUI(1);
    });

    ui.btnReset.addEventListener('click', () => {
        state.ecuEnabled = false;
        state.autoCrank = false;
        state.starterHold = false;
        state.starterLatch = false;
        ui.chkStarterLatch.checked = false;
        initEngine(Number(ui.selLayout.value), Number(ui.selFuel.value), false);
    });

    ui.btnCutaway.addEventListener('click', () => {
        state.glassLiners = !state.glassLiners;
        ui.btnCutaway.textContent = state.glassLiners ? 'Liners: Glass' : 'Liners: Solid';
        ui.btnCutaway.classList.toggle('active', state.glassLiners);
        for (const mat of view3d.linerMaterials) {
            mat.opacity = state.glassLiners ? 0.16 : 0.68;
        }
    });

    document.querySelectorAll('button[data-cam]').forEach((btn) => {
        btn.addEventListener('click', () => {
            document.querySelectorAll('button[data-cam]').forEach((b) => b.classList.remove('active'));
            btn.classList.add('active');
            setCameraPreset(btn.dataset.cam);
        });
    });

    ui.sldPedal.addEventListener('input', () => {
        const pct = Number(ui.sldPedal.value);
        state.pedal = pct / 100.0;
        ui.valPedal.textContent = `${pct} %`;
        pushControlsToWasm();
    });

    ui.sldBrake.addEventListener('input', () => {
        state.brakeNm = Number(ui.sldBrake.value);
        ui.valBrake.textContent = `${state.brakeNm.toFixed(0)} N·m`;
        pushControlsToWasm();
    });

    ui.sldBoost.addEventListener('input', () => {
        state.boostBar = Number(ui.sldBoost.value);
        ui.valBoost.textContent = `${state.boostBar.toFixed(2)} bar`;
        pushControlsToWasm();
    });

    if (ui.btnAudio) {
        ui.btnAudio.addEventListener('click', () => {
            toggleAudio();
        });
    }

    if (ui.selMuffler) {
        ui.selMuffler.addEventListener('change', () => {
            state.audioPreset = Number(ui.selMuffler.value);
            postAudioParams();
        });
    }

    if (ui.sldVolume) {
        ui.sldVolume.addEventListener('input', () => {
            const pct = Number(ui.sldVolume.value);
            state.audioVolume = pct / 100.0;
            if (ui.valVolume) ui.valVolume.textContent = `${pct} %`;
            postAudioParams();
        });
    }

    document.querySelectorAll('button[data-fault-sensor]').forEach((btn) => {
        btn.addEventListener('click', () => {
            if (!state.wasm) return;
            const sensor = btn.dataset.faultSensor;
            const faultFlag = Number(btn.dataset.fault);
            const sockId = state.silSocks[sensor];
            if (sockId >= 0) {
                state.silFaults[sensor] = faultFlag;
                state.wasm._wasm_sil_set_fault(sockId, faultFlag);
                syncSilFaultButtonsUI();
                updateTelemetryUI(0);
            }
        });
    });

    window.addEventListener('resize', resizeViewport);
}

/* ---------- Main Animation Loop ---------- */
function tick(nowMs) {
    if (!state.lastFrameMs) state.lastFrameMs = nowMs;
    const rawDt = (nowMs - state.lastFrameMs) / 1000.0;
    state.lastFrameMs = nowMs;
    const frameDt = Math.min(0.05, Math.max(0.0, rawDt));

    let executed = 0;
    if (!state.paused && state.wasm && frameDt > 0.0) {
        const p5c = isPhase5C();
        if (state.autoCrank) {
            const rpm = state.wasm._wasm_get_rpm();
            const sync = state.wasm._wasm_get_sync_state();
            const elapsedCrank = state.wasm._wasm_get_sim_time() - state.autoCrankStartTime;
            const ready = p5c
                ? ((sync === 2 && rpm >= 480 && elapsedCrank >= 0.40) || elapsedCrank >= 2.2)
                : ((rpm >= 460 && elapsedCrank >= 0.45) || elapsedCrank >= 1.4);
            if (ready) {
                state.autoCrank = false;
                syncControlButtonsUI();
            }
        }
        pushControlsToWasm();

        const t0 = performance.now();
        if (p5c) {
            executed = state.wasm._wasm_cl_step_scope_frame(frameDt);
            if (++state.obdTickCounter >= 6) {
                state.obdTickCounter = 0;
                updateObdScanner();
            }
        } else {
            executed = state.wasm._wasm_sim_step_frame(frameDt, DT_LEGACY);
        }
        const cpuMs = Math.max(0.001, performance.now() - t0);
        pumpAudioSamples();
        const stepDt = p5c ? DT_PHASE5C : DT_LEGACY;
        if (state.wasm.isNativeWs) {
            state.rtFactorSmoothed = state.wasm._ws_get_native_rt();
        } else {
            const instRt = (executed * stepDt * 1000.0) / cpuMs;
            state.rtFactorSmoothed = 0.85 * state.rtFactorSmoothed + 0.15 * instRt;
        }
    } else if (state.paused && state.wasm?.isNativeWs && isPhase5C()) {
        if (++state.obdTickCounter >= 10) {
            state.obdTickCounter = 0;
            updateObdScanner();
        }
    }

    let alpha = 1.0;
    if (state.wasm && state.poseView) {
        state.stateBuffer.ingestFromBridge(state.wasm, state.poseView, frameDt || 0.016);
        const currTickU64 = state.stateBuffer.curr.tickU64;
        if (state.wasm.isNativeWs && !state.paused) {
            if (currTickU64 > state.lastSnapTickU64) {
                const simDtMs = (state.stateBuffer.curr.simTimeS - state.stateBuffer.prev.simTimeS) * 1000.0;
                if (simDtMs > 1.0 && simDtMs < 100.0) {
                    state.snapPeriodMs = 0.7 * state.snapPeriodMs + 0.3 * simDtMs;
                }
                state.lastSnapTickU64 = currTickU64;
                state.lastSnapPerfMs = nowMs;
            }
            if (state.snapPeriodMs > 1.0) {
                alpha = Math.max(0.0, Math.min(1.0, (nowMs - state.lastSnapPerfMs) / state.snapPeriodMs));
            }
        } else {
            state.lastSnapTickU64 = currTickU64;
            state.lastSnapPerfMs = nowMs;
        }
    }

    update3DSceneFromPose(frameDt || 0.016, alpha, true);
    if (m8Recorder.recording) m8Recorder.sampleTelemetryIfRecording(state.wasm, state.stateBuffer);
    updateTelemetryUI(executed);
    requestAnimationFrame(tick);
}

async function boot() {
    initRenderer();
    buildOscChannelLegend();
    bindUIEvents();
    const params = new URLSearchParams(window.location.search);
    const pref = params.get('backend') || 'auto';
    const wsOverride = params.get('ws');
    const explicitWs = pref === 'native' || pref === 'ws' || !!wsOverride;
    const isHttps = window.location.protocol === 'https:';
    const isStaticHost = isHttps && !explicitWs;
    let loadedNative = false;
    if (pref !== 'wasm' && !isStaticHost && (window.location.protocol === 'http:' || isHttps)) {
        try {
            const wsProto = isHttps ? 'wss:' : 'ws:';
            const wsUrl = (wsOverride && /^wss?:\/\//.test(wsOverride)) ? wsOverride : `${wsProto}//${window.location.host}/ws`;
            state.wasm = await createNativeWsModule(wsUrl, 700);
            loadedNative = true;
            state.wasm._onGeomChanged = () => {
                readGeometryFromWasm();
                buildWebGLEngineScene();
                syncPhysicsModeUI();
                if (state.autoCrank) {
                    state.autoCrankStartTime = state.wasm._wasm_get_sim_time();
                }
                update3DSceneFromPose(0.016);
                updateTelemetryUI(0);
                if (isPhase5C()) {
                    updateObdScanner();
                }
            };
        } catch (_err) {
            loadedNative = false;
        }
    }
    if (!loadedNative) {
        state.wasm = await createEngineCore();
    }
    state.backendLabel = loadedNative ? 'Native WS' : (isStaticHost ? 'WASM (Static)' : 'WASM');
    syncEnable1dEulerFromSelector();
    initEngine(Number(ui.selLayout.value), Number(ui.selFuel.value), true);
    requestAnimationFrame(tick);
}

boot().catch((err) => {
    console.error('Failed to boot Engine Digital Twin:', err);
    ui.pillRenderer.textContent = 'Boot Error (see console)';
    ui.pillRenderer.className = 'pill danger';
});

/* === HMTECH_GLB_UI_BEGIN === */
/* ---------- Geometry-Physics Mapping, AutoCAD GLB Rig & Node Mapper Layer ---------- */
const GLB_DEMO_SPECS = Object.freeze({
    i4: {
        url: './assets/test_i4_autocad_zup_mm.glb',
        registryUrl: './assets/test_i4_registry.json',
        label: 'test_i4_zup_mm',
        layoutId: 4,
    },
    v6: {
        url: './assets/test_v6_autocad_zup_mm.glb',
        registryUrl: './assets/test_v6_registry.json',
        label: 'test_v6_zup_mm',
        layoutId: 8,
    },
    v8: {
        url: './assets/test_v8_autocad_zup_mm.glb',
        registryUrl: null,
        label: 'test_v8_zup_mm',
        layoutId: 9,
    },
    i4_option_a: {
        url: './assets/test_i4_option_a_mm.glb',
        registryUrl: './assets/test_i4_option_a_mm_registry.json',
        label: 'test_i4_option_a_mm',
        layoutId: 4,
    },
    v6_option_a: {
        url: './assets/test_v6_option_a_mm.glb',
        registryUrl: './assets/test_v6_option_a_mm_registry.json',
        label: 'test_v6_option_a_mm',
        layoutId: 8,
    },
    v8_option_a: {
        url: './assets/test_v8_option_a_mm.glb',
        registryUrl: './assets/test_v8_option_a_mm_registry.json',
        label: 'test_v8_option_a_mm',
        layoutId: 9,
    },
    boxer4_option_a: {
        url: './assets/test_boxer4_option_a_mm.glb',
        registryUrl: './assets/test_boxer4_option_a_mm_registry.json',
        label: 'test_boxer4_option_a_mm',
        layoutId: null,
    },
});

const BUNDLED_OPTION_A_BY_LAYOUT = Object.freeze({ 4: 'i4_option_a', 8: 'v6_option_a', 9: 'v8_option_a' });

function setGlbHudText(text) {
    const el = document.getElementById('hud-glb-status');
    if (el) el.textContent = text;
}

function formatGlbHud(rpt, prefixExtra = '') {
    const c = rpt.cylinders || {};
    const vt = rpt.valvetrain || {};
    const det = Number.isFinite(rpt.coordDet) ? rpt.coordDet.toFixed(2) : '1.00';
    const frame = rpt.coordPreset || 'UNKNOWN';
    const modeTag = rpt.bindingMode === 'registry' ? 'REG' : 'AUTO';
    const conf = (rpt.conflicts && rpt.conflicts.length > 0) ? ` · ⚠${rpt.conflicts.length}` : '';
    return `GLB[${modeTag}]: ${glbState.label} · ${frame} (det=+${det}) · P${c.piston || 0}/R${c.conrod || 0}/V${c.valveIn || 0} · ${vt.type || 'DOHC'} ${vt.intakeTiltDeg}°/${vt.exhaustTiltDeg}°${prefixExtra}${conf}`;
}

function applyGlbVisibility() {
    const hasRig = !!glbState.rig;
    if (view3d.engineRoot) {
        view3d.engineRoot.visible = (!hasRig || glbState.mode !== 'glb');
    }
    if (glbState.rig && glbState.rig.engineRoot) {
        glbState.rig.engineRoot.visible = (glbState.mode !== 'procedural');
    }
}

function disposeGlbRigOnly() {
    if (glbState.rig && glbState.rig.engineRoot && view3d.scene) {
        glbState.rig.dispose();
        view3d.scene.remove(glbState.rig.engineRoot);
    }
    if (glbState.built) {
        glbState.built.dispose();
        glbState.built = null;
    }
    glbState.rig = null;
}

function syncGlbMapperAndRig() {
    if (state.wasm) {
        glbState.mapper.configureFromBridge(state.wasm);
    }
    disposeGlbRigOnly();
    if (!glbState._suppressAutoload && glbState.isBundled && glbState.mode !== 'procedural' &&
        Number.isInteger(state.layoutId) && glbState.bundledLayoutId !== state.layoutId) {
        const nextKey = BUNDLED_OPTION_A_BY_LAYOUT[state.layoutId];
        if (nextKey) {
            const selDemo = document.getElementById('sel-glb-demo');
            if (selDemo) selDemo.value = nextKey;
            loadBundledGlbSpec(nextKey, { switchLayout: false });
            return;
        }
        // Fallback cleanly to procedural view if no bundled GLB exists for this layout
        glbState.lastParsed = null;
        glbState.registry = null;
        glbState.bundledKey = null;
        glbState.bundledLayoutId = null;
        applyGlbVisibility();
        setGlbHudText('GLB: Procedural fallback (no bundled asset for layout)');
        return;
    }
    if (!glbState.lastParsed || !view3d.scene) {
        applyGlbVisibility();
        if (glbState.mapperUI) glbState.mapperUI.refresh();
        return;
    }

    const built = buildThreeSceneFromGLB(glbState.lastParsed, THREE);
    let rig;
    if (glbState.registry) {
        rig = new GlbRigAdapter(THREE, { registry: glbState.registry });
        glbState.manifest = rig.manifest;
    } else {
        const m = normalizeManifest(glbState.manifest);
        glbState.manifest = m;
        const basePreset = COORD_PRESETS[m.coordPreset] || COORD_PRESETS.AUTOCAD_ZUP_MM_CRANK_Y;
        const coord = new CoordAdapter({
            name: basePreset.name,
            unitScale: basePreset.unitScale,
            rotMat3: basePreset.rotMat3,
            originOffsetM: m.originOffsetM,
        });
        rig = new GlbRigAdapter(THREE, {
            coord,
            restPoseMode: m.restPoseMode,
            manifest: m,
        });
    }

    const rpt = rig.bindScene(built.root, glbState.mapper);
    const rw = rig.runnerWave;
    if (rw) {
        glbState.mapper.waveIntakeScalePa = (rw.intakeScaleKpa || 25) * 1000.0;
        glbState.mapper.waveExhaustScalePa = (rw.exhaustScaleKpa || 140) * 1000.0;
        rig.setWaveMode(rw.mode || 'emissive');
    }
    view3d.scene.add(rig.engineRoot);
    glbState.built = built;
    glbState.rig = rig;
    applyGlbVisibility();

    setGlbHudText(formatGlbHud(rpt));
    if (glbState.mapperUI) glbState.mapperUI.refresh();
}

function loadGlbArrayBuffer(buf, label, opts = {}) {
    try {
        const expectedSha = glbState.registry && glbState.registry.assetMetadata
            ? glbState.registry.assetMetadata.glbSha256
            : '';
        let shaVerified = false;
        if (expectedSha) {
            const shaRes = verifyGlbSha256(buf, expectedSha);
            if (!shaRes.ok) {
                disposeGlbRigOnly();
                glbState.lastParsed = null;
                glbState.sha256Verified = false;
                applyGlbVisibility();
                setGlbHudText(`GLB SHA-256 Mismatch (${label || 'asset'}): expected ${shaRes.expected.slice(0, 10)}.. got ${shaRes.actual.slice(0, 10)}..`);
                return false;
            }
            shaVerified = true;
        }
        const parsed = parseGLB(buf);
        glbState.lastParsed = parsed;
        glbState.label = label || 'custom.glb';
        glbState.sha256Verified = shaVerified;
        glbState.isBundled = Boolean(opts.isBundled);
        glbState.bundledKey = opts.bundledKey || null;
        glbState.bundledLayoutId = opts.layoutId !== undefined ? opts.layoutId : null;
        if (glbState.mode === 'procedural') {
            glbState.mode = 'hybrid';
            const selMode = document.getElementById('sel-glb-mode');
            if (selMode) selMode.value = 'hybrid';
        }
        const btnClr = document.getElementById('btn-glb-clear');
        if (btnClr) btnClr.disabled = false;
        const btnMap = document.getElementById('btn-glb-mapper');
        if (btnMap) btnMap.disabled = false;
        syncGlbMapperAndRig();
        return true;
    } catch (err) {
        disposeGlbRigOnly();
        applyGlbVisibility();
        setGlbHudText(`GLB Error: ${err && err.message ? err.message : String(err)}`);
        return false;
    }
}

async function loadBundledGlbSpec(key, opts = {}) {
    const spec = GLB_DEMO_SPECS[key] || GLB_DEMO_SPECS.i4_option_a || GLB_DEMO_SPECS.i4;
    if (!spec) return false;
    const seq = (glbState.loadSeq = (glbState.loadSeq || 0) + 1);
    const selCoord = document.getElementById('sel-glb-coord');
    try {
        if (opts.switchLayout !== false && Number.isInteger(spec.layoutId) &&
            typeof initEngine === 'function' && state.layoutId !== spec.layoutId) {
            const laySel = document.getElementById('sel-layout') || document.getElementById('layout-select');
            if (laySel) laySel.value = String(spec.layoutId);
            glbState._suppressAutoload = true;
            try {
                initEngine(spec.layoutId, state.fuelMode, false);
            } finally {
                glbState._suppressAutoload = false;
            }
        }
        setGlbHudText(`GLB: Fetching ${spec.label}...`);
        let nextRegistry = null;
        if (spec.registryUrl) {
            const regRes = await fetch(spec.registryUrl);
            if (seq !== glbState.loadSeq) return false;
            if (!regRes.ok) throw new Error(`Registry HTTP ${regRes.status}`);
            const regCheck = validateGeometryRegistry(await regRes.text());
            if (!regCheck.ok) throw new Error(`Registry invalid: ${regCheck.errors[0]}`);
            nextRegistry = regCheck.normalized;
            const sf = nextRegistry.coordinateMapping.sourceFrame;
            if (selCoord && COORD_PRESETS[sf]) selCoord.value = sf;
        }
        const res = await fetch(spec.url);
        if (seq !== glbState.loadSeq) return false;
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const buf = await res.arrayBuffer();
        if (seq !== glbState.loadSeq) return false;
        glbState.registry = nextRegistry;
        return loadGlbArrayBuffer(buf, spec.label, {
            isBundled: true,
            bundledKey: key,
            layoutId: spec.layoutId,
        });
    } catch (err) {
        if (seq === glbState.loadSeq) {
            disposeGlbRigOnly();
            applyGlbVisibility();
            setGlbHudText(`GLB Fetch Fail: ${err && err.message ? err.message : String(err)}`);
        }
        return false;
    }
}

function updateGlbRigFromPose(_dt) {
    if (!glbState.rig || !state.wasm || !state.poseView) return;
    if (glbState.mode === 'procedural') {
        glbState.rig.engineRoot.visible = false;
        return;
    }
    glbState.rig.applyPose(glbState.mapper);

    const root = glbState.rig.engineRoot;
    root.visible = true;
    // Unified read-only PhysicsPoseMapper 6-DOF mount pose (with visual axial centering -view3d.shaftMid)
    root.position.z = glbState.mapper.mountZ - (view3d.shaftMid || 0);
    root.updateMatrixWorld();

    const now = performance.now();
    if (now - glbState.lastHudMs > 160) {
        glbState.lastHudMs = now;
        const rpt = glbState.rig.getBindingReport();
        const errUm = (glbState.mapper.maxClosureErrM * 1e6).toFixed(2);
        setGlbHudText(formatGlbHud(rpt, ` · err ${errUm} um`));
    }
}

function initGlbRigUI() {
    const fileInput = document.getElementById('glb-file-input');
    const btnUpload = document.getElementById('btn-glb-upload');
    const regInput = document.getElementById('glb-registry-input');
    const btnRegistry = document.getElementById('btn-glb-registry');
    const selDemo = document.getElementById('sel-glb-demo');
    const btnDemo = document.getElementById('btn-glb-demo');
    const btnMapper = document.getElementById('btn-glb-mapper');
    const btnClear = document.getElementById('btn-glb-clear');
    const selCoord = document.getElementById('sel-glb-coord');
    const selMode = document.getElementById('sel-glb-mode');
    const selWave = document.getElementById('sel-glb-wave');
    const panelEl = document.getElementById('glb-mapper-panel');

    glbState.mapperUI = createGlbNodeMapperUI(panelEl, {
        getRig: () => glbState.rig,
        getManifest: () => glbState.manifest,
        getNCyl: () => glbState.mapper.nCyl,
        getLabel: () => glbState.label,
        onManifestChanged: () => {
            glbState.registry = null;
            if (selCoord) selCoord.value = glbState.manifest.coordPreset;
            if (glbState.lastParsed) syncGlbMapperAndRig();
        },
        onManifestLoaded: (normManifest, fileName) => {
            glbState.registry = null;
            glbState.manifest = normManifest;
            if (selCoord) selCoord.value = normManifest.coordPreset;
            if (glbState.lastParsed) syncGlbMapperAndRig();
            else setGlbHudText(`Manifest loaded (${fileName}) — now load .glb`);
        },
    });

    if (btnUpload && fileInput) {
        btnUpload.addEventListener('click', () => fileInput.click());
        fileInput.addEventListener('change', async (ev) => {
            const file = ev.target.files && ev.target.files[0];
            if (!file) return;
            setGlbHudText(`GLB: Loading ${file.name}...`);
            const buf = await file.arrayBuffer();
            loadGlbArrayBuffer(buf, file.name);
            fileInput.value = '';
        });
    }

    if (btnRegistry && regInput) {
        btnRegistry.addEventListener('click', () => regInput.click());
        regInput.addEventListener('change', async (ev) => {
            const file = ev.target.files && ev.target.files[0];
            if (!file) return;
            try {
                const rawText = await file.text();
                const res = validateGeometryRegistry(rawText);
                if (!res.ok) {
                    setGlbHudText(`Registry Invalid (${file.name}): ${res.errors[0]}`);
                    return;
                }
                glbState.registry = res.normalized;
                const cm = res.normalized.coordinateMapping;
                const detVal = res.so3 ? res.so3.det : undefined;
                const detStr = Number.isFinite(detVal) ? detVal.toFixed(2) : '1.00';
                if (selCoord && COORD_PRESETS[cm.sourceFrame]) {
                    selCoord.value = cm.sourceFrame;
                }
                if (glbState.lastParsed) {
                    syncGlbMapperAndRig();
                } else {
                    setGlbHudText(`Registry OK (${res.normalized.assetMetadata.assetId}): ${cm.sourceFrame} · det=+${detStr} — load .glb`);
                }
            } catch (err) {
                setGlbHudText(`Registry Error: ${err && err.message ? err.message : String(err)}`);
            } finally {
                regInput.value = '';
            }
        });
    }

    if (btnDemo) {
        btnDemo.addEventListener('click', async () => {
            const key = (selDemo && selDemo.value) || 'i4_option_a';
            await loadBundledGlbSpec(key, { switchLayout: true });
        });
    }

    if (btnMapper) {
        btnMapper.addEventListener('click', () => {
            if (!glbState.mapperUI) return;
            const opened = glbState.mapperUI.toggle();
            btnMapper.classList.toggle('active', opened);
        });
    }

    if (btnClear) {
        btnClear.addEventListener('click', () => {
            glbState.lastParsed = null;
            glbState.registry = null;
            glbState.label = '';
            glbState.isBundled = false;
            glbState.bundledKey = null;
            glbState.bundledLayoutId = null;
            glbState.sha256Verified = false;
            glbState.mode = 'procedural';
            if (selMode) selMode.value = 'procedural';
            btnClear.disabled = true;
            if (btnMapper) {
                btnMapper.disabled = true;
                btnMapper.classList.remove('active');
            }
            if (glbState.mapperUI) glbState.mapperUI.setOpen(false);
            disposeGlbRigOnly();
            applyGlbVisibility();
            setGlbHudText('GLB: Procedural Only');
        });
    }

    if (selCoord) {
        selCoord.addEventListener('change', () => {
            glbState.registry = null;
            glbState.manifest.coordPreset = selCoord.value;
            if (glbState.lastParsed) syncGlbMapperAndRig();
        });
    }

    if (selWave) {
        selWave.addEventListener('change', () => {
            if (!glbState.manifest.runnerWave) glbState.manifest.runnerWave = {};
            glbState.manifest.runnerWave.mode = selWave.value;
            if (glbState.rig) glbState.rig.setWaveMode(selWave.value);
        });
    }

    if (selMode) {
        selMode.addEventListener('change', () => {
            glbState.mode = selMode.value;
            applyGlbVisibility();
            if (!glbState.rig && glbState.mode !== 'procedural') {
                setGlbHudText('GLB: Load a .glb or click Load Test');
            }
        });
    }
}

if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', initGlbRigUI, { once: true });
} else {
    initGlbRigUI();
}
/* === HMTECH_GLB_UI_END === */

/* === HMTECH_M8_REPLAY_UI_START === */
const m8Recorder = new DeterministicReplayController(4096);

function m8DownloadText(filename, text, mime) {
    const blob = new Blob([text], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function initM8ReplayUI() {
    const btnRec = document.getElementById('btn-m8-rec');
    const btnCsv = document.getElementById('btn-m8-csv');
    const btnExport = document.getElementById('btn-m8-export');
    const btnLoad = document.getElementById('btn-m8-load');
    const fileIn = document.getElementById('m8-replay-file');
    const btnPlay = document.getElementById('btn-m8-play');
    const btnVerify = document.getElementById('btn-m8-verify');
    const scrub = document.getElementById('m8-scrub-range');
    const selDiv1d = document.getElementById('sel-m8-div1d');
    const badge = document.getElementById('m8-hash-badge');
    if (!btnRec || !badge) return;

    const setBadge = (text, color) => {
        badge.textContent = text;
        badge.style.color = color || 'var(--muted)';
        badge.style.borderColor = color || 'var(--border)';
    };

    const syncButtons = () => {
        btnRec.textContent = m8Recorder.recording ? 'Stop' : 'Rec';
        if (btnCsv) btnCsv.disabled = m8Recorder.ring.count === 0;
        if (btnExport) btnExport.disabled = !m8Recorder.replayDoc;
        if (btnPlay) {
            btnPlay.disabled = !m8Recorder.replayDoc;
            btnPlay.textContent = m8Recorder.replayPlaying ? 'Pause' : 'Play';
        }
        if (btnVerify) btnVerify.disabled = !m8Recorder.replayDoc;
        if (scrub) scrub.disabled = !m8Recorder.replayDoc;
    };

    if (selDiv1d) {
        selDiv1d.addEventListener('change', () => {
            if (!state.wasm || !state.wasm._wasm_cl_set_1d_divider) return;
            const d = Math.max(1, parseInt(selDiv1d.value, 10) || 2);
            state.wasm._wasm_cl_set_1d_divider(d);
        });
    }

    btnRec.addEventListener('click', async () => {
        if (!state.wasm || !isPhase5C()) {
            setBadge('CLOSED-LOOP ONLY', '#f59e0b');
            return;
        }
        try {
            if (!m8Recorder.recording) {
                const div1d = selDiv1d ? (parseInt(selDiv1d.value, 10) || 2) : 2;
                await m8Recorder.startRecording(state.wasm, {
                    layoutId: state.layoutId,
                    engType: state.clEngType,
                    initTempK: 358.15,
                    seed: 42,
                    div1d,
                    enable1dEuler: state.wasm._wasm_cl_get_1d_euler ? (state.wasm._wasm_cl_get_1d_euler() === 1) : false,
                    checkpointIntervalTicks: 20000,
                    initialControls: {
                        keyRun: state.ecuEnabled,
                        keyCrank: state.starterHold || state.starterLatch,
                        pedal: Number(state.pedal) || 0.0,
                        acClutch: !!state.acClutchCmd,
                        dynoTorqueNm: Number(state.brakeNm) || 0.0,
                        clutchEngaged: !!state.clutchEngaged,
                    },
                });
                setBadge('RECORDING...', '#ef4444');
            } else {
                const doc = await m8Recorder.stopRecording(state.wasm);
                setBadge(`REC ${doc.cmdLog.length}c / ${doc.checkpoints.length}ck · ${doc.sha256.slice(0, 10)}`, '#22c55e');
            }
            syncButtons();
        } catch (err) {
            setBadge(`ERR: ${err.message}`, '#ef4444');
        }
    });

    if (btnCsv) {
        btnCsv.addEventListener('click', () => {
            if (m8Recorder.ring.count === 0) return;
            m8DownloadText('hmtech_telemetry.csv', m8Recorder.ring.toCSV(), 'text/csv;charset=utf-8');
        });
    }

    if (btnExport) {
        btnExport.addEventListener('click', () => {
            if (!m8Recorder.replayDoc) return;
            m8DownloadText('hmtech_session.hmreplay.json', JSON.stringify(m8Recorder.replayDoc, null, 2), 'application/json');
        });
    }

    if (btnLoad && fileIn) {
        btnLoad.addEventListener('click', () => fileIn.click());
        fileIn.addEventListener('change', async () => {
            const f = fileIn.files && fileIn.files[0];
            if (!f || !state.wasm) return;
            try {
                const txt = await f.text();
                await m8Recorder.prepareReplay(state.wasm, txt);
                if (scrub) scrub.value = '0';
                setBadge(`LOADED ${m8Recorder.replayDoc.checkpoints.length}ck · READY`, '#38bdf8');
                syncButtons();
            } catch (err) {
                setBadge(`LOAD ERR: ${err.message}`, '#ef4444');
            } finally {
                fileIn.value = '';
            }
        });
    }

    if (btnPlay) {
        btnPlay.addEventListener('click', () => {
            if (!m8Recorder.replayDoc || !state.wasm) return;
            m8Recorder.replayPlaying = !m8Recorder.replayPlaying;
            state.paused = !m8Recorder.replayPlaying;
            if (state.wasm.isNativeWs && state.wasm._ws_set_paused) {
                state.wasm._ws_set_paused(state.paused ? 1 : 0);
            }
            setBadge(m8Recorder.replayPlaying ? 'REPLAY PLAYING' : 'REPLAY PAUSED', '#38bdf8');
            syncButtons();
        });
    }

    if (btnVerify) {
        btnVerify.addEventListener('click', async () => {
            if (!m8Recorder.replayDoc || !state.wasm) return;
            try {
                setBadge('VERIFYING...', '#f59e0b');
                const endTick = BigInt(m8Recorder.replayDoc.endTickU64 || '0');
                const res = await m8Recorder.scrubToTick(state.wasm, endTick);
                if (scrub) scrub.value = '1000';
                if (res.ok) {
                    setBadge(`HASH MATCH (${res.matched}/${res.expectedTotal}) ${res.liveHash.slice(0, 10)}`, '#22c55e');
                } else {
                    setBadge(`HASH MISMATCH @${res.firstMismatch ? res.firstMismatch.tick_u64 : '?'}`, '#ef4444');
                }
            } catch (err) {
                setBadge(`VERIFY ERR: ${err.message}`, '#ef4444');
            }
        });
    }

    if (scrub) {
        scrub.addEventListener('change', async () => {
            if (!m8Recorder.replayDoc || !state.wasm) return;
            try {
                const frac = Math.max(0, Math.min(1000, parseInt(scrub.value, 10) || 0));
                const endTick = BigInt(m8Recorder.replayDoc.endTickU64 || '0');
                const target = (endTick * BigInt(frac)) / 1000n;
                const res = await m8Recorder.scrubToTick(state.wasm, target);
                setBadge(
                    res.ok
                        ? `SCRUB t=${target.toString()} · MATCH ${res.liveHash.slice(0, 8)}`
                        : `SCRUB t=${target.toString()} · MISMATCH`,
                    res.ok ? '#22c55e' : '#ef4444'
                );
            } catch (err) {
                setBadge(`SCRUB ERR: ${err.message}`, '#ef4444');
            }
        });
    }
    syncButtons();
}

if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', initM8ReplayUI, { once: true });
} else {
    initM8ReplayUI();
}
/* === HMTECH_M8_REPLAY_UI_END === */
