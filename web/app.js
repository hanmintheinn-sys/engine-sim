import createEngineCore from './engine_core.mjs';
import * as THREE from './vendor/three.module.min.js';

const DT_FIXED = 0.00025;
const TRACE_STRIDE = 16;
const POSE_STRIDE = 8;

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

const ui = {
    runDot: document.getElementById('run-dot'),
    pillRenderer: document.getElementById('pill-renderer'),
    pillSync: document.getElementById('pill-sync'),
    pillPinj: document.getElementById('pill-pinj'),
    pillWiebe: document.getElementById('pill-wiebe'),
    pillRt: document.getElementById('pill-rt'),
    pillTime: document.getElementById('pill-time'),
    hudLayout: document.getElementById('hud-layout'),
    hudCrank: document.getElementById('hud-crank'),
    cylStrip: document.getElementById('cyl-strip'),
    viewportWrap: document.getElementById('viewport-wrap'),
    viewportCanvas: document.getElementById('viewport-canvas'),
    stripCanvas: document.getElementById('strip-canvas'),
    pvCanvas: document.getElementById('pv-canvas'),
    selLayout: document.getElementById('sel-layout'),
    selFuel: document.getElementById('sel-fuel'),
    selPhysics: document.getElementById('sel-physics'),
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
    valPedal: document.getElementById('val-pedal'),
    valBrake: document.getElementById('val-brake'),
    valBoost: document.getElementById('val-boost'),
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
    barTps: document.getElementById('bar-tps'),
    gFpin: document.getElementById('g-fpin'),
    gFpinPk: document.getElementById('g-fpin-pk'),
    barFpin: document.getElementById('bar-fpin'),
    gPcyl: document.getElementById('g-pcyl'),
    gInj: document.getElementById('g-inj'),
    barPcyl: document.getElementById('bar-pcyl'),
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
};

const state = {
    wasm: null,
    poseView: null,
    traceRingView: null,
    traceRingCap: 1024,
    layoutId: 4,
    fuelMode: 0,
    physicsMode: 0,
    nCyl: 4,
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
};

/* ---------- 3D WebGL Twin + 2D Isometric Fallback ---------- */
const view3d = {
    useWebGL: false,
    renderer: null,
    scene: null,
    camera: null,
    engineRoot: null,
    crankGroup: null,
    cylObjects: [],
    linerMaterials: [],
    disposables: [],
    spherical: null,
    target: null,
    camTheta: 0.68,
    camPhi: 1.15,
    camRadius: 0.68,
    pointers: new Map(),
    prevPinchDist: null,
    ctx2d: null,
};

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
    view3d.engineRoot = null;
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
    const span = Math.max(0.28, (state.nCyl * 0.065) + 0.25);
    const baseDist = Math.min(1.35, Math.max(0.46, span));
    if (preset === 'iso') {
        view3d.camTheta = 0.68;
        view3d.camPhi = 1.15;
        view3d.camRadius = baseDist;
    } else if (preset === 'front') {
        view3d.camTheta = 0.0;
        view3d.camPhi = 1.42;
        view3d.camRadius = baseDist * 0.92;
    } else if (preset === 'side') {
        view3d.camTheta = Math.PI * 0.5;
        view3d.camPhi = 1.38;
        view3d.camRadius = baseDist * 1.05;
    } else if (preset === 'top') {
        view3d.camTheta = 0.0;
        view3d.camPhi = 0.22;
        view3d.camRadius = baseDist * 1.05;
    }
    updateCameraFromSpherical();
}

function buildWebGLEngineScene() {
    if (!view3d.useWebGL) return;
    disposeSceneObjects();

    const g = state.geom;
    const nCyl = state.nCyl;
    const zDraws = computeCylinderZDrawOffsets(g.cyl);

    const root = new THREE.Group();
    view3d.engineRoot = root;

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

    let zMin = 0;
    let zMax = 0;
    for (let k = 0; k < nCyl; k++) {
        zMin = Math.min(zMin, zDraws[k]);
        zMax = Math.max(zMax, zDraws[k]);
    }
    const shaftLen = (zMax - zMin) + 0.16;
    const shaftMid = 0.5 * (zMin + zMax);

    const crankGroup = new THREE.Group();
    view3d.crankGroup = crankGroup;

    const mainShaftGeo = trackDisposable(new THREE.CylinderGeometry(0.017, 0.017, shaftLen, 20));
    mainShaftGeo.rotateX(Math.PI * 0.5);
    const mainShaft = new THREE.Mesh(mainShaftGeo, crankMat);
    mainShaft.position.set(0, 0, shaftMid);
    crankGroup.add(mainShaft);

    const fwGeo = trackDisposable(new THREE.CylinderGeometry(0.082, 0.082, 0.014, 36));
    fwGeo.rotateX(Math.PI * 0.5);
    const flywheel = new THREE.Mesh(fwGeo, cwMat);
    flywheel.position.set(0, 0, zMin - 0.068);
    crankGroup.add(flywheel);

    const trigRingGeo = trackDisposable(new THREE.TorusGeometry(0.068, 0.004, 10, 40));
    const trigRing = new THREE.Mesh(trigRingGeo, ringMat);
    trigRing.position.set(0, 0, zMax + 0.068);
    crankGroup.add(trigRing);

    const pulleyGeo = trackDisposable(new THREE.CylinderGeometry(0.036, 0.036, 0.016, 24));
    pulleyGeo.rotateX(Math.PI * 0.5);
    const pulley = new THREE.Mesh(pulleyGeo, crankMat);
    pulley.position.set(0, 0, zMax + 0.062);
    crankGroup.add(pulley);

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

    const boreR = 0.5 * g.B;
    const pistonH = 0.044;
    const crownTopOffset = 0.018;
    const headDeckY = g.sTdc + crownTopOffset + 0.011;
    const linerLen = (g.S + pistonH + 0.022);
    const linerCenterY = 0.5 * (g.sTdc + (g.sTdc - g.S)) + 0.002;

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

    for (let k = 0; k < nCyl; k++) {
        const cylGroup = new THREE.Group();
        cylGroup.position.set(0, 0, zDraws[k]);
        cylGroup.rotation.z = -g.cyl[k].bank;

        const linerMat = trackDisposable(new THREE.MeshStandardMaterial({
            color: 0x64748b,
            metalness: 0.4,
            roughness: 0.25,
            transparent: true,
            opacity: state.glassLiners ? 0.16 : 0.65,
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
            emissiveIntensity: 0.2,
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

        root.add(cylGroup);
        view3d.cylObjects.push({
            pistonGroup,
            rodPivot,
            gasMesh,
            gasMat,
            valveInMesh,
            valveExMesh,
            crownTopOffset,
            headDeckY,
        });
    }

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
        view3d.target = new THREE.Vector3(0, 0.135, 0);

        const hemi = new THREE.HemisphereLight(0xcbe5ff, 0x1e293b, 1.05);
        scene.add(hemi);

        const dirMain = new THREE.DirectionalLight(0xffffff, 1.9);
        dirMain.position.set(1.2, 2.0, 1.6);
        scene.add(dirMain);

        const dirRim = new THREE.DirectionalLight(0x38bdf8, 0.9);
        dirRim.position.set(-1.4, 0.8, -1.2);
        scene.add(dirRim);

        const grid = new THREE.GridHelper(1.2, 24, 0x334155, 0x1e293b);
        grid.position.y = -0.095;
        scene.add(grid);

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
                view3d.camRadius = Math.max(0.24, Math.min(2.2, view3d.camRadius + delta * 0.0022));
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
        view3d.camRadius = Math.max(0.24, Math.min(2.2, view3d.camRadius * (1 + ev.deltaY * 0.001)));
        updateCameraFromSpherical();
    }, { passive: false });
}

function updateCombustionVisual(gasMesh, gasMat, pCylPa, yPiston, crownTopOffset, headDeckY) {
    const crownTop = yPiston + crownTopOffset;
    const hGas = Math.max(0.002, headDeckY - crownTop);
    gasMesh.position.y = crownTop + 0.5 * hGas;
    gasMesh.scale.y = hGas;

    const pBar = pCylPa / 1e5;
    if (pBar < 0.95) {
        gasMat.color.setHex(0x38bdf8);
        gasMat.emissive.setHex(0x0284c7);
        gasMat.emissiveIntensity = 0.28;
        gasMat.opacity = 0.22;
    } else if (pBar < 16.0) {
        const t = Math.min(1, (pBar - 0.95) / 15.05);
        gasMat.color.setRGB(0.25 + 0.72 * t, 0.65 - 0.12 * t, 0.95 - 0.78 * t);
        gasMat.emissive.setRGB(0.1 + 0.7 * t, 0.35 * t, 0.2 * (1 - t));
        gasMat.emissiveIntensity = 0.2 + 0.7 * t;
        gasMat.opacity = 0.18 + 0.35 * t;
    } else {
        const t = Math.min(1, (pBar - 16.0) / 48.0);
        gasMat.color.setRGB(1.0, 0.45 + 0.48 * t, 0.12 + 0.7 * t);
        gasMat.emissive.setRGB(1.0, 0.42 + 0.45 * t, 0.08 + 0.65 * t);
        gasMat.emissiveIntensity = 1.0 + 1.8 * t;
        gasMat.opacity = 0.55 + 0.4 * t;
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
        const phi = pose[base + 2];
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
        ctx.fillStyle = pBar > 12 ? `rgba(249,115,22,${glowAlpha})` : `rgba(56,189,248,0.22)`;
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
        void phi;
    }
}

function update3DSceneFromPose() {
    const pose = state.poseView;
    if (!pose) return;

    if (!view3d.useWebGL) {
        render2DFallback();
        return;
    }

    const thetaCrank = pose[0];
    if (view3d.crankGroup) {
        view3d.crankGroup.rotation.z = -thetaCrank;
    }

    for (let k = 0; k < view3d.cylObjects.length; k++) {
        const co = view3d.cylObjects[k];
        const base = k * POSE_STRIDE;
        const yPiston = pose[base + 1];
        const phiRod = pose[base + 2];
        const liftIn = pose[base + 3];
        const liftEx = pose[base + 4];
        const pCyl = pose[base + 5];

        co.pistonGroup.position.y = yPiston;
        co.rodPivot.position.y = yPiston;
        co.rodPivot.rotation.z = phiRod;
        co.valveInMesh.position.y = -liftIn;
        co.valveExMesh.position.y = -liftEx;
        updateCombustionVisual(co.gasMesh, co.gasMat, pCyl, yPiston, co.crownTopOffset, co.headDeckY);
    }

    view3d.renderer.render(view3d.scene, view3d.camera);
}

/* ---------- Real-time Scopes (Strip Chart & p-V Loop) ---------- */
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
    const totalSteps = wasm._wasm_get_n_steps() >>> 0;
    const nSamples = Math.min(cap, Math.max(2, totalSteps));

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
    const Vc = Vd / (g.cr - 1.0);
    const vMin = Vc;
    const vMax = Vc + Vd;

    const cap = state.traceRingCap;
    const latestIdx = wasm._wasm_get_trace_latest_idx();
    const totalSteps = wasm._wasm_get_n_steps() >>> 0;
    const nSamples = Math.min(cap, Math.max(2, totalSteps));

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
            <span class="cyl-id">CYL ${k + 1}</span>
            <span id="cyl-p-${k}">1.01 bar</span>
            <span id="cyl-v-${k}">IN 0.0 / EX 0.0</span>
            <span id="cyl-run-${k}" style="color:#94a3b8;display:none;">P_in 1.01 / P_ex 1.05</span>
        `;
        ui.cylStrip.appendChild(div);
    }
}

function syncPhysicsModeUI() {
    const is0D1D = state.physicsMode === 1;
    const physLabel = is0D1D ? '0D+1D Euler' : 'Fast MVEM';
    const fuelLabel = FUEL_NAMES[state.fuelMode] || 'SI MPI (PFI)';
    ui.hudLayout.textContent = `${LAYOUT_NAMES[state.layoutId] || state.layoutId} · ${state.nCyl} CYL · ${fuelLabel} · ${physLabel}`;
    ui.gaugeModeTag.textContent = `${fuelLabel.toUpperCase()} · ${is0D1D ? 'NASA-7/1D' : 'MVEM'}`;
    if (ui.pvLegend) {
        ui.pvLegend.textContent = is0D1D ? 'NASA-7 P [bar] vs V/Vd' : 'P [bar] vs V/Vd';
    }
    if (ui.runnerBar) {
        ui.runnerBar.style.display = is0D1D ? 'flex' : 'none';
    }
    for (let k = 0; k < state.nCyl; k++) {
        const rEl = document.getElementById(`cyl-run-${k}`);
        if (rEl) rEl.style.display = is0D1D ? 'block' : 'none';
    }
}

function initEngine(layoutId, fuelMode, triggerAutoCrank = true) {
    state.layoutId = layoutId;
    state.fuelMode = fuelMode;
    state.peakCylBar = 1.01;
    state.peakFpinKn = 0.0;
    state.runnerHistIn = [];
    state.runnerHistEx = [];

    const rc = state.wasm._wasm_sim_init(layoutId, fuelMode, 99);
    if (rc !== 0) {
        console.error('wasm_sim_init failed with code:', rc);
        return;
    }
    if (state.physicsMode !== 0) {
        state.wasm._wasm_sim_set_physics_mode(state.physicsMode);
    }
    readGeometryFromWasm();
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
    pushControlsToWasm();
    update3DSceneFromPose();
    updateTelemetryUI(0);
}

function pushControlsToWasm() {
    if (!state.wasm) return;
    const starterActive = state.starterHold || state.starterLatch || state.autoCrank;
    state.wasm._wasm_sim_set_controls(
        state.ecuEnabled ? 1 : 0,
        starterActive ? 1 : 0,
        state.pedal,
        state.brakeNm,
        state.visc,
        state.boostBar
    );
}

function syncControlButtonsUI() {
    if (state.ecuEnabled) {
        ui.btnEcu.textContent = 'ECU / Ignition: ON';
        ui.btnEcu.className = 'primary';
    } else {
        ui.btnEcu.textContent = 'ECU / Ignition: OFF (Safe-Boot)';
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
    const is0D1D = wasm._wasm_get_physics_mode() === 1;

    const redlineRpm = FUEL_REDLINES[state.fuelMode] || 6800;

    let fPinMax = 0.0;
    let pCylMaxBar = 0.0;
    for (let k = 0; k < state.nCyl; k++) {
        const base = k * POSE_STRIDE;
        const pBar = pose[base + 5] / 1e5;
        const fx = pose[base + 6];
        const fy = pose[base + 7];
        const fKn = Math.hypot(fx, fy) / 1000.0;
        if (fKn > fPinMax) fPinMax = fKn;
        if (pBar > pCylMaxBar) pCylMaxBar = pBar;

        const pEl = document.getElementById(`cyl-p-${k}`);
        const vEl = document.getElementById(`cyl-v-${k}`);
        const rEl = document.getElementById(`cyl-run-${k}`);
        if (pEl) pEl.textContent = `${pBar.toFixed(1)} bar`;
        if (vEl) vEl.textContent = `IN ${(pose[base + 3] * 1e3).toFixed(1)} / EX ${(pose[base + 4] * 1e3).toFixed(1)}`;
        if (rEl) {
            if (is0D1D) {
                const pinBar = wasm._wasm_get_runner_in_p(k) / 1e5;
                const pexBar = wasm._wasm_get_runner_ex_p(k) / 1e5;
                rEl.style.display = 'block';
                rEl.textContent = `IN ${pinBar.toFixed(2)} / EX ${pexBar.toFixed(2)}`;
            } else {
                rEl.style.display = 'none';
            }
        }
    }

    if (is0D1D && ui.runnerInVal && ui.runnerExVal && ui.runnerWaveVal) {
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
    state.peakCylBar = Math.max(state.peakCylBar * 0.985, pose[5] / 1e5);
    state.peakFpinKn = Math.max(state.peakFpinKn * 0.985, fPinMax);

    ui.gRpm.textContent = Math.round(rpm).toString();
    ui.gOmega.textContent = `${omega.toFixed(1)} rad/s`;
    ui.barRpm.style.width = `${Math.min(100, Math.max(0, (rpm / redlineRpm) * 100))}%`;

    ui.gMap.textContent = `${mapBar.toFixed(3)} bar`;
    ui.gMapKpa.textContent = `${(mapPa / 1e3).toFixed(1)} kPa`;
    ui.barMap.style.width = `${Math.min(100, Math.max(0, (mapBar / 2.8) * 100))}%`;

    ui.gTurbo.textContent = Math.round(turboRpm).toLocaleString();
    ui.barTurbo.style.width = `${Math.min(100, Math.max(0, (turboRpm / 180000) * 100))}%`;

    ui.gTps.textContent = `${tpsPct.toFixed(1)}%`;
    ui.barTps.style.width = `${Math.min(100, Math.max(0, tpsPct))}%`;

    const fPinCyl1 = Math.hypot(pose[6], pose[7]) / 1000.0;
    ui.gFpin.textContent = `${fPinCyl1.toFixed(2)} kN`;
    ui.gFpinPk.textContent = `Peak ${state.peakFpinKn.toFixed(2)} kN`;
    ui.barFpin.style.width = `${Math.min(100, Math.max(0, (fPinCyl1 / 35.0) * 100))}%`;

    ui.gPcyl.textContent = `${state.peakCylBar.toFixed(1)} bar`;
    ui.gInj.textContent = `Inj ${injMs.toFixed(2)} ms · ${pInjBar.toFixed(0)} bar`;
    ui.barPcyl.style.width = `${Math.min(100, Math.max(0, (state.peakCylBar / 90.0) * 100))}%`;

    if (ui.pillPinj) {
        ui.pillPinj.textContent = `P_inj: ${pInjBar.toFixed(1)} bar`;
    }
    if (ui.pillWiebe) {
        ui.pillWiebe.textContent = `Wiebe: ${wiebeTerms} Term${wiebeTerms === 1 ? '' : 's'}`;
    }

    const deg = (((pose[0] * 180) / Math.PI) % 720 + 720) % 720;
    ui.hudCrank.textContent = `θ = ${deg.toFixed(1)}°`;
    ui.pillTime.textContent = `t = ${simTime.toFixed(3)} s`;

    const syncLabel = SYNC_NAMES[syncState] || 'NONE';
    ui.pillSync.textContent = `SYNC: ${syncLabel}`;
    ui.pillSync.className = syncState === 2 ? 'pill ok' : (syncState === 1 ? 'pill warn' : 'pill');

    if (executedSteps > 0) {
        ui.pillRt.textContent = `RT: ${state.rtFactorSmoothed.toFixed(2)}x (${executedSteps} steps/f)`;
    }

    ui.flagsHex.textContent = `0x${flags.toString(16).padStart(8, '0')}`;
    ui.flagsWrap.innerHTML = '';

    if (ui.silPartCount && wasm._wasm_sil_get_part_count) {
        const partCount = wasm._wasm_sil_get_part_count();
        ui.silPartCount.textContent = `${partCount} parts`;
    }
    if (ui.silCkpV && state.silSocks.ckp >= 0) {
        const ckpVpk = wasm._wasm_sil_get_sensor_aux1(state.silSocks.ckp);
        ui.silCkpV.textContent = `${ckpVpk.toFixed(2)} V`;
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

    drawStripChart();
    drawPVDiagram();
}

/* ---------- UI Event Bindings ---------- */
function bindUIEvents() {
    ui.selLayout.addEventListener('change', () => {
        initEngine(Number(ui.selLayout.value), Number(ui.selFuel.value), true);
    });

    ui.selFuel.addEventListener('change', () => {
        initEngine(Number(ui.selLayout.value), Number(ui.selFuel.value), true);
    });

    ui.selPhysics.addEventListener('change', () => {
        state.physicsMode = Number(ui.selPhysics.value);
        state.runnerHistIn = [];
        state.runnerHistEx = [];
        state.peakCylBar = 1.01;
        if (state.wasm) {
            state.wasm._wasm_sim_set_physics_mode(state.physicsMode);
        }
        syncPhysicsModeUI();
        update3DSceneFromPose();
        updateTelemetryUI(0);
    });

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
        syncControlButtonsUI();
    });

    ui.btnStep.addEventListener('click', () => {
        if (!state.paused) state.paused = true;
        syncControlButtonsUI();
        pushControlsToWasm();
        state.wasm._wasm_sim_step_fixed(DT_FIXED);
        state.lastAudioIdx = state.wasm._wasm_get_audio_write_idx() >>> 0;
        update3DSceneFromPose();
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
            mat.opacity = state.glassLiners ? 0.16 : 0.65;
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
        if (state.autoCrank) {
            const rpm = state.wasm._wasm_get_rpm();
            const elapsedCrank = state.wasm._wasm_get_sim_time() - state.autoCrankStartTime;
            if ((rpm >= 460 && elapsedCrank >= 0.45) || elapsedCrank >= 1.4) {
                state.autoCrank = false;
                syncControlButtonsUI();
            }
        }
        pushControlsToWasm();

        const t0 = performance.now();
        executed = state.wasm._wasm_sim_step_frame(frameDt, DT_FIXED);
        const cpuMs = Math.max(0.001, performance.now() - t0);
        pumpAudioSamples();
        const instRt = (executed * DT_FIXED * 1000.0) / cpuMs;
        state.rtFactorSmoothed = 0.85 * state.rtFactorSmoothed + 0.15 * instRt;
    }

    update3DSceneFromPose();
    updateTelemetryUI(executed);
    requestAnimationFrame(tick);
}

async function boot() {
    initRenderer();
    bindUIEvents();
    state.wasm = await createEngineCore();
    initEngine(4, 0, true);
    requestAnimationFrame(tick);
}

boot().catch((err) => {
    console.error('Failed to boot Engine Digital Twin:', err);
    ui.pillRenderer.textContent = 'Boot Error (see console)';
    ui.pillRenderer.className = 'pill danger';
});
