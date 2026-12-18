// AutoCAD / Blender GLB Rig Adapter:
//   - Converts CAD coordinates -> Canonical Engine Frame
//   - Auto-binds GLB nodes via naming contract OR rig_manifest.json overrides
//   - Wraps world-origin-baked CAD parts inside exact kinematic Pivot Groups
//   - Supports V6/V8 dual-bank cams (own-centerline pivots) & DOHC/SOHC valve stem tilt
//   - Zero per-frame heap allocations in applyPose()

import { MAX_CYL, MAX_RUNNER_CELLS, WAVE_TEX_W, WAVE_TEX_H, CoordAdapter, COORD_PRESETS , computeExhaustBlackbody } from './geom_physics_mapper.js';
import {
    GEOMETRY_REGISTRY_SCHEMA_VERSION,
    validateGeometryRegistry,
    validateBasisMatrixSO3,
    buildAssetToEngineMatrix4,
} from './geometry_registry_loader.js';

export const RIG_MANIFEST_SCHEMA = 'hmtech.rig_manifest.v1';
export const STATIC_OVERRIDE = '__STATIC__';

const REGISTRY_SINGLE_ROLE_MAP = Object.freeze({
    CRANK_SHAFT: 'crank',
    FLYWHEEL: 'flywheel',
    PULLEY_CRANK: 'pulleyCrank',
    CAM_IN_B1: 'camInB1',
    CAM_EX_B1: 'camExB1',
    CAM_IN_B2: 'camInB2',
    CAM_EX_B2: 'camExB2',
    AC_PULLEY: 'acPulley',
    AC_CLUTCH: 'acClutch',
    TURBO_ROTOR: 'turboRotor',
    BALANCER_L: 'balL',
    BALANCER_R: 'balR',
    BLK_BLOCK: 'block',
    BLK_HEAD: 'head',
    BLK_HEAD_B2: 'headB2',
});

const REGISTRY_CYL_ROLE_MAP = Object.freeze({
    PISTON: 'piston',
    CONROD: 'conrod',
    VALVE_IN: 'valveIn',
    VALVE_EX: 'valveEx',
    RUNNER_IN: 'runnerIn',
    RUNNER_EX: 'runnerEx',
    CHAMBER_FX: 'chamberFx',
});

export const VALVETRAIN_PRESETS = Object.freeze({
    DOHC_PENTROOF: Object.freeze({ type: 'DOHC', intakeTiltDeg: 20, exhaustTiltDeg: 20,  mirrorVBank: true }),
    SOHC_CANTED:   Object.freeze({ type: 'SOHC', intakeTiltDeg: 15, exhaustTiltDeg: 15,  mirrorVBank: true }),
    SOHC_PARALLEL: Object.freeze({ type: 'SOHC', intakeTiltDeg: 12, exhaustTiltDeg: -12, mirrorVBank: true }),
    OHV_VERTICAL:  Object.freeze({ type: 'OHV',  intakeTiltDeg: 0,  exhaustTiltDeg: 0,   mirrorVBank: true }),
});

export const SINGLE_ROLE_DEFS = Object.freeze([
    { key: 'crank',       canonical: 'CRANK_SHAFT',  label: 'Crankshaft',           originPivot: true,  rx: /^(crank(_?shaft)?|crankshaft)$/i },
    { key: 'flywheel',    canonical: 'FLYWHEEL',     label: 'Flywheel',             originPivot: true,  rx: /^flywheel$/i },
    { key: 'pulleyCrank', canonical: 'PULLEY_CRANK', label: 'Crank Pulley/Damper',  originPivot: true,  rx: /^(pulley_?crank|crank_?pulley|harmonic_?damper)$/i },
    { key: 'camInB1',     canonical: 'CAM_IN_B1',    label: 'Bank 1 Intake / SOHC Cam', originPivot: false, rx: /^cam(_?in(take)?|_?sohc)?(_?b1)?$/i },
    { key: 'camExB1',     canonical: 'CAM_EX_B1',    label: 'Bank 1 Exhaust Cam',   originPivot: false, rx: /^cam_?ex(haust)?(_?b1)?$/i },
    { key: 'camInB2',     canonical: 'CAM_IN_B2',    label: 'Bank 2 Intake / SOHC Cam', originPivot: false, rx: /^cam(_?in(take)?|_?sohc)?_?b2$/i },
    { key: 'camExB2',     canonical: 'CAM_EX_B2',    label: 'Bank 2 Exhaust Cam',   originPivot: false, rx: /^cam_?ex(haust)?_?b2$/i },
    { key: 'acPulley',    canonical: 'AC_PULLEY',    label: 'A/C Pulley',           originPivot: false, rx: /^ac_?pulley$/i },
    { key: 'acClutch',    canonical: 'AC_CLUTCH',    label: 'A/C Clutch Plate',     originPivot: false, rx: /^ac_?clutch$/i },
    { key: 'turboRotor',  canonical: 'TURBO_ROTOR',  label: 'Turbo Rotor/Wheels',   originPivot: false, rx: /^turbo(_?(rotor|wheel|shaft|turbine|comp))?$/i },
    { key: 'balL',        canonical: 'BALANCER_L',   label: 'Balancer Shaft L',     originPivot: false, rx: /^bal(ancer)?(_?shaft)?_?(l|left|1)$/i },
    { key: 'balR',        canonical: 'BALANCER_R',   label: 'Balancer Shaft R',     originPivot: false, rx: /^bal(ancer)?(_?shaft)?_?(r|right|2)$/i },
    { key: 'block',       canonical: 'BLK_BLOCK',    label: 'Engine Block (Therm)', originPivot: true,  rx: /^(blk_?block|engine_?block|cylinder_?block)$/i },
    { key: 'head',        canonical: 'BLK_HEAD',     label: 'Cyl Head B1 (Therm)',  originPivot: true,  rx: /^(blk_?head(_?b1)?|cylinder_?head(_?b1)?)$/i },
    { key: 'headB2',      canonical: 'BLK_HEAD_B2',  label: 'Cyl Head B2 (Therm)',  originPivot: true,  rx: /^(blk_?head_?b2|cylinder_?head_?b2)$/i },
]);

export const CYL_ROLE_DEFS = Object.freeze([
    { key: 'piston',    prefix: 'PISTON',     label: 'Piston',          rx: /^piston_?0*(\d+)$/i },
    { key: 'conrod',    prefix: 'CONROD',     label: 'Conrod',          rx: /^(con_?rod|rod)_?0*(\d+)$/i },
    { key: 'valveIn',   prefix: 'VALVE_IN',   label: 'Intake Valve',    rx: /^valve_?in(take)?_?0*(\d+)$/i },
    { key: 'valveEx',   prefix: 'VALVE_EX',   label: 'Exhaust Valve',   rx: /^valve_?ex(haust)?_?0*(\d+)$/i },
    { key: 'runnerIn',  prefix: 'RUNNER_IN',  label: 'Intake Runner',   rx: /^runner_?in(take)?_?0*(\d+)$/i },
    { key: 'runnerEx',  prefix: 'RUNNER_EX',  label: 'Exhaust Runner',  rx: /^runner_?ex(haust)?_?0*(\d+)$/i },
    { key: 'chamberFx', prefix: 'CHAMBER_FX', label: 'Chamber Glow FX', rx: /^chamber(_?fx)?_?0*(\d+)$/i },
]);

export function buildRoleOptions(nCyl = 4) {
    const n = Math.max(1, Math.min(MAX_CYL, nCyl | 0));
    const singles = SINGLE_ROLE_DEFS.map((d) => ({
        value: d.canonical,
        label: `${d.canonical} — ${d.label}`,
    }));
    const cylinders = [];
    for (let k = 1; k <= n; k++) {
        const num = String(k).padStart(2, '0');
        for (let c = 0; c < CYL_ROLE_DEFS.length; c++) {
            const d = CYL_ROLE_DEFS[c];
            cylinders.push({
                value: `${d.prefix}_${num}`,
                label: `${d.prefix}_${num} — Cyl ${k} ${d.label}`,
            });
        }
    }
    return { singles, cylinders };
}

function clampDeg(v, fallback) {
    const n = Number(v);
    return Number.isFinite(n) ? Math.max(-45, Math.min(45, n)) : fallback;
}

export function createDefaultManifest(coordPreset = 'AUTOCAD_ZUP_MM_CRANK_Y', vtPresetKey = 'DOHC_PENTROOF') {
    const vt = VALVETRAIN_PRESETS[vtPresetKey] || VALVETRAIN_PRESETS.DOHC_PENTROOF;
    return {
        schema: RIG_MANIFEST_SCHEMA,
        coordPreset: COORD_PRESETS[coordPreset] ? coordPreset : 'AUTOCAD_ZUP_MM_CRANK_Y',
        restPoseMode: 'assembled_theta0',
        originOffsetM: [0, 0, 0],
        valvetrain: {
            type: vt.type,
            intakeTiltDeg: vt.intakeTiltDeg,
            exhaustTiltDeg: vt.exhaustTiltDeg,
            mirrorVBank: vt.mirrorVBank,
        },
        runnerWave: {
            mode: 'emissive',
            intakeScaleKpa: 25,
            exhaustScaleKpa: 140,
            flipIntake: false,
            flipExhaust: false,
            centerlines: {},
        },
        nodeMap: {},
    };
}

export function normalizeManifest(raw) {
    const def = createDefaultManifest();
    if (!raw || typeof raw !== 'object') return def;

    const coordPreset = (typeof raw.coordPreset === 'string' && COORD_PRESETS[raw.coordPreset])
        ? raw.coordPreset
        : def.coordPreset;
    const restPoseMode = (raw.restPoseMode === 'local_origin' || raw.restPoseMode === 'assembled_theta0')
        ? raw.restPoseMode
        : def.restPoseMode;

    const originOffsetM = [0, 0, 0];
    if (Array.isArray(raw.originOffsetM) && raw.originOffsetM.length >= 3) {
        for (let i = 0; i < 3; i++) {
            const v = Number(raw.originOffsetM[i]);
            originOffsetM[i] = Number.isFinite(v) ? v : 0;
        }
    }

    const vtRaw = (raw.valvetrain && typeof raw.valvetrain === 'object') ? raw.valvetrain : {};
    const vtType = (vtRaw.type === 'DOHC' || vtRaw.type === 'SOHC' || vtRaw.type === 'OHV')
        ? vtRaw.type
        : def.valvetrain.type;
    const defTilt = (vtType === 'OHV') ? 0 : (vtType === 'SOHC' ? 15 : 20);
    const valvetrain = {
        type: vtType,
        intakeTiltDeg: clampDeg(vtRaw.intakeTiltDeg, defTilt),
        exhaustTiltDeg: clampDeg(vtRaw.exhaustTiltDeg, defTilt),
        mirrorVBank: (vtRaw.mirrorVBank !== undefined) ? !!vtRaw.mirrorVBank : true,
    };

    const rwRaw = (raw.runnerWave && typeof raw.runnerWave === 'object') ? raw.runnerWave : {};
    const rwMode = (rwRaw.mode === 'emissive' || rwRaw.mode === 'xray' || rwRaw.mode === 'off')
        ? rwRaw.mode : 'emissive';
    const rwInKpa = Number(rwRaw.intakeScaleKpa);
    const rwExKpa = Number(rwRaw.exhaustScaleKpa);
    const centerlines = {};
    if (rwRaw.centerlines && typeof rwRaw.centerlines === 'object') {
        for (const [k, pts] of Object.entries(rwRaw.centerlines)) {
            if (Array.isArray(pts) && pts.length >= 2) {
                centerlines[k] = pts.map((pt) => [Number(pt[0]) || 0, Number(pt[1]) || 0, Number(pt[2]) || 0]);
            }
        }
    }
    const runnerWave = {
        mode: rwMode,
        intakeScaleKpa: (Number.isFinite(rwInKpa) && rwInKpa > 0.5) ? rwInKpa : 25,
        exhaustScaleKpa: (Number.isFinite(rwExKpa) && rwExKpa > 1.0) ? rwExKpa : 140,
        flipIntake: !!rwRaw.flipIntake,
        flipExhaust: !!rwRaw.flipExhaust,
        centerlines,
    };

    const nodeMap = {};
    if (raw.nodeMap && typeof raw.nodeMap === 'object' && !Array.isArray(raw.nodeMap)) {
        for (const [k, v] of Object.entries(raw.nodeMap)) {
            if (typeof k === 'string' && k.length > 0 && typeof v === 'string' && v.length > 0) {
                nodeMap[k] = v;
            }
        }
    }

    return {
        schema: RIG_MANIFEST_SCHEMA,
        coordPreset,
        restPoseMode,
        originOffsetM,
        valvetrain,
        runnerWave,
        nodeMap,
    };
}

export function serializeManifest(manifest) {
    return JSON.stringify(normalizeManifest(manifest), null, 2) + '\n';
}

function collectMaterials(obj, outList) {
    obj.traverse((n) => {
        if (n.isMesh && n.material) {
            if (Array.isArray(n.material)) {
                for (let i = 0; i < n.material.length; i++) outList.push(n.material[i]);
            } else {
                outList.push(n.material);
            }
        }
    });
}

function countTriangles(obj) {
    let tris = 0;
    obj.traverse((n) => {
        if (n.isMesh && n.geometry) {
            const idx = n.geometry.index;
            const pos = n.geometry.getAttribute('position');
            tris += idx ? (idx.count / 3) : (pos ? pos.count / 3 : 0);
        }
    });
    return Math.round(tris);
}

function setObjectMatrix(obj, mat4) {
    mat4.decompose(obj.position, obj.quaternion, obj.scale);
    obj.updateMatrix();
}

// Compute node bounding-box center transformed into Engine Frame (bind-time only)
function computeEngineBBoxCenter(THREE, node, mCad2Eng, mNodeWorld, outVec) {
    const box = new THREE.Box3();
    const v = new THREE.Vector3();
    const mEng = new THREE.Matrix4().multiplyMatrices(mCad2Eng, mNodeWorld);
    let hasVerts = false;

    node.traverse((n) => {
        if (n.isMesh && n.geometry) {
            const pos = n.geometry.getAttribute('position');
            if (!pos) return;
            for (let i = 0; i < pos.count; i++) {
                v.fromBufferAttribute(pos, i).applyMatrix4(mEng);
                box.expandByPoint(v);
                hasVerts = true;
            }
        }
    });

    if (hasVerts) {
        box.getCenter(outVec);
    } else {
        outVec.setFromMatrixPosition(mEng);
    }
    return outVec;
}


// Project runner vertices onto normalized axial coordinate s in [0, 1]
// s = 0.0 at plenum/collector end, s = 1.0 strictly at cylinder head valve port end
function computeRunnerAxialS(THREE, mesh, mCad2Eng, mNodeWorld, mBankInv, portCenterBank, flip, cadCenterline, coordAdapter) {
    const pos = mesh.geometry && mesh.geometry.getAttribute('position');
    if (!pos || pos.count === 0) return null;

    // Matrix from mesh local -> Bank-Local Frame
    const mToBank = new THREE.Matrix4()
        .multiplyMatrices(mCad2Eng, mNodeWorld)
        .premultiply(mBankInv);

    const n = pos.count;
    const sArr = new Float32Array(n);
    const v = new THREE.Vector3();

    // Mode A: Curved pipe polyline centerline from rig_manifest.json
    if (Array.isArray(cadCenterline) && cadCenterline.length >= 2) {
        const pts = [];
        const tmpEng = new Float64Array(3);
        const cumLen = [0.0];
        for (let i = 0; i < cadCenterline.length; i++) {
            const p = cadCenterline[i];
            coordAdapter.cadPointToEngine(p[0], p[1], p[2], tmpEng);
            const vb = new THREE.Vector3(tmpEng[0], tmpEng[1], tmpEng[2]).applyMatrix4(mBankInv);
            pts.push(vb);
            if (i > 0) cumLen.push(cumLen[i - 1] + vb.distanceTo(pts[i - 1]));
        }
        const totalLen = Math.max(1e-9, cumLen[cumLen.length - 1]);
        const seg = new THREE.Vector3();
        const toV = new THREE.Vector3();
        for (let i = 0; i < n; i++) {
            v.fromBufferAttribute(pos, i).applyMatrix4(mToBank);
            let bestD2 = Infinity;
            let bestS = 0.0;
            for (let j = 0; j < pts.length - 1; j++) {
                seg.subVectors(pts[j + 1], pts[j]);
                const len2 = seg.lengthSq();
                const t = len2 > 1e-12
                    ? Math.max(0.0, Math.min(1.0, toV.subVectors(v, pts[j]).dot(seg) / len2))
                    : 0.0;
                const px = pts[j].x + seg.x * t - v.x;
                const py = pts[j].y + seg.y * t - v.y;
                const pz = pts[j].z + seg.z * t - v.z;
                const d2 = px * px + py * py + pz * pz;
                if (d2 < bestD2) {
                    bestD2 = d2;
                    bestS = (cumLen[j] + t * Math.sqrt(len2)) / totalLen;
                }
            }
            sArr[i] = flip ? (1.0 - bestS) : bestS;
        }
        mesh.geometry.setAttribute('aAxialS', new THREE.BufferAttribute(sArr, 1));
        return { minS: 0.0, maxS: 1.0, mode: 'centerline', portEndS: flip ? 0.0 : 1.0 };
    }

    // Mode B: Automatic principal bbox axis in Bank-Local Frame, oriented toward valve port
    const bx = new THREE.Box3();
    const bankVerts = new Float32Array(n * 3);
    for (let i = 0; i < n; i++) {
        v.fromBufferAttribute(pos, i).applyMatrix4(mToBank);
        bx.expandByPoint(v);
        bankVerts[i * 3 + 0] = v.x;
        bankVerts[i * 3 + 1] = v.y;
        bankVerts[i * 3 + 2] = v.z;
    }
    const sz = new THREE.Vector3();
    bx.getSize(sz);
    const axisIdx = (sz.x >= sz.y && sz.x >= sz.z) ? 0 : ((sz.y >= sz.z) ? 1 : 2);
    const minA = axisIdx === 0 ? bx.min.x : (axisIdx === 1 ? bx.min.y : bx.min.z);
    const maxA = axisIdx === 0 ? bx.max.x : (axisIdx === 1 ? bx.max.y : bx.max.z);
    const span = Math.max(1e-9, maxA - minA);

    const endLo = new THREE.Vector3();
    const endHi = new THREE.Vector3();
    bx.getCenter(endLo);
    bx.getCenter(endHi);
    if (axisIdx === 0) { endLo.x = minA; endHi.x = maxA; }
    else if (axisIdx === 1) { endLo.y = minA; endHi.y = maxA; }
    else { endLo.z = minA; endHi.z = maxA; }

    // Orient s=1.0 strictly at the end closest to cylinder head valve port
    let invertDir = endLo.distanceToSquared(portCenterBank) < endHi.distanceToSquared(portCenterBank);
    if (flip) invertDir = !invertDir;

    for (let i = 0; i < n; i++) {
        const val = bankVerts[i * 3 + axisIdx];
        const s0 = Math.max(0.0, Math.min(1.0, (val - minA) / span));
        sArr[i] = invertDir ? (1.0 - s0) : s0;
    }
    mesh.geometry.setAttribute('aAxialS', new THREE.BufferAttribute(sArr, 1));
    return {
        minS: 0.0,
        maxS: 1.0,
        axisIdx,
        portEnd: invertDir ? endLo : endHi,
        outerEnd: invertDir ? endHi : endLo,
        mode: 'auto_axis',
    };
}

function patchRunnerWaveMaterial(THREE, baseMat, waveTex, rowIndex, isIntake) {
    const mat = baseMat.clone();
    const uniforms = {
        uWaveTex:        { value: waveTex },
        uWaveRowV:       { value: (rowIndex + 0.5) / WAVE_TEX_H },
        uWaveCellScale:  { value: 0.0 },
        uWaveCellOffset: { value: 0.5 / WAVE_TEX_W },
        uWaveGain:       { value: 1.25 },
    };
    mat.userData.waveUniforms = uniforms;
    mat.userData.baseOpacity = mat.opacity;
    mat.userData.baseTransparent = mat.transparent;
    mat.userData.isIntake = isIntake;
    mat.customProgramCacheKey = () => 'hmtech_1d_runner_wave_v1';
    mat.onBeforeCompile = (shader) => {
        shader.uniforms.uWaveTex        = uniforms.uWaveTex;
        shader.uniforms.uWaveRowV       = uniforms.uWaveRowV;
        shader.uniforms.uWaveCellScale  = uniforms.uWaveCellScale;
        shader.uniforms.uWaveCellOffset = uniforms.uWaveCellOffset;
        shader.uniforms.uWaveGain       = uniforms.uWaveGain;

        shader.vertexShader = shader.vertexShader
            .replace('#include <common>', [
                '#include <common>',
                'attribute float aAxialS;',
                'varying float vAxialS;',
            ].join('\n'))
            .replace('#include <begin_vertex>', [
                '#include <begin_vertex>',
                'vAxialS = aAxialS;',
            ].join('\n'));

        shader.fragmentShader = shader.fragmentShader
            .replace('#include <common>', [
                '#include <common>',
                'uniform sampler2D uWaveTex;',
                'uniform float uWaveRowV;',
                'uniform float uWaveCellScale;',
                'uniform float uWaveCellOffset;',
                'uniform float uWaveGain;',
                'varying float vAxialS;',
            ].join('\n'))
            .replace('#include <emissivemap_fragment>', [
                '#include <emissivemap_fragment>',
                'if (uWaveGain > 0.001) {',
                '  float uWaveCoord = clamp(vAxialS, 0.0, 1.0) * uWaveCellScale + uWaveCellOffset;',
                '  vec4 waveSample = texture2D(uWaveTex, vec2(uWaveCoord, uWaveRowV));',
                '  totalEmissiveRadiance += waveSample.rgb * (waveSample.a * uWaveGain);',
                '}',
            ].join('\n'));
    };
    mat.needsUpdate = true;
    return { mat, uniforms };
}

export class GlbRigAdapter {
    constructor(THREE, options = {}) {
        this.THREE = THREE;
        this.registry = null;
        this.so3Check = null;

        const rawReg = options.registry ||
            (options.manifest && options.manifest.schemaVersion === GEOMETRY_REGISTRY_SCHEMA_VERSION
                ? options.manifest
                : null);

        if (rawReg) {
            const res = validateGeometryRegistry(rawReg);
            if (!res.ok) {
                throw new Error(`Invalid Geometry Registry: ${res.errors.join('; ')}`);
            }
            this.registry = res.normalized;
            const cm = this.registry.coordinateMapping;
            const am = this.registry.assetMetadata;
            this.so3Check = validateBasisMatrixSO3(cm.basisMatrix3x3, 1e-6);
            if (!this.so3Check.ok) {
                throw new Error(`Invalid SO(3) basisMatrix3x3: ${this.so3Check.errors.join('; ')}`);
            }

            if (options.coord instanceof CoordAdapter) {
                this.coord = options.coord;
            } else if (options.coord) {
                this.coord = new CoordAdapter(options.coord);
            } else {
                this.coord = new CoordAdapter({
                    name: cm.sourceFrame,
                    unitScale: am.unitScaleToMeters,
                    rotMat3: cm.basisMatrix3x3,
                    originOffsetM: cm.originOffsetM,
                });
            }
            this.restPoseMode = options.restPoseMode || cm.restPoseMode || 'assembled_theta0';
            this.valvetrain = { ...this.registry.valvetrainRig };
            const rw = this.registry.shaderHooks.runnerWave1D;
            this.runnerWave = {
                mode: rw.mode,
                intakeScaleKpa: rw.intakeScaleKpa,
                exhaustScaleKpa: rw.exhaustScaleKpa,
                flipIntake: rw.flipIntake,
                flipExhaust: rw.flipExhaust,
                centerlines: rw.centerlinesCad,
            };
            this.manifest = createDefaultManifest(
                COORD_PRESETS[cm.sourceFrame] ? cm.sourceFrame : 'AUTOCAD_ZUP_MM_CRANK_Y',
                'DOHC_PENTROOF'
            );
            this.manifest.restPoseMode = this.restPoseMode;
            this.manifest.originOffsetM = cm.originOffsetM.slice();
            this.manifest.valvetrain = { ...this.valvetrain };
            this.manifest.runnerWave = { ...this.runnerWave };
        } else {
            this.manifest = options.manifest ? normalizeManifest(options.manifest) : createDefaultManifest();

            if (options.coord instanceof CoordAdapter) {
                this.coord = options.coord;
            } else if (options.coord) {
                this.coord = new CoordAdapter(options.coord);
            } else {
                const presetKey = this.manifest.coordPreset || 'AUTOCAD_ZUP_MM_CRANK_Y';
                const base = COORD_PRESETS[presetKey] || COORD_PRESETS.AUTOCAD_ZUP_MM_CRANK_Y;
                this.coord = new CoordAdapter({
                    name: base.name,
                    unitScale: base.unitScale,
                    rotMat3: base.rotMat3,
                    originOffsetM: this.manifest.originOffsetM || [0, 0, 0],
                });
            }
            this.so3Check = validateBasisMatrixSO3(Array.from(this.coord.R), 1e-6);
            this.restPoseMode = options.restPoseMode || this.manifest.restPoseMode || 'assembled_theta0';
            this.valvetrain = this.manifest.valvetrain;
            this.runnerWave = this.manifest.runnerWave;
        }
        this.waveMode = (this.runnerWave && this.runnerWave.mode) || 'emissive';
        this.waveTexData = new Uint8Array(WAVE_TEX_W * WAVE_TEX_H * 4);
        this.waveTex = new THREE.DataTexture(this.waveTexData, WAVE_TEX_W, WAVE_TEX_H, THREE.RGBAFormat);
        this.waveTex.magFilter = THREE.LinearFilter;
        this.waveTex.minFilter = THREE.LinearFilter;
        this.waveTex.wrapS = THREE.ClampToEdgeWrapping;
        this.waveTex.wrapT = THREE.ClampToEdgeWrapping;
        this.waveTex.generateMipmaps = false;
        this.waveTex.needsUpdate = true;
        this.waveBindings = [];
        this.waveAxialInfo = { intake: new Array(MAX_CYL).fill(null), exhaust: new Array(MAX_CYL).fill(null) };
        this._ownedDisposables = [this.waveTex];

        this.engineRoot = new THREE.Group();
        this.engineRoot.name = 'GLB_ENGINE_RIG_ROOT';

        this.staticGroup = new THREE.Group();
        this.staticGroup.name = 'GLB_STATIC_CHASSIS';
        this.engineRoot.add(this.staticGroup);

        this.pivots = {
            crank: null,
            flywheel: null,
            pulleyCrank: null,
            camInB1: null,
            camExB1: null,
            camInB2: null,
            camExB2: null,
            acPulley: null,
            acClutch: null,
            turboRotor: null,
            balL: null,
            balR: null,
            banks: [],
            piston: new Array(MAX_CYL).fill(null),
            conrod: new Array(MAX_CYL).fill(null),
            valveIn: new Array(MAX_CYL).fill(null),
            valveEx: new Array(MAX_CYL).fill(null),
        };
        this._acClutchBaseZ = 0.0;

        // Precomputed bank-local unit opening vectors for tilted DOHC/SOHC valves (zero-alloc hot path)
        this._vInDirX = new Float64Array(MAX_CYL);
        this._vInDirY = new Float64Array(MAX_CYL);
        this._vExDirX = new Float64Array(MAX_CYL);
        this._vExDirY = new Float64Array(MAX_CYL);

        this.thermalHookBindings = [];
        this._tmpRgb = [0.0, 0.0, 0.0];
        this.matChannels = {
            block: [],
            head: [],
            runnerIn: Array.from({ length: MAX_CYL }, () => []),
            runnerEx: Array.from({ length: MAX_CYL }, () => []),
            chamberFx: Array.from({ length: MAX_CYL }, () => []),
        };

        this.nodeRegistry = [];
        this._nodesByRawName = new Map();
        this._highlightedRawName = null;
        this._highlightSaved = new Map();

        this.boundSummary = {
            singles: {},
            cylinders: {},
            conflicts: [],
            missingComponents: [],
            unmatchedStaticCount: 0,
            nCyl: 0,
            coordPreset: this.coord.name,
            coordDet: this.so3Check ? this.so3Check.det : this.coord.determinant(),
            bindingMode: this.registry ? 'registry' : 'legacy_regex',
            restPoseMode: this.restPoseMode,
            valvetrain: { ...this.valvetrain },
            jointsCount: this.registry ? this.registry.joints.length : 0,
        };

        this._mCad2Eng = new THREE.Matrix4();
        this._mTmp = new THREE.Matrix4();
        this._mInv = new THREE.Matrix4();
        this._mLocal = new THREE.Matrix4();
        this._m16 = new Float64Array(16);
    }

    bindScene(glbSceneRoot, mapper) {
        const THREE = this.THREE;
        const nCyl = mapper.nCyl;
        this.boundSummary.nCyl = nCyl;
        this.boundSummary.conflicts = [];
        this.boundSummary.missingComponents = [];
        this.boundSummary.valvetrain = { ...this.valvetrain };
        this.boundSummary.coordPreset = this.coord.name;
        this.boundSummary.coordDet = this.coord.determinant();
        this.boundSummary.bindingMode = this.registry ? 'registry' : 'legacy_regex';
        this.boundSummary.jointsCount = this.registry ? this.registry.joints.length : 0;
        this.nodeRegistry = [];
        this._nodesByRawName.clear();
        this.highlightNode(null);

        if (this.registry) {
            buildAssetToEngineMatrix4(this.registry, this._m16);
        } else {
            this.coord.toMatrix4Elements(this._m16);
        }
        this._mCad2Eng.fromArray(this._m16);
        glbSceneRoot.updateMatrixWorld(true);

        // Precompute tilted valve stem opening vectors in Bank-Local Frame
        const radIn = (this.valvetrain.intakeTiltDeg || 0) * (Math.PI / 180.0);
        const radEx = (this.valvetrain.exhaustTiltDeg || 0) * (Math.PI / 180.0);
        const sinIn = Math.sin(radIn), cosIn = Math.cos(radIn);
        const sinEx = Math.sin(radEx), cosEx = Math.cos(radEx);
        const mirrorV = !!this.valvetrain.mirrorVBank;

        this.pivots.banks.length = 0;
        for (let k = 0; k < nCyl; k++) {
            const bankAngle = mapper.bankAngle[k];
            const bankGrp = new THREE.Group();
            bankGrp.name = `RIG_BANK_${k + 1}`;
            bankGrp.position.set(0, 0, mapper.zPos[k]);
            bankGrp.rotation.z = -bankAngle;
            this.engineRoot.add(bankGrp);
            this.pivots.banks.push(bankGrp);

            // For V-engines with mirrorVBank=true: negative bank flips intake/exhaust X side to keep intake in V-valley
            const mSign = (mirrorV && bankAngle < -1e-6) ? -1.0 : 1.0;
            this._vInDirX[k] =  mSign * sinIn;
            this._vInDirY[k] = -cosIn;
            this._vExDirX[k] = -mSign * sinEx;
            this._vExDirY[k] = -cosEx;
        }

        const nodeMapOverride = (this.manifest && this.manifest.nodeMap) || {};
        const singlesFound = new Map();
        const singleMetaByKey = new Map();
        const cylFound = {
            piston: new Map(),
            conrod: new Map(),
            valveIn: new Map(),
            valveEx: new Map(),
            runnerIn: new Map(),
            runnerEx: new Map(),
            chamberFx: new Map(),
        };
        const nodesByCompId = new Map();

        const allNodes = [];
        const nodesByExactName = new Map();
        glbSceneRoot.traverse((obj) => {
            if (obj !== glbSceneRoot && obj.name) {
                allNodes.push(obj);
                if (!nodesByExactName.has(obj.name)) nodesByExactName.set(obj.name, obj);
                if (!this._nodesByRawName.has(obj.name)) this._nodesByRawName.set(obj.name, obj);
            }
        });

        if (this.registry) {
            const boundNodeSet = new Set();
            for (let i = 0; i < this.registry.components.length; i++) {
                const comp = this.registry.components[i];
                const obj = nodesByExactName.get(comp.glbNodeName) || null;
                if (!obj) {
                    this.boundSummary.missingComponents.push(`${comp.componentId}:${comp.glbNodeName}`);
                    continue;
                }
                nodesByCompId.set(comp.componentId, obj);
                boundNodeSet.add(obj);

                const entry = {
                    rawName: comp.glbNodeName,
                    override: '',
                    canonicalTarget: comp.componentId,
                    roleKey: comp.role,
                    cylIndex: Number.isInteger(comp.cylIndex) ? comp.cylIndex : -1,
                    status: 'registry',
                    isMesh: !!obj.isMesh,
                    triCount: countTriangles(obj),
                };
                this.nodeRegistry.push(entry);

                const sKey = REGISTRY_SINGLE_ROLE_MAP[comp.role];
                if (sKey) {
                    if (!singlesFound.has(sKey)) {
                        singlesFound.set(sKey, obj);
                        singleMetaByKey.set(sKey, comp);
                    } else {
                        entry.status = 'conflict';
                        this.boundSummary.conflicts.push(`${comp.glbNodeName} -> ${comp.role}`);
                    }
                    continue;
                }

                const cKey = REGISTRY_CYL_ROLE_MAP[comp.role];
                if (cKey && Number.isInteger(comp.cylIndex) && comp.cylIndex >= 0 && comp.cylIndex < nCyl) {
                    if (!cylFound[cKey].has(comp.cylIndex)) {
                        cylFound[cKey].set(comp.cylIndex, obj);
                    } else {
                        entry.status = 'conflict';
                        this.boundSummary.conflicts.push(`${comp.glbNodeName} -> ${comp.role}[${comp.cylIndex}]`);
                    }
                } else {
                    entry.status = 'static';
                }
            }

            for (let i = 0; i < allNodes.length; i++) {
                const obj = allNodes[i];
                if (boundNodeSet.has(obj)) continue;
                this.nodeRegistry.push({
                    rawName: obj.name,
                    override: '',
                    canonicalTarget: '',
                    roleKey: '',
                    cylIndex: -1,
                    status: 'static',
                    isMesh: !!obj.isMesh,
                    triCount: countTriangles(obj),
                });
            }
        } else {
            for (let i = 0; i < allNodes.length; i++) {
                const obj = allNodes[i];
                const rawName = obj.name;

                const override = Object.prototype.hasOwnProperty.call(nodeMapOverride, rawName)
                    ? nodeMapOverride[rawName]
                    : '';

                const entry = {
                    rawName,
                    override,
                    canonicalTarget: '',
                    roleKey: '',
                    cylIndex: -1,
                    status: 'static',
                    isMesh: !!obj.isMesh,
                    triCount: countTriangles(obj),
                };
                this.nodeRegistry.push(entry);

                if (override === STATIC_OVERRIDE) {
                    entry.status = 'static';
                    continue;
                }

                const mappedName = override || rawName;
                let matched = false;

                for (let s = 0; s < SINGLE_ROLE_DEFS.length; s++) {
                    const def = SINGLE_ROLE_DEFS[s];
                    if (def.rx.test(mappedName)) {
                        entry.roleKey = def.key;
                        entry.canonicalTarget = def.canonical;
                        if (!singlesFound.has(def.key)) {
                            singlesFound.set(def.key, obj);
                            entry.status = override ? 'manual' : 'auto';
                        } else {
                            entry.status = 'conflict';
                            this.boundSummary.conflicts.push(`${rawName} -> ${def.canonical}`);
                        }
                        matched = true;
                        break;
                    }
                }
                if (matched) continue;

                for (let c = 0; c < CYL_ROLE_DEFS.length; c++) {
                    const def = CYL_ROLE_DEFS[c];
                    const m = def.rx.exec(mappedName);
                    if (m) {
                        const idx = (parseInt(m[m.length - 1], 10) | 0) - 1;
                        if (idx >= 0 && idx < nCyl) {
                            const canon = `${def.prefix}_${String(idx + 1).padStart(2, '0')}`;
                            entry.roleKey = def.key;
                            entry.cylIndex = idx;
                            entry.canonicalTarget = canon;
                            if (!cylFound[def.key].has(idx)) {
                                cylFound[def.key].set(idx, obj);
                                entry.status = override ? 'manual' : 'auto';
                            } else {
                                entry.status = 'conflict';
                                this.boundSummary.conflicts.push(`${rawName} -> ${canon}`);
                            }
                        }
                        break;
                    }
                }
            }
        }

        const savedCadWorld = new Map();
        const snapshotNode = (obj) => {
            if (obj && !savedCadWorld.has(obj)) {
                savedCadWorld.set(obj, obj.matrixWorld.clone());
            }
        };
        for (const obj of singlesFound.values()) snapshotNode(obj);
        for (const map of Object.values(cylFound)) {
            for (const obj of map.values()) snapshotNode(obj);
        }

        const attachToPivot = (cadNode, pivotGroup) => {
            this.engineRoot.updateMatrixWorld(true);
            const mCadW = savedCadWorld.get(cadNode);
            this._mTmp.multiplyMatrices(this._mCad2Eng, mCadW);
            if (this.restPoseMode === 'assembled_theta0' || this.restPoseMode === 'cad_zero') {
                this._mInv.copy(pivotGroup.matrixWorld).invert();
                this._mLocal.multiplyMatrices(this._mInv, this._mTmp);
            } else {
                this._mLocal.copy(this._mTmp);
            }
            if (cadNode.parent) cadNode.parent.remove(cadNode);
            setObjectMatrix(cadNode, this._mLocal);
            pivotGroup.add(cadNode);
        };

        // 1. Bind global rotating assemblies (crank/flywheel at origin; cams/pulleys/turbo at registry pivot or shaft centerline)
        const rotKeys = ['crank', 'flywheel', 'pulleyCrank', 'camInB1', 'camExB1', 'camInB2', 'camExB2', 'acPulley', 'acClutch', 'turboRotor', 'balL', 'balR'];
        const centerTmp = new THREE.Vector3();
        for (let i = 0; i < rotKeys.length; i++) {
            const key = rotKeys[i];
            const node = singlesFound.get(key);
            if (!node) continue;
            const piv = new THREE.Group();
            piv.name = `RIG_PIVOT_${key.toUpperCase()}`;

            const compMeta = singleMetaByKey.get(key);
            if (compMeta) {
                if (compMeta.pivotMode === 'explicit_local' && compMeta.explicitPivotEngineM) {
                    piv.position.set(
                        compMeta.explicitPivotEngineM[0],
                        compMeta.explicitPivotEngineM[1],
                        compMeta.explicitPivotEngineM[2]
                    );
                } else if (compMeta.pivotMode === 'bbox_center') {
                    computeEngineBBoxCenter(THREE, node, this._mCad2Eng, savedCadWorld.get(node), centerTmp);
                    piv.position.copy(centerTmp);
                }
            } else {
                const def = SINGLE_ROLE_DEFS.find((d) => d.key === key);
                if (def && !def.originPivot && this.restPoseMode === 'assembled_theta0') {
                    computeEngineBBoxCenter(THREE, node, this._mCad2Eng, savedCadWorld.get(node), centerTmp);
                    piv.position.copy(centerTmp);
                }
            }
            this.engineRoot.add(piv);
            attachToPivot(node, piv);
            this.pivots[key] = piv;
            if (key === 'acClutch') this._acClutchBaseZ = piv.position.z;
            this.boundSummary.singles[key] = node.name;
        }

        // 2. Bind block / head thermal material channels (plus declarative thermalHooks if provided)
        for (const key of ['block', 'head', 'headB2']) {
            const node = singlesFound.get(key);
            if (node) {
                const dst = (key === 'block') ? this.matChannels.block : this.matChannels.head;
                collectMaterials(node, dst);
                this.boundSummary.singles[key] = node.name;
            }
        }
        this.thermalHookBindings.length = 0;
        const boundHookMats = new Set();
        if (this.registry && this.registry.shaderHooks) {
            const thHooks = this.registry.shaderHooks.thermalHooks || [];
            for (let i = 0; i < thHooks.length; i++) {
                const hook = thHooks[i];
                const node = nodesByCompId.get(hook.componentId);
                if (!node) continue;
                const mats = [];
                collectMaterials(node, mats);
                if (mats.length === 0) continue;
                const ch = hook.sourceTempChannel || 't_head_K';
                const dst = (ch === 't_block_K') ? this.matChannels.block : this.matChannels.head;
                for (let m = 0; m < mats.length; m++) {
                    if (!dst.includes(mats[m])) dst.push(mats[m]);
                    boundHookMats.add(mats[m]);
                }
                const rgb = Array.isArray(hook.emissiveRgb) && hook.emissiveRgb.length >= 3
                    ? hook.emissiveRgb : [0.85, 0.18, 0.03];
                const coldK = Number.isFinite(hook.coldK) ? hook.coldK : 375.0;
                const hotK = Number.isFinite(hook.hotK) && hook.hotK > coldK ? hook.hotK : (coldK + 45.0);
                this.thermalHookBindings.push({
                    mats,
                    sourceTempChannel: ch,
                    coldK,
                    invSpanK: 1.0 / (hotK - coldK),
                    r: Number(rgb[0]) || 0.85,
                    g: Number(rgb[1]) || 0.18,
                    b: Number(rgb[2]) || 0.03,
                    maxIntensity: Number.isFinite(hook.maxIntensity) ? hook.maxIntensity : 0.9,
                    isExhaustBlackbody: (ch === 'exh_temp_K' || ch === 'exhTempK'),
                });
            }
        }
        // Fallback default head thermal ramp when head mesh has no explicit thermalHook
        if (this.matChannels.head.length > 0) {
            const fallbackHeadMats = this.matChannels.head.filter((m) => !boundHookMats.has(m));
            if (fallbackHeadMats.length > 0) {
                this.thermalHookBindings.push({
                    mats: fallbackHeadMats,
                    sourceTempChannel: 't_head_K',
                    coldK: 375.0,
                    invSpanK: 1.0 / 45.0,
                    r: 0.85, g: 0.15, b: 0.02,
                    maxIntensity: 0.9,
                    isExhaustBlackbody: false,
                });
            }
        }

        // 3. Bind per-cylinder articulated parts
        this.boundSummary.cylinders = {
            piston: 0, conrod: 0, valveIn: 0, valveEx: 0,
            runnerIn: 0, runnerEx: 0, chamberFx: 0,
        };

        for (let k = 0; k < nCyl; k++) {
            const bankGrp = this.pivots.banks[k];
            const yRest = mapper.restPistonY[k];
            const phiRest = mapper.restRodAngleZ[k];

            const pNode = cylFound.piston.get(k);
            if (pNode) {
                const piv = new THREE.Group();
                piv.name = `RIG_PISTON_${k + 1}`;
                piv.position.set(mapper.ePinM, yRest, 0);
                bankGrp.add(piv);
                attachToPivot(pNode, piv);
                this.pivots.piston[k] = piv;
                this.boundSummary.cylinders.piston++;
            }

            const rNode = cylFound.conrod.get(k);
            if (rNode) {
                const piv = new THREE.Group();
                piv.name = `RIG_CONROD_${k + 1}`;
                piv.position.set(mapper.ePinM, yRest, 0);
                piv.rotation.z = phiRest;
                bankGrp.add(piv);
                attachToPivot(rNode, piv);
                this.pivots.conrod[k] = piv;
                this.boundSummary.cylinders.conrod++;
            }

            const viNode = cylFound.valveIn.get(k);
            if (viNode) {
                const piv = new THREE.Group();
                piv.name = `RIG_VALVE_IN_${k + 1}`;
                bankGrp.add(piv);
                attachToPivot(viNode, piv);
                this.pivots.valveIn[k] = piv;
                this.boundSummary.cylinders.valveIn++;
            }

            const veNode = cylFound.valveEx.get(k);
            if (veNode) {
                const piv = new THREE.Group();
                piv.name = `RIG_VALVE_EX_${k + 1}`;
                bankGrp.add(piv);
                attachToPivot(veNode, piv);
                this.pivots.valveEx[k] = piv;
                this.boundSummary.cylinders.valveEx++;
            }

            const yDeck = mapper.crankRM + mapper.conrodLM + 0.028;
            const portCenterBank = new THREE.Vector3(0, yDeck, 0);
            this.engineRoot.updateMatrixWorld(true);
            const mBankInv = bankGrp.matrixWorld.clone().invert();
            const rwCfg = this.runnerWave || {};

            const bindRunnerNode = (node, rowIdx, isIntake, flipFlag, infoBucket) => {
                const clPts = rwCfg.centerlines && rwCfg.centerlines[node.name];
                node.traverse((sub) => {
                    if (!sub.isMesh || !sub.geometry) return;
                    const info = computeRunnerAxialS(
                        THREE, sub, this._mCad2Eng, sub.matrixWorld, mBankInv,
                        portCenterBank, flipFlag, clPts, this.coord
                    );
                    if (info && !infoBucket[k]) infoBucket[k] = info;
                    if (sub.material && !Array.isArray(sub.material)) {
                        const patched = patchRunnerWaveMaterial(THREE, sub.material, this.waveTex, rowIdx, isIntake);
                        sub.material = patched.mat;
                        this._ownedDisposables.push(patched.mat);
                        this.waveBindings.push(patched);
                    }
                });
                collectMaterials(node, isIntake ? this.matChannels.runnerIn[k] : this.matChannels.runnerEx[k]);
            };

            const riNode = cylFound.runnerIn.get(k);
            if (riNode) {
                bindRunnerNode(riNode, k, true, !!rwCfg.flipIntake, this.waveAxialInfo.intake);
                this.boundSummary.cylinders.runnerIn++;
            }
            const reNode = cylFound.runnerEx.get(k);
            if (reNode) {
                bindRunnerNode(reNode, MAX_CYL + k, false, !!rwCfg.flipExhaust, this.waveAxialInfo.exhaust);
                this.boundSummary.cylinders.runnerEx++;
            }
            const chNode = cylFound.chamberFx.get(k);
            if (chNode) {
                collectMaterials(chNode, this.matChannels.chamberFx[k]);
                this.boundSummary.cylinders.chamberFx++;
            }
        }

        setObjectMatrix(glbSceneRoot, this._mCad2Eng);
        this.staticGroup.add(glbSceneRoot);

        let remMeshes = 0;
        glbSceneRoot.traverse((n) => { if (n.isMesh) remMeshes++; });
        this.boundSummary.unmatchedStaticCount = remMeshes;

        this.engineRoot.updateMatrixWorld(true);
        return this.boundSummary;
    }

    highlightNode(rawName) {
        for (const [mat, saved] of this._highlightSaved.entries()) {
            if (mat && mat.emissive) {
                mat.emissive.setHex(saved.hex);
                mat.emissiveIntensity = saved.intensity;
            }
        }
        this._highlightSaved.clear();

        if (!rawName || rawName === this._highlightedRawName) {
            this._highlightedRawName = null;
            return null;
        }
        const obj = this._nodesByRawName.get(rawName);
        if (!obj) {
            this._highlightedRawName = null;
            return null;
        }
        const mats = [];
        collectMaterials(obj, mats);
        for (let i = 0; i < mats.length; i++) {
            const mat = mats[i];
            if (mat && mat.emissive && !this._highlightSaved.has(mat)) {
                this._highlightSaved.set(mat, {
                    hex: mat.emissive.getHex(),
                    intensity: mat.emissiveIntensity || 0,
                });
                mat.emissive.setHex(0x38bdf8);
                mat.emissiveIntensity = 1.25;
            }
        }
        this._highlightedRawName = rawName;
        return rawName;
    }

    getNodeTable() { return this.nodeRegistry; }
    getHighlightedNode() { return this._highlightedRawName; }
    getBindingReport() { return this.boundSummary; }

    setWaveMode(mode) {
        this.waveMode = (mode === 'emissive' || mode === 'xray' || mode === 'off') ? mode : 'emissive';
        const gain = (this.waveMode === 'off') ? 0.0 : (this.waveMode === 'xray' ? 1.85 : 1.25);
        for (let i = 0; i < this.waveBindings.length; i++) {
            const b = this.waveBindings[i];
            b.uniforms.uWaveGain.value = gain;
            if (this.waveMode === 'xray') {
                b.mat.transparent = true;
                b.mat.opacity = 0.58;
            } else {
                b.mat.transparent = !!b.mat.userData.baseTransparent;
                b.mat.opacity = b.mat.userData.baseOpacity !== undefined ? b.mat.userData.baseOpacity : 1.0;
            }
        }
    }

    dispose() {
        this.highlightNode(null);
        const disposed = new Set();
        for (let i = 0; i < this._ownedDisposables.length; i++) {
            const d = this._ownedDisposables[i];
            if (d && typeof d.dispose === 'function' && !disposed.has(d)) {
                d.dispose();
                disposed.add(d);
            }
        }
        if (this.waveTex && typeof this.waveTex.dispose === 'function' && !disposed.has(this.waveTex)) {
            this.waveTex.dispose();
            disposed.add(this.waveTex);
        }
        this._ownedDisposables.length = 0;
        this.waveBindings.length = 0;
        if (this.thermalHookBindings) this.thermalHookBindings.length = 0;
        this.waveTex = null;
        this.nodeRegistry.length = 0;
        if (this._nodesByRawName) this._nodesByRawName.clear();
        if (this._highlightSaved) this._highlightSaved.clear();
        if (this.matChannels) {
            if (Array.isArray(this.matChannels.block)) this.matChannels.block.length = 0;
            if (Array.isArray(this.matChannels.head)) this.matChannels.head.length = 0;
            if (Array.isArray(this.matChannels.chamberFx)) {
                for (let k = 0; k < this.matChannels.chamberFx.length; k++) {
                    if (Array.isArray(this.matChannels.chamberFx[k])) this.matChannels.chamberFx[k].length = 0;
                }
            }
        }
        if (this.pivots) {
            for (const key of Object.keys(this.pivots)) {
                const v = this.pivots[key];
                if (Array.isArray(v)) v.fill(null);
                else this.pivots[key] = null;
            }
        }
        if (this.engineRoot && this.engineRoot.parent) {
            this.engineRoot.parent.remove(this.engineRoot);
        }
    }

    // Zero-allocation per-frame physics -> 3D rig application
    applyPose(mapper) {
        const p = this.pivots;
        const n = mapper.nCyl;

        this.engineRoot.position.set(mapper.mountX, mapper.mountY, mapper.mountZ);
        this.engineRoot.rotation.set(mapper.mountPitchX, mapper.mountYawY, mapper.mountRollZ);

        if (p.crank)       p.crank.rotation.z       = mapper.crankRotZ;
        if (p.flywheel)    p.flywheel.rotation.z    = mapper.flywheelRotZ;
        if (p.pulleyCrank) p.pulleyCrank.rotation.z = mapper.crankRotZ;
        if (p.camInB1)     p.camInB1.rotation.z     = mapper.camRotZ;
        if (p.camExB1)     p.camExB1.rotation.z     = mapper.camRotZ;
        if (p.camInB2)     p.camInB2.rotation.z     = mapper.camRotZ;
        if (p.camExB2)     p.camExB2.rotation.z     = mapper.camRotZ;
        if (p.acPulley)    p.acPulley.rotation.z    = mapper.acPulleyRotZ;
        if (p.acClutch) {
            p.acClutch.rotation.z = mapper.acClutchRotZ;
            p.acClutch.position.z = this._acClutchBaseZ + mapper.acClutchAxialZ;
        }
        if (p.turboRotor)  p.turboRotor.rotation.z  = mapper.turboRotZ;
        if (p.balL)        p.balL.rotation.z        = mapper.balRotL;
        if (p.balR)        p.balR.rotation.z        = mapper.balRotR;

        for (let k = 0; k < n; k++) {
            const yP = mapper.pistonY[k];
            const phi = mapper.rodAngleZ[k];

            if (p.piston[k]) p.piston[k].position.y = yP;
            if (p.conrod[k]) {
                p.conrod[k].position.y = yP;
                p.conrod[k].rotation.z = phi;
            }
            if (p.valveIn[k]) {
                const lIn = mapper.valveInLift[k];
                p.valveIn[k].position.x = this._vInDirX[k] * lIn;
                p.valveIn[k].position.y = this._vInDirY[k] * lIn;
            }
            if (p.valveEx[k]) {
                const lEx = mapper.valveExLift[k];
                p.valveEx[k].position.x = this._vExDirX[k] * lEx;
                p.valveEx[k].position.y = this._vExDirY[k] * lEx;
            }

            /* Runner wave colors driven by GPU DataTexture shader below */

            const chMats = this.matChannels.chamberFx[k];
            if (chMats.length > 0) {
                const glow = Math.max(0.0, Math.min(2.0, (mapper.tCylK[k] - 750.0) / 1400.0));
                const spark = mapper.sparkOn[k] ? 1.8 : 0.0;
                const inj = mapper.injOn[k] ? 0.55 : 0.0;
                for (let m = 0; m < chMats.length; m++) {
                    const mat = chMats[m];
                    if (mat.emissive && !this._highlightSaved.has(mat)) {
                        if (spark > 0) {
                            mat.emissive.setRGB(0.55, 0.85, 1.0);
                            mat.emissiveIntensity = Math.max(glow, spark);
                        } else if (glow > 0.05) {
                            mat.emissive.setRGB(1.0, 0.45, 0.08);
                            mat.emissiveIntensity = glow;
                        } else if (inj > 0) {
                            mat.emissive.setRGB(0.18, 0.72, 1.0);
                            mat.emissiveIntensity = inj;
                        } else {
                            mat.emissive.setRGB(0.0, 0.0, 0.0);
                            mat.emissiveIntensity = 0.0;
                        }
                    }
                }
            }
        }

        // Zero-allocation 1D Euler wave DataTexture upload (single 4 KB RGBA8 blit)
        if (this.waveBindings.length > 0 && this.waveMode !== 'off') {
            this.waveTexData.set(mapper.waveRgba);
            this.waveTex.needsUpdate = true;
            const nc = mapper.runnerCellCount > 0 ? mapper.runnerCellCount : 1;
            const scale = (nc > 1) ? ((nc - 1) / WAVE_TEX_W) : 0.0;
            const gain = (this.waveMode === 'xray') ? 1.85 : 1.25;
            for (let i = 0; i < this.waveBindings.length; i++) {
                const u = this.waveBindings[i].uniforms;
                u.uWaveCellScale.value = scale;
                u.uWaveGain.value = gain;
            }
        }

        const tmpRgb = this._tmpRgb;
        for (let h = 0; h < this.thermalHookBindings.length; h++) {
            const hb = this.thermalHookBindings[h];
            const tempK = mapper.getTempChannelK(hb.sourceTempChannel);
            let r, g, b, inten;
            if (hb.isExhaustBlackbody) {
                inten = computeExhaustBlackbody(tempK, tmpRgb);
                r = tmpRgb[0]; g = tmpRgb[1]; b = tmpRgb[2];
            } else {
                const u = Math.max(0.0, Math.min(1.0, (tempK - hb.coldK) * hb.invSpanK));
                r = hb.r; g = hb.g; b = hb.b;
                inten = u * hb.maxIntensity;
            }
            const mats = hb.mats;
            for (let m = 0; m < mats.length; m++) {
                const mat = mats[m];
                if (mat.emissive && !this._highlightSaved.has(mat)) {
                    mat.emissive.setRGB(r, g, b);
                    mat.emissiveIntensity = inten;
                }
            }
        }
    }
}
