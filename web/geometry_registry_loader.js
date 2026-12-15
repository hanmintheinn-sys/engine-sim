/**
 * Zero-Dependency Declarative Geometry Registry Loader & SO(3) Validator (M4 + M5)
 * Conforms to docs/architecture/GEOMETRY_REGISTRY_SCHEMA.json (hmtech.geometry_registry.v1.1).
 * Authoritative Target Frame: ENGINE_Z_AXIAL_Y_UP_M (+X Right, +Y Up, +Z Crank Axial, meters, radians).
 */

export const GEOMETRY_REGISTRY_SCHEMA_VERSION = 'hmtech.geometry_registry.v1.1';
export const TARGET_ENGINE_FRAME = 'ENGINE_Z_AXIAL_Y_UP_M';

export const COORDINATE_PRESETS = Object.freeze({
    ENGINE_Z_AXIAL_Y_UP_M: Object.freeze({
        name: 'ENGINE_Z_AXIAL_Y_UP_M',
        sourceFrame: 'ENGINE_Z_AXIAL',
        targetFrame: TARGET_ENGINE_FRAME,
        authoringUnits: 'm',
        unitScaleToMeters: 1.0,
        basisMatrix3x3: Object.freeze([1, 0, 0,  0, 1, 0,  0, 0, 1]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
    AUTOCAD_Z_UP_MM: Object.freeze({
        name: 'AUTOCAD_Z_UP_MM',
        sourceFrame: 'AUTOCAD_ZUP_MM_CRANK_Y',
        targetFrame: TARGET_ENGINE_FRAME,
        authoringUnits: 'mm',
        unitScaleToMeters: 0.001,
        basisMatrix3x3: Object.freeze([1, 0, 0,  0, 0, 1,  0, -1, 0]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
    AUTOCAD_ZUP_MM_CRANK_X: Object.freeze({
        name: 'AUTOCAD_ZUP_MM_CRANK_X',
        sourceFrame: 'AUTOCAD_ZUP_MM_CRANK_X',
        targetFrame: TARGET_ENGINE_FRAME,
        authoringUnits: 'mm',
        unitScaleToMeters: 0.001,
        basisMatrix3x3: Object.freeze([0, 1, 0,  0, 0, 1,  1, 0, 0]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
    FACTORY_OPTION_A_X_AXIAL: Object.freeze({
        name: 'FACTORY_OPTION_A_X_AXIAL',
        sourceFrame: 'FACTORY_OPTION_A_X_AXIAL',
        targetFrame: TARGET_ENGINE_FRAME,
        authoringUnits: 'mm',
        unitScaleToMeters: 0.001,
        // Pure +90 deg Y-rotation: X_eng = +Z_fac, Y_eng = +Y_fac, Z_eng = -X_fac (det = +1)
        basisMatrix3x3: Object.freeze([0, 0, 1,  0, 1, 0,  -1, 0, 0]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
});

const SOURCE_FRAMES = new Set([
    'ENGINE_Z_AXIAL',
    'FACTORY_OPTION_A_X_AXIAL',
    'AUTOCAD_ZUP_MM_CRANK_Y',
    'AUTOCAD_ZUP_MM_CRANK_X',
    'CUSTOM',
]);

const AUTHORING_UNITS = new Set(['m', 'cm', 'mm', 'in']);
const REST_POSE_MODES = new Set(['assembled_theta0', 'local_origin', 'cad_zero']);
const VALVETRAIN_TYPES = new Set(['DOHC', 'SOHC', 'OHV']);

export const VALID_COMPONENT_ROLES = Object.freeze([
    'CRANK_SHAFT', 'FLYWHEEL', 'PULLEY_CRANK',
    'CAM_IN_B1', 'CAM_EX_B1', 'CAM_IN_B2', 'CAM_EX_B2',
    'AC_PULLEY', 'AC_CLUTCH', 'TURBO_ROTOR',
    'BALANCER_L', 'BALANCER_R',
    'BLK_BLOCK', 'BLK_HEAD', 'BLK_HEAD_B2',
    'PISTON', 'CONROD', 'VALVE_IN', 'VALVE_EX',
    'RUNNER_IN', 'RUNNER_EX', 'CHAMBER_FX',
    'MOUNT_POINT', 'STATIC_CHASSIS',
]);
const VALID_ROLE_SET = new Set(VALID_COMPONENT_ROLES);

const CYLINDER_ROLES = new Set([
    'PISTON', 'CONROD', 'VALVE_IN', 'VALVE_EX',
    'RUNNER_IN', 'RUNNER_EX', 'CHAMBER_FX',
]);

const MULTI_INSTANCE_ROLES = new Set(['MOUNT_POINT', 'STATIC_CHASSIS']);
const VALID_PIVOT_MODES = new Set(['origin', 'explicit_local', 'bbox_center']);
const VALID_JOINT_TYPES = new Set(['revolute', 'prismatic', 'rigid', '6dof_mount']);
const VALID_TARGET_PROPS = new Set([
    'position.x', 'position.y', 'position.z',
    'rotation.x', 'rotation.y', 'rotation.z',
    'stemVector.lift',
]);
const VALID_SOURCE_TEMP_CHANNELS = new Set([
    't_block_K', 't_head_K', 'exh_T_avg_K', 't_coolant_K', 't_oil_K',
]);
const VALID_WAVE_MODES = new Set(['emissive', 'xray', 'off']);

const RX_ID = /^[a-z0-9][a-z0-9_-]{1,63}$/;
const RX_COMP_ID = /^[A-Za-z0-9_.-]{1,64}$/;
const RX_SHA256 = /^[a-f0-9]{64}$/;
const RX_SOURCE_CHAN = /^(crank\.(theta|omega)|pose\[\d+\]\.(y_piston|phi_conrod|lift_in|lift_ex)|bm\.(disp_x|disp_y|disp_z|roll_z|pitch_x|yaw_y|theta_bal_L|theta_bal_R)|aux\.(cam_rad|turbo_rad|ac_clutch_z|ac_rot_z))$/;
const RX_TEMP_CHAN = /^cyl\[\d+\]\.T_cyl_K$/;
const RX_SPARK_CHAN = /^cyl\[\d+\]\.spark_on$/;

function isPlainObject(v) {
    return Boolean(v) && typeof v === 'object' && !Array.isArray(v);
}

function checkAllowedKeys(obj, allowedKeys, path, errors) {
    for (const k of Object.keys(obj)) {
        if (!allowedKeys.has(k)) {
            errors.push(`${path}: unexpected property '${k}'`);
        }
    }
}

function validateVec3(arr, path, errors, bounded = true) {
    if (!Array.isArray(arr) || arr.length !== 3) {
        errors.push(`${path}: must be a 3-element numeric array`);
        return null;
    }
    const out = [0, 0, 0];
    for (let i = 0; i < 3; i++) {
        const v = arr[i];
        if (typeof v !== 'number' || !Number.isFinite(v)) {
            errors.push(`${path}[${i}]: must be a finite number`);
            return null;
        }
        if (bounded && (v < -100.0 || v > 100.0)) {
            errors.push(`${path}[${i}]: value ${v} out of range [-100, 100]`);
            return null;
        }
        out[i] = v;
    }
    return out;
}

/**
 * Validates that a row-major 3x3 matrix belongs strictly to SO(3):
 *   det(R) == +1  and  max_{i,j} |(R^T R)_{ij} - I_{ij}| <= tol.
 * Rejects reflections (det < 0) and non-orthonormal / sheared matrices without silent correction.
 */
export function validateBasisMatrixSO3(m3x3, tol = 1e-6) {
    const errors = [];
    if (!Array.isArray(m3x3) || m3x3.length !== 9) {
        errors.push('basisMatrix3x3 must be a 9-element row-major array');
        return { ok: false, det: NaN, maxOrthoErr: NaN, errors };
    }
    const r = new Float64Array(9);
    for (let i = 0; i < 9; i++) {
        const v = m3x3[i];
        if (typeof v !== 'number' || !Number.isFinite(v) || v < -1.0 - tol || v > 1.0 + tol) {
            errors.push(`basisMatrix3x3[${i}] must be a finite number in [-1, 1] (got ${v})`);
        }
        r[i] = Number(v);
    }
    if (errors.length > 0) {
        return { ok: false, det: NaN, maxOrthoErr: NaN, errors };
    }

    const det = r[0] * (r[4] * r[8] - r[5] * r[7])
              - r[1] * (r[3] * r[8] - r[5] * r[6])
              + r[2] * (r[3] * r[7] - r[4] * r[6]);

    let maxOrthoErr = 0.0;
    for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
            const dot = r[0 * 3 + i] * r[0 * 3 + j]
                      + r[1 * 3 + i] * r[1 * 3 + j]
                      + r[2 * 3 + i] * r[2 * 3 + j];
            const target = (i === j) ? 1.0 : 0.0;
            const err = Math.abs(dot - target);
            if (err > maxOrthoErr) maxOrthoErr = err;
        }
    }

    if (!Number.isFinite(det) || det < 0.0 || Math.abs(det - 1.0) > tol) {
        errors.push(`basisMatrix3x3 determinant must be +1 (proper rotation, no reflection); got det=${det}`);
    }
    if (!Number.isFinite(maxOrthoErr) || maxOrthoErr > tol) {
        errors.push(`basisMatrix3x3 is not orthonormal (max|R^T R - I|=${maxOrthoErr} > tol=${tol})`);
    }
    return {
        ok: errors.length === 0,
        det,
        maxOrthoErr,
        errors,
    };
}

/**
 * Strictly validates a Geometry Registry document against GEOMETRY_REGISTRY_SCHEMA.json.
 * Accepts either a JSON string or a parsed plain object.
 */
export function validateGeometryRegistry(rawJson) {
    const errors = [];
    let raw = rawJson;
    if (typeof rawJson === 'string') {
        try {
            raw = JSON.parse(rawJson);
        } catch (err) {
            return { ok: false, errors: [`Invalid JSON: ${err.message}`], normalized: null };
        }
    }
    if (!isPlainObject(raw)) {
        return { ok: false, errors: ['Geometry registry root must be a JSON object'], normalized: null };
    }

    const topRequired = [
        'schemaVersion', 'assetMetadata', 'coordinateMapping',
        'valvetrainRig', 'components', 'joints', 'physicsBindings', 'shaderHooks',
    ];
    const topAllowed = new Set(topRequired);
    for (const k of topRequired) {
        if (!(k in raw)) errors.push(`Missing required top-level field '${k}'`);
    }
    checkAllowedKeys(raw, topAllowed, 'root', errors);

    if (raw.schemaVersion !== GEOMETRY_REGISTRY_SCHEMA_VERSION) {
        errors.push(`schemaVersion must equal '${GEOMETRY_REGISTRY_SCHEMA_VERSION}' (got '${raw.schemaVersion}')`);
    }

    // 1. assetMetadata
    let assetMetadata = null;
    if (!isPlainObject(raw.assetMetadata)) {
        errors.push('assetMetadata must be an object');
    } else {
        const am = raw.assetMetadata;
        const req = ['assetId', 'engineProfileId', 'glbUri', 'authoringUnits', 'unitScaleToMeters'];
        const allowed = new Set([...req, 'glbSha256', 'generator']);
        for (const k of req) {
            if (!(k in am)) errors.push(`assetMetadata: missing '${k}'`);
        }
        checkAllowedKeys(am, allowed, 'assetMetadata', errors);
        if (typeof am.assetId !== 'string' || !RX_ID.test(am.assetId)) {
            errors.push(`assetMetadata.assetId '${am.assetId}' invalid`);
        }
        if (typeof am.engineProfileId !== 'string' || !RX_ID.test(am.engineProfileId)) {
            errors.push(`assetMetadata.engineProfileId '${am.engineProfileId}' invalid`);
        }
        if (typeof am.glbUri !== 'string' || am.glbUri.length < 1 || am.glbUri.length > 512) {
            errors.push('assetMetadata.glbUri must be a non-empty string <= 512 chars');
        }
        if (am.glbSha256 !== undefined && (typeof am.glbSha256 !== 'string' || !RX_SHA256.test(am.glbSha256))) {
            errors.push('assetMetadata.glbSha256 must be 64 lowercase hex characters');
        }
        if (am.generator !== undefined && (typeof am.generator !== 'string' || am.generator.length > 128)) {
            errors.push('assetMetadata.generator must be a string <= 128 chars');
        }
        if (!AUTHORING_UNITS.has(am.authoringUnits)) {
            errors.push(`assetMetadata.authoringUnits '${am.authoringUnits}' must be one of m, cm, mm, in`);
        }
        if (typeof am.unitScaleToMeters !== 'number' || !Number.isFinite(am.unitScaleToMeters) ||
            am.unitScaleToMeters <= 0.0 || am.unitScaleToMeters > 10.0) {
            errors.push(`assetMetadata.unitScaleToMeters must be finite in (0, 10.0] (got ${am.unitScaleToMeters})`);
        }
        assetMetadata = {
            assetId: am.assetId,
            engineProfileId: am.engineProfileId,
            glbUri: am.glbUri,
            ...(am.glbSha256 !== undefined ? { glbSha256: am.glbSha256 } : {}),
            ...(am.generator !== undefined ? { generator: am.generator } : {}),
            authoringUnits: am.authoringUnits,
            unitScaleToMeters: am.unitScaleToMeters,
        };
    }

    // 2. coordinateMapping
    let coordinateMapping = null;
    let so3Info = null;
    if (!isPlainObject(raw.coordinateMapping)) {
        errors.push('coordinateMapping must be an object');
    } else {
        const cm = raw.coordinateMapping;
        const req = ['sourceFrame', 'targetFrame', 'basisMatrix3x3', 'originOffsetM', 'restPoseMode'];
        const allowed = new Set(req);
        for (const k of req) {
            if (!(k in cm)) errors.push(`coordinateMapping: missing '${k}'`);
        }
        checkAllowedKeys(cm, allowed, 'coordinateMapping', errors);

        if (!SOURCE_FRAMES.has(cm.sourceFrame)) {
            errors.push(`coordinateMapping.sourceFrame '${cm.sourceFrame}' invalid`);
        }
        if (cm.targetFrame !== TARGET_ENGINE_FRAME) {
            errors.push(`coordinateMapping.targetFrame must be '${TARGET_ENGINE_FRAME}' (got '${cm.targetFrame}')`);
        }
        const so3 = validateBasisMatrixSO3(cm.basisMatrix3x3, 1e-6);
        so3Info = so3;
        if (!so3.ok) {
            for (const e of so3.errors) errors.push(`coordinateMapping: ${e}`);
        }
        const originOffsetM = validateVec3(cm.originOffsetM, 'coordinateMapping.originOffsetM', errors, true);
        if (!REST_POSE_MODES.has(cm.restPoseMode)) {
            errors.push(`coordinateMapping.restPoseMode '${cm.restPoseMode}' invalid`);
        }
        coordinateMapping = {
            sourceFrame: cm.sourceFrame,
            targetFrame: cm.targetFrame,
            basisMatrix3x3: Array.isArray(cm.basisMatrix3x3) ? cm.basisMatrix3x3.slice() : [],
            originOffsetM: originOffsetM || [0, 0, 0],
            restPoseMode: cm.restPoseMode,
        };
    }

    // 3. valvetrainRig
    let valvetrainRig = null;
    if (!isPlainObject(raw.valvetrainRig)) {
        errors.push('valvetrainRig must be an object');
    } else {
        const vt = raw.valvetrainRig;
        const req = ['type', 'intakeTiltDeg', 'exhaustTiltDeg', 'mirrorVBank'];
        const allowed = new Set(req);
        for (const k of req) {
            if (!(k in vt)) errors.push(`valvetrainRig: missing '${k}'`);
        }
        checkAllowedKeys(vt, allowed, 'valvetrainRig', errors);
        if (!VALVETRAIN_TYPES.has(vt.type)) {
            errors.push(`valvetrainRig.type '${vt.type}' must be DOHC, SOHC, or OHV`);
        }
        if (typeof vt.intakeTiltDeg !== 'number' || !Number.isFinite(vt.intakeTiltDeg) ||
            vt.intakeTiltDeg < -45.0 || vt.intakeTiltDeg > 45.0) {
            errors.push(`valvetrainRig.intakeTiltDeg out of [-45, 45]`);
        }
        if (typeof vt.exhaustTiltDeg !== 'number' || !Number.isFinite(vt.exhaustTiltDeg) ||
            vt.exhaustTiltDeg < -45.0 || vt.exhaustTiltDeg > 45.0) {
            errors.push(`valvetrainRig.exhaustTiltDeg out of [-45, 45]`);
        }
        if (typeof vt.mirrorVBank !== 'boolean') {
            errors.push('valvetrainRig.mirrorVBank must be a boolean');
        }
        valvetrainRig = {
            type: vt.type,
            intakeTiltDeg: vt.intakeTiltDeg,
            exhaustTiltDeg: vt.exhaustTiltDeg,
            mirrorVBank: vt.mirrorVBank,
        };
    }

    // 4. components
    const componentIds = new Set();
    const glbNodeNames = new Set();
    const roleSlotSet = new Set();
    const components = [];
    if (!Array.isArray(raw.components) || raw.components.length < 1 || raw.components.length > 256) {
        errors.push('components must be an array with 1..256 entries');
    } else {
        const compAllowed = new Set([
            'componentId', 'glbNodeName', 'role', 'cylIndex',
            'bankIndex', 'mountIndex', 'parentComponentId', 'pivotMode', 'explicitPivotEngineM',
        ]);
        for (let i = 0; i < raw.components.length; i++) {
            const c = raw.components[i];
            const path = `components[${i}]`;
            if (!isPlainObject(c)) {
                errors.push(`${path}: must be an object`);
                continue;
            }
            for (const req of ['componentId', 'glbNodeName', 'role', 'pivotMode']) {
                if (!(req in c)) errors.push(`${path}: missing '${req}'`);
            }
            checkAllowedKeys(c, compAllowed, path, errors);

            if (typeof c.componentId !== 'string' || !RX_COMP_ID.test(c.componentId)) {
                errors.push(`${path}.componentId '${c.componentId}' invalid`);
            } else if (componentIds.has(c.componentId)) {
                errors.push(`${path}.componentId '${c.componentId}' is duplicated`);
            } else {
                componentIds.add(c.componentId);
            }

            if (typeof c.glbNodeName !== 'string' || c.glbNodeName.length < 1 || c.glbNodeName.length > 128) {
                errors.push(`${path}.glbNodeName must be a non-empty string <= 128 chars`);
            } else if (glbNodeNames.has(c.glbNodeName)) {
                errors.push(`${path}.glbNodeName '${c.glbNodeName}' is duplicated`);
            } else {
                glbNodeNames.add(c.glbNodeName);
            }

            if (!VALID_ROLE_SET.has(c.role)) {
                errors.push(`${path}.role '${c.role}' is not a valid component role`);
            } else {
                if (CYLINDER_ROLES.has(c.role)) {
                    if (!Number.isInteger(c.cylIndex) || c.cylIndex < 0 || c.cylIndex > 15) {
                        errors.push(`${path}.cylIndex must be integer in [0, 15] for role '${c.role}'`);
                    } else {
                        const slotKey = `${c.role}:${c.cylIndex}`;
                        if (roleSlotSet.has(slotKey)) {
                            errors.push(`${path}: duplicate component role '${c.role}' for cylIndex=${c.cylIndex}`);
                        }
                        roleSlotSet.add(slotKey);
                    }
                } else if (!MULTI_INSTANCE_ROLES.has(c.role)) {
                    if (roleSlotSet.has(c.role)) {
                        errors.push(`${path}: duplicate single-instance component role '${c.role}'`);
                    }
                    roleSlotSet.add(c.role);
                }
            }

            if (c.bankIndex !== undefined && (!Number.isInteger(c.bankIndex) || c.bankIndex < 0 || c.bankIndex > 1)) {
                errors.push(`${path}.bankIndex must be 0 or 1`);
            }
            if (c.mountIndex !== undefined && (!Number.isInteger(c.mountIndex) || c.mountIndex < 0 || c.mountIndex > 3)) {
                errors.push(`${path}.mountIndex must be integer in [0, 3]`);
            }
            if (c.parentComponentId !== undefined && c.parentComponentId !== null && typeof c.parentComponentId !== 'string') {
                errors.push(`${path}.parentComponentId must be string or null`);
            }
            if (!VALID_PIVOT_MODES.has(c.pivotMode)) {
                errors.push(`${path}.pivotMode '${c.pivotMode}' must be one of origin, explicit_local, bbox_center`);
            }
            let explicitPivotEngineM = undefined;
            if (c.explicitPivotEngineM !== undefined) {
                explicitPivotEngineM = validateVec3(c.explicitPivotEngineM, `${path}.explicitPivotEngineM`, errors, true);
            } else if (c.pivotMode === 'explicit_local') {
                errors.push(`${path}: explicitPivotEngineM is required when pivotMode is 'explicit_local'`);
            }

            components.push({
                componentId: c.componentId,
                glbNodeName: c.glbNodeName,
                role: c.role,
                ...(c.cylIndex !== undefined ? { cylIndex: c.cylIndex } : {}),
                ...(c.bankIndex !== undefined ? { bankIndex: c.bankIndex } : {}),
                ...(c.mountIndex !== undefined ? { mountIndex: c.mountIndex } : {}),
                parentComponentId: c.parentComponentId ?? null,
                pivotMode: c.pivotMode,
                ...(explicitPivotEngineM !== undefined && explicitPivotEngineM !== null ? { explicitPivotEngineM } : {}),
            });
        }
    }

    // 5. joints
    const joints = [];
    const jointIds = new Set();
    if (!Array.isArray(raw.joints) || raw.joints.length > 256) {
        errors.push('joints must be an array with <= 256 entries');
    } else {
        const jointAllowed = new Set([
            'jointId', 'jointType', 'parentComponentId', 'childComponentId',
            'anchorEngineM', 'axisEngine', 'minLimit', 'maxLimit',
        ]);
        for (let i = 0; i < raw.joints.length; i++) {
            const j = raw.joints[i];
            const path = `joints[${i}]`;
            if (!isPlainObject(j)) {
                errors.push(`${path}: must be an object`);
                continue;
            }
            for (const req of ['jointId', 'jointType', 'parentComponentId', 'childComponentId', 'axisEngine']) {
                if (!(req in j)) errors.push(`${path}: missing '${req}'`);
            }
            checkAllowedKeys(j, jointAllowed, path, errors);

            if (typeof j.jointId !== 'string' || !RX_COMP_ID.test(j.jointId)) {
                errors.push(`${path}.jointId '${j.jointId}' invalid`);
            } else if (jointIds.has(j.jointId)) {
                errors.push(`${path}.jointId '${j.jointId}' duplicated`);
            } else {
                jointIds.add(j.jointId);
            }
            if (!VALID_JOINT_TYPES.has(j.jointType)) {
                errors.push(`${path}.jointType '${j.jointType}' must be revolute, prismatic, rigid, or 6dof_mount`);
            }
            if (typeof j.parentComponentId !== 'string' || j.parentComponentId.length < 1 || j.parentComponentId.length > 64) {
                errors.push(`${path}.parentComponentId invalid`);
            } else if (componentIds.size > 0 && !componentIds.has(j.parentComponentId)) {
                errors.push(`${path}.parentComponentId '${j.parentComponentId}' not found in components`);
            }
            if (typeof j.childComponentId !== 'string' || j.childComponentId.length < 1 || j.childComponentId.length > 64) {
                errors.push(`${path}.childComponentId invalid`);
            } else if (componentIds.size > 0 && !componentIds.has(j.childComponentId)) {
                errors.push(`${path}.childComponentId '${j.childComponentId}' not found in components`);
            }
            let anchorEngineM = undefined;
            if (j.anchorEngineM !== undefined) {
                anchorEngineM = validateVec3(j.anchorEngineM, `${path}.anchorEngineM`, errors, true);
            }
            const axisEngine = validateVec3(j.axisEngine, `${path}.axisEngine`, errors, true);
            if (axisEngine && (j.jointType === 'revolute' || j.jointType === 'prismatic')) {
                const len = Math.hypot(axisEngine[0], axisEngine[1], axisEngine[2]);
                if (len < 1e-6) {
                    errors.push(`${path}.axisEngine cannot be zero vector for ${j.jointType} joint`);
                }
            }
            if (j.minLimit !== undefined && (typeof j.minLimit !== 'number' || !Number.isFinite(j.minLimit))) {
                errors.push(`${path}.minLimit must be finite`);
            }
            if (j.maxLimit !== undefined && (typeof j.maxLimit !== 'number' || !Number.isFinite(j.maxLimit))) {
                errors.push(`${path}.maxLimit must be finite`);
            }
            joints.push({
                jointId: j.jointId,
                jointType: j.jointType,
                parentComponentId: j.parentComponentId,
                childComponentId: j.childComponentId,
                ...(anchorEngineM !== undefined && anchorEngineM !== null ? { anchorEngineM } : {}),
                axisEngine: axisEngine || [0, 0, 1],
                ...(j.minLimit !== undefined ? { minLimit: j.minLimit } : {}),
                ...(j.maxLimit !== undefined ? { maxLimit: j.maxLimit } : {}),
            });
        }
    }

    // 6. physicsBindings (read-only contract)
    const physicsBindings = [];
    const bindingIds = new Set();
    if (!Array.isArray(raw.physicsBindings) || raw.physicsBindings.length > 512) {
        errors.push('physicsBindings must be an array with <= 512 entries');
    } else {
        const bindAllowed = new Set([
            'bindingId', 'readOnly', 'targetComponentId', 'targetProperty',
            'sourceChannel', 'scale', 'offset',
        ]);
        for (let i = 0; i < raw.physicsBindings.length; i++) {
            const b = raw.physicsBindings[i];
            const path = `physicsBindings[${i}]`;
            if (!isPlainObject(b)) {
                errors.push(`${path}: must be an object`);
                continue;
            }
            for (const req of ['bindingId', 'targetComponentId', 'targetProperty', 'sourceChannel', 'scale', 'offset']) {
                if (!(req in b)) errors.push(`${path}: missing '${req}'`);
            }
            checkAllowedKeys(b, bindAllowed, path, errors);

            if (typeof b.bindingId !== 'string' || !RX_COMP_ID.test(b.bindingId)) {
                errors.push(`${path}.bindingId '${b.bindingId}' invalid`);
            } else if (bindingIds.has(b.bindingId)) {
                errors.push(`${path}.bindingId '${b.bindingId}' duplicated`);
            } else {
                bindingIds.add(b.bindingId);
            }
            if (b.readOnly !== undefined && b.readOnly !== true) {
                errors.push(`${path}.readOnly must be true (presentation bindings cannot write back to physics)`);
            }
            if (typeof b.targetComponentId !== 'string' || b.targetComponentId.length < 1 || b.targetComponentId.length > 64) {
                errors.push(`${path}.targetComponentId invalid`);
            } else if (componentIds.size > 0 && !componentIds.has(b.targetComponentId)) {
                errors.push(`${path}.targetComponentId '${b.targetComponentId}' not found in components`);
            }
            if (!VALID_TARGET_PROPS.has(b.targetProperty)) {
                errors.push(`${path}.targetProperty '${b.targetProperty}' invalid`);
            }
            if (typeof b.sourceChannel !== 'string' || !RX_SOURCE_CHAN.test(b.sourceChannel)) {
                errors.push(`${path}.sourceChannel '${b.sourceChannel}' does not match read-only physics channel contract`);
            }
            if (typeof b.scale !== 'number' || !Number.isFinite(b.scale) || b.scale < -100.0 || b.scale > 100.0) {
                errors.push(`${path}.scale must be finite in [-100, 100]`);
            }
            if (typeof b.offset !== 'number' || !Number.isFinite(b.offset) || b.offset < -100.0 || b.offset > 100.0) {
                errors.push(`${path}.offset must be finite in [-100, 100]`);
            }
            physicsBindings.push({
                bindingId: b.bindingId,
                readOnly: true,
                targetComponentId: b.targetComponentId,
                targetProperty: b.targetProperty,
                sourceChannel: b.sourceChannel,
                scale: b.scale,
                offset: b.offset,
            });
        }
    }

    // 7. shaderHooks
    let shaderHooks = null;
    if (!isPlainObject(raw.shaderHooks)) {
        errors.push('shaderHooks must be an object');
    } else {
        const sh = raw.shaderHooks;
        for (const req of ['thermalHooks', 'chamberFxHooks', 'runnerWave1D']) {
            if (!(req in sh)) errors.push(`shaderHooks: missing '${req}'`);
        }
        checkAllowedKeys(sh, new Set(['thermalHooks', 'chamberFxHooks', 'runnerWave1D']), 'shaderHooks', errors);

        const thermalHooks = [];
        if (!Array.isArray(sh.thermalHooks)) {
            errors.push('shaderHooks.thermalHooks must be an array');
        } else {
            const thAllowed = new Set(['componentId', 'sourceTempChannel', 'coldK', 'hotK', 'emissiveRgb']);
            for (let i = 0; i < sh.thermalHooks.length; i++) {
                const t = sh.thermalHooks[i];
                const path = `shaderHooks.thermalHooks[${i}]`;
                if (!isPlainObject(t)) { errors.push(`${path}: must be an object`); continue; }
                for (const req of ['componentId', 'sourceTempChannel', 'coldK', 'hotK', 'emissiveRgb']) {
                    if (!(req in t)) errors.push(`${path}: missing '${req}'`);
                }
                checkAllowedKeys(t, thAllowed, path, errors);
                if (typeof t.componentId !== 'string' || (componentIds.size > 0 && !componentIds.has(t.componentId))) {
                    errors.push(`${path}.componentId '${t.componentId}' not found in components`);
                }
                if (!VALID_SOURCE_TEMP_CHANNELS.has(t.sourceTempChannel)) {
                    errors.push(`${path}.sourceTempChannel '${t.sourceTempChannel}' invalid`);
                }
                if (typeof t.coldK !== 'number' || !Number.isFinite(t.coldK) || t.coldK < 200.0 || t.coldK > 1200.0) {
                    errors.push(`${path}.coldK out of [200, 1200]`);
                }
                if (typeof t.hotK !== 'number' || !Number.isFinite(t.hotK) || t.hotK < 250.0 || t.hotK > 1800.0) {
                    errors.push(`${path}.hotK out of [250, 1800]`);
                }
                let rgbOk = Array.isArray(t.emissiveRgb) && t.emissiveRgb.length === 3;
                if (rgbOk) {
                    for (let j = 0; j < 3; j++) {
                        if (typeof t.emissiveRgb[j] !== 'number' || !Number.isFinite(t.emissiveRgb[j]) ||
                            t.emissiveRgb[j] < 0.0 || t.emissiveRgb[j] > 1.0) {
                            rgbOk = false;
                        }
                    }
                }
                if (!rgbOk) errors.push(`${path}.emissiveRgb must be 3 numbers in [0, 1]`);
                thermalHooks.push({
                    componentId: t.componentId,
                    sourceTempChannel: t.sourceTempChannel,
                    coldK: t.coldK,
                    hotK: t.hotK,
                    emissiveRgb: rgbOk ? t.emissiveRgb.slice() : [1, 0, 0],
                });
            }
        }

        const chamberFxHooks = [];
        if (!Array.isArray(sh.chamberFxHooks)) {
            errors.push('shaderHooks.chamberFxHooks must be an array');
        } else {
            const chAllowed = new Set(['componentId', 'cylIndex', 'tempChannel', 'sparkChannel']);
            for (let i = 0; i < sh.chamberFxHooks.length; i++) {
                const c = sh.chamberFxHooks[i];
                const path = `shaderHooks.chamberFxHooks[${i}]`;
                if (!isPlainObject(c)) { errors.push(`${path}: must be an object`); continue; }
                for (const req of ['componentId', 'cylIndex', 'tempChannel', 'sparkChannel']) {
                    if (!(req in c)) errors.push(`${path}: missing '${req}'`);
                }
                checkAllowedKeys(c, chAllowed, path, errors);
                if (typeof c.componentId !== 'string' || (componentIds.size > 0 && !componentIds.has(c.componentId))) {
                    errors.push(`${path}.componentId '${c.componentId}' not found in components`);
                }
                if (!Number.isInteger(c.cylIndex) || c.cylIndex < 0 || c.cylIndex > 15) {
                    errors.push(`${path}.cylIndex must be integer in [0, 15]`);
                }
                if (typeof c.tempChannel !== 'string' || !RX_TEMP_CHAN.test(c.tempChannel)) {
                    errors.push(`${path}.tempChannel '${c.tempChannel}' invalid`);
                }
                if (typeof c.sparkChannel !== 'string' || !RX_SPARK_CHAN.test(c.sparkChannel)) {
                    errors.push(`${path}.sparkChannel '${c.sparkChannel}' invalid`);
                }
                chamberFxHooks.push({
                    componentId: c.componentId,
                    cylIndex: c.cylIndex,
                    tempChannel: c.tempChannel,
                    sparkChannel: c.sparkChannel,
                });
            }
        }

        let runnerWave1D = null;
        if (!isPlainObject(sh.runnerWave1D)) {
            errors.push('shaderHooks.runnerWave1D must be an object');
        } else {
            const rw = sh.runnerWave1D;
            const rwReq = ['mode', 'intakeScaleKpa', 'exhaustScaleKpa', 'flipIntake', 'flipExhaust', 'centerlinesCad'];
            for (const req of rwReq) {
                if (!(req in rw)) errors.push(`shaderHooks.runnerWave1D: missing '${req}'`);
            }
            checkAllowedKeys(rw, new Set(rwReq), 'shaderHooks.runnerWave1D', errors);
            if (!VALID_WAVE_MODES.has(rw.mode)) {
                errors.push(`shaderHooks.runnerWave1D.mode '${rw.mode}' invalid`);
            }
            if (typeof rw.intakeScaleKpa !== 'number' || !Number.isFinite(rw.intakeScaleKpa) ||
                rw.intakeScaleKpa < 1.0 || rw.intakeScaleKpa > 500.0) {
                errors.push('shaderHooks.runnerWave1D.intakeScaleKpa out of [1, 500]');
            }
            if (typeof rw.exhaustScaleKpa !== 'number' || !Number.isFinite(rw.exhaustScaleKpa) ||
                rw.exhaustScaleKpa < 1.0 || rw.exhaustScaleKpa > 1000.0) {
                errors.push('shaderHooks.runnerWave1D.exhaustScaleKpa out of [1, 1000]');
            }
            if (typeof rw.flipIntake !== 'boolean' || typeof rw.flipExhaust !== 'boolean') {
                errors.push('shaderHooks.runnerWave1D flipIntake/flipExhaust must be booleans');
            }
            const centerlinesCad = {};
            if (!isPlainObject(rw.centerlinesCad)) {
                errors.push('shaderHooks.runnerWave1D.centerlinesCad must be an object');
            } else {
                for (const [nodeName, pts] of Object.entries(rw.centerlinesCad)) {
                    if (!Array.isArray(pts) || pts.length < 2 || pts.length > 128) {
                        errors.push(`shaderHooks.runnerWave1D.centerlinesCad['${nodeName}'] must have 2..128 points`);
                        continue;
                    }
                    const normPts = [];
                    for (let p = 0; p < pts.length; p++) {
                        const v = validateVec3(pts[p], `centerlinesCad['${nodeName}'][${p}]`, errors, false);
                        if (v) normPts.push(v);
                    }
                    centerlinesCad[nodeName] = normPts;
                }
            }
            runnerWave1D = {
                mode: rw.mode,
                intakeScaleKpa: rw.intakeScaleKpa,
                exhaustScaleKpa: rw.exhaustScaleKpa,
                flipIntake: rw.flipIntake,
                flipExhaust: rw.flipExhaust,
                centerlinesCad,
            };
        }
        shaderHooks = { thermalHooks, chamberFxHooks, runnerWave1D };
    }

    if (errors.length > 0) {
        return { ok: false, errors, so3: so3Info, normalized: null };
    }

    return {
        ok: true,
        errors: [],
        so3: so3Info,
        normalized: {
            schemaVersion: GEOMETRY_REGISTRY_SCHEMA_VERSION,
            assetMetadata,
            coordinateMapping,
            valvetrainRig,
            components,
            joints,
            physicsBindings,
            shaderHooks,
        },
    };
}

/**
 * Builds the exact column-major 4x4 transform matrix (R_SO3 * diag(scale) + originOffsetM)
 * in Three.js Matrix4.fromArray order. Accepts optional preallocated 16-element out array.
 */
export function buildAssetToEngineMatrix4(registry, out16 = null) {
    const out = out16 || new Float64Array(16);
    const cm = registry.coordinateMapping;
    const r = cm.basisMatrix3x3;
    const s = registry.assetMetadata.unitScaleToMeters;
    const o = cm.originOffsetM;

    out[0] = r[0] * s; out[1] = r[3] * s; out[2] = r[6] * s; out[3] = 0.0;
    out[4] = r[1] * s; out[5] = r[4] * s; out[6] = r[7] * s; out[7] = 0.0;
    out[8] = r[2] * s; out[9] = r[5] * s; out[10] = r[8] * s; out[11] = 0.0;
    out[12] = o[0];    out[13] = o[1];    out[14] = o[2];    out[15] = 1.0;
    return out;
}

/**
 * Transforms a CAD point [x, y, z] in authoring units into Canonical Engine Frame (meters).
 * Accepts optional preallocated 3-element out array for zero-allocation calls.
 */
export function transformPointToEngine(p, registry, out = null) {
    const dst = out || [0.0, 0.0, 0.0];
    const cm = registry.coordinateMapping;
    const r = cm.basisMatrix3x3;
    const s = registry.assetMetadata.unitScaleToMeters;
    const o = cm.originOffsetM;
    const sx = p[0] * s;
    const sy = p[1] * s;
    const sz = p[2] * s;

    dst[0] = r[0] * sx + r[1] * sy + r[2] * sz + o[0];
    dst[1] = r[3] * sx + r[4] * sy + r[5] * sz + o[1];
    dst[2] = r[6] * sx + r[7] * sy + r[8] * sz + o[2];
    return dst;
}

/**
 * Rotates a CAD direction/axis vector [x, y, z] into Canonical Engine Frame via pure SO(3) R
 * (no scaling or translation). Accepts optional preallocated 3-element out array.
 */
export function transformAxisToEngine(axis, registry, out = null) {
    const dst = out || [0.0, 0.0, 0.0];
    const r = registry.coordinateMapping.basisMatrix3x3;
    const ax = axis[0];
    const ay = axis[1];
    const az = axis[2];

    dst[0] = r[0] * ax + r[1] * ay + r[2] * az;
    dst[1] = r[3] * ax + r[4] * ay + r[5] * az;
    dst[2] = r[6] * ax + r[7] * ay + r[8] * az;
    return dst;
}
