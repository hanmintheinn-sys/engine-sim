// Geometry-Physics Mapping Layer (Single-Source-of-Truth from C99/WASM/WS Core)
// Zero per-frame heap allocations; works in Browser and Node.js ESM.

export const MAX_CYL = 16;
export const MAX_RUNNER_CELLS = 32;
export const WAVE_TEX_W = MAX_RUNNER_CELLS;
export const WAVE_TEX_H = MAX_CYL * 2;

// Canonical Engine Frame:
//   +Z : Crankshaft axis (front -> rear, matches core_kin z_pos)
//   +Y : Inline TDC cylinder axis up
//   +X : Right-hand lateral (crank rotation.z = -thetaCrank, bank rotation.z = -bankAngle)
//   Units: meters, radians
export const COORD_PRESETS = Object.freeze({
    ENGINE_NATIVE: Object.freeze({
        name: 'ENGINE_NATIVE',
        unitScale: 1.0,
        // Row-major 3x3 proper rotation matrix R_cad2eng
        rotMat3: Object.freeze([1, 0, 0,  0, 1, 0,  0, 0, 1]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
    // Standard AutoCAD Z-up, mm, crankshaft along -Y/+Y (Rx(-90 deg): X->X, Z->Y, -Y->Z)
    AUTOCAD_ZUP_MM_CRANK_Y: Object.freeze({
        name: 'AUTOCAD_ZUP_MM_CRANK_Y',
        unitScale: 0.001,
        rotMat3: Object.freeze([1, 0, 0,  0, 0, 1,  0, -1, 0]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
    // AutoCAD Z-up, mm, crankshaft along +X (Y->X, Z->Y, X->Z, det = +1)
    AUTOCAD_ZUP_MM_CRANK_X: Object.freeze({
        name: 'AUTOCAD_ZUP_MM_CRANK_X',
        unitScale: 0.001,
        rotMat3: Object.freeze([0, 1, 0,  0, 0, 1,  1, 0, 0]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
    // HM Part Factory Option-A: +X Front/Crank, -X Rear/Flywheel, +Y Head/Up, -Z Intake, +Z Exhaust, mm -> m (det = +1)
    FACTORY_OPTION_A_X_AXIAL: Object.freeze({
        name: 'FACTORY_OPTION_A_X_AXIAL',
        unitScale: 0.001,
        rotMat3: Object.freeze([0, 0, 1,  0, 1, 0,  -1, 0, 0]),
        originOffsetM: Object.freeze([0, 0, 0]),
    }),
});

export class CoordAdapter {
    constructor(presetOrCfg = COORD_PRESETS.ENGINE_NATIVE) {
        const cfg = (typeof presetOrCfg === 'string')
            ? (COORD_PRESETS[presetOrCfg] || COORD_PRESETS.ENGINE_NATIVE)
            : (presetOrCfg || COORD_PRESETS.ENGINE_NATIVE);
        this.name = cfg.name || 'CUSTOM';
        this.unitScale = (typeof cfg.unitScale === 'number' && cfg.unitScale > 0) ? cfg.unitScale : 1.0;
        this.invUnitScale = 1.0 / this.unitScale;
        const r = cfg.rotMat3 || [1, 0, 0, 0, 1, 0, 0, 0, 1];
        this.R = new Float64Array(r);
        // R is orthonormal -> inverse is transpose
        this.RT = new Float64Array([
            r[0], r[3], r[6],
            r[1], r[4], r[7],
            r[2], r[5], r[8],
        ]);
        const o = cfg.originOffsetM || [0, 0, 0];
        this.originOffsetM = new Float64Array([o[0] || 0, o[1] || 0, o[2] || 0]);
    }

    // Check orthogonality & right-handedness (det == +1)
    determinant() {
        const r = this.R;
        return r[0] * (r[4] * r[8] - r[5] * r[7])
             - r[1] * (r[3] * r[8] - r[5] * r[6])
             + r[2] * (r[3] * r[7] - r[4] * r[6]);
    }

    // p_eng = R * (unitScale * p_cad) + originOffsetM
    cadPointToEngine(x, y, z, out) {
        const sx = x * this.unitScale;
        const sy = y * this.unitScale;
        const sz = z * this.unitScale;
        const r = this.R;
        const o = this.originOffsetM;
        out[0] = r[0] * sx + r[1] * sy + r[2] * sz + o[0];
        out[1] = r[3] * sx + r[4] * sy + r[5] * sz + o[1];
        out[2] = r[6] * sx + r[7] * sy + r[8] * sz + o[2];
        return out;
    }

    // p_cad = invUnitScale * (R^T * (p_eng - originOffsetM))
    enginePointToCad(x, y, z, out) {
        const o = this.originOffsetM;
        const dx = x - o[0];
        const dy = y - o[1];
        const dz = z - o[2];
        const rt = this.RT;
        const s = this.invUnitScale;
        out[0] = (rt[0] * dx + rt[1] * dy + rt[2] * dz) * s;
        out[1] = (rt[3] * dx + rt[4] * dy + rt[5] * dz) * s;
        out[2] = (rt[6] * dx + rt[7] * dy + rt[8] * dz) * s;
        return out;
    }

    // Build column-major 4x4 matrix (Three.js Matrix4.fromArray format) for M_cad2eng
    toMatrix4Elements(out16) {
        const r = this.R;
        const s = this.unitScale;
        const o = this.originOffsetM;
        // Column 0
        out16[0] = r[0] * s; out16[1] = r[3] * s; out16[2] = r[6] * s; out16[3] = 0;
        // Column 1
        out16[4] = r[1] * s; out16[5] = r[4] * s; out16[6] = r[7] * s; out16[7] = 0;
        // Column 2
        out16[8] = r[2] * s; out16[9] = r[5] * s; out16[10] = r[8] * s; out16[11] = 0;
        // Column 3
        out16[12] = o[0];    out16[13] = o[1];    out16[14] = o[2];    out16[15] = 1;
        return out16;
    }
}

// Shared zero-allocation exhaust/manifold blackbody ramp (returns emissiveIntensity)
export function computeExhaustBlackbody(tempK, outRgb) {
    const T = Number.isFinite(tempK) ? tempK : 300.0;
    if (T < 650.0) {
        outRgb[0] = 0.0; outRgb[1] = 0.0; outRgb[2] = 0.0;
        return 0.0;
    } else if (T < 800.0) {
        const u = (T - 650.0) / 150.0;
        outRgb[0] = 0.45 * u; outRgb[1] = 0.03 * u; outRgb[2] = 0.005 * u;
        return 0.7 * u;
    } else if (T < 1050.0) {
        const u = (T - 800.0) / 250.0;
        outRgb[0] = 0.45 + 0.55 * u;
        outRgb[1] = 0.03 + 0.31 * u;
        outRgb[2] = 0.005 + 0.035 * u;
        return 0.7 + 1.35 * u;
    } else {
        const u = Math.min(1.0, (T - 1050.0) / 250.0);
        outRgb[0] = 1.0;
        outRgb[1] = 0.34 + 0.28 * u;
        outRgb[2] = 0.04 + 0.10 * u;
        return 2.05 + 0.65 * u;
    }
}

export class PhysicsPoseMapper {
    constructor() {
        // Engine geometry spec (populated from Physics Core bridge)
        this.nCyl = 4;
        this.boreM = 0.086;
        this.strokeM = 0.086;
        this.crankRM = 0.043;
        this.conrodLM = 0.143;
        this.sTdcM = 0.186;
        this.ePinM = 0.0;
        this.cr = 10.5;
        this.poseStride = 6;

        this.bankAngle = new Float64Array(MAX_CYL);
        this.pinPhase = new Float64Array(MAX_CYL);
        this.zPos = new Float64Array(MAX_CYL);
        this.fireOffset = new Float64Array(MAX_CYL);
        this.bankCos = new Float64Array(MAX_CYL);
        this.bankSin = new Float64Array(MAX_CYL);

        // Rest pose at theta = 0 (used by AutoCAD virtual-pivot rig binder)
        this.restPistonY = new Float64Array(MAX_CYL);
        this.restRodAngleZ = new Float64Array(MAX_CYL);

        // Global mechanical pose scalars (no objects allocated per frame)
        this.thetaCrank = 0.0;
        this.crankRotZ = 0.0;
        this.camRotZ = 0.0;
        this.flywheelRotZ = 0.0;
        this.idlerRotZ = 0.0;
        this.acPulleyRotZ = 0.0;
        this.acClutchRotZ = 0.0;
        this.acClutchAxialZ = 0.0;
        this.turboRotZ = 0.0;
        this.beltOffsetU = 0.0;

        // Global dynamic & thermal channels
        this.rpm = 0.0;
        this.turboRpm = 0.0;
        this.mapPa = 101325.0;
        this.pBoostPa = 101325.0;
        this.crankTorqueNm = 0.0;
        this.mountY = 0.0;
        this.mountRollZ = 0.0;
        this.mountX = 0.0;
        this.mountZ = 0.0;
        this.mountPitchX = 0.0;
        this.mountYawY = 0.0;
        this.dcgX = 0.0;
        this.dcgY = 0.0;
        this.dcgZ = 0.0;
        this.balRotL = 0.0;
        this.balRotR = 0.0;
        this.vibRmsMs2 = 0.0;
        this.balMode = 0;
        this.balActive = 0;
        this.hasC99Bm = false;
        this.tBlockK = 358.15;
        this.tHeadK = 358.15;
        this.tCoolantK = 358.15;
        this.tOilK = 358.15;
        this.exhTempK = 350.0;
        this.opacityPct = 0.0;
        this.acEngaged = 0;
        this.knockFlag = 0;
        this.milOn = 0;
        this.limpHome = 0;
        this.flags = 0;
        this.maxClosureErrM = 0.0;

        // Per-cylinder kinematic & physical channels (SoA TypedArrays)
        this.pistonY = new Float64Array(MAX_CYL);
        this.rodAngleZ = new Float64Array(MAX_CYL);
        this.valveInLift = new Float64Array(MAX_CYL);
        this.valveExLift = new Float64Array(MAX_CYL);
        this.pCylBar = new Float64Array(MAX_CYL);
        this.tCylK = new Float64Array(MAX_CYL);
        this.sparkOn = new Uint8Array(MAX_CYL);
        this.injOn = new Uint8Array(MAX_CYL);
        this.runnerInPa = new Float64Array(MAX_CYL);
        this.runnerExPa = new Float64Array(MAX_CYL);

        // Derived bank-local & Engine-Frame joint positions + closure residual
        this.crankPinLocalX = new Float64Array(MAX_CYL);
        this.crankPinLocalY = new Float64Array(MAX_CYL);
        this.crankPinWorldX = new Float64Array(MAX_CYL);
        this.crankPinWorldY = new Float64Array(MAX_CYL);
        this.crankPinWorldZ = new Float64Array(MAX_CYL);
        this.wristPinWorldX = new Float64Array(MAX_CYL);
        this.wristPinWorldY = new Float64Array(MAX_CYL);
        this.wristPinWorldZ = new Float64Array(MAX_CYL);
        this.closureErrM = new Float64Array(MAX_CYL);

        // 1D Euler cell-by-cell runner wave buffers & pre-allocated 32x32 RGBA DataTexture LUT
        this.runnerCellCount = 0;
        this.runnerCellStride = MAX_RUNNER_CELLS;
        this.runnerInCells = new Float32Array(MAX_CYL * MAX_RUNNER_CELLS);
        this.runnerExCells = new Float32Array(MAX_CYL * MAX_RUNNER_CELLS);
        this.runnerInCells.fill(101325.0);
        this.runnerExCells.fill(101325.0);
        this.waveRgba = new Uint8Array(WAVE_TEX_W * WAVE_TEX_H * 4);
        this.waveIntakeScalePa = 25000.0;
        this.waveExhaustScalePa = 140000.0;
        this.maxRunnerInSpreadPa = 0.0;
        this.maxRunnerExSpreadPa = 0.0;
    }

    // Call once after wasm_sim_init / wasm_cl_init (or layout switch)
    configureFromBridge(bridge) {
        const n = Math.max(1, Math.min(MAX_CYL, bridge._wasm_get_n_cyl() | 0));
        this.nCyl = n;
        this.boreM = bridge._wasm_get_geom_bore();
        this.strokeM = bridge._wasm_get_geom_stroke();
        this.crankRM = 0.5 * this.strokeM;
        this.conrodLM = bridge._wasm_get_geom_conrod();
        this.sTdcM = bridge._wasm_get_geom_s_tdc();
        this.ePinM = bridge._wasm_get_geom_e_pin();
        this.cr = bridge._wasm_get_geom_cr();
        this.poseStride = bridge._wasm_get_pose_stride ? (bridge._wasm_get_pose_stride() | 0) : 6;
        if (this.poseStride < 6) this.poseStride = 6;

        const r = this.crankRM;
        const L = this.conrodLM;
        const e = this.ePinM;

        for (let k = 0; k < n; k++) {
            const bank = bridge._wasm_get_cyl_bank_angle(k);
            const pin = bridge._wasm_get_cyl_pin_phase(k);
            const z = bridge._wasm_get_cyl_z_pos(k);
            const fire = bridge._wasm_get_cyl_fire_offset(k);
            this.bankAngle[k] = bank;
            this.pinPhase[k] = pin;
            this.zPos[k] = z;
            this.fireOffset[k] = fire;
            this.bankCos[k] = Math.cos(bank);
            this.bankSin[k] = Math.sin(bank);

            // Analytical theta=0 rest pose in bank-local frame
            const th0 = pin - bank;
            const dx0 = r * Math.sin(th0) - e;
            const rad0 = Math.max(1e-12, L * L - dx0 * dx0);
            this.restPistonY[k] = r * Math.cos(th0) + Math.sqrt(rad0);
            const sPhi0 = Math.max(-1.0, Math.min(1.0, dx0 / L));
            this.restRodAngleZ[k] = Math.asin(sPhi0);
        }
        return this;
    }

    // Zero-allocation per-frame update from WASM or Native WS bridge
    updateFromBridge(bridge, poseView, dt = 0.016) {
        if (!bridge || !poseView) return this;
        const n = this.nCyl;
        const stride = this.poseStride;
        const p5c = bridge._wasm_get_active_mode ? (bridge._wasm_get_active_mode() === 1) : false;

        const theta = poseView[0];
        const rpm = bridge._wasm_get_rpm();
        const turboRpm = bridge._wasm_get_turbo_rpm();
        const flags = bridge._wasm_get_flags() >>> 0;

        this.thetaCrank = theta;
        this.crankRotZ = -theta;
        this.flywheelRotZ = -theta;
        this.camRotZ = -0.5 * theta;
        this.idlerRotZ = -theta * (0.036 / 0.025);
        this.acPulleyRotZ = -theta * 1.2;
        this.beltOffsetU = (theta * 0.22) % 1.0;

        const acEng = (p5c && bridge._wasm_cl_get_ac_engaged) ? (bridge._wasm_cl_get_ac_engaged() === 1 ? 1 : 0) : 0;
        this.acEngaged = acEng;
        if (acEng) {
            this.acClutchRotZ = -theta * 1.2;
            this.acClutchAxialZ += (-0.0028 - this.acClutchAxialZ) * 0.35;
        } else {
            this.acClutchAxialZ += (0.0 - this.acClutchAxialZ) * 0.25;
        }

        const dtClamped = dt > 0.05 ? 0.05 : (dt < 0 ? 0 : dt);
        this.turboRotZ -= (turboRpm * Math.PI / 30.0) * dtClamped * 0.08;

        this.rpm = rpm;
        this.turboRpm = turboRpm;
        this.mapPa = bridge._wasm_get_map_pa();
        this.pBoostPa = bridge._wasm_get_p_boost_pa ? bridge._wasm_get_p_boost_pa() : this.mapPa;
        this.flags = flags;
        this.milOn = bridge._wasm_get_mil ? (bridge._wasm_get_mil() | 0) : 0;
        this.limpHome = bridge._wasm_get_limp_home ? (bridge._wasm_get_limp_home() | 0) : 0;
        this.tCoolantK = bridge._wasm_get_t_coolant_k ? bridge._wasm_get_t_coolant_k() : 358.15;
        this.tHeadK = bridge._wasm_get_t_head_k ? bridge._wasm_get_t_head_k() : this.tCoolantK;
        this.tBlockK = (p5c && bridge._wasm_cl_get_t_block_k) ? bridge._wasm_cl_get_t_block_k() : this.tCoolantK;
        this.tOilK = (p5c && bridge._wasm_cl_get_t_oil_k) ? bridge._wasm_cl_get_t_oil_k() : this.tCoolantK;
        this.exhTempK = (p5c && bridge._wasm_cl_get_exh_temp_k)
            ? bridge._wasm_cl_get_exh_temp_k()
            : (330.0 + Math.min(760.0, rpm * 0.11 + turboRpm * 0.002));
        this.crankTorqueNm = (p5c && bridge._wasm_cl_get_crank_torque_nm)
            ? bridge._wasm_cl_get_crank_torque_nm()
            : ((bridge._wasm_get_tps() * 140.0) * (rpm > 100 ? 1 : 0));
        this.knockFlag = (p5c && bridge._wasm_cl_get_knock_flag)
            ? (bridge._wasm_cl_get_knock_flag() > 0 ? 1 : 0)
            : ((flags & (1 << 12)) !== 0 ? 1 : 0);
        this.opacityPct = bridge._wasm_get_opacity_pct ? bridge._wasm_get_opacity_pct() : 0.0;

        // Subtle physical engine mount roll reaction from instantaneous torque
        const targetRoll = Math.max(-0.045, Math.min(0.045, -this.crankTorqueNm * 1.4e-4));
        this.mountRollZ += (targetRoll - this.mountRollZ) * 0.25;
        this.mountY = this.knockFlag ? (Math.sin(theta * 17.0) * 0.00035) : 0.0;

        const r = this.crankRM;
        const L = this.conrodLM;
        const e = this.ePinM;
        let maxErr = 0.0;

        for (let k = 0; k < n; k++) {
            const base = k * stride;
            const yP = poseView[base + 1];
            const phi = poseView[base + 2];
            const lIn = poseView[base + 3];
            const lEx = poseView[base + 4];
            const pBar = (p5c && bridge._wasm_cl_get_cyl_p_bar)
                ? bridge._wasm_cl_get_cyl_p_bar(k)
                : (poseView[base + 5] * 1e-5);
            const tK = (p5c && bridge._wasm_cl_get_cyl_t_k)
                ? bridge._wasm_cl_get_cyl_t_k(k)
                : (320.0 + pBar * 36.0);

            this.pistonY[k] = yP;
            this.rodAngleZ[k] = phi;
            this.valveInLift[k] = lIn;
            this.valveExLift[k] = lEx;
            this.pCylBar[k] = pBar;
            this.tCylK[k] = tK;
            this.sparkOn[k] = (p5c && bridge._wasm_cl_get_cyl_spark)
                ? (bridge._wasm_cl_get_cyl_spark(k) > 0 ? 1 : 0)
                : (pBar > 22.0 ? 1 : 0);
            this.injOn[k] = (p5c && bridge._wasm_cl_get_cyl_inj)
                ? (bridge._wasm_cl_get_cyl_inj(k) > 0 ? 1 : 0)
                : (lIn > 0.002 && rpm > 40 ? 1 : 0);
            this.runnerInPa[k] = bridge._wasm_get_runner_in_p ? bridge._wasm_get_runner_in_p(k) : this.mapPa;
            this.runnerExPa[k] = bridge._wasm_get_runner_ex_p ? bridge._wasm_get_runner_ex_p(k) : 101325.0;

            // Exact joint positions & kinematic closure residual verification
            maxErr = this._computeCylJoints(k, theta, yP, phi, maxErr);
        }
        this.maxClosureErrM = maxErr;
        // Read C99 Balancer Shafts, Dynamic CG & 6-DOF Mount State (when active)
        this.hasC99Bm = false;
        if (p5c && bridge.HEAPF32 && bridge._wasm_get_bm_state_ptr && bridge._wasm_get_bm_state_len) {
            if (bridge._wasm_pack_bm_state_f32) bridge._wasm_pack_bm_state_f32();
            const bmLen = bridge._wasm_get_bm_state_len() | 0;
            if (bmLen >= 16) {
                const b = bridge._wasm_get_bm_state_ptr() >>> 2;
                const h = bridge.HEAPF32;
                this.mountX      = h[b + 0];
                this.mountY      = h[b + 1];
                this.mountZ      = h[b + 2];
                this.mountRollZ  = h[b + 3];
                this.mountPitchX = h[b + 4];
                this.mountYawY   = h[b + 5];
                this.dcgX        = h[b + 6];
                this.dcgY        = h[b + 7];
                this.dcgZ        = h[b + 8];
                this.balRotL     = -h[b + 9];
                this.balRotR     = -h[b + 10];
                this.vibRmsMs2   = h[b + 11];
                this.balMode     = h[b + 14] | 0;
                this.balActive   = h[b + 15] > 0.5 ? 1 : 0;
                this.hasC99Bm    = true;
            }
        }
        if (!this.hasC99Bm) {
            this.mountX = 0.0;
            this.mountZ = 0.0;
            this.mountPitchX = 0.0;
            this.mountYawY = 0.0;
            this.dcgX = 0.0;
            this.dcgY = 0.0;
            this.dcgZ = 0.0;
            this.balRotL = 0.0;
            this.balRotR = 0.0;
            this.vibRmsMs2 = 0.0;
            this.balMode = 0;
            this.balActive = 0;
        }
        this._updateRunnerWaveCells(bridge);
        this.packWaveTextureRgba();
        return this;
    }

    _computeCylJoints(k, theta, yP, phi, maxErr) {
        const r = this.crankRM;
        const L = this.conrodLM;
        const e = this.ePinM;

        const thK = theta + this.pinPhase[k] - this.bankAngle[k];
        const cpLx = r * Math.sin(thK);
        const cpLy = r * Math.cos(thK);
        this.crankPinLocalX[k] = cpLx;
        this.crankPinLocalY[k] = cpLy;

        const cb = this.bankCos[k];
        const sb = this.bankSin[k];
        const zK = this.zPos[k];
        this.crankPinWorldX[k] = cpLx * cb + cpLy * sb;
        this.crankPinWorldY[k] = -cpLx * sb + cpLy * cb;
        this.crankPinWorldZ[k] = zK;

        this.wristPinWorldX[k] = e * cb + yP * sb;
        this.wristPinWorldY[k] = -e * sb + yP * cb;
        this.wristPinWorldZ[k] = zK;

        const beLx = e + L * Math.sin(phi);
        const beLy = yP - L * Math.cos(phi);
        const dx = beLx - cpLx;
        const dy = beLy - cpLy;
        const err = Math.sqrt(dx * dx + dy * dy);
        this.closureErrM[k] = err;
        return err > maxErr ? err : maxErr;
    }

    /**
     * Read-only update from Layer 5 interpolated sample produced by PhysicsStateBuffer.
     * Zero per-frame allocations.
     */
    // Zero-alloc Smi-only joint solver & optional exact mid-frame closure (no Float64 args/return)
    _solveAndComputeCylJoints(k, exactMid) {
        const r = this.crankRM;
        const L = this.conrodLM;
        const e = this.ePinM;

        const thK = this.thetaCrank + this.pinPhase[k] - this.bankAngle[k];
        const cpLx = r * Math.sin(thK);
        const cpLy = r * Math.cos(thK);
        this.crankPinLocalX[k] = cpLx;
        this.crankPinLocalY[k] = cpLy;

        let yP, phi, beLx, beLy;
        if (exactMid === 1) {
            const sRaw = (cpLx - e) / L;
            const sinPhi = sRaw > 0.999999 ? 0.999999 : (sRaw < -0.999999 ? -0.999999 : sRaw);
            const cosPhi = Math.sqrt(1.0 - sinPhi * sinPhi);
            phi = Math.asin(sinPhi);
            yP = cpLy + L * cosPhi;
            this.pistonY[k] = yP;
            this.rodAngleZ[k] = phi;
            beLx = e + L * sinPhi;
            beLy = yP - L * cosPhi;
        } else {
            yP = this.pistonY[k];
            phi = this.rodAngleZ[k];
            beLx = e + L * Math.sin(phi);
            beLy = yP - L * Math.cos(phi);
        }

        const cb = this.bankCos[k];
        const sb = this.bankSin[k];
        const zK = this.zPos[k];
        this.crankPinWorldX[k] = cpLx * cb + cpLy * sb;
        this.crankPinWorldY[k] = -cpLx * sb + cpLy * cb;
        this.crankPinWorldZ[k] = zK;

        this.wristPinWorldX[k] = e * cb + yP * sb;
        this.wristPinWorldY[k] = -e * sb + yP * cb;
        this.wristPinWorldZ[k] = zK;

        const dx = beLx - cpLx;
        const dy = beLy - cpLy;
        const err = Math.sqrt(dx * dx + dy * dy);
        this.closureErrM[k] = err;
        if (err > this.maxClosureErrM) this.maxClosureErrM = err;
    }

    updateFromSample(sample, bridge = null, _dt = 0.016) {
        if (!sample || !sample.valid) return this;
        const n = this.nCyl;
        const theta = Number.isFinite(sample.thetaCrank) ? sample.thetaCrank : 0.0;
        const thetaRatio = Number.isFinite(sample.thetaCrankUnwrapped) ? sample.thetaCrankUnwrapped : theta;

        this.thetaCrank = theta;
        this.crankRotZ = -theta;
        this.flywheelRotZ = -(sample.flywheelRad !== undefined ? sample.flywheelRad : theta);
        this.camRotZ = -(sample.camInRad !== undefined ? sample.camInRad : 0.5 * theta);
        this.idlerRotZ = -thetaRatio * (0.036 / 0.025);
        this.acPulleyRotZ = -thetaRatio * 1.2;
        this.beltOffsetU = (thetaRatio * 0.22) % 1.0;

        this.acEngaged = sample.acEngaged | 0;
        if (this.acEngaged) {
            this.acClutchRotZ = -thetaRatio * 1.2;
            this.acClutchAxialZ += (-0.0028 - this.acClutchAxialZ) * 0.35;
        } else {
            this.acClutchAxialZ += (0.0 - this.acClutchAxialZ) * 0.25;
        }

        this.turboRotZ = -(sample.turboRad !== undefined ? sample.turboRad : 0.0);
        this.rpm = sample.rpm;
        this.turboRpm = sample.turboRpm;
        this.mapPa = sample.mapPa;
        this.pBoostPa = sample.pBoostPa;
        this.flags = sample.flags >>> 0;
        this.milOn = sample.milOn | 0;
        this.limpHome = sample.limpHome | 0;
        this.tCoolantK = sample.tCoolantK;
        this.tHeadK = sample.tHeadK;
        this.tBlockK = sample.tBlockK;
        this.tOilK = sample.tOilK;
        this.exhTempK = sample.exhTempK;
        this.crankTorqueNm = sample.crankTorqueNm;
        this.knockFlag = sample.knockFlag | 0;
        this.opacityPct = sample.opacityPct;

        this.hasC99Bm = Boolean(sample.hasC99Bm);
        this.mountX = sample.mountX;
        this.mountY = sample.mountY;
        this.mountZ = sample.mountZ;
        this.mountPitchX = sample.mountPitchX;
        this.mountYawY = sample.mountYawY;
        this.mountRollZ = sample.mountRollZ;
        this.dcgX = sample.dcgX;
        this.dcgY = sample.dcgY;
        this.dcgZ = sample.dcgZ;
        this.balRotL = -(sample.balRotL || 0.0);
        this.balRotR = -(sample.balRotR || 0.0);
        this.vibRmsMs2 = sample.vibRmsMs2;
        this.balMode = sample.balMode | 0;
        this.balActive = sample.balActive | 0;

        const alpha = Number.isFinite(sample.alpha) ? sample.alpha : 1.0;
        const exactMid = (alpha > 1e-9 && alpha < 0.999999999 &&
            this.crankRM > 0.0 && this.conrodLM > this.crankRM) ? 1 : 0;

        this.maxClosureErrM = 0.0;
        for (let k = 0; k < n; k++) {
            this.pistonY[k] = sample.pistonY[k];
            this.rodAngleZ[k] = sample.rodAngleZ[k];
            this.valveInLift[k] = sample.valveInLift[k];
            this.valveExLift[k] = sample.valveExLift[k];
            this.pCylBar[k] = sample.pCylBar[k];
            this.tCylK[k] = sample.tCylK[k];
            this.sparkOn[k] = sample.sparkOn[k];
            this.injOn[k] = sample.injOn[k];
            this.runnerInPa[k] = sample.runnerInPa[k];
            this.runnerExPa[k] = sample.runnerExPa[k];
            this._solveAndComputeCylJoints(k, exactMid);
        }
        if (bridge) {
            this._updateRunnerWaveCells(bridge);
            this.packWaveTextureRgba();
        }
        return this;
    }

    getTempChannelK(channelName) {
        switch (channelName) {
            case 't_block_K':   return this.tBlockK;
            case 't_head_K':    return this.tHeadK;
            case 't_coolant_K': return this.tCoolantK;
            case 't_oil_K':     return this.tOilK;
            case 'exh_temp_K':
            case 'exhTempK':    return this.exhTempK;
            default:            return this.tHeadK;
        }
    }

    updateFromStateBuffer(stateBuffer, alpha = 1.0, bridge = null) {
        if (!stateBuffer) return this;
        const sample = stateBuffer.sampleInterpolated(alpha);
        return this.updateFromSample(sample, bridge);
    }

    _updateRunnerWaveCells(bridge) {
        const n = this.nCyl;
        if (bridge._wasm_pack_runner_cells_f32) bridge._wasm_pack_runner_cells_f32();
        const nc = bridge._wasm_get_runner_cell_count ? (bridge._wasm_get_runner_cell_count() | 0) : 0;
        const st = bridge._wasm_get_runner_cell_stride ? (bridge._wasm_get_runner_cell_stride() | 0) : MAX_RUNNER_CELLS;
        this.runnerCellCount = (nc > 0 && nc <= MAX_RUNNER_CELLS) ? nc : 0;
        this.runnerCellStride = MAX_RUNNER_CELLS;

        let maxInSp = 0.0;
        let maxExSp = 0.0;
        const heap32 = bridge.HEAPF32;

        if (this.runnerCellCount > 0 && heap32 &&
            bridge._wasm_get_runner_in_cells_ptr && bridge._wasm_get_runner_ex_cells_ptr) {
            const inBase = bridge._wasm_get_runner_in_cells_ptr() >>> 2;
            const exBase = bridge._wasm_get_runner_ex_cells_ptr() >>> 2;
            const nCells = this.runnerCellCount;
            for (let k = 0; k < n; k++) {
                const dstRow = k * MAX_RUNNER_CELLS;
                const srcRow = k * st;
                let inMin = 1e12, inMax = -1e12;
                let exMin = 1e12, exMax = -1e12;
                for (let c = 0; c < nCells; c++) {
                    const pIn = heap32[inBase + srcRow + c];
                    const pEx = heap32[exBase + srcRow + c];
                    this.runnerInCells[dstRow + c] = pIn;
                    this.runnerExCells[dstRow + c] = pEx;
                    if (pIn < inMin) inMin = pIn;
                    if (pIn > inMax) inMax = pIn;
                    if (pEx < exMin) exMin = pEx;
                    if (pEx > exMax) exMax = pEx;
                }
                if (inMax - inMin > maxInSp) maxInSp = inMax - inMin;
                if (exMax - exMin > maxExSp) maxExSp = exMax - exMin;
            }
        } else {
            // Graceful fallback when 1D Euler is disabled: uniform scalar runner pressures
            for (let k = 0; k < n; k++) {
                const dstRow = k * MAX_RUNNER_CELLS;
                const pIn = this.runnerInPa[k];
                const pEx = this.runnerExPa[k];
                this.runnerInCells[dstRow] = pIn;
                this.runnerExCells[dstRow] = pEx;
            }
        }
        this.maxRunnerInSpreadPa = maxInSp;
        this.maxRunnerExSpreadPa = maxExSp;
    }

    // Fill pre-allocated 32x32 RGBA8 texture (rows 0..15 intake, rows 16..31 exhaust)
    packWaveTextureRgba() {
        const rgba = this.waveRgba;
        const n = this.nCyl;
        const nCells = this.runnerCellCount > 0 ? this.runnerCellCount : 1;
        const mapPa = this.mapPa;
        const invIn = 1.0 / (this.waveIntakeScalePa > 100.0 ? this.waveIntakeScalePa : 25000.0);
        const invEx = 1.0 / (this.waveExhaustScalePa > 1000.0 ? this.waveExhaustScalePa : 140000.0);

        for (let k = 0; k < n; k++) {
            const srcRow = k * MAX_RUNNER_CELLS;
            const inTexRow = k * WAVE_TEX_W * 4;
            const exTexRow = (MAX_CYL + k) * WAVE_TEX_W * 4;

            for (let c = 0; c < nCells; c++) {
                // Intake colormap: rarefaction (deep blue) -> neutral (teal) -> Helmholtz crest (bright cyan/white)
                const qIn = Math.max(-1.0, Math.min(1.0, (this.runnerInCells[srcRow + c] - mapPa) * invIn));
                let rI, gI, bI, aI;
                if (qIn < 0.0) {
                    const t = -qIn; // 0..1 suction trough
                    rI = 30 * (1.0 - t) + 10 * t;
                    gI = 58 * (1.0 - t) + 95 * t;
                    bI = 76 * (1.0 - t) + 230 * t;
                    aI = 55 + 165 * t;
                } else {
                    const t = qIn;  // 0..1 ramming crest
                    rI = 30 * (1.0 - t) + 215 * t;
                    gI = 58 * (1.0 - t) + 240 * t;
                    bI = 76 * (1.0 - t) + 255 * t;
                    aI = 55 + 200 * t;
                }
                const oIn = inTexRow + c * 4;
                rgba[oIn + 0] = rI | 0;
                rgba[oIn + 1] = gI | 0;
                rgba[oIn + 2] = bI | 0;
                rgba[oIn + 3] = aI | 0;

                // Exhaust colormap: ambient ember -> blowdown orange -> bright gold/white shock front
                const qEx = Math.max(0.0, Math.min(1.0, (this.runnerExCells[srcRow + c] - 101325.0) * invEx));
                let rE, gE, bE;
                if (qEx < 0.5) {
                    const t = qEx * 2.0;
                    rE = 42 + (249 - 42) * t;
                    gE = 15 + (115 - 15) * t;
                    bE = 8  + (22  - 8)  * t;
                } else {
                    const t = (qEx - 0.5) * 2.0;
                    rE = 249 + (254 - 249) * t;
                    gE = 115 + (245 - 115) * t;
                    bE = 22  + (180 - 22)  * t;
                }
                const aE = 45 + 210 * qEx;
                const oEx = exTexRow + c * 4;
                rgba[oEx + 0] = rE | 0;
                rgba[oEx + 1] = gE | 0;
                rgba[oEx + 2] = bE | 0;
                rgba[oEx + 3] = aE | 0;
            }
        }
        return rgba;
    }
}
