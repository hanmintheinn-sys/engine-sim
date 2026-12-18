/**
 * Layer 5 Canonical Physics State Buffer & Wrap-Safe [0, 4*pi) Interpolator (DR-004)
 * Zero-dependency ES module. Pre-allocated TypedArrays for zero hot-path allocations.
 * Read-only consumer view over WASM / Native WebSocket C99 physics snapshots.
 */

export const TWO_PI = 2.0 * Math.PI;
export const FOUR_PI = 4.0 * Math.PI;
export const STATE_MAX_CYL = 16;
export const STATE_DEFAULT_POSE_STRIDE = 8;
export const SIM_EVENT_RING_CAP = 64;
export const SIM_EVENT_BYTE_STRIDE = 32;

export const SIM_EVT = Object.freeze({
    NONE: 0,
    DTC_TRANS: 1,
    SYNC_TRANS: 2,
    KNOCK_ONSET: 3,
    CFL_SAT: 4,
    REV_LIMITER: 5,
    ENGINE_STALL: 6,
    OVERHEAT: 7,
    OIL_PRESS_LOW: 8,
    MIL_LIMP: 9,
    PROFILE_APPLIED: 10,
});

export const SIM_EVT_NAMES = Object.freeze({
    0: 'NONE',
    1: 'DTC_TRANS',
    2: 'SYNC_TRANS',
    3: 'KNOCK_ONSET',
    4: 'CFL_SAT',
    5: 'REV_LIMITER',
    6: 'ENGINE_STALL',
    7: 'OVERHEAT',
    8: 'OIL_PRESS_LOW',
    9: 'MIL_LIMP',
    10: 'PROFILE_APPLIED',
});

export function clamp01(alpha) {
    if (!Number.isFinite(alpha)) return 1.0;
    if (alpha <= 0.0) return 0.0;
    if (alpha >= 1.0) return 1.0;
    return alpha;
}

export function wrapAngle(angleRad, period = FOUR_PI) {
    if (!Number.isFinite(angleRad) || !Number.isFinite(period) || period <= 0.0) {
        return 0.0;
    }
    let w = angleRad % period;
    if (w < 0.0) w += period;
    if (w >= period) w -= period;
    return w;
}

/**
 * Wrap-safe angular interpolation over [0, period) (e.g. [0, 4*pi) 4-stroke crank/cam,
 * [0, 2*pi) balancer/flywheel/turbo).
 * When expectedDeltaRad is provided for unwrapped C99 streams that traverse > period/2
 * in one multi-tick frame (e.g. high-RPM 60 Hz frame), follows continuous motion cleanly
 * without shortest-arc aliasing; across [0, period) wrap seams (e.g. 4*pi -> 0), uses
 * shortest signed modular arc with zero backward jump.
 */
export function interpAngleWrapSafe(aRad, bRad, alpha, period = FOUR_PI, expectedDeltaRad = null) {
    if (!Number.isFinite(aRad) || !Number.isFinite(bRad) || !Number.isFinite(period) || period <= 0.0) {
        return 0.0;
    }
    const t = clamp01(alpha);
    if (expectedDeltaRad !== null && Number.isFinite(expectedDeltaRad)) {
        const rawDiff = bRad - aRad;
        if (Math.abs(rawDiff - expectedDeltaRad) < 0.5 * period) {
            return wrapAngle(aRad + t * rawDiff, period);
        }
    }
    const half = 0.5 * period;
    let diff = (bRad - aRad) % period;
    diff = (diff + half) % period;
    if (diff < 0.0) diff += period;
    diff -= half;
    return wrapAngle(aRad + t * diff, period);
}

function allocSnapshotFrame() {
    const pIn = new Float64Array(STATE_MAX_CYL);
    const pEx = new Float64Array(STATE_MAX_CYL);
    const pCyl = new Float64Array(STATE_MAX_CYL);
    const tCyl = new Float64Array(STATE_MAX_CYL);
    pIn.fill(101325.0);
    pEx.fill(101325.0);
    pCyl.fill(1.0);
    tCyl.fill(300.0);
    return {
        valid: false,
        tickU64: 0n,
        tickLo: 0,
        tickHi: 0,
        simTimeS: 0.0,
        nCyl: 4,
        poseStride: STATE_DEFAULT_POSE_STRIDE,
        thetaCrank: 0.0,
        thetaCrankRaw: 0.0,
        camAngle: 0.0,
        camInRad: 0.0,
        camExRad: 0.0,
        flywheelRad: 0.0,
        turboRad: 0.0,
        balRotL: 0.0,
        balRotR: 0.0,
        rpm: 0.0,
        turboRpm: 0.0,
        mapPa: 101325.0,
        pBoostPa: 101325.0,
        crankTorqueNm: 0.0,
        tCoolantK: 358.15,
        tHeadK: 358.15,
        tBlockK: 358.15,
        tOilK: 358.15,
        exhTempK: 350.0,
        opacityPct: 0.0,
        acEngaged: 0,
        knockFlag: 0,
        milOn: 0,
        limpHome: 0,
        flags: 0,
        syncState: 0,
        mountX: 0.0,
        mountY: 0.0,
        mountZ: 0.0,
        mountPitchX: 0.0,
        mountYawY: 0.0,
        mountRollZ: 0.0,
        dcgX: 0.0,
        dcgY: 0.0,
        dcgZ: 0.0,
        vibRmsMs2: 0.0,
        balMode: 0,
        balActive: 0,
        hasC99Bm: false,
        pistonY: new Float64Array(STATE_MAX_CYL),
        rodAngleZ: new Float64Array(STATE_MAX_CYL),
        valveInLift: new Float64Array(STATE_MAX_CYL),
        valveExLift: new Float64Array(STATE_MAX_CYL),
        pCylBar: pCyl,
        tCylK: tCyl,
        fxPinN: new Float64Array(STATE_MAX_CYL),
        fyPinN: new Float64Array(STATE_MAX_CYL),
        runnerInPa: pIn,
        runnerExPa: pEx,
        sparkOn: new Uint8Array(STATE_MAX_CYL),
        injOn: new Uint8Array(STATE_MAX_CYL),
    };
}

function resetFrame(f) {
    f.valid = false;
    f.tickU64 = 0n;
    f.tickLo = 0;
    f.tickHi = 0;
    f.simTimeS = 0.0;
    f.thetaCrank = 0.0;
    f.thetaCrankRaw = 0.0;
    f.camAngle = 0.0;
    f.camInRad = 0.0;
    f.camExRad = 0.0;
    f.flywheelRad = 0.0;
    f.turboRad = 0.0;
    f.balRotL = 0.0;
    f.balRotR = 0.0;
    f.rpm = 0.0;
    f.turboRpm = 0.0;
    f.mapPa = 101325.0;
    f.pBoostPa = 101325.0;
    f.crankTorqueNm = 0.0;
    f.tCoolantK = 358.15;
    f.tHeadK = 358.15;
    f.tBlockK = 358.15;
    f.tOilK = 358.15;
    f.exhTempK = 350.0;
    f.opacityPct = 0.0;
    f.acEngaged = 0;
    f.knockFlag = 0;
    f.milOn = 0;
    f.limpHome = 0;
    f.flags = 0;
    f.syncState = 0;
    f.mountX = 0.0;
    f.mountY = 0.0;
    f.mountZ = 0.0;
    f.mountPitchX = 0.0;
    f.mountYawY = 0.0;
    f.mountRollZ = 0.0;
    f.dcgX = 0.0;
    f.dcgY = 0.0;
    f.dcgZ = 0.0;
    f.vibRmsMs2 = 0.0;
    f.balMode = 0;
    f.balActive = 0;
    f.hasC99Bm = false;
    f.pistonY.fill(0.0);
    f.rodAngleZ.fill(0.0);
    f.valveInLift.fill(0.0);
    f.valveExLift.fill(0.0);
    f.pCylBar.fill(1.0);
    f.tCylK.fill(300.0);
    f.fxPinN.fill(0.0);
    f.fyPinN.fill(0.0);
    f.runnerInPa.fill(101325.0);
    f.runnerExPa.fill(101325.0);
    f.sparkOn.fill(0);
    f.injOn.fill(0);
}

function copyFrame(dst, src) {
    dst.valid = src.valid;
    dst.tickU64 = src.tickU64;
    dst.tickLo = src.tickLo;
    dst.tickHi = src.tickHi;
    dst.simTimeS = src.simTimeS;
    dst.nCyl = src.nCyl;
    dst.poseStride = src.poseStride;
    dst.thetaCrank = src.thetaCrank;
    dst.thetaCrankRaw = src.thetaCrankRaw;
    dst.camAngle = src.camAngle;
    dst.camInRad = src.camInRad;
    dst.camExRad = src.camExRad;
    dst.flywheelRad = src.flywheelRad;
    dst.turboRad = src.turboRad;
    dst.balRotL = src.balRotL;
    dst.balRotR = src.balRotR;
    dst.rpm = src.rpm;
    dst.turboRpm = src.turboRpm;
    dst.mapPa = src.mapPa;
    dst.pBoostPa = src.pBoostPa;
    dst.crankTorqueNm = src.crankTorqueNm;
    dst.tCoolantK = src.tCoolantK;
    dst.tHeadK = src.tHeadK;
    dst.tBlockK = src.tBlockK;
    dst.tOilK = src.tOilK;
    dst.exhTempK = src.exhTempK;
    dst.opacityPct = src.opacityPct;
    dst.acEngaged = src.acEngaged;
    dst.knockFlag = src.knockFlag;
    dst.milOn = src.milOn;
    dst.limpHome = src.limpHome;
    dst.flags = src.flags;
    dst.syncState = src.syncState;
    dst.mountX = src.mountX;
    dst.mountY = src.mountY;
    dst.mountZ = src.mountZ;
    dst.mountPitchX = src.mountPitchX;
    dst.mountYawY = src.mountYawY;
    dst.mountRollZ = src.mountRollZ;
    dst.dcgX = src.dcgX;
    dst.dcgY = src.dcgY;
    dst.dcgZ = src.dcgZ;
    dst.vibRmsMs2 = src.vibRmsMs2;
    dst.balMode = src.balMode;
    dst.balActive = src.balActive;
    dst.hasC99Bm = src.hasC99Bm;
    dst.pistonY.set(src.pistonY);
    dst.rodAngleZ.set(src.rodAngleZ);
    dst.valveInLift.set(src.valveInLift);
    dst.valveExLift.set(src.valveExLift);
    dst.pCylBar.set(src.pCylBar);
    dst.tCylK.set(src.tCylK);
    dst.fxPinN.set(src.fxPinN);
    dst.fyPinN.set(src.fyPinN);
    dst.runnerInPa.set(src.runnerInPa);
    dst.runnerExPa.set(src.runnerExPa);
    dst.sparkOn.set(src.sparkOn);
    dst.injOn.set(src.injOn);
}

function toTickU64(snap) {
    if (typeof snap.tickU64 === 'bigint') return snap.tickU64;
    if (snap.tickHi !== undefined && snap.tickLo !== undefined) {
        return (BigInt(snap.tickHi >>> 0) << 32n) | BigInt(snap.tickLo >>> 0);
    }
    if (typeof snap.tick === 'bigint') return snap.tick;
    if (Number.isFinite(snap.tick) && snap.tick >= 0) return BigInt(Math.trunc(snap.tick));
    if (Number.isFinite(snap.tickU64) && snap.tickU64 >= 0) return BigInt(Math.trunc(snap.tickU64));
    return null;
}

export class PhysicsStateBuffer {
    constructor() {
        this.prev = allocSnapshotFrame();
        this.curr = allocSnapshotFrame();
        this._out = allocSnapshotFrame();
        this._out.alpha = 1.0;
        this._out.thetaCrankUnwrapped = 0.0;

        this.monotonicRejectCount = 0;
        this.unitRejectCount = 0;
        this.lastRejectReason = '';
        this._turboAccumRad = 0.0;

        // Pre-allocated read-only SimEvent ring & subscriber callbacks
        this._eventPool = new Array(SIM_EVENT_RING_CAP);
        for (let i = 0; i < SIM_EVENT_RING_CAP; i++) {
            this._eventPool[i] = {
                tickU64: 0n,
                simTimeS: 0.0,
                type: 0,
                typeName: 'NONE',
                code: 0,
                flags: 0,
                value: 0.0,
            };
        }
        this._eventCount = 0;
        this._eventTotalCount = 0;
        this._eventListeners = [];
    }

    reset() {
        resetFrame(this.prev);
        resetFrame(this.curr);
        resetFrame(this._out);
        this._out.alpha = 1.0;
        this._out.thetaCrankUnwrapped = 0.0;
        this._turboAccumRad = 0.0;
        this._eventCount = 0;
    }

    subscribeEvents(listener) {
        if (typeof listener !== 'function') return () => {};
        if (!this._eventListeners.includes(listener)) {
            this._eventListeners.push(listener);
        }
        return () => {
            const idx = this._eventListeners.indexOf(listener);
            if (idx >= 0) this._eventListeners.splice(idx, 1);
        };
    }

    getLatestEvents(outArr = null) {
        if (outArr) {
            outArr.length = 0;
            for (let i = 0; i < this._eventCount; i++) outArr.push(this._eventPool[i]);
            return outArr;
        }
        return this._eventPool.slice(0, this._eventCount);
    }

    get eventCount() {
        return this._eventCount;
    }

    get totalEventCount() {
        return this._eventTotalCount;
    }

    _pushEventObj(tickU64, simTimeS, type, code, flags, value) {
        const idx = this._eventCount < SIM_EVENT_RING_CAP ? this._eventCount : (SIM_EVENT_RING_CAP - 1);
        if (this._eventCount < SIM_EVENT_RING_CAP) {
            this._eventCount++;
        } else {
            for (let i = 1; i < SIM_EVENT_RING_CAP; i++) {
                const a = this._eventPool[i - 1];
                const b = this._eventPool[i];
                a.tickU64 = b.tickU64;
                a.simTimeS = b.simTimeS;
                a.type = b.type;
                a.typeName = b.typeName;
                a.code = b.code;
                a.flags = b.flags;
                a.value = b.value;
            }
        }
        const ev = this._eventPool[idx];
        ev.tickU64 = tickU64;
        ev.simTimeS = Number.isFinite(simTimeS) ? simTimeS : 0.0;
        ev.type = type | 0;
        ev.typeName = SIM_EVT_NAMES[ev.type] || 'UNKNOWN';
        ev.code = code | 0;
        ev.flags = flags >>> 0;
        ev.value = Number.isFinite(value) ? value : 0.0;
        this._eventTotalCount++;
        for (let i = 0; i < this._eventListeners.length; i++) {
            this._eventListeners[i](ev);
        }
    }

    /**
     * Validate and push a structured Layer 5 snapshot (used by tests and offline callers).
     * Rejects non-finite SI values or non-monotonic (tickU64, simTimeS) progression.
     */
    pushSnapshot(snap) {
        if (!snap || typeof snap !== 'object') {
            this.unitRejectCount++;
            this.lastRejectReason = 'null_snapshot';
            return false;
        }
        const tickU64 = toTickU64(snap);
        const simTimeS = Number(snap.simTimeS);
        const thetaRaw = Number(snap.thetaCrank ?? 0.0);
        if (tickU64 === null || tickU64 < 0n) {
            this.unitRejectCount++;
            this.lastRejectReason = 'invalid_tick_u64';
            return false;
        }
        if (!Number.isFinite(simTimeS) || simTimeS < 0.0 || !Number.isFinite(thetaRaw)) {
            this.unitRejectCount++;
            this.lastRejectReason = 'non_finite_time_or_theta';
            return false;
        }

        const nCyl = Math.max(1, Math.min(STATE_MAX_CYL, (snap.nCyl ?? this.curr.nCyl ?? 4) | 0));
        if (snap.pistonY) {
            for (let k = 0; k < nCyl; k++) {
                const yp = snap.pistonY[k];
                if (!Number.isFinite(yp) || Math.abs(yp) > 2.0) {
                    this.unitRejectCount++;
                    this.lastRejectReason = 'invalid_pistonY_m';
                    return false;
                }
            }
        }
        if (snap.valveInLift) {
            for (let k = 0; k < nCyl; k++) {
                const lv = snap.valveInLift[k];
                if (!Number.isFinite(lv) || lv < -0.02 || lv > 0.10) {
                    this.unitRejectCount++;
                    this.lastRejectReason = 'invalid_valveLift_m';
                    return false;
                }
            }
        }
        const mx = Number(snap.mountX ?? 0.0);
        const my = Number(snap.mountY ?? 0.0);
        const mz = Number(snap.mountZ ?? 0.0);
        if (!Number.isFinite(mx) || !Number.isFinite(my) || !Number.isFinite(mz)) {
            this.unitRejectCount++;
            this.lastRejectReason = 'non_finite_mount';
            return false;
        }

        if (this.curr.valid) {
            if (tickU64 < this.curr.tickU64 || simTimeS < this.curr.simTimeS) {
                this.monotonicRejectCount++;
                this.lastRejectReason = 'non_monotonic_time_or_tick';
                return false;
            }
            copyFrame(this.prev, this.curr);
        }

        const c = this.curr;
        c.valid = true;
        c.tickU64 = tickU64;
        c.tickLo = Number(tickU64 & 0xFFFFFFFFn) >>> 0;
        c.tickHi = Number((tickU64 >> 32n) & 0xFFFFFFFFn) >>> 0;
        c.simTimeS = simTimeS;
        c.nCyl = nCyl;
        c.thetaCrankRaw = thetaRaw;
        c.thetaCrank = wrapAngle(thetaRaw, FOUR_PI);
        c.camInRad = wrapAngle(snap.camInRad !== undefined ? Number(snap.camInRad) : 0.5 * c.thetaCrank, TWO_PI);
        c.camExRad = wrapAngle(snap.camExRad !== undefined ? Number(snap.camExRad) : 0.5 * c.thetaCrank, TWO_PI);
        c.camAngle = c.camInRad;
        c.flywheelRad = wrapAngle(snap.flywheelRad !== undefined ? Number(snap.flywheelRad) : c.thetaCrank, TWO_PI);
        c.turboRad = wrapAngle(snap.turboRad !== undefined ? Number(snap.turboRad) : c.turboRad, TWO_PI);
        c.balRotL = wrapAngle(snap.balRotL !== undefined ? Number(snap.balRotL) : 0.0, TWO_PI);
        c.balRotR = wrapAngle(snap.balRotR !== undefined ? Number(snap.balRotR) : 0.0, TWO_PI);
        c.rpm = Number.isFinite(snap.rpm) ? snap.rpm : 0.0;
        c.turboRpm = Number.isFinite(snap.turboRpm) ? snap.turboRpm : 0.0;
        c.mapPa = Number.isFinite(snap.mapPa) ? snap.mapPa : 101325.0;
        c.pBoostPa = Number.isFinite(snap.pBoostPa) ? snap.pBoostPa : c.mapPa;
        c.crankTorqueNm = Number.isFinite(snap.crankTorqueNm) ? snap.crankTorqueNm : 0.0;
        c.mountX = mx;
        c.mountY = my;
        c.mountZ = mz;
        c.mountPitchX = Number.isFinite(snap.mountPitchX) ? snap.mountPitchX : 0.0;
        c.mountYawY = Number.isFinite(snap.mountYawY) ? snap.mountYawY : 0.0;
        c.mountRollZ = Number.isFinite(snap.mountRollZ) ? snap.mountRollZ : 0.0;
        c.dcgX = Number.isFinite(snap.dcgX) ? snap.dcgX : 0.0;
        c.dcgY = Number.isFinite(snap.dcgY) ? snap.dcgY : 0.0;
        c.dcgZ = Number.isFinite(snap.dcgZ) ? snap.dcgZ : 0.0;
        c.vibRmsMs2 = Number.isFinite(snap.vibRmsMs2) ? snap.vibRmsMs2 : 0.0;
        c.balMode = (snap.balMode ?? 0) | 0;
        c.balActive = (snap.balActive ?? 0) | 0;
        c.hasC99Bm = Boolean(snap.hasC99Bm);
        if (snap.tCoolantK !== undefined) c.tCoolantK = Number(snap.tCoolantK);
        if (snap.tHeadK !== undefined) c.tHeadK = Number(snap.tHeadK);
        if (snap.tBlockK !== undefined) c.tBlockK = Number(snap.tBlockK);
        if (snap.tOilK !== undefined) c.tOilK = Number(snap.tOilK);
        if (snap.exhTempK !== undefined) c.exhTempK = Number(snap.exhTempK);
        if (snap.opacityPct !== undefined) c.opacityPct = Number(snap.opacityPct);
        c.acEngaged = (snap.acEngaged ?? 0) | 0;
        c.knockFlag = (snap.knockFlag ?? 0) | 0;
        c.milOn = (snap.milOn ?? 0) | 0;
        c.limpHome = (snap.limpHome ?? 0) | 0;
        c.flags = (snap.flags ?? 0) >>> 0;

        for (let k = 0; k < nCyl; k++) {
            c.pistonY[k] = snap.pistonY ? snap.pistonY[k] : 0.0;
            c.rodAngleZ[k] = snap.rodAngleZ ? snap.rodAngleZ[k] : 0.0;
            c.valveInLift[k] = snap.valveInLift ? snap.valveInLift[k] : 0.0;
            c.valveExLift[k] = snap.valveExLift ? snap.valveExLift[k] : 0.0;
            if (snap.pCylBar) c.pCylBar[k] = snap.pCylBar[k];
            if (snap.tCylK) c.tCylK[k] = snap.tCylK[k];
            if (snap.sparkOn) c.sparkOn[k] = snap.sparkOn[k] ? 1 : 0;
            if (snap.injOn) c.injOn[k] = snap.injOn[k] ? 1 : 0;
        }

        if (!this.prev.valid) {
            copyFrame(this.prev, this.curr);
        }
        return true;
    }

    /**
     * Zero-allocation ingest of authoritative C99 (prev, curr) snapshots & SimEvent batch
     * from either the WASM module or Native WebSocket bridge.
     */
    ingestFromBridge(bridge, currPoseView, dtRender = 0.016) {
        if (!bridge || !currPoseView) return false;
        const nCyl = Math.max(1, Math.min(STATE_MAX_CYL, bridge._wasm_get_n_cyl ? (bridge._wasm_get_n_cyl() | 0) : 4));
        const stride = Math.max(6, Math.min(16, bridge._wasm_get_pose_stride ? (bridge._wasm_get_pose_stride() | 0) : STATE_DEFAULT_POSE_STRIDE));
        if (currPoseView.length < nCyl * stride) return false;

        const p5c = bridge._wasm_get_active_mode ? (bridge._wasm_get_active_mode() === 1) : false;
        const tCurrS = bridge._wasm_get_t_curr_s ? bridge._wasm_get_t_curr_s() : (bridge._wasm_get_sim_time ? bridge._wasm_get_sim_time() : 0.0);
        const tPrevS = bridge._wasm_get_t_prev_s ? bridge._wasm_get_t_prev_s() : tCurrS;
        const loCurr = bridge._wasm_get_tick_lo ? (bridge._wasm_get_tick_lo() >>> 0) : (bridge._wasm_get_n_steps ? (bridge._wasm_get_n_steps() >>> 0) : 0);
        const hiCurr = bridge._wasm_get_tick_hi ? (bridge._wasm_get_tick_hi() >>> 0) : 0;
        const loPrev = bridge._wasm_get_tick_prev_lo ? (bridge._wasm_get_tick_prev_lo() >>> 0) : loCurr;
        const hiPrev = bridge._wasm_get_tick_prev_hi ? (bridge._wasm_get_tick_prev_hi() >>> 0) : hiCurr;
        const tickCurrU64 = (BigInt(hiCurr) << 32n) | BigInt(loCurr);
        const tickPrevU64 = (BigInt(hiPrev) << 32n) | BigInt(loPrev);

        const currTheta = currPoseView[0];
        if (!Number.isFinite(tCurrS) || !Number.isFinite(tPrevS) || !Number.isFinite(currTheta)) {
            this.unitRejectCount++;
            this.lastRejectReason = 'bridge_non_finite';
            return false;
        }
        if (tCurrS < 0.0 || tPrevS < 0.0 || tPrevS > tCurrS) {
            this.monotonicRejectCount++;
            this.lastRejectReason = 'bridge_time_order';
            return false;
        }
        if (this.curr.valid && (tickCurrU64 < this.curr.tickU64 || tCurrS < this.curr.simTimeS)) {
            this.monotonicRejectCount++;
            this.lastRejectReason = 'bridge_non_monotonic';
            return false;
        }

        // Validate finite cylinder poses before mutating internal state
        for (let k = 0; k < nCyl; k++) {
            const b = k * stride;
            const yP = currPoseView[b + 1];
            const phi = currPoseView[b + 2];
            const lIn = currPoseView[b + 3];
            const lEx = currPoseView[b + 4];
            if (!Number.isFinite(yP) || !Number.isFinite(phi) || !Number.isFinite(lIn) || !Number.isFinite(lEx)) {
                this.unitRejectCount++;
                this.lastRejectReason = 'bridge_pose_non_finite';
                return false;
            }
        }

        // Read previous pose array from bridge (either Float64 direct or HEAPF64)
        const prevPtr = bridge._wasm_get_prev_pose_ptr ? (bridge._wasm_get_prev_pose_ptr() >>> 0) : 0;
        const heap64 = bridge.HEAPF64 || null;
        const heap32 = bridge.HEAPF32 || null;
        const prevPoseOffset = prevPtr >>> 3;
        const hasPrevPose = Boolean(heap64 && prevPtr > 0 && (prevPoseOffset + nCyl * stride) <= heap64.length);

        const advanced = !this.curr.valid || tickCurrU64 > this.curr.tickU64 || tCurrS > this.curr.simTimeS;
        const prev = this.prev;
        const curr = this.curr;

        if (advanced) {
            // Populate previous frame directly from C99 prevPose if valid & monotonically ordered
            if (hasPrevPose && tickPrevU64 <= tickCurrU64) {
                const pTheta = heap64[prevPoseOffset + 0];
                if (Number.isFinite(pTheta)) {
                    prev.valid = true;
                    prev.tickU64 = tickPrevU64;
                    prev.tickLo = loPrev;
                    prev.tickHi = hiPrev;
                    prev.simTimeS = tPrevS;
                    prev.nCyl = nCyl;
                    prev.poseStride = stride;
                    prev.thetaCrankRaw = pTheta;
                    prev.thetaCrank = wrapAngle(pTheta, FOUR_PI);
                    prev.camInRad = wrapAngle(0.5 * pTheta, TWO_PI);
                    prev.camExRad = prev.camInRad;
                    prev.camAngle = prev.camInRad;
                    prev.flywheelRad = wrapAngle(pTheta, TWO_PI);
                    for (let k = 0; k < nCyl; k++) {
                        const b = prevPoseOffset + k * stride;
                        prev.pistonY[k] = heap64[b + 1];
                        prev.rodAngleZ[k] = heap64[b + 2];
                        prev.valveInLift[k] = heap64[b + 3];
                        prev.valveExLift[k] = heap64[b + 4];
                        prev.fxPinN[k] = stride >= 7 ? heap64[b + 6] : 0.0;
                        prev.fyPinN[k] = stride >= 8 ? heap64[b + 7] : 0.0;
                    }
                    const prevBmPtr = bridge._wasm_get_prev_bm_state_ptr ? (bridge._wasm_get_prev_bm_state_ptr() >>> 0) : 0;
                    const prevBmIdx = prevBmPtr >>> 2;
                    if (p5c && heap32 && prevBmPtr > 0 && (prevBmIdx + 16) <= heap32.length) {
                        prev.mountX = heap32[prevBmIdx + 0];
                        prev.mountY = heap32[prevBmIdx + 1];
                        prev.mountZ = heap32[prevBmIdx + 2];
                        prev.mountRollZ = heap32[prevBmIdx + 3];
                        prev.mountPitchX = heap32[prevBmIdx + 4];
                        prev.mountYawY = heap32[prevBmIdx + 5];
                        prev.dcgX = heap32[prevBmIdx + 6];
                        prev.dcgY = heap32[prevBmIdx + 7];
                        prev.dcgZ = heap32[prevBmIdx + 8];
                        prev.balRotL = wrapAngle(-heap32[prevBmIdx + 9], TWO_PI);
                        prev.balRotR = wrapAngle(-heap32[prevBmIdx + 10], TWO_PI);
                        prev.vibRmsMs2 = heap32[prevBmIdx + 11];
                        prev.balMode = heap32[prevBmIdx + 14] | 0;
                        prev.balActive = heap32[prevBmIdx + 15] > 0.5 ? 1 : 0;
                        prev.hasC99Bm = true;
                    } else if (curr.valid) {
                        prev.mountX = curr.mountX;
                        prev.mountY = curr.mountY;
                        prev.mountZ = curr.mountZ;
                        prev.mountPitchX = curr.mountPitchX;
                        prev.mountYawY = curr.mountYawY;
                        prev.mountRollZ = curr.mountRollZ;
                        prev.balRotL = curr.balRotL;
                        prev.balRotR = curr.balRotR;
                        prev.hasC99Bm = curr.hasC99Bm;
                    }
                    prev.turboRad = curr.turboRad;
                    prev.rpm = curr.valid ? curr.rpm : (bridge._wasm_get_rpm ? bridge._wasm_get_rpm() : 0.0);
                    prev.turboRpm = curr.valid ? curr.turboRpm : (bridge._wasm_get_turbo_rpm ? bridge._wasm_get_turbo_rpm() : 0.0);
                }
            } else if (curr.valid) {
                copyFrame(prev, curr);
            }
        }

        // Update curr snapshot in-place
        const rpm = bridge._wasm_get_rpm ? bridge._wasm_get_rpm() : 0.0;
        const turboRpm = bridge._wasm_get_turbo_rpm ? bridge._wasm_get_turbo_rpm() : 0.0;
        const mapPa = bridge._wasm_get_map_pa ? bridge._wasm_get_map_pa() : 101325.0;
        const pBoostPa = bridge._wasm_get_p_boost_pa ? bridge._wasm_get_p_boost_pa() : mapPa;
        const flags = bridge._wasm_get_flags ? (bridge._wasm_get_flags() >>> 0) : 0;

        curr.valid = true;
        curr.tickU64 = tickCurrU64;
        curr.tickLo = loCurr;
        curr.tickHi = hiCurr;
        curr.simTimeS = tCurrS;
        curr.nCyl = nCyl;
        curr.poseStride = stride;
        curr.thetaCrankRaw = currTheta;
        curr.thetaCrank = wrapAngle(currTheta, FOUR_PI);
        curr.camInRad = wrapAngle(0.5 * currTheta, TWO_PI);
        curr.camExRad = curr.camInRad;
        curr.camAngle = curr.camInRad;
        curr.flywheelRad = wrapAngle(currTheta, TWO_PI);

        const dtTurbo = advanced ? Math.min(0.05, Math.max(0.0, tCurrS - prev.simTimeS || dtRender)) : 0.0;
        this._turboAccumRad -= (turboRpm * Math.PI / 30.0) * dtTurbo * 0.08;
        curr.turboRad = wrapAngle(this._turboAccumRad, TWO_PI);

        curr.rpm = rpm;
        curr.turboRpm = turboRpm;
        curr.mapPa = mapPa;
        curr.pBoostPa = pBoostPa;
        curr.flags = flags;
        curr.syncState = bridge._wasm_get_sync_state ? (bridge._wasm_get_sync_state() | 0) : 0;
        curr.milOn = bridge._wasm_get_mil ? (bridge._wasm_get_mil() | 0) : 0;
        curr.limpHome = bridge._wasm_get_limp_home ? (bridge._wasm_get_limp_home() | 0) : 0;
        curr.tCoolantK = bridge._wasm_get_t_coolant_k ? bridge._wasm_get_t_coolant_k() : 358.15;
        curr.tHeadK = bridge._wasm_get_t_head_k ? bridge._wasm_get_t_head_k() : curr.tCoolantK;
        curr.tBlockK = (p5c && bridge._wasm_cl_get_t_block_k) ? bridge._wasm_cl_get_t_block_k() : curr.tCoolantK;
        curr.tOilK = (p5c && bridge._wasm_cl_get_t_oil_k) ? bridge._wasm_cl_get_t_oil_k() : curr.tCoolantK;
        curr.exhTempK = (p5c && bridge._wasm_cl_get_exh_temp_k)
            ? bridge._wasm_cl_get_exh_temp_k()
            : (330.0 + Math.min(760.0, rpm * 0.11 + turboRpm * 0.002));
        curr.crankTorqueNm = (p5c && bridge._wasm_cl_get_crank_torque_nm)
            ? bridge._wasm_cl_get_crank_torque_nm()
            : (((bridge._wasm_get_tps ? bridge._wasm_get_tps() : 0.0) * 140.0) * (rpm > 100 ? 1 : 0));
        curr.acEngaged = (p5c && bridge._wasm_cl_get_ac_engaged) ? (bridge._wasm_cl_get_ac_engaged() === 1 ? 1 : 0) : 0;
        curr.knockFlag = (p5c && bridge._wasm_cl_get_knock_flag)
            ? (bridge._wasm_cl_get_knock_flag() > 0 ? 1 : 0)
            : ((flags & (1 << 12)) !== 0 ? 1 : 0);
        curr.opacityPct = bridge._wasm_get_opacity_pct ? bridge._wasm_get_opacity_pct() : 0.0;

        for (let k = 0; k < nCyl; k++) {
            const b = k * stride;
            const pBar = (p5c && bridge._wasm_cl_get_cyl_p_bar)
                ? bridge._wasm_cl_get_cyl_p_bar(k)
                : (currPoseView[b + 5] * 1e-5);
            const tK = (p5c && bridge._wasm_cl_get_cyl_t_k)
                ? bridge._wasm_cl_get_cyl_t_k(k)
                : (320.0 + pBar * 36.0);
            curr.pistonY[k] = currPoseView[b + 1];
            curr.rodAngleZ[k] = currPoseView[b + 2];
            curr.valveInLift[k] = currPoseView[b + 3];
            curr.valveExLift[k] = currPoseView[b + 4];
            curr.pCylBar[k] = pBar;
            curr.tCylK[k] = tK;
            curr.fxPinN[k] = stride >= 7 ? currPoseView[b + 6] : 0.0;
            curr.fyPinN[k] = stride >= 8 ? currPoseView[b + 7] : 0.0;
            curr.sparkOn[k] = (p5c && bridge._wasm_cl_get_cyl_spark)
                ? (bridge._wasm_cl_get_cyl_spark(k) > 0 ? 1 : 0)
                : (pBar > 22.0 ? 1 : 0);
            curr.injOn[k] = (p5c && bridge._wasm_cl_get_cyl_inj)
                ? (bridge._wasm_cl_get_cyl_inj(k) > 0 ? 1 : 0)
                : (currPoseView[b + 3] > 0.002 && rpm > 40 ? 1 : 0);
            curr.runnerInPa[k] = bridge._wasm_get_runner_in_p ? bridge._wasm_get_runner_in_p(k) : mapPa;
            curr.runnerExPa[k] = bridge._wasm_get_runner_ex_p ? bridge._wasm_get_runner_ex_p(k) : 101325.0;
        }

        curr.hasC99Bm = false;
        if (p5c && heap32 && bridge._wasm_get_bm_state_ptr && bridge._wasm_get_bm_state_len) {
            if (bridge._wasm_pack_bm_state_f32) bridge._wasm_pack_bm_state_f32();
            const bmLen = bridge._wasm_get_bm_state_len() | 0;
            if (bmLen >= 16) {
                const bmIdx = (bridge._wasm_get_bm_state_ptr() >>> 2);
                curr.mountX = heap32[bmIdx + 0];
                curr.mountY = heap32[bmIdx + 1];
                curr.mountZ = heap32[bmIdx + 2];
                curr.mountRollZ = heap32[bmIdx + 3];
                curr.mountPitchX = heap32[bmIdx + 4];
                curr.mountYawY = heap32[bmIdx + 5];
                curr.dcgX = heap32[bmIdx + 6];
                curr.dcgY = heap32[bmIdx + 7];
                curr.dcgZ = heap32[bmIdx + 8];
                curr.balRotL = wrapAngle(-heap32[bmIdx + 9], TWO_PI);
                curr.balRotR = wrapAngle(-heap32[bmIdx + 10], TWO_PI);
                curr.vibRmsMs2 = heap32[bmIdx + 11];
                curr.balMode = heap32[bmIdx + 14] | 0;
                curr.balActive = heap32[bmIdx + 15] > 0.5 ? 1 : 0;
                curr.hasC99Bm = true;
            }
        }
        if (!curr.hasC99Bm) {
            const targetRoll = Math.max(-0.045, Math.min(0.045, -curr.crankTorqueNm * 1.4e-4));
            curr.mountX = 0.0;
            curr.mountY = curr.knockFlag ? (Math.sin(currTheta * 17.0) * 0.00035) : 0.0;
            curr.mountZ = 0.0;
            curr.mountPitchX = 0.0;
            curr.mountYawY = 0.0;
            curr.mountRollZ = curr.valid ? (curr.mountRollZ + (targetRoll - curr.mountRollZ) * 0.25) : targetRoll;
            curr.dcgX = 0.0;
            curr.dcgY = 0.0;
            curr.dcgZ = 0.0;
            curr.balRotL = 0.0;
            curr.balRotR = 0.0;
            curr.vibRmsMs2 = 0.0;
            curr.balMode = 0;
            curr.balActive = 0;
        }

        if (!prev.valid) {
            copyFrame(prev, curr);
        }

        // Drain SimEvents read-only (zero-malloc via DataView into bridge ring)
        this._drainBridgeEvents(bridge);
        return true;
    }

    _drainBridgeEvents(bridge) {
        if (!bridge._wasm_get_event_count || !bridge._wasm_get_event_ptr) return;
        const cnt = Math.min(SIM_EVENT_RING_CAP, bridge._wasm_get_event_count() >>> 0);
        if (cnt === 0) return;
        const ptr = bridge._wasm_get_event_ptr() >>> 0;
        const buf = bridge.HEAPF64 ? bridge.HEAPF64.buffer : (bridge.HEAPF32 ? bridge.HEAPF32.buffer : null);
        if (buf && ptr > 0 && (ptr + cnt * SIM_EVENT_BYTE_STRIDE) <= buf.byteLength) {
            const dv = new DataView(buf, ptr, cnt * SIM_EVENT_BYTE_STRIDE);
            for (let i = 0; i < cnt; i++) {
                const off = i * SIM_EVENT_BYTE_STRIDE;
                const tU64 = dv.getBigUint64(off + 0, true);
                const tS = dv.getFloat64(off + 8, true);
                const tp = dv.getUint16(off + 16, true);
                const cd = dv.getUint16(off + 18, true);
                const fl = dv.getUint32(off + 20, true);
                const val = dv.getFloat64(off + 24, true);
                this._pushEventObj(tU64, tS, tp, cd, fl, val);
            }
        }
        if (bridge._wasm_clear_events) {
            bridge._wasm_clear_events();
        }
    }

    /**
     * Sample interpolated Layer 5 state at normalized alpha in [0, 1].
     * Returns a pre-allocated mutable view (zero heap allocation in hot path).
     */
    sampleInterpolated(alpha = 1.0) {
        const t = clamp01(alpha);
        const a = this.prev.valid ? this.prev : this.curr;
        const b = this.curr;
        const o = this._out;

        if (!b.valid) {
            o.valid = false;
            o.alpha = t;
            return o;
        }

        const n = b.nCyl;
        const dt = b.simTimeS - a.simTimeS;
        const meanRpm = 0.5 * (a.rpm + b.rpm);
        const expectedDTheta = (dt > 0.0 && Number.isFinite(meanRpm))
            ? ((meanRpm * Math.PI / 30.0) * dt)
            : null;
        const expectedDCam = expectedDTheta !== null ? (0.5 * expectedDTheta) : null;

        o.valid = true;
        o.alpha = t;
        o.tickU64 = t < 0.5 ? a.tickU64 : b.tickU64;
        o.tickLo = t < 0.5 ? a.tickLo : b.tickLo;
        o.tickHi = t < 0.5 ? a.tickHi : b.tickHi;
        o.simTimeS = a.simTimeS + t * dt;
        o.nCyl = n;
        o.poseStride = b.poseStride;

        // Unwrapped continuous raw angle (used for accessory pulley ratios like 1.2x, 1.44x, 0.22x)
        let rawA = a.thetaCrankRaw;
        let rawB = b.thetaCrankRaw;
        if (expectedDTheta !== null && Math.abs((rawB - rawA) - expectedDTheta) < TWO_PI) {
            o.thetaCrankUnwrapped = rawA + t * (rawB - rawA);
        } else {
            const half4 = 0.5 * FOUR_PI;
            let diff = (b.thetaCrank - a.thetaCrank) % FOUR_PI;
            diff = (diff + half4) % FOUR_PI;
            if (diff < 0.0) diff += FOUR_PI;
            diff -= half4;
            o.thetaCrankUnwrapped = a.thetaCrank + t * diff;
        }

        // Wrap-safe [0, 4*pi) 4-stroke crank & cam, plus [0, 2*pi) sub-rotations
        o.thetaCrank = interpAngleWrapSafe(a.thetaCrankRaw, b.thetaCrankRaw, t, FOUR_PI, expectedDTheta);
        o.camInRad = interpAngleWrapSafe(a.camInRad, b.camInRad, t, TWO_PI, expectedDCam);
        o.camExRad = interpAngleWrapSafe(a.camExRad, b.camExRad, t, TWO_PI, expectedDCam);
        o.camAngle = o.camInRad;
        o.flywheelRad = interpAngleWrapSafe(a.flywheelRad, b.flywheelRad, t, TWO_PI, expectedDTheta);
        o.turboRad = interpAngleWrapSafe(a.turboRad, b.turboRad, t, TWO_PI);
        o.balRotL = interpAngleWrapSafe(a.balRotL, b.balRotL, t, TWO_PI);
        o.balRotR = interpAngleWrapSafe(a.balRotR, b.balRotR, t, TWO_PI);

        // Linear interpolation for continuous positions & 6-DOF mount displacements
        o.rpm = a.rpm + t * (b.rpm - a.rpm);
        o.turboRpm = a.turboRpm + t * (b.turboRpm - a.turboRpm);
        o.mapPa = a.mapPa + t * (b.mapPa - a.mapPa);
        o.pBoostPa = a.pBoostPa + t * (b.pBoostPa - a.pBoostPa);
        o.crankTorqueNm = a.crankTorqueNm + t * (b.crankTorqueNm - a.crankTorqueNm);

        o.mountX = a.mountX + t * (b.mountX - a.mountX);
        o.mountY = a.mountY + t * (b.mountY - a.mountY);
        o.mountZ = a.mountZ + t * (b.mountZ - a.mountZ);
        o.mountPitchX = a.mountPitchX + t * (b.mountPitchX - a.mountPitchX);
        o.mountYawY = a.mountYawY + t * (b.mountYawY - a.mountYawY);
        o.mountRollZ = a.mountRollZ + t * (b.mountRollZ - a.mountRollZ);

        o.dcgX = a.dcgX + t * (b.dcgX - a.dcgX);
        o.dcgY = a.dcgY + t * (b.dcgY - a.dcgY);
        o.dcgZ = a.dcgZ + t * (b.dcgZ - a.dcgZ);
        o.vibRmsMs2 = a.vibRmsMs2 + t * (b.vibRmsMs2 - a.vibRmsMs2);

        // Discrete/status fields snap cleanly at snapshot boundary (current frame at t >= 0.5)
        o.tCoolantK = a.tCoolantK + t * (b.tCoolantK - a.tCoolantK);
        o.tHeadK = a.tHeadK + t * (b.tHeadK - a.tHeadK);
        o.tBlockK = a.tBlockK + t * (b.tBlockK - a.tBlockK);
        o.tOilK = a.tOilK + t * (b.tOilK - a.tOilK);
        o.exhTempK = a.exhTempK + t * (b.exhTempK - a.exhTempK);
        o.opacityPct = a.opacityPct + t * (b.opacityPct - a.opacityPct);
        o.acEngaged = b.acEngaged;
        o.knockFlag = b.knockFlag;
        o.milOn = b.milOn;
        o.limpHome = b.limpHome;
        o.flags = b.flags;
        o.syncState = b.syncState;
        o.balMode = b.balMode;
        o.balActive = b.balActive;
        o.hasC99Bm = b.hasC99Bm;

        for (let k = 0; k < n; k++) {
            o.pistonY[k] = a.pistonY[k] + t * (b.pistonY[k] - a.pistonY[k]);
            o.rodAngleZ[k] = a.rodAngleZ[k] + t * (b.rodAngleZ[k] - a.rodAngleZ[k]);
            o.valveInLift[k] = a.valveInLift[k] + t * (b.valveInLift[k] - a.valveInLift[k]);
            o.valveExLift[k] = a.valveExLift[k] + t * (b.valveExLift[k] - a.valveExLift[k]);
            o.pCylBar[k] = a.pCylBar[k] + t * (b.pCylBar[k] - a.pCylBar[k]);
            o.tCylK[k] = a.tCylK[k] + t * (b.tCylK[k] - a.tCylK[k]);
            o.fxPinN[k] = a.fxPinN[k] + t * (b.fxPinN[k] - a.fxPinN[k]);
            o.fyPinN[k] = a.fyPinN[k] + t * (b.fyPinN[k] - a.fyPinN[k]);
            o.runnerInPa[k] = a.runnerInPa[k] + t * (b.runnerInPa[k] - a.runnerInPa[k]);
            o.runnerExPa[k] = a.runnerExPa[k] + t * (b.runnerExPa[k] - a.runnerExPa[k]);
            o.sparkOn[k] = b.sparkOn[k];
            o.injOn[k] = b.injOn[k];
        }
        return o;
    }

    sampleAtTime(targetTimeS) {
        if (!this.curr.valid) return this.sampleInterpolated(1.0);
        const dt = this.curr.simTimeS - this.prev.simTimeS;
        if (!Number.isFinite(targetTimeS) || dt <= 1e-12) {
            return this.sampleInterpolated(1.0);
        }
        const alpha = (targetTimeS - this.prev.simTimeS) / dt;
        return this.sampleInterpolated(alpha);
    }
}
