/**
 * Phase M8 — Bounded Telemetry Recorder, CSV/JSON Exporter & Deterministic Replay Controller
 * Zero external dependencies | Pure Vanilla ES Module | Compatible with WASM & Native WS bridges
 */

export const REPLAY_SCHEMA_VERSION = 'hmtech.replay.v1';
export const SIM_CMD24_BYTES = 24;
export const SIM_DIGEST_BYTES = 56;
export const SIM_REPLAY_CMD_BYTES = 32;

export const SIM_CMD = Object.freeze({
  CL_INIT: 1,
  CL_RESET: 2,
  CL_SCOPE_RESET: 3,
  CL_CONTROLS: 4,
  CL_SET_1D_EULER: 5,
  CL_SMOKE_DEMO: 6,
  SIM_INIT: 7,
  SIM_CONTROLS_A: 8,
  SIM_CONTROLS_B: 9,
  SIM_PHYS_MODE: 10,
  SET_ENG_FAULT: 11,
  SET_SENS_FAULT: 12,
  SET_ACT_FAULT: 13,
  SET_GND_CORR: 14,
  SWAP_PINS: 15,
  CLEAR_DTCS: 16,
  SIL_FAULT: 17,
  SET_PAUSED: 18,
  STEP_SINGLE: 19,
  SIM_RESET: 20,
  CL_SET_BALANCER: 21,
  CL_APPLY_PROFILE: 22,
  CL_SET_1D_DIVIDER: 23,
  CL_STEP_TICKS: 24,
  REPLAY_CTRL: 25,
  REPLAY_LOAD_ENTRIES: 26,
  REPLAY_SYNC: 27,
});

const HEX_LUT = Array.from({ length: 256 }, (_, i) => i.toString(16).padStart(2, '0'));

export function bytesToHex(u8, offset = 0, length = (u8 ? u8.length - offset : 0)) {
  let out = '';
  const end = offset + length;
  for (let i = offset; i < end; i++) {
    out += HEX_LUT[u8[i] & 0xFF];
  }
  return out;
}

export function hexToBytes(hex, outU8 = null) {
  if (typeof hex !== 'string' || (hex.length & 1) !== 0) {
    throw new Error('Invalid hex string length');
  }
  const n = hex.length >>> 1;
  const dst = outU8 || new Uint8Array(n);
  if (dst.length < n) {
    throw new Error(`Destination buffer too small (${dst.length} < ${n})`);
  }
  for (let i = 0; i < n; i++) {
    const byte = parseInt(hex.slice(i * 2, i * 2 + 2), 16);
    if (!Number.isFinite(byte) || Number.isNaN(byte)) {
      throw new Error(`Invalid hex byte at index ${i}`);
    }
    dst[i] = byte & 0xFF;
  }
  return dst;
}

export function fnv64ToHex(lo, hi) {
  const hiHex = (hi >>> 0).toString(16).padStart(8, '0');
  const loHex = (lo >>> 0).toString(16).padStart(8, '0');
  return '0x' + hiHex + loHex;
}

export function u64FromLoHi(lo, hi) {
  return (BigInt(hi >>> 0) << 32n) | BigInt(lo >>> 0);
}

export function u64ToLoHi(val) {
  const b = typeof val === 'bigint' ? val : BigInt(val);
  return {
    lo: Number(b & 0xFFFFFFFFn) >>> 0,
    hi: Number((b >> 32n) & 0xFFFFFFFFn) >>> 0,
  };
}

export function encodeCmd24(op, a = 0, b = 0, c = 0, u32a = 0, f64a = 0.0, f64b = 0.0, outU8 = null) {
  const dst = outU8 || new Uint8Array(SIM_CMD24_BYTES);
  dst.fill(0, 0, SIM_CMD24_BYTES);
  const dv = new DataView(dst.buffer, dst.byteOffset, SIM_CMD24_BYTES);
  dst[0] = op & 0xFF;
  dst[1] = a & 0xFF;
  dst[2] = b & 0xFF;
  dst[3] = c & 0xFF;
  dv.setUint32(4, u32a >>> 0, true);
  dv.setFloat64(8, Number(f64a) || 0.0, true);
  dv.setFloat64(16, Number(f64b) || 0.0, true);
  return dst;
}

export function decodeCmd24(u8, offset = 0) {
  const dv = new DataView(u8.buffer, u8.byteOffset + offset, SIM_CMD24_BYTES);
  return {
    op: u8[offset],
    a: u8[offset + 1],
    b: u8[offset + 2],
    c: u8[offset + 3],
    u32a: dv.getUint32(4, true),
    f64a: dv.getFloat64(8, true),
    f64b: dv.getFloat64(16, true),
  };
}

function getModuleHeapU8(mod) {
  if (mod.HEAPU8) return mod.HEAPU8;
  if (mod.HEAPF64 && mod.HEAPF64.buffer) return new Uint8Array(mod.HEAPF64.buffer);
  if (mod.HEAPF32 && mod.HEAPF32.buffer) return new Uint8Array(mod.HEAPF32.buffer);
  throw new Error('Bridge module has no accessible linear memory buffer');
}

export function parseDigestAt(heapU8, byteOffset) {
  const dv = new DataView(heapU8.buffer, heapU8.byteOffset + byteOffset, SIM_DIGEST_BYTES);
  const tickLo = dv.getUint32(0, true);
  const tickHi = dv.getUint32(4, true);
  const simTimeS = dv.getFloat64(8, true);
  const fnvLo = dv.getUint32(16, true);
  const fnvHi = dv.getUint32(20, true);
  const sha256 = bytesToHex(heapU8, byteOffset + 24, 32);
  return {
    tick_u64: u64FromLoHi(tickLo, tickHi).toString(),
    sim_time_s: simTimeS,
    fnv64: fnv64ToHex(fnvLo, fnvHi),
    sha256,
  };
}

export async function syncReplayStateFromModule(mod) {
  if (!mod) throw new Error('Missing bridge module');
  if (mod.isNativeWs && typeof mod._ws_replay_sync === 'function') {
    return await mod._ws_replay_sync();
  }
  const heapU8 = getModuleHeapU8(mod);
  mod._wasm_cl_compute_digest();
  const livePtr = mod._wasm_cl_get_digest_ptr() >>> 0;
  const liveDigest = parseDigestAt(heapU8, livePtr);

  const nCkpt = mod._wasm_cl_ckpt_drain_copy() >>> 0;
  const ckPtr = mod._wasm_cl_ckpt_drain_ptr() >>> 0;
  const checkpoints = new Array(nCkpt);
  for (let i = 0; i < nCkpt; i++) {
    checkpoints[i] = parseDigestAt(heapU8, ckPtr + i * SIM_DIGEST_BYTES);
  }

  const nCmd = mod._wasm_cl_cmd_log_drain_copy() >>> 0;
  const cmdPtr = mod._wasm_cl_cmd_log_drain_ptr() >>> 0;
  const cmdLog = new Array(nCmd);
  for (let i = 0; i < nCmd; i++) {
    const base = cmdPtr + i * SIM_REPLAY_CMD_BYTES;
    const dv = new DataView(heapU8.buffer, heapU8.byteOffset + base, SIM_REPLAY_CMD_BYTES);
    const tickU64 = u64FromLoHi(dv.getUint32(0, true), dv.getUint32(4, true));
    cmdLog[i] = {
      tick_u64: tickU64.toString(),
      cmd_24B: bytesToHex(heapU8, base + 8, SIM_CMD24_BYTES),
    };
  }

  return {
    div1d: mod._wasm_cl_get_1d_divider ? (mod._wasm_cl_get_1d_divider() | 0) : 2,
    ckptIntervalTicks: mod._wasm_cl_ckpt_get_interval ? (mod._wasm_cl_ckpt_get_interval() >>> 0) : 0,
    recActive: mod._wasm_cl_cmd_log_is_active ? (mod._wasm_cl_cmd_log_is_active() === 1) : false,
    replayArmed: mod._wasm_cl_replay_is_armed ? (mod._wasm_cl_replay_is_armed() === 1) : false,
    replayApplied: mod._wasm_cl_replay_applied_count ? (mod._wasm_cl_replay_applied_count() >>> 0) : 0,
    liveDigest,
    checkpoints,
    cmdLog,
  };
}

export async function loadReplayQueueIntoModule(mod, cmdLog) {
  if (!mod) throw new Error('Missing bridge module');
  const entries = Array.isArray(cmdLog) ? cmdLog : [];
  if (mod.isNativeWs && typeof mod._ws_replay_load_entries === 'function') {
    return await mod._ws_replay_load_entries(entries, true);
  }
  const heapU8 = getModuleHeapU8(mod);
  const cap = mod._wasm_cl_replay_stage_cap() | 0;
  if (entries.length > cap) {
    throw new Error(`Replay cmdLog exceeds capacity (${entries.length} > ${cap})`);
  }
  const stagePtr = mod._wasm_cl_replay_stage_ptr() >>> 0;
  for (let i = 0; i < entries.length; i++) {
    const ent = entries[i];
    const base = stagePtr + i * SIM_REPLAY_CMD_BYTES;
    const dv = new DataView(heapU8.buffer, heapU8.byteOffset + base, SIM_REPLAY_CMD_BYTES);
    const { lo, hi } = u64ToLoHi(ent.tick_u64);
    dv.setUint32(0, lo, true);
    dv.setUint32(4, hi, true);
    const bytes = (ent.cmd_24B instanceof Uint8Array)
      ? ent.cmd_24B
      : hexToBytes(ent.cmd_24B);
    if (bytes.length !== SIM_CMD24_BYTES) {
      throw new Error(`cmd_24B[${i}] must be 24 bytes`);
    }
    heapU8.set(bytes, base + 8);
  }
  const rc = mod._wasm_cl_replay_commit_stage(entries.length >>> 0);
  if (rc !== 0) {
    throw new Error(`wasm_cl_replay_commit_stage failed (rc=${rc})`);
  }
  return await syncReplayStateFromModule(mod);
}

/**
 * Pre-allocated bounded circular telemetry buffer (zero heap allocations on pushSample).
 */
export class TelemetryRingBuffer {
  constructor(capacity = 4096) {
    this.capacity = Math.max(16, capacity | 0);
    this.tickU64 = new BigUint64Array(this.capacity);
    this.simTimeS = new Float64Array(this.capacity);
    this.rpm = new Float32Array(this.capacity);
    this.mapKpa = new Float32Array(this.capacity);
    this.boostKpa = new Float32Array(this.capacity);
    this.lambda = new Float32Array(this.capacity);
    this.throtDeg = new Float32Array(this.capacity);
    this.tCoolantK = new Float32Array(this.capacity);
    this.tHeadK = new Float32Array(this.capacity);
    this.tBlockK = new Float32Array(this.capacity);
    this.exhTempK = new Float32Array(this.capacity);
    this.torqueNm = new Float32Array(this.capacity);
    this.vBattV = new Float32Array(this.capacity);
    this.dtcCount = new Uint16Array(this.capacity);
    this.milOn = new Uint8Array(this.capacity);
    this.head = 0;
    this.tail = 0;
    this.count = 0;
    this.dropped = 0;
  }

  clear() {
    this.head = 0;
    this.tail = 0;
    this.count = 0;
    this.dropped = 0;
  }

  pushSample(
    tickU64, simTimeS, rpm, mapKpa, boostKpa, lambda,
    throtDeg, tCoolantK, tHeadK, tBlockK, exhTempK,
    torqueNm, vBattV, dtcCount, milOn
  ) {
    const idx = this.tail;
    this.tickU64[idx] = typeof tickU64 === 'bigint' ? tickU64 : BigInt(tickU64 || 0);
    this.simTimeS[idx] = simTimeS;
    this.rpm[idx] = rpm;
    this.mapKpa[idx] = mapKpa;
    this.boostKpa[idx] = boostKpa;
    this.lambda[idx] = lambda;
    this.throtDeg[idx] = throtDeg;
    this.tCoolantK[idx] = tCoolantK;
    this.tHeadK[idx] = tHeadK;
    this.tBlockK[idx] = tBlockK;
    this.exhTempK[idx] = exhTempK;
    this.torqueNm[idx] = torqueNm;
    this.vBattV[idx] = vBattV;
    this.dtcCount[idx] = dtcCount & 0xFFFF;
    this.milOn[idx] = milOn ? 1 : 0;

    if (this.count >= this.capacity) {
      this.head = (this.head + 1) % this.capacity;
      this.dropped++;
    } else {
      this.count++;
    }
    this.tail = (this.tail + 1) % this.capacity;
  }

  pushFromModule(mod, stateBuffer = null) {
    if (!mod) return;
    const tick = (stateBuffer && stateBuffer.curr && stateBuffer.curr.valid)
      ? stateBuffer.curr.tickU64
      : (mod._wasm_get_tick_lo
        ? u64FromLoHi(mod._wasm_get_tick_lo(), mod._wasm_get_tick_hi ? mod._wasm_get_tick_hi() : 0)
        : 0n);
    const tS = mod._wasm_cl_get_sim_time_s ? mod._wasm_cl_get_sim_time_s() : (mod._wasm_get_sim_time ? mod._wasm_get_sim_time() : 0.0);
    const rpm = mod._wasm_get_rpm ? mod._wasm_get_rpm() : 0.0;
    const mapKpa = (mod._wasm_cl_get_map_pa ? mod._wasm_cl_get_map_pa() : (mod._wasm_get_map_pa ? mod._wasm_get_map_pa() : 101325.0)) * 1e-3;
    const boostKpa = (mod._wasm_cl_get_p_boost_pa ? mod._wasm_cl_get_p_boost_pa() : 101325.0) * 1e-3;
    const lam = mod._wasm_cl_get_lambda ? mod._wasm_cl_get_lambda() : 1.0;
    const thr = mod._wasm_cl_get_throt_deg ? mod._wasm_cl_get_throt_deg() : 0.0;
    const tClt = mod._wasm_cl_get_t_coolant_k ? mod._wasm_cl_get_t_coolant_k() : 358.15;
    const tHead = mod._wasm_cl_get_t_head_k ? mod._wasm_cl_get_t_head_k() : 358.15;
    const tBlk = mod._wasm_cl_get_t_block_k ? mod._wasm_cl_get_t_block_k() : 358.15;
    const tExh = mod._wasm_cl_get_exh_temp_k ? mod._wasm_cl_get_exh_temp_k() : 350.0;
    const trq = mod._wasm_cl_get_crank_torque_nm ? mod._wasm_cl_get_crank_torque_nm() : 0.0;
    const vBatt = mod._wasm_cl_get_v_batt_v ? mod._wasm_cl_get_v_batt_v() : 12.6;
    const dtcCnt = mod._wasm_cl_get_dtc_count ? mod._wasm_cl_get_dtc_count() : 0;
    const mil = mod._wasm_cl_get_mil ? mod._wasm_cl_get_mil() : 0;

    this.pushSample(tick, tS, rpm, mapKpa, boostKpa, lam, thr, tClt, tHead, tBlk, tExh, trq, vBatt, dtcCnt, mil);
  }

  toCSV() {
    const lines = [
      'tick_u64,sim_time_s,rpm,map_kpa,boost_kpa,lambda,throt_deg,t_coolant_k,t_head_k,t_block_k,exh_temp_k,crank_torque_nm,v_batt_v,dtc_count,mil_on',
    ];
    for (let i = 0; i < this.count; i++) {
      const idx = (this.head + i) % this.capacity;
      lines.push(
        `${this.tickU64[idx].toString()},${this.simTimeS[idx].toFixed(6)},${this.rpm[idx].toFixed(2)},` +
        `${this.mapKpa[idx].toFixed(3)},${this.boostKpa[idx].toFixed(3)},${this.lambda[idx].toFixed(4)},` +
        `${this.throtDeg[idx].toFixed(2)},${this.tCoolantK[idx].toFixed(2)},${this.tHeadK[idx].toFixed(2)},` +
        `${this.tBlockK[idx].toFixed(2)},${this.exhTempK[idx].toFixed(2)},${this.torqueNm[idx].toFixed(3)},` +
        `${this.vBattV[idx].toFixed(3)},${this.dtcCount[idx]},${this.milOn[idx]}`
      );
    }
    return lines.join('\n') + '\n';
  }

  toJSONObject() {
    const samples = new Array(this.count);
    for (let i = 0; i < this.count; i++) {
      const idx = (this.head + i) % this.capacity;
      samples[i] = {
        tick_u64: this.tickU64[idx].toString(),
        sim_time_s: Number(this.simTimeS[idx].toFixed(6)),
        rpm: Number(this.rpm[idx].toFixed(2)),
        map_kpa: Number(this.mapKpa[idx].toFixed(3)),
        boost_kpa: Number(this.boostKpa[idx].toFixed(3)),
        lambda: Number(this.lambda[idx].toFixed(4)),
        throt_deg: Number(this.throtDeg[idx].toFixed(2)),
        t_coolant_k: Number(this.tCoolantK[idx].toFixed(2)),
        t_head_k: Number(this.tHeadK[idx].toFixed(2)),
        t_block_k: Number(this.tBlockK[idx].toFixed(2)),
        exh_temp_k: Number(this.exhTempK[idx].toFixed(2)),
        crank_torque_nm: Number(this.torqueNm[idx].toFixed(3)),
        v_batt_v: Number(this.vBattV[idx].toFixed(3)),
        dtc_count: this.dtcCount[idx],
        mil_on: this.milOn[idx],
      };
    }
    return {
      schemaVersion: 'hmtech.telemetry.v1',
      count: this.count,
      dropped: this.dropped,
      samples,
    };
  }
}

export function validateReplayFile(objOrText) {
  const errors = [];
  let doc = objOrText;
  if (typeof objOrText === 'string') {
    try {
      doc = JSON.parse(objOrText);
    } catch (err) {
      return { ok: false, errors: [`Invalid JSON: ${err.message}`], normalized: null };
    }
  }
  if (!doc || typeof doc !== 'object') {
    return { ok: false, errors: ['Replay document must be a JSON object'], normalized: null };
  }
  if (doc.schemaVersion !== REPLAY_SCHEMA_VERSION) {
    errors.push(`schemaVersion must be "${REPLAY_SCHEMA_VERSION}"`);
  }
  if (!doc.engineSpec || typeof doc.engineSpec !== 'object') {
    errors.push('Missing engineSpec object');
  } else {
    if (!Number.isInteger(doc.engineSpec.layoutId)) errors.push('engineSpec.layoutId must be integer');
    if (!Number.isInteger(doc.engineSpec.engType)) errors.push('engineSpec.engType must be integer');
    if (!Number.isFinite(doc.engineSpec.initTempK)) errors.push('engineSpec.initTempK must be finite number');
    if (!Number.isInteger(doc.engineSpec.seed) || doc.engineSpec.seed < 0) errors.push('engineSpec.seed must be non-negative integer');
  }
  if (typeof doc.sha256 !== 'string' || !/^[0-9a-f]{64}$/i.test(doc.sha256)) {
    errors.push('Top-level sha256 must be a 64-char hex digest');
  }
  if (!Array.isArray(doc.cmdLog)) {
    errors.push('cmdLog must be an array');
  } else {
    let prevTick = -1n;
    for (let i = 0; i < doc.cmdLog.length; i++) {
      const c = doc.cmdLog[i];
      if (!c || typeof c !== 'object') {
        errors.push(`cmdLog[${i}] invalid entry`);
        break;
      }
      let tk;
      try {
        tk = BigInt(c.tick_u64);
      } catch {
        errors.push(`cmdLog[${i}].tick_u64 invalid`);
        break;
      }
      if (tk < 0n || tk < prevTick) {
        errors.push(`cmdLog[${i}].tick_u64 must be non-decreasing >= 0`);
        break;
      }
      prevTick = tk;
      if (typeof c.cmd_24B !== 'string' || !/^[0-9a-f]{48}$/i.test(c.cmd_24B)) {
        errors.push(`cmdLog[${i}].cmd_24B must be 48-char hex (24 bytes)`);
        break;
      }
    }
  }
  if (!Array.isArray(doc.checkpoints)) {
    errors.push('checkpoints must be an array');
  } else {
    for (let i = 0; i < doc.checkpoints.length; i++) {
      const ck = doc.checkpoints[i];
      if (!ck || typeof ck !== 'object' ||
          typeof ck.sha256 !== 'string' || !/^[0-9a-f]{64}$/i.test(ck.sha256)) {
        errors.push(`checkpoints[${i}] invalid sha256`);
        break;
      }
    }
  }
  return { ok: errors.length === 0, errors, normalized: errors.length === 0 ? doc : null };
}

export function compareCheckpoints(expectedCkpts, actualCkpts) {
  const expByTick = new Map();
  for (let i = 0; i < expectedCkpts.length; i++) {
    expByTick.set(String(expectedCkpts[i].tick_u64), expectedCkpts[i]);
  }
  let matched = 0;
  let checked = 0;
  let firstMismatch = null;
  let lastLiveHash = '';
  let lastExpectedHash = '';

  for (let i = 0; i < actualCkpts.length; i++) {
    const act = actualCkpts[i];
    const key = String(act.tick_u64);
    const exp = expByTick.get(key);
    if (!exp) continue;
    checked++;
    lastLiveHash = String(act.sha256).toLowerCase();
    lastExpectedHash = String(exp.sha256).toLowerCase();
    const fnvMatch = !exp.fnv64 || !act.fnv64 || (String(exp.fnv64).toLowerCase() === String(act.fnv64).toLowerCase());
    if (lastLiveHash === lastExpectedHash && fnvMatch) {
      matched++;
    } else if (!firstMismatch) {
      firstMismatch = {
        tick_u64: key,
        expectedSha256: lastExpectedHash,
        actualSha256: lastLiveHash,
        expectedFnv64: exp.fnv64 || '',
        actualFnv64: act.fnv64 || '',
      };
    }
  }

  return {
    ok: firstMismatch === null && checked > 0,
    matched,
    checked,
    expectedTotal: expectedCkpts.length,
    firstMismatch,
    lastLiveHash,
    lastExpectedHash,
  };
}

/**
 * Deterministic Recorder & Replay Playback Controller (opt-in observer).
 */
export class DeterministicReplayController {
  constructor(telemetryCapacity = 4096) {
    this.ring = new TelemetryRingBuffer(telemetryCapacity);
    this.recording = false;
    this.replayMode = false;
    this.replayPlaying = false;
    this.replayDoc = null;
    this.activeMeta = null;
    this.lastVerification = {
      status: 'IDLE',
      ok: false,
      matched: 0,
      checked: 0,
      expectedTotal: 0,
      liveHash: '',
      expectedHash: '',
      firstMismatch: null,
    };
  }

  async startRecording(mod, meta = {}) {
    if (!mod) throw new Error('Missing bridge module');
    this.replayMode = false;
    this.replayPlaying = false;
    this.ring.clear();

    const layoutId = meta.layoutId ?? 4;
    const engType = meta.engType ?? 0;
    const initTempK = meta.initTempK ?? 358.15;
    const seed = (meta.seed ?? 42) >>> 0;
    const div1d = Math.max(1, (meta.div1d ?? 2) | 0);
    const enable1dEuler = meta.enable1dEuler ? 1 : 0;
    const ckptInterval = Math.max(0, (meta.checkpointIntervalTicks ?? 20000) >>> 0);

    mod._wasm_cl_replay_set_armed(0);
    mod._wasm_cl_replay_clear();
    mod._wasm_cl_ckpt_clear();
    mod._wasm_cl_ckpt_set_interval(ckptInterval);
    mod._wasm_cl_cmd_log_clear();
    mod._wasm_cl_cmd_log_set_active(0);

    mod._wasm_cl_init(layoutId, engType, initTempK, seed);
    if (mod._wasm_cl_set_1d_divider) mod._wasm_cl_set_1d_divider(div1d);
    if (mod._wasm_cl_set_1d_euler) mod._wasm_cl_set_1d_euler(enable1dEuler);

    mod._wasm_cl_cmd_log_clear();
    mod._wasm_cl_cmd_log_set_active(1);

    if (meta.initialControls && mod._wasm_cl_set_controls) {
      const c = meta.initialControls;
      mod._wasm_cl_set_controls(
        c.keyRun ? 1 : 0,
        c.keyCrank ? 1 : 0,
        Number(c.pedal) || 0.0,
        c.acClutch ? 1 : 0,
        Number(c.dynoTorqueNm) || 0.0,
        c.clutchEngaged ? 1 : 0
      );
    }

    this.activeMeta = {
      engineSpec: {
        layoutId,
        engType,
        initTempK,
        seed,
        div1d,
        enable1dEuler,
      },
      initialControls: meta.initialControls || null,
      checkpointIntervalTicks: ckptInterval,
    };
    this.recording = true;
    this.lastVerification = {
      status: 'RECORDING',
      ok: true,
      matched: 0,
      checked: 0,
      expectedTotal: 0,
      liveHash: '',
      expectedHash: '',
      firstMismatch: null,
    };
  }

  sampleTelemetryIfRecording(mod, stateBuffer = null) {
    if (!this.recording) return;
    this.ring.pushFromModule(mod, stateBuffer);
  }

  async stopRecording(mod) {
    if (!mod) throw new Error('Missing bridge module');
    mod._wasm_cl_cmd_log_set_active(0);
    this.recording = false;
    const synced = await syncReplayStateFromModule(mod);
    const meta = this.activeMeta || {
      engineSpec: { layoutId: 4, engType: 0, initTempK: 358.15, seed: 42, div1d: synced.div1d, enable1dEuler: 0 },
      initialControls: null,
      checkpointIntervalTicks: synced.ckptIntervalTicks,
    };
    const doc = {
      schemaVersion: REPLAY_SCHEMA_VERSION,
      createdAt: new Date().toISOString(),
      engineSpec: { ...meta.engineSpec, div1d: synced.div1d },
      sha256: synced.liveDigest.sha256,
      fnv64: synced.liveDigest.fnv64,
      initialControls: meta.initialControls,
      checkpointIntervalTicks: synced.ckptIntervalTicks,
      endTickU64: synced.liveDigest.tick_u64,
      endSimTimeS: synced.liveDigest.sim_time_s,
      cmdLog: synced.cmdLog,
      checkpoints: synced.checkpoints,
    };
    this.replayDoc = doc;
    this.lastVerification = {
      status: 'RECORDED',
      ok: true,
      matched: synced.checkpoints.length,
      checked: synced.checkpoints.length,
      expectedTotal: synced.checkpoints.length,
      liveHash: synced.liveDigest.sha256,
      expectedHash: synced.liveDigest.sha256,
      firstMismatch: null,
    };
    return doc;
  }

  async prepareReplay(mod, replayObjOrText) {
    const val = validateReplayFile(replayObjOrText);
    if (!val.ok) {
      throw new Error(`Invalid .hmreplay.json: ${val.errors.join('; ')}`);
    }
    const doc = val.normalized;
    this.recording = false;
    this.replayDoc = doc;
    this.replayMode = true;
    this.replayPlaying = false;

    const spec = doc.engineSpec;
    mod._wasm_cl_cmd_log_set_active(0);
    mod._wasm_cl_cmd_log_clear();
    mod._wasm_cl_ckpt_clear();
    mod._wasm_cl_ckpt_set_interval((doc.checkpointIntervalTicks || 0) >>> 0);

    await loadReplayQueueIntoModule(mod, doc.cmdLog);
    mod._wasm_cl_replay_set_armed(1);
    mod._wasm_cl_init(spec.layoutId | 0, spec.engType | 0, Number(spec.initTempK), spec.seed >>> 0);
    if (mod._wasm_cl_set_1d_divider && spec.div1d) mod._wasm_cl_set_1d_divider(spec.div1d | 0);
    if (mod._wasm_cl_set_1d_euler) mod._wasm_cl_set_1d_euler(spec.enable1dEuler ? 1 : 0);

    const synced = await syncReplayStateFromModule(mod);
    this.lastVerification = {
      status: 'READY',
      ok: true,
      matched: 0,
      checked: 0,
      expectedTotal: doc.checkpoints.length,
      liveHash: synced.liveDigest.sha256,
      expectedHash: doc.sha256,
      firstMismatch: null,
    };
    return synced;
  }

  async scrubToTick(mod, targetTickU64) {
    if (!this.replayDoc) throw new Error('No replay document loaded');
    const endTick = BigInt(this.replayDoc.endTickU64 || '0');
    let target = BigInt(targetTickU64 || 0);
    if (target < 0n) target = 0n;
    if (endTick > 0n && target > endTick) target = endTick;

    await this.prepareReplay(mod, this.replayDoc);
    if (target > 0n) {
      const { lo, hi } = u64ToLoHi(target);
      if (mod._wasm_cl_step_to_tick) {
        mod._wasm_cl_step_to_tick(lo, hi);
      } else if (mod._wasm_cl_step_ticks) {
        let rem = target;
        while (rem > 0n) {
          const chunk = rem > 50000n ? 50000 : Number(rem);
          mod._wasm_cl_step_ticks(chunk);
          rem -= BigInt(chunk);
        }
      }
    }
    return await this.verifyLiveAgainstReplay(mod);
  }

  async verifyLiveAgainstReplay(mod) {
    if (!this.replayDoc) throw new Error('No replay document loaded');
    const synced = await syncReplayStateFromModule(mod);
    const cmp = compareCheckpoints(this.replayDoc.checkpoints, synced.checkpoints);
    const atEnd = String(synced.liveDigest.tick_u64) === String(this.replayDoc.endTickU64);
    const endMatch = !atEnd || (synced.liveDigest.sha256.toLowerCase() === this.replayDoc.sha256.toLowerCase());
    const ok = (cmp.checked === 0 ? endMatch : (cmp.ok && endMatch));

    let status = 'PENDING';
    if (!ok) {
      status = 'MISMATCH';
    } else if (atEnd || cmp.checked > 0) {
      status = 'MATCH';
    }

    this.lastVerification = {
      status,
      ok,
      matched: cmp.matched,
      checked: cmp.checked,
      expectedTotal: cmp.expectedTotal,
      liveHash: synced.liveDigest.sha256,
      expectedHash: atEnd ? this.replayDoc.sha256 : (cmp.lastExpectedHash || this.replayDoc.sha256),
      firstMismatch: cmp.firstMismatch || (!endMatch ? {
        tick_u64: String(synced.liveDigest.tick_u64),
        expectedSha256: this.replayDoc.sha256,
        actualSha256: synced.liveDigest.sha256,
      } : null),
      synced,
    };
    return this.lastVerification;
  }
}
