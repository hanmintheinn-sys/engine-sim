// Drop-in Binary WebSocket Bridge for Native ARM64 C99 0D+1D Server
// Zero per-frame GC allocations; exposes exact _wasm_* + HEAPF64/HEAPF32 API.

const SIM5_MAGIC = 0x53494D35;
const HMRP_MAGIC = 0x484D5250;
const CMD_CL_SET_1D_DIVIDER = 23;
const CMD_CL_STEP_TICKS = 24;
const CMD_REPLAY_CTRL = 25;
const CMD_REPLAY_LOAD_ENTRIES = 26;
const CMD_REPLAY_SYNC = 27;
const M8_HEX_LUT = Array.from({ length: 256 }, (_, i) => i.toString(16).padStart(2, '0'));
function m8BytesToHex(u8, off, len) {
  let s = '';
  for (let i = 0; i < len; i++) s += M8_HEX_LUT[u8[off + i] & 0xFF];
  return s;
}
function m8HexToBytes(hex) {
  const n = hex.length >>> 1;
  const out = new Uint8Array(n);
  for (let i = 0; i < n; i++) out[i] = parseInt(hex.slice(i * 2, i * 2 + 2), 16) & 0xFF;
  return out;
}
function m8ParseDigest(dv, u8, off) {
  const tickLo = dv.getUint32(off, true);
  const tickHi = dv.getUint32(off + 4, true);
  const simTimeS = dv.getFloat64(off + 8, true);
  const fnvLo = dv.getUint32(off + 16, true);
  const fnvHi = dv.getUint32(off + 20, true);
  return {
    tick_u64: ((BigInt(tickHi >>> 0) << 32n) | BigInt(tickLo >>> 0)).toString(),
    sim_time_s: simTimeS,
    fnvLo: fnvLo >>> 0,
    fnvHi: fnvHi >>> 0,
    fnv64: '0x' + (fnvHi >>> 0).toString(16).padStart(8, '0') + (fnvLo >>> 0).toString(16).padStart(8, '0'),
    sha256: m8BytesToHex(u8, off + 24, 32),
  };
}

const HMPA_MAGIC = 0x484D5041;
const PROFILE_ABI_VERSION = 1;
const PROFILE_POD_SIZE = 7472;
const CMD_CL_APPLY_PROFILE = 22;
const SIM_ERR_CONFIG = (1 << 25);
const TRACE_CAP = 1024;
const TRACE_STRIDE = 16;
const SCOPE_CAP = 2048;
const SCOPE_CH = 8;
const AUDIO_LEN = 4096;

const OFF_POSE     = 0;        // 16 * 8 * 8 = 1024 B (reserve 4096)
const OFF_TRACE    = 4096;     // 1024 * 16 * 8 = 131072 B
const OFF_SCOPE    = 135168;   // 2048 * 8 * 4 = 65536 B
const OFF_AUDIO    = 200704;   // 4096 * 4 = 16384 B
const OFF_POSE_F32 = 217088;   // 16 * 8 * 4 = 512 B (reserve 1024)
const RUN_CELL_STRIDE = 32;
const OFF_RUN_IN_CELLS = 218112; // 16 * 32 * 4 = 2048 B
const OFF_RUN_EX_CELLS = 220160; // 16 * 32 * 4 = 2048 B
const BM_STATE_LEN = 16;
const OFF_BM_STATE     = 222208; // 16 * 4 = 64 B
const OFF_PROFILE_POD  = 222272; // 7472 B staging POD buffer
const SIM5_VERSION_V2  = 2;
const OFF_PREV_POSE    = 229744; // 16 * 8 * 8 = 1024 B
const OFF_PREV_POSE_F32 = 230768; // 16 * 8 * 4 = 512 B
const OFF_PREV_BM_STATE = 231280; // 16 * 4 = 64 B
const SIM_EVENT_CAP    = 64;
const SIM_EVENT_STRIDE = 32;
const OFF_EVENTS       = 231344; // 64 * 32 = 2048 B (ends 233392)
const HEAP_BYTES       = 262144; // 256 KB single static linear buffer

export function createNativeWsModule(wsUrl, timeoutMs = 800) {
  return new Promise((resolve, reject) => {
    let settled = false;
    const ws = new WebSocket(wsUrl);
    ws.binaryType = 'arraybuffer';

    const heapBuf = new ArrayBuffer(HEAP_BYTES);
    const HEAPU8  = new Uint8Array(heapBuf);
    const HEAPF64 = new Float64Array(heapBuf);
    const HEAPF32 = new Float32Array(heapBuf);

    const cmdBuf = new ArrayBuffer(24);
    const cmdU8  = new Uint8Array(cmdBuf);
    const cmdDV  = new DataView(cmdBuf);

    // Pre-allocated state arrays
    const hdrU32   = new Uint32Array(20);
    const i32Blk   = new Int32Array(48);
    const f64Blk   = new Float64Array(64);
    const dbwBlk   = new Float64Array(8); /* 5k M10 DBW diag */
    const plumeBlk = new Float64Array(6); /* 5l M10 plume diag */
    const cylBank  = new Float64Array(16);
    const cylPin   = new Float64Array(16);
    const cylZ     = new Float64Array(16);
    const cylFire  = new Float64Array(16);
    const runInP   = new Float64Array(16);
    const runExP   = new Float64Array(16);
    const cylPBar  = new Float64Array(16);
    const cylTK    = new Float64Array(16);
    const cylSpark = new Int32Array(16);
    const cylInj   = new Int32Array(16);
    const dtcStatus   = new Int32Array(32);
    const dtcDebounce = new Int32Array(32);
    const dtcPcode    = new Int32Array(32);
    const silExtSockId = new Int32Array(5);
    const silExtV      = new Float64Array(5);
    const silExtAux1   = new Float64Array(5);
    let dtcMax = 8;

    silExtSockId.fill(-1);
    runInP.fill(101325.0);
    runExP.fill(101325.0);
    cylPBar.fill(1.0);
    cylTK.fill(300.0);

    let lastGeomSeq = 0;
    let pendingInitAcks = 0;
    let lastExecSteps = 0;
    let prevScopeWIdx = 0;
    let prevAudioWIdx = 0;
    let lastCtrlSig = '';
    let lastLegacySig = '';
    let lastProfileRc = 0;
    let lastProfileErr = 0;
    let profileReqSeq = 1;
    let tickCurrU64 = 0n;
    let tickPrevU64 = 0n;
    let tCurrS = 0.0;
    let tPrevS = 0.0;
    let eventCount = 0;
    const pendingProfileAcks = new Map();
    const profileTxBuf = new Uint8Array(24 + PROFILE_POD_SIZE);
    const profileTxDv = new DataView(profileTxBuf.buffer);
    let m8Div1d = 2;
    let m8CkptInterval = 0;
    let m8RecActive = 0;
    let m8ReplayArmed = 0;
    let m8ReplayApplied = 0;
    let m8LastLiveDigest = { tick_u64: '0', sim_time_s: 0.0, fnvLo: 0, fnvHi: 0, fnv64: '0x0000000000000000', sha256: '0'.repeat(64) };
    let m8LastCheckpoints = [];
    let m8LastCmdLog = [];
    let replayReqSeq = 1;
    const pendingReplaySyncs = new Map();

    function sendReplaySync(timeoutOverrideMs = 20000) {
      return new Promise((res, rej) => {
        if (ws.readyState !== WebSocket.OPEN) {
          rej(new Error('Native WebSocket not open for replay sync'));
          return;
        }
        const seq = (replayReqSeq++) >>> 0 || 1;
        const t = setTimeout(() => {
          pendingReplaySyncs.delete(seq);
          rej(new Error(`Timed out waiting for HMRP replay sync (seq=${seq})`));
        }, timeoutOverrideMs);
        pendingReplaySyncs.set(seq, (payload) => {
          clearTimeout(t);
          res(payload);
        });
        sendCmd(CMD_REPLAY_SYNC, 0, 0, 0, seq, 0.0, 0.0);
      });
    }

    function sendReplayLoadEntries(entries, clearFirst = true, timeoutOverrideMs = 20000) {
      return new Promise((res, rej) => {
        if (ws.readyState !== WebSocket.OPEN) {
          rej(new Error('Native WebSocket not open for replay load'));
          return;
        }
        const list = Array.isArray(entries) ? entries : [];
        const seq = (replayReqSeq++) >>> 0 || 1;
        const total = 16 + list.length * 32;
        const buf = new ArrayBuffer(total);
        const u8 = new Uint8Array(buf);
        const dv = new DataView(buf);
        u8[0] = CMD_REPLAY_LOAD_ENTRIES;
        u8[1] = clearFirst ? 1 : 0;
        dv.setUint32(4, seq, true);
        dv.setUint32(8, list.length >>> 0, true);
        for (let i = 0; i < list.length; i++) {
          const ent = list[i];
          const tk = BigInt(ent.tick_u64 || 0);
          const base = 16 + i * 32;
          dv.setUint32(base, Number(tk & 0xFFFFFFFFn) >>> 0, true);
          dv.setUint32(base + 4, Number((tk >> 32n) & 0xFFFFFFFFn) >>> 0, true);
          const raw = (ent.cmd_24B instanceof Uint8Array) ? ent.cmd_24B : m8HexToBytes(ent.cmd_24B);
          u8.set(raw.subarray(0, 24), base + 8);
        }
        const t = setTimeout(() => {
          pendingReplaySyncs.delete(seq);
          rej(new Error(`Timed out waiting for HMRP replay load ACK (seq=${seq})`));
        }, timeoutOverrideMs);
        pendingReplaySyncs.set(seq, (payload) => {
          clearTimeout(t);
          res(payload);
        });
        ws.send(buf);
      });
    }


    function sendProfileFrame(seed = 1) {
      if (ws.readyState !== WebSocket.OPEN) {
        lastProfileRc = SIM_ERR_CONFIG;
        lastProfileErr = 1;
        return null;
      }
      const seq = (profileReqSeq++) >>> 0 || 1;
      profileTxBuf.fill(0, 0, 24);
      profileTxBuf[0] = CMD_CL_APPLY_PROFILE;
      profileTxDv.setUint32(4, (seed >>> 0) || 1, true);
      profileTxDv.setUint32(8, seq, true);
      profileTxDv.setUint32(12, PROFILE_POD_SIZE, true);
      profileTxBuf.set(new Uint8Array(heapBuf, OFF_PROFILE_POD, PROFILE_POD_SIZE), 24);
      lastCtrlSig = '';
      lastLegacySig = '';
      ws.send(profileTxBuf.buffer);
      return seq;
    }

    function clearRings() {
      HEAPF64.fill(0.0, OFF_POSE >>> 3, (OFF_TRACE >>> 3) + TRACE_CAP * TRACE_STRIDE);
      HEAPF32.fill(0.0, OFF_SCOPE >>> 2, (OFF_AUDIO >>> 2) + AUDIO_LEN);
      HEAPF32.fill(0.0, OFF_POSE_F32 >>> 2, (OFF_POSE_F32 >>> 2) + 256);
      HEAPF32.fill(101325.0, OFF_RUN_IN_CELLS >>> 2, (OFF_RUN_EX_CELLS >>> 2) + 16 * RUN_CELL_STRIDE);
      HEAPF32.fill(0.0, OFF_BM_STATE >>> 2, (OFF_BM_STATE >>> 2) + BM_STATE_LEN);
    }

    function sendCmd(op, a = 0, b = 0, c = 0, u32a = 0, f64a = 0.0, f64b = 0.0) {
      if (ws.readyState !== WebSocket.OPEN) return false;
      cmdU8[0] = op & 0xFF;
      cmdU8[1] = a & 0xFF;
      cmdU8[2] = b & 0xFF;
      cmdU8[3] = c & 0xFF;
      cmdDV.setUint32(4, u32a >>> 0, true);
      cmdDV.setFloat64(8, Number(f64a) || 0.0, true);
      cmdDV.setFloat64(16, Number(f64b) || 0.0, true);
      ws.send(cmdBuf);
      return true;
    }

    const mod = {
      isNativeWs: true,
      HEAPF64,
      HEAPF32,
      _onGeomChanged: null,
      _ws_get_native_rt: () => f64Blk[23],
      _ws_get_paused: () => i32Blk[15] | 0,
      _ws_set_paused: (p) => sendCmd(18, p ? 1 : 0),
      _ws_is_open: () => ws.readyState === WebSocket.OPEN,
      _ws_close: () => { try { ws.close(); } catch (_) {} },

      /* Init / Reset / Controls / Stepping */
      _wasm_cl_init: (layout, engType, T_init_K, seed) => {
        lastCtrlSig = '';
        lastLegacySig = '';
        lastExecSteps = 0;
        f64Blk[0] = 0.0;
        f64Blk[6] = 0.0;
        hdrU32[19] = 0;
        if (sendCmd(1, layout, engType, 0, seed >>> 0, T_init_K, 0.0)) {
          pendingInitAcks++;
        }
        return 0;
      },
      _wasm_cl_reset: (seed) => {
        lastCtrlSig = '';
        lastLegacySig = '';
        lastExecSteps = 0;
        f64Blk[0] = 0.0;
        f64Blk[6] = 0.0;
        hdrU32[19] = 0;
        if (sendCmd(2, 0, 0, 0, seed >>> 0)) {
          pendingInitAcks++;
        }
      },
      _wasm_cl_scope_reset: () => {
        HEAPF32.fill(0.0, OFF_SCOPE >>> 2, (OFF_SCOPE >>> 2) + SCOPE_CAP * SCOPE_CH);
        hdrU32[13] = 0;
        prevScopeWIdx = 0;
        sendCmd(3);
      },
      _wasm_cl_set_controls: (keyRun, keyCrank, pedal, acCmd, dynoNm, clutchEng) => {
        const pVal = Number(pedal) || 0.0;
        const dVal = Number(dynoNm) || 0.0;
        const sig = `${keyRun ? 1 : 0}|${keyCrank ? 1 : 0}|${pVal.toFixed(4)}|${acCmd ? 1 : 0}|${dVal.toFixed(2)}|${clutchEng ? 1 : 0}`;
        if (sig === lastCtrlSig) return;
        const c = (acCmd ? 1 : 0) | ((clutchEng ? 1 : 0) << 1);
        if (sendCmd(4, keyRun ? 1 : 0, keyCrank ? 1 : 0, c, 0, pVal, dVal)) {
          lastCtrlSig = sig;
        }
      },
      _wasm_cl_set_1d_euler: (en) => sendCmd(5, en ? 1 : 0),
      _wasm_cl_get_1d_euler: () => hdrU32[6] | 0,
      _wasm_cl_set_balancer_enabled: (en) => sendCmd(21, en ? 1 : 0),
      _wasm_cl_get_balancer_enabled: () => (HEAPF32[(OFF_BM_STATE >>> 2) + 15] > 0.1 ? 1 : 0),
      _wasm_cl_set_smoke_demo: (id) => sendCmd(6, id | 0),
      _wasm_cl_step_scope_frame: (_dt) => { const s = lastExecSteps; lastExecSteps = 0; return s; },
      _wasm_cl_step_frame: (_dt) => { const s = lastExecSteps; lastExecSteps = 0; return s; },
      _wasm_cl_step_tick: () => { sendCmd(19, 0, 0, 0, 0, 5.0e-5, 0.0); return 0; },

      /* EngineProfilePOD staging & atomic upload */
      _wasm_get_profile_pod_ptr: () => OFF_PROFILE_POD,
      _wasm_get_profile_pod_size: () => PROFILE_POD_SIZE,
      _wasm_get_profile_abi_version: () => PROFILE_ABI_VERSION,
      _wasm_get_last_profile_err: () => lastProfileErr | 0,
      _wasm_apply_profile_pod_seed: (seed) => (sendProfileFrame(seed) !== null ? 0 : SIM_ERR_CONFIG),
      _wasm_apply_profile_pod: () => (sendProfileFrame(1) !== null ? 0 : SIM_ERR_CONFIG),
      _ws_get_last_profile_rc: () => lastProfileRc | 0,
      _ws_apply_profile_pod: (seed = 1) => new Promise((res) => {
        const seq = sendProfileFrame(seed);
        if (seq === null) {
          res({ rc: SIM_ERR_CONFIG, errField: 1 });
          return;
        }
        const ackTimer = setTimeout(() => {
          if (pendingProfileAcks.delete(seq)) {
            res({ rc: SIM_ERR_CONFIG, errField: 0 });
          }
        }, 2000);
        pendingProfileAcks.set(seq, (ack) => {
          clearTimeout(ackTimer);
          res(ack);
        });
      }),

      _wasm_sim_init: (layout, fuelMode, seed) => {
        lastCtrlSig = '';
        lastLegacySig = '';
        lastExecSteps = 0;
        f64Blk[0] = 0.0;
        f64Blk[6] = 0.0;
        hdrU32[19] = 0;
        if (sendCmd(7, layout, fuelMode, 0, seed >>> 0)) {
          pendingInitAcks++;
        }
        return 0;
      },
      _wasm_sim_reset: (seed) => {
        lastCtrlSig = '';
        lastLegacySig = '';
        lastExecSteps = 0;
        f64Blk[0] = 0.0;
        f64Blk[6] = 0.0;
        hdrU32[19] = 0;
        if (sendCmd(20, 0, 0, 0, seed >>> 0)) {
          pendingInitAcks++;
        }
      },
      _wasm_sim_set_controls: (ecu, starter, pedal, brake, visc, boost) => {
        const pVal = Number(pedal) || 0.0;
        const bVal = Number(brake) || 0.0;
        const vVal = Number(visc) || 0.0;
        const boVal = Number(boost) || 0.0;
        const sig = `${ecu ? 1 : 0}|${starter ? 1 : 0}|${pVal.toFixed(4)}|${bVal.toFixed(2)}|${vVal.toFixed(4)}|${boVal.toFixed(3)}`;
        if (sig === lastLegacySig) return;
        const aOk = sendCmd(8, ecu ? 1 : 0, starter ? 1 : 0, 0, 0, pVal, bVal);
        const bOk = sendCmd(9, 0, 0, 0, 0, vVal, boVal);
        if (aOk && bOk) lastLegacySig = sig;
      },
      _wasm_sim_set_physics_mode: (mode) => sendCmd(10, mode | 0),
      _wasm_sim_step_frame: (_dt, _dtFixed) => { const s = lastExecSteps; lastExecSteps = 0; return s; },
      _wasm_sim_step_fixed: (dtFixed) => { sendCmd(19, 0, 0, 0, 0, dtFixed, 0.0); return 0; },

      /* Faults & OBD */
      _wasm_set_engine_fault: (id, val) => sendCmd(11, 0, 0, 0, id >>> 0, val, 0.0),
      _wasm_set_harness_sens_fault: (pin, fault) => sendCmd(12, pin | 0, fault | 0),
      _wasm_set_harness_act_fault: (pin, fault) => sendCmd(13, pin | 0, fault | 0),
      _wasm_set_harness_gnd_corroded: (corr) => sendCmd(14, corr ? 1 : 0),
      _wasm_swap_harness_sens_pins: (a, b) => sendCmd(15, a | 0, b | 0),
      _wasm_clear_dtcs: () => sendCmd(16),
      _wasm_sil_set_fault: (sockId, flags) => sendCmd(17, 0, 0, 0, sockId >>> 0, flags, 0.0),
      // Phase M8 Multi-Rate Divider, Digest, Checkpoints & Deterministic Replay Parity
      _wasm_cl_set_1d_divider: (div1d) => {
        const d = Math.max(1, div1d | 0);
        m8Div1d = d;
        return sendCmd(CMD_CL_SET_1D_DIVIDER, d < 255 ? d : 255, 0, 0, d >>> 0) ? 0 : -1;
      },
      _wasm_cl_get_1d_divider: () => m8Div1d,
      _wasm_cl_step_ticks: (nTicks) => {
        const n = nTicks >>> 0;
        return (n > 0 && sendCmd(CMD_CL_STEP_TICKS, 0, 0, 0, n)) ? 0 : 0;
      },
      _wasm_cl_step_to_tick: (targetLo, targetHi) => {
        const target = (BigInt(targetHi >>> 0) << 32n) | BigInt(targetLo >>> 0);
        if (target <= tickCurrU64) return 0;
        let rem = target - tickCurrU64;
        while (rem > 0n) {
          const chunk = rem > 500000n ? 500000 : Number(rem);
          sendCmd(CMD_CL_STEP_TICKS, 0, 0, 0, chunk >>> 0);
          rem -= BigInt(chunk);
        }
        return 0;
      },
      _wasm_cl_compute_digest: () => { sendCmd(CMD_REPLAY_SYNC, 0, 0, 0, 0); },
      _wasm_cl_get_digest_fnv_lo: () => m8LastLiveDigest.fnvLo >>> 0,
      _wasm_cl_get_digest_fnv_hi: () => m8LastLiveDigest.fnvHi >>> 0,
      _wasm_cl_get_digest_ptr: () => 0,
      _wasm_cl_get_digest_hex_ptr: () => 0,
      _wasm_cl_ckpt_set_interval: (iv) => {
        m8CkptInterval = iv >>> 0;
        sendCmd(CMD_REPLAY_CTRL, 4, 0, 0, m8CkptInterval);
      },
      _wasm_cl_ckpt_get_interval: () => m8CkptInterval >>> 0,
      _wasm_cl_ckpt_capture_now: () => { sendCmd(CMD_REPLAY_CTRL, 5); },
      _wasm_cl_ckpt_clear: () => { m8LastCheckpoints = []; sendCmd(CMD_REPLAY_CTRL, 6); },
      _wasm_cl_ckpt_count: () => m8LastCheckpoints.length >>> 0,
      _wasm_cl_ckpt_drain_copy: () => m8LastCheckpoints.length >>> 0,
      _wasm_cl_ckpt_drain_ptr: () => 0,
      _wasm_cl_cmd_log_set_active: (active) => {
        m8RecActive = active ? 1 : 0;
        if (m8RecActive) lastCtrlSig = '';
        sendCmd(CMD_REPLAY_CTRL, m8RecActive ? 1 : 2);
      },
      _wasm_cl_cmd_log_is_active: () => m8RecActive,
      _wasm_cl_cmd_log_clear: () => { m8LastCmdLog = []; sendCmd(CMD_REPLAY_CTRL, 3); },
      _wasm_cl_cmd_log_count: () => m8LastCmdLog.length >>> 0,
      _wasm_cl_cmd_log_drain_copy: () => m8LastCmdLog.length >>> 0,
      _wasm_cl_cmd_log_drain_ptr: () => 0,
      _wasm_cl_replay_clear: () => { sendCmd(CMD_REPLAY_CTRL, 7); },
      _wasm_cl_replay_stage_ptr: () => 0,
      _wasm_cl_replay_stage_cap: () => 1024,
      _wasm_cl_replay_commit_stage: () => 0,
      _wasm_cl_cmd24_stage_ptr: () => 0,
      _wasm_cl_replay_append_staged: () => 0,
      _wasm_cl_apply_cmd24_staged: () => 0,
      _wasm_cl_replay_set_armed: (armed) => {
        m8ReplayArmed = armed ? 1 : 0;
        sendCmd(CMD_REPLAY_CTRL, 8, 0, 0, m8ReplayArmed);
      },
      _wasm_cl_replay_is_armed: () => m8ReplayArmed,
      _wasm_cl_replay_applied_count: () => m8ReplayApplied >>> 0,
      _ws_replay_sync: (timeoutMs) => sendReplaySync(timeoutMs),
      _ws_replay_load_entries: (entries, clearFirst = true, timeoutMs) => sendReplayLoadEntries(entries, clearFirst, timeoutMs),


      /* Buffer pointers & ring metadata */
      _wasm_get_pose_ptr: () => OFF_POSE,
      _wasm_get_pose_f32_ptr: () => OFF_POSE_F32,
      _wasm_pack_pose_f32: () => {
        const n = Math.min(16, hdrU32[7] | 0);
        const s = Math.min(16, hdrU32[8] | 0);
        const total = n * s;
        const srcBase = OFF_POSE >>> 3;
        const dstBase = OFF_POSE_F32 >>> 2;
        for (let i = 0; i < total; i++) HEAPF32[dstBase + i] = Math.fround(HEAPF64[srcBase + i]);
      },
      _wasm_get_pose_stride: () => hdrU32[8] | 0,
      _wasm_get_tick_lo: () => Number(tickCurrU64 & 0xFFFFFFFFn) >>> 0,
      _wasm_get_tick_hi: () => Number((tickCurrU64 >> 32n) & 0xFFFFFFFFn) >>> 0,
      _wasm_get_tick_u64_f64: () => Number(tickCurrU64),
      _wasm_get_tick_prev_lo: () => Number(tickPrevU64 & 0xFFFFFFFFn) >>> 0,
      _wasm_get_tick_prev_hi: () => Number((tickPrevU64 >> 32n) & 0xFFFFFFFFn) >>> 0,
      _wasm_get_tick_prev_u64_f64: () => Number(tickPrevU64),
      _wasm_get_t_prev_s: () => tPrevS,
      _wasm_get_t_curr_s: () => tCurrS,
      _wasm_get_prev_pose_ptr: () => OFF_PREV_POSE,
      _wasm_get_prev_pose_f32_ptr: () => {
        const n = Math.min(16, hdrU32[7] | 0);
        const s = Math.min(16, hdrU32[8] | 0);
        const total = n * s;
        const srcBase = OFF_PREV_POSE >>> 3;
        const dstBase = OFF_PREV_POSE_F32 >>> 2;
        for (let i = 0; i < total; i++) HEAPF32[dstBase + i] = Math.fround(HEAPF64[srcBase + i]);
        return OFF_PREV_POSE_F32;
      },
      _wasm_get_prev_bm_state_ptr: () => OFF_PREV_BM_STATE,
      _wasm_get_event_count: () => eventCount >>> 0,
      _wasm_get_event_ptr: () => OFF_EVENTS,
      _wasm_clear_events: () => { eventCount = 0; },
      _wasm_get_active_mode: () => hdrU32[4] | 0,
      _wasm_get_trace_ptr: () => OFF_TRACE + (hdrU32[11] & (TRACE_CAP - 1)) * TRACE_STRIDE * 8,
      _wasm_get_trace_ring_ptr: () => OFF_TRACE,
      _wasm_get_trace_ring_cap: () => TRACE_CAP,
      _wasm_get_trace_latest_idx: () => hdrU32[11] | 0,
      _wasm_get_trace_sample_count: () => hdrU32[10] >>> 0,
      _wasm_get_audio_ring_ptr: () => OFF_AUDIO,
      _wasm_get_audio_ring_len: () => AUDIO_LEN,
      _wasm_get_audio_write_idx: () => hdrU32[12] >>> 0,
      _wasm_cl_get_scope_ptr: () => OFF_SCOPE,
      _wasm_cl_get_scope_cap: () => SCOPE_CAP,
      _wasm_cl_get_scope_ch: () => SCOPE_CH,
      _wasm_cl_get_scope_write_idx: () => hdrU32[13] >>> 0,

      /* Geometry & Core Getters */
      _wasm_get_n_cyl: () => hdrU32[7] | 0,
      _wasm_get_physics_mode: () => hdrU32[5] | 0,
      _wasm_get_n_steps: () => hdrU32[9] >>> 0,
      _wasm_get_flags: () => hdrU32[18] >>> 0,
      _wasm_get_sync_state: () => hdrU32[19] | 0,
      _wasm_get_wiebe_terms: () => i32Blk[0],
      _wasm_get_rpm: () => f64Blk[0],
      _wasm_get_map_pa: () => f64Blk[1],
      _wasm_get_turbo_rpm: () => f64Blk[2],
      _wasm_get_tps: () => f64Blk[3],
      _wasm_get_inj_pulse_s: () => f64Blk[4],
      _wasm_get_ign_dwell_s: () => f64Blk[61],
      _wasm_get_etc_duty: () => f64Blk[62],
      _wasm_cl_get_dbw: (idx) => (idx >= 0 && idx < 8) ? dbwBlk[idx] : 0.0,
      _wasm_get_wg_duty: () => f64Blk[63],
      _wasm_get_p_inj_pa: () => f64Blk[5],
      _wasm_get_sim_time: () => f64Blk[6],
      _wasm_get_wall_time: () => f64Blk[60],
      _wasm_get_opacity_pct: () => f64Blk[7],
      _wasm_get_p_rail_pa: () => f64Blk[52],
      _wasm_get_p_boost_pa: () => f64Blk[53],
      _wasm_get_lambda: () => f64Blk[8],
      _wasm_get_t_coolant_k: () => f64Blk[11],
      _wasm_get_t_head_k: () => f64Blk[54],
      _wasm_get_dtc_count: () => (hdrU32[4] === 1 ? i32Blk[1] : 0),
      _wasm_get_mil: () => (hdrU32[4] === 1 ? i32Blk[2] : 0),
      _wasm_get_limp_home: () => (hdrU32[4] === 1 ? i32Blk[3] : (((hdrU32[18] & (1 << 15)) !== 0) ? 1 : 0)),
      _wasm_get_geom_bore: () => f64Blk[34],
      _wasm_get_geom_stroke: () => f64Blk[35],
      _wasm_get_geom_conrod: () => f64Blk[36],
      _wasm_get_geom_s_tdc: () => f64Blk[37],
      _wasm_get_geom_e_pin: () => f64Blk[38],
      _wasm_get_geom_cr: () => f64Blk[39],
      _wasm_get_cyl_bank_angle: (k) => cylBank[k & 15],
      _wasm_get_cyl_pin_phase: (k) => cylPin[k & 15],
      _wasm_get_cyl_z_pos: (k) => cylZ[k & 15],
      _wasm_get_cyl_fire_offset: (k) => cylFire[k & 15],
      _wasm_get_runner_in_p: (k) => runInP[k & 15],
      _wasm_get_runner_ex_p: (k) => runExP[k & 15],
      _wasm_pack_runner_cells_f32: () => {},
      _wasm_get_runner_cell_count: () => (i32Blk[47] | 0),
      _wasm_get_runner_cell_stride: () => RUN_CELL_STRIDE,
      _wasm_get_runner_in_cells_ptr: () => OFF_RUN_IN_CELLS,
      _wasm_get_runner_ex_cells_ptr: () => OFF_RUN_EX_CELLS,
      _wasm_pack_bm_state_f32: () => {},
      _wasm_get_bm_state_len: () => BM_STATE_LEN,
      _wasm_get_bm_state_ptr: () => OFF_BM_STATE,

      /* Phase 5C Getters */
      _wasm_cl_get_rpm: () => f64Blk[0],
      _wasm_cl_get_ecu_rpm: () => f64Blk[56],
      _wasm_cl_get_map_pa: () => f64Blk[1],
      _wasm_cl_get_p_rail_pa: () => f64Blk[52],
      _wasm_cl_get_p_boost_pa: () => f64Blk[53],
      _wasm_cl_get_lambda: () => f64Blk[8],
      _wasm_cl_get_p_oil_pa: () => f64Blk[9],
      _wasm_cl_get_stft: () => f64Blk[10],
      _wasm_cl_get_ltft: () => f64Blk[57],
      _wasm_cl_get_t_coolant_k: () => f64Blk[11],
      _wasm_cl_get_t_head_k: () => f64Blk[54],
      _wasm_cl_get_t_block_k: () => f64Blk[58],
      _wasm_cl_get_t_oil_k: () => f64Blk[59],
      _wasm_cl_get_throt_deg: () => f64Blk[55],
      _wasm_cl_get_v_batt_v: () => f64Blk[12],
      _wasm_cl_get_sim_time_s: () => f64Blk[6],
      _wasm_cl_get_sync_mode: () => hdrU32[19] | 0,
      _wasm_cl_get_exh_temp_k: () => f64Blk[13],
      _wasm_cl_get_exh_mdot_kgs: () => f64Blk[14],
      _wasm_cl_get_crank_torque_nm: () => f64Blk[15],
      _wasm_cl_get_opacity_pct: () => f64Blk[7],
      _wasm_cl_get_extra_telem: (idx) => (idx >= 0 && idx < 10) ? f64Blk[24 + idx] : ((idx >= 10 && idx < 16) ? plumeBlk[idx - 10] : 0.0),
      _wasm_cl_get_cyl_p_bar: (k) => cylPBar[k & 15],
      _wasm_cl_get_cyl_t_k: (k) => cylTK[k & 15],
      _wasm_cl_get_cyl_spark: (k) => cylSpark[k & 15],
      _wasm_cl_get_cyl_inj: (k) => cylInj[k & 15],
      _wasm_cl_get_dtc_count: () => i32Blk[1],
      _wasm_cl_get_mil: () => i32Blk[2],
      _wasm_cl_get_limp_home: () => i32Blk[3],
      _wasm_cl_get_ac_engaged: () => i32Blk[4],
      _wasm_cl_get_knock_flag: () => i32Blk[5],
      _wasm_cl_get_dtc_max: () => dtcMax,
      _wasm_cl_get_dtc_status: (i) => (i >= 0 && i < dtcMax) ? dtcStatus[i] : 0,
      _wasm_cl_get_dtc_debounce: (i) => (i >= 0 && i < dtcMax) ? dtcDebounce[i] : 0,
      _wasm_cl_get_dtc_pcode: (i) => (i >= 0 && i < dtcMax) ? dtcPcode[i] : 0,
      _wasm_cl_get_ff_valid: () => i32Blk[6],
      _wasm_cl_get_ff_pcode: () => i32Blk[7],
      _wasm_cl_get_ff_rpm: () => f64Blk[16],
      _wasm_cl_get_ff_map_pa: () => f64Blk[17],
      _wasm_cl_get_ff_clt_k: () => f64Blk[18],
      _wasm_cl_get_ff_vbatt_v: () => f64Blk[19],
      _wasm_cl_get_ff_lambda: () => f64Blk[20],
      _wasm_cl_get_ff_throt_deg: () => f64Blk[21],
      _wasm_cl_get_ff_time_s: () => f64Blk[22],

      /* SIL Getters */
      _wasm_sil_get_part_count: () => i32Blk[8],
      _wasm_sil_get_default_sock_id: (idx) => {
        if (idx >= 0 && idx < 6) return i32Blk[9 + idx];
        if (idx >= 6 && idx < 11) return silExtSockId[idx - 6];
        if (hdrU32[4] === 1 && idx >= 11 && idx <= 15) return idx;
        return -1;
      },
      _wasm_sil_get_sensor_v: (sockId) => {
        for (let i = 0; i < 6; i++) if (i32Blk[9 + i] === sockId) return f64Blk[40 + i];
        for (let i = 0; i < 5; i++) if (silExtSockId[i] === sockId) return silExtV[i];
        return 0.0;
      },
      _wasm_sil_get_sensor_aux1: (sockId) => {
        for (let i = 0; i < 6; i++) if (i32Blk[9 + i] === sockId) return f64Blk[46 + i];
        for (let i = 0; i < 5; i++) if (silExtSockId[i] === sockId) return silExtAux1[i];
        return 0.0;
      },
    };

    const timer = setTimeout(() => {
      if (!settled) {
        settled = true;
        try { ws.close(); } catch (_) {}
        reject(new Error('Native WebSocket timeout'));
      }
    }, timeoutMs);

    ws.onerror = () => {
      if (!settled) {
        settled = true;
        clearTimeout(timer);
        reject(new Error('Native WebSocket connect error'));
      }
    };

    ws.onclose = () => {
      for (const [, resolveAck] of pendingProfileAcks) {
        resolveAck({ rc: SIM_ERR_CONFIG, errField: 0 });
      }
      pendingProfileAcks.clear();
      if (!settled) {
        settled = true;
        clearTimeout(timer);
        reject(new Error('Native WebSocket closed before handshake snapshot'));
      }
    };

    ws.onmessage = (ev) => {
      const ab = ev.data;
      if (ab instanceof ArrayBuffer && ab.byteLength === 16) {
        const dv16 = new DataView(ab);
        if (dv16.getUint32(0, true) === HMPA_MAGIC) {
          const reqSeq = dv16.getUint32(4, true);
          const rc = dv16.getInt32(8, true);
          const errField = dv16.getInt32(12, true);
          lastProfileRc = rc;
          lastProfileErr = errField;
          const resolveAck = pendingProfileAcks.get(reqSeq);
          if (resolveAck) {
            pendingProfileAcks.delete(reqSeq);
            resolveAck({ rc, errField });
          }
          return;
        }
      }
      if (ab instanceof ArrayBuffer && ab.byteLength >= 96) {
        const dvH = new DataView(ab);
        if (dvH.getUint32(0, true) === HMRP_MAGIC) {
          const u8H = new Uint8Array(ab);
          const reqSeq = dvH.getUint32(8, true);
          m8Div1d = dvH.getUint32(12, true) | 0;
          m8CkptInterval = dvH.getUint32(16, true) >>> 0;
          m8RecActive = dvH.getUint32(20, true) ? 1 : 0;
          m8ReplayArmed = dvH.getUint32(24, true) ? 1 : 0;
          m8ReplayApplied = dvH.getUint32(28, true) >>> 0;
          const nCkpts = dvH.getUint32(32, true) >>> 0;
          const nCmds = dvH.getUint32(36, true) >>> 0;
          const expectedBytes = 96 + nCkpts * 56 + nCmds * 32;
          if (expectedBytes <= ab.byteLength) {
            m8LastLiveDigest = m8ParseDigest(dvH, u8H, 40);
            const checkpoints = new Array(nCkpts);
            let pos = 96;
            for (let i = 0; i < nCkpts; i++) {
              checkpoints[i] = m8ParseDigest(dvH, u8H, pos);
              pos += 56;
            }
            const cmdLog = new Array(nCmds);
            for (let i = 0; i < nCmds; i++) {
              const tkLo = dvH.getUint32(pos, true);
              const tkHi = dvH.getUint32(pos + 4, true);
              cmdLog[i] = {
                tick_u64: ((BigInt(tkHi >>> 0) << 32n) | BigInt(tkLo >>> 0)).toString(),
                cmd_24B: m8BytesToHex(u8H, pos + 8, 24),
              };
              pos += 32;
            }
            m8LastCheckpoints = checkpoints;
            m8LastCmdLog = cmdLog;
            const syncPayload = {
              div1d: m8Div1d,
              ckptIntervalTicks: m8CkptInterval,
              recActive: m8RecActive === 1,
              replayArmed: m8ReplayArmed === 1,
              replayApplied: m8ReplayApplied,
              liveDigest: m8LastLiveDigest,
              checkpoints,
              cmdLog,
            };
            const resolveSync = pendingReplaySyncs.get(reqSeq);
            if (resolveSync) {
              pendingReplaySyncs.delete(reqSeq);
              resolveSync(syncPayload);
            }
          }
          return;
        }
      }
      if (!(ab instanceof ArrayBuffer) || ab.byteLength < 1936) return;

      const u32 = new Uint32Array(ab, 0, 20);
      if (u32[0] !== SIM5_MAGIC) return;

      const simVer     = u32[1];
      const gSeq       = u32[3];
      if (simVer !== 1 && simVer !== SIM5_VERSION_V2) return;
      if (settled && pendingInitAcks > 0) {
        if (gSeq === lastGeomSeq) return;
        pendingInitAcks = Math.max(0, pendingInitAcks - 1);
      }

      const nCyl       = u32[7];
      const pStride    = u32[8];
      const traceLat   = u32[11];
      const audioWIdx  = u32[12];
      const scopeWIdx  = u32[13];
      const audioDelta = u32[14];
      const traceDelta = u32[15];
      const scopeDelta = u32[16];

      if (nCyl < 1 || nCyl > 16 || pStride < 1 || pStride > 16) return;
      const poseCount  = nCyl * pStride;
      const poseBytes  = poseCount * 8;
      const traceBytes = traceDelta * TRACE_STRIDE * 8;
      const scopeBytes = scopeDelta * SCOPE_CH * 4;
      const audioBytes = audioDelta * 4;

      if (poseBytes > (OFF_TRACE - OFF_POSE)) return;
      if (traceDelta > TRACE_CAP || scopeDelta > SCOPE_CAP || audioDelta > AUDIO_LEN) return;
      if (1936 + poseBytes + traceBytes + scopeBytes + audioBytes > ab.byteLength) return;

      const geomChanged = settled && (gSeq !== lastGeomSeq);
      if (geomChanged) {
        clearRings();
        lastExecSteps = 0;
        prevScopeWIdx = 0;
        prevAudioWIdx = 0;
        eventCount = 0;
      } else {
        if (scopeWIdx < prevScopeWIdx) {
          HEAPF32.fill(0.0, OFF_SCOPE >>> 2, (OFF_SCOPE >>> 2) + SCOPE_CAP * SCOPE_CH);
        }
        if (audioWIdx < prevAudioWIdx) {
          HEAPF32.fill(0.0, OFF_AUDIO >>> 2, (OFF_AUDIO >>> 2) + AUDIO_LEN);
        }
      }

      hdrU32.set(u32);
      i32Blk.set(new Int32Array(ab, 80, 48));
      f64Blk.set(new Float64Array(ab, 272, 64));

      let off = 784;
      cylBank.set(new Float64Array(ab, off, 16)); off += 128;
      cylPin.set(new Float64Array(ab, off, 16));  off += 128;
      cylZ.set(new Float64Array(ab, off, 16));    off += 128;
      cylFire.set(new Float64Array(ab, off, 16)); off += 128;
      runInP.set(new Float64Array(ab, off, 16));  off += 128;
      runExP.set(new Float64Array(ab, off, 16));  off += 128;
      cylPBar.set(new Float64Array(ab, off, 16)); off += 128;
      cylTK.set(new Float64Array(ab, off, 16));   off += 128;
      cylSpark.set(new Int32Array(ab, off, 16));  off += 64;
      cylInj.set(new Int32Array(ab, off, 16));    off += 64;

      lastExecSteps += u32[17];
      prevScopeWIdx  = scopeWIdx;
      prevAudioWIdx  = audioWIdx;

      // 5a. Pose float64 -> HEAPF64[OFF_POSE]
      if (poseBytes > 0) {
        HEAPF64.set(new Float64Array(ab, off, poseCount), OFF_POSE >>> 3);
        off += poseBytes;
      }

      // 5b. Trace delta -> HEAPF64[OFF_TRACE]
      if (traceDelta > 0) {
        const src = new Float64Array(ab, off, traceDelta * TRACE_STRIDE);
        const base = OFF_TRACE >>> 3;
        for (let j = 0; j < traceDelta; j++) {
          const slot = (traceLat + 1 + TRACE_CAP - traceDelta + j) & (TRACE_CAP - 1);
          HEAPF64.set(src.subarray(j * TRACE_STRIDE, (j + 1) * TRACE_STRIDE), base + slot * TRACE_STRIDE);
        }
        off += traceBytes;
      }

      // 5c. Scope delta -> HEAPF32[OFF_SCOPE]
      if (scopeDelta > 0) {
        const src = new Float32Array(ab, off, scopeDelta * SCOPE_CH);
        const base = OFF_SCOPE >>> 2;
        for (let j = 0; j < scopeDelta; j++) {
          const slot = ((scopeWIdx - scopeDelta + j) >>> 0) % SCOPE_CAP;
          HEAPF32.set(src.subarray(j * SCOPE_CH, (j + 1) * SCOPE_CH), base + slot * SCOPE_CH);
        }
        off += scopeBytes;
      }

      // 5d. Audio delta -> HEAPF32[OFF_AUDIO]
      if (audioDelta > 0) {
        const src = new Float32Array(ab, off, audioDelta);
        const base = OFF_AUDIO >>> 2;
        for (let j = 0; j < audioDelta; j++) {
          const slot = ((audioWIdx - audioDelta + j) >>> 0) & (AUDIO_LEN - 1);
          HEAPF32[base + slot] = src[j];
        }
        off += audioBytes;
      }

      const dv = new DataView(ab);

      // 5e. OBD-II DTC table (slots 0..7 in i32Blk, slots 8..dtcMax-1 trailing)
      for (let i = 0; i < 8; i++) {
        dtcStatus[i]   = i32Blk[16 + i];
        dtcDebounce[i] = i32Blk[24 + i];
        dtcPcode[i]    = i32Blk[32 + i];
      }
      const rxMax = i32Blk[40];
      dtcMax = (rxMax >= 8 && rxMax <= 32) ? rxMax : 8;
      dtcStatus.fill(0, 8);
      dtcDebounce.fill(0, 8);
      dtcPcode.fill(0, 8);
      for (let i = 8; i < dtcMax && off + 12 <= ab.byteLength; i++) {
        dtcStatus[i]   = dv.getInt32(off + 0, true);
        dtcDebounce[i] = dv.getInt32(off + 4, true);
        dtcPcode[i]    = dv.getInt32(off + 8, true);
        off += 12;
      }

      // 5f. Extended SIL sensors (indices 6..10, alignment-safe DataView reads)
      const extSilCnt = i32Blk[46];
      if (extSilCnt === 5 && off + 80 <= ab.byteLength) {
        for (let i = 0; i < 5; i++) silExtSockId[i] = i32Blk[41 + i];
        for (let i = 0; i < 5; i++) silExtV[i]      = dv.getFloat64(off + i * 8, true);
        for (let i = 0; i < 5; i++) silExtAux1[i]   = dv.getFloat64(off + 40 + i * 8, true);
        off += 80;
      } else {
        silExtSockId.fill(-1);
        silExtV.fill(0.0);
        silExtAux1.fill(0.0);
      }

      // 5g. 1D Euler Runner cell-by-cell pressures -> HEAPF32[OFF_RUN_IN_CELLS / OFF_RUN_EX_CELLS]
      const nRunCells = i32Blk[47] | 0;
      const nCylRx = Math.max(1, Math.min(16, hdrU32[7] | 0));
      const runBytes = nCylRx * nRunCells * 2 * 4;
      if (nRunCells > 0 && nRunCells <= RUN_CELL_STRIDE && off + runBytes <= ab.byteLength) {
        const inBase = OFF_RUN_IN_CELLS >>> 2;
        const exBase = OFF_RUN_EX_CELLS >>> 2;
        for (let k = 0; k < nCylRx; k++) {
          const rowOff = inBase + k * RUN_CELL_STRIDE;
          for (let c = 0; c < nRunCells; c++) {
            HEAPF32[rowOff + c] = dv.getFloat32(off, true);
            off += 4;
          }
        }
        for (let k = 0; k < nCylRx; k++) {
          const rowOff = exBase + k * RUN_CELL_STRIDE;
          for (let c = 0; c < nRunCells; c++) {
            HEAPF32[rowOff + c] = dv.getFloat32(off, true);
            off += 4;
          }
        }
      }

      // 5h. Balance Shaft, Dynamic CG & 6-DOF Mount State -> HEAPF32[OFF_BM_STATE]
      let hasBm = false;
      if (off + BM_STATE_LEN * 4 <= ab.byteLength) {
        const bmBase = OFF_BM_STATE >>> 2;
        for (let i = 0; i < BM_STATE_LEN; i++) {
          HEAPF32[bmBase + i] = dv.getFloat32(off, true);
          off += 4;
        }
        hasBm = true;
      } else {
        HEAPF32.fill(0.0, OFF_BM_STATE >>> 2, (OFF_BM_STATE >>> 2) + BM_STATE_LEN);
      }

      // 5i & 5j. SIM5 v2 Canonical Snapshot Metadata (tick_prev/curr_u64, t_prev/curr_s, prevPose, prevBmState) + SimEvent[]
      if (simVer >= SIM5_VERSION_V2 && off + 32 <= ab.byteLength) {
        const rxTickPrev = dv.getBigUint64(off + 0, true);
        const rxTickCurr = dv.getBigUint64(off + 8, true);
        const rxTPrev = dv.getFloat64(off + 16, true);
        const rxTCurr = dv.getFloat64(off + 24, true);
        off += 32;

        if (Number.isFinite(rxTPrev) && Number.isFinite(rxTCurr) &&
            rxTPrev >= 0.0 && rxTCurr >= rxTPrev && rxTickCurr >= rxTickPrev) {
          tickPrevU64 = rxTickPrev;
          tickCurrU64 = rxTickCurr;
          tPrevS = rxTPrev;
          tCurrS = rxTCurr;
        }

        if (poseBytes > 0 && off + poseBytes <= ab.byteLength) {
          const prevBase = OFF_PREV_POSE >>> 3;
          let poseOk = true;
          for (let i = 0; i < poseCount; i++) {
            const v = dv.getFloat64(off + i * 8, true);
            if (!Number.isFinite(v)) {
              poseOk = false;
              break;
            }
          }
          if (poseOk) {
            for (let i = 0; i < poseCount; i++) {
              HEAPF64[prevBase + i] = dv.getFloat64(off + i * 8, true);
            }
          }
          off += poseBytes;
        } else {
          HEAPF64.copyWithin(OFF_PREV_POSE >>> 3, OFF_POSE >>> 3, (OFF_POSE >>> 3) + poseCount);
        }

        if (hasBm && off + BM_STATE_LEN * 4 <= ab.byteLength) {
          const prevBmBase = OFF_PREV_BM_STATE >>> 2;
          for (let i = 0; i < BM_STATE_LEN; i++) {
            HEAPF32[prevBmBase + i] = dv.getFloat32(off + i * 4, true);
          }
          off += BM_STATE_LEN * 4;
        } else {
          HEAPF32.copyWithin(OFF_PREV_BM_STATE >>> 2, OFF_BM_STATE >>> 2, (OFF_BM_STATE >>> 2) + BM_STATE_LEN);
        }

        if (off + 8 <= ab.byteLength) {
          const rxEvCnt = dv.getUint32(off, true);
          off += 8;
          if (rxEvCnt > 0 && rxEvCnt <= SIM_EVENT_CAP && (off + rxEvCnt * SIM_EVENT_STRIDE) <= ab.byteLength) {
            const rxBytes = rxEvCnt * SIM_EVENT_STRIDE;
            if (eventCount + rxEvCnt > SIM_EVENT_CAP) {
              const drop = (eventCount + rxEvCnt) - SIM_EVENT_CAP;
              if (drop >= eventCount) {
                eventCount = 0;
              } else {
                const keepBytes = (eventCount - drop) * SIM_EVENT_STRIDE;
                HEAPU8.copyWithin(OFF_EVENTS, OFF_EVENTS + drop * SIM_EVENT_STRIDE, OFF_EVENTS + eventCount * SIM_EVENT_STRIDE);
                eventCount -= drop;
                void keepBytes;
              }
            }
            HEAPU8.set(new Uint8Array(ab, off, rxBytes), OFF_EVENTS + eventCount * SIM_EVENT_STRIDE);
            eventCount += rxEvCnt;
            off += rxBytes;
          }
        }
        // 5k. M10 DBW diag trailing section (8 x f64)
        if (off + 64 <= ab.byteLength) {
          for (let i = 0; i < 8; i++) dbwBlk[i] = dv.getFloat64(off + i * 8, true);
          off += 64;
        }
        // 5l. M10 plume diag trailing section (6 x f64)
        if (off + 48 <= ab.byteLength) {
          for (let i = 0; i < 6; i++) plumeBlk[i] = dv.getFloat64(off + i * 8, true);
          off += 48;
        }
      } else {
        tickPrevU64 = BigInt(u32[9] >>> 0);
        tickCurrU64 = tickPrevU64;
        tPrevS = f64Blk[6];
        tCurrS = tPrevS;
        HEAPF64.copyWithin(OFF_PREV_POSE >>> 3, OFF_POSE >>> 3, (OFF_POSE >>> 3) + poseCount);
        HEAPF32.copyWithin(OFF_PREV_BM_STATE >>> 2, OFF_BM_STATE >>> 2, (OFF_BM_STATE >>> 2) + BM_STATE_LEN);
      }

      if (!settled) {
        settled = true;
        lastGeomSeq = gSeq;
        clearTimeout(timer);
        resolve(mod);
      } else if (geomChanged) {
        lastGeomSeq = gSeq;
        if (typeof mod._onGeomChanged === 'function') {
          mod._onGeomChanged();
        }
      }
    };
  });
}
