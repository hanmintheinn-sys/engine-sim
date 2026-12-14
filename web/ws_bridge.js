// Drop-in Binary WebSocket Bridge for Native ARM64 C99 0D+1D Server
// Zero per-frame GC allocations; exposes exact _wasm_* + HEAPF64/HEAPF32 API.

const SIM5_MAGIC = 0x53494D35;
const TRACE_CAP = 1024;
const TRACE_STRIDE = 16;
const SCOPE_CAP = 2048;
const SCOPE_CH = 8;
const AUDIO_LEN = 4096;

const OFF_POSE  = 0;        // 16 * 16 * 8 = 2048 B (reserve 4096)
const OFF_TRACE = 4096;     // 1024 * 16 * 8 = 131072 B
const OFF_SCOPE = 135168;   // 2048 * 8 * 4 = 65536 B
const OFF_AUDIO = 200704;   // 4096 * 4 = 16384 B
const HEAP_BYTES = 262144;  // 256 KB single static linear buffer

export function createNativeWsModule(wsUrl, timeoutMs = 800) {
  return new Promise((resolve, reject) => {
    let settled = false;
    const ws = new WebSocket(wsUrl);
    ws.binaryType = 'arraybuffer';

    const heapBuf = new ArrayBuffer(HEAP_BYTES);
    const HEAPF64 = new Float64Array(heapBuf);
    const HEAPF32 = new Float32Array(heapBuf);

    const cmdBuf = new ArrayBuffer(24);
    const cmdU8  = new Uint8Array(cmdBuf);
    const cmdDV  = new DataView(cmdBuf);

    // Pre-allocated state arrays
    const hdrU32   = new Uint32Array(20);
    const i32Blk   = new Int32Array(48);
    const f64Blk   = new Float64Array(64);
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
    let dtcMax = 8;

    runInP.fill(101325.0);
    runExP.fill(101325.0);
    cylPBar.fill(1.0);
    cylTK.fill(300.0);

    let lastGeomSeq = 0;
    let lastExecSteps = 0;
    let lastCtrlSig = '';
    let lastLegacySig = '';

    function sendCmd(op, a = 0, b = 0, c = 0, u32a = 0, f64a = 0.0, f64b = 0.0) {
      if (ws.readyState !== WebSocket.OPEN) return;
      cmdU8[0] = op & 0xFF;
      cmdU8[1] = a & 0xFF;
      cmdU8[2] = b & 0xFF;
      cmdU8[3] = c & 0xFF;
      cmdDV.setUint32(4, u32a >>> 0, true);
      cmdDV.setFloat64(8, Number(f64a) || 0.0, true);
      cmdDV.setFloat64(16, Number(f64b) || 0.0, true);
      ws.send(cmdBuf);
    }

    const mod = {
      isNativeWs: true,
      HEAPF64,
      HEAPF32,
      _onGeomChanged: null,
      _ws_get_native_rt: () => f64Blk[23],
      _ws_set_paused: (p) => sendCmd(18, p ? 1 : 0),
      _ws_close: () => { try { ws.close(); } catch (_) {} },

      /* Init / Reset / Controls / Stepping */
      _wasm_cl_init: (layout, engType, T_init_K, seed) => {
        lastCtrlSig = '';
        sendCmd(1, layout, engType, 0, seed >>> 0, T_init_K, 0.0);
        return 0;
      },
      _wasm_cl_reset: (seed) => sendCmd(2, 0, 0, 0, seed >>> 0),
      _wasm_cl_scope_reset: () => sendCmd(3),
      _wasm_cl_set_controls: (keyRun, keyCrank, pedal, acCmd, dynoNm, clutchEng) => {
        const sig = `${keyRun}|${keyCrank}|${pedal.toFixed(4)}|${acCmd}|${dynoNm.toFixed(2)}|${clutchEng}`;
        if (sig === lastCtrlSig) return;
        lastCtrlSig = sig;
        const c = (acCmd ? 1 : 0) | ((clutchEng ? 1 : 0) << 1);
        sendCmd(4, keyRun ? 1 : 0, keyCrank ? 1 : 0, c, 0, pedal, dynoNm);
      },
      _wasm_cl_set_1d_euler: (en) => sendCmd(5, en ? 1 : 0),
      _wasm_cl_get_1d_euler: () => hdrU32[6] | 0,
      _wasm_cl_set_smoke_demo: (id) => sendCmd(6, id | 0),
      _wasm_cl_step_scope_frame: (_dt) => { const s = lastExecSteps; lastExecSteps = 0; return s; },
      _wasm_cl_step_tick: () => { sendCmd(19, 0, 0, 0, 0, 5.0e-5, 0.0); return 0; },

      _wasm_sim_init: (layout, fuelMode, seed) => {
        lastLegacySig = '';
        sendCmd(7, layout, fuelMode, 0, seed >>> 0);
        return 0;
      },
      _wasm_sim_set_controls: (ecu, starter, pedal, brake, visc, boost) => {
        const sig = `${ecu}|${starter}|${pedal.toFixed(4)}|${brake.toFixed(2)}|${visc.toFixed(4)}|${boost.toFixed(3)}`;
        if (sig === lastLegacySig) return;
        lastLegacySig = sig;
        sendCmd(8, ecu ? 1 : 0, starter ? 1 : 0, 0, 0, pedal, brake);
        sendCmd(9, 0, 0, 0, 0, visc, boost);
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

      /* Buffer pointers & ring metadata */
      _wasm_get_pose_ptr: () => OFF_POSE,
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
      _wasm_get_p_inj_pa: () => f64Blk[5],
      _wasm_get_sim_time: () => f64Blk[6],
      _wasm_get_opacity_pct: () => f64Blk[7],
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

      /* Phase 5C Getters */
      _wasm_cl_get_lambda: () => f64Blk[8],
      _wasm_cl_get_p_oil_pa: () => f64Blk[9],
      _wasm_cl_get_stft: () => f64Blk[10],
      _wasm_cl_get_t_coolant_k: () => f64Blk[11],
      _wasm_cl_get_v_batt_v: () => f64Blk[12],
      _wasm_cl_get_exh_temp_k: () => f64Blk[13],
      _wasm_cl_get_exh_mdot_kgs: () => f64Blk[14],
      _wasm_cl_get_crank_torque_nm: () => f64Blk[15],
      _wasm_cl_get_opacity_pct: () => f64Blk[7],
      _wasm_cl_get_extra_telem: (idx) => (idx >= 0 && idx < 10) ? f64Blk[24 + idx] : 0.0,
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
      _wasm_sil_get_default_sock_id: (idx) => (idx >= 0 && idx < 6) ? i32Blk[9 + idx] : -1,
      _wasm_sil_get_sensor_v: (sockId) => {
        for (let i = 0; i < 6; i++) if (i32Blk[9 + i] === sockId) return f64Blk[40 + i];
        return 0.0;
      },
      _wasm_sil_get_sensor_aux1: (sockId) => {
        for (let i = 0; i < 6; i++) if (i32Blk[9 + i] === sockId) return f64Blk[46 + i];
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

    ws.onmessage = (ev) => {
      const ab = ev.data;
      if (!(ab instanceof ArrayBuffer) || ab.byteLength < 1936) return;

      const u32 = new Uint32Array(ab, 0, 20);
      if (u32[0] !== SIM5_MAGIC) return;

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

      const nCyl       = hdrU32[7];
      const pStride    = hdrU32[8];
      const traceLat   = hdrU32[11];
      const audioWIdx  = hdrU32[12];
      const scopeWIdx  = hdrU32[13];
      const audioDelta = hdrU32[14];
      const traceDelta = hdrU32[15];
      const scopeDelta = hdrU32[16];
      lastExecSteps   += hdrU32[17];

      // 5a. Pose float64 -> HEAPF64[OFF_POSE]
      const poseCount = nCyl * pStride;
      if (off + poseCount * 8 <= ab.byteLength) {
        HEAPF64.set(new Float64Array(ab, off, poseCount), OFF_POSE >>> 3);
        off += poseCount * 8;
      }

      // 5b. Trace delta -> HEAPF64[OFF_TRACE]
      if (traceDelta > 0 && off + traceDelta * TRACE_STRIDE * 8 <= ab.byteLength) {
        const src = new Float64Array(ab, off, traceDelta * TRACE_STRIDE);
        const base = OFF_TRACE >>> 3;
        for (let j = 0; j < traceDelta; j++) {
          const slot = (traceLat + 1 + TRACE_CAP - traceDelta + j) & (TRACE_CAP - 1);
          HEAPF64.set(src.subarray(j * TRACE_STRIDE, (j + 1) * TRACE_STRIDE), base + slot * TRACE_STRIDE);
        }
        off += traceDelta * TRACE_STRIDE * 8;
      }

      // 5c. Scope delta -> HEAPF32[OFF_SCOPE]
      if (scopeDelta > 0 && off + scopeDelta * SCOPE_CH * 4 <= ab.byteLength) {
        const src = new Float32Array(ab, off, scopeDelta * SCOPE_CH);
        const base = OFF_SCOPE >>> 2;
        for (let j = 0; j < scopeDelta; j++) {
          const slot = ((scopeWIdx - scopeDelta + j) >>> 0) % SCOPE_CAP;
          HEAPF32.set(src.subarray(j * SCOPE_CH, (j + 1) * SCOPE_CH), base + slot * SCOPE_CH);
        }
        off += scopeDelta * SCOPE_CH * 4;
      }

      // 5d. Audio delta -> HEAPF32[OFF_AUDIO]
      if (audioDelta > 0 && off + audioDelta * 4 <= ab.byteLength) {
        const src = new Float32Array(ab, off, audioDelta);
        const base = OFF_AUDIO >>> 2;
        for (let j = 0; j < audioDelta; j++) {
          const slot = ((audioWIdx - audioDelta + j) >>> 0) & (AUDIO_LEN - 1);
          HEAPF32[base + slot] = src[j];
        }
        off += audioDelta * 4;
      }

      // 5e. OBD-II DTC table (slots 0..7 in i32Blk, slots 8..dtcMax-1 trailing)
      for (let i = 0; i < 8; i++) {
        dtcStatus[i]   = i32Blk[16 + i];
        dtcDebounce[i] = i32Blk[24 + i];
        dtcPcode[i]    = i32Blk[32 + i];
      }
      const rxMax = i32Blk[40];
      dtcMax = (rxMax >= 8 && rxMax <= 32) ? rxMax : 8;
      for (let i = 8; i < dtcMax && off + 12 <= ab.byteLength; i++) {
        const row = new Int32Array(ab, off, 3);
        dtcStatus[i]   = row[0];
        dtcDebounce[i] = row[1];
        dtcPcode[i]    = row[2];
        off += 12;
      }

      const gSeq = hdrU32[3];
      if (!settled) {
        settled = true;
        lastGeomSeq = gSeq;
        clearTimeout(timer);
        resolve(mod);
      } else if (gSeq !== lastGeomSeq) {
        lastGeomSeq = gSeq;
        if (typeof mod._onGeomChanged === 'function') {
          mod._onGeomChanged();
        }
      }
    };
  });
}
