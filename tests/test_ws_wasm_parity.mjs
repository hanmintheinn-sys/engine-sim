import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import createEngineCore from '../web/engine_core.mjs';
import { createNativeWsModule } from '../web/ws_bridge.js';

const PORT = 18090;
const BIN  = process.argv[2] || '/tmp/engine_ws_server';

function sleep(ms) {
  return new Promise((r) => setTimeout(r, ms));
}

async function waitUntil(pred, timeoutMs = 4000, pollMs = 15, label = 'condition') {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    if (pred()) return;
    await sleep(pollMs);
  }
  throw new Error(`Timeout waiting for: ${label}`);
}

function stepWasmSeconds(m, seconds) {
  const dtFrame = 1.0 / 60.0;
  let rem = seconds;
  while (rem > 1e-9) {
    const f = Math.min(dtFrame, rem);
    m._wasm_cl_step_scope_frame(f);
    rem -= f;
  }
}

function readDtcSnapshot(m) {
  const max = m._wasm_cl_get_dtc_max();
  const slots = [];
  for (let i = 0; i < max; i++) {
    slots.push({
      idx: i,
      status: m._wasm_cl_get_dtc_status(i),
      pcode: m._wasm_cl_get_dtc_pcode(i),
      debounce: m._wasm_cl_get_dtc_debounce(i),
    });
  }
  return {
    max,
    count: m._wasm_cl_get_dtc_count(),
    mil: m._wasm_cl_get_mil(),
    limp: m._wasm_cl_get_limp_home(),
    ffValid: m._wasm_cl_get_ff_valid(),
    ffPcode: m._wasm_cl_get_ff_pcode(),
    ffRpm: m._wasm_cl_get_ff_rpm(),
    ffMap: m._wasm_cl_get_ff_map_pa(),
    ffClt: m._wasm_cl_get_ff_clt_k(),
    ffVbatt: m._wasm_cl_get_ff_vbatt_v(),
    ffLambda: m._wasm_cl_get_ff_lambda(),
    ffThrot: m._wasm_cl_get_ff_throt_deg(),
    ffTime: m._wasm_cl_get_ff_time_s(),
    slots,
  };
}

function assertAllGettersFinite(m, label) {
  const vals = [
    m._wasm_get_rpm(),
    m._wasm_cl_get_rpm(),
    m._wasm_cl_get_ecu_rpm(),
    m._wasm_get_map_pa(),
    m._wasm_cl_get_map_pa(),
    m._wasm_cl_get_p_rail_pa(),
    m._wasm_cl_get_p_boost_pa(),
    m._wasm_cl_get_p_oil_pa(),
    m._wasm_cl_get_v_batt_v(),
    m._wasm_cl_get_t_coolant_k(),
    m._wasm_cl_get_t_head_k(),
    m._wasm_cl_get_t_block_k(),
    m._wasm_cl_get_t_oil_k(),
    m._wasm_cl_get_throt_deg(),
    m._wasm_cl_get_lambda(),
    m._wasm_cl_get_stft(),
    m._wasm_cl_get_ltft(),
    m._wasm_cl_get_sim_time_s(),
    m._wasm_get_sim_time(),
    m._wasm_get_wall_time(),
    m._wasm_get_ign_dwell_s(),
    m._wasm_get_etc_duty(),
    m._wasm_get_wg_duty(),
    m._wasm_cl_get_exh_temp_k(),
    m._wasm_cl_get_exh_mdot_kgs(),
    m._wasm_cl_get_crank_torque_nm(),
    m._wasm_cl_get_opacity_pct(),
  ];
  for (let i = 0; i < vals.length; i++) {
    assert.ok(Number.isFinite(vals[i]), `${label}: getter[${i}] not finite (${vals[i]})`);
  }
  for (let idx = 0; idx <= 10; idx++) {
    const sid = m._wasm_sil_get_default_sock_id(idx);
    assert.equal(sid, idx, `${label}: sil sock[${idx}] mismatch (${sid})`);
    assert.ok(Number.isFinite(m._wasm_sil_get_sensor_v(sid)), `${label}: sil V[${idx}] non-finite`);
    assert.ok(Number.isFinite(m._wasm_sil_get_sensor_aux1(sid)), `${label}: sil aux1[${idx}] non-finite`);
  }
}

async function run() {
  const srv = spawn(BIN, [String(PORT), 'web'], { stdio: ['ignore', 'pipe', 'pipe'] });
  let srvExited = false;
  let wsMod = null;

  srv.on('exit', () => { srvExited = true; });

  try {
    await new Promise((resolve, reject) => {
      const t = setTimeout(() => reject(new Error('Server start timeout')), 5000);
      srv.stdout.on('data', (d) => {
        if (d.toString().includes('listening')) {
          clearTimeout(t);
          resolve();
        }
      });
      srv.stderr.on('data', (d) => {
        // Keep stderr visible on failure if needed
        void d;
      });
      srv.on('exit', (code) => {
        clearTimeout(t);
        reject(new Error(`Server exited early with code ${code}`));
      });
    });

    const wasmMod = await createEngineCore();
    wsMod = await createNativeWsModule(`ws://127.0.0.1:${PORT}/ws`, 3000);

    // =========================================================================
    // (a) Boot + Pause / Single-Step / Resume Sync Check
    // =========================================================================
    assert.equal(wsMod._ws_is_open(), true, 'WS bridge must report open');
    assert.equal(wsMod._wasm_get_active_mode(), 1, 'WS default must be Phase 5C');
    assert.equal(wsMod._wasm_cl_get_dtc_max(), 18, 'WS dtc_max must be 18');

    wasmMod._wasm_cl_init(4, 0, 358.15, 99);
    wasmMod._wasm_cl_scope_reset();

    wsMod._ws_set_paused(1);
    await waitUntil(() => wsMod._ws_get_paused() === 1, 2000, 10, 'WS pause ack');
    let geomAck = false;
    wsMod._onGeomChanged = () => { geomAck = true; };
    wsMod._wasm_cl_init(4, 0, 358.15, 99);
    wsMod._wasm_cl_scope_reset();
    await waitUntil(() => geomAck, 2000, 10, 'WS cl_init geom ack');

    const wsStep0 = wsMod._wasm_get_n_steps();
    await sleep(80);
    assert.equal(wsMod._wasm_get_n_steps(), wsStep0, 'WS must not advance while paused');

    assert.equal(wasmMod._wasm_cl_step_tick(), 0);
    assert.equal(wsMod._wasm_cl_step_tick(), 0);
    await waitUntil(() => wsMod._wasm_get_n_steps() === wsStep0 + 1, 2000, 10, 'WS single-step');
    assert.equal(wasmMod._wasm_get_n_steps(), wsStep0 + 1, 'WASM/WS single-step parity');
    assert.ok(Math.abs(wasmMod._wasm_get_sim_time() - wsMod._wasm_get_sim_time()) < 1e-12);

    wsMod._ws_set_paused(0);
    await waitUntil(() => wsMod._ws_get_paused() === 0 && wsMod._wasm_get_n_steps() > wsStep0 + 2, 2000, 15, 'WS resume');
    console.log('  [a] Boot + Pause/Step/Resume : PASS');

    // =========================================================================
    // (b) Layout / Fuel-System Init + 1D Runner Telemetry Check (1D=ON vs OFF)
    // =========================================================================
    // Quick V6 + CI Diesel geometry & fuel-mode parity check
    wasmMod._wasm_cl_init(8, 1, 358.15, 99);
    geomAck = false;
    wsMod._wasm_cl_init(8, 1, 358.15, 99);
    await waitUntil(() => geomAck && wsMod._wasm_get_n_cyl() === 6, 2000, 10, 'WS V6 CI init');
    assert.equal(wasmMod._wasm_get_n_cyl(), 6);
    assert.equal(wsMod._wasm_get_n_cyl(), 6);
    assert.equal(wasmMod._wasm_get_wiebe_terms(), 2);
    assert.equal(wsMod._wasm_get_wiebe_terms(), 2);
    assert.ok(Math.abs(wasmMod._wasm_get_geom_cr() - wsMod._wasm_get_geom_cr()) < 1e-9);
    assert.ok(Math.abs(wasmMod._wasm_get_cyl_bank_angle(1) - wsMod._wasm_get_cyl_bank_angle(1)) < 1e-9);

    // Switch both to I4 + SI Gasoline and crank -> settle with A/C clutch ON
    wasmMod._wasm_cl_init(4, 0, 358.15, 99);
    wasmMod._wasm_cl_scope_reset();
    geomAck = false;
    wsMod._wasm_cl_init(4, 0, 358.15, 99);
    wsMod._wasm_cl_scope_reset();
    await waitUntil(() => geomAck && wsMod._wasm_get_n_cyl() === 4, 2000, 10, 'WS I4 SI init');

    wasmMod._wasm_cl_set_controls(1, 1, 0.25, 0, 0.0, 0);
    stepWasmSeconds(wasmMod, 0.55);
    wasmMod._wasm_cl_set_controls(1, 0, 0.25, 1, 10.0, 1);
    stepWasmSeconds(wasmMod, 0.50);

    wsMod._wasm_cl_set_controls(1, 1, 0.25, 0, 0.0, 0);
    await waitUntil(() => wsMod._wasm_cl_get_sync_mode() === 2 && wsMod._wasm_get_rpm() > 480.0, 4000, 15, 'WS crank sync');
    wsMod._wasm_cl_set_controls(1, 0, 0.25, 1, 10.0, 1);
    await sleep(450);

    assert.equal(wasmMod._wasm_cl_get_ac_engaged(), 1, 'WASM A/C must engage');
    assert.equal(wsMod._wasm_cl_get_ac_engaged(), 1, 'WS A/C must engage');
    assert.equal(wasmMod._wasm_cl_get_1d_euler(), 1, 'WASM 1D=ON default');
    assert.equal(wsMod._wasm_cl_get_1d_euler(), 1, 'WS 1D=ON default');

    // Measure 1D=ON dynamic runner pressure waves on both runtimes
    let wasmInMin = 1e12, wasmInMax = 0, wasmExMin = 1e12, wasmExMax = 0;
    for (let i = 0; i < 20; i++) {
      stepWasmSeconds(wasmMod, 1.0 / 60.0);
      const pin = wasmMod._wasm_get_runner_in_p(0);
      const pex = wasmMod._wasm_get_runner_ex_p(0);
      wasmInMin = Math.min(wasmInMin, pin); wasmInMax = Math.max(wasmInMax, pin);
      wasmExMin = Math.min(wasmExMin, pex); wasmExMax = Math.max(wasmExMax, pex);
    }
    let wsInMin = 1e12, wsInMax = 0, wsExMin = 1e12, wsExMax = 0;
    for (let i = 0; i < 20; i++) {
      await sleep(16);
      const pin = wsMod._wasm_get_runner_in_p(0);
      const pex = wsMod._wasm_get_runner_ex_p(0);
      wsInMin = Math.min(wsInMin, pin); wsInMax = Math.max(wsInMax, pin);
      wsExMin = Math.min(wsExMin, pex); wsExMax = Math.max(wsExMax, pex);
    }
    assert.ok(wasmInMax - wasmInMin > 400.0 && wasmExMax - wasmExMin > 400.0, 'WASM 1D=ON wave missing');
    assert.ok(wsInMax - wsInMin > 400.0 && wsExMax - wsExMin > 400.0, 'WS 1D=ON wave missing');

    // Verify 20 kHz scope + 4 kHz audio rings + pose buffer populated
    assert.ok(wasmMod._wasm_cl_get_scope_write_idx() > 1000 && wsMod._wasm_cl_get_scope_write_idx() > 1000);
    assert.ok(wasmMod._wasm_get_audio_write_idx() > 200 && wsMod._wasm_get_audio_write_idx() > 200);
    {
      const wsScopePtr = wsMod._wasm_cl_get_scope_ptr() >>> 2;
      const wsAudPtr = wsMod._wasm_get_audio_ring_ptr() >>> 2;
      const wsPosePtr = wsMod._wasm_get_pose_ptr() >>> 3;
      let scopeEnergy = 0, audEnergy = 0;
      for (let i = 0; i < 200; i++) {
        const sIdx = ((wsMod._wasm_cl_get_scope_write_idx() - 200 + i) >>> 0) % wsMod._wasm_cl_get_scope_cap();
        scopeEnergy += Math.abs(wsMod.HEAPF32[wsScopePtr + sIdx * 8 + 4]);
        const aIdx = ((wsMod._wasm_get_audio_write_idx() - 200 + i) >>> 0) & (wsMod._wasm_get_audio_ring_len() - 1);
        audEnergy += Math.abs(wsMod.HEAPF32[wsAudPtr + aIdx]);
      }
      assert.ok(scopeEnergy > 10.0, 'WS scope ring empty');
      assert.ok(audEnergy > 0.01, 'WS audio ring empty');
      assert.ok(Number.isFinite(wsMod.HEAPF64[wsPosePtr]), 'WS pose buffer invalid');
    }

    // Toggle 1D=OFF and verify runner pressures collapse to plenum pressures
    wasmMod._wasm_cl_set_1d_euler(0);
    stepWasmSeconds(wasmMod, 0.05);
    wsMod._wasm_cl_set_1d_euler(0);
    await waitUntil(() => wsMod._wasm_cl_get_1d_euler() === 0, 2000, 10, 'WS 1D=OFF');
    assert.equal(wasmMod._wasm_cl_get_1d_euler(), 0);
    assert.ok(Math.abs(wasmMod._wasm_get_runner_in_p(0) - wasmMod._wasm_get_map_pa()) < 1.0, 'WASM 1D=OFF in != MAP');
    assert.ok(Math.abs(wsMod._wasm_get_runner_in_p(0) - wsMod._wasm_get_map_pa()) < 1.0, 'WS 1D=OFF in != MAP');
    assert.equal(wsMod._wasm_get_runner_in_p(0), wsMod._wasm_get_runner_in_p(1), 'WS 1D=OFF per-cyl must match');

    // Toggle 1D=ON back on
    wasmMod._wasm_cl_set_1d_euler(1);
    wsMod._wasm_cl_set_1d_euler(1);
    await waitUntil(() => wsMod._wasm_cl_get_1d_euler() === 1, 2000, 10, 'WS 1D=ON restore');
    assertAllGettersFinite(wasmMod, 'WASM');
    assertAllGettersFinite(wsMod, 'WS');
    console.log(`  [b] Layout/1D Telemetry      : PASS (WASM dPin=${((wasmInMax-wasmInMin)*1e-3).toFixed(2)}kPa, WS dPin=${((wsInMax-wsInMin)*1e-3).toFixed(2)}kPa)`);

    // =========================================================================
    // (c) Fault Injection: Legacy (0..7) + Workstream A (8..17) + FF + Clear
    // =========================================================================
    // Inject:
    //   Legacy: HPIN_CLT(5) OPEN -> slot 3 (P0118), HPIN_TPS1(3) SHORT_GND -> slot 5 (P0122, Limp)
    //   WA:     CL_FAULT_OIL_STARVE(10)=0.92 -> slot 12 (P0524, Limp),
    //           CL_FAULT_IGN_OPEN_PRI_CYL0(13)=1.0 -> slot 15 (P0351)
    const injectFaultPack = (m) => {
      m._wasm_set_harness_sens_fault(5, 1); // CLT OPEN -> P0118
      m._wasm_set_harness_sens_fault(3, 2); // TPS1 SHORT_GND -> P0122
      m._wasm_set_engine_fault(10, 0.92);   // OIL_STARVE -> P0524
      m._wasm_set_engine_fault(13, 1.0);    // IGN_OPEN_PRI_CYL0 -> P0351
    };
    const clearFaultPack = (m) => {
      m._wasm_set_harness_sens_fault(5, 0);
      m._wasm_set_harness_sens_fault(3, 0);
      m._wasm_set_engine_fault(10, 0.0);
      m._wasm_set_engine_fault(13, 0.0);
    };

    injectFaultPack(wasmMod);
    stepWasmSeconds(wasmMod, 0.25);

    injectFaultPack(wsMod);
    await waitUntil(() => {
      return wsMod._wasm_cl_get_dtc_status(3) === 2 &&
             wsMod._wasm_cl_get_dtc_status(5) === 2 &&
             wsMod._wasm_cl_get_dtc_status(12) === 2 &&
             wsMod._wasm_cl_get_dtc_status(15) === 2;
    }, 3000, 15, 'WS DTCs 3,5,12,15 confirm');

    const dWasm = readDtcSnapshot(wasmMod);
    const dWs   = readDtcSnapshot(wsMod);

    assert.equal(dWasm.max, 18);
    assert.equal(dWs.max, 18);
    assert.equal(dWasm.mil, 1);
    assert.equal(dWs.mil, 1);
    assert.equal(dWasm.limp, 1);
    assert.equal(dWs.limp, 1);
    assert.equal(dWasm.ffValid, 1);
    assert.equal(dWs.ffValid, 1);
    assert.ok(dWasm.ffPcode > 0 && dWs.ffPcode > 0, 'Freeze-frame trigger P-code must be captured');
    assert.ok(dWasm.ffRpm > 400.0 && dWs.ffRpm > 400.0, 'Freeze-frame RPM must be > 400');

    for (const [slot, expectedP] of [[3, 118], [5, 122], [12, 524], [15, 351]]) {
      assert.equal(dWasm.slots[slot].status, 2, `WASM slot ${slot} not CONFIRMED`);
      assert.equal(dWs.slots[slot].status, 2, `WS slot ${slot} not CONFIRMED`);
      assert.equal(dWasm.slots[slot].pcode, expectedP, `WASM slot ${slot} P-code mismatch`);
      assert.equal(dWs.slots[slot].pcode, expectedP, `WS slot ${slot} P-code mismatch`);
    }
    assert.equal(dWs.count, dWasm.count, 'Confirmed DTC count must match across WASM/WS');

    // Verify SIL socket fault parity on HPIN_IAT (sock_id 8 -> slot 4 P0113)
    {
      const iatSockWasm = wasmMod._wasm_sil_get_default_sock_id(8);
      const iatSockWs   = wsMod._wasm_sil_get_default_sock_id(8);
      assert.equal(iatSockWasm, 8);
      assert.equal(iatSockWs, 8);
      wasmMod._wasm_sil_set_fault(iatSockWasm, 1); // SOCK_FAULT_OPEN -> P0113
      wsMod._wasm_sil_set_fault(iatSockWs, 1);
      stepWasmSeconds(wasmMod, 0.15);
      await waitUntil(() => wsMod._wasm_cl_get_dtc_status(4) === 2, 2000, 15, 'WS IAT SIL fault P0113');
      assert.equal(wasmMod._wasm_cl_get_dtc_status(4), 2);
      assert.equal(wasmMod._wasm_cl_get_dtc_pcode(4), 113);
      assert.equal(wsMod._wasm_cl_get_dtc_pcode(4), 113);
      wasmMod._wasm_sil_set_fault(iatSockWasm, 0);
      wsMod._wasm_sil_set_fault(iatSockWs, 0);
    }

    // Clear faults & DTCs -> verify full recovery on both runtimes
    clearFaultPack(wasmMod);
    stepWasmSeconds(wasmMod, 0.25);
    wasmMod._wasm_clear_dtcs();
    stepWasmSeconds(wasmMod, 0.15);

    clearFaultPack(wsMod);
    await sleep(250);
    wsMod._wasm_clear_dtcs();
    await waitUntil(() => wsMod._wasm_cl_get_dtc_count() === 0 && wsMod._wasm_cl_get_mil() === 0 && wsMod._wasm_cl_get_limp_home() === 0, 2000, 15, 'WS DTC clear recovery');

    const cWasm = readDtcSnapshot(wasmMod);
    const cWs   = readDtcSnapshot(wsMod);
    assert.equal(cWasm.count, 0);
    assert.equal(cWs.count, 0);
    assert.equal(cWasm.mil, 0);
    assert.equal(cWs.mil, 0);
    assert.equal(cWasm.limp, 0);
    assert.equal(cWs.limp, 0);
    assert.equal(cWasm.ffValid, 0);
    assert.equal(cWs.ffValid, 0);

    // Additional Workstream A DTC: CL_FAULT_FUEL_LP_DEAD(11) -> P0087 (slot 11) + recovery
    wasmMod._wasm_set_engine_fault(11, 1.0);
    stepWasmSeconds(wasmMod, 0.20);
    wsMod._wasm_set_engine_fault(11, 1.0);
    await waitUntil(() => wsMod._wasm_cl_get_dtc_status(11) === 2, 2500, 15, 'WS P0087 rail low');
    assert.equal(wasmMod._wasm_cl_get_dtc_status(11), 2);
    assert.equal(wasmMod._wasm_cl_get_dtc_pcode(11), 87);
    assert.equal(wsMod._wasm_cl_get_dtc_pcode(11), 87);
    assert.ok(wasmMod._wasm_cl_get_p_rail_pa() < 0.6e5 && wsMod._wasm_cl_get_p_rail_pa() < 0.6e5);

    wasmMod._wasm_set_engine_fault(11, 0.0);
    stepWasmSeconds(wasmMod, 0.15);
    wasmMod._wasm_clear_dtcs();
    wsMod._wasm_set_engine_fault(11, 0.0);
    await sleep(200);
    wsMod._wasm_clear_dtcs();
    await waitUntil(() => wsMod._wasm_cl_get_dtc_status(11) === 0 && wsMod._wasm_cl_get_dtc_count() === 0, 2000, 15, 'WS P0087 clear');
    assert.equal(wasmMod._wasm_cl_get_dtc_status(11), 0);

    console.log('  [c] Legacy + WA DTCs & Clear : PASS (P0118, P0122, P0113, P0524, P0351, P0087)');

    // =========================================================================
    // (d) Balancer Shafts, Dynamic CG & 6-DOF Mount State Parity (WASM vs WS)
    // =========================================================================
    {
      const bmLenWasm = wasmMod._wasm_get_bm_state_len();
      const bmLenWs   = wsMod._wasm_get_bm_state_len();
      assert.equal(bmLenWasm, 16);
      assert.equal(bmLenWs, 16);
      wasmMod._wasm_pack_bm_state_f32();
      const bmWasm = wasmMod.HEAPF32.subarray(wasmMod._wasm_get_bm_state_ptr() >>> 2, (wasmMod._wasm_get_bm_state_ptr() >>> 2) + 16);
      const bmWs   = wsMod.HEAPF32.subarray(wsMod._wasm_get_bm_state_ptr() >>> 2, (wsMod._wasm_get_bm_state_ptr() >>> 2) + 16);
      for (let i = 0; i < 16; i++) {
        assert.ok(Number.isFinite(bmWasm[i]) && Number.isFinite(bmWs[i]), `bm_state[${i}] non-finite`);
      }
      assert.equal(bmWasm[14] | 0, 1, 'WASM I4 balMode must be 1');
      assert.equal(bmWs[14] | 0, 1, 'WS I4 balMode must be 1');
      assert.equal(wasmMod._wasm_cl_get_balancer_enabled(), 1);
      assert.equal(wsMod._wasm_cl_get_balancer_enabled(), 1);

      const vibOnWasm = bmWasm[11];
      const vibOnWs   = bmWs[11];
      wasmMod._wasm_set_engine_fault(21, 1.0); // CL_FAULT_BAL_BELT_BROKEN
      stepWasmSeconds(wasmMod, 0.25);
      wasmMod._wasm_pack_bm_state_f32();
      wsMod._wasm_set_engine_fault(21, 1.0);
      await waitUntil(() => wsMod.HEAPF32[(wsMod._wasm_get_bm_state_ptr() >>> 2) + 15] < 0.5, 2000, 15, 'WS belt broken');
      await sleep(250);
      assert.ok(bmWasm[11] > vibOnWasm * 2.0, 'WASM belt broken vib must spike');
      assert.ok(bmWs[11] > vibOnWs * 2.0, 'WS belt broken vib must spike');
      assert.equal(wasmMod._wasm_cl_get_balancer_enabled(), 1, 'WASM enabled remains 1 when belt broken');
      assert.equal(wsMod._wasm_cl_get_balancer_enabled(), 1, 'WS enabled remains 1 when belt broken');

      wasmMod._wasm_set_engine_fault(21, 0.0);
      wsMod._wasm_set_engine_fault(21, 0.0);
      wasmMod._wasm_cl_set_balancer_enabled(0);
      wsMod._wasm_cl_set_balancer_enabled(0);
      await waitUntil(() => wsMod._wasm_cl_get_balancer_enabled() === 0, 2000, 15, 'WS balancer disable');
      assert.equal(wasmMod._wasm_cl_get_balancer_enabled(), 0);

      wasmMod._wasm_cl_set_balancer_enabled(1);
      wsMod._wasm_cl_set_balancer_enabled(1);
      await waitUntil(() => wsMod._wasm_cl_get_balancer_enabled() === 1, 2000, 15, 'WS balancer restore');
      console.log(`  [d] Balancer/6-DOF Parity    : PASS (WASM vib=${vibOnWasm.toFixed(2)}->${bmWasm[11].toFixed(2)}, WS vib=${vibOnWs.toFixed(2)}->${bmWs[11].toFixed(2)})`);
    }

    console.log('WASM vs Native WS Parity Gate: PASS');
  } finally {
    if (wsMod) {
      try { wsMod._ws_close(); } catch (_) {}
    }
    if (!srvExited) {
      try { srv.kill('SIGTERM'); } catch (_) {}
      await new Promise((resolve) => {
        const t = setTimeout(() => {
          try { srv.kill('SIGKILL'); } catch (_) {}
          resolve();
        }, 1000);
        srv.once('exit', () => { clearTimeout(t); resolve(); });
      });
    }
  }
}

run().catch((err) => {
  console.error('WASM vs Native WS Parity Gate: FAIL', err);
  process.exit(1);
});
