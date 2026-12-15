import assert from 'node:assert/strict';
import crypto from 'node:crypto';
import fs from 'node:fs';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import { execFileSync, spawn } from 'node:child_process';

import createEngineCore from '../web/engine_core.mjs';
import { createNativeWsModule } from '../web/ws_bridge.js';
import {
  ENGINE_PROFILE_ABI_VERSION,
  ENGINE_PROFILE_MAGIC,
  ENGINE_PROFILE_POD_LAYOUT,
  ENGINE_PROFILE_POD_SIZE,
  SIM_ERR_CONFIG,
  canonicalJsonStringify,
  loadEngineSpecSafe,
} from '../web/engine_spec_loader.js';

const PORT = 18091;
const BIN = process.argv[2] || '/tmp/engine_ws_server';
const PROFILE_FILES = [
  'i4_20l_si_turbo.json',
  'i4_20l_ci_crdi.json',
  'v6_30l_si_na.json',
  'single_05l_si.json',
];

function sleep(ms) {
  return new Promise((r) => setTimeout(r, ms));
}

function httpGetText(reqPath) {
  return new Promise((resolve, reject) => {
    http.get({ host: '127.0.0.1', port: PORT, path: reqPath }, (res) => {
      let body = '';
      res.setEncoding('utf8');
      res.on('data', (chunk) => { body += chunk; });
      res.on('end', () => resolve({ status: res.statusCode, body }));
    }).on('error', reject);
  });
}

function verifyC99LayoutParity() {
  const hdr = fs.readFileSync('src/core_engine_profile.h', 'utf8');
  const m = hdr.match(/typedef struct \{([\s\S]*?)\} EngineProfilePOD;/);
  assert.ok(m, 'EngineProfilePOD struct not found in src/core_engine_profile.h');

  const lines = ['#include "core_engine_profile.h"', '#include <stdio.h>', '#include <stddef.h>', 'int main(void) {'];
  lines.push('printf("SIZE=%zu\\n", sizeof(EngineProfilePOD));');
  for (const field of ENGINE_PROFILE_POD_LAYOUT.fields) {
    lines.push(
      `printf("${field.name}=%zu:%zu\\n", offsetof(EngineProfilePOD, ${field.name}), sizeof(((EngineProfilePOD *)0)->${field.name}));`,
    );
  }
  lines.push('return 0; }');

  const tmpC = path.join(os.tmpdir(), `m2_pod_check_${process.pid}.c`);
  const tmpBin = path.join(os.tmpdir(), `m2_pod_check_${process.pid}`);
  fs.writeFileSync(tmpC, lines.join('\n'), 'utf8');
  try {
    execFileSync('gcc', ['-std=c99', '-Wall', '-Wextra', '-Werror', '-Isrc', tmpC, '-o', tmpBin]);
    const stdout = execFileSync(tmpBin, [], { encoding: 'utf8' });
    const map = Object.create(null);
    for (const line of stdout.trim().split('\n')) {
      const [k, v] = line.split('=');
      map[k] = v;
    }
    assert.equal(Number(map.SIZE), ENGINE_PROFILE_POD_SIZE, 'C99 sizeof(EngineProfilePOD) mismatch');

    let cursor = 0;
    for (const f of ENGINE_PROFILE_POD_LAYOUT.fields) {
      assert.equal(f.offset, cursor, `JS layout gap/overlap at ${f.name}`);
      const [cOff, cBytes] = map[f.name].split(':').map(Number);
      assert.equal(f.offset, cOff, `Offset drift on ${f.name}: JS=${f.offset} vs C99=${cOff}`);
      assert.equal(f.bytes, cBytes, `Byte size drift on ${f.name}: JS=${f.bytes} vs C99=${cBytes}`);
      cursor += f.bytes;
    }
    assert.equal(cursor, ENGINE_PROFILE_POD_SIZE, 'Total covered bytes !== ENGINE_PROFILE_POD_SIZE');
  } finally {
    if (fs.existsSync(tmpC)) fs.unlinkSync(tmpC);
    if (fs.existsSync(tmpBin)) fs.unlinkSync(tmpBin);
  }
}

function stepWasmSeconds(wasm, sec) {
  const dtFrame = 1.0 / 60.0;
  let rem = sec;
  while (rem > 1e-9) {
    const f = Math.min(dtFrame, rem);
    wasm._wasm_cl_step_scope_frame(f);
    rem -= f;
  }
}

async function run() {
  console.log('=== M2 Spec Pipeline E2E Verification (Schema -> Lowerer -> WASM + Native WS) ===');

  // 1. C99 <-> JS POD Offset Parity (all 157 fields, 7472 B)
  verifyC99LayoutParity();
  console.log(`  M2-E2E-1 (ABI Offsets)  : ${ENGINE_PROFILE_POD_LAYOUT.fields.length} fields covered, size=${ENGINE_PROFILE_POD_SIZE}B, C99==JS 100% -> PASS`);

  // 2. Host Validation & Canonical SHA-256 Lowering + Rejection (Zero Silent Clamping)
  const loadedSpecs = {};
  for (const fname of PROFILE_FILES) {
    const raw = fs.readFileSync(path.join('profiles', fname), 'utf8');
    const res = loadEngineSpecSafe(raw);
    assert.equal(res.ok, true, `Failed to load ${fname}: ${res.message}`);
    assert.equal(res.podBytes.byteLength, ENGINE_PROFILE_POD_SIZE);
    const nodeSha = crypto.createHash('sha256').update(canonicalJsonStringify(res.spec)).digest('hex');
    assert.equal(res.sha256Hex, nodeSha, `SHA-256 mismatch for ${fname}`);
    const dv = new DataView(res.podBuffer);
    assert.equal(dv.getUint32(0, true), ENGINE_PROFILE_MAGIC);
    assert.equal(dv.getUint32(4, true), ENGINE_PROFILE_ABI_VERSION);
    assert.equal(dv.getUint32(8, true), ENGINE_PROFILE_POD_SIZE);
    loadedSpecs[fname] = res;
  }

  // Rejection cases: syntax error, unknown field, out-of-range, l<=r+|e|, non-monotonic axis, cells<4
  assert.equal(loadEngineSpecSafe('{bad json').ok, false);

  const baseSpec = JSON.parse(fs.readFileSync('profiles/i4_20l_si_turbo.json', 'utf8'));

  const extraPropSpec = structuredClone(baseSpec);
  extraPropSpec.unexpectedField = 123;
  assert.equal(loadEngineSpecSafe(extraPropSpec).ok, false);

  const lowBoreSpec = structuredClone(baseSpec);
  lowBoreSpec.crankConrodPiston.boreM = 0.005;
  assert.equal(loadEngineSpecSafe(lowBoreSpec).ok, false);

  const singSpec = structuredClone(baseSpec);
  singSpec.crankConrodPiston.conrodLengthM = 0.044;
  assert.equal(loadEngineSpecSafe(singSpec).ok, false);

  const badAxisSpec = structuredClone(baseSpec);
  badAxisSpec.ecuCalibration.rpmAxis[2] = badAxisSpec.ecuCalibration.rpmAxis[1];
  assert.equal(loadEngineSpecSafe(badAxisSpec).ok, false);

  const badCellsSpec = structuredClone(baseSpec);
  badCellsSpec.gasPath1D.intakeRunner.nCells = 3;
  assert.equal(loadEngineSpecSafe(badCellsSpec).ok, false);

  console.log('  M2-E2E-2 (JS Lowerer)   : 4/4 canonical profiles lowered + SHA-256 parity; 6/6 invalid specs rejected cleanly -> PASS');

  // 3. WASM Profile Apply + Atomic Rejection + Multi-Engine Response Parity
  const wasm = await createEngineCore();
  assert.equal(wasm._wasm_get_profile_pod_size(), ENGINE_PROFILE_POD_SIZE);
  assert.equal(wasm._wasm_get_profile_abi_version(), ENGINE_PROFILE_ABI_VERSION);

  const wasmResults = {};
  for (const fname of PROFILE_FILES) {
    const res = loadedSpecs[fname];
    const ptr = wasm._wasm_get_profile_pod_ptr();
    new Uint8Array(wasm.HEAPF64.buffer, ptr, ENGINE_PROFILE_POD_SIZE).set(res.podBytes);
    const rc = wasm._wasm_apply_profile_pod_seed(99);
    assert.equal(rc, 0, `WASM rejected ${fname}: rc=${rc} err=${wasm._wasm_get_last_profile_err()}`);
    wasm._wasm_cl_scope_reset();
    wasm._wasm_cl_set_controls(1, 1, 0.25, 0, 0.0, 0);
    stepWasmSeconds(wasm, 0.80);
    wasmResults[fname] = {
      nCyl: wasm._wasm_get_n_cyl(),
      bore: wasm._wasm_get_geom_bore(),
      stroke: wasm._wasm_get_geom_stroke(),
      cr: wasm._wasm_get_geom_cr(),
      rpm: wasm._wasm_get_rpm(),
      sync: wasm._wasm_get_sync_state(),
      flags: wasm._wasm_get_flags(),
    };
    assert.ok(wasmResults[fname].rpm > 400, `${fname} failed to fire/spin up: rpm=${wasmResults[fname].rpm}`);
    assert.equal(wasmResults[fname].sync, 2, `${fname} failed 720-deg sync: sync=${wasmResults[fname].sync}`);
    assert.equal(
      wasmResults[fname].flags & (0x03000000 | 0x00020F80),
      0,
      `${fname} critical/fault flags latched: 0x${wasmResults[fname].flags.toString(16)}`,
    );
  }
  assert.equal(wasmResults['i4_20l_si_turbo.json'].nCyl, 4);
  assert.equal(wasmResults['i4_20l_ci_crdi.json'].cr, 17.5);
  assert.equal(wasmResults['v6_30l_si_na.json'].nCyl, 6);
  assert.equal(wasmResults['single_05l_si.json'].nCyl, 1);

  // Bypass JS validator and send corrupted POD (NaN bore) to WASM to test C99 atomic preservation
  const preCorruptNc = wasm._wasm_get_n_cyl();
  const preCorruptCr = wasm._wasm_get_geom_cr();
  const corruptPod = new Uint8Array(loadedSpecs['v6_30l_si_na.json'].podBytes);
  new DataView(corruptPod.buffer).setFloat64(1488, Number.NaN, true); // bore_m = NaN
  new Uint8Array(wasm.HEAPF64.buffer, wasm._wasm_get_profile_pod_ptr(), ENGINE_PROFILE_POD_SIZE).set(corruptPod);
  const corruptRc = wasm._wasm_apply_profile_pod_seed(99);
  assert.equal(corruptRc, SIM_ERR_CONFIG);
  assert.notEqual(wasm._wasm_get_last_profile_err(), 0);
  assert.equal(wasm._wasm_get_n_cyl(), preCorruptNc);
  assert.equal(wasm._wasm_get_geom_cr(), preCorruptCr);

  console.log(
    `  M2-E2E-3 (WASM Core)    : SI_I4(${wasmResults['i4_20l_si_turbo.json'].nCyl}C,${wasmResults['i4_20l_si_turbo.json'].rpm.toFixed(0)}RPM) ` +
    `CI_I4(CR=${wasmResults['i4_20l_ci_crdi.json'].cr}) V6(${wasmResults['v6_30l_si_na.json'].nCyl}C) ` +
    `1CYL(${wasmResults['single_05l_si.json'].nCyl}C) CorruptPOD->SIM_ERR_CONFIG (preserved V6/1CYL) -> PASS`,
  );

  // 4. Native WebSocket Server E2E (HTTP /profiles + WS Upload + Atomic Rejection + Multi-Profile Switch)
  const srv = spawn(BIN, [String(PORT), 'web'], { stdio: ['ignore', 'pipe', 'pipe'] });
  try {
    await new Promise((resolve, reject) => {
      const t = setTimeout(() => reject(new Error('Native server start timeout')), 5000);
      srv.stdout.on('data', (d) => {
        if (d.toString().includes('listening')) { clearTimeout(t); resolve(); }
      });
      srv.on('exit', (code) => { clearTimeout(t); reject(new Error(`Server exited early: ${code}`)); });
    });

    const profHttp = await httpGetText('/profiles/v6_30l_si_na.json');
    assert.equal(profHttp.status, 200, `Expected 200 for /profiles/v6_30l_si_na.json, got ${profHttp.status}`);
    const profTrav = await httpGetText('/profiles/../src/wasm_bridge.c');
    assert.equal(profTrav.status, 403, `Expected 403 on traversal, got ${profTrav.status}`);

    const wsMod = await createNativeWsModule(`ws://127.0.0.1:${PORT}/ws`, 1500);
    let geomEvents = 0;
    wsMod._onGeomChanged = () => { geomEvents++; };

    // Apply V6 over Native WS
    new Uint8Array(wsMod.HEAPF64.buffer, wsMod._wasm_get_profile_pod_ptr(), ENGINE_PROFILE_POD_SIZE)
      .set(loadedSpecs['v6_30l_si_na.json'].podBytes);
    const ackV6 = await wsMod._ws_apply_profile_pod(99);
    assert.equal(ackV6.rc, 0, `WS V6 apply failed: rc=${ackV6.rc} err=${ackV6.errField}`);
    await sleep(40);
    assert.equal(wsMod._wasm_get_n_cyl(), 6);
    assert.ok(Math.abs(wsMod._wasm_get_geom_cr() - 11.2) < 1e-6);
    assert.ok(geomEvents >= 1, 'Expected _onGeomChanged on V6 apply');

    // Attempt invalid POD upload over WS (corrupt conrod singularity) -> must reject and preserve V6
    const geomBeforeBad = geomEvents;
    const wsBadPod = new Uint8Array(loadedSpecs['i4_20l_si_turbo.json'].podBytes);
    new DataView(wsBadPod.buffer).setFloat64(1504, 0.020, true); // conrod_length_m invalid
    new Uint8Array(wsMod.HEAPF64.buffer, wsMod._wasm_get_profile_pod_ptr(), ENGINE_PROFILE_POD_SIZE).set(wsBadPod);
    const ackBad = await wsMod._ws_apply_profile_pod(99);
    assert.equal(ackBad.rc, SIM_ERR_CONFIG);
    assert.notEqual(ackBad.errField, 0);
    await sleep(40);
    assert.equal(wsMod._wasm_get_n_cyl(), 6, 'Native WS state mutated on rejected POD');
    assert.ok(Math.abs(wsMod._wasm_get_geom_cr() - 11.2) < 1e-6);
    assert.equal(geomEvents, geomBeforeBad, 'Invalid POD should not bump geomSeq');

    // Switch to CRDI I4 & 1-Cyl over Native WS and check WASM == WS geometry parity
    for (const fn of ['i4_20l_ci_crdi.json', 'single_05l_si.json', 'i4_20l_si_turbo.json']) {
      new Uint8Array(wsMod.HEAPF64.buffer, wsMod._wasm_get_profile_pod_ptr(), ENGINE_PROFILE_POD_SIZE)
        .set(loadedSpecs[fn].podBytes);
      const ack = await wsMod._ws_apply_profile_pod(99);
      assert.equal(ack.rc, 0, `WS ${fn} apply failed`);
      await sleep(30);
      assert.equal(wsMod._wasm_get_n_cyl(), wasmResults[fn].nCyl);
      assert.ok(Math.abs(wsMod._wasm_get_geom_bore() - wasmResults[fn].bore) < 1e-9);
      assert.ok(Math.abs(wsMod._wasm_get_geom_stroke() - wasmResults[fn].stroke) < 1e-9);
      assert.ok(Math.abs(wsMod._wasm_get_geom_cr() - wasmResults[fn].cr) < 1e-9);
    }

    wsMod._ws_close();
    console.log('  M2-E2E-4 (Native WS)    : HTTP /profiles OK; V6/CI/1CYL/SI switches + corrupt POD reject (V6 preserved) -> PASS');
  } finally {
    srv.kill('SIGTERM');
    await sleep(100);
  }

  console.log('M2 Spec Pipeline E2E Summary: 4/4 PASS | OVERALL: PASS');
}

run().catch((err) => {
  console.error('M2 Spec Pipeline E2E FAIL:', err);
  process.exit(1);
});
