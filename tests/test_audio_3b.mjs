import createEngineCore from '../web/engine_core.mjs';

const FS = 4000.0;
const DT = 1.0 / FS;

function dftMag(samples, freqHz) {
  const N = samples.length;
  let re = 0.0, im = 0.0;
  const w = (2.0 * Math.PI * freqHz) / FS;
  for (let n = 0; n < N; n++) {
    const win = 0.5 - 0.5 * Math.cos((2.0 * Math.PI * n) / (N - 1));
    const x = samples[n] * win;
    re += x * Math.cos(w * n);
    im -= x * Math.sin(w * n);
  }
  return (2.0 * Math.hypot(re, im)) / N;
}

async function main() {
  const m = await createEngineCore();
  const ringPtr = m._wasm_get_audio_ring_ptr();
  const ringLen = m._wasm_get_audio_ring_len();
  const ringView = () => new Float32Array(m.HEAPF32.buffer, ringPtr, ringLen);

  let allPass = true;
  console.log('=== Phase 3B Audio Verification (4 kHz WASM Exhaust Tap) ===');

  // A3B-1: Safe-Boot Silence
  m._wasm_sim_init(4, 0, 99); // I4, SI_PFI
  m._wasm_sim_set_controls(0, 0, 0.0, 0.0, 0.0004, 1.6);
  const idx0 = m._wasm_get_audio_write_idx() >>> 0;
  for (let i = 0; i < 100; i++) m._wasm_sim_step_fixed(DT);
  const idx1 = m._wasm_get_audio_write_idx() >>> 0;
  const rv1 = ringView();
  let maxAbs = 0.0;
  for (let i = idx0; i < idx1; i++) {
    maxAbs = Math.max(maxAbs, Math.abs(rv1[i & (ringLen - 1)]));
  }
  const pass1 = (idx1 - idx0 === 100) && maxAbs === 0.0;
  allPass &&= pass1;
  console.log(`  A3B-1 (Safe-Boot Silence) : steps=${idx1 - idx0} max_abs=${maxAbs.toExponential(1)} -> ${pass1 ? 'PASS' : 'FAIL'}`);

  // A3B-2 & A3B-3: FAST_MVEM & COUPLED_0D_1D across I4 (layout=4) and V8 (layout=9)
  const cases = [
    { name: 'I4 FAST_MVEM',    layout: 4, nCyl: 4, mode: 0 },
    { name: 'V8 FAST_MVEM',    layout: 9, nCyl: 8, mode: 0 },
    { name: 'I4 COUPLED_0D_1D', layout: 4, nCyl: 4, mode: 1 },
    { name: 'V8 COUPLED_0D_1D', layout: 9, nCyl: 8, mode: 1 },
  ];

  let pass2 = true;
  let pass3 = true;

  for (const c of cases) {
    m._wasm_sim_init(c.layout, 0, 99);
    m._wasm_sim_set_physics_mode(c.mode);
    m._wasm_sim_set_controls(1, 1, 0.35, 0.0, 0.0004, 1.6);
    const startIdx = m._wasm_get_audio_write_idx() >>> 0;
    const totalSteps = 4000;
    const captured = new Float32Array(totalSteps);
    for (let i = 0; i < totalSteps; i++) {
      if (i === 1600) m._wasm_sim_set_controls(1, 0, 0.45, 10.0, 0.0004, 1.6);
      m._wasm_sim_step_fixed(DT);
      const curIdx = (m._wasm_get_audio_write_idx() >>> 0) - 1;
      captured[i] = ringView()[curIdx & (ringLen - 1)];
    }
    const endIdx = m._wasm_get_audio_write_idx() >>> 0;
    const rpm = m._wasm_get_rpm();

    let nans = 0, sumSq = 0.0;
    const tail = captured.subarray(totalSteps - 2048);
    for (let i = 0; i < tail.length; i++) {
      const v = tail[i];
      if (!Number.isFinite(v)) nans++;
      else sumSq += v * v;
    }
    const rms = Math.sqrt(sumSq / tail.length);
    const fFire = (Math.abs(rpm) / 60.0) * (c.nCyl / 2.0);
    const magFire = fFire > 5.0 ? dftMag(tail, fFire) : 0.0;
    const magOff  = fFire > 5.0 ? dftMag(tail, fFire * 0.37) : 0.0;

    const okSig = (endIdx - startIdx === totalSteps) && nans === 0 && rms > 0.005;
    const okDft = magFire > 0.001 && magFire > magOff;
    pass2 &&= okSig;
    pass3 &&= okDft;
    console.log(`  ${c.name.padEnd(16)}: rpm=${rpm.toFixed(1).padStart(6)} rms=${rms.toFixed(4)} f_fire=${fFire.toFixed(1)}Hz mag=${magFire.toFixed(4)} (off=${magOff.toFixed(4)}) -> ${okSig && okDft ? 'PASS' : 'FAIL'}`);
  }

  allPass &&= pass2 && pass3;
  console.log(`Phase 3B Summary: A3B-1=${pass1 ? 'PASS' : 'FAIL'} A3B-2=${pass2 ? 'PASS' : 'FAIL'} A3B-3=${pass3 ? 'PASS' : 'FAIL'} | OVERALL: ${allPass ? 'PASS' : 'FAIL'}`);
  if (!allPass) process.exit(1);
}

main();
