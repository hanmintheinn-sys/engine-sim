/**
 * Offline WebAudio AudioWorklet Processor for 4 kHz WASM Exhaust Acoustic Tap.
 * - Circular Float32 queue (8192 samples) with jitter cushion & click-free underrun attenuation
 * - 4 kHz -> AudioContext sampleRate Cubic Hermite (4-point Catmull-Rom) upsampler
 * - 2nd-order Biquad Low-Pass + Resonant Peaking Exhaust Filter (3 Muffler Presets)
 * - Soft-clipping tanh limiter + 1-pole smoothed master gain
 */

const SOURCE_SAMPLE_RATE = 4000.0;
const RING_CAP = 8192;
const RING_MASK = RING_CAP - 1;
const MAX_KEEP = RING_CAP - 4;
const PREFILL_SAMPLES = 96;
const MAX_BUFFER_LAG = 1024;
const TRIM_TARGET = 512;

const PRESETS = {
    0: { name: 'Straight Pipe', lpfHz: 2200.0, peakHz: 220.0, peakDb: 4.0, drive: 2.2, level: 1.00 },
    1: { name: 'Sport Muffler', lpfHz: 1200.0, peakHz: 140.0, peakDb: 5.0, drive: 1.5, level: 0.90 },
    2: { name: 'Street Muffler', lpfHz: 650.0, peakHz: 100.0, peakDb: 3.0, drive: 0.9, level: 0.70 },
};

function computeLowPassBiquad(fc, q, fs) {
    const safeFc = Math.max(20.0, Math.min(fc, 0.45 * fs));
    const w0 = (2.0 * Math.PI * safeFc) / fs;
    const cosW0 = Math.cos(w0);
    const sinW0 = Math.sin(w0);
    const alpha = sinW0 / (2.0 * q);
    const invA0 = 1.0 / (1.0 + alpha);
    const b1 = (1.0 - cosW0) * invA0;
    const b0 = 0.5 * b1;
    return {
        b0,
        b1,
        b2: b0,
        a1: (-2.0 * cosW0) * invA0,
        a2: (1.0 - alpha) * invA0,
    };
}

function computePeakingBiquad(fc, q, gainDb, fs) {
    const safeFc = Math.max(20.0, Math.min(fc, 0.45 * fs));
    const A = Math.pow(10.0, gainDb / 40.0);
    const w0 = (2.0 * Math.PI * safeFc) / fs;
    const cosW0 = Math.cos(w0);
    const sinW0 = Math.sin(w0);
    const alpha = sinW0 / (2.0 * q);
    const alphaMulA = alpha * A;
    const alphaDivA = alpha / A;
    const invA0 = 1.0 / (1.0 + alphaDivA);
    return {
        b0: (1.0 + alphaMulA) * invA0,
        b1: (-2.0 * cosW0) * invA0,
        b2: (1.0 - alphaMulA) * invA0,
        a1: (-2.0 * cosW0) * invA0,
        a2: (1.0 - alphaDivA) * invA0,
    };
}

class EngineExhaustProcessor extends AudioWorkletProcessor {
    constructor() {
        super();
        this.ring = new Float32Array(RING_CAP);
        this.readIdx = 0;
        this.writeIdx = 0;
        this.avail = 0;
        this.frac = 0.0;
        this.primed = false;

        this.underrunEnv = 0.0;
        this.lastHoldSample = 0.0;

        this.enabled = false;
        this.targetGain = 0.65;
        this.currentGain = 0.0;
        this.preset = 1;

        const fs = Math.max(8000.0, Number.isFinite(sampleRate) ? sampleRate : 48000.0);
        this.fs = fs;
        this.step = SOURCE_SAMPLE_RATE / fs;
        this.gainAlpha = 1.0 - Math.exp(-1.0 / (0.015 * fs));
        this.underrunDecay = Math.exp(-1.0 / (0.008 * fs));
        this.underrunAttack = 1.0 - Math.exp(-1.0 / (0.003 * fs));

        this.lpf = computeLowPassBiquad(1200.0, 0.70710678, fs);
        this.peak = computePeakingBiquad(140.0, 1.4, 5.0, fs);
        this.lpfZ1 = 0.0;
        this.lpfZ2 = 0.0;
        this.peakZ1 = 0.0;
        this.peakZ2 = 0.0;
        this.applyPreset(1);

        this.port.onmessage = (ev) => {
            const msg = ev.data;
            if (!msg || typeof msg !== 'object') return;
            if (msg.type === 'samples') {
                this.pushSamples(msg.data);
            } else if (msg.type === 'params') {
                if (typeof msg.enabled === 'boolean') {
                    this.enabled = msg.enabled;
                }
                if (typeof msg.gain === 'number' && Number.isFinite(msg.gain)) {
                    this.targetGain = Math.max(0.0, Math.min(2.0, msg.gain));
                }
                if (typeof msg.preset === 'number') {
                    this.applyPreset(msg.preset | 0);
                }
            } else if (msg.type === 'reset') {
                this.readIdx = 0;
                this.writeIdx = 0;
                this.avail = 0;
                this.frac = 0.0;
                this.primed = false;
            }
        };
    }

    applyPreset(presetId) {
        const id = (presetId === 0 || presetId === 1 || presetId === 2) ? presetId : 1;
        this.preset = id;
        const cfg = PRESETS[id];
        this.lpf = computeLowPassBiquad(cfg.lpfHz, 0.70710678, this.fs);
        this.peak = computePeakingBiquad(cfg.peakHz, 1.4, cfg.peakDb, this.fs);
        this.drive = cfg.drive;
        this.presetLevel = cfg.level;
    }

    pushSamples(input) {
        if (!input || !input.length) return;
        const samples = (input instanceof Float32Array) ? input : new Float32Array(input);
        let srcOffset = 0;
        let len = samples.length;

        if (len >= MAX_KEEP) {
            srcOffset = len - MAX_KEEP;
            len = MAX_KEEP;
            this.readIdx = 0;
            this.writeIdx = 0;
            this.avail = 0;
            this.frac = 0.0;
        } else if (this.avail + len > MAX_KEEP) {
            const drop = (this.avail + len) - MAX_KEEP;
            this.readIdx = (this.readIdx + drop) & RING_MASK;
            this.avail -= drop;
        }

        const firstPart = Math.min(len, RING_CAP - this.writeIdx);
        this.ring.set(samples.subarray(srcOffset, srcOffset + firstPart), this.writeIdx);
        if (firstPart < len) {
            this.ring.set(samples.subarray(srcOffset + firstPart, srcOffset + len), 0);
        }
        this.writeIdx = (this.writeIdx + len) & RING_MASK;
        this.avail += len;

        if (this.avail > MAX_BUFFER_LAG) {
            const trim = this.avail - TRIM_TARGET;
            this.readIdx = (this.readIdx + trim) & RING_MASK;
            this.avail -= trim;
        }
        if (!this.primed && this.avail >= PREFILL_SAMPLES) {
            this.primed = true;
        }
    }

    sampleHermite() {
        const idx = this.readIdx;
        const y0 = this.ring[(idx - 1) & RING_MASK];
        const y1 = this.ring[idx];
        const y2 = this.ring[(idx + 1) & RING_MASK];
        const y3 = this.ring[(idx + 2) & RING_MASK];
        const t = this.frac;

        const c0 = y1;
        const c1 = 0.5 * (y2 - y0);
        const c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
        const c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
        return ((c3 * t + c2) * t + c1) * t + c0;
    }

    process(_inputs, outputs) {
        const output = outputs[0];
        if (!output || output.length === 0) {
            return true;
        }
        const nFrames = output[0].length;
        const step = this.step;
        const lpf = this.lpf;
        const peak = this.peak;
        const drive = this.drive;
        const level = this.presetLevel;
        const gainTarget = this.enabled ? this.targetGain : 0.0;

        for (let i = 0; i < nFrames; i++) {
            let raw = 0.0;
            if (this.primed && this.avail >= 3) {
                const interp = this.sampleHermite();
                if (Number.isFinite(interp)) {
                    this.lastHoldSample = interp;
                }
                this.underrunEnv += (1.0 - this.underrunEnv) * this.underrunAttack;
                raw = this.lastHoldSample * this.underrunEnv;

                this.frac += step;
                if (this.frac >= 1.0) {
                    const adv = Math.floor(this.frac);
                    this.frac -= adv;
                    const actualAdv = Math.min(adv, this.avail);
                    this.readIdx = (this.readIdx + actualAdv) & RING_MASK;
                    this.avail -= actualAdv;
                }
            } else {
                if (this.avail < 3) {
                    this.primed = false;
                }
                this.underrunEnv *= this.underrunDecay;
                this.lastHoldSample *= this.underrunDecay;
                if (this.underrunEnv < 1.0e-6) {
                    this.underrunEnv = 0.0;
                    this.lastHoldSample = 0.0;
                }
                raw = this.lastHoldSample * this.underrunEnv;
            }

            // 1. Resonant exhaust peaking filter
            const pOut = peak.b0 * raw + this.peakZ1;
            this.peakZ1 = peak.b1 * raw - peak.a1 * pOut + this.peakZ2;
            this.peakZ2 = peak.b2 * raw - peak.a2 * pOut;

            // 2. 2nd-order Biquad Low-Pass Filter
            const lOut = lpf.b0 * pOut + this.lpfZ1;
            this.lpfZ1 = lpf.b1 * pOut - lpf.a1 * lOut + this.lpfZ2;
            this.lpfZ2 = lpf.b2 * pOut - lpf.a2 * lOut;

            // 3. Soft-clipping limiter + 1-pole smoothed master gain
            this.currentGain += (gainTarget - this.currentGain) * this.gainAlpha;
            const outSample = Math.tanh(lOut * drive) * level * this.currentGain;

            for (let ch = 0; ch < output.length; ch++) {
                output[ch][i] = outSample;
            }
        }

        if (Math.abs(this.lpfZ1) < 1.0e-18) this.lpfZ1 = 0.0;
        if (Math.abs(this.lpfZ2) < 1.0e-18) this.lpfZ2 = 0.0;
        if (Math.abs(this.peakZ1) < 1.0e-18) this.peakZ1 = 0.0;
        if (Math.abs(this.peakZ2) < 1.0e-18) this.peakZ2 = 0.0;

        return true;
    }
}

registerProcessor('engine-exhaust-processor', EngineExhaustProcessor);
