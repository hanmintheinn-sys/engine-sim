import net from 'node:net';
import http from 'node:http';
import crypto from 'node:crypto';
import { spawn } from 'node:child_process';

const PORT = 18089;
const BIN  = process.argv[2] || '/tmp/engine_ws_server';

function httpGet(path) {
  return new Promise((resolve, reject) => {
    http.get({ host: '127.0.0.1', port: PORT, path }, (res) => {
      let n = 0;
      res.on('data', (c) => { n += c.length; });
      res.on('end', () => resolve({ status: res.statusCode, bytes: n, ct: res.headers['content-type'] }));
    }).on('error', reject);
  });
}

function sendMaskedBinary(sock, payload) {
  const mask = crypto.randomBytes(4);
  const hdr = Buffer.alloc(6);
  hdr[0] = 0x82;
  hdr[1] = 0x80 | payload.length;
  mask.copy(hdr, 2);
  const masked = Buffer.alloc(payload.length);
  for (let i = 0; i < payload.length; i++) masked[i] = payload[i] ^ mask[i & 3];
  sock.write(Buffer.concat([hdr, masked]));
}

function makeCmd(op, a = 0, b = 0, c = 0, u32a = 0, f64a = 0, f64b = 0) {
  const buf = Buffer.alloc(24);
  buf[0] = op; buf[1] = a; buf[2] = b; buf[3] = c;
  buf.writeUInt32LE(u32a >>> 0, 4);
  buf.writeDoubleLE(f64a, 8);
  buf.writeDoubleLE(f64b, 16);
  return buf;
}

const srv = spawn(BIN, [String(PORT), 'web'], { stdio: ['ignore', 'pipe', 'pipe'] });
await new Promise((resolve, reject) => {
  const t = setTimeout(() => reject(new Error('Server start timeout')), 5000);
  srv.stdout.on('data', (d) => {
    if (d.toString().includes('listening')) { clearTimeout(t); resolve(); }
  });
  srv.on('exit', (code) => { clearTimeout(t); reject(new Error(`Server exited early: ${code}`)); });
});

try {
  // 1. Verify Offline HTTP Static Assets
  const rIdx = await httpGet('/index.html');
  const rWsB = await httpGet('/ws_bridge.js');
  if (rIdx.status !== 200 || rWsB.status !== 200) {
    throw new Error(`HTTP check failed: index=${rIdx.status}, ws_bridge=${rWsB.status}`);
  }

  // 2. Verify RFC 6455 Binary WebSocket Handshake + 0D+1D Streaming + Faults
  const key = crypto.randomBytes(16).toString('base64');
  const expectedAccept = crypto.createHash('sha1')
    .update(key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11')
    .digest('base64');

  const sock = net.createConnection({ host: '127.0.0.1', port: PORT });
  let rx = Buffer.alloc(0);
  let upgraded = false;
  let frames = 0;
  let maxRpm = 0, maxRt = 0, maxInP = 0, minInP = 1e9, dtcSawP0118 = false, dtcSawP0122 = false;
  let audioSeen = 0, scopeSeen = 0;

  await new Promise((resolve, reject) => {
    const failTimer = setTimeout(() => reject(new Error('WS test timeout')), 12000);
    sock.on('error', reject);
    sock.on('connect', () => {
      sock.write(
        `GET /ws HTTP/1.1\r\nHost: 127.0.0.1:${PORT}\r\n` +
        `Upgrade: websocket\r\nConnection: Upgrade\r\n` +
        `Sec-WebSocket-Key: ${key}\r\nSec-WebSocket-Version: 13\r\n\r\n`
      );
    });

    sock.on('data', (chunk) => {
      rx = Buffer.concat([rx, chunk]);
      if (!upgraded) {
        const idx = rx.indexOf('\r\n\r\n');
        if (idx < 0) return;
        const head = rx.subarray(0, idx).toString('utf8');
        if (!head.includes('101 Switching Protocols') || !head.includes(expectedAccept)) {
          clearTimeout(failTimer);
          reject(new Error('Invalid WebSocket 101 handshake:\n' + head));
          return;
        }
        upgraded = true;
        rx = rx.subarray(idx + 4);
        // Crank with 30% pedal for fast spin-up
        sendMaskedBinary(sock, makeCmd(4, 1, 1, 0, 0, 0.30, 0.0));
      }

      while (rx.length >= 2) {
        const op = rx[0] & 0x0F;
        let plen = rx[1] & 0x7F;
        let hdr = 2;
        if (plen === 126) {
          if (rx.length < 4) break;
          plen = rx.readUInt16BE(2); hdr = 4;
        } else if (plen === 127) {
          if (rx.length < 10) break;
          plen = Number(rx.readBigUInt64BE(2)); hdr = 10;
        }
        if (rx.length < hdr + plen) break;
        const pay = rx.subarray(hdr, hdr + plen);
        rx = rx.subarray(hdr + plen);

        if (op === 0x02 && pay.length >= 1936) {
          const magic = pay.readUInt32LE(0);
          if (magic !== 0x53494D35) continue;
          frames++;
          audioSeen += pay.readUInt32LE(14 * 4);
          scopeSeen += pay.readUInt32LE(16 * 4);
          const rpm   = pay.readDoubleLE(272 + 0 * 8);
          const rt    = pay.readDoubleLE(272 + 23 * 8);
          const inP0  = pay.readDoubleLE(784 + 4 * 128);
          if (rpm > maxRpm) maxRpm = rpm;
          if (rt > maxRt) maxRt = rt;
          if (inP0 > maxInP) maxInP = inP0;
          if (inP0 < minInP) minInP = inP0;

          if (frames === 32) {
            // Release starter, keep 25% pedal + inject CLT Open & TPS1 Short GND
            sendMaskedBinary(sock, makeCmd(4, 1, 0, 0, 0, 0.25, 0.0));
            sendMaskedBinary(sock, makeCmd(12, 5, 1)); // HPIN_CLT OPEN -> P0118
            sendMaskedBinary(sock, makeCmd(12, 3, 2)); // HPIN_TPS1 SHORT_GND -> P0122
          }
          for (let i = 1; i < 8; i++) {
            const st = pay.readInt32LE(80 + (16 + i) * 4);
            const pc = pay.readInt32LE(80 + (32 + i) * 4);
            if (st === 2 && pc === 118) dtcSawP0118 = true;
            if (st === 2 && pc === 122) dtcSawP0122 = true;
          }
          if (frames >= 64) {
            clearTimeout(failTimer);
            sock.destroy();
            resolve();
            return;
          }
        }
      }
    });
  });

  const waveKpa = (maxInP - minInP) * 1e-3;
  const pass = (frames >= 64 && maxRpm > 400 && maxRt >= 3.0 && audioSeen > 100 && scopeSeen > 500 && dtcSawP0118 && dtcSawP0122);
  console.log('=== Native ARM64 C99 0D+1D WebSocket Server Verification ===');
  console.log(`  HTTP Static   : /index.html (${rIdx.bytes}B), /ws_bridge.js (${rWsB.bytes}B) -> 200 OK`);
  console.log(`  Binary Stream : frames=${frames} maxRPM=${maxRpm.toFixed(1)} NativeRT=${maxRt.toFixed(1)}x`);
  console.log(`  1D & Rings    : Cyl1_InWave=${waveKpa.toFixed(2)}kPa audioSamples=${audioSeen} scopeSamples=${scopeSeen}`);
  console.log(`  OBD-II Faults : P0118=${dtcSawP0118} P0122=${dtcSawP0122}`);
  console.log(`Native WS Gate  : ${pass ? 'PASS' : 'FAIL'}`);
  if (!pass) process.exit(1);
} finally {
  srv.kill('SIGTERM');
}
