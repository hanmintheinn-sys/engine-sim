// Offline Zero-Dependency Binary glTF 2.0 (.glb) Parser & Three.js Scene Builder
// Works in Browser (with vendored three.module.min.js) and Node.js ESM.

const GLB_MAGIC = 0x46546C67; // 'glTF'
const CHUNK_JSON = 0x4E4F534A; // 'JSON'
const CHUNK_BIN  = 0x004E4942; // 'BIN\0'

const TYPE_COMPONENTS = Object.freeze({
    SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT2: 4, MAT3: 9, MAT4: 16,
});

const COMP_INFO = Object.freeze({
    5120: { Ctor: Int8Array,    bytes: 1 },
    5121: { Ctor: Uint8Array,   bytes: 1 },
    5122: { Ctor: Int16Array,   bytes: 2 },
    5123: { Ctor: Uint16Array,  bytes: 2 },
    5125: { Ctor: Uint32Array,  bytes: 4 },
    5126: { Ctor: Float32Array, bytes: 4 },
});

function readAccessor(json, binBytes, accIdx) {
    const acc = json.accessors[accIdx];
    if (!acc) throw new Error(`GLB: missing accessor ${accIdx}`);
    const numComp = TYPE_COMPONENTS[acc.type];
    const info = COMP_INFO[acc.componentType];
    if (!numComp || !info) throw new Error(`GLB: unsupported accessor ${acc.type}/${acc.componentType}`);
    const count = acc.count | 0;
    const totalElems = count * numComp;
    const elemBytes = numComp * info.bytes;

    if (acc.bufferView === undefined) {
        return { array: new info.Ctor(totalElems), itemSize: numComp, count, normalized: !!acc.normalized };
    }
    const bv = json.bufferViews[acc.bufferView];
    if (!bv) throw new Error(`GLB: missing bufferView ${acc.bufferView}`);
    const baseOff = (bv.byteOffset || 0) + (acc.byteOffset || 0);
    const stride = bv.byteStride || elemBytes;

    const absOff = binBytes.byteOffset + baseOff;
    if (stride === elemBytes && (absOff % info.bytes) === 0) {
        const view = new info.Ctor(binBytes.buffer, absOff, totalElems);
        return { array: new info.Ctor(view), itemSize: numComp, count, normalized: !!acc.normalized };
    }

    // Unpack strided or unaligned accessor cleanly
    const out = new info.Ctor(totalElems);
    const dv = new DataView(binBytes.buffer, binBytes.byteOffset, binBytes.byteLength);
    let dst = 0;
    for (let i = 0; i < count; i++) {
        let p = baseOff + i * stride;
        for (let c = 0; c < numComp; c++) {
            switch (acc.componentType) {
                case 5120: out[dst++] = dv.getInt8(p); break;
                case 5121: out[dst++] = dv.getUint8(p); break;
                case 5122: out[dst++] = dv.getInt16(p, true); break;
                case 5123: out[dst++] = dv.getUint16(p, true); break;
                case 5125: out[dst++] = dv.getUint32(p, true); break;
                case 5126: out[dst++] = dv.getFloat32(p, true); break;
            }
            p += info.bytes;
        }
    }
    return { array: out, itemSize: numComp, count, normalized: !!acc.normalized };
}

export function parseGLB(input) {
    let bytes;
    if (input instanceof ArrayBuffer) {
        bytes = new Uint8Array(input);
    } else if (ArrayBuffer.isView(input)) {
        bytes = new Uint8Array(input.buffer, input.byteOffset, input.byteLength);
    } else {
        throw new Error('GLB: expected ArrayBuffer or TypedArray');
    }
    if (bytes.byteLength < 20) throw new Error('GLB: file too small');

    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const magic = dv.getUint32(0, true);
    const version = dv.getUint32(4, true);
    const totalLen = dv.getUint32(8, true);
    if (magic !== GLB_MAGIC) throw new Error(`GLB: invalid magic 0x${magic.toString(16)}`);
    if (version !== 2) throw new Error(`GLB: unsupported version ${version}`);
    if (totalLen > bytes.byteLength) throw new Error('GLB: truncated buffer');

    let json = null;
    let binBytes = new Uint8Array(0);
    let off = 12;
    while (off + 8 <= totalLen) {
        const chunkLen = dv.getUint32(off, true);
        const chunkType = dv.getUint32(off + 4, true);
        off += 8;
        if (off + chunkLen > totalLen) throw new Error('GLB: chunk exceeds file length');
        if (chunkType === CHUNK_JSON) {
            const text = new TextDecoder('utf-8').decode(bytes.subarray(off, off + chunkLen));
            json = JSON.parse(text);
        } else if (chunkType === CHUNK_BIN) {
            binBytes = bytes.subarray(off, off + chunkLen);
        }
        off += chunkLen;
    }
    if (!json) throw new Error('GLB: missing JSON chunk');

    const meshes = (json.meshes || []).map((m, mi) => ({
        name: m.name || `mesh_${mi}`,
        extras: m.extras || null,
        primitives: (m.primitives || []).map((prim) => {
            const attrs = {};
            for (const [sem, idx] of Object.entries(prim.attributes || {})) {
                attrs[sem] = readAccessor(json, binBytes, idx);
            }
            const indices = (prim.indices !== undefined)
                ? readAccessor(json, binBytes, prim.indices)
                : null;
            return {
                mode: (prim.mode !== undefined) ? prim.mode : 4, // TRIANGLES
                material: (prim.material !== undefined) ? prim.material : -1,
                attributes: attrs,
                indices,
            };
        }),
    }));

    return {
        asset: json.asset || {},
        sceneIndex: json.scene || 0,
        scenes: json.scenes || [],
        nodes: json.nodes || [],
        materials: json.materials || [],
        meshes,
    };
}

export function buildThreeSceneFromGLB(parsedOrBuffer, THREE) {
    const parsed = (parsedOrBuffer && parsedOrBuffer.nodes && parsedOrBuffer.meshes)
        ? parsedOrBuffer
        : parseGLB(parsedOrBuffer);

    const disposables = [];
    const defaultMat = new THREE.MeshStandardMaterial({
        color: 0xb8c4d4,
        metalness: 0.72,
        roughness: 0.34,
    });
    disposables.push(defaultMat);

    const threeMaterials = parsed.materials.map((m) => {
        const pbr = m.pbrMetallicRoughness || {};
        const bc = pbr.baseColorFactor || [0.75, 0.78, 0.82, 1.0];
        const ef = m.emissiveFactor || [0, 0, 0];
        const mat = new THREE.MeshStandardMaterial({
            name: m.name || '',
            color: new THREE.Color(bc[0], bc[1], bc[2]),
            metalness: (pbr.metallicFactor !== undefined) ? pbr.metallicFactor : 0.7,
            roughness: (pbr.roughnessFactor !== undefined) ? pbr.roughnessFactor : 0.35,
            emissive: new THREE.Color(ef[0], ef[1], ef[2]),
            emissiveIntensity: (ef[0] || ef[1] || ef[2]) ? 1.0 : 0.0,
            transparent: (m.alphaMode === 'BLEND') || (bc[3] < 0.999),
            opacity: bc[3],
            side: m.doubleSided ? THREE.DoubleSide : THREE.FrontSide,
        });
        disposables.push(mat);
        return mat;
    });

    const threeMeshGeos = parsed.meshes.map((m) => m.primitives.map((prim) => {
        const geo = new THREE.BufferGeometry();
        if (prim.attributes.POSITION) {
            const a = prim.attributes.POSITION;
            geo.setAttribute('position', new THREE.BufferAttribute(a.array, a.itemSize, a.normalized));
        }
        if (prim.attributes.NORMAL) {
            const a = prim.attributes.NORMAL;
            geo.setAttribute('normal', new THREE.BufferAttribute(a.array, a.itemSize, a.normalized));
        }
        if (prim.attributes.TEXCOORD_0) {
            const a = prim.attributes.TEXCOORD_0;
            geo.setAttribute('uv', new THREE.BufferAttribute(a.array, a.itemSize, a.normalized));
        }
        if (prim.indices) {
            geo.setIndex(new THREE.BufferAttribute(prim.indices.array, 1));
        }
        if (!prim.attributes.NORMAL && prim.attributes.POSITION) {
            geo.computeVertexNormals();
        }
        geo.computeBoundingBox();
        geo.computeBoundingSphere();
        disposables.push(geo);
        const mat = (prim.material >= 0 && threeMaterials[prim.material])
            ? threeMaterials[prim.material]
            : defaultMat;
        return { geo, mat };
    }));

    let meshCount = 0;
    let triCount = 0;
    const nodesByName = new Map();

    const threeNodes = parsed.nodes.map((nd, idx) => {
        let obj;
        if (nd.mesh !== undefined && threeMeshGeos[nd.mesh]) {
            const prims = threeMeshGeos[nd.mesh];
            if (prims.length === 1) {
                obj = new THREE.Mesh(prims[0].geo, prims[0].mat);
                meshCount++;
                const idxAttr = prims[0].geo.index;
                const posAttr = prims[0].geo.getAttribute('position');
                triCount += idxAttr ? (idxAttr.count / 3) : (posAttr ? posAttr.count / 3 : 0);
            } else {
                obj = new THREE.Group();
                for (let p = 0; p < prims.length; p++) {
                    const m = new THREE.Mesh(prims[p].geo, prims[p].mat);
                    m.name = `${nd.name || `node_${idx}`}_prim${p}`;
                    obj.add(m);
                    meshCount++;
                    const idxAttr = prims[p].geo.index;
                    const posAttr = prims[p].geo.getAttribute('position');
                    triCount += idxAttr ? (idxAttr.count / 3) : (posAttr ? posAttr.count / 3 : 0);
                }
            }
        } else {
            obj = new THREE.Group();
        }

        obj.name = nd.name || `node_${idx}`;
        if (nd.extras) obj.userData.extras = nd.extras;

        if (nd.matrix && nd.matrix.length === 16) {
            const m4 = new THREE.Matrix4().fromArray(nd.matrix);
            m4.decompose(obj.position, obj.quaternion, obj.scale);
        } else {
            if (nd.translation) obj.position.set(nd.translation[0], nd.translation[1], nd.translation[2]);
            if (nd.rotation) obj.quaternion.set(nd.rotation[0], nd.rotation[1], nd.rotation[2], nd.rotation[3]);
            if (nd.scale) obj.scale.set(nd.scale[0], nd.scale[1], nd.scale[2]);
        }

        if (obj.name) nodesByName.set(obj.name, obj);
        return obj;
    });

    for (let i = 0; i < parsed.nodes.length; i++) {
        const ch = parsed.nodes[i].children;
        if (!ch) continue;
        for (let c = 0; c < ch.length; c++) {
            const childObj = threeNodes[ch[c]];
            if (childObj) threeNodes[i].add(childObj);
        }
    }

    const root = new THREE.Group();
    root.name = 'GLB_SCENE_ROOT';
    const sceneDef = parsed.scenes[parsed.sceneIndex] || parsed.scenes[0];
    const rootIds = (sceneDef && sceneDef.nodes) ? sceneDef.nodes : [];
    for (let i = 0; i < rootIds.length; i++) {
        if (threeNodes[rootIds[i]]) root.add(threeNodes[rootIds[i]]);
    }

    return {
        root,
        nodesByName,
        materials: threeMaterials,
        disposables,
        stats: {
            nodeCount: threeNodes.length,
            meshCount,
            triCount: Math.round(triCount),
            materialCount: threeMaterials.length,
            generator: (parsed.asset && parsed.asset.generator) || 'unknown',
        },
        dispose() {
            for (let i = 0; i < disposables.length; i++) {
                if (disposables[i] && disposables[i].dispose) disposables[i].dispose();
            }
            disposables.length = 0;
        },
    };
}

// ---------- Offline Pure-JS SHA-256 (FIPS 180-4, zero external dependencies) ----------
const _SHA256_K = new Uint32Array([
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
]);

function _toUint8(input) {
    if (input instanceof Uint8Array) return input;
    if (input instanceof ArrayBuffer) return new Uint8Array(input);
    if (ArrayBuffer.isView(input)) return new Uint8Array(input.buffer, input.byteOffset, input.byteLength);
    throw new Error('computeSha256Hex expects ArrayBuffer or TypedArray');
}

export function computeSha256Hex(input) {
    const data = _toUint8(input);
    const len = data.byteLength;
    const paddedLen = (len + 9 + 63) & ~63;
    const buf = new Uint8Array(paddedLen);
    buf.set(data, 0);
    buf[len] = 0x80;
    const dv = new DataView(buf.buffer);
    dv.setUint32(paddedLen - 8, Math.floor(len / 0x20000000), false);
    dv.setUint32(paddedLen - 4, (len << 3) >>> 0, false);

    let h0 = 0x6a09e667, h1 = 0xbb67ae85, h2 = 0x3c6ef372, h3 = 0xa54ff53a;
    let h4 = 0x510e527f, h5 = 0x9b05688c, h6 = 0x1f83d9ab, h7 = 0x5be0cd19;
    const w = new Int32Array(64);

    for (let off = 0; off < paddedLen; off += 64) {
        for (let i = 0; i < 16; i++) w[i] = dv.getInt32(off + i * 4, false);
        for (let i = 16; i < 64; i++) {
            const x = w[i - 15], y = w[i - 2];
            const s0 = ((x >>> 7) | (x << 25)) ^ ((x >>> 18) | (x << 14)) ^ (x >>> 3);
            const s1 = ((y >>> 17) | (y << 15)) ^ ((y >>> 19) | (y << 13)) ^ (y >>> 10);
            w[i] = (w[i - 16] + s0 + w[i - 7] + s1) | 0;
        }
        let a = h0, b = h1, c = h2, d = h3, e = h4, f = h5, g = h6, h = h7;
        for (let i = 0; i < 64; i++) {
            const S1 = ((e >>> 6) | (e << 26)) ^ ((e >>> 11) | (e << 21)) ^ ((e >>> 25) | (e << 7));
            const ch = (e & f) ^ ((~e) & g);
            const t1 = (h + S1 + ch + _SHA256_K[i] + w[i]) | 0;
            const S0 = ((a >>> 2) | (a << 30)) ^ ((a >>> 13) | (a << 19)) ^ ((a >>> 22) | (a << 10));
            const maj = (a & b) ^ (a & c) ^ (b & c);
            const t2 = (S0 + maj) | 0;
            h = g; g = f; f = e; e = (d + t1) | 0;
            d = c; c = b; b = a; a = (t1 + t2) | 0;
        }
        h0 = (h0 + a) | 0; h1 = (h1 + b) | 0; h2 = (h2 + c) | 0; h3 = (h3 + d) | 0;
        h4 = (h4 + e) | 0; h5 = (h5 + f) | 0; h6 = (h6 + g) | 0; h7 = (h7 + h) | 0;
    }

    const hs = [h0, h1, h2, h3, h4, h5, h6, h7];
    let hex = '';
    for (let i = 0; i < 8; i++) hex += (hs[i] >>> 0).toString(16).padStart(8, '0');
    return hex;
}

export function verifyGlbSha256(input, expectedHex) {
    const expected = typeof expectedHex === 'string' ? expectedHex.trim().toLowerCase() : '';
    const actual = computeSha256Hex(input);
    const validHex = /^[0-9a-f]{64}$/.test(expected);
    return { ok: validHex && actual === expected, actual, expected };
}
