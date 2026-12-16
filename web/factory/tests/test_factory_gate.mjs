import assert from 'node:assert/strict';
import { createMaterials } from '../js/materials.js';
import { registry } from '../js/parts/index.js';
import { exportEntriesToGlb, disposeObject, ROUND_TRIP_TOL_MM } from '../js/glb_pipeline.js';
import { verifyGlbSha256 } from '../../glb_loader.js';
import { validateGeometryRegistry, validateBasisMatrixSO3 } from '../../geometry_registry_loader.js';

const mats = createMaterials();
const defs = registry.list();
assert.ok(defs.length >= 4, 'Expected starter parts registered');

const builtEntries = defs.map((d, i) => registry.buildInstance(d.type, null, mats, String(i + 1).padStart(2, '0')));

// Gate 1: NOT_APPLICABLE part alone must reject export
const naEntry = builtEntries.find((e) => e.spec.noGlbExport);
assert.ok(naEntry, 'Expected NOT_APPLICABLE gate part (rocker_arm)');
assert.throws(() => exportEntriesToGlb([naEntry]), /EXPORT_REJECTED/);

// Gate 2 & 3: Option-A and Twin SO(3) round-trip <= 0.15 mm + live v1.1 schema + SHA-256 tamper check
for (const frame of ['FACTORY_OPTION_A_X_AXIAL', 'ENGINE_Z_AXIAL_Y_UP_M']) {
  const res = exportEntriesToGlb(builtEntries, {
    targetFrame: frame,
    rootName: 'Gate_Assembly',
    assetId: `factory_${frame.toLowerCase()}`,
    glbUri: `./assets/factory_${frame.toLowerCase()}.glb`,
  });
  assert.equal(res.stats.skippedNotApplicable, 1, 'Expected 1 NOT_APPLICABLE part skipped');
  assert.equal(res.stats.windingBadAfter, 0, 'Expected 0 bad winding edges after repair');
  assert.ok(res.roundTrip.maxBBoxErrMm <= ROUND_TRIP_TOL_MM, `RT err ${res.roundTrip.maxBBoxErrMm}mm > ${ROUND_TRIP_TOL_MM}mm`);

  // Live Engine Twin v1.1 schema validation
  const v = validateGeometryRegistry(JSON.stringify(res.manifest));
  assert.equal(v.ok, true, `v1.1 schema invalid for ${frame}: ${v.errors.join('; ')}`);
  const so3 = validateBasisMatrixSO3(v.normalized.coordinateMapping.basisMatrix3x3);
  assert.equal(so3.ok, true, `SO(3) invalid for ${frame}`);
  assert.ok(Math.abs(so3.det - 1.0) < 1e-6, `det != +1 for ${frame}`);

  // SHA-256 exact parity + 1-byte tamper rejection
  const shaOk = verifyGlbSha256(res.glbBuffer, res.manifest.assetMetadata.glbSha256);
  assert.equal(shaOk.ok, true, `SHA-256 mismatch for ${frame}`);
  const tampered = new Uint8Array(res.glbBuffer.slice(0));
  tampered[24] ^= 0xff;
  assert.equal(verifyGlbSha256(tampered, res.manifest.assetMetadata.glbSha256).ok, false, 'Tampered GLB not rejected');

  console.log(`  [${frame}] parts=${res.stats.exportedParts} RT=${res.roundTrip.maxBBoxErrMm.toFixed(5)}mm sha256=${res.glbSha256.slice(0, 12)}.. v1.1=VALID det=+1 -> PASS`);
}

builtEntries.forEach((e) => disposeObject(e.object));
console.log('HM Part Factory (web/factory) Gate Summary: 3/3 PASS | OVERALL: PASS');
