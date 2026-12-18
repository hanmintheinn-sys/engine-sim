import * as THREE from '../../../vendor/three.module.min.js';
import { GEOMETRY_CLASSIFICATION } from '../part_registry.js';

export function registerStarterParts(registry) {
  // 1. Parametric Piston (+Y crown, +X wrist pin axis, origin at wrist pin center)
  registry.register({
    type: 'piston',
    label: 'Piston (Forged)',
    category: 'Rotating Assembly',
    role: 'PISTON',
    pivot: { type: 'origin', local_mm: [0, 0, 0], axis: [0, 1, 0] },
    params: [
      { key: 'bore_mm',  label: 'Bore',        min: 50, max: 130, step: 0.5, default: 86,  unit: 'mm' },
      { key: 'compH_mm', label: 'Comp Height', min: 20, max: 60,  step: 0.5, default: 32,  unit: 'mm' },
      { key: 'skirt_mm', label: 'Skirt Drop',  min: 12, max: 45,  step: 0.5, default: 24,  unit: 'mm' },
      { key: 'pinD_mm',  label: 'Pin Dia',     min: 14, max: 36,  step: 0.5, default: 21,  unit: 'mm' },
    ],
    build(p, mats) {
      const g = new THREE.Group();
      const r = p.bore_mm * 0.5;
      const totalH = p.compH_mm + p.skirt_mm;

      const body = new THREE.Mesh(new THREE.CylinderGeometry(r, r * 0.995, totalH, 36), mats.billetAlu);
      body.name = 'Piston_Body';
      body.position.y = (p.compH_mm - p.skirt_mm) * 0.5;
      g.add(body);

      for (let i = 0; i < 3; i++) {
        const ring = new THREE.Mesh(new THREE.TorusGeometry(r * 0.992, 0.75, 10, 36), mats.steel);
        ring.name = `Piston_Ring_${i + 1}`;
        ring.rotation.x = Math.PI * 0.5;
        ring.position.y = p.compH_mm - 4.5 - i * 3.8;
        g.add(ring);
      }

      const pin = new THREE.Mesh(new THREE.CylinderGeometry(p.pinD_mm * 0.5, p.pinD_mm * 0.5, p.bore_mm * 0.82, 24), mats.steel);
      pin.name = 'Wrist_Pin';
      pin.rotation.z = Math.PI * 0.5; // +X axial in Option-A
      g.add(pin);
      return g;
    },
  });

  // 2. Parametric Crankshaft (+X Front to -X Rear)
  registry.register({
    type: 'crankshaft',
    label: 'Crankshaft (I4 Inline)',
    category: 'Rotating Assembly',
    role: 'CRANK_SHAFT',
    pivot: { type: 'origin', local_mm: [0, 0, 0], axis: [1, 0, 0] },
    params: [
      { key: 'nCyl',      label: 'Cylinders',   min: 1,  max: 6,   step: 1,   default: 4,   unit: '' },
      { key: 'stroke_mm', label: 'Stroke',      min: 50, max: 120, step: 1,   default: 86,  unit: 'mm' },
      { key: 'pitch_mm',  label: 'Bore Pitch',  min: 70, max: 130, step: 1,   default: 94,  unit: 'mm' },
      { key: 'mainD_mm',  label: 'Main Dia',    min: 35, max: 80,  step: 1,   default: 52,  unit: 'mm' },
    ],
    build(p, mats) {
      const g = new THREE.Group();
      const rThrow = p.stroke_mm * 0.5;
      const n = Math.round(p.nCyl);
      const totalLen = (n + 0.6) * p.pitch_mm;

      const mainAxis = new THREE.Mesh(new THREE.CylinderGeometry(p.mainD_mm * 0.5, p.mainD_mm * 0.5, totalLen, 28), mats.steel);
      mainAxis.name = 'Crank_Main_Axis';
      mainAxis.rotation.z = Math.PI * 0.5;
      g.add(mainAxis);

      const phases = n === 4 ? [0, Math.PI, Math.PI, 0] : Array.from({ length: n }, (_, i) => (i * 2 * Math.PI) / n);
      for (let i = 0; i < n; i++) {
        const x = ((n - 1) * 0.5 - i) * p.pitch_mm; // Cyl 1 at +X (front)
        const ang = phases[i];
        const py = Math.cos(ang) * rThrow;
        const pz = Math.sin(ang) * rThrow;

        const pin = new THREE.Mesh(new THREE.CylinderGeometry(p.mainD_mm * 0.42, p.mainD_mm * 0.42, p.pitch_mm * 0.34, 24), mats.billetAlu);
        pin.name = `Crank_Pin_${i + 1}`;
        pin.rotation.z = Math.PI * 0.5;
        pin.position.set(x, py, pz);
        g.add(pin);

        for (const side of [-1, 1]) {
          const web = new THREE.Mesh(new THREE.BoxGeometry(p.pitch_mm * 0.14, rThrow + p.mainD_mm * 0.9, p.mainD_mm * 1.15), mats.castIron);
          web.name = `Crank_Web_${i + 1}_${side > 0 ? 'F' : 'R'}`;
          web.position.set(x + side * p.pitch_mm * 0.24, py * 0.5, pz * 0.5);
          web.rotation.x = ang;
          g.add(web);
        }
      }
      return g;
    },
  });

  // 3. Parametric Engine Block Shell
  registry.register({
    type: 'cylinder_block',
    label: 'Cylinder Block (Deck)',
    category: 'Block & Head',
    role: 'BLK_BLOCK',
    pivot: { type: 'origin', local_mm: [0, 0, 0], axis: [1, 0, 0] },
    params: [
      { key: 'nCyl',     label: 'Cylinders',   min: 1,   max: 6,   step: 1, default: 4,   unit: '' },
      { key: 'pitch_mm', label: 'Bore Pitch',  min: 70,  max: 130, step: 1, default: 94,  unit: 'mm' },
      { key: 'deckH_mm', label: 'Deck Height', min: 150, max: 280, step: 2, default: 212, unit: 'mm' },
      { key: 'width_mm', label: 'Block Width', min: 120, max: 240, step: 2, default: 168, unit: 'mm' },
    ],
    build(p, mats) {
      const g = new THREE.Group();
      const lenX = Math.round(p.nCyl) * p.pitch_mm + 46;
      const body = new THREE.Mesh(new THREE.BoxGeometry(lenX, p.deckH_mm * 0.72, p.width_mm), mats.castIron);
      body.name = 'Block_Main_Casting';
      body.position.y = p.deckH_mm * 0.64;
      g.add(body);

      const deck = new THREE.Mesh(new THREE.BoxGeometry(lenX + 6, 12, p.width_mm + 8), mats.aluminum);
      deck.name = 'Block_Deck_Face';
      deck.position.y = p.deckH_mm;
      g.add(deck);
      return g;
    },
  });

  // 4. NOT_APPLICABLE Gate Test Part (DOHC Direct-Acting: excluded from GLB export)
  registry.register({
    type: 'rocker_arm',
    label: 'Rocker Arm (N/A Gate)',
    category: 'Valvetrain',
    classification: GEOMETRY_CLASSIFICATION.NOT_APPLICABLE,
    noGlbExport: true,
    role: 'NOT_APPLICABLE',
    params: [],
    build(_p, mats) {
      const g = new THREE.Group();
      const m = new THREE.Mesh(new THREE.BoxGeometry(28, 10, 12), mats.steel);
      m.name = 'Rocker_Placeholder';
      g.add(m);
      return g;
    },
  });
}
