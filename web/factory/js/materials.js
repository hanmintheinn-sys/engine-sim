import * as THREE from '../../vendor/three.module.min.js';

export function createMaterials() {
  return {
    aluminum:  new THREE.MeshStandardMaterial({ name: 'Mat_Aluminum',  color: 0xcbd5e1, metalness: 0.78, roughness: 0.30 }),
    billetAlu: new THREE.MeshStandardMaterial({ name: 'Mat_BilletAlu', color: 0xe2e8f0, metalness: 0.88, roughness: 0.22 }),
    steel:     new THREE.MeshStandardMaterial({ name: 'Mat_Steel',     color: 0x94a3b8, metalness: 0.86, roughness: 0.28 }),
    castIron:  new THREE.MeshStandardMaterial({ name: 'Mat_CastIron',  color: 0x475569, metalness: 0.55, roughness: 0.62 }),
    copper:    new THREE.MeshStandardMaterial({ name: 'Mat_Copper',    color: 0xd97706, metalness: 0.85, roughness: 0.32 }),
    rubber:    new THREE.MeshStandardMaterial({ name: 'Mat_Rubber',    color: 0x1e293b, metalness: 0.05, roughness: 0.85 }),
  };
}
