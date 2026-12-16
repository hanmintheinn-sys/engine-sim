import * as THREE from '../../vendor/three.module.min.js';

export function createViewport(container) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0b1017);

  const camera = new THREE.PerspectiveCamera(42, container.clientWidth / Math.max(1, container.clientHeight), 0.5, 10000);
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(container.clientWidth, container.clientHeight);
  renderer.domElement.style.touchAction = 'none';
  container.appendChild(renderer.domElement);

  scene.add(new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.0));
  const key = new THREE.DirectionalLight(0xffffff, 1.35);
  key.position.set(280, 420, 320);
  scene.add(key);
  const rim = new THREE.DirectionalLight(0x38bdf8, 0.55);
  rim.position.set(-260, -140, -240);
  scene.add(rim);

  const grid = new THREE.GridHelper(600, 24, 0x00e5ff, 0x1e293b);
  grid.position.y = -80;
  scene.add(grid);
  scene.add(new THREE.AxesHelper(110)); // +X Front(Red), +Y Head(Green), +Z Exhaust(Blue)

  const assemblyGroup = new THREE.Group();
  assemblyGroup.name = 'Workspace_Assembly';
  scene.add(assemblyGroup);

  // Zero-dependency spherical OrbitControls (Mouse + Touch)
  const orbit = { theta: 0.72, phi: 1.12, radius: 420, target: new THREE.Vector3(0, 30, 0) };
  const updateCam = () => {
    orbit.phi = Math.max(0.08, Math.min(Math.PI - 0.08, orbit.phi));
    orbit.radius = Math.max(40, Math.min(2500, orbit.radius));
    camera.position.set(
      orbit.target.x + orbit.radius * Math.sin(orbit.phi) * Math.sin(orbit.theta),
      orbit.target.y + orbit.radius * Math.cos(orbit.phi),
      orbit.target.z + orbit.radius * Math.sin(orbit.phi) * Math.cos(orbit.theta)
    );
    camera.lookAt(orbit.target);
  };
  updateCam();

  let dragging = false, lx = 0, ly = 0, pinchDist = 0;
  const dom = renderer.domElement;
  dom.addEventListener('pointerdown', (e) => { dragging = true; lx = e.clientX; ly = e.clientY; dom.setPointerCapture(e.pointerId); });
  dom.addEventListener('pointermove', (e) => {
    if (!dragging) return;
    orbit.theta -= (e.clientX - lx) * 0.008;
    orbit.phi   -= (e.clientY - ly) * 0.008;
    lx = e.clientX; ly = e.clientY;
    updateCam();
  });
  dom.addEventListener('pointerup', () => { dragging = false; });
  dom.addEventListener('wheel', (e) => { e.preventDefault(); orbit.radius *= (1 + Math.sign(e.deltaY) * 0.1); updateCam(); }, { passive: false });
  dom.addEventListener('touchmove', (e) => {
    if (e.touches.length === 2) {
      const d = Math.hypot(e.touches[0].clientX - e.touches[1].clientX, e.touches[0].clientY - e.touches[1].clientY);
      if (pinchDist > 0) { orbit.radius *= pinchDist / Math.max(1, d); updateCam(); }
      pinchDist = d;
    }
  }, { passive: true });
  dom.addEventListener('touchend', () => { pinchDist = 0; });

  const onResize = () => {
    const w = container.clientWidth, h = Math.max(1, container.clientHeight);
    camera.aspect = w / h; camera.updateProjectionMatrix(); renderer.setSize(w, h);
  };
  window.addEventListener('resize', onResize);

  const frameObject = (obj) => {
    const box = new THREE.Box3().setFromObject(obj);
    if (box.isEmpty()) return;
    const size = box.getSize(new THREE.Vector3());
    box.getCenter(orbit.target);
    orbit.radius = Math.max(110, size.length() * 1.45);
    updateCam();
  };

  (function loop() { requestAnimationFrame(loop); renderer.render(scene, camera); })();
  return { scene, camera, renderer, assemblyGroup, frameObject, onResize };
}
