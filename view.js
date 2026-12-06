// Rotatable 3D view of the simulated sheet, the ground and the magnet (three.js).
// Scene units are millimetres: x = travel direction, y = up, z = across the width.
import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";

const COLORS = {
  sheet: 0x2f3b4a, wall: 0x8a6d3b, ground: 0xd7dde6, grid: 0x9aa5b4, north: 0xc62828, south: 0x1e5aa8,
  magnetization: 0xe8710a, field: 0x0b6e99,
};

const GROUND_LENGTH = 120; // mm, long enough for the jump examples

export function createView(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xeef1f5);
  const camera = new THREE.PerspectiveCamera(35, 4 / 3, 0.05, 3000);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;

  scene.add(new THREE.HemisphereLight(0xffffff, 0x8a94a3, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.8);
  sun.position.set(3, 8, 6);
  scene.add(sun);

  // ground: thin translucent slab so a magnet underneath stays visible
  const ground = new THREE.Mesh(
    new THREE.BoxGeometry(GROUND_LENGTH, 0.06, 9),
    new THREE.MeshStandardMaterial({ color: COLORS.ground, transparent: true, opacity: 0.72 }),
  );
  ground.position.y = -0.03;
  scene.add(ground);
  const grid = new THREE.GridHelper(GROUND_LENGTH, GROUND_LENGTH, COLORS.grid, COLORS.grid);
  grid.scale.z = 9 / GROUND_LENGTH;
  grid.position.y = 0.002;
  scene.add(grid);

  const sheetMesh = new THREE.Mesh(
    new THREE.BufferGeometry(),
    new THREE.MeshStandardMaterial({ color: COLORS.sheet, roughness: 0.6, side: THREE.DoubleSide }),
  );
  scene.add(sheetMesh);

  const arrows = new THREE.Group();
  scene.add(arrows);

  // cube magnet: red half = north pole side, pole axis along the group's +x
  const magnet = new THREE.Group();
  const half = (color, sign) => {
    const mesh = new THREE.Mesh(
      new THREE.BoxGeometry(0.5, 1, 1),
      new THREE.MeshStandardMaterial({ color, roughness: 0.4, metalness: 0.3 }),
    );
    mesh.position.x = sign * 0.25;
    return mesh;
  };
  magnet.add(half(COLORS.north, 1), half(COLORS.south, -1));
  scene.add(magnet);

  const fieldArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, COLORS.field, 0.35, 0.22);
  scene.add(fieldArrow);

  // obstacle wall (unit box, scaled and placed in update)
  const wall = new THREE.Mesh(
    new THREE.BoxGeometry(1, 1, 1),
    new THREE.MeshStandardMaterial({ color: COLORS.wall, roughness: 0.8, transparent: true, opacity: 0.85 }),
  );
  wall.visible = false;
  scene.add(wall);

  let lastMagnet = null;
  let lastCentre = [0, 0];

  function setSheet(nodes, width, thickness) {
    // box-section strip: top, bottom, two sides, two end caps (flat shaded)
    const n = nodes.length;
    const normals = nodes.map((p, j) => {
      const a = nodes[Math.max(j - 1, 0)];
      const b = nodes[Math.min(j + 1, n - 1)];
      const len = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
      return [-(b[1] - a[1]) / len, (b[0] - a[0]) / len];
    });
    const corner = (j, up, front) => [
      nodes[j][0] + (up * normals[j][0] * thickness) / 2,
      nodes[j][1] + (up * normals[j][1] * thickness) / 2,
      (front * width) / 2,
    ];
    const pos = [];
    const quad = (a, b, c, d) => pos.push(...a, ...b, ...c, ...a, ...c, ...d);
    for (let j = 0; j < n - 1; j++) {
      quad(corner(j, 1, 1), corner(j + 1, 1, 1), corner(j + 1, 1, -1), corner(j, 1, -1));     // top
      quad(corner(j, -1, -1), corner(j + 1, -1, -1), corner(j + 1, -1, 1), corner(j, -1, 1)); // bottom
      quad(corner(j, -1, 1), corner(j + 1, -1, 1), corner(j + 1, 1, 1), corner(j, 1, 1));     // front
      quad(corner(j, 1, -1), corner(j + 1, 1, -1), corner(j + 1, -1, -1), corner(j, -1, -1)); // back
    }
    quad(corner(0, -1, -1), corner(0, -1, 1), corner(0, 1, 1), corner(0, 1, -1));
    quad(corner(n - 1, -1, 1), corner(n - 1, -1, -1), corner(n - 1, 1, -1), corner(n - 1, 1, 1));
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    geometry.computeVertexNormals();
    sheetMesh.geometry.dispose();
    sheetMesh.geometry = geometry;
  }

  function setArrows(nodes, angles, width, visible) {
    arrows.clear();
    if (!visible) return;
    const every = Math.max(1, Math.round(angles.length / 14));
    for (let i = Math.floor(every / 2); i < angles.length; i += every) {
      const cx = 0.5 * (nodes[i][0] + nodes[i + 1][0]);
      const cy = 0.5 * (nodes[i][1] + nodes[i + 1][1]);
      const dir = new THREE.Vector3(Math.cos(angles[i]), Math.sin(angles[i]), 0);
      const len = 0.34;
      const origin = new THREE.Vector3(cx, cy, width / 2 + 0.12).addScaledVector(dir, -len / 2);
      arrows.add(new THREE.ArrowHelper(dir, origin, len, COLORS.magnetization, 0.14, 0.09));
    }
  }

  // state: { nodes [[x,y]..] mm, width, thickness mm, mAngles [rad] per link,
  //          showM, magnet {x, y, angle, side} mm | null, uniform {angle} | null,
  //          wall [xLeft, xRight, height] mm | null }
  function update(state) {
    const mid = state.nodes[Math.floor(state.nodes.length / 2)];
    lastCentre = [mid[0], mid[1]];
    wall.visible = Boolean(state.wall);
    if (state.wall) {
      const [x0, x1, h] = state.wall;
      wall.scale.set(x1 - x0, h, 9);
      wall.position.set((x0 + x1) / 2, h / 2, 0);
    }
    setSheet(state.nodes, state.width, state.thickness);
    setArrows(state.nodes, state.mAngles, state.width, state.showM);
    magnet.visible = Boolean(state.magnet);
    if (state.magnet) {
      magnet.position.set(state.magnet.x, state.magnet.y, 0);
      magnet.rotation.z = state.magnet.angle;
      magnet.scale.setScalar(state.magnet.side);
      lastMagnet = state.magnet;
    }
    fieldArrow.visible = Boolean(state.uniform);
    if (state.uniform) {
      const dir = new THREE.Vector3(Math.cos(state.uniform.angle), Math.sin(state.uniform.angle), 0);
      fieldArrow.setDirection(dir);
      fieldArrow.position.set(lastCentre[0] - 2.6, lastCentre[1] + 2.4, 0).addScaledVector(dir, -0.5);
    }
  }

  function viewRobot() {
    camera.position.set(lastCentre[0] + 2.6, 2.4, 8.2);
    controls.target.set(lastCentre[0], 0.7, 0);
    controls.update();
  }

  // frame a jump: x range [xMin, xMax] and heights up to `height` (mm), seen from the side
  function viewJump(xMin, xMax, height) {
    const cx = (xMin + xMax) / 2;
    const span = Math.max(xMax - xMin, height * camera.aspect, 8);
    const dist = (span / camera.aspect / 2) / Math.tan((camera.fov * Math.PI) / 360) * 1.15;
    controls.target.set(cx, height * 0.45, 0);
    camera.position.set(cx + dist * 0.12, height * 0.45 + dist * 0.12, dist);
    controls.update();
  }

  function viewSetup() {
    const m = lastMagnet ?? { x: 0, y: -50 };
    const reach = Math.max(60, Math.hypot(m.x, m.y));
    controls.target.set(m.x / 2, m.y / 2, 0);
    camera.position.set(m.x / 2 + reach * 0.9, m.y / 2 + reach * 0.5, reach * 2.4);
    controls.update();
  }

  function resize() {
    const { clientWidth: w, clientHeight: h } = container;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(container);
  resize();
  viewRobot();

  renderer.setAnimationLoop(() => {
    controls.update();
    renderer.render(scene, camera);
  });

  return { update, viewRobot, viewSetup, viewJump };
}
