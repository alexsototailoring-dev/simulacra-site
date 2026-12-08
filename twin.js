import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import {
  WAREHOUSE,
  FIXED_DT,
  ROBOT_FOOTPRINT,
  SAFETY_OBB_CLEARANCE_M,
  POLICIES,
  NODES,
  EDGE_PAIRS,
  ROBOT_SPECS,
  edgeKey,
  WarehouseSimEngine,
  ESTOP_RESET_CONFIRMATION,
  getMonotonicNowSec,
} from './sim-engine.js?v=0.6.1-public.1';
import { RosBridgeClient, DEFAULT_BRIDGE_URL } from './ros-bridge-client.js?v=0.6.1-public.1';
import {
  ExternalExperimentRecorder,
  ExternalExperimentReplayer,
} from './experiment-recorder.js?v=0.6.1-public.1';

/**
 * Simulacra Twin v0.4.2 — External Experiment Replay Integrity (3D Renderer & Live HUD)
 *
 * Architecture:
 *  - Deterministic two-phase simulation math, safe pathfinding, exact 2D OBB
 *    swept collision detection (0.92 x 1.18 m), canonical robot-ID ordering,
 *    strengthened SLA accounting, and headless benchmarking live in
 *    `sim-engine.js` (fixed dt = 0.05s).
 *  - Benchmark Lab (`benchmark-lab.js`) initializes completely independently of
 *    Three.js and WebGL via its own <script type="module"> entry point.
 *  - This module handles 3D Three.js rendering, OrbitControls, responsive
 *    mobile camera fitting, raycast selection, and Live 3D HUD synchronization.
 */

const uiState = {
  appMode: document.body.dataset.appMode || 'live',
  running: true,
  speedMultiplier: 1.0,
  selectedRobotId: 'AMR-01',
  cameraMode: 'overview',
  showGraph: true,
  showBoundaries: true,
  showLabels: true,
  showLidar: false,
  autoFaultMode: false,
  autoFaultTimer: 12.0,
};

// Synchronize Live 3D rendering state with decoupled Benchmark Lab mode switches
window.addEventListener('simulacra:mode-change', (ev) => {
  const mode = ev.detail && ev.detail.mode ? ev.detail.mode : 'live';
  uiState.appMode = mode;
  if (mode === 'live' && typeof syncViewportSize === 'function') {
    requestAnimationFrame(() => syncViewportSize(true));
  }
});
window.__SIMULACRA_LIVE_3D_READY__ = true;

// ============================================================================
// 1. SCENE, CAMERA, RENDERER, LIGHTING & ORBIT CONTROLS
// ============================================================================
const viewportEl = document.getElementById('viewport');
const labelsLayerEl = document.getElementById('labels-layer');

function getViewportSize() {
  const rect = viewportEl.getBoundingClientRect();
  const navH = window.innerWidth <= 960 ? 54 : 60;
  const fallbackW = (window.visualViewport && window.visualViewport.width) || window.innerWidth || 390;
  const fallbackH =
    ((window.visualViewport && window.visualViewport.height) || window.innerHeight || 720) - navH;
  const w = Math.max(1, Math.round(rect.width || viewportEl.clientWidth || fallbackW));
  const h = Math.max(1, Math.round(rect.height || viewportEl.clientHeight || fallbackH));
  return { w, h };
}

let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'default' });
  const fbEl = document.getElementById('fallback');
  if (fbEl) fbEl.style.display = 'none';
} catch (err) {
  document.getElementById('fallback').style.display = 'flex';
  throw err;
}

const initialSize = getViewportSize();
let lastViewportW = initialSize.w;
let lastViewportH = initialSize.h;

renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setSize(initialSize.w, initialSize.h, false);
renderer.domElement.style.width = '100%';
renderer.domElement.style.height = '100%';
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.12;
viewportEl.insertBefore(renderer.domElement, labelsLayerEl);

renderer.domElement.addEventListener('webglcontextlost', (e) => {
  e.preventDefault();
});

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x070b14);
scene.fog = new THREE.Fog(0x070b14, 150, 320);

const camera = new THREE.PerspectiveCamera(46, initialSize.w / initialSize.h, 0.1, 380);
camera.position.set(0, 35, 42);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.maxPolarAngle = Math.PI / 2 - 0.05;
controls.minDistance = 7;
controls.maxDistance = 175;
controls.target.set(0, 0.4, 0.8);
controls.update();

// Lighting rig
const hemiLight = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.95);
hemiLight.position.set(0, 30, 0);
scene.add(hemiLight);

const dirLight = new THREE.DirectionalLight(0xffffff, 1.55);
dirLight.position.set(22, 34, 24);
dirLight.castShadow = true;
const shadowRes = window.innerWidth <= 960 ? 1024 : 2048;
dirLight.shadow.mapSize.set(shadowRes, shadowRes);
dirLight.shadow.camera.near = 5;
dirLight.shadow.camera.far = 110;
dirLight.shadow.camera.left = -32;
dirLight.shadow.camera.right = 32;
dirLight.shadow.camera.top = 26;
dirLight.shadow.camera.bottom = -26;
dirLight.shadow.bias = -0.0005;
scene.add(dirLight);

const fillLight = new THREE.DirectionalLight(0x60a5fa, 0.45);
fillLight.position.set(-26, 18, -16);
scene.add(fillLight);

const wallLightGeo = new THREE.BoxGeometry(5.2, 0.14, 0.18);
const wallLightMat = new THREE.MeshBasicMaterial({ color: 0xe0f2fe });
[-16, -5.5, 5.5, 16].forEach((lx) => {
  const fixture = new THREE.Mesh(wallLightGeo, wallLightMat);
  fixture.position.set(lx, 5.05, -WAREHOUSE.depth / 2 + 0.12);
  scene.add(fixture);
});

// ============================================================================
// 2. PROCEDURAL FLOOR, SAFETY MARKINGS & INDUSTRIAL ENVELOPE
// ============================================================================
function createFloorTexture() {
  const canvas = document.createElement('canvas');
  canvas.width = 1024;
  canvas.height = 1024;
  const ctx = canvas.getContext('2d');

  ctx.fillStyle = '#2b323d';
  ctx.fillRect(0, 0, 1024, 1024);

  let texSeed = 1337;
  const nextRand = () => {
    texSeed = (texSeed * 1664525 + 1013904223) % 4294967296;
    return texSeed / 4294967296;
  };
  for (let i = 0; i < 9000; i++) {
    const x = nextRand() * 1024;
    const y = nextRand() * 1024;
    ctx.fillStyle = nextRand() > 0.5 ? 'rgba(255,255,255,0.03)' : 'rgba(0,0,0,0.05)';
    ctx.fillRect(x, y, 3, 3);
  }

  ctx.strokeStyle = 'rgba(15, 23, 42, 0.42)';
  ctx.lineWidth = 2;
  for (let p = 0; p <= 1024; p += 128) {
    ctx.beginPath();
    ctx.moveTo(p, 0);
    ctx.lineTo(p, 1024);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(0, p);
    ctx.lineTo(1024, p);
    ctx.stroke();
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(6, 4.25);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

const floorMesh = new THREE.Mesh(
  new THREE.PlaneGeometry(WAREHOUSE.width, WAREHOUSE.depth),
  new THREE.MeshStandardMaterial({ map: createFloorTexture(), roughness: 0.84, metalness: 0.08 })
);
floorMesh.rotation.x = -Math.PI / 2;
floorMesh.receiveShadow = true;
scene.add(floorMesh);

const outerGround = new THREE.Mesh(
  new THREE.PlaneGeometry(240, 240),
  new THREE.MeshStandardMaterial({ color: 0x060912, roughness: 0.96 })
);
outerGround.rotation.x = -Math.PI / 2;
outerGround.position.y = -0.04;
scene.add(outerGround);

const wallLowerMat = new THREE.MeshStandardMaterial({ color: 0x1e2532, roughness: 0.85, metalness: 0.12 });
const wallUpperMat = new THREE.MeshStandardMaterial({ color: 0x2a3342, roughness: 0.8, metalness: 0.1 });
const accentBandMat = new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.65, metalness: 0.2 });
const steelColumnMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.5, metalness: 0.55 });

function addWallSection(w, h, d, x, y, z, mat) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat);
  mesh.position.set(x, y, z);
  mesh.receiveShadow = true;
  mesh.castShadow = true;
  scene.add(mesh);
}

addWallSection(WAREHOUSE.width + 0.6, 2.2, 0.35, 0, 1.1, -WAREHOUSE.depth / 2 - 0.17, wallLowerMat);
addWallSection(WAREHOUSE.width + 0.6, 0.25, 0.38, 0, 2.32, -WAREHOUSE.depth / 2 - 0.17, accentBandMat);
addWallSection(WAREHOUSE.width + 0.6, 3.1, 0.35, 0, 4.0, -WAREHOUSE.depth / 2 - 0.17, wallUpperMat);

addWallSection(0.35, 2.2, WAREHOUSE.depth, -WAREHOUSE.width / 2 - 0.17, 1.1, 0, wallLowerMat);
addWallSection(0.38, 0.25, WAREHOUSE.depth, -WAREHOUSE.width / 2 - 0.17, 2.32, 0, accentBandMat);
addWallSection(0.35, 3.1, WAREHOUSE.depth, -WAREHOUSE.width / 2 - 0.17, 4.0, 0, wallUpperMat);

addWallSection(0.35, 2.2, WAREHOUSE.depth, WAREHOUSE.width / 2 + 0.17, 1.1, 0, wallLowerMat);
addWallSection(0.38, 0.25, WAREHOUSE.depth, WAREHOUSE.width / 2 + 0.17, 2.32, 0, accentBandMat);
addWallSection(0.35, 3.1, WAREHOUSE.depth, WAREHOUSE.width / 2 + 0.17, 4.0, 0, wallUpperMat);

addWallSection(WAREHOUSE.width + 0.6, 0.22, 0.25, 0, 0.11, WAREHOUSE.depth / 2 + 0.12, steelColumnMat);

const colGeo = new THREE.BoxGeometry(0.45, WAREHOUSE.wallHeight, 0.45);
for (let x = -24; x <= 24; x += 8) {
  const c = new THREE.Mesh(colGeo, steelColumnMat);
  c.position.set(x, WAREHOUSE.wallHeight / 2, -WAREHOUSE.depth / 2 + 0.1);
  c.castShadow = true;
  scene.add(c);
}
for (let z = -10; z <= 14; z += 8) {
  [-WAREHOUSE.width / 2 + 0.1, WAREHOUSE.width / 2 - 0.1].forEach((cx) => {
    const c = new THREE.Mesh(colGeo, steelColumnMat);
    c.position.set(cx, WAREHOUSE.wallHeight / 2, z);
    c.castShadow = true;
    scene.add(c);
  });
}

const paintYellowMat = new THREE.MeshBasicMaterial({ color: 0xeab308 });
const paintCyanMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8 });
const paintGreenMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
const paintAmberMat = new THREE.MeshBasicMaterial({ color: 0xf59e0b });
const paintPurpleMat = new THREE.MeshBasicMaterial({ color: 0xa855f7 });

function addFloorStrip(x, z, w, d, mat = paintYellowMat, y = 0.012) {
  const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), mat);
  m.rotation.x = -Math.PI / 2;
  m.position.set(x, y, z);
  scene.add(m);
  return m;
}

function addZoneOutline(cx, cz, w, d, mat, fillHex = null) {
  const t = 0.13;
  addFloorStrip(cx, cz - d / 2, w, t, mat);
  addFloorStrip(cx, cz + d / 2, w, t, mat);
  addFloorStrip(cx - w / 2, cz, t, d, mat);
  addFloorStrip(cx + w / 2, cz, t, d, mat);

  if (fillHex !== null) {
    const fill = new THREE.Mesh(
      new THREE.PlaneGeometry(w - t * 2, d - t * 2),
      new THREE.MeshBasicMaterial({ color: fillHex, transparent: true, opacity: 0.09, depthWrite: false })
    );
    fill.rotation.x = -Math.PI / 2;
    fill.position.set(cx, 0.006, cz);
    scene.add(fill);
  }
}

addFloorStrip(0, -14.0, 34, 0.11, paintYellowMat);
addFloorStrip(0, -3.0, 28, 0.11, paintYellowMat);
addFloorStrip(0, 7.5, 36, 0.11, paintYellowMat);
addFloorStrip(-13.5, -1.5, 0.11, 25.5, paintYellowMat);
addFloorStrip(13.5, -1.5, 0.11, 25.5, paintYellowMat);
[-6.35, 0, 6.35].forEach((ax) => addFloorStrip(ax, -3.25, 0.09, 21.5, paintYellowMat));

// ============================================================================
// 3. WAREHOUSE ZONES: RACKS, INBOUND, OUTBOUND, PACKING & CHARGING
// ============================================================================
const boundaryGroup = new THREE.Group();
scene.add(boundaryGroup);

function addStaticCollisionBoundary(cx, cz, w, d) {
  const pad = 0.38;
  const bw = w + pad * 2;
  const bd = d + pad * 2;
  const pts = [
    new THREE.Vector3(cx - bw / 2, 0.035, cz - bd / 2),
    new THREE.Vector3(cx + bw / 2, 0.035, cz - bd / 2),
    new THREE.Vector3(cx + bw / 2, 0.035, cz + bd / 2),
    new THREE.Vector3(cx - bw / 2, 0.035, cz + bd / 2),
    new THREE.Vector3(cx - bw / 2, 0.035, cz - bd / 2),
  ];
  boundaryGroup.add(
    new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineBasicMaterial({ color: 0xf97316, transparent: true, opacity: 0.58 })
    )
  );
  const fill = new THREE.Mesh(
    new THREE.PlaneGeometry(bw, bd),
    new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.06, depthWrite: false })
  );
  fill.rotation.x = -Math.PI / 2;
  fill.position.set(cx, 0.008, cz);
  boundaryGroup.add(fill);
}

const rackPostMat = new THREE.MeshStandardMaterial({ color: 0x1d4ed8, roughness: 0.45, metalness: 0.65 });
const rackBeamMat = new THREE.MeshStandardMaterial({ color: 0xea580c, roughness: 0.5, metalness: 0.35 });
const palletWoodMat = new THREE.MeshStandardMaterial({ color: 0x92623a, roughness: 0.9, metalness: 0.02 });
const boxMats = [
  new THREE.MeshStandardMaterial({ color: 0xc89b6c, roughness: 0.88 }),
  new THREE.MeshStandardMaterial({ color: 0xb78858, roughness: 0.9 }),
  new THREE.MeshStandardMaterial({ color: 0xd4aa7d, roughness: 0.86 }),
];

let propSeed = 42;
function seededPropRand() {
  propSeed = (propSeed * 1664525 + 1013904223) % 4294967296;
  return propSeed / 4294967296;
}

function createPalletWithBoxes(x, y, z, scale = 1.0) {
  const group = new THREE.Group();
  const pallet = new THREE.Mesh(new THREE.BoxGeometry(1.15 * scale, 0.14, 1.05 * scale), palletWoodMat);
  pallet.position.y = 0.07;
  pallet.castShadow = true;
  pallet.receiveShadow = true;
  group.add(pallet);

  if (seededPropRand() > 0.35) {
    [-0.26 * scale, 0.26 * scale].forEach((dx) => {
      const h = 0.52 + seededPropRand() * 0.35;
      const box = new THREE.Mesh(
        new THREE.BoxGeometry(0.46 * scale, h, 0.82 * scale),
        boxMats[Math.floor(seededPropRand() * boxMats.length)]
      );
      box.position.set(dx, 0.14 + h / 2, (seededPropRand() - 0.5) * 0.08);
      box.castShadow = true;
      box.receiveShadow = true;
      group.add(box);
    });
  } else {
    const h = 0.65 + seededPropRand() * 0.35;
    const box = new THREE.Mesh(
      new THREE.BoxGeometry(0.95 * scale, h, 0.88 * scale),
      boxMats[Math.floor(seededPropRand() * boxMats.length)]
    );
    box.position.y = 0.14 + h / 2;
    box.castShadow = true;
    box.receiveShadow = true;
    group.add(box);
  }
  group.position.set(x, y, z);
  return group;
}

function createRackBlock(cx, cz, bays) {
  const bayLen = 2.25;
  const totalLen = bays * bayLen;
  const rackW = 2.0;
  const rackH = 4.2;
  const levels = [0.0, 1.45, 2.9];
  const group = new THREE.Group();

  const postGeo = new THREE.BoxGeometry(0.1, rackH, 0.1);
  for (let i = 0; i <= bays; i++) {
    const lz = -totalLen / 2 + i * bayLen;
    [-rackW / 2 + 0.06, rackW / 2 - 0.06].forEach((lx) => {
      const post = new THREE.Mesh(postGeo, rackPostMat);
      post.position.set(lx, rackH / 2, lz);
      post.castShadow = true;
      post.receiveShadow = true;
      group.add(post);
    });
  }

  const beamGeo = new THREE.BoxGeometry(0.08, 0.12, totalLen);
  levels.slice(1).forEach((ly) => {
    [-rackW / 2 + 0.06, rackW / 2 - 0.06].forEach((lx) => {
      const beam = new THREE.Mesh(beamGeo, rackBeamMat);
      beam.position.set(lx, ly, 0);
      beam.castShadow = true;
      group.add(beam);
    });
  });

  [-rackW / 2 + 0.06, rackW / 2 - 0.06].forEach((lx) => {
    const topBeam = new THREE.Mesh(beamGeo, rackPostMat);
    topBeam.position.set(lx, rackH - 0.06, 0);
    group.add(topBeam);
  });

  for (let i = 0; i < bays; i++) {
    const lz = -totalLen / 2 + (i + 0.5) * bayLen;
    levels.forEach((ly) => {
      if (seededPropRand() > 0.14) group.add(createPalletWithBoxes(-0.42, ly + 0.04, lz, 0.72));
      if (seededPropRand() > 0.14) group.add(createPalletWithBoxes(0.42, ly + 0.04, lz, 0.72));
    });
  }

  group.position.set(cx, 0, cz);
  scene.add(group);
  addStaticCollisionBoundary(cx, cz, rackW, totalLen);
}

[-9.5, -3.2, 3.2, 9.5].forEach((rx) => {
  createRackBlock(rx, -8.1, 3);
  createRackBlock(rx, 1.5, 2.6);
});

// Inbound Dock (West)
addZoneOutline(-20.2, -3.0, 5.4, 12.6, paintCyanMat, 0x38bdf8);
const dockDoorMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.6, metalness: 0.4 });
const dockFrameMat = new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.4, metalness: 0.5 });
[-6.0, 0.0].forEach((dz) => {
  const door = new THREE.Mesh(new THREE.BoxGeometry(0.18, 3.4, 3.2), dockDoorMat);
  door.position.set(-23.85, 1.7, dz);
  scene.add(door);
  const header = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.22, 3.4), dockFrameMat);
  header.position.set(-23.82, 3.5, dz);
  scene.add(header);
  scene.add(createPalletWithBoxes(-21.6, 0, dz - 0.7, 0.92));
  scene.add(createPalletWithBoxes(-21.6, 0, dz + 0.7, 0.88));
});
addStaticCollisionBoundary(-21.7, -3.0, 2.2, 10.6);

// Outbound Dock (East)
addZoneOutline(20.2, -3.0, 5.4, 12.6, paintGreenMat, 0x22c55e);
const outFrameMat = new THREE.MeshStandardMaterial({ color: 0x22c55e, roughness: 0.4, metalness: 0.5 });
[-6.0, 0.0].forEach((dz) => {
  const door = new THREE.Mesh(new THREE.BoxGeometry(0.18, 3.4, 3.2), dockDoorMat);
  door.position.set(23.85, 1.7, dz);
  scene.add(door);
  const header = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.22, 3.4), outFrameMat);
  header.position.set(23.82, 3.5, dz);
  scene.add(header);
  scene.add(createPalletWithBoxes(21.6, 0, dz - 0.65, 0.9));
  scene.add(createPalletWithBoxes(21.6, 0, dz + 0.65, 0.85));
});
addStaticCollisionBoundary(21.7, -3.0, 2.2, 10.6);

// Packing Station (South-Center)
addZoneOutline(1.0, 13.0, 14.4, 5.4, paintAmberMat, 0xf59e0b);
const conveyorFrameMat = new THREE.MeshStandardMaterial({ color: 0x1e3a8a, roughness: 0.45, metalness: 0.6 });
const conveyorBeltMat = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.65, metalness: 0.3 });

const conveyorBed = new THREE.Mesh(new THREE.BoxGeometry(12.2, 0.22, 1.15), conveyorFrameMat);
conveyorBed.position.set(1.0, 0.88, 12.6);
conveyorBed.castShadow = true;
conveyorBed.receiveShadow = true;
scene.add(conveyorBed);

const conveyorBelt = new THREE.Mesh(new THREE.BoxGeometry(12.0, 0.05, 0.92), conveyorBeltMat);
conveyorBelt.position.set(1.0, 1.01, 12.6);
scene.add(conveyorBelt);

[-4.5, -1.5, 1.5, 4.5, 6.8].forEach((lx) => {
  [-0.45, 0.45].forEach((dz) => {
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.82, 0.1), steelColumnMat);
    leg.position.set(lx, 0.41, 12.6 + dz);
    scene.add(leg);
  });
});

const archMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.4, metalness: 0.7 });
const archLeft = new THREE.Mesh(new THREE.BoxGeometry(0.16, 1.6, 0.16), archMat);
archLeft.position.set(1.0, 1.6, 11.95);
const archRight = archLeft.clone();
archRight.position.set(1.0, 1.6, 13.25);
const archTop = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.22, 1.5), archMat);
archTop.position.set(1.0, 2.35, 12.6);
const scanGlow = new THREE.Mesh(
  new THREE.BoxGeometry(0.08, 0.05, 1.1),
  new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
);
scanGlow.position.set(1.0, 2.22, 12.6);
scene.add(archLeft, archRight, archTop, scanGlow);

const conveyorBoxes = [];
for (let i = 0; i < 6; i++) {
  const b = new THREE.Mesh(new THREE.BoxGeometry(0.62, 0.42, 0.56), boxMats[i % boxMats.length]);
  b.position.set(-4.5 + i * 2.0, 1.24, 12.6);
  b.castShadow = true;
  scene.add(b);
  conveyorBoxes.push(b);
}

const tableMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.7, metalness: 0.35 });
[-3.2, 1.0, 5.2].forEach((tx) => {
  const top = new THREE.Mesh(new THREE.BoxGeometry(2.2, 0.1, 1.05), tableMat);
  top.position.set(tx, 0.92, 14.55);
  top.castShadow = true;
  scene.add(top);
  const monitor = new THREE.Mesh(
    new THREE.BoxGeometry(0.45, 0.3, 0.05),
    new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
  );
  monitor.position.set(tx + 0.65, 1.28, 14.85);
  scene.add(monitor);
});
addStaticCollisionBoundary(1.0, 13.4, 13.0, 3.6);

// Charging Bay (South-West)
addZoneOutline(-17.0, 13.6, 10.6, 4.4, paintPurpleMat, 0xa855f7);
const chargerBodyMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4, metalness: 0.65 });
const chargerGlowMat = new THREE.MeshBasicMaterial({ color: 0xa855f7 });
const chargerPadMat = new THREE.MeshBasicMaterial({ color: 0x9333ea, transparent: true, opacity: 0.35 });

[-21.0, -19.0, -17.0, -15.0, -13.0].forEach((cx) => {
  const dockTower = new THREE.Mesh(new THREE.BoxGeometry(0.65, 1.25, 0.45), chargerBodyMat);
  dockTower.position.set(cx, 0.625, 15.25);
  dockTower.castShadow = true;
  scene.add(dockTower);
  const strip = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.09, 0.08), chargerGlowMat);
  strip.position.set(cx, 1.05, 15.0);
  scene.add(strip);
  const pad = new THREE.Mesh(new THREE.PlaneGeometry(1.25, 1.4), chargerPadMat);
  pad.rotation.x = -Math.PI / 2;
  pad.position.set(cx, 0.018, 13.8);
  scene.add(pad);
});

// ============================================================================
// 4. WAYPOINT GRAPH VISUALS & DYNAMIC BARRICADE MESHES
// ============================================================================
const graphGroup = new THREE.Group();
scene.add(graphGroup);
const edgeVisuals = [];

EDGE_PAIRS.forEach(([a, b]) => {
  const na = NODES[a];
  const nb = NODES[b];
  const pts = [new THREE.Vector3(na.x, 0.055, na.z), new THREE.Vector3(nb.x, 0.055, nb.z)];
  const mat = new THREE.LineBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.72 });
  const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), mat);
  graphGroup.add(line);
  edgeVisuals.push({ key: edgeKey(a, b), a, b, line, mat, congestion: 0 });
});

const nodeVisuals = {};
const nodeDotGeo = new THREE.CircleGeometry(0.24, 16);
const nodeRingGeo = new THREE.RingGeometry(0.28, 0.38, 16);

Object.entries(NODES).forEach(([id, pos]) => {
  const dotMat = new THREE.MeshBasicMaterial({ color: 0xe2fce8 });
  const dot = new THREE.Mesh(nodeDotGeo, dotMat);
  dot.rotation.x = -Math.PI / 2;
  dot.position.set(pos.x, 0.06, pos.z);

  const ringMat = new THREE.MeshBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.78 });
  const ring = new THREE.Mesh(nodeRingGeo, ringMat);
  ring.rotation.x = -Math.PI / 2;
  ring.position.set(pos.x, 0.058, pos.z);

  graphGroup.add(dot, ring);
  nodeVisuals[id] = { dot, ring, dotMat, ringMat };
});

const blockagesGroup = new THREE.Group();
scene.add(blockagesGroup);
const barricadeMeshes = new Map();

function createBarricadeMesh(a, b) {
  const na = NODES[a];
  const nb = NODES[b];
  const mx = (na.x + nb.x) / 2;
  const mz = (na.z + nb.z) / 2;
  const angle = Math.atan2(nb.x - na.x, nb.z - na.z);

  const group = new THREE.Group();
  group.position.set(mx, 0, mz);
  group.rotation.y = angle;

  const spilledPallet = new THREE.Mesh(new THREE.BoxGeometry(1.45, 0.14, 1.1), palletWoodMat);
  spilledPallet.position.set(-0.22, 0.08, 0.15);
  spilledPallet.rotation.y = 0.35;
  spilledPallet.castShadow = true;
  group.add(spilledPallet);

  const fallenCrate = new THREE.Mesh(new THREE.BoxGeometry(0.88, 0.72, 0.78), boxMats[0]);
  fallenCrate.position.set(-0.18, 0.5, 0.12);
  fallenCrate.rotation.set(0.18, 0.42, -0.22);
  fallenCrate.castShadow = true;
  group.add(fallenCrate);

  const bar = new THREE.Mesh(
    new THREE.BoxGeometry(2.3, 0.24, 0.14),
    new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0x991b1b, emissiveIntensity: 0.45, roughness: 0.4 })
  );
  bar.position.set(0, 0.75, -0.45);
  bar.castShadow = true;
  group.add(bar);

  const legMat = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.5 });
  [-0.95, 0.95].forEach((lx) => {
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.95, 0.14), legMat);
    leg.position.set(lx, 0.475, -0.45);
    group.add(leg);
  });

  const coneGeo = new THREE.ConeGeometry(0.22, 0.62, 12);
  const coneMat = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.45 });
  [[0.85, 0.31, 0.48], [-0.95, 0.31, 0.52]].forEach(([cx, cy, cz]) => {
    const cone = new THREE.Mesh(coneGeo, coneMat);
    cone.position.set(cx, cy, cz);
    cone.castShadow = true;
    group.add(cone);
  });

  const ringMat = new THREE.MeshBasicMaterial({
    color: 0xef4444,
    transparent: true,
    opacity: 0.85,
    side: THREE.DoubleSide,
  });
  const ring = new THREE.Mesh(new THREE.RingGeometry(1.42, 1.62, 32), ringMat);
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = 0.05;
  group.add(ring);

  const fill = new THREE.Mesh(
    new THREE.CircleGeometry(1.42, 32),
    new THREE.MeshBasicMaterial({
      color: 0xef4444,
      transparent: true,
      opacity: 0.16,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  fill.rotation.x = -Math.PI / 2;
  fill.position.y = 0.036;
  group.add(fill);

  blockagesGroup.add(group);
  return { group, ringMat };
}

function syncBarricadeMeshes() {
  for (const [key, blk] of engine.activeBlockages.entries()) {
    if (!barricadeMeshes.has(key)) {
      barricadeMeshes.set(key, createBarricadeMesh(blk.a, blk.b));
    }
  }
  for (const [key, vis] of barricadeMeshes.entries()) {
    if (!engine.activeBlockages.has(key)) {
      blockagesGroup.remove(vis.group);
      barricadeMeshes.delete(key);
    }
  }
}

// ============================================================================
// 5. SIMULATION ENGINE INSTANCE & AMR 3D MESHES
// ============================================================================
const engine = new WarehouseSimEngine({
  fleetSize: 5,
  policyKey: 'balanced',
  scenarioKey: 'normal',
  seed: 42,
  durationSec: 3600,
  useScenarioSchedule: false,
});

const robotsGroup = new THREE.Group();
scene.add(robotsGroup);

function createAMRMesh(robotId, accentHex) {
  const root = new THREE.Group();
  root.userData.robotId = robotId;

  const chassis = new THREE.Mesh(
    new THREE.BoxGeometry(ROBOT_FOOTPRINT.width, 0.3, ROBOT_FOOTPRINT.length),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.35, metalness: 0.72 })
  );
  chassis.position.y = 0.24;
  chassis.castShadow = true;
  chassis.receiveShadow = true;
  chassis.userData.robotId = robotId;
  root.add(chassis);

  const deck = new THREE.Mesh(
    new THREE.BoxGeometry(0.82, 0.08, 1.02),
    new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.4, metalness: 0.65 })
  );
  deck.position.y = 0.43;
  deck.castShadow = true;
  deck.userData.robotId = robotId;
  root.add(deck);

  const sideTrim = new THREE.Mesh(
    new THREE.BoxGeometry(0.96, 0.06, 0.9),
    new THREE.MeshStandardMaterial({
      color: accentHex,
      roughness: 0.35,
      metalness: 0.4,
      emissive: accentHex,
      emissiveIntensity: 0.25,
    })
  );
  sideTrim.position.y = 0.28;
  root.add(sideTrim);

  const ledMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8 });
  const frontLed = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.06, 0.05), ledMat);
  frontLed.position.set(0, 0.28, 0.6);
  const rearLed = new THREE.Mesh(new THREE.BoxGeometry(0.56, 0.05, 0.05), ledMat);
  rearLed.position.set(0, 0.28, -0.6);
  root.add(frontLed, rearLed);

  const wheelGeo = new THREE.CylinderGeometry(0.11, 0.11, 0.08, 14);
  wheelGeo.rotateZ(Math.PI / 2);
  const wheelMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.9 });
  [[-0.47, 0.11, 0.36], [0.47, 0.11, 0.36], [-0.47, 0.11, -0.36], [0.47, 0.11, -0.36]].forEach(([wx, wy, wz]) => {
    const wheel = new THREE.Mesh(wheelGeo, wheelMat);
    wheel.position.set(wx, wy, wz);
    root.add(wheel);
  });

  const lidarBase = new THREE.Mesh(
    new THREE.CylinderGeometry(0.12, 0.14, 0.16, 16),
    new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.3, metalness: 0.8 })
  );
  lidarBase.position.set(0, 0.54, 0.32);
  root.add(lidarBase);

  const lidarHead = new THREE.Mesh(
    new THREE.CylinderGeometry(0.11, 0.11, 0.09, 16),
    new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
  );
  lidarHead.position.set(0, 0.65, 0.32);
  root.add(lidarHead);

  const faultBeaconMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
  const faultBeacon = new THREE.Mesh(new THREE.SphereGeometry(0.22, 14, 14), faultBeaconMat);
  faultBeacon.position.set(0, 1.05, 0.1);
  faultBeacon.visible = false;
  root.add(faultBeacon);

  const cargo = new THREE.Mesh(
    new THREE.BoxGeometry(0.68, 0.48, 0.68),
    new THREE.MeshStandardMaterial({ color: 0xd4a373, roughness: 0.85 })
  );
  cargo.position.set(0, 0.72, -0.1);
  cargo.castShadow = true;
  cargo.visible = false;
  cargo.userData.robotId = robotId;
  root.add(cargo);

  const safetyRingMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.78,
    side: THREE.DoubleSide,
  });
  // Base ring at exact enclosing radius (hypot(0.46, 0.59) ~= 0.748m; enclosing diameter ~= 1.496m),
  // scaled dynamically in syncRobotVisuals to enclosingRadius + policy.safetyObbClearanceM * 0.5
  const baseEncR = ROBOT_FOOTPRINT.enclosingRadius;
  const safetyRing = new THREE.Mesh(new THREE.RingGeometry(baseEncR - 0.03, baseEncR + 0.04, 36), safetyRingMat);
  safetyRing.rotation.x = -Math.PI / 2;
  safetyRing.position.y = 0.04;
  root.add(safetyRing);

  const safetyFillMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.1,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const safetyFill = new THREE.Mesh(new THREE.CircleGeometry(baseEncR, 36), safetyFillMat);
  safetyFill.rotation.x = -Math.PI / 2;
  safetyFill.position.y = 0.032;
  root.add(safetyFill);

  // Exact 0.92 x 1.18 m OBB collision footprint outline (rotates identically with root.rotation.y = yaw)
  const hw = ROBOT_FOOTPRINT.halfWidth;
  const hl = ROBOT_FOOTPRINT.halfLength;
  const obbPts = [
    new THREE.Vector3(-hw, 0.048, -hl),
    new THREE.Vector3(hw, 0.048, -hl),
    new THREE.Vector3(hw, 0.048, hl),
    new THREE.Vector3(-hw, 0.048, hl),
    new THREE.Vector3(-hw, 0.048, -hl),
  ];
  const obbOutlineMat = new THREE.LineBasicMaterial({ color: 0xe0f2fe, transparent: true, opacity: 0.92 });
  const obbOutline = new THREE.Line(new THREE.BufferGeometry().setFromPoints(obbPts), obbOutlineMat);
  root.add(obbOutline);

  const selectRing = new THREE.Mesh(
    new THREE.RingGeometry(1.42, 1.56, 32),
    new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.9, side: THREE.DoubleSide })
  );
  selectRing.rotation.x = -Math.PI / 2;
  selectRing.position.y = 0.046;
  selectRing.visible = false;
  root.add(selectRing);

  const routeLineMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 });
  const routeLine = new THREE.Line(new THREE.BufferGeometry(), routeLineMat);
  scene.add(routeLine);

  robotsGroup.add(root);
  return {
    root,
    cargo,
    ledMat,
    lidarHead,
    faultBeacon,
    faultBeaconMat,
    safetyRing,
    safetyRingMat,
    safetyFill,
    safetyFillMat,
    obbOutline,
    obbOutlineMat,
    selectRing,
    routeLine,
    routeLineMat,
  };
}

const robotVisuals = new Map();
ROBOT_SPECS.forEach((spec) => {
  robotVisuals.set(spec.id, createAMRMesh(spec.id, spec.accent));
});

function syncRobotVisuals(rawDt) {
  const policy = POLICIES[engine.policyKey];
  const pulse = 0.5 + 0.5 * Math.sin(engine.simTime * 8.5);
  const targetRadius =
    ROBOT_FOOTPRINT.enclosingRadius + Math.max(0, policy.safetyObbClearanceM ?? SAFETY_OBB_CLEARANCE_M) * 0.5;
  const ringScale = targetRadius / ROBOT_FOOTPRINT.enclosingRadius;

  for (const r of engine.robots) {
    const vis = robotVisuals.get(r.id);
    if (!vis) continue;

    vis.root.visible = r.active;
    vis.selectRing.visible = r.active && r.id === uiState.selectedRobotId;
    vis.safetyRing.visible = r.active && (uiState.showBoundaries || r.faulted);
    vis.safetyFill.visible = r.active && (uiState.showBoundaries || r.faulted);
    vis.obbOutline.visible = r.active && (uiState.showBoundaries || r.faulted);
    vis.cargo.visible = r.carrying;

    if (!r.active) {
      vis.routeLine.visible = false;
      continue;
    }

    vis.root.position.set(r.x, 0, r.z);
    vis.root.rotation.y = r.yaw;

    if (r.faulted) {
      vis.faultBeacon.visible = true;
      vis.faultBeaconMat.color.setHex(pulse > 0.45 ? 0xef4444 : 0x7f1d1d);
      vis.ledMat.color.setHex(pulse > 0.45 ? 0xef4444 : 0x991b1b);
      vis.safetyRingMat.color.setHex(0xef4444);
      vis.safetyFillMat.color.setHex(0xef4444);
      vis.obbOutlineMat.color.setHex(0xef4444);
      vis.safetyRingMat.opacity = 0.55 + pulse * 0.4;
      vis.safetyRing.scale.setScalar(1.38);
      vis.safetyFill.scale.setScalar(1.38);
      vis.routeLine.visible = false;
      continue;
    }

    vis.faultBeacon.visible = false;
    vis.lidarHead.rotation.y += rawDt * 7.5;
    vis.safetyRing.scale.setScalar(ringScale);
    vis.safetyFill.scale.setScalar(ringScale);
    vis.safetyRingMat.opacity = 0.78;

    if (r.collisionPauseTimer > 0) {
      vis.ledMat.color.setHex(0xef4444);
      vis.safetyRingMat.color.setHex(0xef4444);
      vis.safetyFillMat.color.setHex(0xef4444);
      vis.obbOutlineMat.color.setHex(0xef4444);
    } else if (r.routeUnreachable) {
      vis.ledMat.color.setHex(0xf97316);
      vis.safetyRingMat.color.setHex(0xf97316);
      vis.safetyFillMat.color.setHex(0xf97316);
      vis.obbOutlineMat.color.setHex(0xf97316);
    } else if (r.stage === 'charging') {
      vis.ledMat.color.setHex(0xa855f7);
      vis.safetyRingMat.color.setHex(0xa855f7);
      vis.safetyFillMat.color.setHex(0xa855f7);
      vis.obbOutlineMat.color.setHex(0xa855f7);
    } else if (r.deadlockRecovering) {
      vis.ledMat.color.setHex(0xc084fc);
      vis.safetyRingMat.color.setHex(0xc084fc);
      vis.safetyFillMat.color.setHex(0xc084fc);
      vis.obbOutlineMat.color.setHex(0xc084fc);
    } else if (r.stateLabel === 'Collision Hold' || r.stateLabel === 'Safety Hold') {
      vis.ledMat.color.setHex(0xef4444);
      vis.safetyRingMat.color.setHex(0xef4444);
      vis.safetyFillMat.color.setHex(0xef4444);
      vis.obbOutlineMat.color.setHex(0xef4444);
    } else if (r.stateLabel === 'Yielding') {
      vis.ledMat.color.setHex(0xf59e0b);
      vis.safetyRingMat.color.setHex(0xf59e0b);
      vis.safetyFillMat.color.setHex(0xf59e0b);
      vis.obbOutlineMat.color.setHex(0xf59e0b);
    } else if (r.rerouteFlashTimer > 0) {
      vis.ledMat.color.setHex(0xfbbf24);
      vis.safetyRingMat.color.setHex(0xfbbf24);
      vis.safetyFillMat.color.setHex(0xfbbf24);
      vis.obbOutlineMat.color.setHex(0xfbbf24);
    } else {
      vis.ledMat.color.setHex(r.carrying ? 0x22c55e : 0x38bdf8);
      vis.safetyRingMat.color.setHex(0x38bdf8);
      vis.obbOutlineMat.color.setHex(0xe0f2fe);
      vis.safetyFillMat.color.setHex(0x38bdf8);
    }

    const isFlashing = r.rerouteFlashTimer > 0;
    const showLine = r.id === uiState.selectedRobotId || uiState.showGraph || isFlashing;
    vis.routeLine.visible = showLine && r.path.length > 0;
    if (vis.routeLine.visible) {
      const pts = [new THREE.Vector3(r.x, 0.14, r.z)];
      for (const nodeId of r.path) {
        const p = NODES[nodeId];
        pts.push(new THREE.Vector3(p.x, 0.14, p.z));
      }
      vis.routeLine.geometry.dispose();
      vis.routeLine.geometry = new THREE.BufferGeometry().setFromPoints(pts);

      const isSelected = r.id === uiState.selectedRobotId;
      if (r.deadlockRecovering) {
        vis.routeLineMat.color.setHex(0xc084fc);
        vis.routeLineMat.opacity = 0.95;
      } else if (isFlashing) {
        vis.routeLineMat.color.setHex(0xfbbf24);
        vis.routeLineMat.opacity = 0.95;
      } else {
        vis.routeLineMat.color.setHex(isSelected ? 0x38bdf8 : 0x4ade80);
        vis.routeLineMat.opacity = isSelected ? 0.95 : 0.25;
      }
    }
  }
}

function updateGraphColors() {
  graphGroup.visible = uiState.showGraph;
  boundaryGroup.visible = uiState.showBoundaries;

  const pulse = 0.55 + 0.4 * Math.sin(engine.simTime * 6.5);
  for (const vis of barricadeMeshes.values()) {
    vis.ringMat.opacity = pulse;
  }

  if (!uiState.showGraph) return;

  const occ = engine.getLiveEdgeOccupancy();
  const blocked = engine.getBlockedEdgeSet();
  const nodeHeat = {};

  for (const ev of edgeVisuals) {
    if (blocked.has(ev.key)) {
      ev.mat.color.setHex(0xef4444);
      ev.mat.opacity = 0.98;
      nodeHeat[ev.a] = 2;
      nodeHeat[ev.b] = 2;
      continue;
    }

    const load = occ[ev.key] || 0;
    ev.congestion = ev.congestion * 0.88 + load * 0.12;

    if (ev.congestion > 1.35) {
      ev.mat.color.setHex(0xef4444);
      ev.mat.opacity = 0.95;
      nodeHeat[ev.a] = 2;
      nodeHeat[ev.b] = 2;
    } else if (ev.congestion > 0.55) {
      ev.mat.color.setHex(0xf59e0b);
      ev.mat.opacity = 0.85;
      nodeHeat[ev.a] = Math.max(nodeHeat[ev.a] || 0, 1);
      nodeHeat[ev.b] = Math.max(nodeHeat[ev.b] || 0, 1);
    } else {
      ev.mat.color.setHex(0x22c55e);
      ev.mat.opacity = 0.65;
    }
  }

  Object.entries(nodeVisuals).forEach(([id, vis]) => {
    const h = nodeHeat[id] || 0;
    if (h === 2) {
      vis.ringMat.color.setHex(0xef4444);
      vis.dotMat.color.setHex(0xfecaca);
    } else if (h === 1) {
      vis.ringMat.color.setHex(0xf59e0b);
      vis.dotMat.color.setHex(0xfef3c7);
    } else {
      vis.ringMat.color.setHex(0x22c55e);
      vis.dotMat.color.setHex(0xe2fce8);
    }
  });
}

// ============================================================================
// 6. RESPONSIVE CAMERA FITTING, ZONE LABELS, RAYCASTING & TELEMETRY HUD
// ============================================================================
const ZONE_LABELS = [
  { text: 'Inbound Dock', pos: new THREE.Vector3(-20.2, 4.1, -3.0), cls: 'inbound' },
  { text: 'Outbound Dock', pos: new THREE.Vector3(20.2, 4.1, -3.0), cls: 'outbound' },
  { text: 'Storage Racks A–D', pos: new THREE.Vector3(0.0, 4.9, -8.1), cls: 'racks' },
  { text: 'Packing Station', pos: new THREE.Vector3(1.0, 3.0, 13.0), cls: 'packing' },
  { text: 'Charging Bay', pos: new THREE.Vector3(-17.0, 2.3, 14.4), cls: 'charging' },
];

const labelEls = ZONE_LABELS.map((item) => {
  const el = document.createElement('div');
  el.className = `zone-label ${item.cls}`;
  el.textContent = item.text;
  labelsLayerEl.appendChild(el);
  return { ...item, el };
});

const tempVec = new THREE.Vector3();
function updateZoneLabels() {
  labelsLayerEl.style.display = uiState.showLabels ? 'block' : 'none';
  if (!uiState.showLabels) return;

  const { w, h } = getViewportSize();
  if (w < 20 || h < 20) return;

  for (const item of labelEls) {
    tempVec.copy(item.pos).project(camera);
    if (
      !Number.isFinite(tempVec.x) ||
      !Number.isFinite(tempVec.y) ||
      !Number.isFinite(tempVec.z) ||
      tempVec.z > 1 ||
      tempVec.z < -1
    ) {
      item.el.style.opacity = '0';
      continue;
    }
    const sx = (tempVec.x * 0.5 + 0.5) * w;
    const sy = (-tempVec.y * 0.5 + 0.5) * h;
    const marginX = w <= 960 ? 54 : 72;
    const clampedX = Math.max(marginX, Math.min(w - marginX, sx));
    if (!Number.isFinite(clampedX) || !Number.isFinite(sy)) {
      item.el.style.opacity = '0';
      continue;
    }
    item.el.style.left = `${clampedX}px`;
    item.el.style.top = `${sy}px`;
    item.el.style.opacity = '1';
  }
}

const WAREHOUSE_FIT_CORNERS = [];
[-WAREHOUSE.width / 2 - 1.2, WAREHOUSE.width / 2 + 1.2].forEach((cx) => {
  [0, 5.2].forEach((cy) => {
    [-WAREHOUSE.depth / 2 - 1.2, WAREHOUSE.depth / 2 + 1.2].forEach((cz) => {
      WAREHOUSE_FIT_CORNERS.push(new THREE.Vector3(cx, cy, cz));
    });
  });
});

function computeFittedCamera(viewDir, target, padX = 1.08, padY = 1.14) {
  const { w, h } = getViewportSize();
  const aspect = w / h;
  const vFovRad = THREE.MathUtils.degToRad(camera.fov);
  const tanHalfV = Math.tan(vFovRad / 2);
  const tanHalfH = tanHalfV * aspect;

  const forward = viewDir.clone().normalize();
  const worldUp = Math.abs(forward.y) > 0.98 ? new THREE.Vector3(0, 0, -1) : new THREE.Vector3(0, 1, 0);
  const right = new THREE.Vector3().crossVectors(worldUp, forward).normalize();
  const up = new THREE.Vector3().crossVectors(forward, right).normalize();

  let requiredDist = 20;
  const rel = new THREE.Vector3();
  for (const corner of WAREHOUSE_FIT_CORNERS) {
    rel.subVectors(corner, target);
    const xProj = Math.abs(rel.dot(right));
    const yProj = Math.abs(rel.dot(up));
    const zOffset = rel.dot(forward);
    requiredDist = Math.max(
      requiredDist,
      (xProj * padX) / tanHalfH + zOffset,
      (yProj * padY) / tanHalfV + zOffset
    );
  }
  return { pos: target.clone().addScaledVector(forward, requiredDist), target: target.clone() };
}

function getCameraPreset(mode) {
  const { w, h } = getViewportSize();
  const isMobile = window.innerWidth <= 960;
  const isPortrait = w / h < 0.85;

  if (mode === 'overview') {
    return computeFittedCamera(
      isPortrait ? new THREE.Vector3(0, 44, 34) : new THREE.Vector3(0, 35, 42),
      new THREE.Vector3(0, 0.5, 0.4),
      isMobile ? 1.07 : 1.32,
      isPortrait ? 1.24 : 1.18
    );
  }
  if (mode === 'top') {
    return computeFittedCamera(
      new THREE.Vector3(0, 1, 0.001),
      new THREE.Vector3(0, 0, 0),
      isMobile ? 1.06 : 1.3,
      isPortrait ? 1.22 : 1.16
    );
  }
  if (mode === 'isometric') {
    return computeFittedCamera(
      new THREE.Vector3(-29, 25, 27),
      new THREE.Vector3(0, 0.5, 0),
      isMobile ? 1.06 : 1.22,
      1.15
    );
  }
  if (mode === 'dock') {
    return { pos: new THREE.Vector3(-23, 12, 14), target: new THREE.Vector3(-9, 1.4, -3) };
  }
  return null;
}

let cameraTransition = null;
function setCameraPreset(mode, immediate = false) {
  uiState.cameraMode = mode;
  document.querySelectorAll('.cam-btn').forEach((b) => {
    b.classList.toggle('active', b.dataset.cam === mode);
  });

  if (mode === 'follow') {
    cameraTransition = null;
    return;
  }

  const preset = getCameraPreset(mode);
  if (!preset) return;

  if (immediate) {
    cameraTransition = null;
    camera.position.copy(preset.pos);
    controls.target.copy(preset.target);
    controls.update();
    return;
  }

  cameraTransition = {
    fromPos: camera.position.clone(),
    toPos: preset.pos.clone(),
    fromTarget: controls.target.clone(),
    toTarget: preset.target.clone(),
    t: 0,
  };
}

controls.addEventListener('start', () => {
  cameraTransition = null;
  if (uiState.cameraMode === 'follow') {
    uiState.cameraMode = 'free';
    document.querySelectorAll('.cam-btn').forEach((b) => b.classList.remove('active'));
  }
});

// Raycast click to select robot
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
let pointerDownPos = { x: 0, y: 0 };

renderer.domElement.addEventListener('pointerdown', (e) => {
  pointerDownPos = { x: e.clientX, y: e.clientY };
});

renderer.domElement.addEventListener('pointerup', (e) => {
  if (Math.hypot(e.clientX - pointerDownPos.x, e.clientY - pointerDownPos.y) > 6) return;
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
  pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointer, camera);
  const hits = raycaster.intersectObjects(robotsGroup.children, true);
  if (hits.length > 0) {
    let obj = hits[0].object;
    while (obj && !obj.userData.robotId) obj = obj.parent;
    if (obj && obj.userData.robotId) selectRobot(obj.userData.robotId);
  }
});

function formatClock(sec) {
  const mins = Math.floor(sec / 60);
  const s = Math.floor(sec % 60);
  return `${String(mins).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
}

const chipsEl = document.getElementById('robot-chips');
function buildRobotChips() {
  chipsEl.innerHTML = '';
  engine.robots.forEach((r, idx) => {
    const btn = document.createElement('button');
    let cls = 'robot-chip';
    if (r.id === uiState.selectedRobotId) cls += ' active';
    if (r.faulted) cls += ' faulted';
    if (idx >= engine.fleetSize) cls += ' hidden';
    btn.className = cls;
    btn.textContent = r.id;
    btn.addEventListener('click', () => selectRobot(r.id));
    chipsEl.appendChild(btn);
  });
}

function selectRobot(id) {
  uiState.selectedRobotId = id;
  buildRobotChips();
  updateTelemetryHUD();
}

function renderEventFeed() {
  const feedEl = document.getElementById('event-feed');
  if (!feedEl) return;
  const maxItems = window.innerWidth <= 960 ? 3 : 2;
  const events = engine.eventLog.slice(0, maxItems);
  if (events.length === 0) {
    feedEl.innerHTML = '<div class="event-entry"><span class="event-time">00:00</span>Fleet nominal · Fixed-dt engine active</div>';
    return;
  }
  feedEl.innerHTML = events
    .map(
      (ev) =>
        `<div class="event-entry ${ev.kind}"><span class="event-time">${ev.time}</span>${ev.text}</div>`
    )
    .join('');
}

function updateFaultBadge() {
  const faultedRobots = engine.robots.filter((r) => r.active && r.faulted).length;
  const totalFaults = engine.activeBlockages.size + faultedRobots;
  const label = document.getElementById('fault-count-label');
  if (label) {
    label.textContent = `${totalFaults} Active`;
    label.style.color = totalFaults > 0 ? '#f87171' : '';
  }

  const statusEl = document.getElementById('sim-status');
  if (!uiState.running) {
    statusEl.textContent = 'Paused';
    statusEl.className = 'status-dot paused';
  } else if (totalFaults > 0) {
    statusEl.textContent = `${totalFaults} Fault${totalFaults > 1 ? 's' : ''}`;
    statusEl.className = 'status-dot alert';
  } else {
    statusEl.textContent = 'Live';
    statusEl.className = 'status-dot';
  }
}

let lastEventCount = -1;
function updateTelemetryHUD() {
  const activeRobots = engine.robots.filter((r) => r.active);
  const operationalRobots = activeRobots.filter((r) => !r.faulted);

  document.getElementById('sim-clock').textContent = formatClock(engine.simTime);
  const activeEl = document.getElementById('metric-active');
  activeEl.textContent = `${operationalRobots.length} / ${activeRobots.length}`;
  activeEl.className =
    operationalRobots.length < activeRobots.length ? 'metric-val red' : 'metric-val cyan';

  const m = engine.metrics;
  document.getElementById('metric-tasks').textContent = String(m.tasksCompleted);
  document.getElementById('metric-reroutes').textContent = String(m.rerouteEvents);
  document.getElementById('metric-deadlocks').textContent = String(m.deadlocksResolved);
  document.getElementById('metric-conflicts').textContent = `${m.yieldEvents} / ${m.overlapEvents}`;

  const recEl = document.getElementById('metric-recovery');
  const allRecSamples = [
    ...m.hardwareRepairSamples,
    ...m.deadlockRecoverySamples,
    ...m.rerouteRecoverySamples,
  ];
  if (allRecSamples.length > 0) {
    const avg = allRecSamples.reduce((a, b) => a + b, 0) / allRecSamples.length;
    recEl.textContent = `${avg.toFixed(1)}s`;
  } else {
    recEl.textContent = '—';
  }

  if (engine.eventLog.length !== lastEventCount) {
    lastEventCount = engine.eventLog.length;
    renderEventFeed();
    buildRobotChips();
    updateFaultBadge();
  }

  const sel = engine.robots.find((r) => r.id === uiState.selectedRobotId) || activeRobots[0];
  if (sel) {
    document.getElementById('insp-id').textContent = sel.id;
    document.getElementById('insp-mission').textContent = sel.missionLabel;
    const stateSpan = document.getElementById('insp-state');
    stateSpan.textContent = sel.stateLabel;
    stateSpan.style.color = sel.faulted
      ? '#f87171'
      : sel.routeUnreachable
      ? '#fb923c'
      : sel.deadlockRecovering
      ? '#c084fc'
      : '';
    document.getElementById('insp-payload').textContent = sel.carrying ? 'Loaded Pallet' : 'Empty';
    document.getElementById('insp-speed').textContent = `${sel.speed.toFixed(2)} m/s`;
    document.getElementById('insp-battery').textContent = `${Math.round(sel.battery)}%`;
    document.getElementById('insp-recovery').textContent =
      sel.lastRecoverySec !== null ? `${sel.lastRecoverySec.toFixed(1)}s` : '—';
    document.getElementById('insp-pos').textContent = `(${sel.x.toFixed(1)}, ${sel.z.toFixed(1)})`;

    const inspBtn = document.getElementById('btn-insp-fault');
    const ctrlEl = document.getElementById('insp-control');
    const backendEl = document.getElementById('insp-backend');
    if (ctrlEl) {
      ctrlEl.textContent = sel.controlMode === 'gazebo'
        ? (sel.externalControl.estopActive ? 'Gazebo · E-STOP' : 'Gazebo + Nav2')
        : sel.controlMode === 'external'
        ? (sel.externalControl.estopActive ? 'External · E-STOP' : 'External (ROS 2)')
        : 'Internal';
      ctrlEl.style.color = sel.controlMode === 'gazebo'
        ? (sel.externalControl.estopActive ? '#f87171' : '#4ade80')
        : sel.controlMode === 'external'
        ? (sel.externalControl.estopActive ? '#f87171' : '#38bdf8')
        : '';
    }
    if (backendEl) {
      backendEl.textContent = sel.controlMode === 'gazebo'
        ? 'Gazebo Harmonic (DART)'
        : sel.controlMode === 'external'
        ? 'ROS 2 Bridge'
        : 'Internal JS Engine';
      backendEl.style.color = sel.controlMode === 'gazebo' ? '#4ade80' : '';
    }
    if (sel.faulted) {
      inspBtn.textContent = `Repair ${sel.id} Now`;
      inspBtn.className = 'hud-btn recover';
    } else {
      inspBtn.textContent = `Trigger ${sel.id} Breakdown`;
      inspBtn.className = 'hud-btn danger';
    }
  }
}

// ============================================================================
// 7. LIVE 3D UI EVENT BINDINGS
// ============================================================================
const btnToggleRun = document.getElementById('btn-toggle-run');
btnToggleRun.addEventListener('click', () => {
  uiState.running = !uiState.running;
  btnToggleRun.textContent = uiState.running ? 'Pause' : 'Resume';
  updateFaultBadge();
});

document.getElementById('btn-reset').addEventListener('click', () => {
  engine.reset({
    fleetSize: engine.fleetSize,
    policyKey: engine.policyKey,
    scenarioKey: 'normal',
    seed: 42,
    durationSec: 3600,
    useScenarioSchedule: false,
  });
  uiState.autoFaultTimer = 12.0;
  lastEventCount = -1;
  syncBarricadeMeshes();
  buildRobotChips();
  updateFaultBadge();
  updateTelemetryHUD();
});

document.getElementById('btn-block-aisle').addEventListener('click', () => {
  engine.injectAisleBlockage(null);
  syncBarricadeMeshes();
  updateFaultBadge();
  updateTelemetryHUD();
});

document.getElementById('btn-fault-robot').addEventListener('click', () => {
  engine.triggerRobotBreakdown(null);
  buildRobotChips();
  updateFaultBadge();
  updateTelemetryHUD();
});

document.getElementById('btn-clear-faults').addEventListener('click', () => {
  engine.clearAllFaults();
  syncBarricadeMeshes();
  buildRobotChips();
  updateFaultBadge();
  updateTelemetryHUD();
});

document.getElementById('toggle-auto-fault').addEventListener('change', (e) => {
  uiState.autoFaultMode = e.target.checked;
  uiState.autoFaultTimer = 4.0;
  engine._log(
    uiState.autoFaultMode ? 'Auto-Fault stress mode enabled' : 'Auto-Fault stress mode disabled',
    uiState.autoFaultMode ? 'reroute' : 'info'
  );
  renderEventFeed();
});

document.getElementById('btn-insp-fault').addEventListener('click', () => {
  const sel = engine.robots.find((r) => r.id === uiState.selectedRobotId && r.active);
  if (!sel) return;
  if (sel.faulted) engine.repairRobot(sel, true);
  else engine.triggerRobotBreakdown(sel);
  buildRobotChips();
  updateFaultBadge();
  updateTelemetryHUD();
});

document.querySelectorAll('[data-fleet]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const size = Number(btn.dataset.fleet);
    engine.setFleetSize(size);
    document.getElementById('fleet-label').textContent = size === 1 ? '1 AMR' : `${size} AMRs`;
    document.querySelectorAll('[data-fleet]').forEach((b) => b.classList.toggle('active', b === btn));
    if (size === 1) uiState.selectedRobotId = 'AMR-01';
    buildRobotChips();
    updateFaultBadge();
    updateTelemetryHUD();
  });
});

document.querySelectorAll('[data-policy]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const key = btn.dataset.policy;
    engine.setPolicy(key);
    document.getElementById('policy-label').textContent = POLICIES[key].label;
    document.querySelectorAll('[data-policy]').forEach((b) => b.classList.toggle('active', b === btn));
  });
});

document.querySelectorAll('[data-speed]').forEach((btn) => {
  btn.addEventListener('click', () => {
    uiState.speedMultiplier = Number(btn.dataset.speed);
    document.getElementById('speed-label').textContent = `${uiState.speedMultiplier.toFixed(1)}x`;
    document.querySelectorAll('[data-speed]').forEach((b) => b.classList.toggle('active', b === btn));
  });
});

document.getElementById('toggle-graph').addEventListener('change', (e) => {
  uiState.showGraph = e.target.checked;
});
document.getElementById('toggle-boundaries').addEventListener('change', (e) => {
  uiState.showBoundaries = e.target.checked;
});
document.getElementById('toggle-labels').addEventListener('change', (e) => {
  uiState.showLabels = e.target.checked;
});
document.getElementById('toggle-lidar').addEventListener('change', (e) => {
  uiState.showLidar = e.target.checked;
});
uiState.showZones = true;
uiState.showHeatmap = false;
const toggleZonesEl = document.getElementById('toggle-zones');
if (toggleZonesEl) {
  toggleZonesEl.addEventListener('change', (e) => { uiState.showZones = e.target.checked; });
}
const toggleHeatmapEl = document.getElementById('toggle-heatmap');
if (toggleHeatmapEl) {
  toggleHeatmapEl.addEventListener('change', (e) => { uiState.showHeatmap = e.target.checked; });
}

// ============================================================================
// 7a. v0.6 MULTI-ROBOT TRAFFIC ZONES, CONGESTION HEATMAP & NAV2 ROUTES OVERLAY
// ============================================================================
const fleetZonesGroup = new THREE.Group();
scene.add(fleetZonesGroup);
const fleetZoneMeshes = new Map();

const fleetHeatmapGroup = new THREE.Group();
fleetHeatmapGroup.visible = false;
scene.add(fleetHeatmapGroup);
const heatmapCells = [];
{
  const cols = 12;
  const rows = 8;
  const cw = 48.0 / cols;
  const ch = 34.0 / rows;
  const cellGeom = new THREE.PlaneGeometry(cw - 0.12, ch - 0.12);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const mat = new THREE.MeshBasicMaterial({
        color: 0xf59e0b,
        transparent: true,
        opacity: 0.0,
        depthWrite: false,
      });
      const mesh = new THREE.Mesh(cellGeom, mat);
      mesh.rotation.x = -Math.PI / 2;
      // ROS (x, y) -> Three.js (x, -y)
      const rosX = -24.0 + (c + 0.5) * cw;
      const rosY = -17.0 + (r + 0.5) * ch;
      mesh.position.set(rosX, 0.04, -rosY);
      fleetHeatmapGroup.add(mesh);
      heatmapCells.push({ r, c, mesh, mat });
    }
  }
}

const fleetRoutesGroup = new THREE.Group();
scene.add(fleetRoutesGroup);
const fleetRouteLines = new Map();

function updateFleetGazeboOverlays() {
  const fState = rosBridge && rosBridge.gazeboFleetActive ? rosBridge.latestFleetState : null;
  const fMetrics = rosBridge && rosBridge.gazeboFleetActive ? rosBridge.latestFleetMetrics : null;

  // 1. Traffic Reservation Zones overlay
  fleetZonesGroup.visible = Boolean(uiState.showZones && fState && fState.traffic && Array.isArray(fState.traffic.zones));
  if (fleetZonesGroup.visible) {
    for (const z of fState.traffic.zones) {
      let entry = fleetZoneMeshes.get(z.zone_id);
      const [xmin, xmax, ymin, ymax] = z.bounds;
      if (!entry) {
        const geom = new THREE.PlaneGeometry(Math.max(0.5, xmax - xmin), Math.max(0.5, ymax - ymin));
        const mat = new THREE.MeshBasicMaterial({
          color: 0x38bdf8,
          transparent: true,
          opacity: 0.14,
          depthWrite: false,
        });
        const mesh = new THREE.Mesh(geom, mat);
        mesh.rotation.x = -Math.PI / 2;
        mesh.position.set((xmin + xmax) * 0.5, 0.035, -((ymin + ymax) * 0.5));
        fleetZonesGroup.add(mesh);
        entry = { mesh, mat };
        fleetZoneMeshes.set(z.zone_id, entry);
      }
      if (z.blocked) {
        entry.mat.color.setHex(0xef4444);
        entry.mat.opacity = 0.36;
      } else if (z.waiters && z.waiters.length > 0) {
        entry.mat.color.setHex(0xf59e0b);
        entry.mat.opacity = 0.32;
      } else if (z.holders && z.holders.length > 0) {
        entry.mat.color.setHex(0x22c55e);
        entry.mat.opacity = 0.24;
      } else {
        entry.mat.color.setHex(0x38bdf8);
        entry.mat.opacity = 0.07;
      }
    }
  }

  // 2. 12x8 Congestion Heatmap overlay
  const hm = fMetrics && fMetrics.metrics && Array.isArray(fMetrics.metrics.congestion_heatmap_12x8)
    ? fMetrics.metrics.congestion_heatmap_12x8
    : null;
  fleetHeatmapGroup.visible = Boolean(uiState.showHeatmap && hm);
  if (fleetHeatmapGroup.visible) {
    let maxVal = 0.1;
    for (const row of hm) for (const v of row) if (v > maxVal) maxVal = v;
    for (const cell of heatmapCells) {
      const val = (hm[cell.r] && hm[cell.r][cell.c]) ? hm[cell.r][cell.c] : 0;
      const norm = Math.min(1, val / maxVal);
      cell.mat.opacity = norm > 0.02 ? (0.12 + norm * 0.52) : 0.0;
      cell.mat.color.setHSL(0.14 * (1 - norm), 0.95, 0.52);
    }
  }

  // 3. Per-robot planned Nav2 routes in Gazebo Fleet mode
  fleetRoutesGroup.visible = Boolean(fState && Array.isArray(fState.robots));
  if (fleetRoutesGroup.visible) {
    const palette = [0x38bdf8, 0x34d399, 0xf59e0b, 0xa855f7, 0xf472b6];
    fState.robots.forEach((fr, idx) => {
      let line = fleetRouteLines.get(fr.robot_id);
      if (!line) {
        const geom = new THREE.BufferGeometry();
        const mat = new THREE.LineBasicMaterial({ color: palette[idx % palette.length], transparent: true, opacity: 0.78 });
        line = new THREE.Line(geom, mat);
        fleetRoutesGroup.add(line);
        fleetRouteLines.set(fr.robot_id, line);
      }
      const pts = Array.isArray(fr.planned_path) ? fr.planned_path : [];
      if (pts.length >= 2) {
        const arr = [];
        for (const [rx, ry] of pts) arr.push(rx, 0.18, -ry);
        line.geometry.setAttribute('position', new THREE.Float32BufferAttribute(arr, 3));
        line.visible = true;
      } else {
        line.visible = false;
      }
    });
  }
}

// ============================================================================
// 7b. OPTIONAL ROS 2 BRIDGE CLIENT & REAL 2D LIDAR VISUALIZATION (AMR-01)
// ============================================================================
const lidarGroup = new THREE.Group();
lidarGroup.visible = false;
scene.add(lidarGroup);
const lidarRayMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.42 });
const lidarRayGeom = new THREE.BufferGeometry();
const lidarLines = new THREE.LineSegments(lidarRayGeom, lidarRayMat);
lidarGroup.add(lidarLines);
const lidarHitMat = new THREE.PointsMaterial({ color: 0x22d3ee, size: 0.16 });
const lidarHitGeom = new THREE.BufferGeometry();
const lidarHits = new THREE.Points(lidarHitGeom, lidarHitMat);
lidarGroup.add(lidarHits);

function updateLidarVisuals() {
  lidarGroup.visible = uiState.showLidar;
  if (!uiState.showLidar) return;
  const targetId = (rosBridge && rosBridge.gazeboFleetActive && uiState.selectedRobotId) ? uiState.selectedRobotId : 'AMR-01';
  const amr01 = engine.getRobotById(targetId) || engine.getRobotById('AMR-01');
  // When Gazebo Harmonic is authoritative, render ONLY fresh Gazebo GPU LiDAR (never fall back to fake JS rays when stale/paused)
  if (amr01 && amr01.controlMode === 'gazebo') {
    if (!amr01.gazeboState.lastScanRos || !Array.isArray(amr01.gazeboState.lastScanRos.ranges)) {
      lidarGroup.visible = false;
      return;
    }
    const gScan = amr01.gazeboState.lastScanRos;
    const ox = amr01.x + Math.sin(amr01.yaw) * 0.38;
    const oy = 0.46;
    const oz = amr01.z + Math.cos(amr01.yaw) * 0.38;
    const thetaRos = amr01.yaw - Math.PI * 0.5;
    const linePositions = [];
    const hitPositions = [];
    for (let i = 0; i < gScan.ranges.length; i++) {
      const r = gScan.ranges[i];
      const ang = thetaRos + gScan.angle_min + i * gScan.angle_increment;
      const dx = Math.cos(ang);
      const dz = -Math.sin(ang);
      const dist = r !== null && Number.isFinite(r) ? r : gScan.range_max;
      const hx = ox + dx * dist;
      const hz = oz + dz * dist;
      linePositions.push(ox, oy, oz, hx, oy, hz);
      if (r !== null && Number.isFinite(r)) hitPositions.push(hx, oy, hz);
    }
    lidarRayGeom.setAttribute('position', new THREE.Float32BufferAttribute(linePositions, 3));
    lidarHitGeom.setAttribute('position', new THREE.Float32BufferAttribute(hitPositions, 3));
    return;
  }
  const scan = engine.computeRobotLaserScan('AMR-01', { numRays: 90, includeHitPoints: true });
  if (!scan || !scan.hit_points_three) {
    lidarGroup.visible = false;
    return;
  }
  const ox = scan.origin_three.x;
  const oy = scan.origin_three.y;
  const oz = scan.origin_three.z;
  const linePositions = [];
  const hitPositions = [];
  for (const [hx, hz, isHit] of scan.hit_points_three) {
    linePositions.push(ox, oy, oz, hx, oy, hz);
    if (isHit) hitPositions.push(hx, oy, hz);
  }
  lidarRayGeom.setAttribute('position', new THREE.Float32BufferAttribute(linePositions, 3));
  lidarHitGeom.setAttribute('position', new THREE.Float32BufferAttribute(hitPositions, 3));
}

const rosBridgeUrlEl = document.getElementById('ros-bridge-url');
const rosBridgeTokenEl = document.getElementById('ros-bridge-token');
const rosBridgeBadgeEl = document.getElementById('ros-bridge-badge');
const rosModeLabelEl = document.getElementById('ros-mode-label');
const rosHintEl = document.getElementById('ros-bridge-hint');
const btnRosConnect = document.getElementById('btn-ros-connect');
const btnRosEstop = document.getElementById('btn-ros-estop');
const rosDiagHealthEl = document.getElementById('ros-diag-health');
const rosDiagFreqEl = document.getElementById('ros-diag-freq');
const rosDiagLatencyEl = document.getElementById('ros-diag-latency');
const rosDiagFreshnessEl = document.getElementById('ros-diag-freshness');
const rosDiagCountsEl = document.getElementById('ros-diag-counts');
const rosDiagEstopEl = document.getElementById('ros-diag-estop');
const rosDiagControllerEl = document.getElementById('ros-diag-controller');
const rosDiagBackendEl = document.getElementById('ros-diag-backend');
const rosDiagSourceEl = document.getElementById('ros-diag-source');
const rosDiagAuthorityEl = document.getElementById('ros-diag-authority');
const rosDiagBrowserRoleEl = document.getElementById('ros-diag-browser-role');
const rosDiagContactsEl = document.getElementById('ros-diag-contacts');
const rosDiagStreamsEl = document.getElementById('ros-diag-streams');
const btnRecToggle = document.getElementById('btn-rec-toggle');
const btnRecReplay = document.getElementById('btn-rec-replay');
const btnRecJson = document.getElementById('btn-rec-json');
const btnRecCsv = document.getElementById('btn-rec-csv');
const rosRecBadgeEl = document.getElementById('ros-rec-badge');
const rosRecStatusEl = document.getElementById('ros-rec-status');

const PUBLIC_MODE_ROS_DISABLED = Boolean(
  window.__SIMULACRA_PUBLIC_MODE__ || document.body.dataset.ros2Disabled === 'true'
);
if (PUBLIC_MODE_ROS_DISABLED) {
  const panel = document.getElementById('ros-bridge-panel');
  if (panel) panel.style.display = 'none';
}

function renderRosBridgeUI(snap) {
  if (!rosBridgeBadgeEl || PUBLIC_MODE_ROS_DISABLED) return;
  if (snap.estopActive) {
    rosBridgeBadgeEl.textContent = 'E-STOP';
    rosBridgeBadgeEl.style.color = '#f87171';
  } else if (snap.status === 'connected') {
    if (snap.controlMode === 'gazebo') {
      const gState = String(snap.gazeboTelemetryState || 'unavailable').toLowerCase();
      if (gState === 'live') {
        rosBridgeBadgeEl.textContent = 'Gazebo Live';
        rosBridgeBadgeEl.style.color = '#4ade80';
      } else if (gState === 'paused') {
        rosBridgeBadgeEl.textContent = 'Gazebo PAUSED';
        rosBridgeBadgeEl.style.color = '#fbbf24';
      } else if (gState === 'stale') {
        rosBridgeBadgeEl.textContent = 'Gazebo STALE';
        rosBridgeBadgeEl.style.color = '#fb923c';
      } else {
        rosBridgeBadgeEl.textContent = 'Gazebo UNAVAIL';
        rosBridgeBadgeEl.style.color = '#f87171';
      }
    } else {
      rosBridgeBadgeEl.textContent = snap.controlMode === 'external' ? 'ROS 2 Active' : 'Connected';
      rosBridgeBadgeEl.style.color = '#4ade80';
    }
  } else if (snap.status === 'connecting' || snap.status === 'authenticating') {
    rosBridgeBadgeEl.textContent = 'Connecting...';
    rosBridgeBadgeEl.style.color = '#fbbf24';
  } else {
    rosBridgeBadgeEl.textContent = 'Offline';
    rosBridgeBadgeEl.style.color = 'var(--muted)';
  }

  if (btnRosConnect) {
    btnRosConnect.textContent =
      snap.status === 'connected' || snap.status === 'connecting' || snap.status === 'authenticating'
        ? 'Disconnect'
        : 'Connect ROS 2';
  }
  if (btnRosEstop) {
    btnRosEstop.textContent = snap.estopActive ? 'Reset E-STOP' : 'E-STOP';
    btnRosEstop.className = snap.estopActive ? 'hud-btn recover' : 'hud-btn danger';
  }
  if (rosModeLabelEl) {
    rosModeLabelEl.textContent = snap.controlMode === 'gazebo'
      ? 'Gazebo Physics'
      : snap.controlMode === 'external'
      ? 'External (ROS 2)'
      : 'Internal';
  }
  document.querySelectorAll('[data-control-mode]').forEach((b) => {
    b.classList.toggle('active', b.dataset.controlMode === snap.controlMode);
  });

  if (rosDiagHealthEl) {
    if (snap.estopActive) {
      rosDiagHealthEl.textContent = 'E-STOP Halted';
      rosDiagHealthEl.style.color = '#f87171';
    } else if (snap.controlMode === 'gazebo' && snap.status !== 'connected') {
      rosDiagHealthEl.textContent = 'DISCONNECTED';
      rosDiagHealthEl.style.color = '#f87171';
    } else if (snap.controlMode === 'gazebo') {
      const gState = String(snap.gazeboTelemetryState || 'unavailable').toLowerCase();
      const labels = { live: 'LIVE', paused: 'PAUSED', stale: 'STALE', unavailable: 'UNAVAILABLE', disconnected: 'DISCONNECTED' };
      const colors = { live: '#4ade80', paused: '#fbbf24', stale: '#fb923c', unavailable: '#f87171', disconnected: '#f87171' };
      rosDiagHealthEl.textContent = labels[gState] || gState.toUpperCase();
      rosDiagHealthEl.style.color = colors[gState] || '#fbbf24';
    } else if (snap.status === 'connected') {
      rosDiagHealthEl.textContent = snap.staleTelemetry ? 'Stale Teleg.' : 'Healthy';
      rosDiagHealthEl.style.color = snap.staleTelemetry ? '#fbbf24' : '#4ade80';
    } else {
      rosDiagHealthEl.textContent = 'Standalone';
      rosDiagHealthEl.style.color = 'var(--muted)';
    }
  }
  if (rosDiagFreqEl) {
    rosDiagFreqEl.textContent = `${Number(snap.cmdFreqHz || 0).toFixed(1)} Hz`;
  }
  if (rosDiagLatencyEl) {
    rosDiagLatencyEl.textContent =
      snap.measuredLatencyMs !== null && snap.measuredLatencyMs !== undefined
        ? `${Number(snap.measuredLatencyMs).toFixed(1)} ms`
        : '—';
  }
  if (rosDiagFreshnessEl) {
    if (snap.status !== 'connected' || snap.telemetryAgeMs === null || snap.telemetryAgeMs === undefined) {
      rosDiagFreshnessEl.textContent = '—';
      rosDiagFreshnessEl.style.color = 'var(--muted)';
    } else {
      rosDiagFreshnessEl.textContent = snap.staleTelemetry
        ? `STALE (${Math.round(snap.telemetryAgeMs)} ms)`
        : `${Math.round(snap.telemetryAgeMs)} ms`;
      rosDiagFreshnessEl.style.color = snap.staleTelemetry ? '#fbbf24' : '#4ade80';
    }
  }
  if (rosDiagCountsEl) {
    rosDiagCountsEl.textContent = `${snap.commandsAccepted} / ${snap.commandsRejectedTotal}`;
  }
  if (rosDiagEstopEl) {
    rosDiagEstopEl.textContent = snap.estopActive ? 'LATCHED' : 'Clear';
    rosDiagEstopEl.style.color = snap.estopActive ? '#f87171' : '#4ade80';
  }
  if (rosDiagControllerEl) {
    rosDiagControllerEl.textContent = snap.activeController || 'Simulacra Internal A*';
  }
  if (rosDiagBackendEl) {
    rosDiagBackendEl.textContent = snap.activeBackend || 'Simulacra Internal JS';
    rosDiagBackendEl.style.color = snap.controlMode === 'gazebo' ? '#4ade80' : '#38bdf8';
  }
  if (rosDiagSourceEl) {
    rosDiagSourceEl.textContent = snap.telemetrySource || 'Simulacra Internal Engine';
  }
  if (rosDiagAuthorityEl) {
    rosDiagAuthorityEl.textContent = snap.controlAuthority || 'Simulacra Internal A*';
    rosDiagAuthorityEl.style.color = snap.estopActive ? '#f87171' : (snap.controlMode === 'gazebo' ? '#4ade80' : '#38bdf8');
  }
  if (rosDiagBrowserRoleEl) {
    rosDiagBrowserRoleEl.textContent = snap.browserRole || 'Standalone Simulator';
  }
  if (rosDiagContactsEl) {
    if (snap.controlMode !== 'gazebo') {
      rosDiagContactsEl.textContent = 'N/A (Internal Mode)';
      rosDiagContactsEl.style.color = '#94a3b8';
    } else if (!snap.gazeboContacts) {
      rosDiagContactsEl.textContent = 'UNAVAILABLE';
      rosDiagContactsEl.style.color = '#f87171';
    } else {
      const c = snap.gazeboContacts;
      const vTag = c.contact_stream_verified ? 'VERIFIED' : 'UNVERIFIED';
      rosDiagContactsEl.textContent =
        `Ch:${c.chassis_collisions} St:${c.static_obstacle_impacts} Dy:${c.dynamic_obstacle_impacts} Wh:${c.wheel_floor_contacts} · ${vTag}`;
      rosDiagContactsEl.style.color = c.chassis_collisions > 0 ? '#f87171' : (c.contact_stream_verified ? '#4ade80' : '#fbbf24');
    }
  }
  if (rosDiagStreamsEl) {
    const shortLabels = {
      ground_truth_odom: 'GT',
      wheel_odom: 'OD',
      lidar: 'LD',
      sim_clock: 'CK',
      amcl: 'AM',
      nav2_action: 'N2',
      contact_sensor: 'CT',
      cmd_gateway: 'GW',
    };
    const streams = snap.gazeboStreams;
    rosDiagStreamsEl.querySelectorAll('[data-stream-badge]').forEach((el) => {
      const key = el.getAttribute('data-stream-badge');
      const lbl = shortLabels[key] || key;
      if (snap.controlMode !== 'gazebo') {
        el.textContent = `${lbl}:—`;
        el.style.color = '#64748b';
        return;
      }
      if (snap.status !== 'connected') {
        el.textContent = `${lbl}:DC`;
        el.style.color = '#f87171';
        return;
      }
      const st = streams && streams[key] ? String(streams[key].state || 'unavailable') : 'unavailable';
      const codeMap = { fresh: 'OK', running: 'OK', available_idle: 'OK', paused: 'PS', stale: 'ST', unavailable: 'NA', disconnected: 'DC' };
      const colMap = { fresh: '#4ade80', running: '#4ade80', available_idle: '#38bdf8', paused: '#fbbf24', stale: '#fb923c', unavailable: '#f87171', disconnected: '#f87171' };
      el.textContent = `${lbl}:${codeMap[st] || st.slice(0, 2).toUpperCase()}`;
      el.style.color = colMap[st] || '#94a3b8';
    });
  }

  if (rosHintEl) {
    if (snap.estopActive) {
      rosHintEl.textContent = `Persistent E-STOP latched (${snap.estopReason || 'engaged'}). Explicit authorized Reset E-STOP required.`;
      rosHintEl.style.color = '#fca5a5';
    } else if (snap.lastError) {
      rosHintEl.textContent = snap.lastError;
      rosHintEl.style.color = '#fbbf24';
    } else if (snap.status === 'connected') {
      rosHintEl.textContent = snap.controlMode === 'gazebo'
        ? `Gazebo Harmonic authoritative (${snap.gazeboFramesReceived} frames) · JS integration disabled`
        : `Session ${(snap.sessionId || '').slice(0, 8)} · epoch ${snap.commandEpoch} · /amr_01/odom, /scan, /tf, /clock`;
      rosHintEl.style.color = '#86efac';
    } else {
      rosHintEl.textContent = 'Localhost only by default. Simulacra runs fully standalone without ROS 2.';
      rosHintEl.style.color = 'var(--muted)';
    }
  }

  // v0.6 Explicit Environment Mode Banner & Multi-Robot Gazebo Fleet HUD
  const envPill = document.getElementById('env-mode-pill');
  if (envPill) {
    if (PUBLIC_MODE_ROS_DISABLED) {
      envPill.textContent = 'Twin v0.6.1 · Browser Simulation (Public Standalone)';
    } else if (snap.gazeboFleetActive && snap.status === 'connected') {
      envPill.textContent = 'Twin v0.6.1 · Private Gazebo Harmonic Physics Fleet';
    } else if (snap.controlMode === 'gazebo' && snap.status === 'connected') {
      envPill.textContent = 'Twin v0.6.1 · Private Gazebo Harmonic Physics';
    } else {
      envPill.textContent = 'Twin v0.6.1 · Browser Simulation (Standalone)';
    }
  }
  const fleetPanel = document.getElementById('fleet-gazebo-panel');
  if (fleetPanel) {
    const showFleet = Boolean(snap.gazeboFleetActive && snap.status === 'connected');
    fleetPanel.style.display = showFleet ? 'block' : 'none';
    if (showFleet && snap.latestFleetState) {
      const fs = snap.latestFleetState;
      const fm = snap.latestFleetMetrics && snap.latestFleetMetrics.metrics ? snap.latestFleetMetrics.metrics : null;
      const polEl = document.getElementById('fleet-gz-policy-badge');
      if (polEl) polEl.textContent = String(fs.policy || 'balanced').toUpperCase();
      document.querySelectorAll('[data-gz-policy]').forEach((b) => {
        b.classList.toggle('active', b.dataset.gzPolicy === fs.policy);
      });
      const ordEl = document.getElementById('fgz-orders');
      if (ordEl && fs.order_conservation) {
        const oc = fs.order_conservation;
        ordEl.textContent = `${oc.completed}/${oc.released} · ${oc.conserved ? 'OK' : 'ERR'}`;
      }
      const drEl = document.getElementById('fgz-dist-rtf');
      if (drEl && fm) {
        drEl.textContent = `${Number(fm.total_fleet_distance_m || 0).toFixed(1)} m · ${fm.simulation_rtf != null ? fm.simulation_rtf.toFixed(2) + 'x' : '—'}`;
      }
      const safEl = document.getElementById('fgz-safety');
      if (safEl && fm) {
        const pc = fm.physical_collision_events === null ? 'N/A' : fm.physical_collision_events;
        const ms = fm.min_inter_robot_separation_m != null ? `${Number(fm.min_inter_robot_separation_m).toFixed(2)}m` : '—';
        safEl.textContent = `${pc} · ${ms}`;
        safEl.style.color = (fm.physical_collision_events > 0) ? '#f87171' : '#4ade80';
      }
      const congEl = document.getElementById('fgz-cong');
      if (congEl && fm) {
        congEl.textContent = `${Number(fm.congestion_waiting_time_s || 0).toFixed(1)}s · ${fm.deadlock_frequency || 0} DL`;
      }
      const rListEl = document.getElementById('fleet-gz-robots');
      if (rListEl && Array.isArray(fs.robots)) {
        rListEl.innerHTML = fs.robots.map((r) => {
          const col = r.estopped || r.faulted ? '#f87171' : (r.telemetry_stale ? '#fb923c' : (r.state === 'MOVING' ? '#4ade80' : '#38bdf8'));
          const batt = r.battery ? `${Math.round(r.battery.soc_pct)}%` : '—';
          const age = r.telemetry_stale ? 'STALE' : `${Number(r.telemetry_age_s || 0).toFixed(1)}s`;
          const tgt = r.target_station || r.holding_for_zone || '—';
          return `<div style="display:flex;justify-content:space-between;gap:4px;"><span style="color:${col};font-weight:700;">${r.robot_id}</span><span>${r.state}</span><span>${tgt}</span><span>${batt}·${age}</span></div>`;
        }).join('');
      }
      const evEl = document.getElementById('fleet-gz-events');
      if (evEl && Array.isArray(fs.recent_events)) {
        evEl.innerHTML = fs.recent_events.slice(-6).reverse().map((e) =>
          `<div>[${Number(e.sim_time_s || 0).toFixed(1)}s] ${e.event} ${e.robot_id || e.order_id || ''}</div>`
        ).join('') || 'No fleet events yet';
      }
    }
  }
}

const experimentRecorder = new ExternalExperimentRecorder(engine, {
  robotId: 'AMR-01',
  includeFullLidar: true,
  lidarRays: 90,
});
let latestRecordedArtifact = null;
let activeLiveReplay = null;

const rosBridge = PUBLIC_MODE_ROS_DISABLED
  ? null
  : new RosBridgeClient(engine, {
      robotId: 'AMR-01',
      url: DEFAULT_BRIDGE_URL,
      onStatusChange: renderRosBridgeUI,
      onCommandEvent: (cmdEv) => experimentRecorder.recordCommand(cmdEv),
    });

engine.onAuditEvent = (ev) => {
  experimentRecorder.recordEvent(ev);
};

window.__SIMULACRA_ENGINE__ = engine;
window.__SIMULACRA_ROS_BRIDGE__ = rosBridge;
window.__SIMULACRA_RECORDER__ = experimentRecorder;

function downloadTextFile(filename, content, mime) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function updateRecorderUI() {
  if (!btnRecToggle || PUBLIC_MODE_ROS_DISABLED) return;
  btnRecToggle.textContent = experimentRecorder.recording ? 'Stop Rec' : 'Record';
  btnRecToggle.className = experimentRecorder.recording ? 'hud-btn danger' : 'hud-btn';
  const hasArtifact = Boolean(latestRecordedArtifact && latestRecordedArtifact.ticks.length > 0);
  if (btnRecReplay) btnRecReplay.disabled = !hasArtifact || experimentRecorder.recording;
  if (btnRecJson) btnRecJson.disabled = !hasArtifact || experimentRecorder.recording;
  if (btnRecCsv) btnRecCsv.disabled = !hasArtifact || experimentRecorder.recording;
  if (rosRecBadgeEl) {
    if (activeLiveReplay) {
      rosRecBadgeEl.textContent = `Replaying ${activeLiveReplay.cursor}/${activeLiveReplay.totalTicks}`;
      rosRecBadgeEl.style.color = '#38bdf8';
    } else if (experimentRecorder.recording) {
      rosRecBadgeEl.textContent = `REC · ${experimentRecorder.ticks.length} ticks`;
      rosRecBadgeEl.style.color = '#f87171';
    } else {
      rosRecBadgeEl.textContent = 'Non-Benchmark';
      rosRecBadgeEl.style.color = 'var(--muted)';
    }
  }
}

if (btnRosConnect && rosBridge) {
  const btnFleetEstop = document.getElementById('btn-fleet-estop');
  const btnFleetReset = document.getElementById('btn-fleet-reset');
  const btnRobotEstop = document.getElementById('btn-robot-estop');
  const btnRobotReset = document.getElementById('btn-robot-reset');
  if (btnFleetEstop) btnFleetEstop.addEventListener('click', () => rosBridge.sendFleetCommand({ action: 'fleet_estop', reason: 'operator_ui_fleet_estop' }));
  if (btnFleetReset) btnFleetReset.addEventListener('click', () => rosBridge.sendFleetCommand({ action: 'fleet_reset', authorized_by: 'operator_ui' }));
  if (btnRobotEstop) btnRobotEstop.addEventListener('click', () => rosBridge.sendFleetCommand({ action: 'robot_estop', robot_id: uiState.selectedRobotId || 'AMR-01', reason: 'operator_ui_robot_estop' }));
  if (btnRobotReset) btnRobotReset.addEventListener('click', () => rosBridge.sendFleetCommand({ action: 'robot_reset', robot_id: uiState.selectedRobotId || 'AMR-01', authorized_by: 'operator_ui' }));
  document.querySelectorAll('[data-gz-policy]').forEach((btn) => {
    btn.addEventListener('click', () => rosBridge.sendFleetCommand({ action: 'set_policy', policy: btn.dataset.gzPolicy }));
  });

  btnRosConnect.addEventListener('click', () => {
    if (rosBridge.status === 'connected' || rosBridge.status === 'connecting' || rosBridge.status === 'authenticating') {
      rosBridge.disconnect({ triggerEstopIfExternal: true });
    } else {
      try {
        rosBridge.connect(rosBridgeUrlEl ? rosBridgeUrlEl.value : DEFAULT_BRIDGE_URL, {
          authToken: rosBridgeTokenEl ? rosBridgeTokenEl.value.trim() : '',
        });
      } catch (err) {
        renderRosBridgeUI({ ...rosBridge.getStatusSnapshot(), lastError: err.message });
      }
    }
  });
}

if (btnRosEstop && rosBridge) {
  btnRosEstop.addEventListener('click', () => {
    const snap = rosBridge.getStatusSnapshot();
    if (snap.estopActive) {
      rosBridge.clearEstop({
        authorizedBy: 'operator_ui',
        confirmation: ESTOP_RESET_CONFIRMATION,
      });
    } else {
      rosBridge.triggerEstop('ui_estop');
    }
  });
}

if (rosBridge) {
  document.querySelectorAll('[data-control-mode]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const mode = btn.dataset.controlMode;
      activeLiveReplay = null;
      rosBridge.setControlMode(mode);
      updateTelemetryHUD();
    });
  });
  renderRosBridgeUI(rosBridge.getStatusSnapshot());
}

if (btnRecToggle && rosBridge) {
  btnRecToggle.addEventListener('click', () => {
    if (experimentRecorder.recording) {
      latestRecordedArtifact = experimentRecorder.stop();
      if (rosRecStatusEl) {
        const s = latestRecordedArtifact.summary;
        rosRecStatusEl.textContent = `Recorded ${s.totalTicks} ticks, ${s.acceptedCommands} cmds, ${s.collisionBlockedTicks} collision ticks.`;
      }
    } else {
      activeLiveReplay = null;
      experimentRecorder.start({ sessionId: rosBridge.sessionId });
      if (rosRecStatusEl) {
        rosRecStatusEl.textContent = 'Recording live external ROS 2 telemetry, cmds, LiDAR & safety events...';
      }
    }
    updateRecorderUI();
  });
}

if (btnRecJson) {
  btnRecJson.addEventListener('click', () => {
    if (!latestRecordedArtifact) return;
    const stamp = new Date().toISOString().replace(/[:.]/g, '-');
    downloadTextFile(
      `simulacra-external-experiment-${stamp}.json`,
      experimentRecorder.exportJsonString(true),
      'application/json'
    );
  });
}

if (btnRecCsv) {
  btnRecCsv.addEventListener('click', () => {
    if (!latestRecordedArtifact) return;
    const stamp = new Date().toISOString().replace(/[:.]/g, '-');
    downloadTextFile(
      `simulacra-external-experiment-${stamp}.csv`,
      experimentRecorder.exportCsvString(),
      'text/csv'
    );
  });
}

if (btnRecReplay && rosBridge) {
  btnRecReplay.addEventListener('click', () => {
    if (!latestRecordedArtifact) return;
    const replayer = new ExternalExperimentReplayer(latestRecordedArtifact);
    activeLiveReplay = replayer.createLiveStepController(engine);
    syncBarricadeMeshes();
    buildRobotChips();
    updateFaultBadge();
    updateTelemetryHUD();
    uiState.running = true;
    if (rosRecStatusEl) {
      rosRecStatusEl.textContent = `Replaying ${activeLiveReplay.totalTicks} recorded ticks deterministically...`;
    }
    updateRecorderUI();
  });
}

document.querySelectorAll('.cam-btn').forEach((btn) => {
  btn.addEventListener('click', () => setCameraPreset(btn.dataset.cam));
});

// Mobile separate collapsible tabs: Controls | Telemetry | Inspector
const mobileTabBtns = document.querySelectorAll('.mobile-tab-btn');
let activeMobileTab = null;

function setMobileTab(tabName) {
  activeMobileTab = activeMobileTab === tabName ? null : tabName;
  if (activeMobileTab) document.body.dataset.mobileTab = activeMobileTab;
  else delete document.body.dataset.mobileTab;
  mobileTabBtns.forEach((btn) => {
    const isActive = btn.dataset.tab === activeMobileTab;
    btn.classList.toggle('active', isActive);
    btn.setAttribute('aria-selected', String(isActive));
  });
}

mobileTabBtns.forEach((btn) => btn.addEventListener('click', () => setMobileTab(btn.dataset.tab)));
document.querySelectorAll('[data-close-tab]').forEach((btn) => btn.addEventListener('click', () => setMobileTab(null)));

function syncViewportSize(forceRefit = false) {
  const { w, h } = getViewportSize();
  if (!forceRefit && w === lastViewportW && h === lastViewportH && Number.isFinite(camera.aspect)) {
    return;
  }
  lastViewportW = w;
  lastViewportH = h;
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h, false);

  if (uiState.cameraMode === 'overview' || uiState.cameraMode === 'top') {
    setCameraPreset(uiState.cameraMode, true);
  }
}

window.addEventListener('resize', () => syncViewportSize(false));
window.addEventListener('orientationchange', () => setTimeout(() => syncViewportSize(true), 120));
if (window.visualViewport) window.visualViewport.addEventListener('resize', () => syncViewportSize(false));
if (typeof ResizeObserver !== 'undefined') {
  const ro = new ResizeObserver(() => syncViewportSize(false));
  ro.observe(viewportEl);
}

// ============================================================================
// 8. INITIALIZE & FIXED-TIMESTEP ANIMATION LOOP
// ============================================================================
buildRobotChips();
updateFaultBadge();
updateTelemetryHUD();
syncViewportSize(true);
setCameraPreset('overview', true);
requestAnimationFrame(() => syncViewportSize(true));

const clock = new THREE.Clock();
let simAccumulator = 0;
let hudTimer = 0;

function animate() {
  requestAnimationFrame(animate);
  const rawDt = Math.min(clock.getDelta(), 0.25);

  // Suspend live 3D rendering while Benchmark Lab overlay is open
  if (uiState.appMode !== 'live') return;

  syncViewportSize(false);

  if (uiState.running) {
    simAccumulator += rawDt * uiState.speedMultiplier;
    let maxSubSteps = 8;
    while (simAccumulator >= FIXED_DT && maxSubSteps > 0) {
      const monoNow = getMonotonicNowSec();
      if (activeLiveReplay) {
        if (activeLiveReplay.cursor < activeLiveReplay.totalTicks) {
          activeLiveReplay.applyNextTickInputs();
        } else {
          activeLiveReplay.finish();
          activeLiveReplay = null;
          if (rosRecStatusEl) rosRecStatusEl.textContent = 'Deterministic tick-indexed replay finished.';
        }
      }
      engine.step(FIXED_DT, monoNow);
      simAccumulator -= FIXED_DT;
      maxSubSteps -= 1;
      if (experimentRecorder.recording) {
        experimentRecorder.recordTick();
      }
      if (rosBridge && rosBridge.status === 'connected') {
        rosBridge.sendTelemetryNow({ simPaused: false });
      }

      if (uiState.autoFaultMode) {
        uiState.autoFaultTimer -= FIXED_DT;
        if (uiState.autoFaultTimer <= 0) {
          uiState.autoFaultTimer = 14.0;
          const activeFaulted = engine.robots.filter((r) => r.active && r.faulted).length;
          if (engine.rng() > 0.45 || activeFaulted >= 1) {
            engine.injectAisleBlockage(22.0);
          } else {
            engine.triggerRobotBreakdown(null);
          }
        }
      }
    }

    for (const box of conveyorBoxes) {
      box.position.x += rawDt * uiState.speedMultiplier * 0.9;
      if (box.position.x > 6.6) box.position.x = -4.8;
    }
  }

  // v0.4.1: Monotonic wall-clock watchdogs run continuously even when paused or at 0.5x/2.0x speed
  if (rosBridge && !activeLiveReplay) {
    rosBridge.tickWatchdogs(getMonotonicNowSec(), { simPaused: !uiState.running });
  }
  updateRecorderUI();

  syncBarricadeMeshes();
  syncRobotVisuals(rawDt);
  updateGraphColors();
  updateLidarVisuals();
  updateFleetGazeboOverlays();

  if (cameraTransition) {
    cameraTransition.t = Math.min(1, cameraTransition.t + rawDt * 2.2);
    const ease = 1 - Math.pow(1 - cameraTransition.t, 3);
    camera.position.lerpVectors(cameraTransition.fromPos, cameraTransition.toPos, ease);
    controls.target.lerpVectors(cameraTransition.fromTarget, cameraTransition.toTarget, ease);
    if (cameraTransition.t >= 1) cameraTransition = null;
  } else if (uiState.cameraMode === 'follow') {
    const sel = engine.robots.find((r) => r.id === uiState.selectedRobotId && r.active);
    if (sel) {
      const desiredTarget = new THREE.Vector3(sel.x, 0.8, sel.z);
      const desiredCam = new THREE.Vector3(sel.x - 6.5, 7.5, sel.z + 8.5);
      controls.target.lerp(desiredTarget, Math.min(1, rawDt * 4));
      camera.position.lerp(desiredCam, Math.min(1, rawDt * 3));
    }
  }

  controls.update();
  renderer.render(scene, camera);
  updateZoneLabels();

  hudTimer += rawDt;
  if (hudTimer >= 0.16) {
    hudTimer = 0;
    updateTelemetryHUD();
  }
}

animate();
