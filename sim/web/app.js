import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import {
  RobotPhysics,
  StandaloneController,
  battPercentFromVoltage,
  BATT_FULL,
  BATT_LOW,
  BATT_CRIT,
} from './physics.js';
import { URDFRobot } from './urdf_robot.js';

// ---------------------------------------------------------------------------
// Fallback scene (used if /api/scenes is unavailable)
// ---------------------------------------------------------------------------
const FALLBACK_SCENE = {
  name: 'Line Track & Walls',
  arena: { width: 1.6, depth: 1.2, wall_height: 0.12 },
  robot_start: { x: -0.4, y: -0.25, yaw_deg: 0 },
  walls: [
    { start: [-0.8, -0.6], end: [0.8, -0.6] },
    { start: [0.8, -0.6], end: [0.8, 0.6] },
    { start: [0.8, 0.6], end: [-0.8, 0.6] },
    { start: [-0.8, 0.6], end: [-0.8, -0.6] },
  ],
  obstacles: [
    { id: 'box1', x: 0.3, y: 0.05, width: 0.16, depth: 0.16, height: 0.1, yaw_deg: 0 },
  ],
  lines: [
    {
      id: 'track',
      closed: true,
      width: 0.026,
      points: [
        [-0.4, -0.25],
        [0.35, -0.25],
        [0.5, 0.0],
        [0.35, 0.25],
        [-0.4, 0.25],
        [-0.55, 0.0],
      ],
    },
  ],
};

// ---------------------------------------------------------------------------
// Lightweight YAML scene parser (handles JSON or ARCH.md YAML schema)
// ---------------------------------------------------------------------------
function parseScenePayload(text) {
  const trimmed = text.trim();
  if (trimmed.startsWith('{')) {
    return JSON.parse(trimmed);
  }

  // Strip comments while preserving structure
  const lines = trimmed
    .split(/\r?\n/)
    .map((l) => l.replace(/#.*$/, ''))
    .filter((l) => l.trim().length > 0);

  const parseScalar = (s) => {
    const t = s.trim();
    if (t === 'true') return true;
    if (t === 'false') return false;
    if (t === 'null') return null;
    if ((t.startsWith('"') && t.endsWith('"')) || (t.startsWith("'") && t.endsWith("'"))) {
      return t.slice(1, -1);
    }
    if (/^-?\d+(\.\d+)?$/.test(t)) return Number(t);
    if (t.startsWith('[') || t.startsWith('{')) {
      const jsonish = t.replace(/([a-zA-Z_][a-zA-Z0-9_]*)\s*:/g, '"$1":');
      try {
        return JSON.parse(jsonish);
      } catch {
        return t;
      }
    }
    return t;
  };

  const root = {};
  let section = null;
  let currentItem = null;
  let pendingSubKey = null;

  for (const raw of lines) {
    const indent = raw.search(/\S/);
    const content = raw.trim();

    if (indent === 0) {
      currentItem = null;
      pendingSubKey = null;
      const idx = content.indexOf(':');
      if (idx === -1) continue;
      const key = content.slice(0, idx).trim();
      const val = content.slice(idx + 1).trim();
      if (val === '') {
        section = key;
        root[key] = ['walls', 'obstacles', 'lines'].includes(key) ? [] : {};
      } else {
        section = null;
        root[key] = parseScalar(val);
      }
      continue;
    }

    if (!section) continue;

    if (content.startsWith('-')) {
      const rest = content.slice(1).trim();
      pendingSubKey = null;
      if (rest.startsWith('{')) {
        currentItem = parseScalar(rest);
        root[section].push(currentItem);
      } else if (rest.includes(':')) {
        currentItem = {};
        root[section].push(currentItem);
        const idx = rest.indexOf(':');
        const k = rest.slice(0, idx).trim();
        const v = rest.slice(idx + 1).trim();
        if (v === '') {
          currentItem[k] = [];
          pendingSubKey = k;
        } else {
          currentItem[k] = parseScalar(v);
        }
      } else if (rest.startsWith('[')) {
        if (currentItem && pendingSubKey && Array.isArray(currentItem[pendingSubKey])) {
          currentItem[pendingSubKey].push(parseScalar(rest));
        } else {
          root[section].push(parseScalar(rest));
        }
      }
      continue;
    }

    if (Array.isArray(root[section])) {
      if (currentItem) {
        const idx = content.indexOf(':');
        if (idx !== -1) {
          const k = content.slice(0, idx).trim();
          const v = content.slice(idx + 1).trim();
          if (v === '') {
            currentItem[k] = [];
            pendingSubKey = k;
          } else {
            currentItem[k] = parseScalar(v);
            pendingSubKey = null;
          }
        }
      }
    } else if (typeof root[section] === 'object') {
      const idx = content.indexOf(':');
      if (idx !== -1) {
        const k = content.slice(0, idx).trim();
        const v = content.slice(idx + 1).trim();
        root[section][k] = parseScalar(v);
      }
    }
  }

  return root;
}

// ---------------------------------------------------------------------------
// DOM References
// ---------------------------------------------------------------------------
const el = {
  viewport: document.getElementById('viewport'),
  dockRight: document.getElementById('dock-right'),
  hud: document.getElementById('hud'),
  consoleWindow: document.getElementById('console-window'),
  hudCollapse: document.getElementById('hud-collapse'),
  hudCollapseIcon: document.getElementById('hud-collapse-icon'),
  connPill: document.getElementById('conn-pill'),
  connLabel: document.getElementById('conn-label'),
  modeToggle: document.getElementById('mode-toggle'),
  sceneSelect: document.getElementById('scene-select'),
  resetBtn: document.getElementById('reset-btn'),
  standalonePanel: document.getElementById('standalone-panel'),
  telState: document.getElementById('tel-state'),
  telBattV: document.getElementById('tel-batt-v'),
  telBattPct: document.getElementById('tel-batt-pct'),
  telCurrent: document.getElementById('tel-current'),
  battBar: document.getElementById('batt-bar'),
  battSlider: document.getElementById('batt-slider'),
  battDrainSwitch: document.getElementById('batt-drain-switch'),
  battLockBtn: document.getElementById('batt-lock-btn'),
  chargeBtn: document.getElementById('charge-btn'),
  telDist: document.getElementById('tel-dist'),
  irL: document.getElementById('ir-l'),
  irC: document.getElementById('ir-c'),
  irR: document.getElementById('ir-r'),
  telWheels: document.getElementById('tel-wheels'),
  telHeading: document.getElementById('tel-heading'),
  togUs: document.getElementById('tog-us'),
  togIr: document.getElementById('tog-ir'),
  togHeading: document.getElementById('tog-heading'),
  togVelocity: document.getElementById('tog-velocity'),
  togBadge: document.getElementById('tog-badge'),
  togAudio: document.getElementById('tog-audio'),
  togNoise: document.getElementById('tog-noise'),
  togDrag: document.getElementById('tog-drag'),
  btnStart: document.getElementById('btn-start'),
  btnPet: document.getElementById('btn-pet'),
  btnEstop: document.getElementById('btn-estop'),
  btnChargeQuick: document.getElementById('btn-charge-quick'),
  serialToggle: document.getElementById('serial-toggle'),
  serialChevron: document.getElementById('serial-chevron'),
  serialBody: document.getElementById('serial-body'),
  serialLog: document.getElementById('serial-log'),
  cmdForm: document.getElementById('cmd-form'),
  cmdInput: document.getElementById('cmd-input'),
  robotBadge: document.getElementById('robot-badge'),
  robotBadgeText: document.getElementById('robot-badge-text'),
  camPresets: document.getElementById('cam-presets'),
  plotToggle: document.getElementById('plot-toggle'),
  plotChevron: document.getElementById('plot-chevron'),
  plotBody: document.getElementById('plot-body'),
  plotCanvas: document.getElementById('plot-canvas'),
};

// ---------------------------------------------------------------------------
// WebAudio Buzzer (1047 Hz)
// ---------------------------------------------------------------------------
let audioCtx = null;

function unlockAudio() {
  if (!audioCtx) {
    const AudioCtx = window.AudioContext || window.webkitAudioContext;
    if (AudioCtx) audioCtx = new AudioCtx();
  }
  if (audioCtx && audioCtx.state === 'suspended') {
    audioCtx.resume().catch(() => {});
  }
}

function playToneSegment(startTime, freq, duration, type = 'triangle', peakGain = 0.14) {
  const osc = audioCtx.createOscillator();
  const gain = audioCtx.createGain();
  osc.type = type;
  osc.frequency.setValueAtTime(freq, startTime);

  gain.gain.setValueAtTime(0.0001, startTime);
  gain.gain.exponentialRampToValueAtTime(peakGain, startTime + 0.008);
  gain.gain.exponentialRampToValueAtTime(0.0001, startTime + Math.max(0.02, duration - 0.005));

  osc.connect(gain);
  gain.connect(audioCtx.destination);
  osc.start(startTime);
  osc.stop(startTime + duration);
}

function playBeep(kind = 'default') {
  if (!el.togAudio.checked) return;
  unlockAudio();
  if (!audioCtx || audioCtx.state !== 'running') return;

  const now = audioCtx.currentTime;
  if (kind === 'pet') {
    // Cheerful ascending two-note chime (G5 -> C6)
    playToneSegment(now, 784, 0.1, 'sine', 0.14);
    playToneSegment(now + 0.095, 1047, 0.14, 'sine', 0.14);
  } else if (kind === 'error') {
    // Low descending double buzz for faults / E-STOP / obstacle block
    playToneSegment(now, 310, 0.11, 'sawtooth', 0.085);
    playToneSegment(now + 0.125, 220, 0.15, 'sawtooth', 0.085);
  } else {
    playToneSegment(now, 1047, 0.1, 'triangle', 0.14);
  }
}

// ---------------------------------------------------------------------------
// Three.js Studio Setup
// ---------------------------------------------------------------------------
const threeScene = new THREE.Scene();
threeScene.background = new THREE.Color(0xf4f5f7);
threeScene.fog = new THREE.Fog(0xf4f5f7, 4.5, 11);

const camera = new THREE.PerspectiveCamera(42, window.innerWidth / window.innerHeight, 0.02, 25);
camera.position.set(0.65, 0.92, 1.05);

const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.04;
el.viewport.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI / 2 - 0.03;
controls.minDistance = 0.25;
controls.maxDistance = 5.0;
controls.target.set(0, 0.03, 0);

// Studio lighting
const hemiLight = new THREE.HemisphereLight(0xffffff, 0xd8dee9, 1.15);
threeScene.add(hemiLight);

const keyLight = new THREE.DirectionalLight(0xffffff, 1.05);
keyLight.position.set(1.4, 2.8, 1.3);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(1024, 1024);
keyLight.shadow.camera.near = 0.4;
keyLight.shadow.camera.far = 7.0;
keyLight.shadow.camera.left = -1.6;
keyLight.shadow.camera.right = 1.6;
keyLight.shadow.camera.top = 1.6;
keyLight.shadow.camera.bottom = -1.6;
keyLight.shadow.bias = -0.0004;
threeScene.add(keyLight);

const fillLight = new THREE.DirectionalLight(0xeef2ff, 0.35);
fillLight.position.set(-1.3, 1.5, -1.1);
threeScene.add(fillLight);

// Subtle studio infinity floor outside arena (unlit, zero shadow/PBR overhead)
const outerGround = new THREE.Mesh(
  new THREE.PlaneGeometry(18, 18),
  new THREE.MeshBasicMaterial({ color: 0xf4f5f7 })
);
outerGround.rotation.x = -Math.PI / 2;
outerGround.position.y = -0.0015;
threeScene.add(outerGround);

// Dynamic groups
const arenaGroup = new THREE.Group();
threeScene.add(arenaGroup);

const overlayGroup = new THREE.Group();
threeScene.add(overlayGroup);

// ---------------------------------------------------------------------------
// Arena Builder (ROS XY -> Three.js X, -Z)
// ---------------------------------------------------------------------------
let obstacleMeshes = [];

function clearGroup(group) {
  while (group.children.length > 0) {
    const child = group.children[0];
    group.remove(child);
    child.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        if (Array.isArray(obj.material)) obj.material.forEach((m) => m.dispose());
        else obj.material.dispose();
      }
    });
  }
}

function buildArena(sceneData) {
  clearGroup(arenaGroup);
  obstacleMeshes = [];

  const arenaW = sceneData?.arena?.width || 1.6;
  const arenaD = sceneData?.arena?.depth || 1.2;
  const wallH = sceneData?.arena?.wall_height || 0.12;

  // Matte white arena floor (MeshLambertMaterial is ~3x faster in Firefox WebGL)
  const floor = new THREE.Mesh(
    new THREE.BoxGeometry(arenaW, 0.008, arenaD),
    new THREE.MeshLambertMaterial({ color: 0xfcfcfd })
  );
  floor.position.set(0, -0.004, 0);
  floor.receiveShadow = true;
  arenaGroup.add(floor);

  // Subtle hairline grid fitted inside arena
  const gridSpan = Math.max(arenaW, arenaD);
  const gridDiv = Math.max(8, Math.round(gridSpan / 0.1));
  const grid = new THREE.GridHelper(gridSpan, gridDiv, 0xdbe1ea, 0xe9edf3);
  grid.position.y = 0.0003;
  grid.scale.set(arenaW / gridSpan, 1, arenaD / gridSpan);
  arenaGroup.add(grid);

  // Crisp black electrical tape strips (unlit MeshBasicMaterial + shared cap geometry)
  const tapeMat = new THREE.MeshBasicMaterial({ color: 0x16181d });

  for (const line of sceneData?.lines || []) {
    const pts = line.points || [];
    if (pts.length < 2) continue;
    const width = line.width || 0.025;
    const segCount = line.closed ? pts.length : pts.length - 1;

    for (let i = 0; i < segCount; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % pts.length];
      const dx = b[0] - a[0];
      const dy = b[1] - a[1];
      const len = Math.hypot(dx, dy);
      if (len < 1e-5) continue;

      const strip = new THREE.Mesh(new THREE.BoxGeometry(len, 0.0012, width), tapeMat);
      const mx = (a[0] + b[0]) * 0.5;
      const my = (a[1] + b[1]) * 0.5;
      strip.position.set(mx, 0.001, -my);
      strip.rotation.y = Math.atan2(dy, dx);
      arenaGroup.add(strip);
    }

    // Round corner caps sharing a single geometry for seamless tape joints
    const capGeo = new THREE.CylinderGeometry(width * 0.5, width * 0.5, 0.0012, 12);
    for (const p of pts) {
      const cap = new THREE.Mesh(capGeo, tapeMat);
      cap.position.set(p[0], 0.001, -p[1]);
      arenaGroup.add(cap);
    }
  }

  // Light-gray/white raised walls
  const wallMat = new THREE.MeshLambertMaterial({ color: 0xe7ebf1 });
  const wallThick = 0.014;

  for (const wall of sceneData?.walls || []) {
    if (!wall.start || !wall.end) continue;
    const [ax, ay] = wall.start;
    const [bx, by] = wall.end;
    const dx = bx - ax;
    const dy = by - ay;
    const len = Math.hypot(dx, dy);
    if (len < 1e-5) continue;

    const wallMesh = new THREE.Mesh(
      new THREE.BoxGeometry(len + wallThick, wallH, wallThick),
      wallMat
    );
    wallMesh.position.set((ax + bx) * 0.5, wallH * 0.5, -(ay + by) * 0.5);
    wallMesh.rotation.y = Math.atan2(dy, dx);
    wallMesh.castShadow = true;
    wallMesh.receiveShadow = true;
    arenaGroup.add(wallMesh);
  }

  // Movable obstacle boxes
  for (const obs of sceneData?.obstacles || []) {
    const w = obs.width || 0.14;
    const d = obs.depth || 0.14;
    const h = obs.height || 0.1;
    const boxMat = new THREE.MeshStandardMaterial({
      color: 0xd8dfe9,
      roughness: 0.5,
      metalness: 0.06,
    });
    const box = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), boxMat);
    box.position.set(obs.x, h * 0.5, -obs.y);
    box.rotation.y = ((obs.yaw_deg || 0) * Math.PI) / 180;
    box.castShadow = true;
    box.receiveShadow = true;
    box.userData.obstacleRef = obs;
    box.userData.obstacleHeight = h;

    // Subtle crisp edge outline
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(box.geometry),
      new THREE.LineBasicMaterial({ color: 0xb0bac9, transparent: true, opacity: 0.65 })
    );
    box.add(edges);

    arenaGroup.add(box);
    obstacleMeshes.push(box);
  }
}

// ---------------------------------------------------------------------------
// Debug Overlays (Ultrasonic, IR, Heading, Velocity)
// ---------------------------------------------------------------------------
const usMatSafe = new THREE.LineBasicMaterial({ color: 0x0ea5e9 });
const usMatDanger = new THREE.LineBasicMaterial({ color: 0xef4444 });
const usDotMatSafe = new THREE.MeshBasicMaterial({ color: 0x0284c7 });
const usDotMatDanger = new THREE.MeshBasicMaterial({ color: 0xef4444 });
const dotGeo = new THREE.SphereGeometry(0.007, 12, 10);

const usRayLines = [];
const usHitDots = [];
for (let i = 0; i < 3; i++) {
  const geom = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(),
    new THREE.Vector3(),
  ]);
  const line = new THREE.Line(geom, usMatSafe);
  line.frustumCulled = false;
  overlayGroup.add(line);
  usRayLines.push(line);

  const dot = new THREE.Mesh(dotGeo, usDotMatSafe);
  overlayGroup.add(dot);
  usHitDots.push(dot);
}

const irRayMatOn = new THREE.LineBasicMaterial({ color: 0x10b981 });
const irRayMatOff = new THREE.LineBasicMaterial({ color: 0x94a3b8 });
const irDotMatOn = new THREE.MeshBasicMaterial({ color: 0x10b981 });
const irDotMatOff = new THREE.MeshBasicMaterial({ color: 0x94a3b8 });

const irRayLines = [];
const irHitDots = [];
for (let i = 0; i < 3; i++) {
  const geom = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(),
    new THREE.Vector3(),
  ]);
  const line = new THREE.Line(geom, irRayMatOff);
  line.frustumCulled = false;
  overlayGroup.add(line);
  irRayLines.push(line);

  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.005, 10, 8), irDotMatOff);
  overlayGroup.add(dot);
  irHitDots.push(dot);
}

const headingArrow = new THREE.ArrowHelper(
  new THREE.Vector3(1, 0, 0),
  new THREE.Vector3(0, 0.085, 0),
  0.14,
  0x0f172a,
  0.032,
  0.02
);
overlayGroup.add(headingArrow);

const velocityArrow = new THREE.ArrowHelper(
  new THREE.Vector3(1, 0, 0),
  new THREE.Vector3(0, 0.095, 0),
  0.1,
  0x2563eb,
  0.028,
  0.018
);
overlayGroup.add(velocityArrow);

const tmpVecA = new THREE.Vector3();
const tmpVecB = new THREE.Vector3();
const tmpVecC = new THREE.Vector3();
const IR_LINK_NAMES = ['ir_left_link', 'ir_center_link', 'ir_right_link'];

function updateOverlays() {
  robot.root.updateMatrixWorld(true);

  // 1. Ultrasonic 3-ray cone
  const showUs = el.togUs.checked;
  const usData = physics.lastUltrasonic;
  const isDanger = usData.distCm < 15.0;
  const usOriginWorld = robot.getLinkWorldPosition('ultrasonic_link', tmpVecA, false);
  const startY = usOriginWorld ? usOriginWorld.y : usData.origin.z;
  const startX = usOriginWorld ? usOriginWorld.x : usData.origin.x;
  const startZ = usOriginWorld ? usOriginWorld.z : -usData.origin.y;

  for (let i = 0; i < 3; i++) {
    const ray = usData.rays[i];
    const line = usRayLines[i];
    const dot = usHitDots[i];
    if (!showUs || !ray) {
      line.visible = false;
      dot.visible = false;
      continue;
    }
    line.visible = true;
    line.material = isDanger ? usMatDanger : usMatSafe;

    const posAttr = line.geometry.getAttribute('position');
    posAttr.setXYZ(0, startX, startY, startZ);
    posAttr.setXYZ(1, ray.hitX, startY, -ray.hitY);
    posAttr.needsUpdate = true;

    dot.visible = ray.hit;
    dot.material = isDanger ? usDotMatDanger : usDotMatSafe;
    dot.position.set(ray.hitX, startY, -ray.hitY);
  }

  // 2. Line sensor downward rays
  const showIr = el.togIr.checked;
  const irPositions = physics.lastIR.positions;

  for (let i = 0; i < 3; i++) {
    const line = irRayLines[i];
    const dot = irHitDots[i];
    const p = irPositions[i];
    if (!showIr || !p) {
      line.visible = false;
      dot.visible = false;
      continue;
    }
    const worldOrigin = robot.getLinkWorldPosition(IR_LINK_NAMES[i], tmpVecB, false);
    const ox = worldOrigin ? worldOrigin.x : p.x;
    const oy = worldOrigin ? Math.max(0.012, worldOrigin.y) : Math.max(0.012, p.z);
    const oz = worldOrigin ? worldOrigin.z : -p.y;

    line.visible = true;
    line.material = p.onLine ? irRayMatOn : irRayMatOff;
    const posAttr = line.geometry.getAttribute('position');
    posAttr.setXYZ(0, ox, oy, oz);
    posAttr.setXYZ(1, ox, 0.002, oz);
    posAttr.needsUpdate = true;

    dot.visible = true;
    dot.material = p.onLine ? irDotMatOn : irDotMatOff;
    dot.position.set(ox, 0.003, oz);
  }

  // 3. Heading arrow
  if (el.togHeading.checked) {
    headingArrow.visible = true;
    headingArrow.position.set(physics.x, 0.088, -physics.y);
    tmpVecC.set(Math.cos(physics.yaw), 0, -Math.sin(physics.yaw));
    headingArrow.setDirection(tmpVecC);
  } else {
    headingArrow.visible = false;
  }

  // 4. Velocity vector arrow
  const speed = physics.linearSpeed;
  if (el.togVelocity.checked && speed > 0.005) {
    velocityArrow.visible = true;
    velocityArrow.position.set(physics.x, 0.098, -physics.y);
    tmpVecC.set(physics.vx, 0, -physics.vy).normalize();
    velocityArrow.setDirection(tmpVecC);
    velocityArrow.setLength(Math.min(0.45, Math.max(0.05, speed * 0.75)), 0.028, 0.018);
  } else {
    velocityArrow.visible = false;
  }

  // 5. Floating 3D-projected State Badge (GPU-composited translate3d, zero CSS layout reflow)
  if (el.togBadge.checked && cameraMode !== 'fpv') {
    tmpVecA.set(physics.x, 0.165, -physics.y);
    tmpVecA.project(camera);
    if (tmpVecA.z > 1) {
      el.robotBadge.classList.add('is-hidden');
    } else {
      const sx = Math.round((tmpVecA.x * 0.5 + 0.5) * window.innerWidth);
      const sy = Math.round((-tmpVecA.y * 0.5 + 0.5) * window.innerHeight);
      el.robotBadge.style.transform = `translate3d(${sx}px, ${sy}px, 0) translate(-50%, -100%)`;
      el.robotBadge.classList.remove('is-hidden');
    }
  } else {
    el.robotBadge.classList.add('is-hidden');
  }
}

// ---------------------------------------------------------------------------
// Application State, Physics & Robot Init
// ---------------------------------------------------------------------------
const physics = new RobotPhysics(FALLBACK_SCENE);
const standalone = new StandaloneController(physics);
const robot = new URDFRobot();
threeScene.add(robot.root);

let mode = 'standalone'; // 'standalone' | 'wokwi'
let userForcedMode = false;
let ws = null;
let wsConnected = false;
let bridgeConnected = false;
let wsReconnectTimer = null;

let remoteCmdL = 0;
let remoteCmdR = 0;
let remoteRgb = [0, 1, 0];
let remoteState = 'READY';
let lastRemoteBeepSeq = null;
let lastStandaloneBeepSeq = null;

function resetRemoteState() {
  remoteCmdL = 0;
  remoteCmdR = 0;
  remoteRgb = [0, 1, 0];
  remoteState = 'READY';
  lastRemoteBeepSeq = null;
  hasRemoteSimClock = false;
  lastRemoteSimMs = null;
  simConsumedSinceLastT = 0;
  simDebtS = 0;
}

function appendLog(text, kind = 'rx') {
  const line = document.createElement('div');
  line.className = `log-line ${kind === 'tx' ? 'log-tx' : kind === 'err' ? 'log-err' : ''}`;
  const ts = new Date().toLocaleTimeString([], { hour12: false, hour: '2-digit', minute: '2-digit', second: '2-digit' });
  line.textContent = `[${ts}] ${text}`;
  el.serialLog.appendChild(line);
  while (el.serialLog.children.length > 140) {
    el.serialLog.removeChild(el.serialLog.firstChild);
  }
  el.serialLog.scrollTop = el.serialLog.scrollHeight;
}

function updateConnectionUI() {
  el.connPill.classList.remove('is-live', 'is-standalone', 'is-reconnecting');
  if (mode === 'standalone') {
    el.connPill.classList.add('is-standalone');
    el.connLabel.textContent = 'direct input';
    el.modeToggle.textContent = 'Wokwi Backend';
    el.standalonePanel.classList.remove('is-hidden');
    if (el.consoleWindow) el.consoleWindow.classList.add('is-hidden');
  } else if (wsConnected && bridgeConnected) {
    el.connPill.classList.add('is-live');
    el.connLabel.textContent = 'wokwi connected';
    el.modeToggle.textContent = 'Direct Input';
    el.standalonePanel.classList.add('is-hidden');
    if (el.consoleWindow) el.consoleWindow.classList.remove('is-hidden');
  } else {
    el.connPill.classList.add('is-reconnecting');
    el.connLabel.textContent = 'wokwi disconnected';
    el.modeToggle.textContent = 'Direct Input';
    el.standalonePanel.classList.add('is-hidden');
    if (el.consoleWindow) el.consoleWindow.classList.remove('is-hidden');
  }
}

function setMode(nextMode, explicit = false) {
  mode = nextMode;
  if (explicit) {
    userForcedMode = true;
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'set_mode', mode: nextMode }));
    }
  }
  resetRemoteState();
  if (mode === 'standalone') {
    standalone.clearKeys();
    lastStandaloneBeepSeq = standalone.beepSeq;
  }
  updateConnectionUI();
}

// ---------------------------------------------------------------------------
// WebSocket Bridge
// ---------------------------------------------------------------------------
function connectWS() {
  if (wsReconnectTimer) {
    clearTimeout(wsReconnectTimer);
    wsReconnectTimer = null;
  }

  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const url = `${proto}//${location.host}/ws`;

  try {
    ws = new WebSocket(url);
  } catch {
    wsConnected = false;
    updateConnectionUI();
    wsReconnectTimer = setTimeout(connectWS, 2000);
    return;
  }

  ws.addEventListener('open', () => {
    wsConnected = true;
    appendLog('WebSocket connected');
    updateConnectionUI();
  });

  ws.addEventListener('close', () => {
    wsConnected = false;
    bridgeConnected = false;
    resetRemoteState();
    updateConnectionUI();
    wsReconnectTimer = setTimeout(connectWS, 1800);
  });

  ws.addEventListener('error', () => {
    wsConnected = false;
  });

  ws.addEventListener('message', (event) => {
    let msg;
    try {
      msg = JSON.parse(event.data);
    } catch {
      appendLog(String(event.data));
      return;
    }

    if (msg.type === 'bridge_status') {
      const nextBridge =
        typeof msg.connected === 'boolean'
          ? msg.connected
          : msg.status === 'connected';
      if (nextBridge !== bridgeConnected) {
        bridgeConnected = nextBridge;
        appendLog(bridgeConnected ? 'Wokwi RFC2217 bridge connected' : 'Wokwi bridge disconnected');
        if (!bridgeConnected) {
          resetRemoteState();
        } else if (!userForcedMode) {
          mode = 'wokwi';
        }
      }
      if (!userForcedMode && (msg.mode === 'wokwi' || msg.mode === 'standalone')) {
        if (msg.mode === 'standalone') {
          mode = 'standalone';
        }
      }
      updateConnectionUI();
      return;
    }

    if (msg.type === 'telemetry') {
      if (mode !== 'wokwi') return;
      const t = msg.data || msg;
      const nowPerf = performance.now();

      // Reconcile ESP32 simulated clock with browser physics so Wokwi emulation speed
      // never causes timed maneuvers (like TURN 90) to overshoot or undershoot.
      if (t.sim_ms !== undefined && Number.isFinite(Number(t.sim_ms))) {
        const simMs = Number(t.sim_ms);
        if (lastRemoteSimMs !== null) {
          let dSimMs = simMs - lastRemoteSimMs;
          if (dSimMs < 0) dSimMs = 0; // handle reboot/wrap cleanly
          const dSimS = Math.min(0.5, dSimMs / 1000);
          const dWallS = Math.max(0.005, (nowPerf - lastRemoteWallMs) / 1000);

          if (dSimS > 0.005 && (remoteCmdL !== 0 || remoteCmdR !== 0)) {
            const ratio = Math.max(0.1, Math.min(1.5, dSimS / dWallS));
            simTimeScale = simTimeScale * 0.7 + ratio * 0.3;
          }

          if (remoteCmdL !== 0 || remoteCmdR !== 0) {
            let remS = dSimS - simConsumedSinceLastT - simDebtS;
            if (remS > 0) {
              stepPhysicsSubdivided(remoteCmdL, remoteCmdR, remS);
              simDebtS = 0;
            } else {
              simDebtS = Math.min(0.1, -remS);
            }
          } else {
            simDebtS = 0;
          }
        }
        lastRemoteSimMs = simMs;
        lastRemoteWallMs = nowPerf;
        simConsumedSinceLastT = 0;
        hasRemoteSimClock = true;
      }

      if (t.l !== undefined) remoteCmdL = Number(t.l) || 0;
      if (t.r !== undefined) remoteCmdR = Number(t.r) || 0;
      if (Array.isArray(t.rgb) && t.rgb.length >= 3) {
        remoteRgb = [Number(t.rgb[0]) || 0, Number(t.rgb[1]) || 0, Number(t.rgb[2]) || 0];
      }
      if (t.state) remoteState = String(t.state).toUpperCase();
      if (t.beep_seq !== undefined) {
        const seq = Number(t.beep_seq);
        if (lastRemoteBeepSeq !== null && seq !== lastRemoteBeepSeq) {
          const beepKind =
            t.beep_type ||
            (remoteState === 'PET' ? 'pet' : remoteState === 'FAULT' ? 'error' : 'default');
          playBeep(beepKind);
        }
        lastRemoteBeepSeq = seq;
      }
      return;
    }

    if (msg.type === 'log') {
      const text = msg.text ?? msg.line ?? msg.message ?? msg.msg ?? '';
      if (text) appendLog(text);
    }
  });
}

function dispatchCommand(cmdStr) {
  const clean = String(cmdStr || '').trim();
  if (!clean) return;
  unlockAudio();

  if (mode === 'wokwi') {
    if (clean.toUpperCase() === 'CHARGE') {
      physics.chargeBattery(BATT_FULL);
      el.battSlider.value = BATT_FULL.toFixed(2);
    }
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'cmd', cmd: clean }));
      appendLog(`> ${clean}`, 'tx');
    } else {
      appendLog(`WS offline — could not send "${clean}"`, 'err');
    }
  } else {
    const reply = standalone.handleCommand(clean);
    appendLog(`> ${clean} (${reply})`, 'tx');
  }
}

// 20 Hz virtual sensor stream to Wokwi
setInterval(() => {
  if (mode !== 'wokwi') return;
  if (!ws || ws.readyState !== WebSocket.OPEN) return;

  ws.send(
    JSON.stringify({
      type: 'sensors',
      dist: Number(physics.lastUltrasonic.distCm.toFixed(1)),
      ir: physics.lastIR.ir,
      batt_v: Number(physics.battV.toFixed(2)),
    })
  );
}, 50);

// ---------------------------------------------------------------------------
// Scene Loading (/api/scenes & /api/scenes/<file>)
// ---------------------------------------------------------------------------
async function loadSceneByFile(file) {
  if (!file) return;
  try {
    const res = await fetch(`/api/scenes/${encodeURIComponent(file)}`);
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const text = await res.text();
    const data = parseScenePayload(text);
    buildArena(data);
    physics.setScene(data);
    appendLog(`Loaded scene: ${data.name || file}`);
  } catch (err) {
    appendLog(`Scene load fallback (${err.message})`, 'err');
    buildArena(FALLBACK_SCENE);
    physics.setScene(FALLBACK_SCENE);
  }
}

async function initScenes() {
  let list = [];
  let defaultFile = null;
  try {
    const res = await fetch('/api/scenes');
    if (res.ok) {
      const raw = await res.json();
      if (raw && typeof raw.default === 'string') defaultFile = raw.default;
      const arr = Array.isArray(raw) ? raw : raw.scenes || [];
      list = arr.map((item) =>
        typeof item === 'string'
          ? { file: item, label: item.replace(/\.ya?ml$/i, '').replace(/[_-]+/g, ' ') }
          : { file: item.file || item.filename || item.name, label: item.name || item.file }
      );
    }
  } catch {
    list = [];
  }

  el.sceneSelect.innerHTML = '';
  if (list.length === 0) {
    const opt = document.createElement('option');
    opt.value = '';
    opt.textContent = FALLBACK_SCENE.name;
    el.sceneSelect.appendChild(opt);
    buildArena(FALLBACK_SCENE);
    physics.setScene(FALLBACK_SCENE);
    return;
  }

  for (const item of list) {
    const opt = document.createElement('option');
    opt.value = item.file;
    opt.textContent = item.label;
    el.sceneSelect.appendChild(opt);
  }
  const initialFile =
    defaultFile && list.some((item) => item.file === defaultFile) ? defaultFile : list[0].file;
  el.sceneSelect.value = initialFile;
  await loadSceneByFile(initialFile);
}

// ---------------------------------------------------------------------------
// 3D Direct Interactions (Top-Plate PET & Shift+Drag Obstacles)
// ---------------------------------------------------------------------------
const raycaster = new THREE.Raycaster();
const pointerNDC = new THREE.Vector2();
const dragPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
const dragHit = new THREE.Vector3();
const dragOffset = new THREE.Vector3();

let draggedBox = null;
let pointerDownPos = { x: 0, y: 0 };

function updatePointerNDC(e) {
  const rect = renderer.domElement.getBoundingClientRect();
  pointerNDC.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
  pointerNDC.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
}

renderer.domElement.addEventListener('pointerdown', (e) => {
  unlockAudio();
  pointerDownPos = { x: e.clientX, y: e.clientY };
  updatePointerNDC(e);
  raycaster.setFromCamera(pointerNDC, camera);

  // Shift+Drag or Drag Obstacles toggle
  if (e.shiftKey || el.togDrag.checked) {
    const hits = raycaster.intersectObjects(obstacleMeshes, false);
    if (hits.length > 0) {
      draggedBox = hits[0].object;
      controls.enabled = false;
      const boxY = draggedBox.position.y;
      dragPlane.set(new THREE.Vector3(0, 1, 0), -boxY);
      if (raycaster.ray.intersectPlane(dragPlane, dragHit)) {
        dragOffset.copy(draggedBox.position).sub(dragHit);
      } else {
        dragOffset.set(0, 0, 0);
      }
      renderer.domElement.style.cursor = 'grabbing';
      return;
    }
  }
});

renderer.domElement.addEventListener('pointermove', (e) => {
  updatePointerNDC(e);
  raycaster.setFromCamera(pointerNDC, camera);

  if (draggedBox) {
    if (raycaster.ray.intersectPlane(dragPlane, dragHit)) {
      const nx = dragHit.x + dragOffset.x;
      const nz = dragHit.z + dragOffset.z;
      draggedBox.position.x = nx;
      draggedBox.position.z = nz;
      const obs = draggedBox.userData.obstacleRef;
      if (obs) {
        obs.x = nx;
        obs.y = -nz;
      }
      physics.resolveCollisions();
      physics.sampleSensors();
    }
    return;
  }

  // Hover cursor feedback
  if ((e.shiftKey || el.togDrag.checked) && raycaster.intersectObjects(obstacleMeshes, false).length > 0) {
    renderer.domElement.style.cursor = 'grab';
  } else if (
    robot.topPlateMeshes.length > 0 &&
    raycaster.intersectObjects(robot.topPlateMeshes, false).length > 0
  ) {
    renderer.domElement.style.cursor = 'pointer';
  } else {
    renderer.domElement.style.cursor = 'default';
  }
});

renderer.domElement.addEventListener('pointerup', (e) => {
  if (draggedBox) {
    draggedBox = null;
    controls.enabled = cameraMode !== 'fpv';
    renderer.domElement.style.cursor = 'default';
    return;
  }

  const moveDist = Math.hypot(e.clientX - pointerDownPos.x, e.clientY - pointerDownPos.y);
  if (moveDist < 5 && robot.topPlateMeshes.length > 0) {
    updatePointerNDC(e);
    raycaster.setFromCamera(pointerNDC, camera);
    const hits = raycaster.intersectObjects(robot.topPlateMeshes, false);
    if (hits.length > 0) {
      triggerEstop();
    }
  }
});

// ---------------------------------------------------------------------------
// HUD Event Listeners & Keyboard Driving
// ---------------------------------------------------------------------------
el.hudCollapse.addEventListener('click', () => {
  const target = el.dockRight || el.hud;
  const collapsed = target.classList.toggle('is-collapsed');
  el.hudCollapseIcon.textContent = collapsed ? '+' : '−';
});

el.serialToggle.addEventListener('click', () => {
  const collapsed = el.serialBody.classList.toggle('is-collapsed');
  el.serialChevron.textContent = collapsed ? '▸' : '▾';
});

// Camera presets: free (3D), top (overhead), follow (track robot), fpv (first-person)
const DEFAULT_CAMERA_FOV = 42;
const FPV_CAMERA_FOV = 68;
let cameraMode = 'free';
let prevFollowPos = null;

function updateFpvCamera() {
  const cosYaw = Math.cos(physics.yaw);
  const sinYaw = Math.sin(physics.yaw);
  const camX = physics.x + cosYaw * 0.055;
  const camZ = -physics.y - sinYaw * 0.055;
  camera.position.set(camX, 0.095, camZ);
  camera.lookAt(camX + cosYaw * 0.6, 0.035, camZ - sinYaw * 0.6);
}

function setCameraMode(nextMode) {
  cameraMode = nextMode;
  prevFollowPos = null;
  if (el.camPresets) {
    el.camPresets.querySelectorAll('.cam-btn').forEach((b) => {
      b.classList.toggle('is-active', b.dataset.cam === nextMode);
    });
  }

  const targetFov = nextMode === 'fpv' ? FPV_CAMERA_FOV : DEFAULT_CAMERA_FOV;
  if (camera.fov !== targetFov) {
    camera.fov = targetFov;
    camera.updateProjectionMatrix();
  }
  controls.enabled = nextMode !== 'fpv';

  if (nextMode === 'free') {
    controls.target.set(0, 0.03, 0);
    camera.position.set(0.65, 0.92, 1.05);
    controls.update();
  } else if (nextMode === 'top') {
    controls.target.set(0, 0, 0);
    camera.position.set(0, 2.35, 0.001);
    controls.update();
  } else if (nextMode === 'follow') {
    const rx = physics.x;
    const rz = -physics.y;
    controls.target.set(rx, 0.04, rz);
    camera.position.set(rx - 0.55, 0.65, rz + 0.65);
    prevFollowPos = { x: rx, z: rz };
    controls.update();
  } else if (nextMode === 'fpv') {
    updateFpvCamera();
  }
}

if (el.camPresets) {
  el.camPresets.querySelectorAll('.cam-btn').forEach((btn) => {
    btn.addEventListener('click', () => setCameraMode(btn.dataset.cam));
  });
}

// Collapsible rolling telemetry plot
const plotCtx = el.plotCanvas ? el.plotCanvas.getContext('2d') : null;
const PLOT_MAX_SAMPLES = 200;
const plotUsHistory = [];
const plotVelHistory = [];
let plotSampleAccum = 0;

if (el.plotToggle && el.plotBody) {
  el.plotToggle.addEventListener('click', () => {
    const collapsed = el.plotBody.classList.toggle('is-collapsed');
    if (el.plotChevron) el.plotChevron.textContent = collapsed ? '▸' : '▾';
  });
}

function updatePlot(dt) {
  plotSampleAccum += dt;
  if (plotSampleAccum < 0.05) return; // 20 Hz sampling (~10s window)
  plotSampleAccum = 0;

  const distCm = physics.lastUltrasonic ? physics.lastUltrasonic.distCm : 100;
  const speedCmS = Math.hypot(physics.vx, physics.vy) * 100;
  plotUsHistory.push(Math.min(100, Math.max(0, distCm)));
  plotVelHistory.push(Math.min(40, Math.max(0, speedCmS)));
  if (plotUsHistory.length > PLOT_MAX_SAMPLES) plotUsHistory.shift();
  if (plotVelHistory.length > PLOT_MAX_SAMPLES) plotVelHistory.shift();

  if (!plotCtx || !el.plotBody || el.plotBody.classList.contains('is-collapsed')) return;

  const w = el.plotCanvas.width;
  const h = el.plotCanvas.height;
  plotCtx.clearRect(0, 0, w, h);

  // Subtle horizontal grid lines
  plotCtx.strokeStyle = '#1e2430';
  plotCtx.lineWidth = 1;
  for (let i = 1; i <= 3; i++) {
    const y = Math.round((h * i) / 4) + 0.5;
    plotCtx.beginPath();
    plotCtx.moveTo(0, y);
    plotCtx.lineTo(w, y);
    plotCtx.stroke();
  }

  // 15 cm obstacle stop threshold line (dashed red)
  const stopY = h - (15 / 100) * h;
  plotCtx.save();
  plotCtx.strokeStyle = 'rgba(248, 81, 73, 0.75)';
  plotCtx.setLineDash([4, 3]);
  plotCtx.beginPath();
  plotCtx.moveTo(0, stopY);
  plotCtx.lineTo(w, stopY);
  plotCtx.stroke();
  plotCtx.restore();

  const drawSeries = (data, maxVal, color) => {
    if (data.length < 2) return;
    plotCtx.strokeStyle = color;
    plotCtx.lineWidth = 1.4;
    plotCtx.beginPath();
    for (let i = 0; i < data.length; i++) {
      const x = (i / (PLOT_MAX_SAMPLES - 1)) * w;
      const y = h - (data[i] / maxVal) * (h - 4) - 2;
      if (i === 0) plotCtx.moveTo(x, y);
      else plotCtx.lineTo(x, y);
    }
    plotCtx.stroke();
  };

  drawSeries(plotUsHistory, 100, '#58a6ff');
  drawSeries(plotVelHistory, 40, '#e3b341');
}

el.modeToggle.addEventListener('click', () => {
  setMode(mode === 'standalone' ? 'wokwi' : 'standalone', true);
});

el.sceneSelect.addEventListener('change', () => {
  loadSceneByFile(el.sceneSelect.value);
});

el.resetBtn.addEventListener('click', () => {
  physics.resetRobot();
  if (mode === 'standalone') {
    standalone.handleCommand('RESET');
  } else {
    resetRemoteState();
    dispatchCommand('RESET');
  }
  appendLog('Robot reset to start pose');
});

el.togNoise.addEventListener('change', () => {
  physics.setNoiseEnabled(el.togNoise.checked);
});

// Battery override slider & lock button
const ICON_LOCKED = '<svg width="11" height="11" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"><rect x="3" y="7" width="10" height="7" rx="1"/><path d="M5.5 7V5a2.5 2.5 0 0 1 5 0v2"/></svg>';
const ICON_UNLOCKED = '<svg width="11" height="11" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"><rect x="3" y="7" width="10" height="7" rx="1"/><path d="M5.5 7V5a2.5 2.5 0 0 1 4.8-1"/></svg>';
let battLocked = false;
function updateBattLockUI() {
  el.battLockBtn.innerHTML = battLocked ? ICON_LOCKED : ICON_UNLOCKED;
  el.battLockBtn.title = battLocked ? 'Manual voltage locked (click for auto drain)' : 'Auto drain (click to lock manual voltage)';
  el.battLockBtn.classList.toggle('is-locked', battLocked);
}

el.battSlider.addEventListener('input', () => {
  battLocked = true;
  updateBattLockUI();
  physics.setBatteryOverride(Number(el.battSlider.value));
});

if (el.battDrainSwitch) {
  el.battDrainSwitch.querySelectorAll('.seg-opt').forEach((btn) => {
    btn.addEventListener('click', () => {
      const next = btn.dataset.drain === 'real' ? 'real' : 'demo';
      physics.setDrainMode(next);
      el.battDrainSwitch.querySelectorAll('.seg-opt').forEach((b) => {
        b.classList.toggle('is-active', b.dataset.drain === next);
      });
    });
  });
}

el.battLockBtn.addEventListener('click', () => {
  battLocked = !battLocked;
  updateBattLockUI();
  physics.setBatteryOverride(battLocked ? Number(el.battSlider.value) : null);
});

const doCharge = () => {
  physics.chargeBattery(BATT_FULL);
  el.battSlider.value = BATT_FULL.toFixed(2);
  if (mode === 'wokwi') {
    dispatchCommand('CHARGE');
  } else {
    standalone.handleCommand('CHARGE');
  }
};
el.chargeBtn.addEventListener('click', doCharge);
el.btnChargeQuick.addEventListener('click', doCharge);

if (el.btnStart) el.btnStart.addEventListener('click', () => dispatchCommand('START'));
el.btnPet.addEventListener('click', () => dispatchCommand('PET'));
function triggerEstop() {
  if (mode === 'wokwi') {
    remoteCmdL = 0;
    remoteCmdR = 0;
    remoteState = 'FAULT';
    remoteRgb = [1, 0, 0];
    simConsumedSinceLastT = 0;
    simDebtS = 0;
  }
  dispatchCommand('ESTOP');
}

el.btnEstop.addEventListener('click', triggerEstop);

for (const btn of document.querySelectorAll('.btn-chip[data-cmd]')) {
  btn.addEventListener('click', () => dispatchCommand(btn.dataset.cmd));
}

el.cmdForm.addEventListener('submit', (e) => {
  e.preventDefault();
  const cmd = el.cmdInput.value;
  if (!cmd.trim()) return;
  dispatchCommand(cmd);
  el.cmdInput.value = '';
});

window.addEventListener('keydown', (e) => {
  const tag = document.activeElement?.tagName;
  if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
  unlockAudio();
  if (mode === 'standalone') {
    standalone.setKey(e.code, true);
  }
});

window.addEventListener('keyup', (e) => {
  if (mode === 'standalone') {
    standalone.setKey(e.code, false);
  }
});

window.addEventListener('blur', () => standalone.clearKeys());

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// ---------------------------------------------------------------------------
// Telemetry UI Sync
// ---------------------------------------------------------------------------
function updateTelemetryUI(stateName) {
  const v = physics.battV;
  const pct = Math.round(battPercentFromVoltage(v));
  el.telBattV.textContent = `${v.toFixed(2)} V`;
  el.telBattPct.textContent = `(${pct}%)`;
  if (el.telCurrent) {
    el.telCurrent.textContent = `${Math.round(physics.currentMa)} mA`;
  }
  el.battBar.style.width = `${pct}%`;

  if (v < BATT_CRIT) el.battBar.style.backgroundColor = '#dc2626';
  else if (v < BATT_LOW) el.battBar.style.backgroundColor = '#d97706';
  else el.battBar.style.backgroundColor = '#16a34a';

  if (!battLocked && document.activeElement !== el.battSlider) {
    el.battSlider.value = v.toFixed(2);
  }

  const dist = physics.lastUltrasonic.distCm;
  el.telDist.textContent = `${dist.toFixed(1)} cm`;
  el.telDist.classList.toggle('is-danger', dist < 15.0);

  const [irl, irc, irr] = physics.lastIR.ir;
  el.irL.classList.toggle('is-active', irl === 1);
  el.irC.classList.toggle('is-active', irc === 1);
  el.irR.classList.toggle('is-active', irr === 1);

  const lCm = (physics.vLeft * 100).toFixed(1);
  const rCm = (physics.vRight * 100).toFixed(1);
  el.telWheels.innerHTML = `${lCm} / ${rCm} <small>cm/s</small>`;

  let deg = (physics.yaw * 180) / Math.PI;
  deg = ((deg % 360) + 360) % 360;
  el.telHeading.textContent = `${deg.toFixed(1)}°`;

  const stateClass = `state-${stateName}`;
  el.telState.className = `state-text ${stateClass}`;
  el.telState.textContent = stateName;
  const showBadge = el.togBadge.checked && cameraMode !== 'fpv';
  el.robotBadge.className = `robot-badge ${stateClass}${showBadge ? '' : ' is-hidden'}`;
  el.robotBadgeText.textContent = stateName;
}

// ---------------------------------------------------------------------------
// Main Animation Loop
// ---------------------------------------------------------------------------
let lastTime = performance.now();
let lastUiUpdateMs = 0;
let hasRemoteSimClock = false;
let lastRemoteSimMs = null;
let lastRemoteWallMs = 0;
let simTimeScale = 0.5;
let simConsumedSinceLastT = 0;
let simDebtS = 0;
const MAX_SIM_LOOKAHEAD_S = 0.055;

function stepPhysicsSubdivided(uL, uR, totalDt) {
  let rem = totalDt;
  while (rem > 1e-5) {
    const h = Math.min(0.02, rem);
    physics.step(uL, uR, h);
    rem -= h;
  }
}

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, (now - lastTime) / 1000);
  lastTime = now;

  let activeState;
  let activeRgb;

  if (mode === 'standalone') {
    standalone.step(dt);
    physics.step(standalone.uL, standalone.uR, dt);
    activeState = standalone.state;
    activeRgb = standalone.rgb;

    if (lastStandaloneBeepSeq !== null && standalone.beepSeq !== lastStandaloneBeepSeq) {
      playBeep(standalone.beepType);
    }
    lastStandaloneBeepSeq = standalone.beepSeq;
  } else {
    if (hasRemoteSimClock && (remoteCmdL !== 0 || remoteCmdR !== 0)) {
      const scaledDt = dt * simTimeScale;
      const avail = Math.max(0, MAX_SIM_LOOKAHEAD_S - simConsumedSinceLastT);
      let stepDt = Math.min(scaledDt, avail);
      if (simDebtS > 0) {
        const paid = Math.min(simDebtS, stepDt);
        simDebtS -= paid;
        stepDt -= paid;
      }
      if (stepDt > 0) {
        physics.step(remoteCmdL, remoteCmdR, stepDt);
        simConsumedSinceLastT += stepDt;
      }
    } else {
      physics.step(remoteCmdL, remoteCmdR, dt);
    }
    activeState = remoteState;
    activeRgb = remoteRgb;
  }

  robot.setPose(physics.x, physics.y, physics.yaw);
  robot.setWheelAngles(physics.wheelLeftAngle, physics.wheelRightAngle);
  robot.setTopPlateRGB(activeRgb[0], activeRgb[1], activeRgb[2]);

  if (cameraMode === 'fpv') {
    updateFpvCamera();
  } else {
    if (cameraMode === 'follow') {
      const rx = physics.x;
      const rz = -physics.y;
      if (prevFollowPos) {
        const dx = rx - prevFollowPos.x;
        const dz = rz - prevFollowPos.z;
        camera.position.x += dx;
        camera.position.z += dz;
        controls.target.x += dx;
        controls.target.z += dz;
      }
      prevFollowPos = { x: rx, z: rz };
    }
    controls.update();
  }
  updateOverlays();
  if (now - lastUiUpdateMs >= 80) {
    lastUiUpdateMs = now;
    updateTelemetryUI(activeState);
  }
  updatePlot(dt);

  renderer.render(threeScene, camera);
}

// ---------------------------------------------------------------------------
// Boot Sequence
// ---------------------------------------------------------------------------
async function boot() {
  physics.setNoiseEnabled(el.togNoise.checked);
  updateConnectionUI();
  await Promise.all([
    robot.load('/robot/desk_companion.urdf').then(() => {
      const us = robot.getLinkRobotPosition('ultrasonic_link');
      const irl = robot.getLinkRobotPosition('ir_left_link');
      const irc = robot.getLinkRobotPosition('ir_center_link');
      const irr = robot.getLinkRobotPosition('ir_right_link');
      physics.setSensorOffsets({
        ultrasonic: us,
        irLeft: irl,
        irCenter: irc,
        irRight: irr,
      });
    }),
    initScenes(),
  ]);

  connectWS();
  lastTime = performance.now();
  requestAnimationFrame(animate);
}

boot();
