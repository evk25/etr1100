/**
 * Pure ES module differential-drive physics, virtual sensors, and standalone
 * controller for the ETR1100 Desk Companion robot. Zero DOM dependencies.
 */

export const WHEEL_RADIUS = 0.037;   // meters (74 mm / ~2.9 in diameter)
export const WHEELBASE = 0.116;      // meters
export const ROBOT_RADIUS = 0.075;   // meters
export const V_NOM = 3.7;            // nominal 1S LiPo voltage
export const V_DEADBAND = 1.2;       // motor deadband voltage
export const V_NOM_SPEED = 0.30;     // m/s at 3.7 V
export const BATT_FULL = 4.20;
export const BATT_LOW = 3.50;
export const BATT_CRIT = 3.30;
export const MU_RUBBER = 0.65;        // Rubber tire on smooth desk coefficient of friction
export const GRAVITY = 9.81;          // m/s^2
export const TRACTION_LOAD_SCALE = 0.30; // Effective drive-wheel normal load share (~1.91 m/s^2 max accel at mu=0.65)

export const DEFAULT_SENSOR_OFFSETS = {
  ultrasonic: { x: 0.068, y: 0.0, z: 0.055 },
  irLeft: { x: 0.058, y: 0.018, z: 0.010 },
  irCenter: { x: 0.062, y: 0.0, z: 0.010 },
  irRight: { x: 0.058, y: -0.018, z: 0.010 },
};

const ULTRASONIC_ANGLES_RAD = [
  (-10 * Math.PI) / 180,
  0,
  (10 * Math.PI) / 180,
];

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

export function normalizeAngle(rad) {
  let a = rad;
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

export function battPercentFromVoltage(v) {
  return clamp(((v - BATT_CRIT) / (BATT_FULL - BATT_CRIT)) * 100, 0, 100);
}

/** Box-Muller N(0, 1) sample. */
function randNormal() {
  let u = 0;
  let v = 0;
  while (u === 0) u = Math.random();
  while (v === 0) v = Math.random();
  return Math.sqrt(-2.0 * Math.log(u)) * Math.cos(2.0 * Math.PI * v);
}

/** Closest point on 2D segment AB to point P=(px, py). Returns { cx, cy, distSq }. */
function closestPointOnSegment(px, py, ax, ay, bx, by) {
  const abx = bx - ax;
  const aby = by - ay;
  const lenSq = abx * abx + aby * aby;
  if (lenSq < 1e-12) {
    const dx = px - ax;
    const dy = py - ay;
    return { cx: ax, cy: ay, distSq: dx * dx + dy * dy };
  }
  const t = clamp(((px - ax) * abx + (py - ay) * aby) / lenSq, 0, 1);
  const cx = ax + t * abx;
  const cy = ay + t * aby;
  const dx = px - cx;
  const dy = py - cy;
  return { cx, cy, distSq: dx * dx + dy * dy };
}

/**
 * Ray-segment intersection in 2D.
 * Ray: O + t * D (t >= 0). Segment: A + u * (B - A) (0 <= u <= 1).
 * Returns t or null.
 */
function raySegmentIntersect(ox, oy, dx, dy, ax, ay, bx, by) {
  const sx = bx - ax;
  const sy = by - ay;
  const denom = dx * sy - dy * sx;
  if (Math.abs(denom) < 1e-10) return null;
  const qpx = ax - ox;
  const qpy = ay - oy;
  const t = (qpx * sy - qpy * sx) / denom;
  const u = (qpx * dy - qpy * dx) / denom;
  if (t >= 0 && u >= 0 && u <= 1) return t;
  return null;
}

/**
 * Ray vs oriented bounding box in 2D. Returns distance t >= 0 or null.
 */
function rayOBBIntersect(ox, oy, dx, dy, obs) {
  const yaw = ((obs.yaw_deg || 0) * Math.PI) / 180;
  const c = Math.cos(-yaw);
  const s = Math.sin(-yaw);
  const rx = ox - obs.x;
  const ry = oy - obs.y;
  const lox = rx * c - ry * s;
  const loy = rx * s + ry * c;
  const ldx = dx * c - dy * s;
  const ldy = dx * s + dy * c;

  const hw = (obs.width || 0.1) * 0.5;
  const hd = (obs.depth || 0.1) * 0.5;

  let tmin = -Infinity;
  let tmax = Infinity;

  if (Math.abs(ldx) < 1e-10) {
    if (lox < -hw || lox > hw) return null;
  } else {
    let t1 = (-hw - lox) / ldx;
    let t2 = (hw - lox) / ldx;
    if (t1 > t2) [t1, t2] = [t2, t1];
    tmin = Math.max(tmin, t1);
    tmax = Math.min(tmax, t2);
  }

  if (Math.abs(ldy) < 1e-10) {
    if (loy < -hd || loy > hd) return null;
  } else {
    let t1 = (-hd - loy) / ldy;
    let t2 = (hd - loy) / ldy;
    if (t1 > t2) [t1, t2] = [t2, t1];
    tmin = Math.max(tmin, t1);
    tmax = Math.min(tmax, t2);
  }

  if (tmax < 0 || tmin > tmax) return null;
  return tmin >= 0 ? tmin : tmax >= 0 ? 0 : null;
}

export class RobotPhysics {
  constructor(sceneData = null) {
    this.scene = sceneData || {
      name: 'Empty Arena',
      arena: { width: 1.6, depth: 1.2, wall_height: 0.12 },
      robot_start: { x: 0, y: 0, yaw_deg: 0 },
      walls: [],
      obstacles: [],
      lines: [],
    };

    this.sensorOffsets = {
      ultrasonic: { ...DEFAULT_SENSOR_OFFSETS.ultrasonic },
      irLeft: { ...DEFAULT_SENSOR_OFFSETS.irLeft },
      irCenter: { ...DEFAULT_SENSOR_OFFSETS.irCenter },
      irRight: { ...DEFAULT_SENSOR_OFFSETS.irRight },
    };

    this.noiseEnabled = false;
    this.leftBias = 1.0;
    this.rightBias = 1.0;

    this.battV = 4.2;
    this.battOverride = null; // null = auto discharge; number = locked manual voltage
    this.drainMode = 'demo';  // 'demo' (~0.08 V/s full throttle) | 'real' (~0.0001 V/s, ~2h 1S 1000mAh LiPo)
    this.currentMa = 110.0;   // Live estimated pack current draw (mA)
    this.mu = MU_RUBBER;      // Tire-to-floor friction coefficient
    this.slipRatio = 0.0;     // Instantaneous longitudinal slip ratio [0, 1]

    this.x = 0;
    this.y = 0;
    this.yaw = 0;
    this.vx = 0;
    this.vy = 0;
    this.linearSpeed = 0;
    this.angularSpeed = 0;
    this.vLeft = 0;
    this.vRight = 0;
    this.slipRatio = 0;
    this.wheelLeftAngle = 0;
    this.wheelRightAngle = 0;

    this.lastUltrasonic = { distCm: 400, rays: [] };
    this.lastIR = { ir: [0, 0, 0], positions: [] };

    this.randomizeMotorBias();
    this.resetRobot();
  }

  randomizeMotorBias() {
    // Realistic +/- 4% N20 motor speed mismatch
    this.leftBias = 1.0 + (Math.random() * 0.08 - 0.04);
    this.rightBias = 1.0 + (Math.random() * 0.08 - 0.04);
  }

  setNoiseEnabled(enabled) {
    const prev = this.noiseEnabled;
    this.noiseEnabled = Boolean(enabled);
    if (this.noiseEnabled && !prev) {
      this.randomizeMotorBias();
    }
  }

  setScene(sceneData) {
    this.scene = sceneData;
    this.resetRobot();
  }

  setSensorOffsets(offsets) {
    for (const key of ['ultrasonic', 'irLeft', 'irCenter', 'irRight']) {
      if (offsets && offsets[key]) {
        this.sensorOffsets[key] = { ...offsets[key] };
      }
    }
  }

  setDrainMode(mode) {
    this.drainMode = mode === 'real' ? 'real' : 'demo';
  }

  setBatteryOverride(voltageOrNull) {
    if (voltageOrNull === null || voltageOrNull === undefined) {
      this.battOverride = null;
    } else {
      this.battOverride = clamp(Number(voltageOrNull), 0, 4.5);
      this.battV = this.battOverride;
    }
  }

  chargeBattery(voltage = BATT_FULL) {
    this.battV = clamp(voltage, 0, BATT_FULL);
    if (this.battOverride !== null) {
      this.battOverride = this.battV;
    }
  }

  resetRobot() {
    const start = this.scene?.robot_start || { x: 0, y: 0, yaw_deg: 0 };
    this.x = Number(start.x) || 0;
    this.y = Number(start.y) || 0;
    this.yaw = ((Number(start.yaw_deg) || 0) * Math.PI) / 180;
    this.vx = 0;
    this.vy = 0;
    this.linearSpeed = 0;
    this.angularSpeed = 0;
    this.vLeft = 0;
    this.vRight = 0;
    this.slipRatio = 0;
    this.wheelLeftAngle = 0;
    this.wheelRightAngle = 0;
    this.resolveCollisions();
    this.sampleSensors();
  }

  voltageScale() {
    const v = this.battOverride !== null ? this.battOverride : this.battV;
    return Math.max(0, (v - V_DEADBAND) / (V_NOM - V_DEADBAND));
  }

  /**
   * Advance differential-drive physics by dt seconds with normalized PWM inputs uL, uR in [-1, 1].
   */
  step(uL, uR, dt) {
    const safeDt = clamp(dt, 0, 0.1);
    if (safeDt <= 0) return;

    const lCmd = clamp(Number(uL) || 0, -1, 1);
    const rCmd = clamp(Number(uR) || 0, -1, 1);

    // Battery discharge unless locked via manual override
    if (this.battOverride === null) {
      const rate = this.drainMode === 'real' ? 0.00005 : 0.04;
      const idle = this.drainMode === 'real' ? 0.00002 : 0.0;
      const drain = ((Math.abs(lCmd) + Math.abs(rCmd)) * rate + idle) * safeDt;
      this.battV = clamp(this.battV - drain, 1.0, BATT_FULL);
    } else {
      this.battV = this.battOverride;
    }

    const scale = this.voltageScale();
    let vL = lCmd * V_NOM_SPEED * scale;
    let vR = rCmd * V_NOM_SPEED * scale;

    // Realistic 1S LiPo current estimate: ~110 mA ESP32+sensors idle + ~140 mA per N20 motor at full duty
    let drawMa = 110.0 + (Math.abs(lCmd) + Math.abs(rCmd)) * 140.0 * Math.max(0.3, scale);
    if (this.noiseEnabled) {
      drawMa = Math.max(80.0, drawMa + randNormal() * 4.0);
    }
    this.currentMa = drawMa;

    if (this.noiseEnabled) {
      const lJitter = 1.0 + randNormal() * 0.005;
      const rJitter = 1.0 + randNormal() * 0.005;
      vL *= this.leftBias * lJitter;
      vR *= this.rightBias * rJitter;
    }

    // Rubber-on-desk wheel slippage & traction limit (mu = 0.65 nominal)
    let muEff = this.mu;
    if (this.noiseEnabled) {
      muEff = clamp(this.mu * (1.0 + randNormal() * 0.08), 0.35, 0.90);
    }
    const maxAccel = muEff * GRAVITY * TRACTION_LOAD_SCALE;
    const maxDeltaV = maxAccel * safeDt;
    const vLActual = this.vLeft + clamp(vL - this.vLeft, -maxDeltaV, maxDeltaV);
    const vRActual = this.vRight + clamp(vR - this.vRight, -maxDeltaV, maxDeltaV);

    // Slip ratio measures difference between commanded wheel rim speed and actual ground speed
    const denom = Math.max(0.05, Math.abs(vL) + Math.abs(vR));
    this.slipRatio = clamp((Math.abs(vL - vLActual) + Math.abs(vR - vRActual)) / denom, 0, 1);

    const v = 0.5 * (vLActual + vRActual);
    // Lateral tire scrub during tight pivots reduces yaw rate slightly (~5% at mu=0.65)
    const scrubFactor = 1.0 - 0.14 * (1.0 - muEff);
    const omega = ((vRActual - vLActual) / WHEELBASE) * scrubFactor;

    const prevX = this.x;
    const prevY = this.y;

    if (Math.abs(omega) < 1e-6) {
      this.x += v * Math.cos(this.yaw) * safeDt;
      this.y += v * Math.sin(this.yaw) * safeDt;
    } else {
      const yawNew = this.yaw + omega * safeDt;
      const r = v / omega;
      this.x += r * (Math.sin(yawNew) - Math.sin(this.yaw));
      this.y += r * (-Math.cos(yawNew) + Math.cos(this.yaw));
      this.yaw = normalizeAngle(yawNew);
    }

    // Visual wheel rims spin slightly faster than ground speed during wheelspin
    const vLRim = vLActual + (vL - vLActual) * 0.35;
    const vRRim = vRActual + (vR - vRActual) * 0.35;
    this.wheelLeftAngle += (vLRim * safeDt) / WHEEL_RADIUS;
    this.wheelRightAngle += (vRRim * safeDt) / WHEEL_RADIUS;

    this.resolveCollisions();

    this.vx = (this.x - prevX) / safeDt;
    this.vy = (this.y - prevY) / safeDt;
    this.linearSpeed = Math.hypot(this.vx, this.vy);
    this.angularSpeed = omega;
    this.vLeft = vLActual;
    this.vRight = vRActual;

    this.sampleSensors();
  }

  /**
   * Soft projection out of all scene walls and oriented obstacle boxes so robot slides cleanly.
   */
  resolveCollisions() {
    const walls = this.scene?.walls || [];
    const obstacles = this.scene?.obstacles || [];

    for (let iter = 0; iter < 3; iter++) {
      // 1. Circle vs wall line segments
      for (const wall of walls) {
        if (!wall.start || !wall.end) continue;
        const [ax, ay] = wall.start;
        const [bx, by] = wall.end;
        const { cx, cy, distSq } = closestPointOnSegment(this.x, this.y, ax, ay, bx, by);
        const minDist = ROBOT_RADIUS;
        if (distSq < minDist * minDist) {
          const dist = Math.sqrt(distSq);
          if (dist > 1e-6) {
            const push = minDist - dist;
            this.x += ((this.x - cx) / dist) * push;
            this.y += ((this.y - cy) / dist) * push;
          } else {
            const segDx = bx - ax;
            const segDy = by - ay;
            const segLen = Math.hypot(segDx, segDy) || 1;
            this.x += (-segDy / segLen) * minDist;
            this.y += (segDx / segLen) * minDist;
          }
        }
      }

      // 2. Circle vs oriented obstacle boxes
      for (const obs of obstacles) {
        const yaw = ((obs.yaw_deg || 0) * Math.PI) / 180;
        const c = Math.cos(-yaw);
        const s = Math.sin(-yaw);
        const dx = this.x - obs.x;
        const dy = this.y - obs.y;
        const lx = dx * c - dy * s;
        const ly = dx * s + dy * c;

        const hw = (obs.width || 0.1) * 0.5;
        const hd = (obs.depth || 0.1) * 0.5;
        const cx = clamp(lx, -hw, hw);
        const cy = clamp(ly, -hd, hd);
        const px = lx - cx;
        const py = ly - cy;
        const distSq = px * px + py * py;

        if (distSq < ROBOT_RADIUS * ROBOT_RADIUS) {
          let pushLx = 0;
          let pushLy = 0;
          const dist = Math.sqrt(distSq);
          if (dist > 1e-6) {
            const push = ROBOT_RADIUS - dist;
            pushLx = (px / dist) * push;
            pushLy = (py / dist) * push;
          } else {
            const penX = hw - Math.abs(lx);
            const penY = hd - Math.abs(ly);
            if (penX < penY) {
              pushLx = (lx >= 0 ? 1 : -1) * (penX + ROBOT_RADIUS);
            } else {
              pushLy = (ly >= 0 ? 1 : -1) * (penY + ROBOT_RADIUS);
            }
          }
          const cw = Math.cos(yaw);
          const sw = Math.sin(yaw);
          this.x += pushLx * cw - pushLy * sw;
          this.y += pushLx * sw + pushLy * cw;
        }
      }
    }
  }

  localToWorld(offset) {
    const c = Math.cos(this.yaw);
    const s = Math.sin(this.yaw);
    return {
      x: this.x + offset.x * c - offset.y * s,
      y: this.y + offset.x * s + offset.y * c,
      z: offset.z || 0,
    };
  }

  sampleSensors() {
    this.lastUltrasonic = this.raycastUltrasonic();
    this.lastIR = this.sampleIRLines();
    return {
      distCm: this.lastUltrasonic.distCm,
      ir: this.lastIR.ir,
      battV: this.battV,
    };
  }

  raycastUltrasonic() {
    const origin = this.localToWorld(this.sensorOffsets.ultrasonic);
    const walls = this.scene?.walls || [];
    const obstacles = this.scene?.obstacles || [];
    const maxRangeM = 4.0;

    let minDistM = maxRangeM;
    const rays = [];

    for (const relAngle of ULTRASONIC_ANGLES_RAD) {
      const ang = this.yaw + relAngle;
      const dx = Math.cos(ang);
      const dy = Math.sin(ang);

      let bestT = maxRangeM;
      let hit = false;

      for (const wall of walls) {
        if (!wall.start || !wall.end) continue;
        const t = raySegmentIntersect(
          origin.x,
          origin.y,
          dx,
          dy,
          wall.start[0],
          wall.start[1],
          wall.end[0],
          wall.end[1]
        );
        if (t !== null && t < bestT) {
          bestT = t;
          hit = true;
        }
      }

      for (const obs of obstacles) {
        if (obs.height !== undefined && origin.z > obs.height + 0.025) continue;
        const t = rayOBBIntersect(origin.x, origin.y, dx, dy, obs);
        if (t !== null && t < bestT) {
          bestT = t;
          hit = true;
        }
      }

      if (bestT < minDistM) {
        minDistM = bestT;
      }

      rays.push({
        angleRad: ang,
        hitDistM: bestT,
        hitX: origin.x + dx * bestT,
        hitY: origin.y + dy * bestT,
        hit,
      });
    }

    let distCm = minDistM * 100.0;
    if (this.noiseEnabled) {
      // 3% chance of ultrasonic echo dropout (timeout -> max range 400 cm)
      if (Math.random() < 0.03) {
        distCm = 400.0;
      } else {
        distCm += randNormal() * 0.8;
      }
    }
    distCm = clamp(distCm, 2.0, 400.0);

    return {
      origin,
      distCm,
      rays,
    };
  }

  sampleIRLines() {
    const lines = this.scene?.lines || [];
    const offsets = [
      this.sensorOffsets.irLeft,
      this.sensorOffsets.irCenter,
      this.sensorOffsets.irRight,
    ];

    const ir = [0, 0, 0];
    const positions = [];

    for (let i = 0; i < 3; i++) {
      const p = this.localToWorld(offsets[i]);
      let sx = p.x;
      let sy = p.y;

      if (this.noiseEnabled) {
        sx += randNormal() * 0.0015;
        sy += randNormal() * 0.0015;
      }

      let detected = 0;
      for (const line of lines) {
        const pts = line.points;
        if (!pts || pts.length < 2) continue;
        const halfW = (line.width || 0.025) * 0.5;
        const halfWSq = halfW * halfW;

        const segCount = line.closed ? pts.length : pts.length - 1;
        for (let k = 0; k < segCount; k++) {
          const a = pts[k];
          const b = pts[(k + 1) % pts.length];
          const { distSq } = closestPointOnSegment(sx, sy, a[0], a[1], b[0], b[1]);
          if (distSq <= halfWSq) {
            detected = 1;
            break;
          }
        }
        if (detected) break;
      }

      // 2% chance per channel of momentary IR reflectance dropout (glare/bounce -> 0)
      if (this.noiseEnabled && detected === 1 && Math.random() < 0.02) {
        detected = 0;
      }

      ir[i] = detected;
      positions.push({ x: p.x, y: p.y, z: p.z, onLine: detected === 1 });
    }

    return { ir, positions };
  }
}

/**
 * Built-in standalone firmware-like controller so the visualizer is fully
 * interactive without Wokwi connected.
 */
export class StandaloneController {
  constructor(physics) {
    this.physics = physics;
    this.state = 'READY';
    this.rgb = [0, 1, 0];
    this.estopLatched = false;
    this.beepSeq = 0;
    this.beepType = 'default';
    this.uL = 0;
    this.uR = 0;

    this.keys = new Set();
    this.lastLineDir = -1;
    this.petTimer = 0;
    this.faultTimer = 0;
    this.obstacleHoldTimer = 0;
    this.turnRemainingRad = 0;
    this.turnSign = 1;
    this.forwardTimer = 0;
    this.roamPhase = 'DRIVE';
    this.roamTimer = 0;
  }

  beep(type = 'default') {
    this.beepType = type;
    this.beepSeq += 1;
  }

  setKey(code, pressed) {
    if (pressed) this.keys.add(code);
    else this.keys.delete(code);
  }

  clearKeys() {
    this.keys.clear();
  }

  isDrivingByKeyboard() {
    return (
      this.keys.has('KeyW') ||
      this.keys.has('ArrowUp') ||
      this.keys.has('KeyS') ||
      this.keys.has('ArrowDown') ||
      this.keys.has('KeyA') ||
      this.keys.has('ArrowLeft') ||
      this.keys.has('KeyD') ||
      this.keys.has('ArrowRight')
    );
  }

  handleCommand(rawCmd) {
    const trimmed = String(rawCmd || '').trim();
    if (!trimmed) return 'Ignored empty command';
    const parts = trimmed.split(/\s+/);
    const cmd = parts[0].toUpperCase();
    const arg = parts[1] !== undefined ? Number(parts[1]) : NaN;

    if (cmd === 'ESTOP') {
      this.uL = 0;
      this.uR = 0;
      this.estopLatched = true;
      this.state = 'FAULT';
      this.rgb = [1, 0, 0];
      this.turnRemainingRad = 0;
      this.forwardTimer = 0;
      this.beep('error');
      return 'E-STOP LATCHED (click Reset or send RESET)';
    }

    if (cmd === 'RESET') {
      this.estopLatched = false;
      this.uL = 0;
      this.uR = 0;
      this.state = 'READY';
      this.rgb = [0, 1, 0];
      this.turnRemainingRad = 0;
      this.forwardTimer = 0;
      this.beep();
      return 'E-STOP reset -> READY';
    }

    if (this.estopLatched && cmd !== 'CHARGE') {
      this.uL = 0;
      this.uR = 0;
      this.state = 'FAULT';
      this.rgb = [1, 0, 0];
      this.beep('error');
      return 'Blocked: E-STOP active (send RESET to clear)';
    }

    if (cmd === 'STOP') {
      this.uL = 0;
      this.uR = 0;
      this.state = 'READY';
      this.rgb = [0, 1, 0];
      this.turnRemainingRad = 0;
      this.forwardTimer = 0;
      return 'Stopped -> READY';
    }

    if (cmd === 'CHARGE') {
      this.physics.chargeBattery(4.2);
      this.beep();
      this.state = 'READY';
      this.rgb = [0, 1, 0];
      return 'Battery charged to 4.20 V';
    }

    if (cmd === 'PET' || cmd === 'TOUCH') {
      this.state = 'PET';
      this.rgb = [0, 0, 1];
      this.petTimer = 1.5;
      this.uL = 0;
      this.uR = 0;
      this.beep('pet');
      return 'PET triggered (blue flash + beep)';
    }

    if (cmd === 'TURN' || cmd === 'TEST_TURN') {
      const deg = Number.isFinite(arg) ? arg : 90;
      this.turnSign = deg >= 0 ? 1 : -1;
      this.turnRemainingRad = (Math.abs(deg) * Math.PI) / 180;
      this.state = 'TURN';
      this.rgb = [1, 1, 0];
      return `Turning ${deg} deg`;
    }

    if (cmd === 'FORWARD') {
      if (this.physics.lastUltrasonic.distCm < 15.0 || this.obstacleHoldTimer > 0) {
        this.uL = 0;
        this.uR = 0;
        this.state = 'FAULT';
        this.rgb = [1, 0, 0];
        this.faultTimer = 1.0;
        this.beep('error');
        return 'Blocked: obstacle detected (< 15 cm)';
      }
      const ms = Number.isFinite(arg) && arg > 0 ? arg : 3000;
      this.forwardTimer = ms / 1000;
      this.state = 'FORWARD';
      this.rgb = [1, 1, 0];
      return `Driving forward (${ms} ms)`;
    }

    if (cmd === 'LINEFOLLOW' || cmd === 'LINE') {
      this.state = 'LINEFOLLOW';
      this.rgb = [1, 1, 0];
      return 'Line follow started';
    }

    if (cmd === 'ROAM' || cmd === 'START') {
      this.state = 'ROAM';
      this.roamPhase = 'DRIVE';
      this.roamTimer = 0;
      this.rgb = [1, 1, 0];
      this.beep();
      return 'Program started (ROAM)';
    }

    return `Unknown standalone cmd: ${trimmed}`;
  }

  step(dt) {
    const safeDt = clamp(dt, 0, 0.1);
    const distCm = this.physics.lastUltrasonic.distCm;
    const [irL, irC, irR] = this.physics.lastIR.ir;

    if (distCm < 15.0) {
      this.obstacleHoldTimer = 0.12;
    } else {
      this.obstacleHoldTimer = Math.max(0, this.obstacleHoldTimer - safeDt);
    }
    const obstacleDetected = distCm < 15.0 || this.obstacleHoldTimer > 0;

    if (this.estopLatched) {
      this.uL = 0;
      this.uR = 0;
      this.state = 'FAULT';
      this.rgb = [1, 0, 0];
      return;
    }

    // Low battery fault (matches main.py LOW_BATTERY_V = 3.50 V)
    if (this.physics.battV < BATT_LOW) {
      this.uL = 0;
      this.uR = 0;
      if (this.state !== 'FAULT') {
        this.beep('error');
      }
      this.state = 'FAULT';
      this.rgb = [1, 0, 0];
      return;
    }

    // Keyboard override takes priority for immediate sandbox driving
    if (this.isDrivingByKeyboard()) {
      const fwd =
        (this.keys.has('KeyW') || this.keys.has('ArrowUp') ? 1 : 0) -
        (this.keys.has('KeyS') || this.keys.has('ArrowDown') ? 1 : 0);
      const turn =
        (this.keys.has('KeyA') || this.keys.has('ArrowLeft') ? 1 : 0) -
        (this.keys.has('KeyD') || this.keys.has('ArrowRight') ? 1 : 0);

      const obstacleBlocked = fwd > 0 && obstacleDetected;
      const effectiveFwd = obstacleBlocked ? 0 : fwd;

      this.uL = clamp(effectiveFwd * 0.78 - turn * 0.55, -1, 1);
      this.uR = clamp(effectiveFwd * 0.78 + turn * 0.55, -1, 1);
      if (obstacleBlocked && turn === 0) {
        if (this.state !== 'FAULT') {
          this.beep('error');
        }
        this.state = 'FAULT';
        this.rgb = [1, 0, 0];
      } else {
        this.state = effectiveFwd !== 0 ? 'FORWARD' : 'TURN';
        this.rgb = obstacleBlocked ? [1, 0, 0] : [1, 1, 0];
      }
      return;
    }

    if (this.state === 'PET') {
      this.uL = 0;
      this.uR = 0;
      this.rgb = [0, 0, 1];
      this.petTimer -= safeDt;
      if (this.petTimer <= 0) {
        this.state = 'READY';
        this.rgb = [0, 1, 0];
      }
      return;
    }

    if (this.state === 'FAULT') {
      this.uL = 0;
      this.uR = 0;
      this.rgb = [1, 0, 0];
      this.faultTimer -= safeDt;
      if (this.faultTimer <= 0) {
        this.state = 'READY';
        this.rgb = [0, 1, 0];
      }
      return;
    }

    if (this.state === 'TURN') {
      const pwm = 0.41;
      // Match main.py convention: positive deg = CW (right: left forward, right reverse)
      this.uL = this.turnSign * pwm;
      this.uR = -this.turnSign * pwm;
      const estOmega = Math.abs(this.physics.angularSpeed);
      this.turnRemainingRad -= estOmega * safeDt;
      if (this.turnRemainingRad <= 0.02) {
        this.uL = 0;
        this.uR = 0;
        this.state = 'READY';
        this.rgb = [0, 1, 0];
        this.beep();
      }
      return;
    }

    if (this.state === 'FORWARD') {
      if (obstacleDetected) {
        this.uL = 0;
        this.uR = 0;
        this.state = 'FAULT';
        this.rgb = [1, 0, 0];
        this.faultTimer = 1.0;
        this.beep('error');
        return;
      }
      this.uL = 0.7;
      this.uR = 0.7;
      this.forwardTimer -= safeDt;
      if (this.forwardTimer <= 0) {
        this.uL = 0;
        this.uR = 0;
        this.state = 'READY';
        this.rgb = [0, 1, 0];
        this.beep();
      }
      return;
    }

    if (this.state === 'LINEFOLLOW') {
      if (obstacleDetected) {
        this.uL = 0;
        this.uR = 0;
        this.state = 'FAULT';
        this.rgb = [1, 0, 0];
        this.faultTimer = 1.0;
        this.beep('error');
        return;
      }

      const pattern = (irL << 2) | (irC << 1) | irR;
      const base = 0.48;
      switch (pattern) {
        case 0b010: // centered
          this.uL = base;
          this.uR = base;
          break;
        case 0b110: // drifting right -> gentle left
          this.uL = base * 0.50;
          this.uR = base;
          this.lastLineDir = -1;
          break;
        case 0b100: // far right -> pivot left without reverse overshoot
          this.uL = base * 0.05;
          this.uR = base;
          this.lastLineDir = -1;
          break;
        case 0b011: // drifting left -> gentle right
          this.uL = base;
          this.uR = base * 0.50;
          this.lastLineDir = 1;
          break;
        case 0b001: // far left -> pivot right without reverse overshoot
          this.uL = base;
          this.uR = base * 0.05;
          this.lastLineDir = 1;
          break;
        case 0b111: // intersection / wide tape
          this.uL = base * 0.65;
          this.uR = base * 0.65;
          break;
        default: // 000 or 101 -> gentle search spin toward last seen edge
          if (this.lastLineDir < 0) {
            this.uL = -base * 0.45;
            this.uR = base * 0.55;
          } else {
            this.uL = base * 0.55;
            this.uR = -base * 0.45;
          }
          break;
      }
      return;
    }

    if (this.state === 'ROAM') {
      if (this.roamPhase === 'DRIVE') {
        if (distCm < 24.0) {
          this.roamPhase = 'BACKUP';
          this.roamTimer = 0.35;
          this.beep();
        } else {
          this.uL = 0.65;
          this.uR = 0.65;
        }
      } else if (this.roamPhase === 'BACKUP') {
        this.uL = -0.45;
        this.uR = -0.45;
        this.roamTimer -= safeDt;
        if (this.roamTimer <= 0) {
          this.roamPhase = 'TURN';
          this.roamTimer = 0.45 + Math.random() * 0.35;
          this.turnSign = Math.random() < 0.5 ? 1 : -1;
        }
      } else if (this.roamPhase === 'TURN') {
        this.uL = -0.52 * this.turnSign;
        this.uR = 0.52 * this.turnSign;
        this.roamTimer -= safeDt;
        if (this.roamTimer <= 0) {
          this.roamPhase = 'DRIVE';
        }
      }
      return;
    }

    // READY idle
    this.uL = 0;
    this.uR = 0;
    this.rgb = [0, 1, 0];
  }
}
