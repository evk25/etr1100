import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

function parseVec3(str, fallback = [0, 0, 0]) {
  if (!str) return fallback;
  const parts = str.trim().split(/\s+/).map(Number);
  if (parts.length < 3 || parts.some(Number.isNaN)) return fallback;
  return [parts[0], parts[1], parts[2]];
}

function parseOrigin(el) {
  if (!el) return { xyz: [0, 0, 0], rpy: [0, 0, 0] };
  return {
    xyz: parseVec3(el.getAttribute('xyz'), [0, 0, 0]),
    rpy: parseVec3(el.getAttribute('rpy'), [0, 0, 0]),
  };
}

function applyOrigin(obj, origin) {
  obj.position.set(origin.xyz[0], origin.xyz[1], origin.xyz[2]);
  // URDF rpy = roll (X), pitch (Y), yaw (Z) -> intrinsic ZYX
  const euler = new THREE.Euler(origin.rpy[0], origin.rpy[1], origin.rpy[2], 'ZYX');
  obj.quaternion.setFromEuler(euler);
}

function parseColorRgba(str) {
  if (!str) return null;
  const parts = str.trim().split(/\s+/).map(Number);
  if (parts.length < 3 || parts.some(Number.isNaN)) return null;
  return {
    r: parts[0],
    g: parts[1],
    b: parts[2],
    a: parts.length >= 4 && !Number.isNaN(parts[3]) ? parts[3] : 1.0,
  };
}

/**
 * Minimalist URDF + STL loader for Three.js.
 * Converts ROS Z-up (X forward, Y left, Z up) to Three.js Y-up via
 * urdfRoot.rotation.x = -Math.PI / 2.
 */
export class URDFRobot {
  constructor() {
    this.root = new THREE.Group();
    this.root.name = 'robot_world_root';

    this.urdfRoot = new THREE.Group();
    this.urdfRoot.name = 'robot_ros_zup_root';
    this.urdfRoot.rotation.x = -Math.PI / 2;
    this.root.add(this.urdfRoot);

    this.links = new Map();
    this.joints = new Map();
    this.materials = new Map();

    this.topPlateMesh = null;
    this.topPlateMeshes = [];
    this.topPlateMaterial = null;
    this.topPlateLight = null;
    this._lastRgbKey = '';
    this._tmpColorA = new THREE.Color();
    this._tmpColorB = new THREE.Color(0xffffff);

    this.stlLoader = new STLLoader();
  }

  async load(urdfUrl = '/robot/desk_companion.urdf') {
    const baseDir = urdfUrl.slice(0, urdfUrl.lastIndexOf('/') + 1) || '/robot/';

    let xmlText = null;
    try {
      const res = await fetch(urdfUrl);
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      xmlText = await res.text();
    } catch (err) {
      console.warn(`Failed to fetch URDF (${urdfUrl}), building fallback model:`, err);
      this._buildFallbackModel();
      return this;
    }

    const parser = new DOMParser();
    const doc = parser.parseFromString(xmlText, 'application/xml');
    const parseErr = doc.querySelector('parsererror');
    if (parseErr) {
      console.warn('URDF XML parse error, building fallback model:', parseErr.textContent);
      this._buildFallbackModel();
      return this;
    }

    const robotEl = doc.querySelector('robot');
    if (!robotEl) {
      this._buildFallbackModel();
      return this;
    }

    // 1. Top-level material definitions
    for (const matEl of robotEl.children) {
      if (matEl.tagName !== 'material') continue;
      const name = matEl.getAttribute('name');
      const colorEl = matEl.querySelector('color');
      const rgba = parseColorRgba(colorEl?.getAttribute('rgba'));
      if (name && rgba) {
        this.materials.set(name, rgba);
      }
    }

    // 2. Build link groups
    const pendingMeshLoads = [];
    const linkElements = Array.from(robotEl.children).filter((el) => el.tagName === 'link');
    for (const linkEl of linkElements) {
      const linkName = linkEl.getAttribute('name');
      if (!linkName) continue;
      const linkGroup = new THREE.Group();
      linkGroup.name = linkName;
      this.links.set(linkName, linkGroup);

      const visuals = Array.from(linkEl.children).filter((el) => el.tagName === 'visual');
      for (const visEl of visuals) {
        const origin = parseOrigin(visEl.querySelector('origin'));
        const visGroup = new THREE.Group();
        applyOrigin(visGroup, origin);

        const mat = this._resolveMaterial(visEl.querySelector('material'), linkName);
        const geomEl = visEl.querySelector('geometry');
        if (!geomEl) continue;

        const meshChild = geomEl.querySelector('mesh');
        if (meshChild) {
          const filename = meshChild.getAttribute('filename') || '';
          const scale = parseVec3(meshChild.getAttribute('scale'), [1, 1, 1]);
          const cleanPath = filename.replace(/^package:\/\/[^/]+\//, '').replace(/^\/+/, '');
          const meshUrl = cleanPath.startsWith('http') ? cleanPath : `${baseDir}${cleanPath}`;
          const loadPromise = this._loadSTL(meshUrl, scale, mat, linkName).then((mesh) => {
            if (mesh) {
              visGroup.add(mesh);
              this._registerIfTopPlate(linkName, mesh);
            }
          });
          pendingMeshLoads.push(loadPromise);
        } else {
          const primMesh = this._createPrimitiveMesh(geomEl, mat, linkName);
          if (primMesh) {
            visGroup.add(primMesh);
            this._registerIfTopPlate(linkName, primMesh);
          }
        }

        linkGroup.add(visGroup);
      }
    }

    // 3. Connect joints -> tree hierarchy
    const childLinks = new Set();
    const jointElements = Array.from(robotEl.children).filter((el) => el.tagName === 'joint');
    for (const jointEl of jointElements) {
      const jointName = jointEl.getAttribute('name');
      const jointType = jointEl.getAttribute('type') || 'fixed';
      const parentName = jointEl.querySelector('parent')?.getAttribute('link');
      const childName = jointEl.querySelector('child')?.getAttribute('link');
      if (!jointName || !parentName || !childName) continue;

      const parentGroup = this.links.get(parentName);
      const childGroup = this.links.get(childName);
      if (!parentGroup || !childGroup) continue;

      const origin = parseOrigin(jointEl.querySelector('origin'));
      const axisArr = parseVec3(jointEl.querySelector('axis')?.getAttribute('xyz'), [0, 0, 1]);
      const axis = new THREE.Vector3(axisArr[0], axisArr[1], axisArr[2]);
      if (axis.lengthSq() < 1e-8) axis.set(0, 0, 1);
      else axis.normalize();

      const originGroup = new THREE.Group();
      originGroup.name = `${jointName}_origin`;
      applyOrigin(originGroup, origin);

      const motionGroup = new THREE.Group();
      motionGroup.name = `${jointName}_motion`;

      originGroup.add(motionGroup);
      motionGroup.add(childGroup);
      parentGroup.add(originGroup);

      childLinks.add(childName);
      this.joints.set(jointName, {
        name: jointName,
        type: jointType,
        originGroup,
        motionGroup,
        axis,
      });
    }

    // 4. Attach root link(s) to urdfRoot
    for (const [linkName, linkGroup] of this.links.entries()) {
      if (!childLinks.has(linkName)) {
        this.urdfRoot.add(linkGroup);
      }
    }

    await Promise.all(pendingMeshLoads);

    // Attach subtle top-plate point light glow
    this._setupTopPlateGlow();
    this.setTopPlateRGB(0, 1, 0);
    return this;
  }

  _resolveMaterial(matEl, linkName) {
    if (linkName === 'top_plate_link') {
      if (!this.topPlateMaterial) {
        this.topPlateMaterial = new THREE.MeshPhysicalMaterial({
          color: 0xe2e8f0,
          emissive: new THREE.Color(0x00ff66),
          emissiveIntensity: 0.35,
          roughness: 0.22,
          metalness: 0.05,
          transmission: 0.18,
          transparent: true,
          opacity: 0.84,
        });
      }
      return this.topPlateMaterial;
    }

    let rgba = null;
    if (matEl) {
      const inlineColor = matEl.querySelector('color');
      rgba = parseColorRgba(inlineColor?.getAttribute('rgba'));
      if (!rgba) {
        const refName = matEl.getAttribute('name');
        if (refName && this.materials.has(refName)) {
          rgba = this.materials.get(refName);
        }
      }
    }

    if (!rgba) {
      rgba = { r: 0.86, g: 0.88, b: 0.91, a: 1.0 };
    }

    const color = new THREE.Color(rgba.r, rgba.g, rgba.b);
    const isWheel = linkName.includes('wheel');
    return new THREE.MeshStandardMaterial({
      color,
      roughness: isWheel ? 0.72 : 0.45,
      metalness: isWheel ? 0.08 : 0.12,
      transparent: rgba.a < 0.99,
      opacity: rgba.a,
    });
  }

  _createPrimitiveMesh(geomEl, material, linkName) {
    let geometry = null;
    let isCylinder = false;

    const boxEl = geomEl.querySelector('box');
    const cylEl = geomEl.querySelector('cylinder');
    const sphEl = geomEl.querySelector('sphere');

    if (boxEl) {
      const [sx, sy, sz] = parseVec3(boxEl.getAttribute('size'), [0.05, 0.05, 0.05]);
      geometry = new THREE.BoxGeometry(sx, sy, sz);
    } else if (cylEl) {
      const r = Number(cylEl.getAttribute('radius')) || 0.03;
      const l = Number(cylEl.getAttribute('length')) || 0.02;
      geometry = new THREE.CylinderGeometry(r, r, l, 36);
      isCylinder = true;
    } else if (sphEl) {
      const r = Number(sphEl.getAttribute('radius')) || 0.02;
      geometry = new THREE.SphereGeometry(r, 24, 18);
    }

    if (!geometry) return null;

    const mesh = new THREE.Mesh(geometry, material);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.name = `${linkName}_mesh`;

    // Three.js CylinderGeometry is Y-aligned; URDF cylinder is Z-aligned.
    if (isCylinder) {
      mesh.rotation.x = Math.PI / 2;
    }
    return mesh;
  }

  async _loadSTL(url, scale, material, linkName) {
    try {
      const geometry = await this.stlLoader.loadAsync(url);
      geometry.computeVertexNormals();
      const mesh = new THREE.Mesh(geometry, material);
      mesh.scale.set(scale[0], scale[1], scale[2]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.name = `${linkName}_stl`;
      return mesh;
    } catch (err) {
      console.warn(`Failed to load STL ${url}:`, err);
      return null;
    }
  }

  _registerIfTopPlate(linkName, mesh) {
    if (linkName !== 'top_plate_link') return;
    mesh.userData.isTopPlate = true;
    this.topPlateMeshes.push(mesh);
    if (!this.topPlateMesh) {
      this.topPlateMesh = mesh;
    }
  }

  _setupTopPlateGlow() {
    // Emissive material on top_plate_link handles status glow without an expensive dynamic PointLight pass.
    this.topPlateLight = null;
  }

  _buildFallbackModel() {
    const base = new THREE.Group();
    base.name = 'base_link';
    this.links.set('base_link', base);
    this.urdfRoot.add(base);

    const chassisMat = new THREE.MeshStandardMaterial({
      color: 0xf1f5f9,
      roughness: 0.45,
      metalness: 0.1,
    });
    const chassis = new THREE.Mesh(new THREE.CylinderGeometry(0.072, 0.072, 0.045, 36), chassisMat);
    chassis.rotation.x = Math.PI / 2;
    chassis.position.set(0, 0, 0.035);
    chassis.castShadow = true;
    chassis.receiveShadow = true;
    base.add(chassis);

    // Top plate
    const topLink = new THREE.Group();
    topLink.name = 'top_plate_link';
    topLink.position.set(0, 0, 0.068);
    this.links.set('top_plate_link', topLink);
    base.add(topLink);

    const topMat = this._resolveMaterial(null, 'top_plate_link');
    const topPlate = new THREE.Mesh(new THREE.CylinderGeometry(0.066, 0.068, 0.012, 36), topMat);
    topPlate.rotation.x = Math.PI / 2;
    topPlate.castShadow = true;
    topLink.add(topPlate);
    this._registerIfTopPlate('top_plate_link', topPlate);

    // Wheels
    const wheelMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.72 });
    for (const [side, yOff] of [
      ['left', 0.058],
      ['right', -0.058],
    ]) {
      const originGroup = new THREE.Group();
      originGroup.position.set(0, yOff, 0.037);
      const motionGroup = new THREE.Group();
      const linkGroup = new THREE.Group();
      linkGroup.name = `${side}_wheel_link`;

      const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.037, 0.037, 0.014, 32), wheelMat);
      wheel.castShadow = true;
      linkGroup.add(wheel);

      originGroup.add(motionGroup);
      motionGroup.add(linkGroup);
      base.add(originGroup);

      this.links.set(linkGroup.name, linkGroup);
      this.joints.set(`${side}_wheel_joint`, {
        name: `${side}_wheel_joint`,
        type: 'continuous',
        originGroup,
        motionGroup,
        axis: new THREE.Vector3(0, 1, 0),
      });
    }

    // Sensor links
    const addLink = (name, xyz) => {
      const g = new THREE.Group();
      g.name = name;
      g.position.set(xyz[0], xyz[1], xyz[2]);
      base.add(g);
      this.links.set(name, g);
    };
    addLink('ultrasonic_link', [0.068, 0, 0.055]);
    addLink('ir_left_link', [0.058, 0.018, 0.01]);
    addLink('ir_center_link', [0.062, 0.0, 0.01]);
    addLink('ir_right_link', [0.058, -0.018, 0.01]);

    this._setupTopPlateGlow();
    this.setTopPlateRGB(0, 1, 0);
  }

  /**
   * Place robot in ROS arena coordinates (x, y meters, yaw radians).
   */
  setPose(x, y, yaw) {
    this.root.position.set(x, 0, -y);
    this.root.rotation.y = yaw;
  }

  /**
   * Rotate continuous wheel joints.
   */
  setWheelAngles(leftRad, rightRad) {
    const left = this.joints.get('left_wheel_joint');
    if (left) {
      left.motionGroup.quaternion.setFromAxisAngle(left.axis, leftRad);
    }
    const right = this.joints.get('right_wheel_joint');
    if (right) {
      right.motionGroup.quaternion.setFromAxisAngle(right.axis, rightRad);
    }
  }

  /**
   * Update translucent top plate color & glow (r, g, b in [0, 1]).
   */
  setTopPlateRGB(r, g, b) {
    const norm = (v) => (v > 1 ? Math.min(1, v / 255) : Math.max(0, v));
    const nr = norm(r);
    const ng = norm(g);
    const nb = norm(b);
    const key = `${nr.toFixed(2)},${ng.toFixed(2)},${nb.toFixed(2)}`;
    if (key === this._lastRgbKey) return;
    this._lastRgbKey = key;
    const isLit = nr + ng + nb > 0.05;

    if (this.topPlateMaterial) {
      if (isLit) {
        this._tmpColorA.setRGB(nr, ng, nb);
        this.topPlateMaterial.color.copy(this._tmpColorA).lerp(this._tmpColorB, 0.45);
        this.topPlateMaterial.emissive.copy(this._tmpColorA);
        this.topPlateMaterial.emissiveIntensity = 0.65;
      } else {
        this.topPlateMaterial.color.setHex(0xe2e8f0);
        this.topPlateMaterial.emissive.setHex(0x000000);
        this.topPlateMaterial.emissiveIntensity = 0.0;
      }
    }
  }

  /**
   * Get link world position in Three.js Y-up coordinates.
   * Pass updateMatrix=false if root.updateMatrixWorld(true) was already called this frame.
   */
  getLinkWorldPosition(linkName, outVec = new THREE.Vector3(), updateMatrix = true) {
    const link = this.links.get(linkName);
    if (!link) return null;
    if (updateMatrix) this.root.updateMatrixWorld(true);
    return link.getWorldPosition(outVec);
  }

  /**
   * Get link position in the robot's local ROS Z-up frame (X forward, Y left, Z up).
   */
  getLinkRobotPosition(linkName) {
    const link = this.links.get(linkName);
    if (!link) return null;
    this.urdfRoot.updateMatrixWorld(true);
    const worldPos = new THREE.Vector3();
    link.getWorldPosition(worldPos);
    const localPos = this.urdfRoot.worldToLocal(worldPos);
    return { x: localPos.x, y: localPos.y, z: localPos.z };
  }
}
