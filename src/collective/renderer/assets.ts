import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import type { PartSnapshot, RobotRole, RobotSnapshot, Vec3 } from '../types.ts';
import type { MaterialLibrary } from './materials.ts';

export interface PartVisualHandle {
  root: THREE.Group;
  doorLeafPivot?: THREE.Group;
  lightLensMat?: THREE.MeshStandardMaterial;
  pointLight?: THREE.PointLight;
  fanBlade?: THREE.Group;
  statusLedMat?: THREE.MeshStandardMaterial;
  primaryMeshes: THREE.Mesh[];
}

export interface RobotVisualHandle {
  root: THREE.Group;
  role: RobotRole;
  turret: THREE.Group;
  boomPivot: THREE.Group;
  stickPivot?: THREE.Group;
  arm2Boom?: THREE.Group;
  arm2Stick?: THREE.Group;
  hoistCable?: THREE.Mesh;
  hookGroup?: THREE.Group;
  outriggers: THREE.Mesh[];
  beaconMat: THREE.MeshStandardMaterial;
  lidarHead?: THREE.Group;
  laserLine: THREE.Line;
  screedBar?: THREE.Group;
}

function tagPickable(obj: THREE.Object3D, pickKind: 'ROBOT' | 'PART', id: string): void {
  obj.traverse((child) => {
    child.userData.pickKind = pickKind;
    child.userData.pickId = id;
  });
}

function enableShadows(obj: THREE.Object3D, cast = true, receive = true): void {
  obj.traverse((c) => {
    if ((c as THREE.Mesh).isMesh) {
      c.castShadow = cast;
      c.receiveShadow = receive;
    }
  });
}

/** Build detailed physical 3D mesh for any construction part or complex architectural assembly */
export function buildPartVisual(part: PartSnapshot, mats: MaterialLibrary): PartVisualHandle {
  const root = new THREE.Group();
  const primaryMeshes: THREE.Mesh[] = [];
  const baseMat = mats.get(part.material);
  let doorLeafPivot: THREE.Group | undefined;
  let lightLensMat: THREE.MeshStandardMaterial | undefined;
  let pointLight: THREE.PointLight | undefined;
  let fanBlade: THREE.Group | undefined;
  let statusLedMat: THREE.MeshStandardMaterial | undefined;

  const { x: sx, y: sy, z: sz } = part.size;

  if (part.kind === 'BOX') {
    const bevel = Math.min(0.012, sx * 0.14, sy * 0.14, sz * 0.14);
    const geo = new RoundedBoxGeometry(sx, sy, sz, 2, Math.max(0.002, bevel));
    const mesh = new THREE.Mesh(geo, baseMat);
    root.add(mesh);
    primaryMeshes.push(mesh);
  } else if (part.kind === 'CYLINDER') {
    const geo = new THREE.CylinderGeometry(sx, sx, sy, 18);
    const mesh = new THREE.Mesh(geo, baseMat);
    root.add(mesh);
    primaryMeshes.push(mesh);
  } else if (part.kind === 'TUBE_PATH' && part.path && part.path.length >= 2) {
    // Build crisp mitered/curved industrial pipe & conduit segments relative to part.pos!
    const rad = part.radius ?? 0.025;
    const localPts = part.path.map(
      (pt) => new THREE.Vector3(pt.x - part.pos.x, pt.y - part.pos.y, pt.z - part.pos.z),
    );
    const groupPts: THREE.Vector3[] = [];
    for (let i = 0; i < localPts.length; i++) {
      groupPts.push(localPts[i]);
    }
    for (let i = 0; i < groupPts.length - 1; i++) {
      const a = groupPts[i];
      const b = groupPts[i + 1];
      const dir = new THREE.Vector3().subVectors(b, a);
      const len = dir.length();
      if (len < 0.002) continue;
      const segGeo = new THREE.CylinderGeometry(rad, rad, len, 14);
      const seg = new THREE.Mesh(segGeo, baseMat);
      seg.position.copy(a).add(b).multiplyScalar(0.5);
      seg.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
      root.add(seg);
      primaryMeshes.push(seg);

      // Elbow coupling sphere at each joint for realistic plumbing/conduit fittings!
      const elbow = new THREE.Mesh(new THREE.SphereGeometry(rad * 1.24, 12, 10), baseMat);
      elbow.position.copy(b);
      root.add(elbow);
      primaryMeshes.push(elbow);
    }
    const startCoupler = new THREE.Mesh(new THREE.SphereGeometry(rad * 1.22, 12, 10), baseMat);
    startCoupler.position.copy(groupPts[0]);
    root.add(startCoupler);
    primaryMeshes.push(startCoupler);
  } else if (part.kind === 'DOOR_UNIT') {
    const isFullDoor = sy > 1.2;
    const jambMat = mats.get('WOOD_STUD');
    const doorMat = mats.get('WOOD_DOOR');
    const chrome = mats.get('CHROME');
    const shimMat = mats.get('SHIM_OAK');

    if (isFullDoor) {
      // Pre-hung outer jamb frame (Left, Right, Header) + visible tapered oak shims in the RO gap!
      const jt = 0.032;
      const jambL = new THREE.Mesh(new RoundedBoxGeometry(jt, sy, sz, 2, 0.004), jambMat);
      jambL.position.set(-sx / 2 + jt / 2, 0, 0);
      const jambR = new THREE.Mesh(new RoundedBoxGeometry(jt, sy, sz, 2, 0.004), jambMat);
      jambR.position.set(sx / 2 - jt / 2, 0, 0);
      const jambTop = new THREE.Mesh(new RoundedBoxGeometry(sx, jt, sz, 2, 0.004), jambMat);
      jambTop.position.set(0, sy / 2 - jt / 2, 0);
      root.add(jambL, jambR, jambTop);

      // Tapered wood shims at hinge & strike heights (visibly proving shimming!)
      for (const hy of [-sy * 0.34, 0, sy * 0.34]) {
        const shL = new THREE.Mesh(new THREE.BoxGeometry(0.025, 0.06, sz * 0.8), shimMat);
        shL.position.set(-sx / 2 - 0.012, hy, 0);
        const shR = new THREE.Mesh(new THREE.BoxGeometry(0.025, 0.06, sz * 0.8), shimMat);
        shR.position.set(sx / 2 + 0.012, hy, 0);
        root.add(shL, shR);
      }

      // Hinged pivoting door leaf
      doorLeafPivot = new THREE.Group();
      doorLeafPivot.position.set(-sx / 2 + jt, 0, sz * 0.25);
      const leafW = sx - jt * 2 - 0.01;
      const leafH = sy - jt - 0.015;
      const leaf = new THREE.Mesh(new RoundedBoxGeometry(leafW, leafH, 0.044, 2, 0.005), doorMat);
      leaf.position.set(leafW / 2, -jt / 2, -0.022);
      // Recessed craftsman shaker panels
      const panelTop = new THREE.Mesh(new THREE.BoxGeometry(leafW * 0.68, leafH * 0.34, 0.052), jambMat);
      panelTop.position.set(leafW / 2, leafH * 0.2, -0.022);
      const panelBot = new THREE.Mesh(new THREE.BoxGeometry(leafW * 0.68, leafH * 0.34, 0.052), jambMat);
      panelBot.position.set(leafW / 2, -leafH * 0.22, -0.022);
      // Chrome lever handles on both sides
      const handle = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.14, 12), chrome);
      handle.rotation.x = Math.PI / 2;
      handle.position.set(leafW - 0.08, -0.05, -0.022);
      const lever = new THREE.Mesh(new RoundedBoxGeometry(0.11, 0.022, 0.022, 2, 0.004), chrome);
      lever.position.set(leafW - 0.12, -0.05, 0.045);
      doorLeafPivot.add(leaf, panelTop, panelBot, handle, lever);
      root.add(doorLeafPivot);
      primaryMeshes.push(leaf, jambL, jambR);
    } else {
      // Cabinet hinged door leaf (Build 1 Flat-Pack)
      doorLeafPivot = new THREE.Group();
      const hingeLeft = part.pos.x < 0;
      doorLeafPivot.position.set(hingeLeft ? -sx / 2 : sx / 2, 0, 0);
      const leaf = new THREE.Mesh(new RoundedBoxGeometry(sx - 0.006, sy, sz, 2, 0.004), doorMat);
      leaf.position.set(hingeLeft ? sx / 2 : -sx / 2, 0, 0);
      const pull = new THREE.Mesh(new RoundedBoxGeometry(0.016, 0.12, 0.024, 2, 0.004), mats.get('BRASS'));
      pull.position.set(hingeLeft ? sx - 0.045 : -sx + 0.045, 0.12, sz / 2 + 0.012);
      doorLeafPivot.add(leaf, pull);
      root.add(doorLeafPivot);
      primaryMeshes.push(leaf);
    }
  } else if (part.kind === 'WINDOW_UNIT') {
    const frameMat = mats.get('STEEL_DARK');
    const glassMat = mats.get('GLASS');
    const ft = 0.048;
    const topBar = new THREE.Mesh(new RoundedBoxGeometry(sx + 0.02, ft, sz, 2, 0.005), frameMat);
    topBar.position.set(0, sy / 2 - ft / 2, 0);
    const botBar = new THREE.Mesh(new RoundedBoxGeometry(sx + 0.04, ft, sz + 0.04, 2, 0.005), frameMat);
    botBar.position.set(0, -sy / 2 + ft / 2, 0);
    const sideN = new THREE.Mesh(new RoundedBoxGeometry(sx + 0.02, sy, ft, 2, 0.005), frameMat);
    sideN.position.set(0, 0, -sz / 2 + ft / 2);
    const sideS = new THREE.Mesh(new RoundedBoxGeometry(sx + 0.02, sy, ft, 2, 0.005), frameMat);
    sideS.position.set(0, 0, sz / 2 - ft / 2);
    const mullionV = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.55, sy - ft, 0.025), frameMat);
    const mullionH = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.55, 0.025, sz - ft), frameMat);
    const pane = new THREE.Mesh(new THREE.BoxGeometry(0.016, sy - ft * 1.6, sz - ft * 1.6), glassMat);
    root.add(topBar, botBar, sideN, sideS, mullionV, mullionH, pane);
    primaryMeshes.push(topBar, botBar, pane);
  } else if (part.kind === 'TOILET_UNIT') {
    const porc = mats.get('PORCELAIN');
    const chrome = mats.get('CHROME');
    const base = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.18, 0.34, 18), porc);
    base.position.set(0, -0.22, 0.06);
    const bowl = new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.13, 0.18, 20), porc);
    bowl.scale.set(0.95, 1, 1.28);
    bowl.position.set(0, -0.01, 0.1);
    const lid = new THREE.Mesh(new THREE.CylinderGeometry(0.19, 0.19, 0.035, 20), porc);
    lid.scale.set(0.95, 1, 1.22);
    lid.position.set(0, 0.095, 0.1);
    const tank = new THREE.Mesh(new RoundedBoxGeometry(0.4, 0.42, 0.2, 3, 0.022), porc);
    tank.position.set(0, 0.18, -0.2);
    const flushHandle = new THREE.Mesh(new RoundedBoxGeometry(0.08, 0.016, 0.016, 2, 0.004), chrome);
    flushHandle.position.set(-0.22, 0.32, -0.14);
    root.add(base, bowl, lid, tank, flushHandle);
    primaryMeshes.push(bowl, tank);
  } else if (part.kind === 'VANITY_UNIT') {
    const porc = mats.get('PORCELAIN');
    const wood = mats.get('WOOD_PANEL');
    const chrome = mats.get('CHROME');
    const isCounterOnly = sy < 0.2;
    if (!isCounterOnly) {
      const cab = new THREE.Mesh(new RoundedBoxGeometry(sx, sy - 0.08, sz, 2, 0.01), wood);
      cab.position.set(0, -0.04, 0);
      root.add(cab);
      primaryMeshes.push(cab);
    }
    const topY = isCounterOnly ? 0 : sy / 2 - 0.02;
    const counter = new THREE.Mesh(new RoundedBoxGeometry(sx + 0.03, 0.05, sz + 0.03, 2, 0.008), porc);
    counter.position.set(0, topY, 0);
    const basin = new THREE.Mesh(new THREE.CylinderGeometry(0.19, 0.14, 0.07, 20), porc);
    basin.scale.set(1.25, 1, 0.9);
    basin.position.set(0, topY + 0.02, 0.02);
    const spoutBase = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.018, 0.18, 12), chrome);
    spoutBase.position.set(0, topY + 0.11, -sz * 0.34);
    const spoutArc = new THREE.Mesh(new THREE.TorusGeometry(0.055, 0.011, 10, 16, Math.PI), chrome);
    spoutArc.rotation.y = Math.PI / 2;
    spoutArc.position.set(0, topY + 0.2, -sz * 0.34 + 0.055);
    root.add(counter, basin, spoutBase, spoutArc);
    primaryMeshes.push(counter);

    if (part.id === 'bath-vanity') {
      // Wall-mounted framed mirror above bathroom vanity
      const mirrorFrame = new THREE.Mesh(new RoundedBoxGeometry(0.68, 0.82, 0.035, 2, 0.006), mats.get('STEEL_DARK'));
      mirrorFrame.position.set(0, sy / 2 + 0.62, -sz / 2 + 0.02);
      const mirrorGlass = new THREE.Mesh(
        new THREE.BoxGeometry(0.62, 0.76, 0.04),
        new THREE.MeshStandardMaterial({ color: '#dbeafe', roughness: 0.04, metalness: 0.95 }),
      );
      mirrorGlass.position.set(0, sy / 2 + 0.62, -sz / 2 + 0.024);
      root.add(mirrorFrame, mirrorGlass);
    }
  } else if (part.kind === 'SHOWER_UNIT') {
    const porc = mats.get('PORCELAIN');
    const glass = mats.get('GLASS');
    const chrome = mats.get('CHROME');
    const pan = new THREE.Mesh(new RoundedBoxGeometry(sx, sy, sz, 2, 0.018), porc);
    const drain = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.055, 0.015, 16), chrome);
    drain.position.set(0, sy / 2 + 0.004, -0.04);
    const glassWall = new THREE.Mesh(new THREE.BoxGeometry(0.018, 1.95, sz * 0.88), glass);
    glassWall.position.set(sx / 2 - 0.02, 1.02, -0.04);
    const trim = new THREE.Mesh(new THREE.BoxGeometry(0.032, 1.96, 0.035), chrome);
    trim.position.set(sx / 2 - 0.02, 1.02, -sz / 2 + 0.04);
    root.add(pan, drain, glassWall, trim);
    primaryMeshes.push(pan);
  } else if (part.kind === 'GENERATOR_UNIT') {
    const yellow = mats.get('STEEL_YELLOW');
    const dark = mats.get('STEEL_DARK');
    const chrome = mats.get('CHROME');
    const skid = new THREE.Mesh(new RoundedBoxGeometry(sx + 0.1, 0.16, sz + 0.08, 2, 0.015), dark);
    skid.position.set(0, -sy / 2 + 0.08, 0);
    const body = new THREE.Mesh(new RoundedBoxGeometry(sx, sy - 0.22, sz, 3, 0.03), yellow);
    body.position.set(0, 0.04, 0);
    const grille = new THREE.Mesh(new RoundedBoxGeometry(0.08, sy * 0.56, sz * 0.72, 2, 0.01), dark);
    grille.position.set(-sx / 2 - 0.01, 0.06, 0);
    const exhaust = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.065, 0.65, 14), chrome);
    exhaust.position.set(-sx * 0.28, sy / 2 + 0.26, -0.1);
    const lugL = new THREE.Mesh(new THREE.TorusGeometry(0.06, 0.018, 8, 16), dark);
    lugL.position.set(-sx * 0.32, sy / 2 + 0.04, 0);
    const lugR = lugL.clone();
    lugR.position.set(sx * 0.32, sy / 2 + 0.04, 0);
    statusLedMat = new THREE.MeshStandardMaterial({
      color: '#64748b',
      emissive: '#000000',
      emissiveIntensity: 0,
      roughness: 0.2,
    });
    const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.05, 0.1, 14), statusLedMat);
    beacon.position.set(sx * 0.38, sy / 2 + 0.05, 0.35);
    root.add(skid, body, grille, exhaust, lugL, lugR, beacon);
    primaryMeshes.push(body, skid);
  } else if (part.kind === 'SEPTIC_TANK') {
    const conc = mats.get('CONCRETE_CURED');
    const green = mats.get('SEPTIC_GREEN');
    const body = new THREE.Mesh(new RoundedBoxGeometry(sx, sy, sz, 3, 0.04), conc);
    const lid = new THREE.Mesh(new RoundedBoxGeometry(sx + 0.06, 0.14, sz + 0.06, 2, 0.02), conc);
    lid.position.set(0, sy / 2 + 0.04, 0);
    const riser1 = new THREE.Mesh(new THREE.CylinderGeometry(0.24, 0.26, 0.58, 18), green);
    riser1.position.set(-sx * 0.25, sy / 2 + 0.34, 0);
    const riser2 = new THREE.Mesh(new THREE.CylinderGeometry(0.24, 0.26, 0.58, 18), green);
    riser2.position.set(sx * 0.25, sy / 2 + 0.34, 0);
    root.add(body, lid, riser1, riser2);
    primaryMeshes.push(body, lid);
  } else if (part.kind === 'PUMP_CHAMBER') {
    const green = mats.get('SEPTIC_GREEN');
    const dark = mats.get('STEEL_DARK');
    const drum = new THREE.Mesh(new THREE.CylinderGeometry(sx / 2, sx / 2 * 0.94, sy, 22), green);
    const lid = new THREE.Mesh(new THREE.CylinderGeometry(sx / 2 + 0.04, sx / 2 + 0.04, 0.08, 22), dark);
    lid.position.set(0, sy / 2 + 0.03, 0);
    root.add(drum, lid);
    primaryMeshes.push(drum);
  } else if (part.kind === 'WATER_HEATER') {
    const galv = mats.get('STEEL_GALV');
    const dark = mats.get('STEEL_DARK');
    const tank = new THREE.Mesh(new THREE.CylinderGeometry(sx / 2, sx / 2, sy, 22), galv);
    const topCap = new THREE.Mesh(new THREE.CylinderGeometry(sx / 2 + 0.01, sx / 2 + 0.01, 0.14, 22), dark);
    topCap.position.set(0, sy / 2 - 0.05, 0);
    root.add(tank, topCap);
    primaryMeshes.push(tank);
  } else if (part.kind === 'BREAKER_PANEL') {
    const dark = mats.get('STEEL_DARK');
    const box = new THREE.Mesh(new RoundedBoxGeometry(sx, sy, sz, 2, 0.012), dark);
    statusLedMat = new THREE.MeshStandardMaterial({
      color: '#334155',
      emissive: '#000000',
      emissiveIntensity: 0,
    });
    const led = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.02), statusLedMat);
    led.position.set(0, sy * 0.32, sz / 2 + 0.01);
    const dangerStrip = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.7, 0.04, 0.015), mats.hazardMaterial);
    dangerStrip.position.set(0, -sy * 0.32, sz / 2 + 0.01);
    root.add(box, led, dangerStrip);
    primaryMeshes.push(box);
  } else if (part.kind === 'HVAC_UNIT') {
    const body = new THREE.Mesh(new RoundedBoxGeometry(sx, sy, sz, 3, 0.025), mats.get('PORCELAIN'));
    const vent = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.84, sy * 0.25, 0.02), mats.get('STEEL_DARK'));
    vent.position.set(0, -sy * 0.22, sz / 2 + 0.008);
    root.add(body, vent);
    primaryMeshes.push(body);
  } else if (part.kind === 'WORK_LIGHT') {
    const housing = new THREE.Mesh(new RoundedBoxGeometry(sx, sy, sz, 2, 0.01), mats.get('STEEL_DARK'));
    lightLensMat = new THREE.MeshStandardMaterial({
      color: '#cbd5e1',
      emissive: '#fef3c7',
      emissiveIntensity: 0.05,
      roughness: 0.2,
    });
    const lens = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.9, sy * 0.55, sz * 0.85), lightLensMat);
    lens.position.set(0, -sy * 0.28, 0.01);
    pointLight = new THREE.PointLight('#fff4d6', 0, 7.5, 1.6);
    pointLight.position.set(0, -0.25, 0.15);
    root.add(housing, lens, pointLight);
    primaryMeshes.push(housing);
  } else if (part.kind === 'EXHAUST_FAN') {
    const housing = new THREE.Mesh(new RoundedBoxGeometry(sx, sy, sz, 2, 0.012), mats.get('STEEL_GALV'));
    fanBlade = new THREE.Group();
    fanBlade.position.set(0, -sy / 2 - 0.01, 0);
    for (let i = 0; i < 4; i++) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(sx * 0.72, 0.012, 0.04), mats.get('STEEL_DARK'));
      b.rotation.y = (i * Math.PI) / 4;
      fanBlade.add(b);
    }
    root.add(housing, fanBlade);
    primaryMeshes.push(housing);
  }

  root.position.set(part.pos.x, part.pos.y, part.pos.z);
  root.rotation.set(part.rot.x, part.rot.y, part.rot.z);
  enableShadows(root, part.kind !== 'TUBE_PATH', true);
  tagPickable(root, 'PART', part.id);

  return {
    root,
    doorLeafPivot,
    lightLensMat,
    pointLight,
    fanBlade,
    statusLedMat,
    primaryMeshes,
  };
}

/** Build detailed articulated 3D robot models for the 5 heterogeneous collective archetypes */
export function buildRobotVisual(robot: RobotSnapshot, mats: MaterialLibrary): RobotVisualHandle {
  const root = new THREE.Group();
  const dark = mats.get('STEEL_DARK');
  const galv = mats.get('STEEL_GALV');
  const yellow = mats.get('STEEL_YELLOW');
  const chrome = mats.get('CHROME');
  const rubber = mats.get('RUBBER_PAD');
  const accentColors: Record<RobotRole, string> = {
    ATLAS_CRANE: '#eab308',
    TERRA_CIV: '#ea580c',
    FRAME_MAC: '#f59e0b',
    DEX_MEP: '#0ea5e9',
    SURVEY_KIT: '#10b981',
  };
  const accentMat = new THREE.MeshStandardMaterial({
    color: accentColors[robot.role],
    roughness: 0.34,
    metalness: 0.28,
  });
  const beaconMat = new THREE.MeshStandardMaterial({
    color: accentColors[robot.role],
    emissive: accentColors[robot.role],
    emissiveIntensity: 0.6,
    roughness: 0.2,
  });

  const turret = new THREE.Group();
  const boomPivot = new THREE.Group();
  let stickPivot: THREE.Group | undefined;
  let arm2Boom: THREE.Group | undefined;
  let arm2Stick: THREE.Group | undefined;
  let hoistCable: THREE.Mesh | undefined;
  let hookGroup: THREE.Group | undefined;
  let lidarHead: THREE.Group | undefined;
  let screedBar: THREE.Group | undefined;
  const outriggers: THREE.Mesh[] = [];

  if (robot.role === 'ATLAS_CRANE') {
    // Heavy wheeled crane chassis + hydraulic outriggers + slewing turret + telescoping jib + hoist cable
    const base = new THREE.Mesh(new RoundedBoxGeometry(1.55, 0.42, 2.05, 3, 0.04), dark);
    base.position.set(0, 0.42, 0);
    root.add(base);
    for (const wx of [-0.78, 0.78]) {
      for (const wz of [-0.68, 0.68]) {
        const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.28, 0.2, 18), rubber);
        wheel.rotation.z = Math.PI / 2;
        wheel.position.set(wx, 0.28, wz);
        root.add(wheel);

        const leg = new THREE.Mesh(new RoundedBoxGeometry(0.14, 0.42, 0.14, 2, 0.015), yellow);
        leg.position.set(wx * 1.25, 0.32, wz * 1.15);
        root.add(leg);
        outriggers.push(leg);
      }
    }
    turret.position.set(0, 0.72, 0);
    const house = new THREE.Mesh(new RoundedBoxGeometry(1.25, 0.78, 1.55, 3, 0.05), accentMat);
    house.position.set(0, 0.38, -0.15);
    const cabGlass = new THREE.Mesh(new RoundedBoxGeometry(0.55, 0.56, 0.68, 2, 0.02), mats.get('GLASS'));
    cabGlass.position.set(0.42, 0.48, 0.38);
    const counterweight = new THREE.Mesh(new RoundedBoxGeometry(1.3, 0.55, 0.55, 2, 0.04), dark);
    counterweight.position.set(0, 0.36, -0.96);
    const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.07, 0.12, 12), beaconMat);
    beacon.position.set(0.4, 0.84, 0.2);
    turret.add(house, cabGlass, counterweight, beacon);

    boomPivot.position.set(0, 0.65, -0.15);
    const boomBase = new THREE.Mesh(new RoundedBoxGeometry(0.32, 0.36, 4.6, 2, 0.03), accentMat);
    boomBase.position.set(0, 0, 2.2);
    const boomTip = new THREE.Mesh(new RoundedBoxGeometry(0.24, 0.26, 3.2, 2, 0.025), dark);
    boomTip.position.set(0, 0.02, 4.9);
    boomPivot.add(boomBase, boomTip);
    turret.add(boomPivot);
    root.add(turret);

    // Dynamic vertical hoist cable & yellow ISO spreader bar (positioned in world space via scene sync)
    hoistCable = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 1, 8), dark);
    hookGroup = new THREE.Group();
    const spreader = new THREE.Mesh(new RoundedBoxGeometry(1.5, 0.12, 0.24, 2, 0.02), yellow);
    const hookHead = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.11, 0.22, 12), dark);
    hookHead.position.set(0, 0.14, 0);
    hookGroup.add(spreader, hookHead);
  } else if (robot.role === 'TERRA_CIV') {
    // Tracked Excavator / Concrete Civil Platform
    for (const tx of [-0.58, 0.58]) {
      const track = new THREE.Mesh(new RoundedBoxGeometry(0.34, 0.42, 1.72, 3, 0.08), rubber);
      track.position.set(tx, 0.21, 0);
      root.add(track);
    }
    const deck = new THREE.Mesh(new RoundedBoxGeometry(1.05, 0.22, 1.35, 2, 0.03), dark);
    deck.position.set(0, 0.44, 0);
    root.add(deck);

    turret.position.set(0, 0.56, 0);
    const body = new THREE.Mesh(new RoundedBoxGeometry(1.18, 0.72, 1.38, 3, 0.06), accentMat);
    body.position.set(0, 0.36, -0.15);
    const visor = new THREE.Mesh(new RoundedBoxGeometry(0.48, 0.48, 0.55, 2, 0.02), mats.get('GLASS'));
    visor.position.set(-0.36, 0.48, 0.36);
    const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.06, 0.1, 12), beaconMat);
    beacon.position.set(0.32, 0.78, -0.35);
    turret.add(body, visor, beacon);

    boomPivot.position.set(0.18, 0.46, 0.42);
    const boom = new THREE.Mesh(new RoundedBoxGeometry(0.2, 0.24, 2.2, 2, 0.025), accentMat);
    boom.position.set(0, 0, 1.1);
    const piston = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 1.1, 10), chrome);
    piston.rotation.x = Math.PI / 2;
    piston.position.set(0, 0.22, 0.7);
    boomPivot.add(boom, piston);

    stickPivot = new THREE.Group();
    stickPivot.position.set(0, 0, 2.15);
    const stick = new THREE.Mesh(new RoundedBoxGeometry(0.16, 0.18, 1.65, 2, 0.02), dark);
    stick.position.set(0, 0, 0.8);
    const bucket = new THREE.Mesh(new RoundedBoxGeometry(0.56, 0.34, 0.46, 2, 0.03), dark);
    bucket.position.set(0, -0.1, 1.68);
    stickPivot.add(stick, bucket);
    boomPivot.add(stickPivot);
    turret.add(boomPivot);
    root.add(turret);

    // Optional vibratory screed bar shown during concrete leveling
    screedBar = new THREE.Group();
    const beam = new THREE.Mesh(new RoundedBoxGeometry(0.14, 0.12, 2.55, 2, 0.015), galv);
    const vibeMotor = new THREE.Mesh(new RoundedBoxGeometry(0.22, 0.22, 0.26, 2, 0.02), accentMat);
    vibeMotor.position.set(0, 0.16, 0);
    screedBar.add(beam, vibeMotor);
    screedBar.visible = false;
  } else if (robot.role === 'FRAME_MAC') {
    // Outrigger-Stabilized Heavy 6-DOF Framer / Active Workholder
    const chassis = new THREE.Mesh(new RoundedBoxGeometry(1.12, 0.38, 1.38, 3, 0.04), dark);
    chassis.position.set(0, 0.36, 0);
    const shell = new THREE.Mesh(new RoundedBoxGeometry(1.04, 0.28, 1.24, 3, 0.04), accentMat);
    shell.position.set(0, 0.62, 0);
    root.add(chassis, shell);
    for (const wx of [-0.6, 0.6]) {
      for (const wz of [-0.46, 0.46]) {
        const w = new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.2, 0.14, 16), rubber);
        w.rotation.z = Math.PI / 2;
        w.position.set(wx, 0.2, wz);
        root.add(w);
        const leg = new THREE.Mesh(new RoundedBoxGeometry(0.1, 0.34, 0.1, 2, 0.01), yellow);
        leg.position.set(wx * 1.22, 0.24, wz * 1.15);
        root.add(leg);
        outriggers.push(leg);
      }
    }
    turret.position.set(0, 0.78, 0);
    const ped = new THREE.Mesh(new THREE.CylinderGeometry(0.24, 0.28, 0.32, 16), dark);
    ped.position.set(0, 0.16, 0);
    const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.055, 0.09, 12), beaconMat);
    beacon.position.set(0, 0.36, -0.2);
    turret.add(ped, beacon);

    boomPivot.position.set(0, 0.32, 0);
    const upper = new THREE.Mesh(new RoundedBoxGeometry(0.16, 0.18, 1.45, 2, 0.025), accentMat);
    upper.position.set(0, 0, 0.72);
    boomPivot.add(upper);

    stickPivot = new THREE.Group();
    stickPivot.position.set(0, 0, 1.42);
    const fore = new THREE.Mesh(new RoundedBoxGeometry(0.13, 0.14, 1.25, 2, 0.02), galv);
    fore.position.set(0, 0, 0.62);
    const wrist = new THREE.Mesh(new RoundedBoxGeometry(0.18, 0.16, 0.24, 2, 0.02), dark);
    wrist.position.set(0, 0, 1.28);
    stickPivot.add(fore, wrist);
    boomPivot.add(stickPivot);
    turret.add(boomPivot);
    root.add(turret);
  } else if (robot.role === 'DEX_MEP') {
    // Agile Bimanual Dual-Arm Precision MEP & Finish Platform
    const base = new THREE.Mesh(new RoundedBoxGeometry(0.84, 0.32, 0.94, 3, 0.04), dark);
    base.position.set(0, 0.26, 0);
    const torso = new THREE.Mesh(new RoundedBoxGeometry(0.54, 0.78, 0.44, 3, 0.05), mats.get('PORCELAIN'));
    torso.position.set(0, 0.78, 0);
    const chestBand = new THREE.Mesh(new RoundedBoxGeometry(0.56, 0.16, 0.46, 2, 0.02), accentMat);
    chestBand.position.set(0, 0.94, 0);
    const head = new THREE.Mesh(new RoundedBoxGeometry(0.32, 0.22, 0.28, 3, 0.04), dark);
    head.position.set(0, 1.32, 0.04);
    const eyeBar = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.055, 0.04), beaconMat);
    eyeBar.position.set(0, 1.33, 0.17);
    root.add(base);
    for (const wx of [-0.42, 0.42]) {
      for (const wz of [-0.32, 0.32]) {
        const w = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.14, 0.1, 14), rubber);
        w.rotation.z = Math.PI / 2;
        w.position.set(wx, 0.14, wz);
        root.add(w);
      }
    }

    turret.position.set(0, 0, 0);
    turret.add(torso, chestBand, head, eyeBar);

    // Right precision 6-DOF arm
    boomPivot.position.set(0.32, 1.04, 0.06);
    const rUpper = new THREE.Mesh(new RoundedBoxGeometry(0.09, 0.09, 0.64, 2, 0.015), galv);
    rUpper.position.set(0, 0, 0.32);
    boomPivot.add(rUpper);
    stickPivot = new THREE.Group();
    stickPivot.position.set(0, 0, 0.62);
    const rFore = new THREE.Mesh(new RoundedBoxGeometry(0.075, 0.075, 0.62, 2, 0.012), accentMat);
    rFore.position.set(0, 0, 0.31);
    const rClaw = new THREE.Mesh(new RoundedBoxGeometry(0.11, 0.09, 0.14, 2, 0.01), dark);
    rClaw.position.set(0, 0, 0.64);
    stickPivot.add(rFore, rClaw);
    boomPivot.add(stickPivot);

    // Left precision 6-DOF arm (bimanual!)
    arm2Boom = new THREE.Group();
    arm2Boom.position.set(-0.32, 1.04, 0.06);
    const lUpper = new THREE.Mesh(new RoundedBoxGeometry(0.09, 0.09, 0.64, 2, 0.015), galv);
    lUpper.position.set(0, 0, 0.32);
    arm2Boom.add(lUpper);
    arm2Stick = new THREE.Group();
    arm2Stick.position.set(0, 0, 0.62);
    const lFore = new THREE.Mesh(new RoundedBoxGeometry(0.075, 0.075, 0.62, 2, 0.012), accentMat);
    lFore.position.set(0, 0, 0.31);
    const lClaw = new THREE.Mesh(new RoundedBoxGeometry(0.11, 0.09, 0.14, 2, 0.01), dark);
    lClaw.position.set(0, 0, 0.64);
    arm2Stick.add(lFore, lClaw);
    arm2Boom.add(arm2Stick);

    turret.add(boomPivot, arm2Boom);
    root.add(turret);
  } else {
    // SURVEY-KIT: Mobile Metrology Scout, QA Inspector & JIS Kitting Shuttle
    const base = new THREE.Mesh(new RoundedBoxGeometry(0.86, 0.28, 1.18, 3, 0.04), dark);
    base.position.set(0, 0.24, 0);
    const trim = new THREE.Mesh(new RoundedBoxGeometry(0.88, 0.08, 1.14, 2, 0.02), accentMat);
    trim.position.set(0, 0.38, 0);
    // Rear JIS Kitting Tote Tray
    const kitTray = new THREE.Mesh(new RoundedBoxGeometry(0.72, 0.16, 0.56, 2, 0.02), yellow);
    kitTray.position.set(0, 0.48, -0.24);
    const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.055, 0.85, 14), chrome);
    mast.position.set(0, 0.82, 0.32);
    lidarHead = new THREE.Group();
    lidarHead.position.set(0, 1.28, 0.32);
    const puck = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, 0.14, 18), dark);
    const ring = new THREE.Mesh(new THREE.CylinderGeometry(0.116, 0.116, 0.04, 18), beaconMat);
    lidarHead.add(puck, ring);
    for (const wx of [-0.44, 0.44]) {
      for (const wz of [-0.42, 0.42]) {
        const w = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.14, 0.1, 14), rubber);
        w.rotation.z = Math.PI / 2;
        w.position.set(wx, 0.14, wz);
        root.add(w);
      }
    }
    turret.add(base, trim, kitTray, mast, lidarHead);
    root.add(turret);
  }

  // Metrology / Laser-Tracker Alignment Beam (world-space endpoints updated dynamically)
  const laserGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 1.2, 0),
    new THREE.Vector3(0, 1.2, 2),
  ]);
  const laserMat = new THREE.LineBasicMaterial({
    color: robot.role === 'SURVEY_KIT' ? '#22d3ee' : '#34d399',
    transparent: true,
    opacity: 0.88,
  });
  const laserLine = new THREE.Line(laserGeo, laserMat);
  laserLine.visible = false;

  enableShadows(root, true, true);
  if (hookGroup) enableShadows(hookGroup, true, true);
  if (screedBar) enableShadows(screedBar, true, true);
  tagPickable(root, 'ROBOT', robot.id);

  return {
    root,
    role: robot.role,
    turret,
    boomPivot,
    stickPivot,
    arm2Boom,
    arm2Stick,
    hoistCable,
    hookGroup,
    outriggers,
    beaconMat,
    lidarHead,
    laserLine,
    screedBar,
  };
}

/** Analytical 2-link planar Inverse Kinematics in local robot turret frame */
export function solveTwoLinkArmIK(
  boom: THREE.Group,
  stick: THREE.Group | undefined,
  shoulderWorld: THREE.Vector3,
  targetWorld: Vec3,
  turretYaw: number,
  L1: number,
  L2: number,
): void {
  const dx = targetWorld.x - shoulderWorld.x;
  const dy = targetWorld.y - shoulderWorld.y;
  const dz = targetWorld.z - shoulderWorld.z;

  // Project horizontal distance along turret forward axis (+Z rotated by turretYaw)
  const fwdX = Math.sin(turretYaw);
  const fwdZ = Math.cos(turretYaw);
  const horiz = Math.max(0.18, Math.hypot(dx, dz) * Math.sign(dx * fwdX + dz * fwdZ + 0.001));
  const r = Math.min(L1 + L2 - 0.04, Math.max(0.25, Math.hypot(horiz, dy)));
  const alpha = Math.atan2(dy, Math.abs(horiz));

  const cosA = Math.max(-1, Math.min(1, (L1 * L1 + r * r - L2 * L2) / (2 * L1 * r)));
  const cosB = Math.max(-1, Math.min(1, (L1 * L1 + L2 * L2 - r * r) / (2 * L1 * L2)));

  const shoulderPitch = -(alpha + Math.acos(cosA)); // negative X-rot lifts +Z arm upward in Three.js!
  const elbowBend = Math.PI - Math.acos(cosB);

  boom.rotation.set(shoulderPitch, 0, 0);
  if (stick) {
    stick.rotation.set(elbowBend, 0, 0);
  }
}
