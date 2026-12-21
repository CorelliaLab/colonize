import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import {
  LEFT_SHOULDER_POS,
  RIGHT_SHOULDER_POS,
  TOOLBELT_SLOTS,
  TORSO_BASE_POS,
} from '../cabinetSpec.ts';
import type { ArmId, ArmSnapshot, HeadCamState, ToolId, Vec3 } from '../types.ts';
import type { FlatpackMaterials } from './materials.ts';

export interface ToolVisualHandle {
  root: THREE.Group;
  jawLeft?: THREE.Mesh;
  jawRight?: THREE.Mesh;
  spindleGroup?: THREE.Group;
  ledMat?: THREE.MeshStandardMaterial;
}

export interface ArmVisualHandle {
  armId: ArmId;
  root: THREE.Group;
  upperLink: THREE.Group;
  elbowDrum: THREE.Mesh;
  foreLink: THREE.Group;
  wristDrum: THREE.Mesh;
  wristLink: THREE.Group;
  flangeGroup: THREE.Group;
  tools: Record<ToolId, ToolVisualHandle>;
  camFrustum: THREE.Mesh;
  camRayLine: THREE.Line;
  camFrustumMat: THREE.MeshBasicMaterial;
  capsuleMeshes: THREE.Mesh[];
}

export interface TorsoVisualHandle {
  root: THREE.Group;
  headGroup: THREE.Group;
  headCamFrustum: THREE.Mesh;
  headCamRayLine: THREE.Line;
  headCamFrustumMat: THREE.MeshBasicMaterial;
  holsterToolMeshes: Record<string, THREE.Object3D>;
}

/** Build detailed physical EOAT toolhead mesh oriented strictly in flange coordinates (+Z out from flange) */
export function buildToolMesh(toolId: ToolId, mats: FlatpackMaterials): ToolVisualHandle {
  const root = new THREE.Group();
  // Quick-change ISO 9409-1 collar ring at z = 0..0.020
  const isoRing = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.034, 0.02, 20), mats.robotJoint);
  isoRing.rotation.x = Math.PI / 2;
  isoRing.position.z = 0.01;
  root.add(isoRing);

  if (toolId === 'PARALLEL_GRIPPER') {
    const body = new THREE.Mesh(new RoundedBoxGeometry(0.088, 0.048, 0.056, 2, 0.006), mats.robotDark);
    body.position.z = 0.046;
    const rail = new THREE.Mesh(new THREE.BoxGeometry(0.084, 0.018, 0.016), mats.steelBrushed);
    rail.position.z = 0.072;
    root.add(body, rail);

    // Precision finger tips terminate cleanly at z = 0.125m (= tcpOffset.z!) so inner orange pads
    // press flush onto 16mm DFAA ribs or 20mm panel edges with zero air gap & zero penetration!
    const makeJaw = (sign: number) => {
      const g = new THREE.Mesh(new RoundedBoxGeometry(0.012, 0.026, 0.053, 2, 0.002), mats.steelBrushed);
      const pad = new THREE.Mesh(new THREE.BoxGeometry(0.005, 0.024, 0.034), mats.gripPadOrange);
      pad.position.set(-sign * 0.006, 0, 0.0095);
      g.add(pad);
      g.position.set(sign * 0.026, 0, 0.0985);
      return g;
    };
    const jawLeft = makeJaw(-1);
    const jawRight = makeJaw(1);
    root.add(jawLeft, jawRight);
    return { root, jawLeft, jawRight };
  }

  const ledMat = new THREE.MeshStandardMaterial({
    color: '#38bdf8',
    emissive: '#38bdf8',
    emissiveIntensity: 0.7,
    roughness: 0.2,
  });

  if (toolId === 'INLINE_DRIVER') {
    // 165mm brushless DC electric nutrunner barrel + glowing torque LED collar + 70mm spinning chuck/bit
    const housing = new THREE.Mesh(new THREE.CylinderGeometry(0.024, 0.026, 0.132, 20), mats.driverYellow);
    housing.rotation.x = Math.PI / 2;
    housing.position.z = 0.086;

    const ledCollar = new THREE.Mesh(new THREE.CylinderGeometry(0.0265, 0.0265, 0.014, 20), ledMat);
    ledCollar.rotation.x = Math.PI / 2;
    ledCollar.position.z = 0.145;

    const nose = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.022, 0.024, 18), mats.robotDark);
    nose.rotation.x = Math.PI / 2;
    nose.position.z = 0.162;

    const spindleGroup = new THREE.Group();
    spindleGroup.position.z = 0.172;
    const chuck = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 0.022, 6), mats.robotJoint);
    chuck.rotation.x = Math.PI / 2;
    chuck.position.z = 0.011;
    const bitShaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0042, 0.0042, 0.048, 6), mats.chromeBit);
    bitShaft.rotation.x = Math.PI / 2;
    bitShaft.position.z = 0.042;
    // Small flat indicator stripe on chuck so spindle spin is visibly unmistakable!
    const spinMark = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.004, 0.016), mats.driverYellow);
    spinMark.position.z = 0.011;
    spindleGroup.add(chuck, bitShaft, spinMark);

    root.add(housing, ledCollar, nose, spindleGroup);
    return { root, spindleGroup, ledMat };
  }

  // RIGHT_ANGLE_DRIVER: slim 165mm barrel along +Z -> compact 90° bevel-gear head -> short bit along -Y!
  const barrel = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.022, 0.132, 20), mats.angleDriverTeal);
  barrel.rotation.x = Math.PI / 2;
  barrel.position.z = 0.084;

  const ledRing = new THREE.Mesh(new THREE.CylinderGeometry(0.0225, 0.0225, 0.012, 20), ledMat);
  ledRing.rotation.x = Math.PI / 2;
  ledRing.position.z = 0.132;

  const gearHead = new THREE.Mesh(new RoundedBoxGeometry(0.032, 0.034, 0.036, 2, 0.006), mats.robotDark);
  gearHead.position.set(0, -0.002, 0.165);

  const spindleGroup = new THREE.Group();
  spindleGroup.position.set(0, -0.018, 0.165);
  const chuck = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 0.014, 6), mats.steelBrushed);
  chuck.position.y = -0.007;
  const spinTab = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.008, 0.004), mats.angleDriverTeal);
  spinTab.position.y = -0.007;
  const bit = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.028, 6), mats.chromeBit);
  bit.position.y = -0.025;
  spindleGroup.add(chuck, spinTab, bit);

  root.add(barrel, ledRing, gearHead, spindleGroup);
  return { root, spindleGroup, ledMat };
}

/** Build the bimanual torso pedestal, articulated stereo-RGBD head, and waist toolbelt + screw magazine */
export function buildBimanualTorso(mats: FlatpackMaterials): TorsoVisualHandle {
  const root = new THREE.Group();

  // Floor pedestal column
  const basePlate = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.32, 0.08, 24), mats.robotDark);
  basePlate.position.set(TORSO_BASE_POS.x, 0.04, TORSO_BASE_POS.z);
  const column = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.14, 0.88, 20), mats.robotJoint);
  column.position.set(TORSO_BASE_POS.x, 0.48, TORSO_BASE_POS.z);

  // Upper Torso Housing (matches STATIC_OBSTACLES robot_torso at z=-0.71)
  const chest = new THREE.Mesh(new RoundedBoxGeometry(0.36, 0.64, 0.20, 3, 0.03), mats.robotShell);
  chest.position.set(0, 1.22, -0.71);
  const chestPlate = new THREE.Mesh(new RoundedBoxGeometry(0.30, 0.34, 0.03, 2, 0.01), mats.robotDark);
  chestPlate.position.set(0, 1.26, -0.605);

  // Shoulder mounting hubs matching LEFT_SHOULDER_POS and RIGHT_SHOULDER_POS exactly!
  const shL = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.072, 0.12, 20), mats.robotJoint);
  shL.rotation.z = Math.PI / 2;
  shL.position.set(LEFT_SHOULDER_POS.x + 0.04, LEFT_SHOULDER_POS.y, LEFT_SHOULDER_POS.z);
  const shR = shL.clone();
  shR.position.set(RIGHT_SHOULDER_POS.x - 0.04, RIGHT_SHOULDER_POS.y, RIGHT_SHOULDER_POS.z);

  const ringL = new THREE.Mesh(new THREE.CylinderGeometry(0.062, 0.062, 0.018, 20), mats.armAccentLeft);
  ringL.rotation.z = Math.PI / 2;
  ringL.position.set(LEFT_SHOULDER_POS.x, LEFT_SHOULDER_POS.y, LEFT_SHOULDER_POS.z);
  const ringR = new THREE.Mesh(new THREE.CylinderGeometry(0.062, 0.062, 0.018, 20), mats.armAccentRight);
  ringR.rotation.z = Math.PI / 2;
  ringR.position.set(RIGHT_SHOULDER_POS.x, RIGHT_SHOULDER_POS.y, RIGHT_SHOULDER_POS.z);

  // Articulated Stereo Vision Head
  const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.046, 0.054, 0.12, 16), mats.robotDark);
  neck.position.set(0, 1.58, -0.67);
  const headGroup = new THREE.Group();
  headGroup.position.set(0, 1.67, -0.65);
  const headShell = new THREE.Mesh(new RoundedBoxGeometry(0.24, 0.15, 0.17, 3, 0.03), mats.robotShell);
  const visor = new THREE.Mesh(new RoundedBoxGeometry(0.20, 0.068, 0.03, 2, 0.01), mats.robotDark);
  visor.position.set(0, 0.005, 0.08);
  const eyeMat = new THREE.MeshStandardMaterial({
    color: '#38bdf8',
    emissive: '#38bdf8',
    emissiveIntensity: 1.5,
  });
  const eyeL = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.015, 14), eyeMat);
  eyeL.rotation.x = Math.PI / 2;
  eyeL.position.set(-0.05, 0.005, 0.095);
  const eyeR = eyeL.clone();
  eyeR.position.x = 0.05;
  headGroup.add(headShell, visor, eyeL, eyeR);

  // Waist Toolbelt Rail mounted directly across front of torso hips (z = -0.26, y = 0.93)
  const beltBar = new THREE.Mesh(new RoundedBoxGeometry(0.96, 0.042, 0.07, 2, 0.008), mats.robotDark);
  beltBar.position.set(0, 0.93, -0.26);
  const strutL = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.04, 0.44), mats.robotJoint);
  strutL.position.set(-0.18, 0.93, -0.48);
  const strutR = strutL.clone();
  strutR.position.x = 0.18;
  root.add(basePlate, column, chest, chestPlate, shL, shR, ringL, ringR, neck, headGroup, beltBar, strutL, strutR);

  // Holster cradles & docked tool visual proxies on the waist toolbelt
  const holsterToolMeshes: Record<string, THREE.Object3D> = {};
  for (const slot of TOOLBELT_SLOTS) {
    const cradle = new THREE.Mesh(new RoundedBoxGeometry(0.082, 0.036, 0.072, 2, 0.006), mats.robotJoint);
    cradle.position.set(slot.dockPos.x, slot.dockPos.y - 0.045, slot.dockPos.z);
    root.add(cradle);

    if (slot.toolId === 'SCREW_MAGAZINE') {
      // Twin-lane auto-feed vibratory screw cassettes (Left lane at -0.18, Right lane at +0.12)
      for (const fx of [slot.dockPos.x, 0.12]) {
        const feeder = new THREE.Mesh(new RoundedBoxGeometry(0.088, 0.06, 0.076, 2, 0.008), mats.steelBrushed);
        feeder.position.set(fx, slot.dockPos.y - 0.025, slot.dockPos.z);
        root.add(feeder);
        for (let i = -2; i <= 2; i++) {
          const sc = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.0035, 0.036, 8), mats.chromeBit);
          sc.position.set(fx + i * 0.014, slot.dockPos.y + 0.012, slot.dockPos.z);
          const cap = new THREE.Mesh(new THREE.CylinderGeometry(0.0065, 0.0065, 0.005, 10), mats.screwSteel);
          cap.position.set(fx + i * 0.014, slot.dockPos.y + 0.03, slot.dockPos.z);
          root.add(sc, cap);
        }
        if (fx === slot.dockPos.x) holsterToolMeshes[slot.id] = feeder;
      }
    } else {
      // Docked toolhead resting cleanly inside its belt holster when not mounted on an arm!
      const toolVis = buildToolMesh(slot.toolId, mats);
      toolVis.root.position.set(slot.dockPos.x, slot.dockPos.y - 0.032, slot.dockPos.z);
      if (slot.toolId === 'RIGHT_ANGLE_DRIVER') {
        toolVis.root.rotation.set(0, 0, 0);
        toolVis.root.position.set(slot.dockPos.x, slot.dockPos.y + 0.025, slot.dockPos.z - 0.06);
      } else {
        // Point barrel & bit cleanly UPWARD out of the waist holster cradle!
        toolVis.root.rotation.x = -Math.PI / 2;
      }
      root.add(toolVis.root);
      holsterToolMeshes[slot.id] = toolVis.root;
    }
  }

  // Head Stereo Camera multi-view inspection frustum (active during Sub-B Rotate-to-Inspect!)
  const headCamFrustumMat = new THREE.MeshBasicMaterial({
    color: '#38bdf8',
    transparent: true,
    opacity: 0.14,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const headConeGeo = new THREE.ConeGeometry(0.16, 1, 20, 1, true);
  headConeGeo.translate(0, -0.5, 0);
  headConeGeo.rotateX(-Math.PI / 2);
  const headCamFrustum = new THREE.Mesh(headConeGeo, headCamFrustumMat);
  headCamFrustum.visible = false;

  const headCamRayLine = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, 1)]),
    new THREE.LineBasicMaterial({ color: '#38bdf8', transparent: true, opacity: 0.78 }),
  );
  headCamRayLine.visible = false;
  root.add(headCamFrustum, headCamRayLine);

  root.traverse((o) => {
    if ((o as THREE.Mesh).isMesh && o !== headCamFrustum) {
      o.castShadow = true;
      o.receiveShadow = true;
    }
  });

  return { root, headGroup, headCamFrustum, headCamRayLine, headCamFrustumMat, holsterToolMeshes };
}

/** Build a sleek articulated 7-DOF arm visual whose link geometry matches FK endpoints 1:1 */
export function buildArmVisual(armId: ArmId, mats: FlatpackMaterials): ArmVisualHandle {
  const root = new THREE.Group();
  const accent = armId === 'LEFT' ? mats.armAccentLeft : mats.armAccentRight;

  // Segment builder oriented along local +Z from z=0..1 so scaling Z matches exact link length!
  const makeLinkTube = (radius: number, colorMat: THREE.Material) => {
    const g = new THREE.Group();
    const tube = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius * 1.06, 1, 18), mats.robotShell);
    tube.rotation.x = Math.PI / 2;
    tube.position.z = 0.5;
    const stripe = new THREE.Mesh(new THREE.CylinderGeometry(radius * 1.04, radius * 1.04, 0.14, 18), colorMat);
    stripe.rotation.x = Math.PI / 2;
    stripe.position.z = 0.5;
    g.add(tube, stripe);
    return g;
  };

  const upperLink = makeLinkTube(0.038, accent);
  const foreLink = makeLinkTube(0.031, accent);
  const wristLink = makeLinkTube(0.025, mats.robotDark);

  const elbowDrum = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.048, 0.095, 20), mats.robotJoint);
  elbowDrum.rotation.z = Math.PI / 2;
  const wristDrum = new THREE.Mesh(new THREE.CylinderGeometry(0.038, 0.038, 0.075, 18), mats.robotJoint);
  wristDrum.rotation.z = Math.PI / 2;

  // Flange group holds wrist-mounted RGB-D camera pod + all 3 switchable EOAT toolheads
  const flangeGroup = new THREE.Group();
  const camPod = new THREE.Mesh(new RoundedBoxGeometry(0.056, 0.024, 0.032, 2, 0.004), mats.robotDark);
  camPod.position.set(0, 0.044, 0.015);
  const camLens = new THREE.Mesh(
    new THREE.CylinderGeometry(0.007, 0.007, 0.008, 12),
    new THREE.MeshStandardMaterial({ color: '#10b981', emissive: '#10b981', emissiveIntensity: 1.4 }),
  );
  camLens.rotation.x = Math.PI / 2;
  camLens.position.set(0, 0.044, 0.032);
  flangeGroup.add(camPod, camLens);

  const tools: Record<ToolId, ToolVisualHandle> = {
    PARALLEL_GRIPPER: buildToolMesh('PARALLEL_GRIPPER', mats),
    INLINE_DRIVER: buildToolMesh('INLINE_DRIVER', mats),
    RIGHT_ANGLE_DRIVER: buildToolMesh('RIGHT_ANGLE_DRIVER', mats),
  };
  flangeGroup.add(tools.PARALLEL_GRIPPER.root, tools.INLINE_DRIVER.root, tools.RIGHT_ANGLE_DRIVER.root);

  // Translucent Wrist-Cam FOV Frustum cone + optical lock ray
  const camFrustumMat = new THREE.MeshBasicMaterial({
    color: '#10b981',
    transparent: true,
    opacity: 0.16,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const coneGeo = new THREE.ConeGeometry(0.075, 1, 16, 1, true);
  coneGeo.translate(0, -0.5, 0);
  coneGeo.rotateX(-Math.PI / 2);
  const camFrustum = new THREE.Mesh(coneGeo, camFrustumMat);
  camFrustum.visible = false;

  const camRayLine = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, 1)]),
    new THREE.LineBasicMaterial({ color: '#34d399', transparent: true, opacity: 0.85 }),
  );
  camRayLine.visible = false;

  // Collision capsule debug wireframes (up to 6 capsules per arm)
  const capsuleMeshes: THREE.Mesh[] = [];
  for (let i = 0; i < 6; i++) {
    const cm = new THREE.Mesh(new THREE.CapsuleGeometry(1, 1, 4, 10), mats.capsuleOverlayMat);
    cm.visible = false;
    capsuleMeshes.push(cm);
    root.add(cm);
  }

  root.add(upperLink, elbowDrum, foreLink, wristDrum, wristLink, flangeGroup, camFrustum, camRayLine);
  root.traverse((o) => {
    if ((o as THREE.Mesh).isMesh && o !== camFrustum && !capsuleMeshes.includes(o as THREE.Mesh)) {
      o.castShadow = true;
      o.receiveShadow = true;
    }
  });

  return {
    armId,
    root,
    upperLink,
    elbowDrum,
    foreLink,
    wristDrum,
    wristLink,
    flangeGroup,
    tools,
    camFrustum,
    camRayLine,
    camFrustumMat,
    capsuleMeshes,
  };
}

const TMP_A = new THREE.Vector3();
const TMP_B = new THREE.Vector3();
const TMP_DIR = new THREE.Vector3();
const Z_AXIS = new THREE.Vector3(0, 0, 1);
const Y_AXIS = new THREE.Vector3(0, 1, 0);

function orientSegment(obj: THREE.Object3D, a: Vec3, b: Vec3): void {
  TMP_A.set(a.x, a.y, a.z);
  TMP_B.set(b.x, b.y, b.z);
  TMP_DIR.subVectors(TMP_B, TMP_A);
  const len = TMP_DIR.length();
  obj.position.copy(TMP_A);
  if (len > 1e-5) {
    obj.quaternion.setFromUnitVectors(Z_AXIS, TMP_DIR.normalize());
    obj.scale.set(1, 1, len);
  }
}

/** Sync 7-DOF arm visual, active EOAT toolhead, jaw stroke, spinning bit, LED collar, wrist-cam, and capsules */
export function syncArmVisual(
  handle: ArmVisualHandle,
  snap: ArmSnapshot,
  showVisionCones: boolean,
  showCapsules: boolean,
): void {
  const ch = snap.chain;
  orientSegment(handle.upperLink, ch.shoulderPos, ch.elbowPos);
  orientSegment(handle.foreLink, ch.elbowPos, ch.wristPos);
  orientSegment(handle.wristLink, ch.wristPos, ch.flangePose.pos);

  handle.elbowDrum.position.set(ch.elbowPos.x, ch.elbowPos.y, ch.elbowPos.z);
  handle.elbowDrum.quaternion.copy(handle.upperLink.quaternion);
  handle.wristDrum.position.set(ch.wristPos.x, ch.wristPos.y, ch.wristPos.z);
  handle.wristDrum.quaternion.copy(handle.foreLink.quaternion);

  handle.flangeGroup.position.set(ch.flangePose.pos.x, ch.flangePose.pos.y, ch.flangePose.pos.z);
  handle.flangeGroup.quaternion.set(
    ch.flangePose.quat.x,
    ch.flangePose.quat.y,
    ch.flangePose.quat.z,
    ch.flangePose.quat.w,
  );

  // Toggle visible active EOAT toolhead
  for (const tid of ['PARALLEL_GRIPPER', 'INLINE_DRIVER', 'RIGHT_ANGLE_DRIVER'] as ToolId[]) {
    handle.tools[tid].root.visible = snap.activeTool === tid;
  }

  // Parallel gripper jaw opening: orange silicone inner pad faces sit at EXACTLY ±snap.jawGapM / 2!
  const gripVis = handle.tools.PARALLEL_GRIPPER;
  if (gripVis.jawLeft && gripVis.jawRight) {
    const jawCenterX = snap.jawGapM * 0.5 + 0.0085;
    gripVis.jawLeft.position.x = -jawCenterX;
    gripVis.jawRight.position.x = jawCenterX;
  }

  // Driver spindle rotation & status LED color
  const activeVis = handle.tools[snap.activeTool];
  if (activeVis.spindleGroup) {
    if (snap.activeTool === 'INLINE_DRIVER') {
      activeVis.spindleGroup.rotation.z = snap.spindleAngleRad;
    } else if (snap.activeTool === 'RIGHT_ANGLE_DRIVER') {
      activeVis.spindleGroup.rotation.y = snap.spindleAngleRad;
    }
  }
  if (activeVis.ledMat) {
    const col =
      snap.driverStatus === 'FAULT'
        ? '#ef4444'
        : snap.driverStatus === 'SEATED'
          ? '#10b981'
          : snap.driverStatus === 'DRIVING'
            ? '#38bdf8'
            : '#64748b';
    activeVis.ledMat.color.set(col);
    activeVis.ledMat.emissive.set(col);
    activeVis.ledMat.emissiveIntensity = snap.driverStatus === 'OFF' ? 0.1 : 1.6;
  }

  // Wrist-cam FOV frustum & optical lock ray
  const cam = snap.wristCam;
  if (showVisionCones && cam.active) {
    TMP_A.set(cam.origin.x, cam.origin.y, cam.origin.z);
    TMP_B.set(cam.target.x, cam.target.y, cam.target.z);
    TMP_DIR.subVectors(TMP_B, TMP_A);
    const len = Math.max(0.04, TMP_DIR.length());
    handle.camFrustum.position.copy(TMP_A);
    handle.camFrustum.quaternion.setFromUnitVectors(Z_AXIS, TMP_DIR.normalize());
    handle.camFrustum.scale.set(1, 1, len);
    handle.camFrustum.visible = true;

    const camCol =
      cam.status === 'SEAM_FAULT'
        ? '#ef4444'
        : cam.status === 'OCCLUDED'
          ? '#f59e0b'
          : cam.status === 'LOCKED'
            ? '#10b981'
            : '#38bdf8';
    handle.camFrustumMat.color.set(camCol);

    const posAttr = handle.camRayLine.geometry.getAttribute('position') as THREE.BufferAttribute;
    posAttr.setXYZ(0, cam.origin.x, cam.origin.y, cam.origin.z);
    posAttr.setXYZ(1, cam.target.x, cam.target.y, cam.target.z);
    posAttr.needsUpdate = true;
    (handle.camRayLine.material as THREE.LineBasicMaterial).color.set(camCol);
    handle.camRayLine.visible = true;
  } else {
    handle.camFrustum.visible = false;
    handle.camRayLine.visible = false;
  }

  // Optional Collision Capsules Verification Overlay
  for (let i = 0; i < handle.capsuleMeshes.length; i++) {
    const cm = handle.capsuleMeshes[i];
    const cap = ch.capsules[i];
    if (showCapsules && cap) {
      TMP_A.set(cap.a.x, cap.a.y, cap.a.z);
      TMP_B.set(cap.b.x, cap.b.y, cap.b.z);
      TMP_DIR.subVectors(TMP_B, TMP_A);
      const len = Math.max(0.005, TMP_DIR.length());
      cm.position.copy(TMP_A).add(TMP_B).multiplyScalar(0.5);
      cm.quaternion.setFromUnitVectors(Y_AXIS, TMP_DIR.normalize());
      cm.scale.set(cap.radius, len * 0.5 + cap.radius, cap.radius);
      cm.visible = true;
    } else {
      cm.visible = false;
    }
  }
}

/** Sync Head Stereo Camera multi-view inspection frustum (active during Sub-B Rotate-to-Inspect!) */
export function syncHeadCamVisual(
  torso: TorsoVisualHandle,
  headCam: HeadCamState,
  showVisionCones: boolean,
): void {
  if (showVisionCones && headCam.active) {
    TMP_A.set(headCam.origin.x, headCam.origin.y, headCam.origin.z);
    TMP_B.set(headCam.target.x, headCam.target.y, headCam.target.z);
    TMP_DIR.subVectors(TMP_B, TMP_A);
    const len = Math.max(0.08, TMP_DIR.length());
    torso.headCamFrustum.position.copy(TMP_A);
    torso.headCamFrustum.quaternion.setFromUnitVectors(Z_AXIS, TMP_DIR.normalize());
    torso.headCamFrustum.scale.set(1, 1, len);
    torso.headCamFrustum.visible = true;

    const col =
      headCam.status === 'SEAM_FAULT'
        ? '#ef4444'
        : headCam.status === 'VERIFIED'
          ? '#10b981'
          : '#38bdf8';
    torso.headCamFrustumMat.color.set(col);

    const posAttr = torso.headCamRayLine.geometry.getAttribute('position') as THREE.BufferAttribute;
    posAttr.setXYZ(0, headCam.origin.x, headCam.origin.y, headCam.origin.z);
    posAttr.setXYZ(1, headCam.target.x, headCam.target.y, headCam.target.z);
    posAttr.needsUpdate = true;
    (torso.headCamRayLine.material as THREE.LineBasicMaterial).color.set(col);
    torso.headCamRayLine.visible = true;
  } else {
    torso.headCamFrustum.visible = false;
    torso.headCamRayLine.visible = false;
  }
}
