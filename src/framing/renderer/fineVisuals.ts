import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { FINE_BASE_L, FINE_BASE_W, FINE_L_FORE, FINE_L_UPPER, FINE_L_WRIST } from '../fineKinematics.ts';
import type { ArmId, FineArmSnapshot, FineRobotSnapshot } from '../types.ts';
import { syncCapsulesGroup } from './coarseVisuals.ts';
import type { FramingMaterials } from './materials.ts';

const UP_Y = new THREE.Vector3(0, 1, 0);

function orientLink(mesh: THREE.Object3D, a: THREE.Vector3, b: THREE.Vector3): number {
  const dir = new THREE.Vector3().subVectors(b, a);
  const len = dir.length();
  mesh.position.addVectors(a, b).multiplyScalar(0.5);
  if (len > 1e-5) {
    mesh.quaternion.setFromUnitVectors(UP_Y, dir.clone().divideScalar(len));
  }
  return len;
}

export interface FineArmVisualHandle {
  root: THREE.Group;
  upperLink: THREE.Mesh;
  foreLink: THREE.Mesh;
  wristLink: THREE.Mesh;
  shoulderSphere: THREE.Mesh;
  elbowSphere: THREE.Mesh;
  wristSphere: THREE.Mesh;
  flangeGroup: THREE.Group;
  toolGripper: THREE.Group;
  gripJawL: THREE.Mesh;
  gripJawR: THREE.Mesh;
  toolSdws: THREE.Group;
  sdwsSpindle: THREE.Group;
  sdwsLedMat: THREE.MeshStandardMaterial;
  toolAngle: THREE.Group;
  angleSpindle: THREE.Group;
  angleLedMat: THREE.MeshStandardMaterial;
  toolDrill: THREE.Group;
  drillBit: THREE.Group;
  drillLedMat: THREE.MeshStandardMaterial;
  camCone: THREE.Mesh;
  camConeMat: THREE.MeshBasicMaterial;
}

export interface FineVisualHandle {
  root: THREE.Group;
  baseGroup: THREE.Group;
  outriggers: THREE.Mesh[];
  mastOuter: THREE.Mesh;
  mastInner: THREE.Mesh;
  torsoGroup: THREE.Group;
  headGroup: THREE.Group;
  laserBeam: THREE.Mesh;
  laserDot: THREE.Mesh;
  dustCloudGroup: THREE.Group;
  dustParticles: THREE.Mesh[];
  arms: { LEFT: FineArmVisualHandle; RIGHT: FineArmVisualHandle };
  capsuleGroup: THREE.Group;
}

function buildFineArmVisual(armId: ArmId, mats: FramingMaterials): FineArmVisualHandle {
  const root = new THREE.Group();
  const accentMat = armId === 'LEFT' ? mats.dexLeftCyan : mats.dexRightAmber;

  const upperLink = new THREE.Mesh(new THREE.CylinderGeometry(0.036, 0.042, FINE_L_UPPER, 16), mats.dexShell);
  upperLink.castShadow = true;
  const foreLink = new THREE.Mesh(new THREE.CylinderGeometry(0.029, 0.034, FINE_L_FORE, 16), mats.dexShell);
  foreLink.castShadow = true;
  const wristLink = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.028, FINE_L_WRIST, 14), mats.dexJoint);
  wristLink.castShadow = true;

  const shoulderSphere = new THREE.Mesh(new THREE.SphereGeometry(0.056, 16, 14), accentMat);
  const elbowSphere = new THREE.Mesh(new THREE.SphereGeometry(0.046, 16, 14), mats.dexJoint);
  const wristSphere = new THREE.Mesh(new THREE.SphereGeometry(0.036, 14, 12), accentMat);
  shoulderSphere.castShadow = true;
  elbowSphere.castShadow = true;

  root.add(upperLink, foreLink, wristLink, shoulderSphere, elbowSphere, wristSphere);

  // Flange & 4 Swappable Fine Construction EOATs
  const flangeGroup = new THREE.Group();
  const collar = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 0.022, 16), mats.dexSlate);
  collar.rotation.x = Math.PI / 2;
  flangeGroup.add(collar);

  // Wrist stereo inspection camera puck
  const camPuck = new THREE.Mesh(new RoundedBoxGeometry(0.048, 0.026, 0.032, 2, 0.005), mats.dexSlate);
  camPuck.position.set(0, 0.042, 0.02);
  flangeGroup.add(camPuck);

  // 1. PARALLEL_GRIPPER
  const toolGripper = new THREE.Group();
  const gBody = new THREE.Mesh(new RoundedBoxGeometry(0.088, 0.052, 0.064, 3, 0.01), mats.dexSlate);
  gBody.position.z = 0.045;
  const jawGeo = new THREE.BoxGeometry(0.014, 0.034, 0.068);
  const gripJawL = new THREE.Mesh(jawGeo, mats.dexRightAmber);
  const gripJawR = new THREE.Mesh(jawGeo, mats.dexRightAmber);
  gripJawL.position.set(-0.028, 0, 0.105);
  gripJawR.position.set(0.028, 0, 0.105);
  toolGripper.add(gBody, gripJawL, gripJawR);
  flangeGroup.add(toolGripper);

  // 2. SDWS_FRAMING_DRIVER (Inline T25 Structural Wood Screw Autoloader)
  const toolSdws = new THREE.Group();
  const sdwsMotor = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.028, 0.165, 16), mats.dexRightAmber);
  sdwsMotor.rotation.x = Math.PI / 2;
  sdwsMotor.position.z = 0.095;
  const sdwsMag = new THREE.Mesh(new RoundedBoxGeometry(0.026, 0.085, 0.048, 2, 0.005), mats.dexSlate);
  sdwsMag.position.set(0, -0.05, 0.145);
  const sdwsLedMat = new THREE.MeshStandardMaterial({ color: '#10b981', emissive: '#10b981', emissiveIntensity: 0.4 });
  const sdwsLed = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.01, 0.04), sdwsLedMat);
  sdwsLed.position.set(0, 0.028, 0.11);
  const sdwsSpindle = new THREE.Group();
  sdwsSpindle.position.z = 0.22;
  const sdwsBit = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.005, 0.095, 10), mats.hydraulicChrome);
  sdwsBit.rotation.x = Math.PI / 2;
  sdwsSpindle.add(sdwsBit);
  toolSdws.add(sdwsMotor, sdwsMag, sdwsLed, sdwsSpindle);
  flangeGroup.add(toolSdws);

  // 3. ANGLE_STUD_DRIVER (Compact 90° Bevel-Gear Framing Driver for Cripple & Corner Bays!)
  const toolAngle = new THREE.Group();
  const angBarrel = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.022, 0.165, 14), mats.angleDriverViolet);
  angBarrel.rotation.x = Math.PI / 2;
  angBarrel.position.z = 0.092;
  const angHead = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.045, 12), mats.dexSlate);
  angHead.position.set(0, -0.012, 0.175);
  const angleLedMat = new THREE.MeshStandardMaterial({ color: '#38bdf8', emissive: '#38bdf8', emissiveIntensity: 0.5 });
  const angLed = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.008, 0.036), angleLedMat);
  angLed.position.set(0, 0.022, 0.12);
  const angleSpindle = new THREE.Group();
  angleSpindle.position.set(0, -0.045, 0.175);
  const angBit = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.005, 0.044, 10), mats.hydraulicChrome);
  angleSpindle.add(angBit);
  toolAngle.add(angBarrel, angHead, angLed, angleSpindle);
  flangeGroup.add(toolAngle);

  // 4. ANCHOR_DRILL_DRIVER (Dust-Shrouded Rotary Hammer Concrete Drill + 1/2" Titen HD Impact!)
  const toolDrill = new THREE.Group();
  const drBody = new THREE.Mesh(new RoundedBoxGeometry(0.068, 0.072, 0.185, 3, 0.012), mats.drillTeal);
  drBody.position.z = 0.11;
  const drShroud = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.016, 0.088, 14), mats.dexSlate);
  drShroud.rotation.x = Math.PI / 2;
  drShroud.position.z = 0.245;
  const drillLedMat = new THREE.MeshStandardMaterial({ color: '#14b8a6', emissive: '#14b8a6', emissiveIntensity: 0.6 });
  const drLed = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.01, 0.045), drillLedMat);
  drLed.position.set(0, 0.038, 0.12);
  const drillBit = new THREE.Group();
  drillBit.position.z = 0.265;
  const bitMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.007, 0.007, 0.085, 10), mats.hydraulicChrome);
  bitMesh.rotation.x = Math.PI / 2;
  drillBit.add(bitMesh);
  toolDrill.add(drBody, drShroud, drLed, drillBit);
  flangeGroup.add(toolDrill);

  root.add(flangeGroup);

  // Wrist camera translucent inspection cone
  const camConeMat = new THREE.MeshBasicMaterial({
    color: '#38bdf8',
    transparent: true,
    opacity: 0.16,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const camCone = new THREE.Mesh(new THREE.ConeGeometry(0.095, 0.28, 16, 1, true), camConeMat);
  camCone.visible = false;
  root.add(camCone);

  return {
    root,
    upperLink,
    foreLink,
    wristLink,
    shoulderSphere,
    elbowSphere,
    wristSphere,
    flangeGroup,
    toolGripper,
    gripJawL,
    gripJawR,
    toolSdws,
    sdwsSpindle,
    sdwsLedMat,
    toolAngle,
    angleSpindle,
    angleLedMat,
    toolDrill,
    drillBit,
    drillLedMat,
    camCone,
    camConeMat,
  };
}

export function buildFineRobotVisual(mats: FramingMaterials): FineVisualHandle {
  const root = new THREE.Group();
  root.name = 'DEX_FRAME';

  // 1. Compact 0.68 m × 0.78 m Holonomic Mobile Outrigger Base
  const baseGroup = new THREE.Group();
  const deck = new THREE.Mesh(
    new RoundedBoxGeometry(FINE_BASE_W, 0.2, FINE_BASE_L, 4, 0.035),
    mats.dexSlate,
  );
  deck.position.y = 0.16;
  deck.castShadow = true;
  deck.receiveShadow = true;
  baseGroup.add(deck);

  const shellCap = new THREE.Mesh(
    new RoundedBoxGeometry(FINE_BASE_W - 0.04, 0.06, FINE_BASE_L - 0.04, 3, 0.02),
    mats.dexShell,
  );
  shellCap.position.y = 0.26;
  baseGroup.add(shellCap);

  // 4 Mecanum omni-wheels
  const wheelGeo = new THREE.CylinderGeometry(0.075, 0.075, 0.06, 16);
  wheelGeo.rotateZ(Math.PI / 2);
  for (const [wx, wz] of [
    [-0.3, -0.28],
    [0.3, -0.28],
    [-0.3, 0.28],
    [0.3, 0.28],
  ]) {
    const w = new THREE.Mesh(wheelGeo, mats.rubberPad);
    w.position.set(wx, 0.075, wz);
    w.castShadow = true;
    baseGroup.add(w);
  }

  // 4 Retractable leveling feet
  const outriggers: THREE.Mesh[] = [];
  const jackGeo = new THREE.CylinderGeometry(0.028, 0.036, 0.12, 12);
  for (const [ox, oz] of [
    [-0.29, -0.34],
    [0.29, -0.34],
    [-0.29, 0.34],
    [0.29, 0.34],
  ]) {
    const j = new THREE.Mesh(jackGeo, mats.dexLeftCyan);
    j.position.set(ox, 0.06, oz);
    baseGroup.add(j);
    outriggers.push(j);
  }

  // Telescoping vertical mast (outer fixed column + sliding inner stage)
  const mastOuter = new THREE.Mesh(new RoundedBoxGeometry(0.18, 0.78, 0.18, 3, 0.02), mats.dexSlate);
  mastOuter.position.y = 0.64;
  mastOuter.castShadow = true;
  const mastInner = new THREE.Mesh(new RoundedBoxGeometry(0.12, 1.12, 0.12, 2, 0.015), mats.hydraulicChrome);
  mastInner.position.y = 1.02;
  mastInner.castShadow = true;
  baseGroup.add(mastOuter, mastInner);
  root.add(baseGroup);

  // 2. Bimanual Torso + 6-Slot Waist Toolbelt
  const torsoGroup = new THREE.Group();
  const chest = new THREE.Mesh(new RoundedBoxGeometry(0.48, 0.36, 0.24, 4, 0.04), mats.dexShell);
  chest.castShadow = true;
  const chestCore = new THREE.Mesh(new RoundedBoxGeometry(0.24, 0.12, 0.26, 2, 0.02), mats.dexSlate);
  chestCore.position.y = 0.04;
  const belt = new THREE.Mesh(new RoundedBoxGeometry(0.46, 0.08, 0.28, 3, 0.02), mats.dexJoint);
  belt.position.y = -0.22;
  torsoGroup.add(chest, chestCore, belt);
  root.add(torsoGroup);

  // 3. Stereo Vision Head + Green Laser Plumb Projector
  const headGroup = new THREE.Group();
  const headPod = new THREE.Mesh(new RoundedBoxGeometry(0.24, 0.1, 0.12, 3, 0.025), mats.dexSlate);
  headPod.castShadow = true;
  const visorMat = new THREE.MeshStandardMaterial({
    color: '#38bdf8',
    emissive: '#0ea5e9',
    emissiveIntensity: 0.9,
    roughness: 0.15,
  });
  const visor = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.036, 0.02), visorMat);
  visor.position.set(0, 0.005, 0.056);
  headGroup.add(headPod, visor);
  root.add(headGroup);

  // Laser plumb & metrology scan beam
  const laserMat = new THREE.MeshBasicMaterial({
    color: '#10b981',
    transparent: true,
    opacity: 0.72,
    depthWrite: false,
  });
  const laserBeam = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 1.0, 8), laserMat);
  laserBeam.visible = false;
  const laserDot = new THREE.Mesh(
    new THREE.SphereGeometry(0.026, 12, 10),
    new THREE.MeshBasicMaterial({ color: '#34d399' }),
  );
  laserDot.visible = false;
  root.add(laserBeam, laserDot);

  // Concrete match-drilling dust-extraction puff particles
  const dustCloudGroup = new THREE.Group();
  dustCloudGroup.visible = false;
  const dustParticles: THREE.Mesh[] = [];
  const pGeo = new THREE.SphereGeometry(0.024, 8, 8);
  for (let i = 0; i < 8; i++) {
    const p = new THREE.Mesh(pGeo, mats.dustPuffMat);
    dustCloudGroup.add(p);
    dustParticles.push(p);
  }
  root.add(dustCloudGroup);

  const arms = {
    LEFT: buildFineArmVisual('LEFT', mats),
    RIGHT: buildFineArmVisual('RIGHT', mats),
  };
  root.add(arms.LEFT.root, arms.RIGHT.root);

  const capsuleGroup = new THREE.Group();
  capsuleGroup.visible = false;
  root.add(capsuleGroup);

  return {
    root,
    baseGroup,
    outriggers,
    mastOuter,
    mastInner,
    torsoGroup,
    headGroup,
    laserBeam,
    laserDot,
    dustCloudGroup,
    dustParticles,
    arms,
    capsuleGroup,
  };
}

function syncFineArmVisual(
  handle: FineArmVisualHandle,
  snap: FineArmSnapshot,
  showVisionCones: boolean,
): void {
  const ch = snap.chain;
  const pS = new THREE.Vector3(ch.shoulderPos.x, ch.shoulderPos.y, ch.shoulderPos.z);
  const pE = new THREE.Vector3(ch.elbowPos.x, ch.elbowPos.y, ch.elbowPos.z);
  const pW = new THREE.Vector3(ch.wristPos.x, ch.wristPos.y, ch.wristPos.z);
  const pF = new THREE.Vector3(ch.flangePose.pos.x, ch.flangePose.pos.y, ch.flangePose.pos.z);

  handle.shoulderSphere.position.copy(pS);
  handle.elbowSphere.position.copy(pE);
  handle.wristSphere.position.copy(pW);
  orientLink(handle.upperLink, pS, pE);
  orientLink(handle.foreLink, pE, pW);
  orientLink(handle.wristLink, pW, pF);

  handle.flangeGroup.position.copy(pF);
  handle.flangeGroup.quaternion.set(
    ch.flangePose.quat.x,
    ch.flangePose.quat.y,
    ch.flangePose.quat.z,
    ch.flangePose.quat.w,
  );

  handle.toolGripper.visible = snap.activeTool === 'PARALLEL_GRIPPER';
  handle.toolSdws.visible = snap.activeTool === 'SDWS_FRAMING_DRIVER';
  handle.toolAngle.visible = snap.activeTool === 'ANGLE_STUD_DRIVER';
  handle.toolDrill.visible = snap.activeTool === 'ANCHOR_DRILL_DRIVER';

  const statusColor =
    snap.driverStatus === 'FAULT'
      ? '#ef4444'
      : snap.driverStatus === 'DRILLING'
        ? '#14b8a6'
        : snap.driverStatus === 'DRIVING'
          ? '#f59e0b'
          : '#10b981';

  if (snap.activeTool === 'PARALLEL_GRIPPER') {
    const half = Math.max(0.015, snap.jawGapM * 0.5);
    handle.gripJawL.position.x = -half;
    handle.gripJawR.position.x = half;
  } else if (snap.activeTool === 'SDWS_FRAMING_DRIVER') {
    handle.sdwsSpindle.rotation.z = snap.spindleAngleRad;
    handle.sdwsLedMat.color.set(statusColor);
    handle.sdwsLedMat.emissive.set(statusColor);
    handle.sdwsLedMat.emissiveIntensity = snap.driverStatus === 'OFF' ? 0.2 : 1.5;
  } else if (snap.activeTool === 'ANGLE_STUD_DRIVER') {
    handle.angleSpindle.rotation.y = snap.spindleAngleRad;
    handle.angleLedMat.color.set(statusColor);
    handle.angleLedMat.emissive.set(statusColor);
    handle.angleLedMat.emissiveIntensity = snap.driverStatus === 'OFF' ? 0.2 : 1.5;
  } else if (snap.activeTool === 'ANCHOR_DRILL_DRIVER') {
    handle.drillBit.rotation.z = snap.spindleAngleRad;
    handle.drillLedMat.color.set(statusColor);
    handle.drillLedMat.emissive.set(statusColor);
    handle.drillLedMat.emissiveIntensity = snap.driverStatus === 'OFF' ? 0.2 : 1.8;
  }

  const showCam = showVisionCones && snap.wristCam.active;
  handle.camCone.visible = showCam;
  if (showCam) {
    const o = new THREE.Vector3(snap.wristCam.origin.x, snap.wristCam.origin.y, snap.wristCam.origin.z);
    const t = new THREE.Vector3(snap.wristCam.target.x, snap.wristCam.target.y, snap.wristCam.target.z);
    const dist = Math.min(0.45, Math.max(0.14, o.distanceTo(t)));
    const mid = new THREE.Vector3().lerpVectors(o, t, 0.5);
    handle.camCone.position.copy(mid);
    const dir = new THREE.Vector3().subVectors(o, t).normalize();
    handle.camCone.quaternion.setFromUnitVectors(UP_Y, dir);
    handle.camCone.scale.set(1, dist / 0.28, 1);
    handle.camConeMat.color.set(snap.wristCam.status === 'FAULT' ? '#ef4444' : '#38bdf8');
  }
}

export function syncFineRobotVisual(
  handle: FineVisualHandle,
  snap: FineRobotSnapshot,
  mats: FramingMaterials,
  showVisionCones: boolean,
  showCapsules: boolean,
  animTime: number,
): void {
  handle.baseGroup.position.set(snap.basePos.x, snap.basePos.y, snap.basePos.z);
  handle.baseGroup.rotation.y = snap.baseYaw;

  const jackY = snap.outriggersDeployed ? 0.06 : 0.13;
  for (const j of handle.outriggers) {
    j.position.y = jackY;
  }

  // Slide telescoping mast smoothly to shoulder height
  const innerLen = Math.max(0.3, snap.mastHeightM - 0.12);
  handle.mastInner.scale.set(1, innerLen / 1.12, 1);
  handle.mastInner.position.y = 0.22 + innerLen * 0.5;

  handle.torsoGroup.position.set(snap.torsoPos.x, snap.torsoPos.y, snap.torsoPos.z);
  handle.torsoGroup.rotation.y = snap.baseYaw;

  handle.headGroup.position.set(snap.headPos.x, snap.headPos.y, snap.headPos.z);
  handle.headGroup.lookAt(snap.headLookTarget.x, snap.headLookTarget.y, snap.headLookTarget.z);

  // Laser plumb metrology beam
  const showLaser = showVisionCones && snap.laserPlumbActive;
  handle.laserBeam.visible = showLaser;
  handle.laserDot.visible = showLaser;
  if (showLaser) {
    const a = new THREE.Vector3(snap.headPos.x, snap.headPos.y, snap.headPos.z);
    const b = new THREE.Vector3(snap.laserPlumbTarget.x, snap.laserPlumbTarget.y, snap.laserPlumbTarget.z);
    const len = orientLink(handle.laserBeam, a, b);
    handle.laserBeam.scale.set(1, len, 1);
    handle.laserDot.position.copy(b);
  }

  // Dust puff cloud during concrete anchor match-drilling
  handle.dustCloudGroup.visible = snap.dustPuffActive;
  if (snap.dustPuffActive) {
    handle.dustCloudGroup.position.set(snap.dustPuffPos.x, snap.dustPuffPos.y, snap.dustPuffPos.z);
    handle.dustParticles.forEach((p, idx) => {
      const phase = (animTime * 4.5 + idx * 0.78) % 1;
      const ang = idx * 0.8 + animTime * 3.2;
      const rad = 0.03 + phase * 0.095;
      p.position.set(Math.cos(ang) * rad, phase * 0.14, Math.sin(ang) * rad);
      const sc = 0.55 + (1 - phase) * 1.1;
      p.scale.setScalar(sc);
    });
  }

  syncFineArmVisual(handle.arms.LEFT, snap.arms.LEFT, showVisionCones);
  syncFineArmVisual(handle.arms.RIGHT, snap.arms.RIGHT, showVisionCones);

  handle.capsuleGroup.visible = showCapsules;
  if (showCapsules) {
    const allCaps = [
      ...snap.baseCapsules,
      ...snap.arms.LEFT.chain.capsules,
      ...snap.arms.RIGHT.chain.capsules,
    ];
    syncCapsulesGroup(handle.capsuleGroup, allCaps, mats.capsuleOverlayMat);
  }
}
