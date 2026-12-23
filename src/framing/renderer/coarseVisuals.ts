import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import type { Capsule3D, CoarseRobotSnapshot } from '../types.ts';
import type { FramingMaterials } from './materials.ts';

const UP_Y = new THREE.Vector3(0, 1, 0);

function orientLinkCylinder(mesh: THREE.Object3D, a: THREE.Vector3, b: THREE.Vector3): number {
  const dir = new THREE.Vector3().subVectors(b, a);
  const len = dir.length();
  mesh.position.addVectors(a, b).multiplyScalar(0.5);
  if (len > 1e-5) {
    mesh.quaternion.setFromUnitVectors(UP_Y, dir.clone().divideScalar(len));
  }
  return len;
}

export interface CoarseVisualHandle {
  root: THREE.Group;
  chassisGroup: THREE.Group;
  outriggerLegs: THREE.Group[];
  turretGroup: THREE.Group;
  beaconMat: THREE.MeshStandardMaterial;
  boomLink: THREE.Group;
  boomOuterMesh: THREE.Mesh;
  boomPistonMesh: THREE.Mesh;
  stickLink: THREE.Group;
  stickOuterMesh: THREE.Mesh;
  stickInnerMesh: THREE.Mesh;
  elbowJointMesh: THREE.Mesh;
  wristJointMesh: THREE.Mesh;
  eoatGroup: THREE.Group;
  toolGrapple: THREE.Group;
  grappleJawL: THREE.Mesh;
  grappleJawR: THREE.Mesh;
  toolSpreader: THREE.Group;
  spreaderBarMesh: THREE.Mesh;
  spreaderClampL: THREE.Group;
  spreaderClampR: THREE.Group;
  toolRam: THREE.Group;
  ramPadMat: THREE.MeshStandardMaterial;
  capsuleGroup: THREE.Group;
}

export function buildCoarseRobotVisual(mats: FramingMaterials): CoarseVisualHandle {
  const root = new THREE.Group();
  root.name = 'ATLAS_FRAME';

  // 1. Heavy Mobile Tracked/Outrigger Chassis
  const chassisGroup = new THREE.Group();
  const baseBody = new THREE.Mesh(new RoundedBoxGeometry(1.18, 0.34, 1.56, 4, 0.04), mats.atlasSlate);
  baseBody.position.y = 0.38;
  baseBody.castShadow = true;
  baseBody.receiveShadow = true;
  chassisGroup.add(baseBody);

  // Amber safety side bumpers
  const bumperGeo = new RoundedBoxGeometry(1.24, 0.14, 1.62, 3, 0.03);
  const bumper = new THREE.Mesh(bumperGeo, mats.atlasAmber);
  bumper.position.y = 0.28;
  bumper.castShadow = true;
  chassisGroup.add(bumper);

  // Dual heavy crawler track pods
  const trackGeo = new RoundedBoxGeometry(0.24, 0.28, 1.52, 4, 0.08);
  for (const sx of [-0.52, 0.52]) {
    const track = new THREE.Mesh(trackGeo, mats.atlasDark);
    track.position.set(sx, 0.14, 0);
    track.castShadow = true;
    chassisGroup.add(track);
  }

  // 4 Hydraulic Leveling Outriggers (extend downward when deployed)
  const outriggerLegs: THREE.Group[] = [];
  for (const [ox, oz] of [
    [-0.64, -0.72],
    [0.64, -0.72],
    [-0.64, 0.72],
    [0.64, 0.72],
  ]) {
    const leg = new THREE.Group();
    const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 0.32, 12), mats.hydraulicChrome);
    strut.position.y = 0.16;
    const pad = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.04, 0.2), mats.rubberPad);
    pad.position.y = 0.02;
    leg.add(strut, pad);
    leg.position.set(ox, 0.0, oz);
    chassisGroup.add(leg);
    outriggerLegs.push(leg);
  }

  // Slewing ring pedestal
  const slewRing = new THREE.Mesh(new THREE.CylinderGeometry(0.38, 0.44, 0.22, 24), mats.atlasDark);
  slewRing.position.y = 0.64;
  slewRing.castShadow = true;
  chassisGroup.add(slewRing);
  root.add(chassisGroup);

  // 2. Slewing Turret Housing + Counterweight + Status Beacon
  const turretGroup = new THREE.Group();
  const turretBody = new THREE.Mesh(new RoundedBoxGeometry(0.76, 0.54, 0.92, 4, 0.05), mats.atlasAmber);
  turretBody.position.set(0, 0.06, -0.14);
  turretBody.castShadow = true;
  turretGroup.add(turretBody);

  const counterWeight = new THREE.Mesh(new RoundedBoxGeometry(0.82, 0.42, 0.32, 4, 0.05), mats.atlasSlate);
  counterWeight.position.set(0, 0.02, -0.62);
  counterWeight.castShadow = true;
  turretGroup.add(counterWeight);

  const beaconMat = new THREE.MeshStandardMaterial({
    color: '#fbbf24',
    emissive: '#f59e0b',
    emissiveIntensity: 1.4,
    roughness: 0.2,
  });
  const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.065, 0.11, 14), beaconMat);
  beacon.position.set(0.28, 0.38, -0.44);
  turretGroup.add(beacon);
  root.add(turretGroup);

  // 3. Articulated Main Boom + Hydraulic Lift Piston
  const boomLink = new THREE.Group();
  const boomOuterMesh = new THREE.Mesh(new THREE.BoxGeometry(0.2, 1.0, 0.24), mats.atlasAmber);
  boomOuterMesh.castShadow = true;
  boomLink.add(boomOuterMesh);

  const boomPistonMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.85, 12), mats.hydraulicChrome);
  boomPistonMesh.position.set(0, -0.1, 0.16);
  boomLink.add(boomPistonMesh);
  root.add(boomLink);

  // 4. Telescoping Stick Boom (Outer Slate Sleeve + Inner Chrome Telescopic Stage)
  const stickLink = new THREE.Group();
  const stickOuterMesh = new THREE.Mesh(new THREE.BoxGeometry(0.16, 1.0, 0.18), mats.atlasSlate);
  stickOuterMesh.castShadow = true;
  const stickInnerMesh = new THREE.Mesh(new THREE.BoxGeometry(0.11, 1.0, 0.12), mats.hydraulicChrome);
  stickInnerMesh.castShadow = true;
  stickLink.add(stickOuterMesh, stickInnerMesh);
  root.add(stickLink);

  // Joint pivot housings
  const elbowJointMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.14, 0.28, 18), mats.atlasDark);
  elbowJointMesh.rotation.z = Math.PI / 2;
  elbowJointMesh.castShadow = true;
  const wristJointMesh = new THREE.Mesh(new THREE.SphereGeometry(0.11, 16, 14), mats.atlasDark);
  wristJointMesh.castShadow = true;
  root.add(elbowJointMesh, wristJointMesh);

  // 5. Swappable Coarse EOAT Group at TCP
  const eoatGroup = new THREE.Group();

  // 5a. BEAM_GRAPPLE
  const toolGrapple = new THREE.Group();
  const gStem = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.06, 0.22, 14), mats.atlasDark);
  gStem.position.y = 0.15;
  const gHead = new THREE.Mesh(new RoundedBoxGeometry(0.32, 0.08, 0.16, 3, 0.02), mats.atlasAmber);
  gHead.position.y = 0.05;
  const jawGeo = new THREE.BoxGeometry(0.04, 0.12, 0.14);
  const grappleJawL = new THREE.Mesh(jawGeo, mats.atlasSlate);
  const grappleJawR = new THREE.Mesh(jawGeo, mats.atlasSlate);
  grappleJawL.position.set(-0.08, -0.02, 0);
  grappleJawR.position.set(0.08, -0.02, 0);
  toolGrapple.add(gStem, gHead, grappleJawL, grappleJawR);
  eoatGroup.add(toolGrapple);

  // 5b. WALL_SPREADER (Wide 2-Point Balanced Top-Plate Tilt-Up Spreader Beam!)
  const toolSpreader = new THREE.Group();
  const sStem = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.065, 0.22, 14), mats.atlasDark);
  sStem.position.y = 0.22;
  const spreaderBarMesh = new THREE.Mesh(new RoundedBoxGeometry(2.1, 0.11, 0.11, 3, 0.02), mats.atlasAmber);
  spreaderBarMesh.position.y = 0.1;
  spreaderBarMesh.castShadow = true;

  const makeWallClamp = () => {
    const cg = new THREE.Group();
    const housing = new THREE.Mesh(new RoundedBoxGeometry(0.14, 0.12, 0.18, 3, 0.02), mats.atlasSlate);
    const padF = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.14, 0.03), mats.rubberPad);
    padF.position.set(0, -0.09, 0.065);
    const padB = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.14, 0.03), mats.rubberPad);
    padB.position.set(0, -0.09, -0.065);
    cg.add(housing, padF, padB);
    return cg;
  };
  const spreaderClampL = makeWallClamp();
  const spreaderClampR = makeWallClamp();
  spreaderClampL.position.set(-1.02, 0.02, 0);
  spreaderClampR.position.set(1.02, 0.02, 0);
  toolSpreader.add(sStem, spreaderBarMesh, spreaderClampL, spreaderClampR);
  eoatGroup.add(toolSpreader);

  // 5c. PROOF_LOAD_RAM (Calibrated 600 N Lateral Load-Cell Actuator + Persuader Pad)
  const toolRam = new THREE.Group();
  const ramBody = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.065, 0.34, 16), mats.atlasSlate);
  ramBody.rotation.x = Math.PI / 2;
  ramBody.position.z = -0.14;
  const ramRod = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 0.2, 14), mats.hydraulicChrome);
  ramRod.rotation.x = Math.PI / 2;
  ramRod.position.z = 0.04;
  const ramPadMat = new THREE.MeshStandardMaterial({
    color: '#f97316',
    emissive: '#f59e0b',
    emissiveIntensity: 0.4,
    roughness: 0.55,
  });
  const ramPad = new THREE.Mesh(new RoundedBoxGeometry(0.24, 0.18, 0.045, 3, 0.015), ramPadMat);
  ramPad.position.z = 0.13;
  toolRam.add(ramBody, ramRod, ramPad);
  eoatGroup.add(toolRam);

  root.add(eoatGroup);

  const capsuleGroup = new THREE.Group();
  capsuleGroup.visible = false;
  root.add(capsuleGroup);

  return {
    root,
    chassisGroup,
    outriggerLegs,
    turretGroup,
    beaconMat,
    boomLink,
    boomOuterMesh,
    boomPistonMesh,
    stickLink,
    stickOuterMesh,
    stickInnerMesh,
    elbowJointMesh,
    wristJointMesh,
    eoatGroup,
    toolGrapple,
    grappleJawL,
    grappleJawR,
    toolSpreader,
    spreaderBarMesh,
    spreaderClampL,
    spreaderClampR,
    toolRam,
    ramPadMat,
    capsuleGroup,
  };
}

export function syncCoarseRobotVisual(
  handle: CoarseVisualHandle,
  snap: CoarseRobotSnapshot,
  mats: FramingMaterials,
  showCapsules: boolean,
  animTime: number,
): void {
  const c = snap.chain;
  handle.chassisGroup.position.set(c.basePos.x, c.basePos.y, c.basePos.z);
  handle.chassisGroup.rotation.y = c.baseYaw;

  const legDrop = c.outriggersDeployed ? 0.0 : 0.16;
  for (const leg of handle.outriggerLegs) {
    leg.position.y = legDrop;
  }

  handle.turretGroup.position.set(c.turretPos.x, c.turretPos.y - 0.12, c.turretPos.z);
  handle.turretGroup.rotation.y = c.baseYaw + c.q[0];

  // Beacon pulses faster during heavy wall lift or 600 N proof-load push
  const pulseSpeed = snap.holdingWallId || c.appliedForceN > 10 ? 9.5 : 3.0;
  handle.beaconMat.emissiveIntensity = 0.8 + 0.9 * (0.5 + 0.5 * Math.sin(animTime * pulseSpeed));

  const pTurret = new THREE.Vector3(c.turretPos.x, c.turretPos.y, c.turretPos.z);
  const pElbow = new THREE.Vector3(c.elbowPos.x, c.elbowPos.y, c.elbowPos.z);
  const pWrist = new THREE.Vector3(c.wristPos.x, c.wristPos.y, c.wristPos.z);

  const boomLen = orientLinkCylinder(handle.boomLink, pTurret, pElbow);
  handle.boomOuterMesh.scale.set(1, boomLen, 1);
  handle.boomPistonMesh.scale.set(1, boomLen * 0.62, 1);

  const stickLen = orientLinkCylinder(handle.stickLink, pElbow, pWrist);
  handle.stickOuterMesh.scale.set(1, Math.min(stickLen, 2.25), 1);
  handle.stickOuterMesh.position.y = -stickLen * 0.5 + Math.min(stickLen, 2.25) * 0.5;
  handle.stickInnerMesh.scale.set(1, stickLen * 0.96, 1);

  handle.elbowJointMesh.position.copy(pElbow);
  handle.elbowJointMesh.rotation.set(0, c.baseYaw + c.q[0], Math.PI / 2);
  handle.wristJointMesh.position.copy(pWrist);

  // Sync EOAT pose & active tool visibility
  handle.eoatGroup.position.set(c.tcpPose.pos.x, c.tcpPose.pos.y, c.tcpPose.pos.z);
  handle.eoatGroup.quaternion.set(c.tcpPose.quat.x, c.tcpPose.quat.y, c.tcpPose.quat.z, c.tcpPose.quat.w);

  handle.toolGrapple.visible = c.activeTool === 'BEAM_GRAPPLE';
  handle.toolSpreader.visible = c.activeTool === 'WALL_SPREADER';
  handle.toolRam.visible = c.activeTool === 'PROOF_LOAD_RAM';

  if (c.activeTool === 'BEAM_GRAPPLE') {
    const gap = Math.max(0.03, c.clampJawOpenM * 0.5);
    handle.grappleJawL.position.x = -gap;
    handle.grappleJawR.position.x = gap;
  } else if (c.activeTool === 'WALL_SPREADER') {
    const span = Math.max(0.8, c.spreaderSpanM);
    handle.spreaderBarMesh.scale.set(span / 2.1, 1, 1);
    handle.spreaderClampL.position.x = -span * 0.5;
    handle.spreaderClampR.position.x = span * 0.5;
  } else if (c.activeTool === 'PROOF_LOAD_RAM') {
    handle.ramPadMat.emissiveIntensity = 0.35 + (c.appliedForceN / 600) * 1.9;
  }

  handle.capsuleGroup.visible = showCapsules;
  if (showCapsules) {
    syncCapsulesGroup(handle.capsuleGroup, c.capsules, mats.capsuleOverlayMat);
  }
}

export function syncCapsulesGroup(
  group: THREE.Group,
  capsules: Capsule3D[],
  mat: THREE.Material,
): void {
  while (group.children.length < capsules.length) {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 10, 1, true), mat);
    group.add(m);
  }
  for (let i = 0; i < group.children.length; i++) {
    const mesh = group.children[i] as THREE.Mesh;
    if (i >= capsules.length) {
      mesh.visible = false;
      continue;
    }
    const cap = capsules[i];
    mesh.visible = true;
    const a = new THREE.Vector3(cap.a.x, cap.a.y, cap.a.z);
    const b = new THREE.Vector3(cap.b.x, cap.b.y, cap.b.z);
    const len = orientLinkCylinder(mesh, a, b);
    mesh.scale.set(cap.radius, Math.max(0.04, len + cap.radius * 1.4), cap.radius);
  }
}
