import {
  buildFrameFromZ,
  mat3Mul,
  mat3MulVec,
  mat3ToQuat,
  mat3Transpose,
  quatToMat3,
  rotX,
  rotY,
  rotZ,
  vAdd,
  vCross,
  vDot,
  vLen,
  vNorm,
  vScale,
  vSub,
  type Mat3,
} from '../flatpack/kinematics.ts';
import { quatFromAxisAngle, quatMul } from './substationSpec.ts';
import type {
  Capsule3D,
  CoarseSubToolId,
  FineSubToolId,
  Pose3D,
  Quat,
  Vec3,
  VoltHotStickToolId,
  VoltLotoToolId,
} from './types.ts';

export { buildFrameFromZ, mat3Mul, mat3MulVec, mat3ToQuat, quatToMat3, vAdd, vCross, vDot, vLen, vNorm, vScale, vSub };
export type { Mat3 };

// ============================================================================
// 1. ATLAS-SUB — Heavy Substation Mobile Crane Manipulator (500 kg SWL, 6-DOF)
// ============================================================================
export const ATLAS_TURRET_H = 1.35;
export const ATLAS_L_BOOM = 3.2;
export const ATLAS_L_STICK_BASE = 2.4;
export const ATLAS_L_STICK_MAX_EXT = 2.1; // reaches 4.50 m HV gantry & 5.2 m lift apex cleanly!
export const ATLAS_WRIST_DROP = 0.28;

export interface AtlasFkResult {
  q: [number, number, number, number, number, number];
  turretPos: Vec3;
  elbowPos: Vec3;
  wristPos: Vec3;
  tcpPose: Pose3D;
  capsules: Capsule3D[];
}

export function computeAtlasSubFK(
  basePos: Vec3,
  baseYaw: number,
  q: [number, number, number, number, number, number],
  activeTool: CoarseSubToolId,
): AtlasFkResult {
  const [turretYaw, boomPitch, stickPitch, teleExt, wristYaw, tiltAngle] = q;
  const worldYaw = baseYaw + turretYaw;
  const radX = Math.sin(worldYaw);
  const radZ = Math.cos(worldYaw);

  const turretPos: Vec3 = { x: basePos.x, y: basePos.y + ATLAS_TURRET_H, z: basePos.z };
  const elbowPos: Vec3 = {
    x: turretPos.x + radX * ATLAS_L_BOOM * Math.cos(boomPitch),
    y: turretPos.y + ATLAS_L_BOOM * Math.sin(boomPitch),
    z: turretPos.z + radZ * ATLAS_L_BOOM * Math.cos(boomPitch),
  };

  const stickLen = ATLAS_L_STICK_BASE + Math.max(0, Math.min(ATLAS_L_STICK_MAX_EXT, teleExt));
  const stickGlobalPitch = boomPitch + stickPitch;
  const wristPos: Vec3 = {
    x: elbowPos.x + radX * stickLen * Math.cos(stickGlobalPitch),
    y: elbowPos.y + stickLen * Math.sin(stickGlobalPitch),
    z: elbowPos.z + radZ * stickLen * Math.cos(stickGlobalPitch),
  };

  const tcpPos: Vec3 = { x: wristPos.x, y: wristPos.y - ATLAS_WRIST_DROP, z: wristPos.z };
  const tcpQuat: Quat = quatMul(quatFromAxisAngle(0, 1, 0, worldYaw + wristYaw), quatFromAxisAngle(1, 0, 0, tiltAngle));

  const fwdX = Math.sin(baseYaw);
  const fwdZ = Math.cos(baseYaw);
  const capsules: Capsule3D[] = [
    {
      id: 'atlas_chassis',
      owner: 'ATLAS',
      a: { x: basePos.x - fwdX * 0.72, y: basePos.y + 0.52, z: basePos.z - fwdZ * 0.72 },
      b: { x: basePos.x + fwdX * 0.72, y: basePos.y + 0.52, z: basePos.z + fwdZ * 0.72 },
      radius: 0.48,
    },
    {
      id: 'atlas_turret',
      owner: 'ATLAS',
      a: { x: basePos.x, y: basePos.y + 0.78, z: basePos.z },
      b: { x: turretPos.x, y: turretPos.y + 0.16, z: turretPos.z },
      radius: 0.36,
    },
    {
      id: 'atlas_boom',
      owner: 'ATLAS',
      a: turretPos,
      b: elbowPos,
      radius: 0.14,
    },
    {
      id: 'atlas_stick',
      owner: 'ATLAS',
      a: elbowPos,
      b: wristPos,
      radius: 0.11,
    },
    {
      id: `atlas_${activeTool.toLowerCase()}`,
      owner: 'ATLAS',
      a: wristPos,
      b: tcpPos,
      radius: activeTool === 'BUSHING_VERTICAL_SLING' ? 0.11 : 0.15,
    },
  ];

  return { q, turretPos, elbowPos, wristPos, tcpPose: { pos: tcpPos, quat: tcpQuat }, capsules };
}

export function solveAtlasSubIK(
  basePos: Vec3,
  baseYaw: number,
  targetTcpPos: Vec3,
  targetWorldYaw: number,
  targetTiltRad: number,
  activeTool: CoarseSubToolId,
): AtlasFkResult | null {
  const wristTarget: Vec3 = { x: targetTcpPos.x, y: targetTcpPos.y + ATLAS_WRIST_DROP, z: targetTcpPos.z };
  const turretPos: Vec3 = { x: basePos.x, y: basePos.y + ATLAS_TURRET_H, z: basePos.z };
  const dx = wristTarget.x - turretPos.x;
  const dz = wristTarget.z - turretPos.z;
  const dy = wristTarget.y - turretPos.y;
  const horiz = Math.hypot(dx, dz);
  const worldYaw = horiz > 1e-4 ? Math.atan2(dx, dz) : baseYaw;
  const turretYaw = wrapPi(worldYaw - baseYaw);

  const dist = Math.hypot(horiz, dy);
  const L1 = ATLAS_L_BOOM;
  const maxReach = L1 + ATLAS_L_STICK_BASE + ATLAS_L_STICK_MAX_EXT - 0.04;
  if (dist > maxReach || dist < 0.75) return null;

  // Choose telescopic stick length smoothly so elbow stays comfortably high (over transformer/gantry!)
  const desiredL2 = Math.max(
    ATLAS_L_STICK_BASE,
    Math.min(ATLAS_L_STICK_BASE + ATLAS_L_STICK_MAX_EXT, dist * 0.56 + 0.55),
  );
  const minL2ForTriangle = Math.max(ATLAS_L_STICK_BASE, Math.abs(dist - L1) + 0.08);
  const L2 = Math.min(ATLAS_L_STICK_BASE + ATLAS_L_STICK_MAX_EXT, Math.max(desiredL2, minL2ForTriangle));
  const teleExt = Math.max(0, L2 - ATLAS_L_STICK_BASE);

  const cosAlpha = clamp((L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist), -1, 1);
  const cosBeta = clamp((L1 * L1 + L2 * L2 - dist * dist) / (2 * L1 * L2), -1, 1);
  const alpha = Math.acos(cosAlpha);
  const beta = Math.acos(cosBeta);

  const elev = Math.atan2(dy, horiz);
  const boomPitch = elev + alpha; // elbow-up configuration clears equipment cleanly!
  const stickPitch = beta - Math.PI;
  const wristYaw = wrapPi(targetWorldYaw - worldYaw);

  return computeAtlasSubFK(basePos, baseYaw, [turretYaw, boomPitch, stickPitch, teleExt, wristYaw, targetTiltRad], activeTool);
}

// ============================================================================
// 2. DEX-MECH — Mobile-Mast Dual 7-DOF SRS Precision Assembler (Mechanical/Dead Wiring)
// ============================================================================
export const DEX_BASE_W = 0.74;
export const DEX_BASE_L = 0.84;
export const DEX_SHOULDER_HALF_SPAN = 0.27;
export const DEX_SHOULDER_FWD_OFF = 0.09;
export const DEX_MAST_MIN_Y = 0.78; // lowers cleanly for ground-level IEEE 80 Cadweld rods!
export const DEX_MAST_MAX_Y = 3.25; // 3-stage telescoping aerial mast reaches 3.64 m HV bushing caps & Buchholz!
export const DEX_L_UPPER = 0.7;
export const DEX_L_FORE = 0.66;
export const DEX_L_WRIST = 0.08;

export interface DexBasePose {
  pos: Vec3;
  yaw: number;
  mastHeightM: number;
}

export const DEX_TOOL_TCP: Record<FineSubToolId, { offset: Vec3; radius: number }> = {
  PARALLEL_GRIPPER: { offset: { x: 0, y: 0, z: 0.14 }, radius: 0.032 },
  M16_TORQUE_WRENCH: { offset: { x: 0, y: 0, z: 0.25 }, radius: 0.03 },
  CADWELD_IGNITER: { offset: { x: 0, y: 0, z: 0.23 }, radius: 0.028 },
  HYDRAULIC_12T_CRIMPER: { offset: { x: 0, y: 0, z: 0.27 }, radius: 0.036 },
  BELLEVILLE_DRIVER: { offset: { x: 0, y: 0, z: 0.26 }, radius: 0.03 },
  VACUUM_OIL_COUPLER: { offset: { x: 0, y: 0, z: 0.22 }, radius: 0.034 },
};

export interface DexArmFkResult {
  q: [number, number, number, number, number, number, number];
  swivelPsi: number;
  shoulderPos: Vec3;
  elbowPos: Vec3;
  wristPos: Vec3;
  flangePose: Pose3D;
  tcpPose: Pose3D;
  capsules: Capsule3D[];
}

export function getDexShoulderPos(base: DexBasePose, arm: 'LEFT' | 'RIGHT'): Vec3 {
  const side = arm === 'LEFT' ? 1 : -1;
  const fwdX = Math.sin(base.yaw);
  const fwdZ = Math.cos(base.yaw);
  const leftX = Math.cos(base.yaw);
  const leftZ = -Math.sin(base.yaw);
  return {
    x: base.pos.x + fwdX * DEX_SHOULDER_FWD_OFF + leftX * (side * DEX_SHOULDER_HALF_SPAN),
    y: base.pos.y + base.mastHeightM,
    z: base.pos.z + fwdZ * DEX_SHOULDER_FWD_OFF + leftZ * (side * DEX_SHOULDER_HALF_SPAN),
  };
}

export function getDexBaseCapsules(base: DexBasePose): Capsule3D[] {
  const fwdX = Math.sin(base.yaw);
  const fwdZ = Math.cos(base.yaw);
  return [
    {
      id: 'dex_chassis',
      owner: 'DEX_BASE',
      a: { x: base.pos.x - fwdX * 0.28, y: base.pos.y + 0.18, z: base.pos.z - fwdZ * 0.28 },
      b: { x: base.pos.x + fwdX * 0.28, y: base.pos.y + 0.18, z: base.pos.z + fwdZ * 0.28 },
      radius: 0.26,
    },
    {
      id: 'dex_mast',
      owner: 'DEX_BASE',
      a: { x: base.pos.x, y: base.pos.y + 0.26, z: base.pos.z },
      b: { x: base.pos.x, y: base.pos.y + base.mastHeightM + 0.24, z: base.pos.z },
      radius: 0.14,
    },
  ];
}

export function computeDexArmFK(
  base: DexBasePose,
  arm: 'LEFT' | 'RIGHT',
  q: [number, number, number, number, number, number, number],
  tool: FineSubToolId,
  swivelPsi = 0.45,
): DexArmFkResult {
  const shoulderPos = getDexShoulderPos(base, arm);
  const rUpper = mat3Mul(mat3Mul(rotY(q[0]), rotX(q[1])), rotZ(q[2]));
  const elbowPos = vAdd(shoulderPos, vScale(rUpper.cz, DEX_L_UPPER));

  const rElbow = mat3Mul(rUpper, rotX(q[3]));
  const rFore = mat3Mul(rElbow, rotZ(q[4]));
  const wristPos = vAdd(elbowPos, vScale(rFore.cz, DEX_L_FORE));

  const rWrist = mat3Mul(rFore, rotX(q[5]));
  const rFlange = mat3Mul(rWrist, rotZ(q[6]));
  const flangePos = vAdd(wristPos, vScale(rFlange.cz, DEX_L_WRIST));

  const toolSpec = DEX_TOOL_TCP[tool];
  const tcpPos = vAdd(flangePos, mat3MulVec(rFlange, toolSpec.offset));
  const flangeQuat = mat3ToQuat(rFlange);

  const owner = arm === 'LEFT' ? 'DEX_L' : 'DEX_R';
  const pfx = arm === 'LEFT' ? 'dex_l' : 'dex_r';
  const capsules: Capsule3D[] = [
    { id: `${pfx}_upper`, owner, a: vAdd(shoulderPos, vScale(rUpper.cz, 0.06)), b: elbowPos, radius: 0.048 },
    { id: `${pfx}_fore`, owner, a: elbowPos, b: wristPos, radius: 0.042 },
    { id: `${pfx}_tool`, owner, a: flangePos, b: tcpPos, radius: toolSpec.radius },
  ];

  return {
    q,
    swivelPsi,
    shoulderPos,
    elbowPos,
    wristPos,
    flangePose: { pos: flangePos, quat: flangeQuat },
    tcpPose: { pos: tcpPos, quat: flangeQuat },
    capsules,
  };
}

export function solveDexArmIK(
  base: DexBasePose,
  arm: 'LEFT' | 'RIGHT',
  targetTcpPos: Vec3,
  targetToolAxisWorld: Vec3,
  tool: FineSubToolId,
  swivelPsi = 0.45,
): DexArmFkResult | null {
  const shoulderPos = getDexShoulderPos(base, arm);
  const rFlangeTarget = buildFrameFromZ(vNorm(targetToolAxisWorld), { x: 0, y: 1, z: 0 });
  const toolSpec = DEX_TOOL_TCP[tool];
  const targetFlangePos = vSub(targetTcpPos, mat3MulVec(rFlangeTarget, toolSpec.offset));
  const wristPos = vSub(targetFlangePos, vScale(rFlangeTarget.cz, DEX_L_WRIST));

  const u = vSub(wristPos, shoulderPos);
  const d = vLen(u);
  const maxD = DEX_L_UPPER + DEX_L_FORE - 0.015;
  const minD = Math.abs(DEX_L_UPPER - DEX_L_FORE) + 0.06;
  if (d > maxD || d < minD) return null;

  const uHat = vScale(u, 1 / d);
  const L1 = DEX_L_UPPER;
  const L2 = DEX_L_FORE;
  const cosAlpha = clamp((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1, 1);
  const sinAlpha = Math.sqrt(Math.max(0, 1 - cosAlpha * cosAlpha));
  const cosBeta = clamp((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2), -1, 1);
  const q3 = Math.PI - Math.acos(cosBeta);
  if (q3 < 0.04 || q3 > 2.85) return null;

  const upRef: Vec3 = Math.abs(uHat.y) < 0.96 ? { x: 0, y: 1, z: 0 } : { x: 0, y: 0, z: -1 };
  const n0 = vNorm(vSub(upRef, vScale(uHat, vDot(upRef, uHat))));
  const b0 = vCross(uHat, n0);
  const psiSigned = arm === 'LEFT' ? -swivelPsi : swivelPsi;
  const elbowDir = vAdd(vScale(n0, Math.cos(psiSigned)), vScale(b0, Math.sin(psiSigned)));
  const elbowPos = vAdd(shoulderPos, vAdd(vScale(uHat, L1 * cosAlpha), vScale(elbowDir, L1 * sinAlpha)));

  const zU = vNorm(vSub(elbowPos, shoulderPos));
  const zF = vNorm(vSub(wristPos, elbowPos));
  if (Math.sin(q3) < 1e-4) return null;
  const yU = vNorm(vSub(vScale(zU, Math.cos(q3)), zF));
  const xU = vNorm(vCross(yU, zU));
  const rUpper: Mat3 = { cx: xU, cy: yU, cz: zU };

  const sinQ1 = clamp(-rUpper.cz.y, -1, 1);
  const q1 = Math.asin(sinQ1);
  let q0 = 0;
  let q2 = 0;
  if (Math.abs(Math.cos(q1)) > 1e-4) {
    q0 = Math.atan2(rUpper.cz.x, rUpper.cz.z);
    q2 = Math.atan2(rUpper.cx.y, rUpper.cy.y);
  } else {
    q2 = Math.atan2(-rUpper.cy.x, rUpper.cx.x);
  }

  const rElbow = mat3Mul(rUpper, rotX(q3));
  const rRel = mat3Mul(mat3Transpose(rElbow), rFlangeTarget);
  const cosQ5 = clamp(rRel.cz.z, -1, 1);
  const q5 = Math.acos(cosQ5);
  let q4 = 0;
  let q6 = 0;
  if (Math.sin(q5) > 1e-4) {
    q4 = Math.atan2(rRel.cz.x, -rRel.cz.y);
    q6 = Math.atan2(rRel.cx.z, rRel.cy.z);
  } else {
    q6 = Math.atan2(rRel.cx.y, rRel.cx.x);
  }

  return computeDexArmFK(base, arm, [q0, q1, q2, q3, q4, q5, q6], tool, swivelPsi);
}

// ============================================================================
// 3. VOLT-TECH — HV Insulated Switching & ANSI/NETA Commissioning Rover
//    - 4-DOF ASTM F711 Telescoping Insulated Fiberglass (FRP) Hot-Stick Boom (1.15 -> 3.65 m)
//    - 6-DOF FRP-Jacketed LOTO / Breaker / NETA-Lead Manipulation Arm
// ============================================================================
export const VOLT_STICK_PIVOT_LOCAL: Vec3 = { x: 0.0, y: 0.78, z: -0.1 };
export const VOLT_STICK_MIN_LEN = 1.15;
export const VOLT_STICK_MAX_LEN = 4.35; // reaches 4.50 m GOAB & PPG clamps from > 2.2 m ground standoff!

export const VOLT_ARM_SHOULDER_LOCAL: Vec3 = { x: 0.24, y: 0.74, z: 0.28 };
export const VOLT_ARM_L1 = 0.85;
export const VOLT_ARM_L2 = 0.85;
export const VOLT_ARM_L_TIP = 0.14;

export interface VoltStickFkResult {
  q: [number, number, number, number];
  pivotPos: Vec3;
  midPos: Vec3;
  tipPos: Vec3;
  capsules: Capsule3D[];
}

export interface VoltArmFkResult {
  q: [number, number, number, number, number, number];
  shoulderPos: Vec3;
  elbowPos: Vec3;
  tipPos: Vec3;
  capsules: Capsule3D[];
}

function localToVoltWorld(basePos: Vec3, baseYaw: number, local: Vec3): Vec3 {
  const c = Math.cos(baseYaw);
  const s = Math.sin(baseYaw);
  // yaw=0 faces +Z; local +x is robot-left, +z is robot-forward
  return {
    x: basePos.x + local.z * s + local.x * c,
    y: basePos.y + local.y,
    z: basePos.z + local.z * c - local.x * s,
  };
}

export function computeVoltStickFK(
  basePos: Vec3,
  baseYaw: number,
  q: [number, number, number, number],
  tool: VoltHotStickToolId,
): VoltStickFkResult {
  const [turretYaw, pitch, extLen, _spin] = q;
  const pivotPos = localToVoltWorld(basePos, baseYaw, VOLT_STICK_PIVOT_LOCAL);
  const len = clamp(extLen, VOLT_STICK_MIN_LEN, VOLT_STICK_MAX_LEN);
  const worldYaw = baseYaw + turretYaw;
  const dir: Vec3 = {
    x: Math.sin(worldYaw) * Math.cos(pitch),
    y: Math.sin(pitch),
    z: Math.cos(worldYaw) * Math.cos(pitch),
  };
  const midPos = vAdd(pivotPos, vScale(dir, len * 0.45));
  const tipPos = vAdd(pivotPos, vScale(dir, len));

  const capsules: Capsule3D[] = [
    // Lower dielectric FRP mast sleeve (insulated!)
    { id: 'volt_frp_lower', owner: 'VOLT_STICK', a: pivotPos, b: midPos, radius: 0.042, insulated: true },
    // Upper telescoping ASTM F711 fiberglass rod + splined head (100% insulated!)
    {
      id: `volt_frp_${tool.toLowerCase()}`,
      owner: 'VOLT_STICK',
      a: midPos,
      b: tipPos,
      radius: 0.032,
      insulated: true,
    },
  ];
  return { q, pivotPos, midPos, tipPos, capsules };
}

export function solveVoltStickIK(
  basePos: Vec3,
  baseYaw: number,
  targetTipPos: Vec3,
  tool: VoltHotStickToolId,
  toolSpin = 0,
): VoltStickFkResult | null {
  const pivotPos = localToVoltWorld(basePos, baseYaw, VOLT_STICK_PIVOT_LOCAL);
  const delta = vSub(targetTipPos, pivotPos);
  const dist = vLen(delta);
  if (dist < VOLT_STICK_MIN_LEN || dist > VOLT_STICK_MAX_LEN) return null;
  const horiz = Math.hypot(delta.x, delta.z);
  const worldYaw = horiz > 1e-4 ? Math.atan2(delta.x, delta.z) : baseYaw;
  const turretYaw = wrapPi(worldYaw - baseYaw);
  const pitch = Math.atan2(delta.y, horiz);
  return computeVoltStickFK(basePos, baseYaw, [turretYaw, pitch, dist, toolSpin], tool);
}

export function computeVoltArmFK(
  basePos: Vec3,
  baseYaw: number,
  q: [number, number, number, number, number, number],
  tool: VoltLotoToolId,
): VoltArmFkResult {
  const [yawRel, shPitch, elPitch, wristPitch, _wYaw, _wRoll] = q;
  const shoulderPos = localToVoltWorld(basePos, baseYaw, VOLT_ARM_SHOULDER_LOCAL);
  const wYaw = baseYaw + yawRel;
  const rx = Math.sin(wYaw);
  const rz = Math.cos(wYaw);

  const elbowPos: Vec3 = {
    x: shoulderPos.x + rx * VOLT_ARM_L1 * Math.cos(shPitch),
    y: shoulderPos.y + VOLT_ARM_L1 * Math.sin(shPitch),
    z: shoulderPos.z + rz * VOLT_ARM_L1 * Math.cos(shPitch),
  };
  const g2 = shPitch + elPitch;
  const wristPos: Vec3 = {
    x: elbowPos.x + rx * VOLT_ARM_L2 * Math.cos(g2),
    y: elbowPos.y + VOLT_ARM_L2 * Math.sin(g2),
    z: elbowPos.z + rz * VOLT_ARM_L2 * Math.cos(g2),
  };
  const g3 = g2 + wristPitch;
  const tipPos: Vec3 = {
    x: wristPos.x + rx * VOLT_ARM_L_TIP * Math.cos(g3),
    y: wristPos.y + VOLT_ARM_L_TIP * Math.sin(g3),
    z: wristPos.z + rz * VOLT_ARM_L_TIP * Math.cos(g3),
  };

  const capsules: Capsule3D[] = [
    { id: 'volt_arm_upper', owner: 'VOLT_ARM', a: shoulderPos, b: elbowPos, radius: 0.044, insulated: true },
    { id: `volt_arm_${tool.toLowerCase()}`, owner: 'VOLT_ARM', a: elbowPos, b: tipPos, radius: 0.038, insulated: true },
  ];
  return { q, shoulderPos, elbowPos, tipPos, capsules };
}

export function solveVoltArmIK(
  basePos: Vec3,
  baseYaw: number,
  targetTipPos: Vec3,
  tool: VoltLotoToolId,
): VoltArmFkResult | null {
  const shoulderPos = localToVoltWorld(basePos, baseYaw, VOLT_ARM_SHOULDER_LOCAL);
  const dx = targetTipPos.x - shoulderPos.x;
  const dz = targetTipPos.z - shoulderPos.z;
  const dy = targetTipPos.y - shoulderPos.y;
  const horiz = Math.hypot(dx, dz);
  const wYaw = horiz > 1e-4 ? Math.atan2(dx, dz) : baseYaw;
  const yawRel = wrapPi(wYaw - baseYaw);

  // Pull back wrist by VOLT_ARM_L_TIP along horizontal radial axis so tool engages panel horizontally
  const rWrist = Math.max(0.05, horiz - VOLT_ARM_L_TIP);
  const dist = Math.hypot(rWrist, dy);
  const maxD = VOLT_ARM_L1 + VOLT_ARM_L2 - 0.01;
  if (dist > maxD || dist < 0.15) return null;

  const cosA = clamp((VOLT_ARM_L1 * VOLT_ARM_L1 + dist * dist - VOLT_ARM_L2 * VOLT_ARM_L2) / (2 * VOLT_ARM_L1 * dist), -1, 1);
  const cosB = clamp((VOLT_ARM_L1 * VOLT_ARM_L1 + VOLT_ARM_L2 * VOLT_ARM_L2 - dist * dist) / (2 * VOLT_ARM_L1 * VOLT_ARM_L2), -1, 1);
  const elev = Math.atan2(dy, rWrist);
  const shPitch = elev + Math.acos(cosA);
  const elPitch = Math.acos(cosB) - Math.PI;
  const wristPitch = -(shPitch + elPitch); // horizontal approach!

  return computeVoltArmFK(basePos, baseYaw, [yawRel, shPitch, elPitch, wristPitch, 0, 0], tool);
}

export function getVoltBaseCapsules(basePos: Vec3, baseYaw: number): Capsule3D[] {
  const fx = Math.sin(baseYaw);
  const fz = Math.cos(baseYaw);
  return [
    {
      id: 'volt_chassis',
      owner: 'VOLT_BASE',
      a: { x: basePos.x - fx * 0.34, y: basePos.y + 0.34, z: basePos.z - fz * 0.34 },
      b: { x: basePos.x + fx * 0.34, y: basePos.y + 0.34, z: basePos.z + fz * 0.34 },
      radius: 0.32,
      insulated: true,
    },
  ];
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

export function wrapPi(a: number): number {
  let r = (a + Math.PI) % (2 * Math.PI);
  if (r < 0) r += 2 * Math.PI;
  return r - Math.PI;
}
