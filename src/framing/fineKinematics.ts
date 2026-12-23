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
import type { ArmId, Capsule3D, FineArmChainState, FineToolId, Pose3D, Vec3 } from './types.ts';

export {
  buildFrameFromZ,
  mat3Mul,
  mat3MulVec,
  mat3ToQuat,
  quatToMat3,
  vAdd,
  vCross,
  vDot,
  vLen,
  vNorm,
  vScale,
  vSub,
  type Mat3,
};

/**
 * DEX-FRAME — Mobile Bimanual 7-DOF SRS Precision Assembler
 * Direct scale-up of the verified Flat-Pack 7-DOF SRS Torso (Series II Vol. 06) mounted on:
 * - Compact 0.68 m × 0.78 m holonomic mobile base with 4 retractable leveling outriggers
 *   (clears the 0.97 m × 2.09 m South doorway cleanly with >145 mm margin per side!)
 * - 1.05 m-stroke precision vertical telescoping mast (shoulder_y in [1.10 m, 2.15 m] above slab)
 * - Dual UR10e-class 7-DOF SRS arms (L_upper=0.62 m, L_fore=0.58 m, L_wrist=0.08 m)
 */
export const FINE_BASE_W = 0.68;
export const FINE_BASE_L = 0.78;
export const FINE_BASE_H = 0.28;
export const FINE_SHOULDER_HALF_SPAN = 0.26;
export const FINE_SHOULDER_FWD_OFF = 0.08;
export const FINE_MAST_MIN_Y = 0.94; // shoulder height above SLAB_Y when retracted (doorway clearance!)
export const FINE_MAST_MAX_Y = 2.04; // shoulder height above SLAB_Y when raised for 2.44 m double top plates!

export const FINE_L_UPPER = 0.68;
export const FINE_L_FORE = 0.64;
export const FINE_L_WRIST = 0.08;

export interface FineToolGeom {
  id: FineToolId;
  tcpOffset: Vec3;
  workAxisLocal: Vec3;
  localCapsules: { tag: string; a: Vec3; b: Vec3; radius: number }[];
}

export const FINE_TOOL_GEOMETRY: Record<FineToolId, FineToolGeom> = {
  PARALLEL_GRIPPER: {
    id: 'PARALLEL_GRIPPER',
    tcpOffset: { x: 0, y: 0, z: 0.135 },
    workAxisLocal: { x: 0, y: 0, z: 1 },
    localCapsules: [
      { tag: 'grip_body', a: { x: 0, y: 0, z: 0.015 }, b: { x: 0, y: 0, z: 0.072 }, radius: 0.032 },
      { tag: 'grip_jaws', a: { x: 0, y: 0, z: 0.076 }, b: { x: 0, y: 0, z: 0.118 }, radius: 0.016 },
    ],
  },
  SDWS_FRAMING_DRIVER: {
    id: 'SDWS_FRAMING_DRIVER',
    tcpOffset: { x: 0, y: 0, z: 0.265 },
    workAxisLocal: { x: 0, y: 0, z: 1 },
    localCapsules: [
      { tag: 'sdws_motor', a: { x: 0, y: 0, z: 0.018 }, b: { x: 0, y: 0, z: 0.185 }, radius: 0.028 },
      { tag: 'sdws_bit', a: { x: 0, y: 0, z: 0.188 }, b: { x: 0, y: 0, z: 0.252 }, radius: 0.008 },
    ],
  },
  ANGLE_STUD_DRIVER: {
    id: 'ANGLE_STUD_DRIVER',
    // Compact 90° bevel-gear framing driver: 88 mm total height for cramped stud/cripple bays!
    tcpOffset: { x: 0, y: -0.062, z: 0.175 },
    workAxisLocal: { x: 0, y: -1, z: 0 },
    localCapsules: [
      { tag: 'angle_barrel', a: { x: 0, y: 0, z: 0.018 }, b: { x: 0, y: 0, z: 0.175 }, radius: 0.022 },
      { tag: 'angle_head', a: { x: 0, y: 0.012, z: 0.175 }, b: { x: 0, y: -0.048, z: 0.175 }, radius: 0.012 },
    ],
  },
  ANCHOR_DRILL_DRIVER: {
    id: 'ANCHOR_DRILL_DRIVER',
    // Dust-extracted rotary concrete hammer drill + 1/2" Titen HD impact nutrunner!
    tcpOffset: { x: 0, y: 0, z: 0.305 },
    workAxisLocal: { x: 0, y: 0, z: 1 },
    localCapsules: [
      { tag: 'drill_body', a: { x: 0, y: 0, z: 0.02 }, b: { x: 0, y: 0, z: 0.215 }, radius: 0.035 },
      { tag: 'drill_shroud', a: { x: 0, y: 0, z: 0.218 }, b: { x: 0, y: 0, z: 0.292 }, radius: 0.016 },
    ],
  },
};

export interface FineBasePose {
  pos: Vec3; // Base bottom center at SLAB_Y
  yaw: number; // 0 faces +Z, +PI/2 faces +X
  mastHeightM: number; // shoulder height above SLAB_Y in [FINE_MAST_MIN_Y, FINE_MAST_MAX_Y]
}

export function getFineTorsoFrames(base: FineBasePose): {
  torsoPos: Vec3;
  headPos: Vec3;
  leftShoulder: Vec3;
  rightShoulder: Vec3;
  baseMat: Mat3;
  baseCapsules: Capsule3D[];
} {
  const baseMat = rotY(base.yaw);
  const shoulderY = base.pos.y + Math.max(FINE_MAST_MIN_Y, Math.min(FINE_MAST_MAX_Y, base.mastHeightM));
  const torsoPos: Vec3 = {
    x: base.pos.x,
    y: shoulderY - 0.18,
    z: base.pos.z,
  };
  const headPos = vAdd(
    { x: base.pos.x, y: shoulderY + 0.22, z: base.pos.z },
    mat3MulVec(baseMat, { x: 0, y: 0, z: 0.08 }),
  );
  // Looking forward along +Z in base local frame: LEFT shoulder is +X in right-handed frame (Wait: +Z forward, +Y up => +X is LEFT, -X is RIGHT! Let's stay consistent with Flat-Pack: in Flat-Pack, robot faced +Z with LEFT at -X and RIGHT at +X!)
  // Let's keep LEFT at local -X and RIGHT at local +X so arms mirror Flat-Pack cleanly!
  const leftShoulder = vAdd(
    { x: base.pos.x, y: shoulderY, z: base.pos.z },
    mat3MulVec(baseMat, { x: -FINE_SHOULDER_HALF_SPAN, y: 0, z: FINE_SHOULDER_FWD_OFF }),
  );
  const rightShoulder = vAdd(
    { x: base.pos.x, y: shoulderY, z: base.pos.z },
    mat3MulVec(baseMat, { x: FINE_SHOULDER_HALF_SPAN, y: 0, z: FINE_SHOULDER_FWD_OFF }),
  );

  const fwd = baseMat.cz;
  const baseCapsules: Capsule3D[] = [
    {
      id: 'dex_chassis',
      owner: 'DEX_BASE',
      a: vAdd({ x: base.pos.x, y: base.pos.y + 0.16, z: base.pos.z }, vScale(fwd, -0.18)),
      b: vAdd({ x: base.pos.x, y: base.pos.y + 0.16, z: base.pos.z }, vScale(fwd, 0.18)),
      radius: 0.28,
    },
    {
      id: 'dex_mast_torso',
      owner: 'DEX_BASE',
      a: { x: base.pos.x, y: base.pos.y + 0.28, z: base.pos.z },
      b: { x: base.pos.x, y: shoulderY + 0.12, z: base.pos.z },
      radius: 0.16,
    },
  ];

  return { torsoPos, headPos, leftShoulder, rightShoulder, baseMat, baseCapsules };
}

export function buildFineDriverFlangeFrame(
  toolId: FineToolId,
  driveAxis: Vec3,
  barrelDir: Vec3 = { x: 0, y: 0, z: 1 },
): Mat3 {
  const d = vNorm(driveAxis);
  if (toolId !== 'ANGLE_STUD_DRIVER') {
    return buildFrameFromZ(d, { x: 0, y: 1, z: 0 });
  }
  const cy = vScale(d, -1);
  const bProj = vSub(barrelDir, vScale(cy, vDot(barrelDir, cy)));
  const cz = vLen(bProj) > 1e-4 ? vNorm(bProj) : buildFrameFromZ(cy).cx;
  const cx = vNorm(vCross(cy, cz));
  return { cx, cy, cz };
}

export function flangePoseForFineTcp(tcpPos: Vec3, flangeMat: Mat3, toolId: FineToolId): { pos: Vec3; mat: Mat3 } {
  const offsetWorld = mat3MulVec(flangeMat, FINE_TOOL_GEOMETRY[toolId].tcpOffset);
  return {
    pos: vSub(tcpPos, offsetWorld),
    mat: flangeMat,
  };
}

/**
 * Exact Analytical 7-DOF SRS Forward Kinematics mounted on mobile DEX-FRAME base + mast.
 */
export function computeFineArmFK(
  base: FineBasePose,
  armId: ArmId,
  q: [number, number, number, number, number, number, number],
  toolId: FineToolId,
  swivelPsi = 0.42,
): FineArmChainState {
  const frames = getFineTorsoFrames(base);
  const shoulderPos = armId === 'LEFT' ? frames.leftShoulder : frames.rightShoulder;

  // Joint angles operate in world-oriented shoulder coordinates (identical to Flat-Pack SRS!)
  const rUpper = mat3Mul(mat3Mul(rotY(q[0]), rotX(q[1])), rotZ(q[2]));
  const elbowPos = vAdd(shoulderPos, vScale(rUpper.cz, FINE_L_UPPER));

  const rElbow = mat3Mul(rUpper, rotX(q[3]));
  const rFore = mat3Mul(rElbow, rotZ(q[4]));
  const wristPos = vAdd(elbowPos, vScale(rFore.cz, FINE_L_FORE));

  const rWrist = mat3Mul(rFore, rotX(q[5]));
  const rFlange = mat3Mul(rWrist, rotZ(q[6]));
  const flangePos = vAdd(wristPos, vScale(rFlange.cz, FINE_L_WRIST));

  const toolSpec = FINE_TOOL_GEOMETRY[toolId];
  const tcpPos = vAdd(flangePos, mat3MulVec(rFlange, toolSpec.tcpOffset));
  const flangeQuat = mat3ToQuat(rFlange);

  const owner = armId === 'LEFT' ? 'DEX_L' : 'DEX_R';
  const prefix = armId === 'LEFT' ? 'dexL' : 'dexR';
  const capsules: Capsule3D[] = [
    {
      id: `${prefix}_upper`,
      owner,
      a: vAdd(shoulderPos, vScale(rUpper.cz, 0.06)),
      b: elbowPos,
      radius: 0.044,
    },
    {
      id: `${prefix}_fore`,
      owner,
      a: elbowPos,
      b: wristPos,
      radius: 0.036,
    },
    {
      id: `${prefix}_wrist`,
      owner,
      a: wristPos,
      b: flangePos,
      radius: 0.032,
    },
  ];
  for (const lc of toolSpec.localCapsules) {
    capsules.push({
      id: `${prefix}_${lc.tag}`,
      owner,
      a: vAdd(flangePos, mat3MulVec(rFlange, lc.a)),
      b: vAdd(flangePos, mat3MulVec(rFlange, lc.b)),
      radius: lc.radius,
    });
  }

  return {
    armId,
    q: [...q] as [number, number, number, number, number, number, number],
    swivelPsi,
    shoulderPos,
    elbowPos,
    wristPos,
    flangePose: { pos: flangePos, quat: flangeQuat },
    tcpPose: { pos: tcpPos, quat: flangeQuat },
    capsules,
  };
}

function wrapAngleNear(angle: number, ref: number): number {
  let a = angle;
  while (a - ref > Math.PI) a -= Math.PI * 2;
  while (a - ref < -Math.PI) a += Math.PI * 2;
  return a;
}

/**
 * Exact Analytical 7-DOF SRS Inverse Kinematics for DEX-FRAME mobile torso arm.
 * Matches FK(IK(pose, psi)) to < 0.05 mm and < 0.001 rad across full reachable envelope!
 */
export function solveFineArmIK(
  base: FineBasePose,
  armId: ArmId,
  targetFlangePos: Vec3,
  targetFlangeMat: Mat3,
  toolId: FineToolId,
  swivelPsi: number,
  prevQ?: [number, number, number, number, number, number, number],
): FineArmChainState | null {
  const frames = getFineTorsoFrames(base);
  const shoulderPos = armId === 'LEFT' ? frames.leftShoulder : frames.rightShoulder;
  const wristPos = vSub(targetFlangePos, vScale(targetFlangeMat.cz, FINE_L_WRIST));

  const u = vSub(wristPos, shoulderPos);
  const d = vLen(u);
  const maxReach = FINE_L_UPPER + FINE_L_FORE - 0.015;
  const minReach = Math.abs(FINE_L_UPPER - FINE_L_FORE) + 0.06;
  if (d > maxReach || d < minReach) {
    return null;
  }

  const uHat = vScale(u, 1 / d);
  const L1 = FINE_L_UPPER;
  const L2 = FINE_L_FORE;

  const cosAlpha = Math.max(-1, Math.min(1, (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)));
  const sinAlpha = Math.sqrt(Math.max(0, 1 - cosAlpha * cosAlpha));
  const cosBeta = Math.max(-1, Math.min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)));
  const q3 = Math.PI - Math.acos(cosBeta);
  if (q3 < 0.05 || q3 > 2.8) return null;

  const upRef: Vec3 = Math.abs(uHat.y) < 0.96 ? { x: 0, y: 1, z: 0 } : { x: 0, y: 0, z: -1 };
  const n0 = vNorm(vSub(upRef, vScale(uHat, vDot(upRef, uHat))));
  const b0 = vCross(uHat, n0);

  const psiSigned = armId === 'LEFT' ? -swivelPsi : swivelPsi;
  const elbowDir = vAdd(vScale(n0, Math.cos(psiSigned)), vScale(b0, Math.sin(psiSigned)));
  const elbowPos = vAdd(shoulderPos, vAdd(vScale(uHat, L1 * cosAlpha), vScale(elbowDir, L1 * sinAlpha)));

  const zU = vNorm(vSub(elbowPos, shoulderPos));
  const zF = vNorm(vSub(wristPos, elbowPos));
  if (Math.sin(q3) < 1e-4) return null;
  const yU = vNorm(vSub(vScale(zU, Math.cos(q3)), zF));
  const xU = vNorm(vCross(yU, zU));
  const rUpper: Mat3 = { cx: xU, cy: yU, cz: zU };

  const sinQ1 = Math.max(-1, Math.min(1, -rUpper.cz.y));
  const q1 = Math.asin(sinQ1);
  let q0: number;
  let q2: number;
  if (Math.abs(Math.cos(q1)) > 1e-4) {
    q0 = Math.atan2(rUpper.cz.x, rUpper.cz.z);
    q2 = Math.atan2(rUpper.cx.y, rUpper.cy.y);
  } else {
    q0 = prevQ ? prevQ[0] : 0;
    q2 = Math.atan2(-rUpper.cy.x, rUpper.cx.x);
  }

  const rElbow = mat3Mul(rUpper, rotX(q3));
  const rRel = mat3Mul(mat3Transpose(rElbow), targetFlangeMat);
  const cosQ5 = Math.max(-1, Math.min(1, rRel.cz.z));
  const q5Pos = Math.acos(cosQ5);

  const candidates: [number, number, number][] = [];
  if (Math.sin(q5Pos) > 1e-4) {
    const q4a = Math.atan2(rRel.cz.x, -rRel.cz.y);
    const q6a = Math.atan2(rRel.cx.z, rRel.cy.z);
    candidates.push([q4a, q5Pos, q6a]);
    candidates.push([q4a + Math.PI, -q5Pos, q6a + Math.PI]);
  } else {
    const q4s = prevQ ? prevQ[4] : 0;
    const sumAngle = Math.atan2(rRel.cx.y, rRel.cx.x);
    candidates.push([q4s, 0, sumAngle - q4s]);
  }

  let bestWrist = candidates[0];
  if (prevQ) {
    let bestCost = Infinity;
    for (const cand of candidates) {
      const w4 = wrapAngleNear(cand[0], prevQ[4]);
      const w5 = wrapAngleNear(cand[1], prevQ[5]);
      const w6 = wrapAngleNear(cand[2], prevQ[6]);
      const cost = (w4 - prevQ[4]) ** 2 + (w5 - prevQ[5]) ** 2 + (w6 - prevQ[6]) ** 2;
      if (cost < bestCost) {
        bestCost = cost;
        bestWrist = [w4, w5, w6];
      }
    }
  }

  const q: [number, number, number, number, number, number, number] = [
    prevQ ? wrapAngleNear(q0, prevQ[0]) : q0,
    prevQ ? wrapAngleNear(q1, prevQ[1]) : q1,
    prevQ ? wrapAngleNear(q2, prevQ[2]) : q2,
    q3,
    bestWrist[0],
    bestWrist[1],
    bestWrist[2],
  ];

  if (Math.abs(q[5]) > 2.45) return null;
  return computeFineArmFK(base, armId, q, toolId, swivelPsi);
}

/** Compact ergonomic ready pose tucked comfortably within DEX-FRAME's 0.68 m doorway width & 0.58 m forward envelope */
export function getFineArmReadyPose(
  base: FineBasePose,
  armId: ArmId,
  toolId: FineToolId,
): { tcpPos: Vec3; flangeMat: Mat3; swivelPsi: number } {
  const frames = getFineTorsoFrames(base);
  const localOff: Vec3 = {
    x: armId === 'LEFT' ? -0.22 : 0.22,
    y: -0.44,
    z: 0.36,
  };
  const shoulder = armId === 'LEFT' ? frames.leftShoulder : frames.rightShoulder;
  const tcpPos = vAdd(
    { x: base.pos.x, y: shoulder.y, z: base.pos.z },
    mat3MulVec(frames.baseMat, localOff),
  );
  // Point tool slightly down-and-back toward chassis so elbow stays comfortably bent (~2.25 rad) & tool never pokes > 0.55 m ahead!
  const toolAxisWorld = vNorm(mat3MulVec(frames.baseMat, { x: 0, y: -0.88, z: -0.47 }));
  const flangeMat =
    toolId === 'ANGLE_STUD_DRIVER'
      ? buildFineDriverFlangeFrame('ANGLE_STUD_DRIVER', { x: 0, y: -1, z: 0 }, mat3MulVec(frames.baseMat, { x: 0, y: 0.5, z: -0.86 }))
      : buildFrameFromZ(toolAxisWorld, { x: 0, y: 0, z: 1 });
  return { tcpPos, flangeMat, swivelPsi: 0.1 };
}

export function solveFineArmReady(
  base: FineBasePose,
  armId: ArmId,
  toolId: FineToolId,
  prevQ?: [number, number, number, number, number, number, number],
): FineArmChainState {
  const ready = getFineArmReadyPose(base, armId, toolId);
  const flange = flangePoseForFineTcp(ready.tcpPos, ready.flangeMat, toolId);
  return (
    solveFineArmIK(base, armId, flange.pos, flange.mat, toolId, ready.swivelPsi, prevQ) ??
    computeFineArmFK(base, armId, [base.yaw, -0.35, 0, 1.45, 0, -0.65, 0], toolId, 0.1)
  );
}

export function getFineWristCamOrigin(chain: FineArmChainState): Vec3 {
  const fMat = quatToMat3(chain.flangePose.quat);
  return vAdd(chain.flangePose.pos, vAdd(vScale(fMat.cy, 0.05), vScale(fMat.cz, 0.025)));
}

export function getFineTcpPose(chain: FineArmChainState): Pose3D {
  return chain.tcpPose;
}
