import {
  ARM_L_FORE,
  ARM_L_UPPER,
  ARM_L_WRIST,
  LEFT_SHOULDER_POS,
  RIGHT_SHOULDER_POS,
} from './cabinetSpec.ts';
import type { ArmChainState, ArmId, Capsule3D, Pose3D, Quat, ToolId, Vec3 } from './types.ts';

/** 3x3 column-major-friendly orthonormal rotation matrix stored as 3 column vectors */
export interface Mat3 {
  cx: Vec3; // column 0 (local +X in world)
  cy: Vec3; // column 1 (local +Y in world)
  cz: Vec3; // column 2 (local +Z in world)
}

export function vAdd(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function vSub(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

export function vScale(a: Vec3, s: number): Vec3 {
  return { x: a.x * s, y: a.y * s, z: a.z * s };
}

export function vDot(a: Vec3, b: Vec3): number {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

export function vCross(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

export function vLen(a: Vec3): number {
  return Math.hypot(a.x, a.y, a.z);
}

export function vNorm(a: Vec3): Vec3 {
  const l = Math.hypot(a.x, a.y, a.z);
  if (l < 1e-9) return { x: 0, y: 0, z: 1 };
  return { x: a.x / l, y: a.y / l, z: a.z / l };
}

export function mat3MulVec(m: Mat3, v: Vec3): Vec3 {
  return {
    x: m.cx.x * v.x + m.cy.x * v.y + m.cz.x * v.z,
    y: m.cx.y * v.x + m.cy.y * v.y + m.cz.y * v.z,
    z: m.cx.z * v.x + m.cy.z * v.y + m.cz.z * v.z,
  };
}

export function mat3Mul(a: Mat3, b: Mat3): Mat3 {
  return {
    cx: mat3MulVec(a, b.cx),
    cy: mat3MulVec(a, b.cy),
    cz: mat3MulVec(a, b.cz),
  };
}

export function mat3Transpose(m: Mat3): Mat3 {
  return {
    cx: { x: m.cx.x, y: m.cy.x, z: m.cz.x },
    cy: { x: m.cx.y, y: m.cy.y, z: m.cz.y },
    cz: { x: m.cx.z, y: m.cy.z, z: m.cz.z },
  };
}

export function rotX(rad: number): Mat3 {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return {
    cx: { x: 1, y: 0, z: 0 },
    cy: { x: 0, y: c, z: s },
    cz: { x: 0, y: -s, z: c },
  };
}

export function rotY(rad: number): Mat3 {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return {
    cx: { x: c, y: 0, z: -s },
    cy: { x: 0, y: 1, z: 0 },
    cz: { x: s, y: 0, z: c },
  };
}

export function rotZ(rad: number): Mat3 {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return {
    cx: { x: c, y: s, z: 0 },
    cy: { x: -s, y: c, z: 0 },
    cz: { x: 0, y: 0, z: 1 },
  };
}

export function mat3ToQuat(m: Mat3): Quat {
  const m00 = m.cx.x;
  const m01 = m.cy.x;
  const m02 = m.cz.x;
  const m10 = m.cx.y;
  const m11 = m.cy.y;
  const m12 = m.cz.y;
  const m20 = m.cx.z;
  const m21 = m.cy.z;
  const m22 = m.cz.z;

  const trace = m00 + m11 + m22;
  let x: number;
  let y: number;
  let z: number;
  let w: number;
  if (trace > 0) {
    const s = 0.5 / Math.sqrt(trace + 1.0);
    w = 0.25 / s;
    x = (m21 - m12) * s;
    y = (m02 - m20) * s;
    z = (m10 - m01) * s;
  } else if (m00 > m11 && m00 > m22) {
    const s = 2.0 * Math.sqrt(1.0 + m00 - m11 - m22);
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = 2.0 * Math.sqrt(1.0 + m11 - m00 - m22);
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const s = 2.0 * Math.sqrt(1.0 + m22 - m00 - m11);
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }
  const len = Math.hypot(x, y, z, w) || 1;
  return { x: x / len, y: y / len, z: z / len, w: w / len };
}

export function quatToMat3(q: Quat): Mat3 {
  const { x, y, z, w } = q;
  const xx = x * x;
  const yy = y * y;
  const zz = z * z;
  const xy = x * y;
  const xz = x * z;
  const yz = y * z;
  const wx = w * x;
  const wy = w * y;
  const wz = w * z;
  return {
    cx: { x: 1 - 2 * (yy + zz), y: 2 * (xy + wz), z: 2 * (xz - wy) },
    cy: { x: 2 * (xy - wz), y: 1 - 2 * (xx + zz), z: 2 * (yz + wx) },
    cz: { x: 2 * (xz + wy), y: 2 * (yz - wx), z: 1 - 2 * (xx + yy) },
  };
}

/** Build an orthonormal frame whose +Z matches `zDir` and whose +Y stays closest to `upHint` */
export function buildFrameFromZ(zDir: Vec3, upHint: Vec3 = { x: 0, y: 1, z: 0 }): Mat3 {
  const cz = vNorm(zDir);
  let hint = upHint;
  if (Math.abs(vDot(cz, hint)) > 0.96) {
    hint = Math.abs(cz.z) < 0.9 ? { x: 0, y: 0, z: 1 } : { x: 1, y: 0, z: 0 };
  }
  const cx = vNorm(vCross(hint, cz));
  const cy = vNorm(vCross(cz, cx));
  return { cx, cy, cz };
}

/**
 * Build exact orthonormal flange frame for a bilateral DFAA grasp feature:
 * - Flange +Z (`cz`) points strictly INTO the pocket/edge (`-worldNormal`)
 * - Flange +X (`cx`) aligns strictly with `worldPinchAxis` (the axis along which the parallel jaws squeeze!)
 * - Flange +Y (`cy`) = `cz × cx` completes a right-handed orthonormal frame (`cx × cy = cz`).
 */
export function buildGraspFrame(worldNormal: Vec3, worldPinchAxis: Vec3): Mat3 {
  const cz = vNorm(vScale(worldNormal, -1));
  const proj = vSub(worldPinchAxis, vScale(cz, vDot(worldPinchAxis, cz)));
  const cx = vLen(proj) > 1e-4 ? vNorm(proj) : buildFrameFromZ(cz).cx;
  const cy = vNorm(vCross(cz, cx));
  return { cx, cy, cz };
}

/**
 * Physical geometry of each EOAT toolhead in the robot's Flange Frame
 * (flange +Z points straight out from wrist face).
 */
export interface ToolGeometrySpec {
  id: ToolId;
  /** Tool Center Point (bit tip or gripper pinch center) in flange frame */
  tcpOffset: Vec3;
  /** Unit axis of the tool's working action in flange frame (+Z for gripper/inline, -Y for 90° corner driver!) */
  workAxisLocal: Vec3;
  /** Collision capsules defining the real physical envelope of the toolhead in flange frame */
  localCapsules: { tag: string; a: Vec3; b: Vec3; radius: number }[];
}

export const TOOL_GEOMETRY: Record<ToolId, ToolGeometrySpec> = {
  PARALLEL_GRIPPER: {
    id: 'PARALLEL_GRIPPER',
    tcpOffset: { x: 0, y: 0, z: 0.125 },
    workAxisLocal: { x: 0, y: 0, z: 1 },
    localCapsules: [
      { tag: 'gripper_body', a: { x: 0, y: 0, z: 0.015 }, b: { x: 0, y: 0, z: 0.068 }, radius: 0.032 },
      // Jaws capsule ends at 0.108 + 0.015 = 0.123m <= tcpOffset 0.125m!
      { tag: 'gripper_jaws', a: { x: 0, y: 0, z: 0.072 }, b: { x: 0, y: 0, z: 0.108 }, radius: 0.015 },
    ],
  },
  INLINE_DRIVER: {
    id: 'INLINE_DRIVER',
    tcpOffset: { x: 0, y: 0, z: 0.235 },
    workAxisLocal: { x: 0, y: 0, z: 1 },
    localCapsules: [
      // Real industrial brushless DC nutrunner barrel (165mm long, 50mm dia) + bit extension (70mm)
      { tag: 'inline_motor', a: { x: 0, y: 0, z: 0.02 }, b: { x: 0, y: 0, z: 0.165 }, radius: 0.025 },
      { tag: 'inline_bit', a: { x: 0, y: 0, z: 0.168 }, b: { x: 0, y: 0, z: 0.226 }, radius: 0.007 },
    ],
  },
  RIGHT_ANGLE_DRIVER: {
    id: 'RIGHT_ANGLE_DRIVER',
    // Compact 90° bevel-gear head: reaches forward 165mm along +Z, turns 90° into -Y (total vertical height only 76mm!)
    tcpOffset: { x: 0, y: -0.056, z: 0.165 },
    workAxisLocal: { x: 0, y: -1, z: 0 },
    localCapsules: [
      { tag: 'angle_barrel', a: { x: 0, y: 0, z: 0.018 }, b: { x: 0, y: 0, z: 0.165 }, radius: 0.021 },
      // Bevel head + stubby bit ends at -0.043 - 0.011 = -0.054m (clear above tcpOffset -0.056m!)
      { tag: 'angle_head', a: { x: 0, y: 0.010, z: 0.165 }, b: { x: 0, y: -0.043, z: 0.165 }, radius: 0.011 },
    ],
  },
};

/**
 * Given a desired Tool TCP world position and Tool orientation matrix `R_flange`,
 * compute the required Flange world pose.
 * Note: For INLINE_DRIVER, `R_flange.cz` points along the screw drive axis.
 * For RIGHT_ANGLE_DRIVER, `R_flange.cy` points OPPOSITE the screw drive axis (`-cy = driveAxis`),
 * while `R_flange.cz` points along the horizontal barrel insertion direction!
 */
export function flangePoseForToolTcp(tcpPos: Vec3, flangeMat: Mat3, toolId: ToolId): { pos: Vec3; mat: Mat3 } {
  const offsetWorld = mat3MulVec(flangeMat, TOOL_GEOMETRY[toolId].tcpOffset);
  return {
    pos: vSub(tcpPos, offsetWorld),
    mat: flangeMat,
  };
}

/**
 * Build exact flange orientation for driving a screw along `driveAxis` with the specified tool.
 * For RIGHT_ANGLE_DRIVER, `barrelDir` specifies the horizontal approach vector along which the
 * driver barrel enters the cavity (must be roughly perpendicular to `driveAxis`).
 */
export function buildDriverFlangeFrame(
  toolId: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER',
  driveAxis: Vec3,
  barrelDir: Vec3 = { x: 0, y: 0, z: 1 },
): Mat3 {
  const d = vNorm(driveAxis);
  if (toolId === 'INLINE_DRIVER') {
    return buildFrameFromZ(d, { x: 0, y: 1, z: 0 });
  }
  // RIGHT_ANGLE_DRIVER: local -Y = driveAxis => local +Y = -d; local +Z = barrelDir projected ⟂ d
  const cy = vScale(d, -1);
  const bProj = vSub(barrelDir, vScale(cy, vDot(barrelDir, cy)));
  const cz = vLen(bProj) > 1e-4 ? vNorm(bProj) : buildFrameFromZ(cy).cx;
  const cx = vNorm(vCross(cy, cz));
  return { cx, cy, cz };
}

/**
 * Exact 7-DOF Forward Kinematics for Spherical-Revolute-Spherical (SRS) torso arm:
 * R_upper = RotY(q0) * RotX(q1) * RotZ(q2)
 * P_elbow = P_shoulder + R_upper * (0, 0, L_UPPER)
 * R_fore  = R_upper * RotX(q3) * RotZ(q4)
 * P_wrist = P_elbow + R_fore * (0, 0, L_FORE)
 * R_flange = R_fore * RotX(q5) * RotZ(q6)
 * P_flange = P_wrist + R_flange * (0, 0, L_WRIST)
 */
export function computeArmFK(
  armId: ArmId,
  q: [number, number, number, number, number, number, number],
  toolId: ToolId,
  swivelPsi = 0,
): ArmChainState {
  const shoulderPos = armId === 'LEFT' ? { ...LEFT_SHOULDER_POS } : { ...RIGHT_SHOULDER_POS };

  const rUpper = mat3Mul(mat3Mul(rotY(q[0]), rotX(q[1])), rotZ(q[2]));
  const elbowPos = vAdd(shoulderPos, vScale(rUpper.cz, ARM_L_UPPER));

  const rElbow = mat3Mul(rUpper, rotX(q[3]));
  const rFore = mat3Mul(rElbow, rotZ(q[4]));
  const wristPos = vAdd(elbowPos, vScale(rFore.cz, ARM_L_FORE));

  const rWrist = mat3Mul(rFore, rotX(q[5]));
  const rFlange = mat3Mul(rWrist, rotZ(q[6]));
  const flangePos = vAdd(wristPos, vScale(rFlange.cz, ARM_L_WRIST));

  const toolSpec = TOOL_GEOMETRY[toolId];
  const tcpPos = vAdd(flangePos, mat3MulVec(rFlange, toolSpec.tcpOffset));
  const flangeQuat = mat3ToQuat(rFlange);

  // Build exact world-space collision capsules for upper arm, forearm, wrist housing, and mounted toolhead
  const prefix = armId === 'LEFT' ? 'armL' : 'armR';
  const capsules: Capsule3D[] = [
    {
      id: `${prefix}_upper`,
      owner: prefix,
      a: vAdd(shoulderPos, vScale(rUpper.cz, 0.06)),
      b: elbowPos,
      radius: 0.044,
    },
    {
      id: `${prefix}_fore`,
      owner: prefix,
      a: elbowPos,
      b: wristPos,
      radius: 0.036,
    },
    {
      id: `${prefix}_wrist`,
      owner: prefix,
      a: wristPos,
      b: flangePos,
      radius: 0.032,
    },
  ];

  for (const lc of toolSpec.localCapsules) {
    capsules.push({
      id: `${prefix}_${lc.tag}`,
      owner: prefix,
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

export interface IkSolution {
  valid: boolean;
  q: [number, number, number, number, number, number, number];
  swivelPsi: number;
  chain: ArmChainState;
  reachRatio: number;
}

/**
 * Exact Analytical 7-DOF SRS Inverse Kinematics for a given target Flange pose and elbow swivel angle `psi`.
 * Zero iterative drift: FK(IK(pose, psi)) matches target pose to < 1e-5 m and < 1e-5 rad!
 */
export function solveArmIK(
  armId: ArmId,
  targetFlangePos: Vec3,
  targetFlangeMat: Mat3,
  toolId: ToolId,
  swivelPsi: number,
  prevQ?: [number, number, number, number, number, number, number],
): IkSolution | null {
  const shoulderPos = armId === 'LEFT' ? LEFT_SHOULDER_POS : RIGHT_SHOULDER_POS;
  const wristPos = vSub(targetFlangePos, vScale(targetFlangeMat.cz, ARM_L_WRIST));

  const u = vSub(wristPos, shoulderPos);
  const d = vLen(u);
  const maxReach = ARM_L_UPPER + ARM_L_FORE - 0.012;
  const minReach = Math.abs(ARM_L_UPPER - ARM_L_FORE) + 0.06;
  if (d > maxReach || d < minReach) {
    return null;
  }

  const uHat = vScale(u, 1 / d);
  const L1 = ARM_L_UPPER;
  const L2 = ARM_L_FORE;

  const cosAlpha = Math.max(-1, Math.min(1, (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)));
  const sinAlpha = Math.sqrt(Math.max(0, 1 - cosAlpha * cosAlpha));
  const cosBeta = Math.max(-1, Math.min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)));
  const q3 = Math.PI - Math.acos(cosBeta);
  if (q3 < 0.06 || q3 > 2.75) return null;

  // Orthonormal reference plane perpendicular to shoulder->wrist vector uHat
  const upRef: Vec3 = Math.abs(uHat.y) < 0.96 ? { x: 0, y: 1, z: 0 } : { x: 0, y: 0, z: -1 };
  const n0 = vNorm(vSub(upRef, vScale(uHat, vDot(upRef, uHat))));
  const b0 = vCross(uHat, n0);

  // Positive swivelPsi swings elbow outward away from torso for RIGHT arm, mirrored for LEFT arm
  const psiSigned = armId === 'LEFT' ? -swivelPsi : swivelPsi;
  const elbowDir = vAdd(vScale(n0, Math.cos(psiSigned)), vScale(b0, Math.sin(psiSigned)));
  const elbowPos = vAdd(shoulderPos, vAdd(vScale(uHat, L1 * cosAlpha), vScale(elbowDir, L1 * sinAlpha)));

  // Exact upper-arm frame R_upper = [x_u | y_u | z_u]
  const zU = vNorm(vSub(elbowPos, shoulderPos));
  const zF = vNorm(vSub(wristPos, elbowPos));
  const sinQ3 = Math.sin(q3);
  if (sinQ3 < 1e-4) return null;
  const yU = vNorm(vSub(vScale(zU, Math.cos(q3)), zF));
  const xU = vNorm(vCross(yU, zU));
  const rUpper: Mat3 = { cx: xU, cy: yU, cz: zU };

  // Extract (q0, q1, q2) from R_upper = RotY(q0) * RotX(q1) * RotZ(q2)
  const sinQ1 = Math.max(-1, Math.min(1, -rUpper.cz.y));
  const q1 = Math.asin(sinQ1);
  const cosQ1 = Math.cos(q1);
  let q0: number;
  let q2: number;
  if (Math.abs(cosQ1) > 1e-4) {
    q0 = Math.atan2(rUpper.cz.x, rUpper.cz.z);
    q2 = Math.atan2(rUpper.cx.y, rUpper.cy.y);
  } else {
    q0 = prevQ ? prevQ[0] : 0;
    q2 = Math.atan2(-rUpper.cy.x, rUpper.cx.x);
  }

  // Extract spherical wrist (q4, q5, q6) from R_rel = R_elbow^T * R_flange = RotZ(q4) * RotX(q5) * RotZ(q6)
  const rElbow = mat3Mul(rUpper, rotX(q3));
  const rRel = mat3Mul(mat3Transpose(rElbow), targetFlangeMat);
  const cosQ5 = Math.max(-1, Math.min(1, rRel.cz.z));
  const q5Pos = Math.acos(cosQ5);

  // Evaluate both spherical wrist flip branches (+q5 and -q5), pick closest to prevQ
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

  // Joint limit sanity check (industrial 7-DOF limits)
  if (Math.abs(q[5]) > 2.35) return null;

  const chain = computeArmFK(armId, q, toolId, swivelPsi);
  return {
    valid: true,
    q,
    swivelPsi,
    chain,
    reachRatio: d / (L1 + L2),
  };
}

/** Default ergonomic ready pose for each arm (hands clear above workbench edges) */
export function getHomeArmPose(armId: ArmId): { tcpPos: Vec3; flangeMat: Mat3; swivelPsi: number } {
  const x = armId === 'LEFT' ? -0.44 : 0.44;
  return {
    tcpPos: { x, y: 1.24, z: -0.06 },
    flangeMat: buildFrameFromZ({ x: 0, y: -0.75, z: 0.66 }, { x: 0, y: 1, z: 0 }),
    swivelPsi: 0.42,
  };
}
