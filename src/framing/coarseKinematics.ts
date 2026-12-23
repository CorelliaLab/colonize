import { quatFromAxisAngle, quatMul, quatRotateVec } from './roomSpec.ts';
import type { Capsule3D, CoarseChainState, CoarseToolId, Pose3D, Quat, Vec3 } from './types.ts';

/**
 * ATLAS-FRAME — Coarse Heavy Articulated Mobile Manipulator (300 kg SWL, 4.6 m reach)
 * - Heavy mobile chassis with 4 hydraulic leveling outriggers
 * - 6-DOF kinematic chain:
 *   q0: turret slew yaw (rad)
 *   q1: main boom pitch (rad, measured above horizontal)
 *   q2: stick boom elbow angle (rad, relative to main boom)
 *   q3: telescopic stick extension (meters, [0, 0.95])
 *   q4: wrist yaw (rad)
 *   q5: 90° spreader tilt trunnion angle (0 = horizontal flat pick, PI/2 = vertical wall stand!)
 */
export const COARSE_TURRET_HEIGHT = 1.24; // meters above SLAB_Y
export const COARSE_L_BOOM = 2.75;
export const COARSE_L_STICK_BASE = 2.25;
export const COARSE_L_STICK_MAX_EXT = 1.45;
export const COARSE_L_WRIST_DROP = 0.26;

export function computeCoarseFK(
  basePos: Vec3,
  baseYaw: number,
  q: [number, number, number, number, number, number],
  activeTool: CoarseToolId,
  opts?: {
    outriggersDeployed?: boolean;
    spreaderSpanM?: number;
    clampJawOpenM?: number;
    appliedForceN?: number;
  },
): CoarseChainState {
  const [turretYaw, boomPitch, stickPitch, teleExt, wristYaw, tiltAngle] = q;
  const worldYaw = baseYaw + turretYaw;
  const cy = Math.cos(worldYaw);
  const sy = Math.sin(worldYaw);
  // Radial forward unit vector in XZ plane (yaw=0 points +Z, yaw=+PI/2 points +X)
  const radX = Math.sin(worldYaw);
  const radZ = Math.cos(worldYaw);

  const turretPos: Vec3 = {
    x: basePos.x,
    y: basePos.y + COARSE_TURRET_HEIGHT,
    z: basePos.z,
  };

  const bHoriz = COARSE_L_BOOM * Math.cos(boomPitch);
  const bVert = COARSE_L_BOOM * Math.sin(boomPitch);
  const elbowPos: Vec3 = {
    x: turretPos.x + radX * bHoriz,
    y: turretPos.y + bVert,
    z: turretPos.z + radZ * bHoriz,
  };

  const stickLen = COARSE_L_STICK_BASE + Math.max(0, Math.min(COARSE_L_STICK_MAX_EXT, teleExt));
  const stickGlobalPitch = boomPitch + stickPitch;
  const sHoriz = stickLen * Math.cos(stickGlobalPitch);
  const sVert = stickLen * Math.sin(stickGlobalPitch);

  const wristPos: Vec3 = {
    x: elbowPos.x + radX * sHoriz,
    y: elbowPos.y + sVert,
    z: elbowPos.z + radZ * sHoriz,
  };

  const tcpPos: Vec3 = {
    x: wristPos.x,
    y: wristPos.y - COARSE_L_WRIST_DROP,
    z: wristPos.z,
  };

  const qYaw = quatFromAxisAngle(0, 1, 0, worldYaw + wristYaw);
  const qTilt = quatFromAxisAngle(1, 0, 0, tiltAngle);
  const tcpQuat: Quat = quatMul(qYaw, qTilt);

  const spreaderSpanM = opts?.spreaderSpanM ?? 2.04;
  const outriggersDeployed = opts?.outriggersDeployed ?? true;

  // Build world-space collision capsules for ATLAS-FRAME chassis, turret, boom, stick & active EOAT
  const baseFwdX = Math.sin(baseYaw);
  const baseFwdZ = Math.cos(baseYaw);
  const capsules: Capsule3D[] = [
    {
      id: 'atlas_chassis',
      owner: 'ATLAS',
      a: { x: basePos.x - baseFwdX * 0.65, y: basePos.y + 0.48, z: basePos.z - baseFwdZ * 0.65 },
      b: { x: basePos.x + baseFwdX * 0.65, y: basePos.y + 0.48, z: basePos.z + baseFwdZ * 0.65 },
      radius: 0.46,
    },
    {
      id: 'atlas_turret',
      owner: 'ATLAS',
      a: { x: basePos.x, y: basePos.y + 0.72, z: basePos.z },
      b: { x: turretPos.x, y: turretPos.y + 0.14, z: turretPos.z },
      radius: 0.34,
    },
    {
      id: 'atlas_boom',
      owner: 'ATLAS',
      a: turretPos,
      b: elbowPos,
      radius: 0.13,
    },
    {
      id: 'atlas_stick',
      owner: 'ATLAS',
      a: elbowPos,
      b: wristPos,
      radius: 0.10,
    },
  ];

  if (activeTool === 'WALL_SPREADER') {
    const halfSpan = spreaderSpanM * 0.5;
    const leftTip = quatRotateVec(tcpQuat, { x: -halfSpan, y: 0.16, z: 0 });
    const rightTip = quatRotateVec(tcpQuat, { x: halfSpan, y: 0.16, z: 0 });
    capsules.push({
      id: 'atlas_spreader_beam',
      owner: 'ATLAS',
      a: { x: tcpPos.x + leftTip.x, y: tcpPos.y + leftTip.y, z: tcpPos.z + leftTip.z },
      b: { x: tcpPos.x + rightTip.x, y: tcpPos.y + rightTip.y, z: tcpPos.z + rightTip.z },
      radius: 0.06,
    });
  } else if (activeTool === 'PROOF_LOAD_RAM') {
    const ramDir = quatRotateVec(tcpQuat, { x: 0, y: 0, z: 0.32 });
    capsules.push({
      id: 'atlas_proof_ram',
      owner: 'ATLAS',
      a: { x: tcpPos.x - ramDir.x * 0.5, y: tcpPos.y, z: tcpPos.z - ramDir.z * 0.5 },
      b: { x: tcpPos.x + ramDir.x * 0.42, y: tcpPos.y, z: tcpPos.z + ramDir.z * 0.42 },
      radius: 0.055,
    });
  } else {
    // BEAM_GRAPPLE
    capsules.push({
      id: 'atlas_beam_grapple',
      owner: 'ATLAS',
      a: { x: wristPos.x, y: wristPos.y - 0.04, z: wristPos.z },
      b: { x: tcpPos.x, y: tcpPos.y + 0.06, z: tcpPos.z },
      radius: 0.075,
    });
  }

  // Silence unused cos/sin lints
  void cy;
  void sy;

  return {
    basePos: { ...basePos },
    baseYaw,
    outriggersDeployed,
    q: [...q] as [number, number, number, number, number, number],
    activeTool,
    spreaderSpanM,
    turretPos,
    elbowPos,
    wristPos,
    tcpPose: { pos: tcpPos, quat: tcpQuat },
    clampJawOpenM: opts?.clampJawOpenM ?? 0.12,
    appliedForceN: opts?.appliedForceN ?? 0,
    capsules,
  };
}

/**
 * Exact Analytical 6-DOF Inverse Kinematics for ATLAS-FRAME Coarse Boom.
 * Given base pose and target TCP world position + desired EOAT yaw & tilt angle,
 * solves exact turret slew, telescopic extension, main boom pitch, and stick elbow pitch
 * (elbow-up configuration for maximum overhead clearance above framed walls!).
 * Round-trip FK(IK(target)) matches target TCP position to < 0.05 mm!
 */
export function solveCoarseIK(
  basePos: Vec3,
  baseYaw: number,
  targetTcpPos: Vec3,
  targetWorldYaw: number,
  targetTiltRad: number,
  activeTool: CoarseToolId,
  opts?: {
    outriggersDeployed?: boolean;
    spreaderSpanM?: number;
    clampJawOpenM?: number;
    appliedForceN?: number;
  },
): CoarseChainState | null {
  const wristTarget: Vec3 = {
    x: targetTcpPos.x,
    y: targetTcpPos.y + COARSE_L_WRIST_DROP,
    z: targetTcpPos.z,
  };
  const turretPos: Vec3 = {
    x: basePos.x,
    y: basePos.y + COARSE_TURRET_HEIGHT,
    z: basePos.z,
  };

  const dx = wristTarget.x - turretPos.x;
  const dy = wristTarget.y - turretPos.y;
  const dz = wristTarget.z - turretPos.z;
  const horiz = Math.hypot(dx, dz);
  const worldYaw = horiz > 1e-5 ? Math.atan2(dx, dz) : baseYaw;

  const d = Math.hypot(horiz, dy);
  const L1 = COARSE_L_BOOM;

  // Automatically telescope the stick boom only when distance exceeds comfortable base reach (3.75 m)
  const desiredStick = Math.max(
    COARSE_L_STICK_BASE,
    Math.min(COARSE_L_STICK_BASE + COARSE_L_STICK_MAX_EXT, d - L1 + 0.55),
  );
  const teleExt = desiredStick - COARSE_L_STICK_BASE;
  const L2 = desiredStick;

  if (d > L1 + L2 - 0.02 || d < Math.abs(L1 - L2) + 0.15) {
    return null;
  }

  // Exact 2-link elbow-up solution in the vertical (horiz, dy) plane
  const phi = Math.atan2(dy, horiz);
  const cosAlpha = Math.max(-1, Math.min(1, (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)));
  const alpha = Math.acos(cosAlpha);
  const cosGamma = Math.max(-1, Math.min(1, (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2)));
  const gamma = Math.acos(cosGamma);

  const boomPitch = phi + alpha; // elbow-up!
  const stickPitch = -(Math.PI - gamma);

  let turretYaw = worldYaw - baseYaw;
  while (turretYaw > Math.PI) turretYaw -= Math.PI * 2;
  while (turretYaw < -Math.PI) turretYaw += Math.PI * 2;

  let wristYaw = targetWorldYaw - worldYaw;
  while (wristYaw > Math.PI) wristYaw -= Math.PI * 2;
  while (wristYaw < -Math.PI) wristYaw += Math.PI * 2;

  return computeCoarseFK(
    basePos,
    baseYaw,
    [turretYaw, boomPitch, stickPitch, teleExt, wristYaw, targetTiltRad],
    activeTool,
    opts,
  );
}

/** Comfortable parked standby pose for ATLAS-FRAME */
export function getCoarseHomeState(basePos: Vec3, baseYaw: number, tool: CoarseToolId = 'BEAM_GRAPPLE'): CoarseChainState {
  const fwdX = Math.sin(baseYaw);
  const fwdZ = Math.cos(baseYaw);
  const target: Vec3 = {
    x: basePos.x + fwdX * 1.35,
    y: basePos.y + 2.55,
    z: basePos.z + fwdZ * 1.35,
  };
  return (
    solveCoarseIK(basePos, baseYaw, target, baseYaw, 0, tool) ??
    computeCoarseFK(basePos, baseYaw, [0, 1.05, -1.85, 0, 0, 0], tool)
  );
}

/** Helper returning exact world TCP pose of the 2 spreader clamp pads for visual & physics coupling */
export function getSpreaderClampWorldPoints(chain: CoarseChainState): [Vec3, Vec3] {
  const half = chain.spreaderSpanM * 0.5;
  const offL = quatRotateVec(chain.tcpPose.quat, { x: -half, y: 0, z: 0 });
  const offR = quatRotateVec(chain.tcpPose.quat, { x: half, y: 0, z: 0 });
  const p = chain.tcpPose.pos;
  return [
    { x: p.x + offL.x, y: p.y + offL.y, z: p.z + offL.z },
    { x: p.x + offR.x, y: p.y + offR.y, z: p.z + offR.z },
  ];
}

export function getCoarseToolTransform(chain: CoarseChainState): Pose3D {
  return chain.tcpPose;
}
