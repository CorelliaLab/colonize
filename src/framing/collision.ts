import { capsuleCapsuleClearance, capsuleObbClearance } from '../flatpack/collision.ts';
import {
  buildFineDriverFlangeFrame,
  flangePoseForFineTcp,
  solveFineArmIK,
  type FineBasePose,
  type Mat3,
} from './fineKinematics.ts';
import { STATIC_WORLD_OBBS } from './roomSpec.ts';
import type {
  ArmId,
  Capsule3D,
  CoarseChainState,
  CollisionPair,
  CollisionReport,
  FineArmChainState,
  FineToolId,
  Obb3D,
  Vec3,
  WallId,
} from './types.ts';

export interface DualRobotExemptions {
  /** Member ID currently deliberately grasped by ATLAS-FRAME grapple */
  coarseGraspedMemberId?: string | null;
  /** Wall ID currently deliberately carried or pushed by ATLAS-FRAME spreader/ram */
  coarseActiveWallId?: WallId | null;
  /** Member IDs currently deliberately grasped by DEX-FRAME arms */
  fineLeftMemberId?: string | null;
  fineRightMemberId?: string | null;
  /** Wall IDs where DEX-FRAME's active driver/drill bit tip is deliberately engaging wood/plate */
  fineLeftWorkWallId?: WallId | null;
  fineRightWorkWallId?: WallId | null;
  /** Optional perpendicular mating wall at a 90° room corner junction */
  fineRightWorkWallId2?: WallId | null;
  /** Member IDs currently staged on the bunk (exempt from bunk OBB checks) */
  memberWallMap?: Map<string, WallId>;
}

function isFineTipCapsule(capId: string): boolean {
  return (
    capId.endsWith('_grip_jaws') ||
    capId.endsWith('_grip_body') ||
    capId.endsWith('_sdws_bit') ||
    capId.endsWith('_angle_head') ||
    capId.endsWith('_drill_shroud')
  );
}

function isPairExempt(cap: Capsule3D, obb: Obb3D, ex: DualRobotExemptions): boolean {
  // Chassis wheels/outriggers naturally rest directly on top of the concrete workpad!
  if (obb.id === 'concrete_workpad' && (cap.id === 'atlas_chassis' || cap.id === 'dex_chassis')) {
    return true;
  }

  // ATLAS-FRAME EOAT contact exemptions (boom & turret are NEVER exempt!)
  if (cap.owner === 'ATLAS') {
    const isCoarseEoat =
      cap.id === 'atlas_beam_grapple' ||
      cap.id === 'atlas_spreader_beam' ||
      cap.id === 'atlas_proof_ram';
    if (isCoarseEoat && obb.owner === 'TIMBER') {
      if (ex.coarseGraspedMemberId && obb.id === ex.coarseGraspedMemberId) return true;
      const wId = ex.memberWallMap?.get(obb.id);
      if (ex.coarseActiveWallId && wId === ex.coarseActiveWallId) return true;
    }
    if (cap.id === 'atlas_beam_grapple' && obb.id === 'timber_kitting_bunk') {
      return true;
    }
    return false;
  }

  // DEX-FRAME arm EOAT tip contact exemptions (upper arm, forearm & motor housings NEVER exempt!)
  if (cap.owner === 'DEX_L' || cap.owner === 'DEX_R') {
    const isLeft = cap.owner === 'DEX_L';
    const heldId = isLeft ? ex.fineLeftMemberId : ex.fineRightMemberId;
    const workWall = isLeft ? ex.fineLeftWorkWallId : ex.fineRightWorkWallId;
    const workWall2 = isLeft ? null : ex.fineRightWorkWallId2;

    if (obb.owner === 'TIMBER') {
      if (heldId && obb.id === heldId && (cap.id.endsWith('_grip_jaws') || cap.id.endsWith('_grip_body'))) {
        return true;
      }
      const wId = ex.memberWallMap?.get(obb.id);
      if (wId && (wId === workWall || wId === workWall2) && isFineTipCapsule(cap.id)) {
        return true;
      }
    }
    // Drill shroud touches slab surface directly during match-drilling concrete anchors!
    if (obb.id === 'concrete_workpad' && cap.id.endsWith('_drill_shroud')) {
      return true;
    }
  }

  return false;
}

interface Aabb3D {
  minX: number;
  minY: number;
  minZ: number;
  maxX: number;
  maxY: number;
  maxZ: number;
}

function capAabb(cap: Capsule3D): Aabb3D {
  return {
    minX: Math.min(cap.a.x, cap.b.x) - cap.radius,
    minY: Math.min(cap.a.y, cap.b.y) - cap.radius,
    minZ: Math.min(cap.a.z, cap.b.z) - cap.radius,
    maxX: Math.max(cap.a.x, cap.b.x) + cap.radius,
    maxY: Math.max(cap.a.y, cap.b.y) + cap.radius,
    maxZ: Math.max(cap.a.z, cap.b.z) + cap.radius,
  };
}

function obbWorldAabb(obb: Obb3D): Aabb3D {
  const { x, y, z, w } = obb.quat;
  // Rotation matrix columns
  const m00 = 1 - 2 * (y * y + z * z);
  const m01 = 2 * (x * y - z * w);
  const m02 = 2 * (x * z + y * w);
  const m10 = 2 * (x * y + z * w);
  const m11 = 1 - 2 * (x * x + z * z);
  const m12 = 2 * (y * z - x * w);
  const m20 = 2 * (x * z - y * w);
  const m21 = 2 * (y * z + x * w);
  const m22 = 1 - 2 * (x * x + y * y);
  const ex = Math.abs(m00) * obb.halfExtents.x + Math.abs(m01) * obb.halfExtents.y + Math.abs(m02) * obb.halfExtents.z;
  const ey = Math.abs(m10) * obb.halfExtents.x + Math.abs(m11) * obb.halfExtents.y + Math.abs(m12) * obb.halfExtents.z;
  const ez = Math.abs(m20) * obb.halfExtents.x + Math.abs(m21) * obb.halfExtents.y + Math.abs(m22) * obb.halfExtents.z;
  return {
    minX: obb.center.x - ex,
    minY: obb.center.y - ey,
    minZ: obb.center.z - ez,
    maxX: obb.center.x + ex,
    maxY: obb.center.y + ey,
    maxZ: obb.center.z + ez,
  };
}

function aabbGapLowerBoundMm(a: Aabb3D, b: Aabb3D): number {
  const dx = Math.max(0, a.minX - b.maxX, b.minX - a.maxX);
  const dy = Math.max(0, a.minY - b.maxY, b.minY - a.maxY);
  const dz = Math.max(0, a.minZ - b.maxZ, b.minZ - a.maxZ);
  return Math.hypot(dx, dy, dz) * 1000;
}

function exactCapsuleObb(cap: Capsule3D, obb: Obb3D): { clearanceM: number; point: Vec3 } {
  // Exact O(1) closed-form check for flat axis-aligned concrete workpad when capsule sits above slab top!
  if (obb.id === 'concrete_workpad') {
    const slabTop = obb.center.y + obb.halfExtents.y;
    const lowEnd = cap.a.y <= cap.b.y ? cap.a : cap.b;
    const withinXZ =
      Math.abs(lowEnd.x - obb.center.x) <= obb.halfExtents.x &&
      Math.abs(lowEnd.z - obb.center.z) <= obb.halfExtents.z;
    if (withinXZ && lowEnd.y >= slabTop - 0.05) {
      return {
        clearanceM: lowEnd.y - cap.radius - slabTop,
        point: { x: lowEnd.x, y: slabTop, z: lowEnd.z },
      };
    }
  }
  return capsuleObbClearance(cap, obb);
}

/**
 * Unified 60 Hz Dual-Robot Collision Monitor:
 * Checks:
 * 1. ATLAS-FRAME capsules vs. DEX-FRAME capsules (inter-robot separation!)
 * 2. DEX-FRAME Left Arm capsules vs. DEX-FRAME Right Arm capsules
 * 3. ATLAS-FRAME & DEX-FRAME capsules vs. all static world OBBs + active timber member OBBs
 */
export function evaluateDualRobotCollisions(
  coarse: CoarseChainState,
  fineBaseCapsules: Capsule3D[],
  fineLeft: FineArmChainState,
  fineRight: FineArmChainState,
  timberObbs: Obb3D[],
  exemptions: DualRobotExemptions = {},
  prevViolations = 0,
): CollisionReport {
  const allObbs = [...STATIC_WORLD_OBBS, ...timberObbs];
  const allFineCaps = [...fineBaseCapsules, ...fineLeft.capsules, ...fineRight.capsules];

  const obbBoxes = allObbs.map(obbWorldAabb);
  const coarseBoxes = coarse.capsules.map(capAabb);
  const fineBoxes = allFineCaps.map(capAabb);

  let minClearanceMm = Infinity;
  let closestPair: CollisionPair | null = null;
  const violations: CollisionPair[] = [];

  const record = (aId: string, bId: string, clearanceM: number, point: Vec3) => {
    const clearanceMm = clearanceM * 1000;
    const pair: CollisionPair = { aId, bId, clearanceMm, point };
    if (clearanceMm < minClearanceMm) {
      minClearanceMm = clearanceMm;
      closestPair = pair;
    }
    // Any non-exempt penetration deeper than 2.0 mm counts as an illegal clipping violation!
    if (clearanceMm < -2.0) {
      violations.push(pair);
    }
  };

  // 1. Inter-robot: ATLAS-FRAME vs. DEX-FRAME (every link pair!)
  for (let i = 0; i < coarse.capsules.length; i++) {
    const ca = coarse.capsules[i];
    const ba = coarseBoxes[i];
    for (let j = 0; j < allFineCaps.length; j++) {
      const cf = allFineCaps[j];
      const lb = aabbGapLowerBoundMm(ba, fineBoxes[j]);
      if (lb > 20 && lb > minClearanceMm) continue;
      const { clearanceM, point } = capsuleCapsuleClearance(ca, cf);
      record(ca.id, cf.id, clearanceM, point);
    }
  }

  // 2. Inter-arm on DEX-FRAME: Left vs. Right
  for (const cl of fineLeft.capsules) {
    for (const cr of fineRight.capsules) {
      const { clearanceM, point } = capsuleCapsuleClearance(cl, cr);
      record(cl.id, cr.id, clearanceM, point);
    }
  }

  // 3. ATLAS-FRAME vs. World & Timber OBBs
  for (let i = 0; i < coarse.capsules.length; i++) {
    const ca = coarse.capsules[i];
    const ba = coarseBoxes[i];
    for (let k = 0; k < allObbs.length; k++) {
      const obb = allObbs[k];
      if (isPairExempt(ca, obb, exemptions)) continue;
      const lb = aabbGapLowerBoundMm(ba, obbBoxes[k]);
      if (lb > 20 && lb > minClearanceMm) continue;
      const { clearanceM, point } = exactCapsuleObb(ca, obb);
      record(ca.id, obb.id, clearanceM, point);
    }
  }

  // 4. DEX-FRAME (base, mast, left/right arms) vs. World & Timber OBBs
  for (let j = 0; j < allFineCaps.length; j++) {
    const cf = allFineCaps[j];
    const bf = fineBoxes[j];
    for (let k = 0; k < allObbs.length; k++) {
      const obb = allObbs[k];
      if (isPairExempt(cf, obb, exemptions)) continue;
      const lb = aabbGapLowerBoundMm(bf, obbBoxes[k]);
      if (lb > 20 && lb > minClearanceMm) continue;
      const { clearanceM, point } = exactCapsuleObb(cf, obb);
      record(cf.id, obb.id, clearanceM, point);
    }
  }

  return {
    minClearanceMm: Number.isFinite(minClearanceMm) ? Number(minClearanceMm.toFixed(1)) : 999,
    closestPair,
    violations,
    totalViolationCount: prevViolations + (violations.length > 0 ? 1 : 0),
  };
}

/**
 * Collision-aware 7-DOF SRS swivel optimizer for DEX-FRAME arms:
 * Sweeps elbow swivel angle psi in [-0.85, +1.65] rad to maximize clearance against
 * timber framing, concrete slab, opposite arm, and ATLAS-FRAME!
 */
export function solveCollisionFreeFineIK(
  base: FineBasePose,
  armId: ArmId,
  tcpPos: Vec3,
  flangeMat: Mat3,
  toolId: FineToolId,
  otherArmCapsules: Capsule3D[],
  coarseCapsules: Capsule3D[],
  timberObbs: Obb3D[],
  exemptions: DualRobotExemptions,
  prevQ?: [number, number, number, number, number, number, number],
  prevSwivel = 0.42,
): { chain: FineArmChainState; clearanceMm: number } | null {
  const flange = flangePoseForFineTcp(tcpPos, flangeMat, toolId);
  const allObbs = [...STATIC_WORLD_OBBS, ...timberObbs];
  const obbBoxes = allObbs.map(obbWorldAabb);
  const otherBoxes = otherArmCapsules.map(capAabb);
  const coarseBoxes = coarseCapsules.map(capAabb);

  const evalPsi = (psi: number) => {
    const chain = solveFineArmIK(base, armId, flange.pos, flange.mat, toolId, psi, prevQ);
    if (!chain) return null;

    let minMm = Infinity;
    for (const cap of chain.capsules) {
      const bc = capAabb(cap);
      for (let k = 0; k < allObbs.length; k++) {
        const obb = allObbs[k];
        if (isPairExempt(cap, obb, exemptions)) continue;
        const lb = aabbGapLowerBoundMm(bc, obbBoxes[k]);
        if (lb > 45 && lb > minMm) continue;
        const mm = exactCapsuleObb(cap, obb).clearanceM * 1000;
        if (mm < minMm) minMm = mm;
      }
      for (let i = 0; i < otherArmCapsules.length; i++) {
        const lb = aabbGapLowerBoundMm(bc, otherBoxes[i]);
        if (lb > 45 && lb > minMm) continue;
        const mm = capsuleCapsuleClearance(cap, otherArmCapsules[i]).clearanceM * 1000;
        if (mm < minMm) minMm = mm;
      }
      for (let i = 0; i < coarseCapsules.length; i++) {
        const lb = aabbGapLowerBoundMm(bc, coarseBoxes[i]);
        if (lb > 45 && lb > minMm) continue;
        const mm = capsuleCapsuleClearance(cap, coarseCapsules[i]).clearanceM * 1000;
        if (mm < minMm) minMm = mm;
      }
    }

    const colScore = minMm < 0 ? -10000 + minMm * 100 : Math.min(minMm, 50) * 4;
    const smoothScore = -Math.abs(psi - prevSwivel) * 16;
    const ergonomicScore = -Math.abs(psi - 0.5) * 5;
    return { chain, clearanceMm: minMm, score: colScore + smoothScore + ergonomicScore };
  };

  let best = evalPsi(prevSwivel);
  if (best && best.clearanceMm >= 28) {
    return { chain: best.chain, clearanceMm: best.clearanceMm };
  }

  for (let i = 0; i <= 16; i++) {
    const psi = -0.85 + (i / 16) * 2.5;
    const cand = evalPsi(psi);
    if (cand && (!best || cand.score > best.score)) {
      best = cand;
    }
  }
  return best ? { chain: best.chain, clearanceMm: best.clearanceMm } : null;
}

/**
 * Geometric Bay Accessibility Check (Series III Vol. 04):
 * Verifies whether inline SDWS driver vs. 90° ANGLE_STUD_DRIVER clears cramped stud/cripple bays!
 */
export function checkFramingToolBayClearance(
  base: FineBasePose,
  armId: ArmId,
  toolId: 'SDWS_FRAMING_DRIVER' | 'ANGLE_STUD_DRIVER',
  screwPosWorld: Vec3,
  driveAxisWorld: Vec3,
  barrelDir: Vec3,
  timberObbs: Obb3D[],
  exemptions: DualRobotExemptions,
): { feasible: boolean; clearanceMm: number } {
  const fMat = buildFineDriverFlangeFrame(toolId, driveAxisWorld, barrelDir);
  const res = solveCollisionFreeFineIK(
    base,
    armId,
    screwPosWorld,
    fMat,
    toolId,
    [],
    [],
    timberObbs,
    exemptions,
  );
  if (!res) return { feasible: false, clearanceMm: -50 };
  return { feasible: res.clearanceMm >= 2.0, clearanceMm: Number(res.clearanceMm.toFixed(1)) };
}
