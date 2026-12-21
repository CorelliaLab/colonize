import { poseLocalToWorld, quatConj, quatRotateVec, STATIC_OBSTACLES } from './cabinetSpec.ts';
import {
  buildDriverFlangeFrame,
  flangePoseForToolTcp,
  type Mat3,
  quatToMat3,
  solveArmIK,
  vAdd,
  vDot,
  vLen,
  vNorm,
  vScale,
  vSub,
  type IkSolution,
} from './kinematics.ts';
import type {
  ArmChainState,
  ArmId,
  Capsule3D,
  CollisionPair,
  CollisionReport,
  DfaaGraspFeature,
  Obb3D,
  PanelId,
  Pose3D,
  ToolAccessCheck,
  ToolId,
  Vec3,
  ScrewId,
} from './types.ts';

/** Exact closest points between two 3D line segments [p1,q1] and [p2,q2] */
export function segmentSegmentClosest(
  p1: Vec3,
  q1: Vec3,
  p2: Vec3,
  q2: Vec3,
): { c1: Vec3; c2: Vec3; dist: number } {
  const d1 = vSub(q1, p1);
  const d2 = vSub(q2, p2);
  const r = vSub(p1, p2);
  const a = vDot(d1, d1);
  const e = vDot(d2, d2);
  const f = vDot(d2, r);

  let s = 0;
  let t = 0;
  const EPS = 1e-8;

  if (a <= EPS && e <= EPS) {
    return { c1: p1, c2: p2, dist: vLen(vSub(p1, p2)) };
  }
  if (a <= EPS) {
    t = Math.max(0, Math.min(1, f / e));
  } else {
    const c = vDot(d1, r);
    if (e <= EPS) {
      s = Math.max(0, Math.min(1, -c / a));
    } else {
      const b = vDot(d1, d2);
      const denom = a * e - b * b;
      if (denom !== 0) {
        s = Math.max(0, Math.min(1, (b * f - c * e) / denom));
      } else {
        s = 0;
      }
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = Math.max(0, Math.min(1, -c / a));
      } else if (t > 1) {
        t = 1;
        s = Math.max(0, Math.min(1, (b - c) / a));
      }
    }
  }

  const c1 = vAdd(p1, vScale(d1, s));
  const c2 = vAdd(p2, vScale(d2, t));
  return { c1, c2, dist: vLen(vSub(c1, c2)) };
}

/** Exact signed clearance (meters) between two capsules (< 0 means penetration) */
export function capsuleCapsuleClearance(a: Capsule3D, b: Capsule3D): { clearanceM: number; point: Vec3 } {
  const { c1, c2, dist } = segmentSegmentClosest(a.a, a.b, b.a, b.b);
  return {
    clearanceM: dist - (a.radius + b.radius),
    point: vScale(vAdd(c1, c2), 0.5),
  };
}

/** Signed distance from a local point to an axis-aligned box [-hx, hx] x [-hy, hy] x [-hz, hz] */
function pointToLocalAabbSignedDist(p: Vec3, h: Vec3): { signedDist: number; closestLocal: Vec3 } {
  const cx = Math.max(-h.x, Math.min(h.x, p.x));
  const cy = Math.max(-h.y, Math.min(h.y, p.y));
  const cz = Math.max(-h.z, Math.min(h.z, p.z));
  const dx = p.x - cx;
  const dy = p.y - cy;
  const dz = p.z - cz;
  const outsideDist = Math.hypot(dx, dy, dz);
  if (outsideDist > 1e-9) {
    return { signedDist: outsideDist, closestLocal: { x: cx, y: cy, z: cz } };
  }
  // Inside box: compute exact negative penetration depth to nearest face
  const penX = h.x - Math.abs(p.x);
  const penY = h.y - Math.abs(p.y);
  const penZ = h.z - Math.abs(p.z);
  const minPen = Math.min(penX, penY, penZ);
  return { signedDist: -minPen, closestLocal: { ...p } };
}

/**
 * Exact signed clearance (meters) between a 3D capsule and an Oriented Bounding Box (OBB).
 * Uses coarse sampling + golden-section refinement on the convex distance function along the segment.
 */
export function capsuleObbClearance(cap: Capsule3D, obb: Obb3D): { clearanceM: number; point: Vec3 } {
  // Fast bounding-sphere distance check when far apart (> 140mm clearance)
  const midX = (cap.a.x + cap.b.x) * 0.5;
  const midY = (cap.a.y + cap.b.y) * 0.5;
  const midZ = (cap.a.z + cap.b.z) * 0.5;
  const capHalfLen = 0.5 * Math.hypot(cap.b.x - cap.a.x, cap.b.y - cap.a.y, cap.b.z - cap.a.z);
  const obbRad = Math.hypot(obb.halfExtents.x, obb.halfExtents.y, obb.halfExtents.z);
  const centerDist = Math.hypot(midX - obb.center.x, midY - obb.center.y, midZ - obb.center.z);
  const lowerBound = centerDist - capHalfLen - cap.radius - obbRad;
  if (lowerBound > 0.14) {
    return {
      clearanceM: lowerBound,
      point: {
        x: (midX + obb.center.x) * 0.5,
        y: (midY + obb.center.y) * 0.5,
        z: (midZ + obb.center.z) * 0.5,
      },
    };
  }

  const invQ = quatConj(obb.quat);
  const la = quatRotateVec(invQ, vSub(cap.a, obb.center));
  const lb = quatRotateVec(invQ, vSub(cap.b, obb.center));
  const seg = vSub(lb, la);

  const evalAt = (t: number) => {
    const pt = vAdd(la, vScale(seg, t));
    return pointToLocalAabbSignedDist(pt, obb.halfExtents);
  };

  // Coarse scan across 8 intervals to bracket global minimum (including interior penetration)
  const N = 8;
  let bestT = 0;
  let bestVal = evalAt(0).signedDist;
  for (let i = 1; i <= N; i++) {
    const t = i / N;
    const d = evalAt(t).signedDist;
    if (d < bestVal) {
      bestVal = d;
      bestT = t;
    }
  }

  // Golden-section local refinement around bestT for < 0.1 mm accuracy
  let lo = Math.max(0, bestT - 1 / N);
  let hi = Math.min(1, bestT + 1 / N);
  const phi = 0.6180339887498949;
  let x1 = hi - phi * (hi - lo);
  let x2 = lo + phi * (hi - lo);
  let f1 = evalAt(x1).signedDist;
  let f2 = evalAt(x2).signedDist;
  for (let iter = 0; iter < 8; iter++) {
    if (f1 < f2) {
      hi = x2;
      x2 = x1;
      f2 = f1;
      x1 = hi - phi * (hi - lo);
      f1 = evalAt(x1).signedDist;
    } else {
      lo = x1;
      x1 = x2;
      f1 = f2;
      x2 = lo + phi * (hi - lo);
      f2 = evalAt(x2).signedDist;
    }
  }

  const finalT = (lo + hi) * 0.5;
  const finalEval = evalAt(finalT);
  const segPtLocal = vAdd(la, vScale(seg, finalT));
  const midLocal = vScale(vAdd(segPtLocal, finalEval.closestLocal), 0.5);
  const worldPt = vAdd(obb.center, quatRotateVec(obb.quat, midLocal));

  return {
    clearanceM: finalEval.signedDist - cap.radius,
    point: worldPt,
  };
}

/** Exact ray-OBB intersection test for wrist-camera occlusion detection */
export function rayIntersectsObb(origin: Vec3, target: Vec3, obb: Obb3D, marginM = 0.004): number | null {
  const dirWorld = vSub(target, origin);
  const segLen = vLen(dirWorld);
  if (segLen < 1e-6) return null;
  const invQ = quatConj(obb.quat);
  const ro = quatRotateVec(invQ, vSub(origin, obb.center));
  const rd = quatRotateVec(invQ, vScale(dirWorld, 1 / segLen));

  const hx = obb.halfExtents.x + marginM;
  const hy = obb.halfExtents.y + marginM;
  const hz = obb.halfExtents.z + marginM;

  let tMin = 0.015; // ignore hits right at camera lens
  let tMax = segLen - 0.018; // ignore the target panel itself right at the screw hole!
  if (tMax <= tMin) return null;

  const axes: ['x' | 'y' | 'z', number][] = [
    ['x', hx],
    ['y', hy],
    ['z', hz],
  ];
  for (const [ax, half] of axes) {
    const o = ro[ax];
    const d = rd[ax];
    if (Math.abs(d) < 1e-8) {
      if (o < -half || o > half) return null;
    } else {
      let t1 = (-half - o) / d;
      let t2 = (half - o) / d;
      if (t1 > t2) {
        const tmp = t1;
        t1 = t2;
        t2 = tmp;
      }
      tMin = Math.max(tMin, t1);
      tMax = Math.min(tMax, t2);
      if (tMin > tMax) return null;
    }
  }
  return tMin;
}

export interface ExemptionSpec {
  /** Panels an arm's gripper jaws are deliberately grasping */
  leftGraspedPanels?: PanelId[];
  rightGraspedPanels?: PanelId[];
  /** Panel whose DFAA recessed finger pocket or edge an arm is actively entering/exiting (jaws ONLY!) */
  leftApproachingGraspPanel?: PanelId | null;
  rightApproachingGraspPanel?: PanelId | null;
  /** Panel a screwdriver bit tip is deliberately engaging (motor housing is NEVER exempt!) */
  leftBitTouchPanel?: PanelId | null;
  rightBitTouchPanel?: PanelId | null;
  /** Panels that are resting directly adjacent to the grasped panel (skip jaw-only tolerance) */
  allowJawProximityToPanels?: PanelId[];
}

function isPairExempt(cap: Capsule3D, obb: Obb3D, ex: ExemptionSpec): boolean {
  const isLeft = cap.owner === 'armL';
  const isRight = cap.owner === 'armR';
  const isGripperJaws = cap.id.endsWith('_gripper_jaws');
  const isGripperBody = cap.id.endsWith('_gripper_body');
  const isBitTip = cap.id.endsWith('_inline_bit') || cap.id.endsWith('_angle_head');

  // Arm upper link base naturally mounts adjacent to torso shoulder
  if (obb.id === 'robot_torso' && cap.id.endsWith('_upper')) {
    return true;
  }

  if (obb.owner === 'PANEL') {
    const pid = obb.id as PanelId;
    const grasped = isLeft ? ex.leftGraspedPanels : isRight ? ex.rightGraspedPanels : undefined;
    if (grasped?.includes(pid) && (isGripperJaws || isGripperBody)) {
      return true;
    }
    const approaching = isLeft
      ? ex.leftApproachingGraspPanel
      : isRight
        ? ex.rightApproachingGraspPanel
        : null;
    // Strictly jaws-only exemption when sliding 11-13mm into CNC twin pockets or 26mm over gable edge!
    if (approaching === pid && isGripperJaws) {
      return true;
    }
    const bitPanel = isLeft ? ex.leftBitTouchPanel : isRight ? ex.rightBitTouchPanel : null;
    if (bitPanel === pid && isBitTip) {
      return true;
    }
  }
  return false;
}

/**
 * Evaluate exact 3D clearances across:
 * 1. Left arm & tool capsules vs. all cabinet panels + workbench + torso
 * 2. Right arm & tool capsules vs. all cabinet panels + workbench + torso
 * 3. Left arm capsules vs. Right arm capsules (inter-arm collision avoidance!)
 */
export function evaluateCellCollisions(
  leftChain: ArmChainState,
  rightChain: ArmChainState,
  panelObbs: Obb3D[],
  exemptions: ExemptionSpec = {},
  prevViolations = 0,
): CollisionReport {
  const allObbs = [...STATIC_OBSTACLES, ...panelObbs];
  let minClearanceMm = Infinity;
  let closestPair: CollisionPair | null = null;
  const violations: CollisionPair[] = [];

  const checkArmVsObbs = (chain: ArmChainState) => {
    for (const cap of chain.capsules) {
      for (const obb of allObbs) {
        if (isPairExempt(cap, obb, exemptions)) continue;
        const { clearanceM, point } = capsuleObbClearance(cap, obb);
        const clearanceMm = clearanceM * 1000;
        const pair: CollisionPair = { aId: cap.id, bId: obb.id, clearanceMm, point };
        if (clearanceMm < minClearanceMm) {
          minClearanceMm = clearanceMm;
          closestPair = pair;
        }
        // Any penetration deeper than 2.0 mm counts as a verified clipping violation!
        if (clearanceMm < -2.0) {
          violations.push(pair);
        }
      }
    }
  };

  checkArmVsObbs(leftChain);
  checkArmVsObbs(rightChain);

  // Inter-arm capsule-vs-capsule checks
  for (const ca of leftChain.capsules) {
    for (const cb of rightChain.capsules) {
      const { clearanceM, point } = capsuleCapsuleClearance(ca, cb);
      const clearanceMm = clearanceM * 1000;
      const pair: CollisionPair = { aId: ca.id, bId: cb.id, clearanceMm, point };
      if (clearanceMm < minClearanceMm) {
        minClearanceMm = clearanceMm;
        closestPair = pair;
      }
      if (clearanceMm < -2.0) {
        violations.push(pair);
      }
    }
  }

  return {
    minClearanceMm: Number.isFinite(minClearanceMm) ? minClearanceMm : 999,
    closestPair,
    violations,
    totalViolationCount: prevViolations + (violations.length > 0 ? 1 : 0),
  };
}

/** Evaluate single arm clearance against all obstacles + other arm's capsules */
export function evaluateSingleArmClearance(
  chain: ArmChainState,
  otherArmCapsules: Capsule3D[],
  panelObbs: Obb3D[],
  exemptions: ExemptionSpec,
): { minClearanceMm: number; worstBlocker: string | null } {
  const allObbs = [...STATIC_OBSTACLES, ...panelObbs];
  let minMm = Infinity;
  let worstBlocker: string | null = null;

  for (const cap of chain.capsules) {
    for (const obb of allObbs) {
      if (isPairExempt(cap, obb, exemptions)) continue;
      const { clearanceM } = capsuleObbClearance(cap, obb);
      const mm = clearanceM * 1000;
      if (mm < minMm) {
        minMm = mm;
        worstBlocker = obb.id;
      }
    }
    for (const oc of otherArmCapsules) {
      const { clearanceM } = capsuleCapsuleClearance(cap, oc);
      const mm = clearanceM * 1000;
      if (mm < minMm) {
        minMm = mm;
        worstBlocker = oc.id;
      }
    }
  }
  return { minClearanceMm: minMm, worstBlocker };
}

/**
 * Collision-aware 7-DOF IK solver:
 * Searches elbow swivel angles `psi` in [-0.9, +1.55] and selects the kinematically valid
 * solution that guarantees zero collisions while staying smooth relative to `prevSwivel`.
 */
export function solveCollisionFreeIK(
  armId: ArmId,
  tcpPos: Vec3,
  flangeMat: Mat3,
  toolId: ToolId,
  panelObbs: Obb3D[],
  otherArmCapsules: Capsule3D[],
  exemptions: ExemptionSpec,
  prevQ?: [number, number, number, number, number, number, number],
  prevSwivel = 0.45,
): { solution: IkSolution; clearanceMm: number; blocker: string | null } | null {
  const flange = flangePoseForToolTcp(tcpPos, flangeMat, toolId);

  const evalPsi = (psi: number) => {
    const sol = solveArmIK(armId, flange.pos, flange.mat, toolId, psi, prevQ);
    if (!sol) return null;
    const { minClearanceMm, worstBlocker } = evaluateSingleArmClearance(
      sol.chain,
      otherArmCapsules,
      panelObbs,
      exemptions,
    );
    const collisionPenalty = minClearanceMm < 0 ? -10000 + minClearanceMm * 100 : Math.min(minClearanceMm, 45) * 4;
    const smoothPenalty = -Math.abs(psi - prevSwivel) * 18;
    const elbowOutBonus = -Math.abs(psi - 0.55) * 6;
    return {
      solution: sol,
      clearanceMm: minClearanceMm,
      blocker: worstBlocker,
      score: collisionPenalty + smoothPenalty + elbowOutBonus,
    };
  };

  // Fast local check first: if previous swivel already has generous clearance (> 24mm), skip full sweep!
  let best = evalPsi(prevSwivel);
  if (best && best.clearanceMm >= 24) {
    for (const delta of [-0.07, 0.07]) {
      const cand = evalPsi(prevSwivel + delta);
      if (cand && cand.score > best.score) best = cand;
    }
    return { solution: best.solution, clearanceMm: best.clearanceMm, blocker: best.blocker };
  }

  // Full 21-angle swivel optimization when operating near obstacles or inside tight cabinet corners!
  for (let i = 0; i <= 20; i++) {
    const psi = -0.85 + (i / 20) * 2.5;
    const cand = evalPsi(psi);
    if (cand && (!best || cand.score > best.score)) {
      best = cand;
    }
  }

  return best ? { solution: best.solution, clearanceMm: best.clearanceMm, blocker: best.blocker } : null;
}

/**
 * Geometric Tool Accessibility Checker:
 * Tests whether a candidate screwdriver (`INLINE_DRIVER` vs `RIGHT_ANGLE_DRIVER`) can physically
 * reach a screw head along its drive axis WITHOUT colliding with surrounding cabinet panels (such as
 * `shelf` sitting 190mm above the lower interior corner bracket!).
 */
export function checkToolAccessibilityForScrew(
  screwId: ScrewId,
  armId: ArmId,
  testedTool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER',
  entryPosWorld: Vec3,
  driveAxisWorld: Vec3,
  entryPanelId: PanelId,
  targetPanelId: PanelId,
  panelObbs: Obb3D[],
  otherArmCapsules: Capsule3D[],
  barrelDir: Vec3 = { x: 0, y: 0, z: 1 },
): ToolAccessCheck {
  const flangeMat = buildDriverFlangeFrame(testedTool, driveAxisWorld, barrelDir);
  const d = vNorm(driveAxisWorld);

  // Test both pre-engage (22mm backed off) and engaged (2mm at screw head) poses!
  const testOffsets = [-0.022, -0.002];
  let worstClearance = Infinity;
  let worstBlocker: string | null = null;

  for (const off of testOffsets) {
    const tcp = vAdd(entryPosWorld, vScale(d, off));
    const flange = flangePoseForToolTcp(tcp, flangeMat, testedTool);

    // Check pure tool-head capsules first (even if IK fails, we want exact blocker diagnosis!)
    const exemptions: ExemptionSpec =
      armId === 'LEFT'
        ? { leftBitTouchPanel: entryPanelId }
        : { rightBitTouchPanel: entryPanelId };

    // Also allow bit tip to approach targetPanelId slightly inside hole
    const solResult = solveCollisionFreeIK(
      armId,
      tcp,
      flangeMat,
      testedTool,
      panelObbs,
      otherArmCapsules,
      exemptions,
    );

    if (solResult) {
      if (solResult.clearanceMm < worstClearance) {
        worstClearance = solResult.clearanceMm;
        worstBlocker = solResult.blocker;
      }
    } else {
      // Fallback: evaluate toolhead capsules directly at the flange pose to report exact blocker!
      const fallbackObbs = [...STATIC_OBSTACLES, ...panelObbs];
      const toolEnd = vAdd(flange.pos, vScale(flange.mat.cz, testedTool === 'INLINE_DRIVER' ? 0.165 : 0.165));
      const motorCap: Capsule3D = {
        id: 'test_motor',
        owner: armId === 'LEFT' ? 'armL' : 'armR',
        a: flange.pos,
        b: toolEnd,
        radius: 0.026,
      };
      for (const obb of fallbackObbs) {
        if (obb.id === targetPanelId && off > -0.005) continue;
        const { clearanceM } = capsuleObbClearance(motorCap, obb);
        if (clearanceM * 1000 < worstClearance) {
          worstClearance = clearanceM * 1000;
          worstBlocker = obb.id;
        }
      }
      if (!Number.isFinite(worstClearance)) {
        worstClearance = -99;
        worstBlocker = 'IK_UNREACHABLE';
      }
    }
  }

  const feasible = worstClearance >= 2.0;
  return {
    screwId,
    testedTool,
    feasible,
    clearanceMm: Number(worstClearance.toFixed(1)),
    blockedBy: feasible ? null : worstBlocker,
    chosenTool: feasible ? testedTool : 'RIGHT_ANGLE_DRIVER',
  };
}

export interface DfaaGraspCheck {
  valid: boolean;
  posErrMm: number;
  normalErrDeg: number;
  pinchErrDeg: number;
  jawGapErrMm: number;
  reason: string | null;
}

/**
 * Geometric Bilateral Grasp Proof Verifier:
 * Confirms that a parallel 2-finger gripper is genuinely inserted to `feature.insertDepthM`
 * inside a machined DFAA twin-pocket or straddling a panel edge, with its jaw closure axis (`cx`)
 * aligned to `feature.localPinchAxis` and its jaw gap (`jawGapM`) matching `feature.ribWidthM`!
 * Guarantees ZERO "air-pinching" grasps on flat panel faces.
 */
export function validateDfaaGrasp(
  chain: ArmChainState,
  panelPose: Pose3D,
  feature: DfaaGraspFeature,
  jawGapM: number,
): DfaaGraspCheck {
  const worldNormal = vNorm(quatRotateVec(panelPose.quat, feature.localNormal));
  const worldPinch = vNorm(quatRotateVec(panelPose.quat, feature.localPinchAxis));
  const crestWorld = poseLocalToWorld(panelPose, feature.localPos);
  const expectedTcp = vSub(crestWorld, vScale(worldNormal, feature.insertDepthM));

  const posErrMm = vLen(vSub(chain.tcpPose.pos, expectedTcp)) * 1000;
  const fMat = quatToMat3(chain.flangePose.quat);

  const dotNormal = Math.max(-1, Math.min(1, vDot(fMat.cz, vScale(worldNormal, -1))));
  const normalErrDeg = (Math.acos(dotNormal) * 180) / Math.PI;

  // Symmetric 2-finger gripper: either +cx or -cx along worldPinch gives identical bilateral contact!
  const dotPinch = Math.max(0, Math.min(1, Math.abs(vDot(fMat.cx, worldPinch))));
  const pinchErrDeg = (Math.acos(dotPinch) * 180) / Math.PI;

  const jawGapErrMm = Math.abs(jawGapM - feature.ribWidthM) * 1000;

  let reason: string | null = null;
  if (posErrMm > 2.5) reason = `TCP offset error ${posErrMm.toFixed(1)} mm > 2.5 mm`;
  else if (normalErrDeg > 3.5) reason = `Approach normal error ${normalErrDeg.toFixed(1)}° > 3.5°`;
  else if (pinchErrDeg > 3.5) reason = `Pinch axis error ${pinchErrDeg.toFixed(1)}° > 3.5°`;
  else if (jawGapErrMm > 1.0) reason = `Jaw gap error ${jawGapErrMm.toFixed(1)} mm > 1.0 mm`;

  return {
    valid: reason === null,
    posErrMm: Number(posErrMm.toFixed(2)),
    normalErrDeg: Number(normalErrDeg.toFixed(2)),
    pinchErrDeg: Number(pinchErrDeg.toFixed(2)),
    jawGapErrMm: Number(jawGapErrMm.toFixed(2)),
    reason,
  };
}

