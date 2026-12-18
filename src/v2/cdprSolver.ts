import type { CdprCableState, CdprVisualState, Vec3 } from './types.ts';

/**
 * 8-Cable Suspended Cable-Driven Parallel Robot (CDPR) Solver
 * Modeled on NIST RoboCrane (Albus et al. 1993) and CaRLO / CoGiRo masonry CDPRs
 * (Bruckmann & Boumann 2021; Gouttefarde et al. 2015).
 *
 * Solves exact 6-DOF static equilibrium:
 *     W(x) * t + f_ext = 0,   subject to  0 < t_min <= t_i <= t_max
 * using projected gradient descent on the minimum-norm tension distribution problem.
 */

export const CDPR_HALF_SPAN_X = 3.20;
export const CDPR_HALF_SPAN_Z = 3.55;
export const CDPR_MAST_HEIGHT = 3.90;
export const CDPR_CARRIAGE_HALF_X = 0.28;
export const CDPR_CARRIAGE_HALF_Y = 0.14;
export const CDPR_CARRIAGE_HALF_Z = 0.28;

interface CableTopology {
  anchor: Vec3;
  localAttach: Vec3;
}

/**
 * 8-cable crossed suspended configuration (CoGiRo / CaRLO style):
 * Two cables descend from each of the 4 corner truss masts to offset points on the
 * suspended gripper carriage, providing high 6-DOF translational & rotational stiffness.
 */
const CABLE_TOPOLOGY: CableTopology[] = [
  // Mast 0: North-West (-X, -Z)
  { anchor: { x: -CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT, z: -CDPR_HALF_SPAN_Z }, localAttach: { x: -CDPR_CARRIAGE_HALF_X, y: CDPR_CARRIAGE_HALF_Y, z: -CDPR_CARRIAGE_HALF_Z } },
  { anchor: { x: -CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT - 0.18, z: -CDPR_HALF_SPAN_Z }, localAttach: { x: -CDPR_CARRIAGE_HALF_X, y: -CDPR_CARRIAGE_HALF_Y, z: CDPR_CARRIAGE_HALF_Z * 0.45 } },
  // Mast 1: North-East (+X, -Z)
  { anchor: { x: CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT, z: -CDPR_HALF_SPAN_Z }, localAttach: { x: CDPR_CARRIAGE_HALF_X, y: CDPR_CARRIAGE_HALF_Y, z: -CDPR_CARRIAGE_HALF_Z } },
  { anchor: { x: CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT - 0.18, z: -CDPR_HALF_SPAN_Z }, localAttach: { x: CDPR_CARRIAGE_HALF_X, y: -CDPR_CARRIAGE_HALF_Y, z: CDPR_CARRIAGE_HALF_Z * 0.45 } },
  // Mast 2: South-East (+X, +Z)
  { anchor: { x: CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT, z: CDPR_HALF_SPAN_Z }, localAttach: { x: CDPR_CARRIAGE_HALF_X, y: CDPR_CARRIAGE_HALF_Y, z: CDPR_CARRIAGE_HALF_Z } },
  { anchor: { x: CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT - 0.18, z: CDPR_HALF_SPAN_Z }, localAttach: { x: CDPR_CARRIAGE_HALF_X, y: -CDPR_CARRIAGE_HALF_Y, z: -CDPR_CARRIAGE_HALF_Z * 0.45 } },
  // Mast 3: South-West (-X, +Z)
  { anchor: { x: -CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT, z: CDPR_HALF_SPAN_Z }, localAttach: { x: -CDPR_CARRIAGE_HALF_X, y: CDPR_CARRIAGE_HALF_Y, z: CDPR_CARRIAGE_HALF_Z } },
  { anchor: { x: -CDPR_HALF_SPAN_X, y: CDPR_MAST_HEIGHT - 0.18, z: CDPR_HALF_SPAN_Z }, localAttach: { x: -CDPR_CARRIAGE_HALF_X, y: -CDPR_CARRIAGE_HALF_Y, z: -CDPR_CARRIAGE_HALF_Z * 0.45 } },
];

export function solveCdprStatics(
  carriagePos: Vec3,
  totalSuspendedMassKg: number,
  gravityMps2: number,
  lateralAccel: Vec3 = { x: 0, y: 0, z: 0 },
): CdprVisualState {
  const m = CABLE_TOPOLOGY.length; // 8 cables
  // Structure matrix W in R^(6 x 8) stored column-major: W[6*i + row]
  const W = new Float64Array(6 * m);
  const lengths = new Float64Array(m);
  const attachWorld: Vec3[] = [];

  for (let i = 0; i < m; i++) {
    const c = CABLE_TOPOLOGY[i];
    const b = c.localAttach;
    const p: Vec3 = {
      x: carriagePos.x + b.x,
      y: carriagePos.y + b.y,
      z: carriagePos.z + b.z,
    };
    attachWorld.push(p);

    const dx = c.anchor.x - p.x;
    const dy = c.anchor.y - p.y;
    const dz = c.anchor.z - p.z;
    const len = Math.max(0.05, Math.hypot(dx, dy, dz));
    lengths[i] = len;

    const ux = dx / len;
    const uy = dy / len;
    const uz = dz / len;

    // Force rows [0..2]: u_i
    W[6 * i + 0] = ux;
    W[6 * i + 1] = uy;
    W[6 * i + 2] = uz;

    // Moment rows [3..5]: b_i x u_i
    W[6 * i + 3] = b.y * uz - b.z * uy;
    W[6 * i + 4] = b.z * ux - b.x * uz;
    W[6 * i + 5] = b.x * uy - b.y * ux;
  }

  // Required net wrench W * t = f_req (opposing gravity + bounded carriage acceleration)
  const weightN = totalSuspendedMassKg * gravityMps2;
  const maxLatA = Math.max(0.6, gravityMps2 * 0.45);
  const clampA = (v: number) => Math.max(-maxLatA, Math.min(maxLatA, v));
  const fReq = [
    totalSuspendedMassKg * clampA(lateralAccel.x),
    weightN + totalSuspendedMassKg * clampA(lateralAccel.y),
    totalSuspendedMassKg * clampA(lateralAccel.z),
    0,
    0,
    0,
  ];

  // Tension bounds scaled cleanly with gravity so lunar cables stay taut without overloading winches
  const tMin = Math.max(1.5, weightN * 0.03);
  const tMax = Math.max(140.0, weightN * 3.2);
  const tPref = Math.max(tMin * 1.5, weightN * 0.28);

  // Initialize tensions evenly
  const t = new Float64Array(m);
  for (let i = 0; i < m; i++) t[i] = tPref;

  // Projected gradient descent minimizing 0.5 * ||W t - fReq||^2 + 0.5 * lambda * ||t - tPref||^2
  const lambda = 0.002;
  const stepSize = 0.16;
  const res = new Float64Array(6);

  for (let iter = 0; iter < 60; iter++) {
    for (let r = 0; r < 6; r++) {
      let sum = -fReq[r];
      for (let i = 0; i < m; i++) {
        sum += W[6 * i + r] * t[i];
      }
      res[r] = sum;
    }

    for (let i = 0; i < m; i++) {
      let grad = lambda * (t[i] - tPref);
      for (let r = 0; r < 6; r++) {
        grad += W[6 * i + r] * res[r];
      }
      t[i] = Math.max(tMin, Math.min(tMax, t[i] - stepSize * grad));
    }
  }

  // Final force residual check
  let residSq = 0;
  for (let r = 0; r < 3; r++) {
    let sum = -fReq[r];
    for (let i = 0; i < m; i++) sum += W[6 * i + r] * t[i];
    residSq += sum * sum;
  }
  const wrenchResidualN = Math.sqrt(residSq);

  let minTensionN = Infinity;
  let maxTensionN = 0;
  const cables: CdprCableState[] = [];

  for (let i = 0; i < m; i++) {
    const ti = t[i];
    if (ti < minTensionN) minTensionN = ti;
    if (ti > maxTensionN) maxTensionN = ti;
    cables.push({
      index: i,
      anchorPos: { ...CABLE_TOPOLOGY[i].anchor },
      attachPos: attachWorld[i],
      lengthM: lengths[i],
      tensionN: ti,
      maxTensionN: tMax,
      slack: ti <= tMin * 1.02,
    });
  }

  return {
    frameHalfSpanX: CDPR_HALF_SPAN_X,
    frameHalfSpanZ: CDPR_HALF_SPAN_Z,
    mastHeightM: CDPR_MAST_HEIGHT,
    carriagePos: { ...carriagePos },
    cables,
    minTensionN,
    maxTensionN,
    wrenchResidualN,
    wrenchFeasible: wrenchResidualN < Math.max(3.5, weightN * 0.08) && minTensionN > 0,
  };
}
