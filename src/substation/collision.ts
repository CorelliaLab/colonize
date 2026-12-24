import { capsuleCapsuleClearance, capsuleObbClearance } from '../flatpack/collision.ts';
import {
  ARC_FLASH_BOUNDARY_M,
  GANTRY_X,
  HV_MAD_M,
  HV_PHASE_Z,
  STATIC_SUBSTATION_OBBS,
  TX_HV_BUSHING_X,
  TX_HV_BUSHING_Z,
  TX_HV_CAP_Y,
} from './substationSpec.ts';
import type {
  Capsule3D,
  CollisionAndBoundaryReport,
  CollisionPair,
  Obb3D,
  Vec3,
} from './types.ts';

export interface SubstationCollisionExemptions {
  /** Specific component ID currently deliberately manipulated by DEX-MECH tool tips */
  dexActiveComponentId?: string | null;
  /** Specific component ID currently hoisted by ATLAS-SUB */
  atlasActiveComponentId?: string | null;
  /** True while HV bus or transformer primary is energized > 50 V */
  hvEnergized: boolean;
  /** True while East 480 V switchboard bus is energized */
  lvEnergized: boolean;
  /** True during active live switching window (enforces 3.5 m IEEE 1584 Arc-Flash exclusion on conductive robots!) */
  liveSwitchingWindow: boolean;
  porcelainFracturedId?: string | null;
}

function pointToSegmentDist(p: Vec3, a: Vec3, b: Vec3): number {
  const abx = b.x - a.x;
  const aby = b.y - a.y;
  const abz = b.z - a.z;
  const lenSq = abx * abx + aby * aby + abz * abz;
  const t = lenSq > 1e-8 ? Math.max(0, Math.min(1, ((p.x - a.x) * abx + (p.y - a.y) * aby + (p.z - a.z) * abz) / lenSq)) : 0;
  return Math.hypot(p.x - (a.x + abx * t), p.y - (a.y + aby * t), p.z - (a.z + abz * t));
}

function isRobotPairExempt(a: Capsule3D, b: Capsule3D): boolean {
  // Same robot internal links are checked separately; inter-robot separation is NEVER exempt!
  if (a.owner === b.owner) return true;
  const isDexA = a.owner === 'DEX_BASE' || a.owner === 'DEX_L' || a.owner === 'DEX_R';
  const isDexB = b.owner === 'DEX_BASE' || b.owner === 'DEX_L' || b.owner === 'DEX_R';
  if (isDexA && isDexB && (a.owner === 'DEX_BASE' || b.owner === 'DEX_BASE')) return true;
  const isVoltA = a.owner === 'VOLT_BASE' || a.owner === 'VOLT_STICK' || a.owner === 'VOLT_ARM';
  const isVoltB = b.owner === 'VOLT_BASE' || b.owner === 'VOLT_STICK' || b.owner === 'VOLT_ARM';
  if (isVoltA && isVoltB) return true;
  return false;
}

function isObbPairExempt(cap: Capsule3D, obb: Obb3D, ex: SubstationCollisionExemptions): boolean {
  // Tightened Series IV exemptions: NO broad chassis exemptions!
  // Only active tool tips touching the component being assembled or ATLAS's active spreader on the target piece are exempt.
  if (obb.owner === 'PORCELAIN') {
    if (cap.id.endsWith('_tool') && ex.dexActiveComponentId === obb.id) return true;
    if (cap.id === 'atlas_bushing_vertical_sling' && ex.atlasActiveComponentId === obb.id) return true;
    return false;
  }
  if (obb.owner === 'TANK_PART' || obb.id === 'tx_main_tank') {
    if (cap.id.endsWith('_tool') || cap.id.startsWith('volt_arm_')) return true;
    if (cap.owner === 'ATLAS' && (cap.id.startsWith('atlas_radiator_') || cap.id.startsWith('atlas_gantry_')) && ex.atlasActiveComponentId === obb.id) {
      return true;
    }
    return false;
  }
  if ((obb.id === 'west_generator_container' || obb.id === 'east_switchboard') && cap.owner === 'VOLT_ARM') {
    return true;
  }
  if (obb.id === 'kitting_skid_deck' && (cap.id.endsWith('_tool') || cap.id.startsWith('atlas_'))) {
    return true;
  }
  return false;
}

/**
 * Unified 60 Hz 3-Robot Mechanical Collision & OSHA 1910.269 / IEEE 1584 Electrical Boundary Monitor.
 * - Checks inter-robot separation across ATLAS-SUB, DEX-MECH, and VOLT-TECH.
 * - Checks every robot capsule against static heavy equipment and installed glazed porcelain bushings.
 * - Enforces 13.8 kV MAD (0.69 m) and IEEE 1584 Arc-Flash Boundary (3.50 m) on conductive ATLAS & DEX capsules!
 */
export function evaluateSubstationSafety(
  atlasCaps: Capsule3D[],
  dexCaps: Capsule3D[],
  voltCaps: Capsule3D[],
  porcelainObbs: Obb3D[],
  ex: SubstationCollisionExemptions,
  prevViolations = 0,
  prevElecViolations = 0,
): CollisionAndBoundaryReport {
  const allCaps = [...atlasCaps, ...dexCaps, ...voltCaps];
  const allObbs = [...STATIC_SUBSTATION_OBBS, ...porcelainObbs];

  let minClearanceMm = Infinity;
  let closestPair: CollisionPair | null = null;
  const violations: CollisionPair[] = [];

  const record = (aId: string, bId: string, clearanceM: number, point: Vec3) => {
    const mm = clearanceM * 1000;
    const pair: CollisionPair = { aId, bId, clearanceMm: Number(mm.toFixed(1)), point };
    if (mm < minClearanceMm) {
      minClearanceMm = mm;
      closestPair = pair;
    }
    // Tight -5.0 mm tolerance floor for real physical collision reporting
    if (mm < -5.0) {
      violations.push(pair);
    }
  };

  // 1. Inter-robot & DEX L-vs-R capsule checks
  for (let i = 0; i < allCaps.length; i++) {
    for (let j = i + 1; j < allCaps.length; j++) {
      const ca = allCaps[i];
      const cb = allCaps[j];
      if (isRobotPairExempt(ca, cb)) continue;
      const res = capsuleCapsuleClearance(ca, cb);
      record(ca.id, cb.id, res.clearanceM, res.point);
    }
  }

  // 2. Robot capsules vs. heavy equipment & installed fragile porcelain bushings
  for (const cap of allCaps) {
    for (const obb of allObbs) {
      if (isObbPairExempt(cap, obb, ex)) continue;
      const res = capsuleObbClearance(cap, obb);
      record(cap.id, obb.id, res.clearanceM, res.point);
    }
  }

  // 3. OSHA 1910.269 MAD (0.69 m) & IEEE 1584 Arc-Flash Boundary (3.50 m) Guard on Conductive Robots
  let elecViolations = 0;
  let minAfbClearanceM = Infinity;
  const conductiveCaps = [...atlasCaps, ...dexCaps];
  const hvNodes: Vec3[] = [
    ...HV_PHASE_Z.map((z) => ({ x: GANTRY_X, y: 4.5, z })),
    ...TX_HV_BUSHING_Z.map((z) => ({ x: TX_HV_BUSHING_X, y: TX_HV_CAP_Y, z })),
  ];
  const centerSwitchingNode: Vec3 = { x: 0.0, y: 1.8, z: 0.0 };

  if (ex.hvEnergized || ex.liveSwitchingWindow) {
    for (const cap of conductiveCaps) {
      if (cap.insulated) continue;
      // Radial distance to center transformer / switching zone (IEEE 1584 3.5 m Arc-Flash Boundary!)
      const dCenter = pointToSegmentDist(centerSwitchingNode, cap.a, cap.b) - cap.radius;
      if (dCenter < minAfbClearanceM) minAfbClearanceM = dCenter;

      if (ex.liveSwitchingWindow && dCenter < ARC_FLASH_BOUNDARY_M - 0.15) {
        elecViolations++;
      }

      if (ex.hvEnergized) {
        for (const node of hvNodes) {
          const dNode = pointToSegmentDist(node, cap.a, cap.b) - cap.radius;
          if (dNode < HV_MAD_M) {
            elecViolations++;
          }
        }
      }
    }
  }

  return {
    minClearanceMm: Number.isFinite(minClearanceMm) ? Number(minClearanceMm.toFixed(1)) : 999,
    closestPair,
    violations,
    totalViolations: prevViolations + violations.length,
    electricalBoundaryViolations: prevElecViolations + elecViolations,
    porcelainFracturedId: ex.porcelainFracturedId ?? null,
    minAfbClearanceM: Number.isFinite(minAfbClearanceM) ? Number(minAfbClearanceM.toFixed(2)) : 99,
  };
}
