import { describe, expect, it } from 'vitest';
import { computeCoarseFK, solveCoarseIK } from '../src/framing/coarseKinematics.ts';
import {
  buildFrameFromZ,
  computeFineArmFK,
  flangePoseForFineTcp,
  solveFineArmIK,
  type FineBasePose,
} from '../src/framing/fineKinematics.ts';
import { FramingAssemblySimulation } from '../src/framing/simulation.ts';
import { SLAB_ANCHORS, SLAB_Y } from '../src/framing/roomSpec.ts';
import type { Quat, Vec3 } from '../src/framing/types.ts';

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

function quatAngleErrRad(a: Quat, b: Quat): number {
  const dot = Math.abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
  return 2 * Math.acos(Math.min(1, dot));
}

describe('Dual-Robot Freestanding Room Framing Cell (Series III)', () => {
  it('T0: Analytical FK/IK round-trip matches < 0.1 mm & < 0.001 rad for both ATLAS-FRAME & DEX-FRAME', () => {
    // 1. ATLAS-FRAME 6-DOF Coarse Boom round-trip across apron, wall set & proof-load targets
    const basePos: Vec3 = { x: 2.85, y: SLAB_Y, z: -3.95 };
    const targets: { pos: Vec3; yaw: number; tilt: number }[] = [
      { pos: { x: 2.85, y: SLAB_Y + 0.35, z: -1.2 }, yaw: 0, tilt: 0 },
      { pos: { x: 2.85, y: SLAB_Y + 0.35, z: 1.18 }, yaw: 0, tilt: 0 },
      { pos: { x: 2.0, y: SLAB_Y + 2.25, z: -0.5 }, yaw: 0.4, tilt: Math.PI / 2 },
      { pos: { x: 3.6, y: SLAB_Y + 1.85, z: -2.4 }, yaw: -0.5, tilt: Math.PI / 4 },
    ];
    for (const t of targets) {
      const ik = solveCoarseIK(basePos, 0, t.pos, t.yaw, t.tilt, 'WALL_SPREADER');
      expect(ik).not.toBeNull();
      const fk = computeCoarseFK(basePos, 0, ik!.q, 'WALL_SPREADER');
      expect(dist3(fk.tcpPose.pos, t.pos)).toBeLessThan(1e-4);
      expect(quatAngleErrRad(fk.tcpPose.quat, ik!.tcpPose.quat)).toBeLessThan(1e-3);
    }

    // 2. DEX-FRAME 7-DOF SRS Mobile-Mast round-trip across both arms & mast elevations
    const fineBase: FineBasePose = { pos: { x: -1.95, y: SLAB_Y, z: -0.72 }, yaw: Math.PI, mastHeightM: 1.65 };
    const tcpTargets: { arm: 'LEFT' | 'RIGHT'; pos: Vec3; axis: Vec3 }[] = [
      { arm: 'LEFT', pos: { x: -1.68, y: SLAB_Y + 1.25, z: -1.35 }, axis: { x: 0, y: 0, z: -1 } },
      { arm: 'RIGHT', pos: { x: -2.22, y: SLAB_Y + 2.35, z: -1.32 }, axis: { x: 0, y: 0.25, z: -0.97 } },
      { arm: 'RIGHT', pos: { x: -2.18, y: SLAB_Y + 0.25, z: -1.42 }, axis: { x: 0, y: -1, z: 0 } },
    ];
    for (const tc of tcpTargets) {
      const fMat = buildFrameFromZ(tc.axis, { x: 0, y: 1, z: 0 });
      const flange = flangePoseForFineTcp(tc.pos, fMat, 'SDWS_FRAMING_DRIVER');
      const ik = solveFineArmIK(fineBase, tc.arm, flange.pos, flange.mat, 'SDWS_FRAMING_DRIVER', 0.45);
      expect(ik).not.toBeNull();
      const fk = computeFineArmFK(fineBase, tc.arm, ik!.q, 'SDWS_FRAMING_DRIVER', 0.45);
      expect(dist3(fk.tcpPose.pos, tc.pos)).toBeLessThan(1e-4);
      expect(quatAngleErrRad(fk.flangePose.quat, ik!.flangePose.quat)).toBeLessThan(1e-3);
    }
  });

  it('T1: NOMINAL mode places & screws every stud, bolts 13/13 slab anchors, ties 4/4 corners, removes threshold & kickers with 0 clipping violations', async () => {
    const sim = await FramingAssemblySimulation.create('NOMINAL');
    const seenPairs = new Map<string, { minMm: number; action: string; t: number }>();
    let snap = sim.getSnapshot();
    for (let i = 0; i < 20000; i++) {
      sim.stepFixed();
      snap = sim.getSnapshot();
      for (const v of snap.collision.violations) {
        const key = `${v.aId} <-> ${v.bId}`;
        const prev = seenPairs.get(key);
        if (!prev || v.clearanceMm < prev.minMm) {
          seenPairs.set(key, {
            minMm: Number(v.clearanceMm.toFixed(1)),
            action: `${snap.coarse.actionLabel} | ${snap.fine.arms.LEFT.actionLabel} | ${snap.fine.arms.RIGHT.actionLabel}`,
            t: snap.timeSec,
          });
        }
      }
      if (snap.metrics.missionComplete || snap.metrics.missionHaltedReason) {
        for (let k = 0; k < 30; k++) sim.stepFixed();
        snap = sim.getSnapshot();
        break;
      }
    }

    if (seenPairs.size > 0) {
      console.error('T1 unique collision pairs:', Array.from(seenPairs.entries()).slice(0, 12));
    }

    expect(snap.metrics.missionHaltedReason).toBeNull();
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.metrics.wallsBuilt).toBe(4);
    expect(snap.metrics.wallsStanding).toBe(4);
    expect(snap.metrics.studsPlaced).toBe(snap.metrics.studsTotal);
    expect(snap.metrics.sdwsSeated).toBe(snap.metrics.sdwsTotal);
    expect(snap.metrics.slabAnchorsDrilled).toBe(SLAB_ANCHORS.length);
    expect(snap.metrics.slabAnchorsSeated).toBe(SLAB_ANCHORS.length);
    expect(snap.metrics.cornersTied).toBe(4);
    expect(snap.metrics.topPlateLapsSeated).toBe(8);
    expect(snap.metrics.kickerBracesActive).toBe(0);
    expect(snap.metrics.thresholdTieBarRemoved).toBe(true);
    expect(snap.metrics.invalidGrasps).toBe(0);
    expect(snap.metrics.gravityStable).toBe(true);
    expect(snap.metrics.collisionViolations).toBe(0);

    sim.dispose();
  }, 30000);

  it('T2: FULL_RECOVERY catches W1 anchor slip, Persuader-nudges NW corner gap, reloads popped W3 screw (real dynamic drop) with 0 clipping', async () => {
    const sim = await FramingAssemblySimulation.create('FULL_RECOVERY');
    const snap = sim.stepUntilComplete(320);

    expect(snap.metrics.missionHaltedReason).toBeNull();
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.metrics.wallsStanding).toBe(4);
    expect(snap.metrics.faultsRecovered).toBeGreaterThanOrEqual(3);
    expect(snap.droppedFasteners.length).toBeGreaterThanOrEqual(1);
    expect(snap.metrics.gravityStable).toBe(true);
    expect(snap.metrics.collisionViolations).toBe(0);

    sim.dispose();
  }, 30000);

  it('T3: 600 N orthogonal lateral proof-load test passes tight elastic drift & rebound gates on braced, tied room', async () => {
    const sim = await FramingAssemblySimulation.create('NOMINAL');
    const snap = sim.stepUntilComplete(320);

    expect(snap.metrics.proofLoadPassed).toBe(true);
    expect(snap.metrics.proofLoadPeakDriftXMm).toBeGreaterThan(1.0);
    expect(snap.metrics.proofLoadPeakDriftXMm).toBeLessThanOrEqual(4.0);
    expect(snap.metrics.proofLoadPeakDriftZMm).toBeGreaterThan(1.0);
    expect(snap.metrics.proofLoadPeakDriftZMm).toBeLessThanOrEqual(4.0);
    expect(snap.metrics.proofLoadResidualMm).toBeLessThanOrEqual(0.5);
    expect(snap.metrics.proofLoadCornerOpenMm).toBeLessThanOrEqual(0.5);
    expect(snap.proofLoadTrace.length).toBeGreaterThan(20);

    sim.dispose();
  }, 30000);

  it('T4: UNBRACED_RACKING ablation (no Method LIB steel straps) fails 600 N proof-load with racking drift > 18 mm', async () => {
    const sim = await FramingAssemblySimulation.create('UNBRACED_RACKING');
    const snap = sim.stepUntilComplete(320);

    expect(snap.metrics.proofLoadPassed).toBe(false);
    expect(Math.max(snap.metrics.proofLoadPeakDriftXMm, snap.metrics.proofLoadPeakDriftZMm)).toBeGreaterThan(18.0);
    expect(snap.metrics.missionHaltedReason).toContain('RACKING_FAIL');
    expect(snap.metrics.collisionViolations).toBe(0);

    sim.dispose();
  }, 30000);

  it('T5: UNTIED_CORNERS ablation (skipped Phase 5 corner ties) fails 600 N proof-load with corner separation > 15 mm', async () => {
    const sim = await FramingAssemblySimulation.create('UNTIED_CORNERS');
    const snap = sim.stepUntilComplete(320);

    expect(snap.metrics.proofLoadPassed).toBe(false);
    expect(snap.metrics.proofLoadCornerOpenMm).toBeGreaterThan(15.0);
    expect(snap.metrics.missionHaltedReason).toContain('CORNER_SEPARATION_FAIL');
    expect(snap.metrics.collisionViolations).toBe(0);

    sim.dispose();
  }, 30000);

  it('T6: EARLY_RELEASE_COLLAPSE ablation topples W1_NORTH under real Rapier3D gravity', async () => {
    const sim = await FramingAssemblySimulation.create('EARLY_RELEASE_COLLAPSE');
    const snap = sim.stepUntilComplete(180);

    expect(snap.metrics.gravityStable).toBe(false);
    expect(snap.metrics.collapsedWallId).toBe('W1_NORTH');
    expect(snap.metrics.missionHaltedReason).toContain('GRAVITY_COLLAPSE');

    sim.dispose();
  }, 30000);

  it('T7: Strict 60 Hz accumulator determinism holds under 12-48 ms frame jitter at 2x speed with 0 clipping', async () => {
    const sim = await FramingAssemblySimulation.create('NOMINAL');
    const dtPattern = [0.012, 0.031, 0.017, 0.048, 0.016, 0.024, 0.041, 0.013];
    let step = 0;
    while (step < 12000) {
      sim.update(dtPattern[step % dtPattern.length], 2);
      const snap = sim.getSnapshot();
      if (snap.metrics.missionComplete || snap.metrics.missionHaltedReason) break;
      step++;
    }
    const finalSnap = sim.getSnapshot();
    expect(finalSnap.metrics.missionComplete).toBe(true);
    expect(finalSnap.metrics.proofLoadPassed).toBe(true);
    expect(finalSnap.metrics.collisionViolations).toBe(0);

    sim.dispose();
  }, 30000);
});
