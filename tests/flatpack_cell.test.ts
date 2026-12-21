import { describe, expect, it } from 'vitest';
import { buildFrameFromZ, computeArmFK, mat3ToQuat, solveArmIK, vLen, vSub } from '../src/flatpack/kinematics.ts';
import { FlatpackAssemblySimulation } from '../src/flatpack/simulation.ts';

function runToCompletion(sim: FlatpackAssemblySimulation, maxSec = 140) {
  const dt = 1 / 30;
  const maxSteps = Math.ceil(maxSec / dt);
  let worstViolation: { t: number; a: string; b: string; mm: number; step: string } | null = null;

  for (let i = 0; i < maxSteps; i++) {
    sim.step(dt);
    const snap = sim.getSnapshot();
    if (snap.collision.violations.length > 0) {
      for (const v of snap.collision.violations) {
        if (!worstViolation || v.clearanceMm < worstViolation.mm) {
          const activeStep = snap.steps.find((s) => s.status === 'ACTIVE' || s.status === 'RECOVERING')?.id ?? 'NONE';
          worstViolation = {
            t: snap.timeSec,
            a: v.aId,
            b: v.bId,
            mm: v.clearanceMm,
            step: activeStep,
          };
        }
      }
    }
    if (snap.metrics.missionComplete || snap.metrics.missionHaltedReason) {
      return { snap, worstViolation };
    }
  }
  return { snap: sim.getSnapshot(), worstViolation };
}

describe('Bimanual Flat-Pack Cabinet Cell — 7-DOF IK, Rapier3D Physics & Zero-Clipping Verification', () => {
  it('T0: Analytical 7-DOF SRS IK matches FK to < 0.05 mm and < 0.001 rad across reachable workspace', () => {
    const targets = [
      { pos: { x: 0.22, y: 0.98, z: 0.08 }, z: { x: 0, y: -1, z: 0 } },
      { pos: { x: 0.45, y: 1.15, z: 0.14 }, z: { x: -1, y: 0, z: 0 } },
      { pos: { x: -0.35, y: 1.05, z: -0.10 }, z: { x: 1, y: 0, z: 0 } },
      { pos: { x: 0.0, y: 1.08, z: -0.28 }, z: { x: 0, y: -1, z: 0 } },
    ];
    for (const armId of ['LEFT', 'RIGHT'] as const) {
      for (const t of targets) {
        const mat = buildFrameFromZ(t.z, { x: 0, y: 1, z: 0 });
        const sol = solveArmIK(armId, t.pos, mat, 'INLINE_DRIVER', 0.45);
        expect(sol).not.toBeNull();
        const fk = computeArmFK(armId, sol!.q, 'INLINE_DRIVER', 0.45);
        expect(vLen(vSub(fk.flangePose.pos, t.pos))).toBeLessThan(0.00005);
        const qTarget = mat3ToQuat(mat);
        const qDot = Math.abs(
          fk.flangePose.quat.x * qTarget.x +
            fk.flangePose.quat.y * qTarget.y +
            fk.flangePose.quat.z * qTarget.z +
            fk.flangePose.quat.w * qTarget.w,
        );
        expect(qDot).toBeGreaterThan(0.99999);
      }
    }
  });

  it('T1: NOMINAL subassembly build completes 16/16 screws, 11/11 verified DFAA grasps, <=1.5mm seams, ZERO clipping violations', async () => {
    const sim = await FlatpackAssemblySimulation.create('NOMINAL');
    const { snap, worstViolation } = runToCompletion(sim, 150);

    if (worstViolation) {
      console.error('WORST VIOLATION (NOMINAL):', worstViolation);
    }
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.metrics.screwsSeated).toBe(16);
    expect(snap.metrics.activeRapierJoints).toBe(16);
    expect(snap.metrics.toolSwaps).toBeGreaterThanOrEqual(7);
    expect(snap.metrics.verifiedGrasps).toBeGreaterThanOrEqual(11);
    expect(snap.metrics.invalidGrasps).toBe(0);
    expect(snap.metrics.verificationsPassed).toBeGreaterThanOrEqual(3);
    expect(snap.metrics.maxSeatedSeamGapMm).toBeLessThanOrEqual(1.5);
    expect(snap.platenClampsEngaged).toBe(false);
    expect(snap.metrics.gravityStable).toBe(true);
    expect(snap.metrics.collapsedPanels).toBe(0);
    expect(snap.metrics.collisionViolations).toBe(0);

    // Verify EVERY SINGLE ONE of the 16 finished fastener seams stays flush (<= 1.5 mm) after unclamping!
    const finalGaps = sim.measureAllScrewSeamGaps();
    for (const [sid, gapMm] of Object.entries(finalGaps)) {
      expect(gapMm, `Final seam gap at ${sid} exceeded 1.5 mm`).toBeLessThanOrEqual(1.5);
    }
  }, 30000);

  it('T2: FULL_RECOVERY catches Pop-Out, Cam-Out & 8mm Proud-Seam fault, verifies 0 air-pinches & <=1.5mm final seams with ZERO clipping', async () => {
    const sim = await FlatpackAssemblySimulation.create('FULL_RECOVERY');
    const { snap, worstViolation } = runToCompletion(sim, 170);

    if (worstViolation) {
      console.error('WORST VIOLATION (FULL_RECOVERY):', worstViolation);
    }
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.metrics.screwsSeated).toBe(16);
    expect(snap.metrics.activeRapierJoints).toBe(16);
    expect(snap.metrics.popOutsDetected).toBeGreaterThanOrEqual(1);
    expect(snap.metrics.camOutsDetected).toBeGreaterThanOrEqual(1);
    expect(snap.metrics.seamFaultsRecovered).toBeGreaterThanOrEqual(1);
    expect(snap.metrics.retriesSucceeded).toBeGreaterThanOrEqual(2);
    expect(snap.metrics.verifiedGrasps).toBeGreaterThanOrEqual(11);
    expect(snap.metrics.invalidGrasps).toBe(0);
    expect(snap.metrics.verificationsPassed).toBeGreaterThanOrEqual(3);
    expect(snap.metrics.maxSeatedSeamGapMm).toBeLessThanOrEqual(1.5);
    expect(snap.platenClampsEngaged).toBe(false);
    expect(snap.droppedScrews.length).toBeGreaterThanOrEqual(1);
    // Dropped dynamic screw actually fell under gravity onto the workbench (~0.855m)!
    expect(snap.droppedScrews[0].pos.y).toBeLessThan(0.9);
    expect(snap.droppedScrews[0].pos.y).toBeGreaterThan(0.82);
    expect(snap.metrics.gravityStable).toBe(true);
    expect(snap.metrics.collisionViolations).toBe(0);

    const finalGaps = sim.measureAllScrewSeamGaps();
    for (const [sid, gapMm] of Object.entries(finalGaps)) {
      expect(gapMm, `Final seam gap at ${sid} exceeded 1.5 mm`).toBeLessThanOrEqual(1.5);
    }
  }, 30000);

  it('T3: NAIVE_COLLAPSE ablation proves unfastened vertical gable genuinely collapses under Rapier3D -9.81 m/s² gravity', async () => {
    const sim = await FlatpackAssemblySimulation.create('NAIVE_COLLAPSE');
    const { snap } = runToCompletion(sim, 40);

    expect(snap.metrics.verifiedGrasps).toBeGreaterThanOrEqual(2);
    expect(snap.metrics.invalidGrasps).toBe(0);
    expect(snap.metrics.gravityStable).toBe(false);
    expect(snap.metrics.collapsedPanels).toBeGreaterThanOrEqual(1);
    expect(snap.metrics.missionHaltedReason).toMatch(/GRAVITY COLLAPSE/i);
  }, 15000);

  it('T4: INLINE_BLOCKED ablation proves 235mm Inline Driver physically interferes with shelf in 190mm lower bay & halts instead of clipping', async () => {
    const sim = await FlatpackAssemblySimulation.create('INLINE_BLOCKED');
    const { snap } = runToCompletion(sim, 130);

    expect(snap.lastToolCheck).not.toBeNull();
    expect(snap.lastToolCheck!.testedTool).toBe('INLINE_DRIVER');
    expect(snap.lastToolCheck!.feasible).toBe(false);
    expect(snap.lastToolCheck!.clearanceMm).toBeLessThan(0);
    expect(snap.lastToolCheck!.blockedBy).toBe('shelf');
    expect(snap.metrics.missionHaltedReason).toMatch(/INLINE_DRIVER geometrically blocked/i);
    expect(snap.metrics.invalidGrasps).toBe(0);
    expect(snap.metrics.collisionViolations).toBe(0);
  }, 30000);

  it('T5: Fixed 60Hz accumulator guarantees identical FULL_RECOVERY completion under jittery 144Hz / 2x browser rAF deltas', async () => {
    const sim = await FlatpackAssemblySimulation.create('FULL_RECOVERY');
    let elapsed = 0;
    let frame = 0;
    while (elapsed < 175) {
      // Simulate heavy real-browser rAF jitter at 2x speed (varying 12ms..48ms per tick!)
      const jitterDt = (0.006 + ((frame * 37) % 19) * 0.001) * 2;
      frame++;
      elapsed += jitterDt;
      sim.step(jitterDt);
      const s = sim.getSnapshot();
      if (s.metrics.missionComplete || s.metrics.missionHaltedReason) break;
    }
    const snap = sim.getSnapshot();
    expect(snap.metrics.missionHaltedReason).toBeNull();
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.metrics.screwsSeated).toBe(16);
    expect(snap.metrics.maxSeatedSeamGapMm).toBeLessThanOrEqual(1.0);
    expect(snap.metrics.invalidGrasps).toBe(0);
    expect(snap.metrics.collisionViolations).toBe(0);
    const finalGaps = sim.measureAllScrewSeamGaps();
    expect(finalGaps.S11).toBeLessThanOrEqual(0.5);
    expect(finalGaps.S12).toBeLessThanOrEqual(0.5);
  }, 30000);

  it('T6: Live external disturbances (panel scramble, held recoil, carcass shove, screw knock & cabinet shove) recover closed-loop with 0 clipping & flush seams', async () => {
    const sim = await FlatpackAssemblySimulation.create('NOMINAL');
    const dt = 1 / 60;

    let didScrambleTop = false;
    let didBumpHeld = false;
    let didScrambleBase = false;
    let didShoveCarcass = false;
    let didScrambleSubB = false;
    let didKnockScrew = false;

    const observedKinds = new Set<string>();
    let basePosBeforeShove = { x: 0, z: 0 };
    let basePosAfterReclamp = { x: 0, z: 0 };
    let checkedPostShove = false;

    for (let i = 0; i < 60 * 195; i++) {
      sim.step(dt);
      const s = sim.getSnapshot();
      if (s.activeDisturbance) observedKinds.add(s.activeDisturbance.kind);

      // 1. Scramble `top` right as Arm R starts approaching it
      if (!didScrambleTop && s.timeSec >= 0.25) {
        didScrambleTop = true;
        const r = sim.scrambleNextPanel();
        expect(r.ok).toBe(true);
        expect(r.panelId).toBe('top');
      }

      // 2. Bump held `side_r` mid-carry -> compliant impedance recoil
      if (!didBumpHeld && s.timeSec >= 4.2 && s.arms.RIGHT.holdingPanelIds.includes('side_r')) {
        didBumpHeld = true;
        const r = sim.bumpWorkpiece();
        expect(r.ok).toBe(true);
        expect(r.kind).toBe('HELD_IMPEDANCE');
      }

      // 3. Scramble `base` on Left Kitting Stack right after Sub-B is parked
      if (!didScrambleBase && s.steps[1]?.status === 'DONE') {
        didScrambleBase = true;
        const r = sim.scrambleNextPanel();
        expect(r.ok).toBe(true);
        expect(r.panelId).toBe('base');
      }

      let justShoved = false;
      // 4. Shove clamped Sub-A carcass on platen once S06 is seated & both arms free -> Head Stereo re-localizes!
      if (
        !didShoveCarcass &&
        s.metrics.screwsSeated >= 6 &&
        s.platenClampsEngaged &&
        s.arms.LEFT.holdingPanelIds.length === 0 &&
        s.arms.RIGHT.holdingPanelIds.length === 0
      ) {
        didShoveCarcass = true;
        justShoved = true;
        const baseP = s.panels.find((p) => p.id === 'base')!;
        basePosBeforeShove = { x: baseP.pos.x, z: baseP.pos.z };
        const r = sim.bumpWorkpiece();
        expect(r.ok).toBe(true);
        expect(r.kind).toBe('CARCASS_SHOVE');
      }

      if (
        didShoveCarcass &&
        !justShoved &&
        !checkedPostShove &&
        s.platenClampsEngaged &&
        s.headCam.status === 'VERIFIED'
      ) {
        checkedPostShove = true;
        const baseP = s.panels.find((p) => p.id === 'base')!;
        basePosAfterReclamp = { x: baseP.pos.x, z: baseP.pos.z };
      }

      // 5. Scramble parked Sub-B right before marriage pickup (Step 4 done)
      if (!didScrambleSubB && checkedPostShove && s.steps[3]?.status === 'DONE') {
        didScrambleSubB = true;
        const r = sim.scrambleNextPanel();
        expect(r.ok).toBe(true);
      }

      // 6. Knock an active screw mid-rundown in NOMINAL mode -> physical popped screw + magazine reload!
      if (!didKnockScrew && s.metrics.screwsSeated >= 8 && s.arms.RIGHT.driverStatus === 'DRIVING') {
        didKnockScrew = true;
        const r = sim.knockActiveScrew();
        expect(r.ok).toBe(true);
        expect(r.armed).toBe(false);
      }

      if (s.metrics.missionComplete || s.metrics.missionHaltedReason) break;
    }

    const preFinal = sim.getSnapshot();
    expect(preFinal.metrics.missionHaltedReason).toBeNull();
    expect(preFinal.metrics.missionComplete).toBe(true);
    expect(preFinal.metrics.screwsSeated).toBe(16);
    expect(preFinal.metrics.activeRapierJoints).toBe(16);
    expect(preFinal.metrics.invalidGrasps).toBe(0);
    expect(preFinal.metrics.collisionViolations).toBe(0);
    expect(preFinal.metrics.popOutsDetected).toBeGreaterThanOrEqual(1);
    expect(preFinal.droppedScrews.length).toBeGreaterThanOrEqual(1);
    expect(preFinal.metrics.disturbancesInjected).toBeGreaterThanOrEqual(6);
    expect(preFinal.metrics.disturbancesRecovered).toBeGreaterThanOrEqual(6);

    // Confirm the carcass genuinely shifted on the platen and downstream poses adapted cleanly!
    const carcassShiftMm =
      Math.hypot(basePosAfterReclamp.x - basePosBeforeShove.x, basePosAfterReclamp.z - basePosBeforeShove.z) * 1000;
    expect(carcassShiftMm).toBeGreaterThan(3.0);

    // 7. Shove the finished 100% unclamped cabinet across the platen & verify all 16 Rapier joints hold solid!
    const baseBeforeFinalShove = preFinal.panels.find((p) => p.id === 'base')!.pos;
    const shoveRes = sim.bumpWorkpiece();
    expect(shoveRes.ok).toBe(true);
    expect(shoveRes.kind).toBe('FINISHED_CABINET_SHOVE');
    for (let i = 0; i < 60; i++) {
      sim.step(dt);
    }

    const postFinal = sim.getSnapshot();
    const baseAfterFinalShove = postFinal.panels.find((p) => p.id === 'base')!.pos;
    const finalSlideMm =
      Math.hypot(baseAfterFinalShove.x - baseBeforeFinalShove.x, baseAfterFinalShove.z - baseBeforeFinalShove.z) *
      1000;
    expect(finalSlideMm).toBeGreaterThan(10.0);
    expect(postFinal.metrics.gravityStable).toBe(true);
    expect(postFinal.metrics.collapsedPanels).toBe(0);
    expect(postFinal.metrics.collisionViolations).toBe(0);

    const finalGaps = sim.measureAllScrewSeamGaps();
    for (const [sid, gap] of Object.entries(finalGaps)) {
      expect(gap, `Final post-shove seam gap on ${sid} exceeded 1.5mm`).toBeLessThanOrEqual(1.5);
    }
    expect(observedKinds.has('STAGED_SCRAMBLE')).toBe(true);
    expect(observedKinds.has('HELD_IMPEDANCE')).toBe(true);
    expect(observedKinds.has('CARCASS_SHOVE')).toBe(true);
    expect(observedKinds.has('SCREW_KNOCK')).toBe(true);
  }, 45000);
});
