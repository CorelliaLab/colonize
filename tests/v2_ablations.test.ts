import { describe, expect, it } from 'vitest';
import { ColonizeSimulation } from '../src/v2/simulation.ts';

function runUntil(sim: ColonizeSimulation, maxSec: number, pred: () => boolean): void {
  const dt = 1 / 60;
  const maxTicks = Math.ceil(maxSec / dt);
  for (let i = 0; i < maxTicks; i++) {
    sim.step(dt);
    if (pred()) break;
  }
}

describe('Colonize v2.1 Headless Rapier3D Physics & Ablation Suite', () => {
  it('T1: Naive Greedy (missing counterweights) visibly collapses in real Rapier3D gravity', async () => {
    const sim = new ColonizeSimulation({
      elevationMode: 'LSMS_CRANE',
      policyMode: 'NAIVE_GREEDY',
      antiSwayEnabled: true,
      gravityPreset: 'LUNAR',
      roverCount: 4,
      seed: 101,
    });
    await sim.init();

    runUntil(sim, 320, () => sim.getMetrics().totalCollapseEvents >= 3);
    const m = sim.getMetrics();
    sim.dispose();

    expect(m.totalCollapseEvents).toBeGreaterThanOrEqual(2);
  });

  it('T2: LSMS Slewing Crane + Safe Counterweight DAG builds 64/64 vault with 0 collapses & passes drive-through test', async () => {
    const sim = new ColonizeSimulation({
      elevationMode: 'LSMS_CRANE',
      policyMode: 'SAFE_COUNTERWEIGHT',
      antiSwayEnabled: true,
      gravityPreset: 'LUNAR',
      roverCount: 4,
      seed: 42,
    });
    await sim.init();

    runUntil(sim, 900, () => sim.getMetrics().driveThroughVerified);
    const m = sim.getMetrics();
    sim.dispose();

    expect(m.stableCount).toBe(64);
    expect(m.totalCollapseEvents).toBe(0);
    expect(m.maxBrickTiltDeg).toBeLessThan(3.0);
    expect(m.driveThroughVerified).toBe(true);
  });

  it('T3: Singer-Seering ZVD Input Shaper drastically suppresses lunar pendulum sway vs Unshaped', async () => {
    const measureSway = async (antiSwayEnabled: boolean) => {
      const sim = new ColonizeSimulation({
        elevationMode: 'LSMS_CRANE',
        policyMode: 'SAFE_COUNTERWEIGHT',
        antiSwayEnabled,
        gravityPreset: 'LUNAR',
        roverCount: 4,
        seed: 42,
      });
      await sim.init();
      let maxSettleSwingDeg = 0;
      runUntil(sim, 90, () => {
        const snap = sim.getSnapshot();
        if (snap.lifter.fsmState === 'SETTLE_SWAY') {
          maxSettleSwingDeg = Math.max(maxSettleSwingDeg, snap.lifter.crane.swingMagDeg);
        }
        return snap.metrics.placedCount >= 6;
      });
      const peakLoaded = sim.getMetrics().peakPayloadSwingDeg;
      sim.dispose();
      return { peakLoaded, maxSettleSwingDeg };
    };

    const unshaped = await measureSway(false);
    const zvd = await measureSway(true);

    // Textbook ZVD guarantee: residual sway after slew arrival drops >90% (< 2 deg vs > 15 deg)!
    expect(unshaped.maxSettleSwingDeg).toBeGreaterThan(15.0);
    expect(zvd.maxSettleSwingDeg).toBeLessThan(2.0);
    expect(zvd.peakLoaded).toBeLessThan(unshaped.peakLoaded * 0.7);
  });

  it('T4: Hanging 8-Cable CDPR (NIST RoboCrane / CaRLO) completes 64/64 vault with strictly positive cable tensions', async () => {
    const sim = new ColonizeSimulation({
      elevationMode: 'HANGING_CDPR',
      policyMode: 'SAFE_COUNTERWEIGHT',
      antiSwayEnabled: true,
      gravityPreset: 'LUNAR',
      roverCount: 4,
      seed: 77,
    });
    await sim.init();

    let minObservedTension = Infinity;
    let allFeasible = true;
    runUntil(sim, 750, () => {
      const snap = sim.getSnapshot();
      if (snap.lifter.cdpr.minTensionN < minObservedTension) {
        minObservedTension = snap.lifter.cdpr.minTensionN;
      }
      if (!snap.lifter.cdpr.wrenchFeasible) {
        allFeasible = false;
      }
      return snap.metrics.completed;
    });
    const m = sim.getMetrics();
    sim.dispose();

    expect(m.stableCount).toBe(64);
    expect(m.totalCollapseEvents).toBe(0);
    expect(m.maxBrickTiltDeg).toBeLessThan(3.0);
    expect(minObservedTension).toBeGreaterThan(0);
    expect(allFeasible).toBe(true);
  });

  it('T5: Interactive knockOutBrick() perturbation triggers real ejection and autonomous swarm repair', async () => {
    const sim = new ColonizeSimulation({
      elevationMode: 'HANGING_CDPR',
      policyMode: 'SAFE_COUNTERWEIGHT',
      gravityPreset: 'LUNAR',
      roverCount: 4,
      seed: 19,
    });
    await sim.init();

    // Build first 20 bricks, then knock out an outer foundation brick
    runUntil(sim, 260, () => sim.getMetrics().stableCount >= 20);
    const knocked = sim.knockOutBrick('T0_FOUT_R0');
    expect(knocked).toBe(true);

    // Let simulation finish and repair the knocked-out slot
    runUntil(sim, 750, () => sim.getMetrics().completed);
    const m = sim.getMetrics();
    sim.dispose();

    expect(m.repairsCompleted).toBeGreaterThanOrEqual(1);
    expect(m.stableCount).toBe(64);
  });

  it('T6: Rover fault tolerance (2 of 4 flat-rolling rovers disabled) + Earth 9.81 m/s^2 gravity parity', async () => {
    const sim = new ColonizeSimulation({
      elevationMode: 'LSMS_CRANE',
      policyMode: 'SAFE_COUNTERWEIGHT',
      antiSwayEnabled: true,
      gravityPreset: 'EARTH',
      roverCount: 4,
      seed: 88,
    });
    await sim.init();

    // Disable 2 of 4 rovers mid-start
    sim.toggleRoverFault('S1-02');
    sim.toggleRoverFault('S1-04');

    runUntil(sim, 950, () => sim.getMetrics().completed);
    const m = sim.getMetrics();
    sim.dispose();

    expect(m.stableCount).toBe(64);
    expect(m.totalCollapseEvents).toBe(0);
    expect(m.maxBrickTiltDeg).toBeLessThan(3.0);
  });
});
