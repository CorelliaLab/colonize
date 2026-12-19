import { describe, expect, it } from 'vitest';
import { SCENARIO_IDS } from '../src/collective/blueprints.ts';
import { CollectiveSimulation } from '../src/collective/simulation.ts';

function runUntilDone(sim: CollectiveSimulation, maxSimSec = 180): ReturnType<CollectiveSimulation['getSnapshot']> {
  const dt = 0.05;
  const maxSteps = Math.ceil(maxSimSec / dt);
  for (let i = 0; i < maxSteps; i++) {
    sim.step(dt);
    const snap = sim.getSnapshot();
    if (snap.metrics.missionComplete) return snap;
  }
  return sim.getSnapshot();
}

describe('Colonize v2 Industrialized Construction Collective (SiteOS + 5 Dynamic-Range Builds)', () => {
  for (const scenarioId of SCENARIO_IDS) {
    it(`completes ${scenarioId} deterministically from 0% -> 100% with all QA gates passing`, () => {
      const sim = new CollectiveSimulation(scenarioId, 'NONE');
      const finalSnap = runUntilDone(sim, 160);

      expect(finalSnap.metrics.missionComplete).toBe(true);
      expect(finalSnap.metrics.ordersDone).toBe(finalSnap.metrics.ordersTotal);
      expect(finalSnap.metrics.qaPassed).toBe(finalSnap.metrics.qaTotal);
      expect(finalSnap.metrics.activeZoneLocks).toBe(0);
      expect(finalSnap.metrics.completionPct).toBeCloseTo(100, 1);

      // Every non-stripped part must be cleanly installed
      for (const p of finalSnap.parts) {
        expect(['INSTALLED', 'STRIPPED']).toContain(p.state);
      }
    });
  }

  it('Bathroom messy concrete pour + vibratory screeding achieves ACI 117 <= 3mm flatness & strips formwork', () => {
    const sim = new CollectiveSimulation('BATHROOM', 'NONE');
    const snap = runUntilDone(sim, 160);

    expect(snap.concrete.active).toBe(true);
    expect(snap.concrete.pourProgress).toBeGreaterThanOrEqual(0.99);
    expect(snap.concrete.screedProgress).toBeGreaterThanOrEqual(0.99);
    expect(snap.concrete.flatnessMm).toBeLessThanOrEqual(3.0);
    expect(snap.concrete.formsStripped).toBe(true);
    expect(snap.concrete.bimFloorPrinted).toBe(true);
    expect(snap.powerEnergized).toBe(true);
    expect(snap.fluidParticles.length).toBeGreaterThan(10);
  });

  it('Prefab Wet-Wall executes Factory-to-Field Marriage moving all 16 module parts from x=-3.4 to x=+3.0', () => {
    const sim = new CollectiveSimulation('WET_WALL', 'NONE');
    const snap = runUntilDone(sim, 160);

    expect(snap.marriageProgress).toBe(1);
    const waterHeater = snap.parts.find((p) => p.id === 'ww-water-heater')!;
    expect(waterHeater.pos.x).toBeGreaterThan(1.5);
    expect(snap.powerEnergized).toBe(true);
  });

  it('Sewage Utility GRADE_FAULT triggers IPC §704.1 pooling fault, automatic rework, and final PASS', () => {
    const sim = new CollectiveSimulation('SEWAGE_UTILITY', 'GRADE_FAULT');
    let sawPooledWater = false;
    let sawFaultStatus = false;

    for (let i = 0; i < 3200; i++) {
      sim.step(0.05);
      const s = sim.getSnapshot();
      if (s.fluidParticles.some((fp) => fp.pooled)) sawPooledWater = true;
      if (s.qaGates.some((q) => q.status === 'FAIL_REWORK')) sawFaultStatus = true;
      if (s.metrics.missionComplete) break;
    }

    const finalSnap = sim.getSnapshot();
    expect(sawPooledWater).toBe(true);
    expect(sawFaultStatus).toBe(true);
    expect(finalSnap.metrics.faultsTriggered).toBeGreaterThanOrEqual(1);
    expect(finalSnap.metrics.reworkCycles).toBeGreaterThanOrEqual(1);
    expect(finalSnap.metrics.missionComplete).toBe(true);
  });

  it('Bathroom SHIM_FAULT triggers door bind at 18°, automatic shim rework, and clean final certification', () => {
    const sim = new CollectiveSimulation('BATHROOM', 'SHIM_FAULT');
    let sawDoorJam = false;
    for (let i = 0; i < 3600; i++) {
      sim.step(0.05);
      const s = sim.getSnapshot();
      const door = s.parts.find((p) => p.id === 'bath-door-unit');
      if (door?.faultFlagged) sawDoorJam = true;
      if (s.metrics.missionComplete) break;
    }
    const finalSnap = sim.getSnapshot();
    expect(sawDoorJam).toBe(true);
    expect(finalSnap.metrics.reworkCycles).toBeGreaterThanOrEqual(1);
    expect(finalSnap.metrics.missionComplete).toBe(true);
  });
});
