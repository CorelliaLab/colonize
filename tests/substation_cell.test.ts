import { describe, expect, it } from 'vitest';
import {
  computeAtlasSubFK,
  computeDexArmFK,
  computeVoltArmFK,
  computeVoltStickFK,
  solveAtlasSubIK,
  solveDexArmIK,
  solveVoltArmIK,
  solveVoltStickIK,
  type DexBasePose,
} from '../src/substation/kinematics.ts';
import { SubstationAssemblySimulation } from '../src/substation/simulation.ts';
import {
  EAST_MAIN_BREAKER_POS,
  PPG_LINE_CLAMP_POSITIONS,
  TX_HV_BUSHING_X,
  TX_HV_CAP_Y,
  WEST_GEN_BREAKER_POS,
} from '../src/substation/substationSpec.ts';
import type { Vec3 } from '../src/substation/types.ts';

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

describe('3-Robot HV Substation Transformer Build & Energization Cell (Series IV)', () => {
  it('T0: Analytical FK/IK round-trip matches < 0.1 mm across ATLAS-SUB, DEX-MECH, and VOLT-TECH', () => {
    // 1. ATLAS-SUB 6-DOF substation crane
    const atlasBase: Vec3 = { x: -2.45, y: 0, z: -3.4 };
    const atlasTargets: Vec3[] = [
      { x: -0.48, y: 2.15, z: -1.02 },
      { x: TX_HV_BUSHING_X, y: TX_HV_CAP_Y + 0.6, z: 0.0 },
      { x: -2.35, y: 4.5, z: 0.0 },
    ];
    for (const t of atlasTargets) {
      const ik = solveAtlasSubIK(atlasBase, 0.4, t, 0.2, 0.0, 'BUSHING_VERTICAL_SLING');
      expect(ik).not.toBeNull();
      const fk = computeAtlasSubFK(atlasBase, 0.4, ik!.q, 'BUSHING_VERTICAL_SLING');
      expect(dist3(fk.tcpPose.pos, t)).toBeLessThan(1e-4);
    }

    // 2. DEX-MECH mobile-mast 7-DOF SRS dual arms
    const dexBase: DexBasePose = { pos: { x: 2.05, y: 0, z: 1.52 }, yaw: -2.65, mastHeightM: 1.62 };
    const dexTargets: { arm: 'LEFT' | 'RIGHT'; pos: Vec3; axis: Vec3 }[] = [
      { arm: 'RIGHT', pos: { x: 1.56, y: 1.71, z: 0.15 }, axis: { x: -0.7, y: -0.45, z: -0.55 } },
      { arm: 'LEFT', pos: { x: 1.45, y: 1.95, z: 0.65 }, axis: { x: -0.6, y: 0.1, z: -0.78 } },
    ];
    for (const dt of dexTargets) {
      const ik = solveDexArmIK(dexBase, dt.arm, dt.pos, dt.axis, 'BELLEVILLE_DRIVER', 0.48);
      expect(ik).not.toBeNull();
      const fk = computeDexArmFK(dexBase, dt.arm, ik!.q, 'BELLEVILLE_DRIVER', 0.48);
      expect(dist3(fk.tcpPose.pos, dt.pos)).toBeLessThan(1e-4);
    }

    // 3. VOLT-TECH 4-DOF ASTM F711 FRP Hot-Stick & 6-DOF LOTO Arm
    const voltStickBase: Vec3 = { x: -3.55, y: 0, z: 0.55 };
    for (const ppgPt of PPG_LINE_CLAMP_POSITIONS) {
      const ik = solveVoltStickIK({ x: voltStickBase.x, y: 0, z: ppgPt.z + 0.55 }, 0, ppgPt, 'PPG_SHOTGUN_STICK');
      expect(ik).not.toBeNull();
      const fk = computeVoltStickFK({ x: voltStickBase.x, y: 0, z: ppgPt.z + 0.55 }, 0, ik!.q, 'PPG_SHOTGUN_STICK');
      expect(dist3(fk.tipPos, ppgPt)).toBeLessThan(1e-4);
    }

    const westArmIk = solveVoltArmIK({ x: -6.95, y: 0, z: 1.35 }, -Math.PI / 2, WEST_GEN_BREAKER_POS, 'LOTO_HAND');
    expect(westArmIk).not.toBeNull();
    const westArmFk = computeVoltArmFK({ x: -6.95, y: 0, z: 1.35 }, -Math.PI / 2, westArmIk!.q, 'LOTO_HAND');
    expect(dist3(westArmFk.tipPos, WEST_GEN_BREAKER_POS)).toBeLessThan(1e-4);

    const eastArmIk = solveVoltArmIK({ x: 4.45, y: 0, z: 0.62 }, Math.PI / 2, EAST_MAIN_BREAKER_POS, 'LOTO_HAND');
    expect(eastArmIk).not.toBeNull();
    const eastArmFk = computeVoltArmFK({ x: 4.45, y: 0, z: 0.62 }, Math.PI / 2, eastArmIk!.q, 'LOTO_HAND');
    expect(dist3(eastArmFk.tipPos, EAST_MAIN_BREAKER_POS)).toBeLessThan(1e-4);
  });

  it('T1: NOMINAL mode builds transformer from bare concrete slab (6 core/coil modules + 5 tank panels + external dress-out), passes 6/6 NETA gates, energizes ~640 kW online with 0 collisions & 0 boundary faults', async () => {
    const sim = await SubstationAssemblySimulation.create('NOMINAL');
    const seenPairs = new Map<string, number>();
    let snap = sim.getSnapshot();
    // Verify slab starts completely bare at t = 0!
    expect(snap.components['tx_base_skid'].status).toBe('STAGED');
    expect(snap.metrics.coreModulesMounted).toBe(0);
    expect(snap.metrics.tankPanelsMounted).toBe(0);

    for (let i = 0; i < 24000; i++) {
      sim.stepFixed();
      snap = sim.getSnapshot();
      for (const v of snap.collision.violations) {
        const key = `${v.aId} <-> ${v.bId}`;
        seenPairs.set(key, Math.min(seenPairs.get(key) ?? 0, v.clearanceMm));
      }
      if (snap.metrics.missionComplete || snap.metrics.missionHaltedReason) {
        for (let k = 0; k < 20; k++) sim.stepFixed();
        snap = sim.getSnapshot();
        break;
      }
    }
    if (seenPairs.size > 0) {
      console.error('T1 Substation collision pairs:', Array.from(seenPairs.entries()));
    }

    expect(snap.metrics.missionHaltedReason).toBeNull();
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.metrics.cadweldsDone).toBe(6);
    expect(snap.metrics.coreModulesMounted).toBe(6);
    expect(snap.metrics.tankPanelsMounted).toBe(5);
    expect(snap.metrics.radiatorsMounted).toBe(4);
    expect(snap.metrics.hvBushingsMounted).toBe(3);
    expect(snap.metrics.lvBushingsMounted).toBe(4);
    expect(snap.metrics.netaGatesPassed).toBe(6);
    expect(snap.electrical.vHvKv).toBeCloseTo(13.8, 1);
    expect(snap.electrical.vLvLLVolts).toBeGreaterThan(465);
    expect(snap.electrical.vLvLLVolts).toBeLessThanOrEqual(482);
    expect(snap.electrical.activePowerKw).toBeGreaterThan(600);
    expect(snap.electrical.phaseSequence).toBe('A-B-C');
    expect(snap.electrical.pumpRpm).toBeGreaterThan(1700);
    expect(snap.electrical.lightsIntensityFrac).toBeGreaterThan(0.9);
    expect(snap.electrical.maxJointTempC).toBeLessThan(45);
    expect(snap.metrics.ppgOrderViolations).toBe(0);
    expect(snap.metrics.electricalBoundaryViolations).toBe(0);
    expect(snap.metrics.collisionViolations).toBe(0);
    expect(snap.metrics.ikFallbacks).toBe(0);
    expect(snap.metrics.teleportViolations).toBe(0);
    expect(snap.metrics.maxGraspErrorMm).toBeLessThan(35.0);
    expect(snap.metrics.maxContactErrorMm).toBeLessThanOrEqual(25.0);
    expect(snap.physicsTelemetry.dynamicBodiesCount).toBeGreaterThanOrEqual(35);

    sim.dispose();
  }, 45000);

  it('T2: FULL_RECOVERY catches & resolves H2 porcelain sway, loose Phase-B Belleville bolt (DLRO + dropped bolt), +2.5% DETC tap (TTR), and physical OSHA repair dispatch', async () => {
    const sim = await SubstationAssemblySimulation.create('FULL_RECOVERY');
    const snap = sim.stepUntilComplete(380);

    expect(snap.metrics.missionHaltedReason).toBeNull();
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.metrics.coreModulesMounted).toBe(6);
    expect(snap.metrics.tankPanelsMounted).toBe(5);
    expect(snap.metrics.netaGatesPassed).toBe(6);
    expect(snap.metrics.faultsRecovered).toBeGreaterThanOrEqual(3);
    expect(snap.droppedHardware.length).toBeGreaterThanOrEqual(1);
    expect(snap.electrical.activePowerKw).toBeGreaterThan(600);
    expect(snap.metrics.electricalBoundaryViolations).toBe(0);
    expect(snap.metrics.collisionViolations).toBe(0);
    expect(snap.metrics.ikFallbacks).toBe(0);
    expect(snap.metrics.teleportViolations).toBe(0);
    expect(snap.metrics.maxGraspErrorMm).toBeLessThan(35.0);
    expect(snap.metrics.maxContactErrorMm).toBeLessThanOrEqual(25.0);

    // Live interactive FLIR hotspot injection & REAL physical OSHA-safe crew dispatch verification
    sim.injectLooseBusBoltHotspot();
    for (let i = 0; i < 180; i++) sim.stepFixed();
    const hotSnap = sim.getSnapshot();
    expect(hotSnap.joints['belleville_lv_b'].tempC).toBeGreaterThan(95);
    expect(hotSnap.joints['belleville_lv_b'].hotspotFault).toBe(true);

    sim.repairHotspotBolt();
    let sawDeadBusOpen = false;
    let sawDexAtPhaseB = false;
    for (let i = 0; i < 3600; i++) {
      sim.stepFixed();
      const cur = sim.getSnapshot();
      if (!cur.switchgear.westBreakerClosed && !cur.switchgear.eastMainBreakerClosed) {
        sawDeadBusOpen = true;
      }
      if (Math.hypot(cur.dex.basePos.x - 1.98, cur.dex.basePos.z + 1.24) < 0.28) {
        sawDexAtPhaseB = true;
      }
      if (cur.metrics.missionComplete) {
        // Let re-energized pump ramp back to full 640 kW and joint finish cooling
        for (let k = 0; k < 240; k++) sim.stepFixed();
        break;
      }
    }
    const coolSnap = sim.getSnapshot();
    expect(sawDeadBusOpen).toBe(true);
    expect(sawDexAtPhaseB).toBe(true);
    expect(coolSnap.physicsTelemetry.physicalRepairDispatches).toBeGreaterThanOrEqual(1);
    expect(coolSnap.joints['belleville_lv_b'].tempC).toBeLessThan(55);
    expect(coolSnap.joints['belleville_lv_b'].hotspotFault).toBe(false);
    expect(coolSnap.electrical.activePowerKw).toBeGreaterThan(600);
    expect(coolSnap.metrics.electricalBoundaryViolations).toBe(0);
    expect(coolSnap.metrics.collisionViolations).toBe(0);
    expect(coolSnap.metrics.ikFallbacks).toBe(0);

    sim.dispose();
  }, 55000);

  it('T3: Strict Electrical Safety Invariants hold across entire trace (PPG ground-first/line-first, AFB retreat, zero-load primary energization & inrush)', async () => {
    const sim = await SubstationAssemblySimulation.create('NOMINAL');
    let sawInrushSpike = false;
    let sawNoLoadPrimaryEnergize = false;
    let maxAfbViolation = 0;

    for (let i = 0; i < 24000; i++) {
      sim.stepFixed();
      const s = sim.getSnapshot();
      // ASTM F855 invariant: never have any phase clamp attached while ground clamp is detached!
      const anyPhase =
        s.switchgear.ppgPhaseClampsAttached[0] ||
        s.switchgear.ppgPhaseClampsAttached[1] ||
        s.switchgear.ppgPhaseClampsAttached[2];
      if (anyPhase) {
        expect(s.switchgear.ppgGroundClampAttached).toBe(true);
      }
      // Track real 6-10x magnetizing inrush during primary no-load energization!
      if (s.electrical.txPrimaryEnergized && !s.switchgear.eastMainBreakerClosed) {
        sawNoLoadPrimaryEnergize = true;
        if (s.electrical.inrushPeakAmps > 350) sawInrushSpike = true;
      }
      if (s.metrics.electricalBoundaryViolations > maxAfbViolation) {
        maxAfbViolation = s.metrics.electricalBoundaryViolations;
      }
      if (s.metrics.missionComplete || s.metrics.missionHaltedReason) break;
    }

    expect(sawNoLoadPrimaryEnergize).toBe(true);
    expect(sawInrushSpike).toBe(true);
    expect(maxAfbViolation).toBe(0);
    sim.dispose();
  }, 45000);

  it('T4: LOTO_VIOLATION_ARC halts on OSHA 1910.269 / IEEE 1584 ARC_FLASH_BOUNDARY_FAULT when conductive DEX enters live 13.8 kV bay', async () => {
    const sim = await SubstationAssemblySimulation.create('LOTO_VIOLATION_ARC');
    const snap = sim.stepUntilComplete(30);

    expect(snap.metrics.missionComplete).toBe(false);
    expect(snap.metrics.missionHaltedReason).toContain('ARC_FLASH_BOUNDARY_FAULT');
    expect(snap.electrical.arcFlashActive).toBe(true);
    expect(snap.metrics.electricalBoundaryViolations).toBeGreaterThan(0);
    sim.dispose();
  }, 20000);

  it('T5: SKIPPED_VACUUM_OIL_FAIL drops ASTM D877 < 30 kV & PI < 2.0 and halts at OIL_DIELECTRIC_FAIL before energization', async () => {
    const sim = await SubstationAssemblySimulation.create('SKIPPED_VACUUM_OIL_FAIL');
    const snap = sim.stepUntilComplete(340);

    expect(snap.metrics.missionComplete).toBe(false);
    expect(snap.metrics.missionHaltedReason).toContain('OIL_DIELECTRIC_FAIL');
    expect(snap.electrical.oilDielectricKv).toBeLessThan(25);
    expect(snap.electrical.polarizationIndex).toBeLessThan(1.5);
    expect(snap.electrical.txPrimaryEnergized).toBe(false);
    sim.dispose();
  }, 45000);

  it('T6: MISSING_GROUND_GRID leaves R_g > 25 Ohm and halts at NETA Gate 1 GROUND_GRID_FAIL', async () => {
    const sim = await SubstationAssemblySimulation.create('MISSING_GROUND_GRID');
    const snap = sim.stepUntilComplete(340);

    expect(snap.metrics.missionComplete).toBe(false);
    expect(snap.metrics.missionHaltedReason).toContain('GROUND_GRID_FAIL');
    expect(snap.electrical.groundResistanceOhm).toBeGreaterThan(25);
    expect(snap.electrical.projectedTouchVolts).toBeGreaterThan(500);
    sim.dispose();
  }, 45000);

  it('T7: SWAPPED_PHASE_ROTATION spins East 480 V pump backward (C-B-A) and trips REVERSE_PHASE_FAULT', async () => {
    const sim = await SubstationAssemblySimulation.create('SWAPPED_PHASE_ROTATION');
    let minPumpRpm = 0;
    let snap = sim.getSnapshot();
    for (let i = 0; i < 24000; i++) {
      sim.stepFixed();
      snap = sim.getSnapshot();
      if (snap.electrical.pumpRpm < minPumpRpm) minPumpRpm = snap.electrical.pumpRpm;
      if (snap.metrics.missionComplete || snap.metrics.missionHaltedReason) break;
    }

    expect(snap.metrics.missionComplete).toBe(false);
    expect(snap.metrics.missionHaltedReason).toContain('REVERSE_PHASE_FAULT');
    expect(snap.electrical.phaseSequence).toBe('C-B-A');
    expect(minPumpRpm).toBeLessThan(-350);
    sim.dispose();
  }, 45000);

  it('T8: Strict 60 Hz accumulator determinism holds under 12-48 ms jitter at 2x speed with 0 violations', async () => {
    const sim = await SubstationAssemblySimulation.create('NOMINAL');
    const dtPattern = [0.012, 0.031, 0.017, 0.048, 0.016, 0.024, 0.041, 0.013];
    let step = 0;
    while (step < 18000) {
      sim.update(dtPattern[step % dtPattern.length], 2);
      const s = sim.getSnapshot();
      if (s.metrics.missionComplete || s.metrics.missionHaltedReason) break;
      step++;
    }
    const finalSnap = sim.getSnapshot();
    expect(finalSnap.metrics.missionComplete).toBe(true);
    expect(finalSnap.electrical.activePowerKw).toBeGreaterThan(600);
    expect(finalSnap.metrics.collisionViolations).toBe(0);
    expect(finalSnap.metrics.electricalBoundaryViolations).toBe(0);
    expect(finalSnap.metrics.ikFallbacks).toBe(0);
    expect(finalSnap.metrics.teleportViolations).toBe(0);
    expect(finalSnap.metrics.maxGraspErrorMm).toBeLessThan(35.0);
    expect(finalSnap.metrics.maxContactErrorMm).toBeLessThanOrEqual(25.0);
    sim.dispose();
  }, 45000);

  it('T9: Online adaptation under perturbed laydown + dropped Rapier3D barricade + mid-hoist wind gust finishes 640 kW with 0 collisions & 0 IK fallbacks', async () => {
    const sim = await SubstationAssemblySimulation.create('NOMINAL');
    const movedCount = sim.perturbLaydownYard(2026);
    expect(movedCount).toBeGreaterThanOrEqual(35);

    let droppedBarricade = false;
    let firedWind = false;
    for (let i = 0; i < 24000; i++) {
      sim.stepFixed();
      const s = sim.getSnapshot();
      if (!droppedBarricade && s.timeSec > 16) {
        droppedBarricade = true;
        sim.dropBarricadeInActivePath();
      }
      if (!firedWind && s.atlas.holdingComponentId === 'tx_phase_a_coil') {
        firedWind = true;
        sim.triggerWindGust(0.85, 0.52);
      }
      if (s.metrics.missionComplete || s.metrics.missionHaltedReason) {
        for (let k = 0; k < 20; k++) sim.stepFixed();
        break;
      }
    }

    const snap = sim.getSnapshot();
    expect(snap.metrics.missionHaltedReason).toBeNull();
    expect(snap.metrics.missionComplete).toBe(true);
    expect(snap.physicsTelemetry.laydownPerturbed).toBe(true);
    expect(snap.dynamicObstacles.length).toBeGreaterThanOrEqual(1);
    expect(snap.dynamicObstacles[0].pos.y).toBeLessThan(0.75);
    expect(snap.metrics.onlineReroutes).toBeGreaterThanOrEqual(1);
    expect(snap.physicsTelemetry.slingPeakTiltDeg).toBeGreaterThan(1.8);
    expect(snap.electrical.activePowerKw).toBeGreaterThan(600);
    expect(snap.metrics.collisionViolations).toBe(0);
    expect(snap.metrics.electricalBoundaryViolations).toBe(0);
    expect(snap.metrics.ikFallbacks).toBe(0);
    expect(snap.metrics.teleportViolations).toBe(0);
    sim.dispose();
  }, 55000);

  it('T10: Real Rapier3D -9.81 m/s^2 gravity freefall proof releases hoisted 265 kg copper coil onto concrete pad and trips safety E-stop', async () => {
    const sim = await SubstationAssemblySimulation.create('NOMINAL');
    let droppedId = '';
    let startY = 0;

    for (let i = 0; i < 12000; i++) {
      sim.stepFixed();
      const s = sim.getSnapshot();
      if (s.atlas.holdingComponentId === 'tx_phase_a_coil' && s.components['tx_phase_a_coil'].pose.pos.y > 1.75) {
        startY = s.components['tx_phase_a_coil'].pose.pos.y;
        droppedId = sim.dropActiveLoadGravityTest();
        break;
      }
    }

    expect(droppedId).toBe('tx_phase_a_coil');
    expect(startY).toBeGreaterThan(1.75);

    let midY = startY;
    for (let i = 0; i < 120; i++) {
      sim.stepFixed();
      if (i === 20) midY = sim.getSnapshot().components[droppedId].pose.pos.y;
    }

    const endSnap = sim.getSnapshot();
    const endY = endSnap.components[droppedId].pose.pos.y;
    expect(midY).toBeLessThan(startY - 0.35);
    expect(endY).toBeLessThan(0.85);
    expect(endY).toBeGreaterThan(0.12);
    expect(endSnap.components[droppedId].status).toBe('DROPPED');
    expect(endSnap.metrics.missionComplete).toBe(false);
    expect(endSnap.metrics.missionHaltedReason).toContain('GRASP_LOSS_FREEFALL');
    sim.dispose();
  }, 30000);
});
