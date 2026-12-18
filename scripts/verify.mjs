#!/usr/bin/env node
// Multi-seed headless verification suite for the autonomous lunar swarm moonbase builder.
// Verifies across 5 independent lunar terrain seeds that:
//   - All 7 zones (Main Airlock, Lobby, Habitat+Bathrooms, Kitchen, Storage, Mechanics, Science Lab) complete
//   - 100% airtight pressurized hull (zero vacuum leaks)
//   - 100% bulkhead isolation (all 5 units isolated off Lobby; Lobby exits only via Main Airlock)
//   - 100% electrical continuity from Dual Generators + Surface Solar to every Light, Scrubber, Airlock, Waste Unit
//   - 100% sub-floor plumbing continuity from Habitat Bathrooms, Kitchen, Science Lab -> Waste Disposal
//   - 100% lighting coverage and breathable O2/CO2 atmosphere in every room
//   - Genuine ISRU foraging (agents forage metal ore & water ice beyond lander starter supplies)
//   - Genuine dynamic role switching via Bonabeau response thresholds

import { MoonbaseSim } from '../src/sim.js';
import { exportAsciiSlices, exportWarpCraftPayload, generateWarpCraftPythonLoader } from '../src/warpcraft_export.js';
import fs from 'node:fs';
import path from 'node:path';

const SEEDS = [42, 107, 256, 777, 1337];
const MAX_TICKS = 4500;

let allSeedsPassed = true;
const results = [];

for (const seed of SEEDS) {
  const sim = new MoonbaseSim({ seed, numAgents: 28 });
  const t0 = Date.now();
  while (sim.tick < MAX_TICKS && sim.completedTick === null) {
    sim.step(10);
  }
  // Give pressurization 30 extra ticks if build finished right at the end
  if (sim.completedTick === null) {
    sim.step(30);
  }
  const elapsedMs = Date.now() - t0;
  const prog = sim.getProgress();
  const sys = prog.systems;
  const totalRoleSwitches = sim.agents.reduce((s, a) => s + a.roleSwitches, 0);

  const checks = {
    buildComplete: prog.done === prog.total,
    airtight: sys.ready.airtight,
    isolated: sys.ready.isolated,
    breathable: sys.ready.breathable,
    electrical: sys.ready.electrical,
    plumbing: sys.ready.plumbing,
    lighting: sys.ready.lighting,
    foragedMetal: prog.foraged.metal >= 150,
    foragedIce: prog.foraged.ice >= 15,
    roleSwitching: totalRoleSwitches >= 80,
  };
  const passed = Object.values(checks).every(Boolean);
  if (!passed) allSeedsPassed = false;

  results.push({
    seed,
    passed,
    ticks: sim.completedTick ?? sim.tick,
    elapsedMs,
    progress: `${prog.done}/${prog.total} (${prog.pct}%)`,
    sealed: `${sys.air.sealedRooms}/${sys.air.totalRooms}`,
    breathable: `${sys.air.breathableRooms}/${sys.air.totalRooms}`,
    isolated: sys.air.isolationPassed,
    power: `${sys.electrical.poweredDevices}/${sys.electrical.totalDevices} (+${sys.electrical.netKW} kW net; ${sys.electrical.generatorsOnline} gen, ${sys.electrical.solarOnline} solar)`,
    plumbing: `${sys.plumbing.connectedFixtures}/${sys.plumbing.totalFixtures} fixtures (waste online: ${sys.plumbing.wasteUnitOnline})`,
    lighting: `${sys.lighting.litRooms}/${sys.lighting.totalRooms} rooms (${sys.lighting.poweredLights}/${sys.lighting.totalLights} lamps)`,
    foraged: `metal=${prog.foraged.metal}, ice=${prog.foraged.ice}, regSpoil=${sim.stats.excavatedRegolith}`,
    roleSwitches: totalRoleSwitches,
    checks,
  });

  // Export seed 42 snapshot for WarpCraft & ASCII inspection
  if (seed === 42) {
    const expDir = path.resolve('exports');
    fs.mkdirSync(expDir, { recursive: true });
    fs.writeFileSync(path.join(expDir, 'moonbase_warpcraft.json'), JSON.stringify(exportWarpCraftPayload(sim)));
    fs.writeFileSync(path.join(expDir, 'moonbase_ascii_slices.txt'), exportAsciiSlices(sim));
    fs.writeFileSync(path.join(expDir, 'load_in_warpcraft.py'), generateWarpCraftPythonLoader());
  }
}

console.log('\n=== COLONIZE MULTI-SEED SWARM VERIFICATION ===\n');
for (const r of results) {
  console.log(`[Seed ${r.seed}] ${r.passed ? 'PASS' : 'FAIL'} | ticks=${r.ticks} (${r.elapsedMs}ms) | built=${r.progress}`);
  console.log(`  Air:      sealed=${r.sealed}, breathable=${r.breathable}, isolated=${r.isolated}`);
  console.log(`  Power:    ${r.power}`);
  console.log(`  Plumbing: ${r.plumbing}`);
  console.log(`  Lighting: ${r.lighting}`);
  console.log(`  ISRU:     ${r.foraged} | dynamic role switches=${r.roleSwitches}`);
  if (!r.passed) {
    console.log('  Failed checks:', Object.entries(r.checks).filter(([, v]) => !v).map(([k]) => k).join(', '));
  }
}

console.log(`\nOverall: ${allSeedsPassed ? 'ALL 5 SEEDS PASSED' : 'SOME SEEDS FAILED'}\n`);
process.exit(allSeedsPassed ? 0 : 1);
