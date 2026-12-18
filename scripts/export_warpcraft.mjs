#!/usr/bin/env node
// Standalone CLI to run a full moonbase build and export WarpCraft JSON, ASCII slices, and Python loader.

import fs from 'node:fs';
import path from 'node:path';
import { MoonbaseSim } from '../src/sim.js';
import { exportAsciiSlices, exportWarpCraftPayload, generateWarpCraftPythonLoader } from '../src/warpcraft_export.js';

const seed = Number(process.argv[2] ?? 42);
const outDir = path.resolve(process.argv[3] ?? 'exports');
fs.mkdirSync(outDir, { recursive: true });

const sim = new MoonbaseSim({ seed, numAgents: 28 });
while (sim.tick < 4500 && sim.completedTick === null) {
  sim.step(10);
}
if (sim.completedTick === null) sim.step(30);

const jsonPath = path.join(outDir, `moonbase_seed${seed}_warpcraft.json`);
const asciiPath = path.join(outDir, `moonbase_seed${seed}_ascii.txt`);
const pyPath = path.join(outDir, 'load_in_warpcraft.py');

fs.writeFileSync(jsonPath, JSON.stringify(exportWarpCraftPayload(sim)));
fs.writeFileSync(asciiPath, exportAsciiSlices(sim));
fs.writeFileSync(pyPath, generateWarpCraftPythonLoader());

const prog = sim.getProgress();
console.log(`Exported seed ${seed} @ tick ${sim.tick} (${prog.done}/${prog.total}, allPassed=${prog.systems.ready.allPassed})`);
console.log(`  JSON:  ${jsonPath}`);
console.log(`  ASCII: ${asciiPath}`);
console.log(`  Py:    ${pyPath}`);
