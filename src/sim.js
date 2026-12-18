// Top-level MoonbaseSim orchestrating procedural lunar terrain, hybrid stigmergic
// morphogen grammar, autonomous threshold-switching swarm, evaporating pheromone fields,
// and real-time 3D physical verification solvers (airtightness, power, plumbing, light).

import { WORLD_W, WORLD_H, WORLD_D, BLOCK, ROLES, idx3, mulberry32 } from './constants.js';
import { generateLunarTerrain } from './terrain.js';
import { SurfacePheromoneGrid } from './fields.js';
import { buildMorphogenPlan } from './grammar.js';
import { BaseSystemsState } from './systems.js';
import { createAgents, computeFrontiersAndStimuli, stepSwarm } from './swarm.js';

export class MoonbaseSim {
  constructor(opts = {}) {
    this.seed = opts.seed ?? 42;
    this.numAgents = opts.numAgents ?? 28;
    this.rng = mulberry32(this.seed * 7919 + 13);

    this.terrain = generateLunarTerrain(this.seed);
    this.voxels = this.terrain.voxels;
    this.surfaceY = this.terrain.surfaceY;
    this.plan = buildMorphogenPlan();
    this.pheromones = new SurfacePheromoneGrid();
    this.systems = new BaseSystemsState();
    this.agents = createAgents(this.numAgents, this.rng);

    // Vein harvest charges: each surface ore/ice voxel supports multiple mining trips before depleting
    this.veinDurability = new Uint8Array(WORLD_W * WORLD_H * WORLD_D);
    this.veinCharges = { ore: 0, ice: 0 };
    for (let i = 0; i < this.voxels.length; i++) {
      if (this.voxels[i] === BLOCK.ORE_VEIN) {
        this.veinDurability[i] = 3;
        this.veinCharges.ore += 3;
      } else if (this.voxels[i] === BLOCK.ICE_VEIN) {
        this.veinDurability[i] = 3;
        this.veinCharges.ice += 3;
      }
    }

    // Finite starter supplies carried by the Lunar Lander (intentionally insufficient without ISRU foraging!)
    this.inventory = {
      regolith: 30,
      metal: 45,
      ice: 12,
      components: 65, // Pre-packed reactor/scrubber/bulkhead/avionics cores from Earth
    };
    this.starterInventory = { ...this.inventory };

    this.claimedTasks = new Set();
    this.storageOnline = false;
    this.tick = 0;
    this.completedTick = null;
    this.voxelsDirty = true;

    this.stats = {
      blocksExcavated: 0,
      blocksBuilt: 0,
      excavatedRegolith: 0,
      foraged: { regolith: 0, metal: 0, ice: 0 },
    };

    // Telemetry history for live role-allocation chart & mission curve
    this.history = [];
    this.lastFrontier = computeFrontiersAndStimuli(this);
    this.systemsSummary = this.systems.solve(this.voxels, this.plan, 0);
    this.recordTelemetry();
  }

  depleteVein(voxelIdx, kind) {
    if (this.veinDurability[voxelIdx] > 1) {
      this.veinDurability[voxelIdx]--;
      this.veinCharges[kind] = Math.max(0, this.veinCharges[kind] - 1);
    } else {
      this.veinDurability[voxelIdx] = 0;
      this.veinCharges[kind] = Math.max(0, this.veinCharges[kind] - 1);
      // Surface vein visibly scars into excavated lunar regolith once depleted
      this.voxels[voxelIdx] = BLOCK.REGOLITH;
      this.voxelsDirty = true;
    }
  }

  step(steps = 1) {
    for (let s = 0; s < steps; s++) {
      this.tick++;
      const frontier = computeFrontiersAndStimuli(this);
      this.lastFrontier = frontier;

      stepSwarm(this, frontier);
      this.pheromones.evaporate(0.014);

      // Check if underground Storage module is operational (>= 2 racks installed)
      if (!this.storageOnline && this.tick % 10 === 0) {
        let racks = 0;
        for (const p of [[32, 3, 26], [35, 3, 26], [32, 3, 30], [35, 3, 30], [38, 3, 28]]) {
          if (this.voxels[idx3(p[0], p[1], p[2])] === BLOCK.STORAGE_RACK) racks++;
        }
        if (racks >= 2) this.storageOnline = true;
      }

      // Run full 3D physical verification solvers every 6 ticks (or immediately on completion)
      if (this.tick % 6 === 0 || frontier.totalDone === frontier.totalTargets) {
        this.systemsSummary = this.systems.solve(this.voxels, this.plan, 1.0);
        if (this.completedTick === null && this.systemsSummary.ready.allPassed && frontier.totalDone === frontier.totalTargets) {
          this.completedTick = this.tick;
        }
      }

      if (this.tick % 12 === 0) {
        this.recordTelemetry();
      }
    }
  }

  recordTelemetry() {
    const roleCounts = {};
    for (const r of ROLES) roleCounts[r] = 0;
    let totalSwitches = 0;
    for (const a of this.agents) {
      roleCounts[a.role]++;
      totalSwitches += a.roleSwitches;
    }
    const f = this.lastFrontier;
    const progressPct = f.totalTargets > 0 ? (f.totalDone / f.totalTargets) * 100 : 0;
    this.history.push({
      tick: this.tick,
      progressPct: Number(progressPct.toFixed(1)),
      roleCounts,
      totalSwitches,
      metal: Math.round(this.inventory.metal),
      ice: Math.round(this.inventory.ice),
      regolith: Math.round(this.inventory.regolith),
      sealedRooms: this.systemsSummary ? this.systemsSummary.air.sealedRooms : 0,
      breathableRooms: this.systemsSummary ? this.systemsSummary.air.breathableRooms : 0,
      poweredDevices: this.systemsSummary ? this.systemsSummary.electrical.poweredDevices : 0,
    });
    if (this.history.length > 360) {
      // Downsample keeping start & recent granularity bounded
      this.history = this.history.filter((_, idx) => idx % 2 === 0 || idx === this.history.length - 1);
    }
  }

  getProgress() {
    const f = this.lastFrontier;
    return {
      tick: this.tick,
      completedTick: this.completedTick,
      done: f.totalDone,
      total: f.totalTargets,
      pct: f.totalTargets > 0 ? Number(((f.totalDone / f.totalTargets) * 100).toFixed(1)) : 0,
      unlockedWaves: Array.from(f.unlocked),
      stimuli: f.stimuli,
      inventory: {
        regolith: Math.round(this.inventory.regolith),
        metal: Math.round(this.inventory.metal),
        ice: Math.round(this.inventory.ice),
        components: Math.round(this.inventory.components),
      },
      foraged: { ...this.stats.foraged },
      storageOnline: this.storageOnline,
      systems: this.systemsSummary,
    };
  }
}
