// Autonomous Homogeneous Swarm Agents:
//   - Bonabeau response-threshold behavior switching: P_k = s_k^n / (s_k^n + theta_k^n)
//   - Task reinforcement / hysteresis (emergent temporary specialists without central scheduling)
//   - Local 3D stigmergic frontier discovery & physical reachability checks
//   - Surface ISRU foraging with evaporating ore/ice pheromone trails
//   - 3D ramp/doorway waypoint navigation between lunar surface and underground modules

import {
  WORLD_W,
  WORLD_H,
  WORLD_D,
  BLOCK,
  BLOCK_META,
  BLOCK_COST,
  ROLES,
  ROOM_ID,
  DIRS6,
  idx3,
} from './constants.js';
import { TASK_KIND } from './grammar.js';
import { PAD_SURFACE_Y } from './terrain.js';

// Room doorway anchor points for clean 3D waypoint routing through the ramp, airlock & lobby
const WAYPOINTS = {
  RAMP_TOP: { x: 24.5, y: PAD_SURFACE_Y + 1, z: 42.0 },
  RAMP_MID: { x: 24.5, y: 7.0, z: 38.0 },
  RAMP_BOT: { x: 24.5, y: 3.0, z: 34.0 },
  AIRLOCK:  { x: 24.5, y: 3.0, z: 31.0 },
  LOBBY:    { x: 24.5, y: 3.0, z: 23.5 },
};

const ROOM_DOORS = {
  [ROOM_ID.MECHANICS]:   { x: 29.5, y: 3.0, z: 20.5 },
  [ROOM_ID.STORAGE]:     { x: 29.5, y: 3.0, z: 27.5 },
  [ROOM_ID.HABITAT]:     { x: 19.0, y: 3.0, z: 20.5 },
  [ROOM_ID.BATHROOM]:    { x: 10.5, y: 3.0, z: 20.5 },
  [ROOM_ID.KITCHEN]:     { x: 19.0, y: 3.0, z: 27.5 },
  [ROOM_ID.SCIENCE_LAB]: { x: 24.5, y: 3.0, z: 17.0 },
};

export function createAgents(count, rng) {
  const agents = [];
  for (let i = 0; i < count; i++) {
    const a = (i / count) * Math.PI * 2;
    const rad = 2.0 + rng() * 2.2;
    const x = Math.max(18, Math.min(30, 24.5 + Math.cos(a) * rad));
    const z = Math.max(39, Math.min(43, 42.2 + Math.sin(a) * Math.min(1.5, rad * 0.5)));

    // Homogeneous agents with mild biological threshold variance
    const theta = {};
    for (const role of ROLES) {
      theta[role] = 0.44 + rng() * 0.16;
    }

    agents.push({
      id: i,
      x,
      y: PAD_SURFACE_Y + 1,
      z,
      yaw: rng() * Math.PI * 2,
      role: i % 3 === 0 ? 'forage' : 'excavate',
      theta,
      state: 'idle', // 'idle' | 'move_task' | 'work' | 'forage_search' | 'forage_mine' | 'forage_return'
      targetTask: null,
      targetPos: null,
      waypoints: [],
      workTimer: 0,
      carryType: null, // 'metal' | 'ice' | 'regolith' | null
      carryAmt: 0,
      forageWant: 'metal',
      wanderAngle: rng() * Math.PI * 2,
      wanderTimer: 0,
      memoryNode: null,
      tasksDone: 0,
      roleSwitches: 0,
    });
  }
  return agents;
}

export function canAfford(inv, blockId) {
  const c = BLOCK_COST[blockId];
  if (!c) return true;
  return (
    inv.regolith >= c.regolith &&
    inv.metal >= c.metal &&
    inv.ice >= c.ice &&
    inv.components >= c.components
  );
}

export function spendCost(inv, blockId) {
  const c = BLOCK_COST[blockId];
  if (!c) return;
  inv.regolith = Math.max(0, inv.regolith - c.regolith);
  inv.metal = Math.max(0, inv.metal - c.metal);
  inv.ice = Math.max(0, inv.ice - c.ice);
  inv.components = Math.max(0, inv.components - c.components);
}

// Compute which developmental morphogen waves (0..7) are currently unlocked based on local progress
export function computeActiveWaves(sim) {
  const { voxels, plan } = sim;
  const waveDone = new Int32Array(8);
  const waveTotal = new Int32Array(8);
  const waveExcDone = new Int32Array(8);
  const waveExcTotal = new Int32Array(8);

  for (let i = 0; i < plan.targets.length; i++) {
    const t = plan.targets[i];
    const w = t.wave;
    if (w >= 8) continue;
    waveTotal[w]++;
    const cur = voxels[t.idx];
    if (cur === t.block) waveDone[w]++;
    if (t.kind === TASK_KIND.EXCAVATE) {
      waveExcTotal[w]++;
      if (cur === BLOCK.AIR) waveExcDone[w]++;
    }
  }

  const unlocked = new Uint8Array(8);
  unlocked[0] = 1; // Wave 0 (Entry Ramp + Surface Solar) active immediately on touchdown

  // Wave 1 (Main Airlock) unlocks once ramp reaches bottom vestibule (z=34..35 open) or >= 65% ramp excavated
  const rampPct = waveExcTotal[0] > 0 ? waveExcDone[0] / waveExcTotal[0] : 1;
  const vestibuleOpen = voxels[idx3(24, 3, 34)] === BLOCK.AIR || voxels[idx3(24, 4, 35)] === BLOCK.AIR;
  if (rampPct >= 0.55 || vestibuleOpen) unlocked[1] = 1;

  // Wave 2 (Central Lobby) unlocks once Airlock is >= 45% excavated
  const airlockPct = waveExcTotal[1] > 0 ? waveExcDone[1] / waveExcTotal[1] : 1;
  if (unlocked[1] && airlockPct >= 0.45) unlocked[2] = 1;

  // Waves 3..4 (Mechanics & Storage) unlock once Lobby is >= 35% excavated
  const lobbyPct = waveExcTotal[2] > 0 ? waveExcDone[2] / waveExcTotal[2] : 1;
  if (unlocked[2] && lobbyPct >= 0.35) {
    unlocked[3] = 1; // Mechanics (Power Generators + Waste Recycler)
    unlocked[4] = 1; // Storage (Underground ISRU Depot)
  }

  // Waves 5..7 (Habitat+Bathrooms, Kitchen, Science Lab) unlock once Lobby is >= 55% excavated
  if (unlocked[2] && lobbyPct >= 0.55) {
    unlocked[5] = 1; // Habitat + Bathrooms
    unlocked[6] = 1; // Kitchen
    unlocked[7] = 1; // Science Lab
  }

  return { unlocked, waveDone, waveTotal };
}

function hasAdjOpen6(x, y, z, voxels) {
  for (let d = 0; d < 6; d++) {
    const nx = x + DIRS6[d][0];
    const ny = y + DIRS6[d][1];
    const nz = z + DIRS6[d][2];
    if (nx < 0 || nx >= WORLD_W || ny < 0 || ny >= WORLD_H || nz < 0 || nz >= WORLD_D) continue;
    const nb = voxels[idx3(nx, ny, nz)];
    if (nb === BLOCK.AIR || nb === BLOCK.AIRLOCK_DOOR || nb === BLOCK.BULKHEAD_DOOR) return true;
  }
  return false;
}

function hasAdjOpenOrStructure26(x, y, z, voxels) {
  for (let dy = -1; dy <= 1; dy++) {
    const ny = y + dy;
    if (ny < 0 || ny >= WORLD_H) continue;
    for (let dz = -1; dz <= 1; dz++) {
      const nz = z + dz;
      if (nz < 0 || nz >= WORLD_D) continue;
      for (let dx = -1; dx <= 1; dx++) {
        if (dx === 0 && dy === 0 && dz === 0) continue;
        const nx = x + dx;
        if (nx < 0 || nx >= WORLD_W) continue;
        const nb = voxels[idx3(nx, ny, nz)];
        if (nb === BLOCK.AIR || nb >= BLOCK.FLOOR) {
          return true;
        }
      }
    }
  }
  return false;
}

// Interior blocks at Y=3..4 that must have raw regolith excavated to AIR before installation
function needsInteriorExcavationFirst(t) {
  if (t.y < 3 || t.y > 4) return false;
  const b = t.block;
  return (
    b === BLOCK.GENERATOR ||
    b === BLOCK.WASTE_UNIT ||
    b === BLOCK.SCRUBBER ||
    b === BLOCK.BUNK ||
    b === BLOCK.BATH_FIXTURE ||
    b === BLOCK.KITCHEN_UNIT ||
    b === BLOCK.STORAGE_RACK ||
    b === BLOCK.WORKBENCH ||
    b === BLOCK.LAB_BENCH ||
    b === BLOCK.PARTITION ||
    b === BLOCK.AIRLOCK_DOOR ||
    b === BLOCK.BULKHEAD_DOOR ||
    b === BLOCK.CONDUIT
  );
}

// Local stigmergic reachability check: can a voxel be excavated/built right now given its 3D neighborhood?
function isTaskLocallyReady(t, voxels) {
  const { x, y, z, block, kind } = t;
  const cur = voxels[t.idx];
  if (cur === block) return false;

  // Surface solar & top ramp conduit are directly exposed on the lunar surface
  if (y >= PAD_SURFACE_Y) {
    if (block === BLOCK.SOLAR) {
      return voxels[idx3(x, y - 1, z)] === BLOCK.FLOOR;
    }
    return true;
  }

  if (kind === TASK_KIND.EXCAVATE) {
    // Must be on the active 6-neighbor dig frontier (or top-down diagonal on the entry ramp)
    if (hasAdjOpen6(x, y, z, voxels)) return true;
    if (z >= 34 && z <= 41 && x >= 23 && x <= 25) {
      if (y + 1 < WORLD_H && voxels[idx3(x, y + 1, z)] === BLOCK.AIR) return true;
      if (z + 1 < WORLD_D && y + 1 < WORLD_H && voxels[idx3(x, y + 1, z + 1)] === BLOCK.AIR) return true;
    }
    return false;
  }

  if (kind === TASK_KIND.PLUMB) {
    // Sub-floor pipes at Y=2 lay once interior space above (or 26-neighbor open space) is excavated
    return hasAdjOpenOrStructure26(x, y, z, voxels);
  }

  if (kind === TASK_KIND.SINTER) {
    if (block === BLOCK.PARTITION) {
      const below = voxels[idx3(x, y - 1, z)];
      return cur === BLOCK.AIR && (below === BLOCK.FLOOR || below === BLOCK.PIPE || below === BLOCK.PARTITION);
    }
    if (block === BLOCK.AIRLOCK_DOOR || block === BLOCK.BULKHEAD_DOOR) {
      return cur === BLOCK.AIR;
    }
    // Floors (Y=2), perimeter walls (Y=3..4), ceilings (Y=5), ramp walls: reachable from any adjacent open 26-neighbor
    return hasAdjOpenOrStructure26(x, y, z, voxels);
  }

  if (kind === TASK_KIND.WIRE) {
    if (block === BLOCK.GENERATOR) {
      const below = voxels[idx3(x, y - 1, z)];
      return cur === BLOCK.AIR && (below === BLOCK.FLOOR || below === BLOCK.PIPE);
    }
    if (block === BLOCK.LIGHT) {
      return hasAdjOpenOrStructure26(x, y, z, voxels);
    }
    if (block === BLOCK.CONDUIT) {
      if (y === 4 && z < 33) {
        // Vertical riser at Y=4 inside rooms: install once cell is excavated and Y=3 machine below is placed
        const below = voxels[idx3(x, 3, z)];
        return cur === BLOCK.AIR && below !== BLOCK.REGOLITH && below !== BLOCK.AIR;
      }
      return hasAdjOpenOrStructure26(x, y, z, voxels);
    }
    return hasAdjOpenOrStructure26(x, y, z, voxels);
  }

  // OUTFIT (Scrubbers, Waste Unit, Bunks, Bathroom, Kitchen, Storage Racks, Workbenches, Lab Benches)
  const below = voxels[idx3(x, y - 1, z)];
  const floorReady = below === BLOCK.FLOOR || below === BLOCK.PIPE;
  return cur === BLOCK.AIR && floorReady;
}

// Build current stigmergic task frontiers and compute colony-wide stimuli s_k in [0, 1]
export function computeFrontiersAndStimuli(sim) {
  const { voxels, plan, inventory, claimedTasks } = sim;
  const { unlocked, waveDone, waveTotal } = computeActiveWaves(sim);

  const queues = {
    excavate: [],
    sinter: [],
    plumb: [],
    wire: [],
    outfit: [],
  };

  // Compute remaining material demand across the entire unfinished base
  let needRegolith = 0;
  let needMetal = 0;
  let needIce = 0;
  let totalDone = 0;

  for (let i = 0; i < plan.targets.length; i++) {
    const t = plan.targets[i];
    const cur = voxels[t.idx];
    if (cur === t.block) {
      totalDone++;
      continue;
    }
    const cost = BLOCK_COST[t.block];
    if (cost) {
      needRegolith += cost.regolith;
      needMetal += cost.metal;
      needIce += cost.ice;
    }
    if (!unlocked[t.wave]) continue;
    if (claimedTasks.has(t.idx)) continue;

    // Two-stage interior dig-then-install: raw rock in a future fixture/door/riser spot must be excavated first!
    if (
      needsInteriorExcavationFirst(t) &&
      (cur === BLOCK.REGOLITH || cur === BLOCK.ORE_VEIN || cur === BLOCK.ICE_VEIN)
    ) {
      if (hasAdjOpen6(t.x, t.y, t.z, voxels)) {
        queues.excavate.push({
          ...t,
          block: BLOCK.AIR,
          kind: TASK_KIND.EXCAVATE,
          order: 1,
        });
      }
      continue;
    }

    if (!isTaskLocallyReady(t, voxels)) continue;

    if (t.kind === TASK_KIND.EXCAVATE) queues.excavate.push(t);
    else if (t.kind === TASK_KIND.SINTER) queues.sinter.push(t);
    else if (t.kind === TASK_KIND.PLUMB) queues.plumb.push(t);
    else if (t.kind === TASK_KIND.WIRE) queues.wire.push(t);
    else if (t.kind === TASK_KIND.OUTFIT) queues.outfit.push(t);
  }

  // Count how many frontier tasks are actually affordable right now
  const affSinter = queues.sinter.filter((t) => canAfford(inventory, t.block)).length;
  const affPlumb = queues.plumb.filter((t) => canAfford(inventory, t.block)).length;
  const affWire = queues.wire.filter((t) => canAfford(inventory, t.block)).length;
  const affOutfit = queues.outfit.filter((t) => canAfford(inventory, t.block)).length;

  // Resource scarcity drives FORAGE stimulus (just like swarm_intelligence's hive store!)
  const metalDeficit = Math.max(0, Math.min(needMetal, 65) - inventory.metal) / 65;
  const iceDeficit = Math.max(0, Math.min(needIce, 24) - inventory.ice) / 24;
  const regDeficit = Math.max(0, Math.min(needRegolith, 35) - inventory.regolith) / 35;

  let forageStim = Math.min(1, Math.max(metalDeficit * 1.15, iceDeficit * 1.15, regDeficit * 0.9));
  if (needMetal <= inventory.metal && needIce <= inventory.ice && needRegolith <= inventory.regolith) {
    forageStim = 0; // All needed planetary resources are already stockpiled!
  }

  // Check if any surface veins remain for the needed resource
  const hasOre = sim.veinCharges.ore > 0;
  const hasIce = sim.veinCharges.ice > 0;
  if (!hasOre && !hasIce && regDeficit <= 0) forageStim = 0;

  const stimuli = {
    forage: forageStim,
    excavate: Math.min(1, queues.excavate.length / 18),
    sinter: Math.min(1, affSinter / 20),
    plumb: Math.min(1, affPlumb / 8),
    wire: Math.min(1, affWire / 12),
    outfit: Math.min(1, affOutfit / 6),
  };

  // Boost critical early ramp/airlock excavation and plumbing/wiring when unblocked
  if (queues.plumb.length > 0 && affPlumb > 0) stimuli.plumb = Math.max(stimuli.plumb, 0.55);
  if (queues.outfit.length > 0 && affOutfit > 0) stimuli.outfit = Math.max(stimuli.outfit, 0.65);

  return {
    queues,
    stimuli,
    unlocked,
    waveDone,
    waveTotal,
    totalDone,
    totalTargets: plan.targets.length,
    remainingNeed: { regolith: needRegolith, metal: needMetal, ice: needIce },
  };
}

// Response-threshold role selection: P_k = s_k^n / (s_k^n + theta_k^n)
function chooseRoleByThreshold(agent, stimuli, rng) {
  const n = 2.4;
  let totalW = 0;
  const weights = new Float64Array(ROLES.length);
  for (let i = 0; i < ROLES.length; i++) {
    const r = ROLES[i];
    const s = stimuli[r];
    if (s <= 0.001) continue;
    const th = agent.theta[r];
    const sn = Math.pow(s, n);
    const w = sn / (sn + Math.pow(th, n));
    weights[i] = w;
    totalW += w;
  }
  if (totalW <= 1e-6) return agent.role;
  let pick = rng() * totalW;
  for (let i = 0; i < ROLES.length; i++) {
    pick -= weights[i];
    if (pick <= 0) return ROLES[i];
  }
  return ROLES[ROLES.length - 1];
}

function reinforceThreshold(agent, activeRole) {
  for (const r of ROLES) {
    if (r === activeRole) {
      agent.theta[r] = Math.max(0.18, agent.theta[r] - 0.035);
    } else {
      // Gentle relaxation back toward baseline 0.52 so specialists can pivot when their phase ends
      agent.theta[r] += (0.52 - agent.theta[r]) * 0.03;
    }
  }
}

// Compute clean 3D waypoints so agents travel physically via the Entry Ramp & Lobby Doors
function buildWaypoints(from, to, surfaceY) {
  const pts = [];
  const fromSurface = from.y >= 8.5;
  const toSurface = to.y >= 8.5;

  if (fromSurface && toSurface) {
    pts.push({ x: to.x, y: surfaceY[Math.min(WORLD_D - 1, Math.max(0, to.z | 0)) * WORLD_W + Math.min(WORLD_W - 1, Math.max(0, to.x | 0))] + 1, z: to.z });
    return pts;
  }

  if (fromSurface && !toSurface) {
    pts.push(WAYPOINTS.RAMP_TOP, WAYPOINTS.RAMP_MID, WAYPOINTS.RAMP_BOT);
    if (to.z < 31) pts.push(WAYPOINTS.AIRLOCK);
    if (to.z < 29) pts.push(WAYPOINTS.LOBBY);
  } else if (!fromSurface && toSurface) {
    if (from.z < 29) pts.push(WAYPOINTS.LOBBY);
    if (from.z < 32) pts.push(WAYPOINTS.AIRLOCK);
    pts.push(WAYPOINTS.RAMP_BOT, WAYPOINTS.RAMP_MID, WAYPOINTS.RAMP_TOP);
  } else {
    // Both underground: if crossing between distinct rooms, pass through Lobby center
    const sameZone = Math.hypot(from.x - to.x, from.z - to.z) < 7;
    if (!sameZone) {
      // Route out of current wing door if far left/right/north
      if (from.x < 19 && from.z <= 23) pts.push(ROOM_DOORS[ROOM_ID.HABITAT]);
      else if (from.x < 19 && from.z >= 25) pts.push(ROOM_DOORS[ROOM_ID.KITCHEN]);
      else if (from.x > 29 && from.z <= 23) pts.push(ROOM_DOORS[ROOM_ID.MECHANICS]);
      else if (from.x > 29 && from.z >= 25) pts.push(ROOM_DOORS[ROOM_ID.STORAGE]);
      else if (from.z < 17) pts.push(ROOM_DOORS[ROOM_ID.SCIENCE_LAB]);

      pts.push(WAYPOINTS.LOBBY);

      if (to.x < 19 && to.z <= 23) pts.push(ROOM_DOORS[ROOM_ID.HABITAT]);
      else if (to.x < 19 && to.z >= 25) pts.push(ROOM_DOORS[ROOM_ID.KITCHEN]);
      else if (to.x > 29 && to.z <= 23) pts.push(ROOM_DOORS[ROOM_ID.MECHANICS]);
      else if (to.x > 29 && to.z >= 25) pts.push(ROOM_DOORS[ROOM_ID.STORAGE]);
      else if (to.z < 17) pts.push(ROOM_DOORS[ROOM_ID.SCIENCE_LAB]);
    }
  }

  // Clamp underground agent standing Y to walkable floor height (3..4) unless on ramp/surface
  let ty = to.y;
  if (!toSurface && to.z < 34) {
    ty = 3.0;
  } else if (to.z >= 34 && to.z <= 41 && to.x >= 22 && to.x <= 26) {
    ty = Math.min(PAD_SURFACE_Y + 1, 3 + (to.z - 34));
  } else if (toSurface) {
    const sx = Math.min(WORLD_W - 1, Math.max(0, to.x | 0));
    const sz = Math.min(WORLD_D - 1, Math.max(0, to.z | 0));
    ty = surfaceY[sz * WORLD_W + sx] + 1;
  }

  pts.push({ x: to.x + 0.5, y: ty, z: to.z + 0.5 });
  return pts;
}

function moveAlongWaypoints(agent, speed, surfaceY) {
  if (!agent.waypoints || agent.waypoints.length === 0) return true;
  const wp = agent.waypoints[0];
  const dx = wp.x - agent.x;
  const dy = wp.y - agent.y;
  const dz = wp.z - agent.z;
  const dist = Math.hypot(dx, dy, dz);
  if (dist <= speed) {
    agent.x = wp.x;
    agent.y = wp.y;
    agent.z = wp.z;
    agent.waypoints.shift();
    return agent.waypoints.length === 0;
  }
  const s = speed / dist;
  agent.x += dx * s;
  agent.y += dy * s;
  agent.z += dz * s;
  // Snap surface walking smoothly onto lunar terrain height only when cruising across the surface
  if (wp.y >= PAD_SURFACE_Y + 0.5 && agent.y >= PAD_SURFACE_Y && !(agent.z >= 33.5 && agent.z <= 42.0 && agent.x >= 21.0 && agent.x <= 27.5)) {
    const sx = Math.min(WORLD_W - 1, Math.max(0, agent.x | 0));
    const sz = Math.min(WORLD_D - 1, Math.max(0, agent.z | 0));
    agent.y = surfaceY[sz * WORLD_W + sx] + 1;
  }
  if (Math.hypot(dx, dz) > 0.01) {
    agent.yaw = Math.atan2(dx, dz);
  }
  return false;
}

// Find nearest harvestable surface vein within vision radius (or best known global scent if exploring)
function senseNearbyVein(sim, agent, wantType, radius) {
  const { voxels, surfaceY } = sim;
  const targetBlock =
    wantType === 'metal' ? BLOCK.ORE_VEIN :
    wantType === 'ice' ? BLOCK.ICE_VEIN :
    BLOCK.REGOLITH;

  const ax = agent.x | 0;
  const az = agent.z | 0;
  let best = null;
  let bestD = Infinity;

  const x0 = Math.max(2, ax - radius);
  const x1 = Math.min(WORLD_W - 3, ax + radius);
  const z0 = Math.max(2, az - radius);
  const z1 = Math.min(WORLD_D - 3, az + radius);

  for (let z = z0; z <= z1; z++) {
    for (let x = x0; x <= x1; x++) {
      // Never mine inside the base landing pad/ramp footprint
      if (x >= 16 && x <= 28 && z >= 34 && z <= 46) continue;
      const sy = surfaceY[z * WORLD_W + x];
      const b = voxels[idx3(x, sy, z)];
      if (b === targetBlock) {
        const d = Math.hypot(x + 0.5 - agent.x, z + 0.5 - agent.z);
        if (d < bestD) {
          bestD = d;
          best = { x, y: sy, z };
        }
      } else if (targetBlock !== BLOCK.REGOLITH && sy > 7 && voxels[idx3(x, sy - 1, z)] === targetBlock && voxels[idx3(x, sy, z)] === BLOCK.AIR) {
        const d = Math.hypot(x + 0.5 - agent.x, z + 0.5 - agent.z);
        if (d < bestD) {
          bestD = d;
          best = { x, y: sy - 1, z };
        }
      }
    }
  }
  return best;
}

export function stepSwarm(sim, frontier) {
  const { agents, voxels, surfaceY, pheromones, inventory, claimedTasks, rng, plan } = sim;
  const { queues, stimuli, remainingNeed } = frontier;
  const SPEED = 0.62;

  for (let i = 0; i < agents.length; i++) {
    const a = agents[i];

    // Deposit light traffic pheromone on surface
    if (a.y >= 8.5) {
      pheromones.deposit('traffic', a.x, a.z, 0.08);
    }

    // 1. IDLE -> choose role dynamically via Bonabeau response thresholds
    if (a.state === 'idle') {
      const nextRole = chooseRoleByThreshold(a, stimuli, rng);
      if (nextRole !== a.role) {
        a.role = nextRole;
        a.roleSwitches++;
      }

      if (a.role === 'forage') {
        // Decide which planetary resource is most urgently needed
        const needM = Math.max(0, remainingNeed.metal - inventory.metal);
        const needI = Math.max(0, remainingNeed.ice - inventory.ice);
        const needR = Math.max(0, remainingNeed.regolith - inventory.regolith);
        if (needI > 0 && sim.veinCharges.ice > 0 && (needI / 24 >= needM / 65 || needM <= 0)) {
          a.forageWant = 'ice';
        } else if (needM > 0 && sim.veinCharges.ore > 0) {
          a.forageWant = 'metal';
        } else if (needR > 0) {
          a.forageWant = 'regolith';
        } else {
          // Nothing left to forage — re-roll construction role immediately
          a.role = 'excavate';
          continue;
        }
        // If underground, route up to surface ramp top first!
        if (a.y < 8.5) {
          a.waypoints = buildWaypoints(a, { x: 24, y: PAD_SURFACE_Y + 1, z: 42 }, surfaceY);
        } else {
          a.waypoints = [];
        }
        a.state = 'forage_search';
        a.wanderAngle = rng() * Math.PI * 2;
        a.wanderTimer = 0;
        continue;
      }

      // Construction roles: pick closest affordable frontier task in agent's role queue
      let q = queues[a.role];
      let bestIdx = -1;
      let bestScore = Infinity;

      if (q && q.length > 0) {
        // Sample up to 36 candidates for fast O(1) local proximity selection
        const stride = Math.max(1, Math.floor(q.length / 36));
        for (let k = 0; k < q.length; k += stride) {
          const t = q[k];
          if (claimedTasks.has(t.idx)) continue;
          if (t.kind !== TASK_KIND.EXCAVATE && !canAfford(inventory, t.block)) continue;
          const d = Math.hypot(t.x - a.x, (t.y - a.y) * 1.5, t.z - a.z);
          // Slight wave & order preference keeps growth visually cohesive and prevents orphan delays
          const score = d + t.wave * 3.5 + t.order * 1.2;
          if (score < bestScore) {
            bestScore = score;
            bestIdx = k;
          }
        }
      }

      if (bestIdx !== -1) {
        const task = q[bestIdx];
        claimedTasks.add(task.idx);
        a.targetTask = task;
        a.waypoints = buildWaypoints(a, task, surfaceY);
        a.state = 'move_task';
      } else {
        // Fallback: if chosen role had no affordable task right now, try any other active construction role or forage
        let reassigned = false;
        for (const altRole of ROLES) {
          if (altRole === a.role || stimuli[altRole] <= 0.01) continue;
          if (altRole === 'forage') {
            a.role = 'forage';
            a.roleSwitches++;
            reassigned = true;
            break;
          }
          const aq = queues[altRole];
          if (aq && aq.length > 0) {
            const candidate = aq.find((t) => !claimedTasks.has(t.idx) && (t.kind === TASK_KIND.EXCAVATE || canAfford(inventory, t.block)));
            if (candidate) {
              a.role = altRole;
              a.roleSwitches++;
              claimedTasks.add(candidate.idx);
              a.targetTask = candidate;
              a.waypoints = buildWaypoints(a, candidate, surfaceY);
              a.state = 'move_task';
              reassigned = true;
              break;
            }
          }
        }
        if (!reassigned) {
          // Idle patrol in Lobby / near Lander once base is nearly done
          if (!a.waypoints || a.waypoints.length === 0) {
            const patrolTarget = frontier.totalDone === frontier.totalTargets
              ? { x: 21 + rng() * 6, y: 3, z: 19 + rng() * 8 }
              : { x: 22 + rng() * 4, y: PAD_SURFACE_Y + 1, z: 40 + rng() * 3 };
            a.waypoints = buildWaypoints(a, patrolTarget, surfaceY);
          }
          moveAlongWaypoints(a, SPEED * 0.45, surfaceY);
        }
      }
      continue;
    }

    // 2. FORAGING LOOP (Stigmergic Pheromone Trails + Local Sensing + Vein Mining)
    if (a.state === 'forage_search') {
      // First exit underground if still on ramp
      if (a.waypoints.length > 0) {
        moveAlongWaypoints(a, SPEED, surfaceY);
        continue;
      }

      // Sense nearby exposed vein within local scanner range (radius 9)
      const seen = senseNearbyVein(sim, a, a.forageWant, 9);
      if (seen) {
        a.targetPos = seen;
        a.memoryNode = { ...seen, type: a.forageWant };
        a.waypoints = [{ x: seen.x + 0.5, y: seen.y + 1, z: seen.z + 0.5 }];
        a.state = 'forage_mine';
        a.workTimer = 4;
        continue;
      }

      // Check remembered vein patch (like swarm_intelligence forage.js!)
      if (a.memoryNode && a.memoryNode.type === a.forageWant) {
        const dm = Math.hypot(a.memoryNode.x - a.x, a.memoryNode.z - a.z);
        if (dm < 3.0) {
          a.memoryNode = null; // Patch depleted
        } else {
          const dx = a.memoryNode.x + 0.5 - a.x;
          const dz = a.memoryNode.z + 0.5 - a.z;
          const m = Math.hypot(dx, dz) || 1;
          a.x = Math.max(2, Math.min(WORLD_W - 3, a.x + (dx / m) * SPEED));
          a.z = Math.max(2, Math.min(WORLD_D - 3, a.z + (dz / m) * SPEED));
          a.y = surfaceY[(a.z | 0) * WORLD_W + (a.x | 0)] + 1;
          a.yaw = Math.atan2(dx, dz);
          continue;
        }
      }

      // Follow evaporating pheromone trail gradient if present, else correlated exploration walk
      const chan = a.forageWant === 'ice' ? 'ice' : 'ore';
      const [gx, gz] = pheromones.grad(chan, a.x, a.z, 3.0);
      let vx, vz;
      if (gx !== 0 || gz !== 0) {
        vx = gx + (rng() - 0.5) * 0.25;
        vz = gz + (rng() - 0.5) * 0.25;
      } else {
        a.wanderTimer--;
        if (a.wanderTimer <= 0) {
          a.wanderAngle += (rng() - 0.5) * 1.4;
          a.wanderTimer = 8 + Math.floor(rng() * 10);
        }
        vx = Math.cos(a.wanderAngle);
        vz = Math.sin(a.wanderAngle);
      }
      const vm = Math.hypot(vx, vz) || 1;
      let nx = a.x + (vx / vm) * SPEED;
      let nz = a.z + (vz / vm) * SPEED;
      if (nx < 2.5 || nx > WORLD_W - 3.5) { a.wanderAngle = Math.PI - a.wanderAngle; nx = Math.max(2.5, Math.min(WORLD_W - 3.5, nx)); }
      if (nz < 2.5 || nz > WORLD_D - 3.5) { a.wanderAngle = -a.wanderAngle; nz = Math.max(2.5, Math.min(WORLD_D - 3.5, nz)); }
      a.x = nx;
      a.z = nz;
      a.y = surfaceY[(a.z | 0) * WORLD_W + (a.x | 0)] + 1;
      a.yaw = Math.atan2(vx, vz);

      // Occasionally broaden scan if wandered long without finding sparse ice/ore
      if (rng() < 0.04) {
        const wider = senseNearbyVein(sim, a, a.forageWant, 22);
        if (wider) {
          a.memoryNode = { ...wider, type: a.forageWant };
        }
      }
      continue;
    }

    if (a.state === 'forage_mine') {
      const arrived = moveAlongWaypoints(a, SPEED, surfaceY);
      if (!arrived) continue;
      a.workTimer--;
      if (a.workTimer > 0) continue;

      const tp = a.targetPos;
      const vi = idx3(tp.x, tp.y, tp.z);
      const b = voxels[vi];
      let harvested = false;
      if (a.forageWant === 'metal' && b === BLOCK.ORE_VEIN) {
        a.carryType = 'metal';
        a.carryAmt = 8;
        sim.depleteVein(vi, 'ore');
        harvested = true;
      } else if (a.forageWant === 'ice' && b === BLOCK.ICE_VEIN) {
        a.carryType = 'ice';
        a.carryAmt = 5;
        sim.depleteVein(vi, 'ice');
        harvested = true;
      } else if (a.forageWant === 'regolith' && b === BLOCK.REGOLITH) {
        a.carryType = 'regolith';
        a.carryAmt = 8;
        harvested = true;
      }

      if (harvested) {
        // Route home to Lander dropoff (or underground Storage Depot once Storage is built!)
        const drop = sim.storageOnline ? plan.storageDepot : sim.terrain.landerDropoff;
        a.waypoints = buildWaypoints(a, drop, surfaceY);
        a.state = 'forage_return';
        reinforceThreshold(a, 'forage');
      } else {
        a.state = 'forage_search';
        a.memoryNode = null;
      }
      continue;
    }

    if (a.state === 'forage_return') {
      // Lay rich evaporating pheromone trail back home so teammates find the vein!
      if (a.y >= 8.5 && (a.carryType === 'metal' || a.carryType === 'ice')) {
        const chan = a.carryType === 'ice' ? 'ice' : 'ore';
        pheromones.deposit(chan, a.x, a.z, 1.4);
      }
      const arrived = moveAlongWaypoints(a, SPEED, surfaceY);
      if (!arrived) continue;

      // Deliver foraged material into colony ISRU stock
      if (a.carryType && a.carryAmt > 0) {
        inventory[a.carryType] += a.carryAmt;
        sim.stats.foraged[a.carryType] += a.carryAmt;
        a.tasksDone++;
      }
      a.carryType = null;
      a.carryAmt = 0;
      a.state = 'idle';
      continue;
    }

    // 3. CONSTRUCTION MOVE & WORK
    if (a.state === 'move_task') {
      const t = a.targetTask;
      if (!t || voxels[t.idx] === t.block) {
        if (t) claimedTasks.delete(t.idx);
        a.targetTask = null;
        a.state = 'idle';
        continue;
      }
      const arrived = moveAlongWaypoints(a, SPEED, surfaceY);
      if (arrived) {
        a.state = 'work';
        a.workTimer = t.kind === TASK_KIND.EXCAVATE ? 2 : 3;
      }
      continue;
    }

    if (a.state === 'work') {
      const t = a.targetTask;
      if (!t || voxels[t.idx] === t.block) {
        if (t) claimedTasks.delete(t.idx);
        a.targetTask = null;
        a.state = 'idle';
        continue;
      }
      a.workTimer--;
      if (a.workTimer > 0) continue;

      // Execute voxel edit!
      if (t.kind === TASK_KIND.EXCAVATE) {
        const old = voxels[t.idx];
        voxels[t.idx] = BLOCK.AIR;
        sim.voxelsDirty = true;
        // ISRU Excavation Spoil Recycling: dug regolith feeds sintered brick stockpile!
        if (old === BLOCK.REGOLITH) {
          inventory.regolith += 1.65;
          sim.stats.excavatedRegolith += 1;
        } else if (old === BLOCK.ORE_VEIN) {
          inventory.metal += 6;
          sim.stats.foraged.metal += 6;
        } else if (old === BLOCK.ICE_VEIN) {
          inventory.ice += 4;
          sim.stats.foraged.ice += 4;
        }
        sim.stats.blocksExcavated++;
        a.tasksDone++;
        reinforceThreshold(a, a.role);
      } else {
        if (canAfford(inventory, t.block)) {
          spendCost(inventory, t.block);
          voxels[t.idx] = t.block;
          sim.voxelsDirty = true;
          sim.stats.blocksBuilt++;
          a.tasksDone++;
          reinforceThreshold(a, a.role);
        }
      }
      claimedTasks.delete(t.idx);
      a.targetTask = null;
      a.state = 'idle';
    }
  }
}
