// Real 3D physical verification & simulation solvers:
//   1. Airtightness, pressurization & bulkhead room-isolation flood-fill
//   2. 6-connected 3D Electrical Grid & kW power budget solver
//   3. 6-connected 3D Sub-floor Plumbing & Waste Disposal solver
//   4. 3D Voxel Light Propagation solver (skylight + powered ceiling lamps)

import {
  WORLD_W,
  WORLD_H,
  WORLD_D,
  BLOCK,
  BLOCK_META,
  ROOM_ID,
  POWER_RATING_KW,
  DIRS6,
  idx3,
} from './constants.js';

const N_VOX = WORLD_W * WORLD_H * WORLD_D;

const CONDUCTIVE = new Uint8Array(64);
[
  BLOCK.GENERATOR,
  BLOCK.SOLAR,
  BLOCK.CONDUIT,
  BLOCK.LIGHT,
  BLOCK.SCRUBBER,
  BLOCK.WASTE_UNIT,
  BLOCK.AIRLOCK_DOOR,
  BLOCK.KITCHEN_UNIT,
  BLOCK.LAB_BENCH,
  BLOCK.WORKBENCH,
].forEach((b) => { CONDUCTIVE[b] = 1; });

const POWER_CONSUMERS = new Uint8Array(64);
[
  BLOCK.LIGHT,
  BLOCK.SCRUBBER,
  BLOCK.WASTE_UNIT,
  BLOCK.AIRLOCK_DOOR,
  BLOCK.KITCHEN_UNIT,
  BLOCK.LAB_BENCH,
  BLOCK.WORKBENCH,
].forEach((b) => { POWER_CONSUMERS[b] = 1; });

const PLUMB_NODES = new Uint8Array(64);
[
  BLOCK.WASTE_UNIT,
  BLOCK.PIPE,
  BLOCK.BATH_FIXTURE,
  BLOCK.KITCHEN_UNIT,
  BLOCK.LAB_BENCH,
].forEach((b) => { PLUMB_NODES[b] = 1; });

export class BaseSystemsState {
  constructor() {
    this.vacuumMask = new Uint8Array(N_VOX);
    this.poweredMask = new Uint8Array(N_VOX);
    this.plumbedMask = new Uint8Array(N_VOX);
    this.lightMap = new Uint8Array(N_VOX);
    this.queue = new Int32Array(N_VOX);

    // Per-room oxygen/pressurization state (0..1)
    this.roomO2 = new Float32Array(10);
    this.summary = null;
  }

  solve(voxels, plan, dtScale = 1) {
    const elec = this._solveElectrical(voxels);
    const air = this._solveAirtightness(voxels, plan, elec, dtScale);
    const plumb = this._solvePlumbing(voxels, plan, elec);
    const light = this._solveLighting(voxels, plan, elec);

    const allRoomsSealed = air.sealedRooms === air.totalRooms;
    const allRoomsBreathable = air.breathableRooms === air.totalRooms;
    const allIsolated = air.isolationPassed;
    const powerReady = elec.generatorsOnline >= 2 && elec.poweredDevices >= elec.expectedMinDevices && elec.unpoweredDevices === 0 && elec.netKW > 0;
    const plumbingReady = plumb.wasteUnitOnline && plumb.connectedFixtures === plumb.totalFixtures;
    const lightingReady = light.litRooms === light.totalRooms;

    this.summary = {
      electrical: elec,
      air,
      plumbing: plumb,
      lighting: light,
      ready: {
        airtight: allRoomsSealed,
        isolated: allIsolated,
        breathable: allRoomsBreathable,
        electrical: powerReady,
        plumbing: plumbingReady,
        lighting: lightingReady,
        allPassed:
          allRoomsSealed &&
          allIsolated &&
          allRoomsBreathable &&
          powerReady &&
          plumbingReady &&
          lightingReady,
      },
    };
    return this.summary;
  }

  _solveElectrical(voxels) {
    const { poweredMask, queue } = this;
    poweredMask.fill(0);
    let head = 0;
    let tail = 0;

    let generatorsOnline = 0;
    let solarOnline = 0;
    let totalConduits = 0;
    let poweredConduits = 0;
    let totalDevices = 0;
    let poweredDevices = 0;
    let generationKW = 0;
    let demandKW = 0;

    // Seed BFS from all placed generators & solar panels
    for (let i = 0; i < N_VOX; i++) {
      const b = voxels[i];
      if (b === BLOCK.GENERATOR) {
        generatorsOnline++;
        generationKW += POWER_RATING_KW[BLOCK.GENERATOR];
        poweredMask[i] = 1;
        queue[tail++] = i;
      } else if (b === BLOCK.SOLAR) {
        solarOnline++;
        generationKW += POWER_RATING_KW[BLOCK.SOLAR];
        poweredMask[i] = 1;
        queue[tail++] = i;
      }
    }

    // 6-neighbor BFS through conductive blocks
    while (head < tail) {
      const cur = queue[head++];
      const x = cur % WORLD_W;
      const rem = (cur - x) / WORLD_W;
      const z = rem % WORLD_D;
      const y = (rem - z) / WORLD_D;

      for (let d = 0; d < 6; d++) {
        const nx = x + DIRS6[d][0];
        const ny = y + DIRS6[d][1];
        const nz = z + DIRS6[d][2];
        if (nx < 0 || nx >= WORLD_W || ny < 0 || ny >= WORLD_H || nz < 0 || nz >= WORLD_D) continue;
        const ni = idx3(nx, ny, nz);
        if (poweredMask[ni]) continue;
        if (CONDUCTIVE[voxels[ni]]) {
          poweredMask[ni] = 1;
          queue[tail++] = ni;
        }
      }
    }

    // Tally placed devices & conduits (note: 2-voxel airlock door counts as 1 logical unit)
    for (let i = 0; i < N_VOX; i++) {
      const b = voxels[i];
      if (b === BLOCK.CONDUIT) {
        totalConduits++;
        if (poweredMask[i]) poweredConduits++;
      } else if (POWER_CONSUMERS[b]) {
        // Count airlock door only at y=3 to avoid double-counting its 2-block height
        if (b === BLOCK.AIRLOCK_DOOR) {
          const y = Math.floor(i / (WORLD_W * WORLD_D));
          if (y !== 3) continue;
        }
        totalDevices++;
        if (poweredMask[i]) {
          poweredDevices++;
          demandKW += Math.abs(POWER_RATING_KW[b] || 0);
        }
      }
    }

    return {
      generatorsOnline,
      solarOnline,
      totalConduits,
      poweredConduits,
      totalDevices,
      poweredDevices,
      unpoweredDevices: totalDevices - poweredDevices,
      expectedMinDevices: 26, // 17 lights + 7 scrubbers + 1 waste unit + 1 airlock + powered benches/galley
      generationKW: Number(generationKW.toFixed(1)),
      demandKW: Number(demandKW.toFixed(1)),
      netKW: Number((generationKW - demandKW).toFixed(1)),
    };
  }

  _solveAirtightness(voxels, plan, elec, dtScale) {
    const { vacuumMask, poweredMask, queue, roomO2 } = this;
    vacuumMask.fill(0);
    let head = 0;
    let tail = 0;

    // Seed exterior vacuum across the top sky layer (Y = WORLD_H - 1)
    const topY = WORLD_H - 1;
    for (let z = 0; z < WORLD_D; z++) {
      for (let x = 0; x < WORLD_W; x++) {
        const i = idx3(x, topY, z);
        if (!BLOCK_META[voxels[i]].airtight) {
          vacuumMask[i] = 1;
          queue[tail++] = i;
        }
      }
    }

    // Flood-fill vacuum through any non-airtight voxel (air, unsealed gaps, non-airtight fixtures)
    while (head < tail) {
      const cur = queue[head++];
      const x = cur % WORLD_W;
      const rem = (cur - x) / WORLD_W;
      const z = rem % WORLD_D;
      const y = (rem - z) / WORLD_D;

      for (let d = 0; d < 6; d++) {
        const nx = x + DIRS6[d][0];
        const ny = y + DIRS6[d][1];
        const nz = z + DIRS6[d][2];
        if (nx < 0 || nx >= WORLD_W || ny < 0 || ny >= WORLD_H || nz < 0 || nz >= WORLD_D) continue;
        const ni = idx3(nx, ny, nz);
        if (vacuumMask[ni]) continue;
        if (!BLOCK_META[voxels[ni]].airtight) {
          vacuumMask[ni] = 1;
          queue[tail++] = ni;
        }
      }
    }

    // Evaluate each of the 7 pressurized rooms
    const roomReports = [];
    let sealedRooms = 0;
    let breathableRooms = 0;

    for (const room of plan.rooms) {
      let interiorTotal = 0;
      let interiorExcavated = 0;
      let vacuumLeaks = 0;
      let hullTotal = 0;
      let hullSintered = 0;
      let scrubberInstalled = false;
      let scrubberPowered = false;

      for (let z = room.z0; z <= room.z1; z++) {
        for (let x = room.x0; x <= room.x1; x++) {
          const isBorder = x === room.x0 || x === room.x1 || z === room.z0 || z === room.z1;
          // Check floor (Y=2) and ceiling (Y=5)
          for (const yShell of [2, 5]) {
            hullTotal++;
            const b = voxels[idx3(x, yShell, z)];
            if (
              b === BLOCK.FLOOR ||
              b === BLOCK.WALL ||
              b === BLOCK.PIPE ||
              b === BLOCK.CONDUIT ||
              b === BLOCK.LIGHT
            ) {
              hullSintered++;
            }
          }

          if (isBorder) {
            for (const yWall of [3, 4]) {
              hullTotal++;
              const b = voxels[idx3(x, yWall, z)];
              if (
                b === BLOCK.WALL ||
                b === BLOCK.AIRLOCK_DOOR ||
                b === BLOCK.BULKHEAD_DOOR
              ) {
                hullSintered++;
              }
            }
          } else {
            for (const yInt of [3, 4]) {
              const i = idx3(x, yInt, z);
              const b = voxels[i];
              interiorTotal++;
              if (b !== BLOCK.REGOLITH && b !== BLOCK.BEDROCK && b !== BLOCK.ORE_VEIN && b !== BLOCK.ICE_VEIN) {
                interiorExcavated++;
              }
              if (vacuumMask[i]) vacuumLeaks++;
              if (b === BLOCK.SCRUBBER) {
                scrubberInstalled = true;
                if (poweredMask[i]) scrubberPowered = true;
              }
            }
          }
        }
      }

      const sealed = interiorExcavated === interiorTotal && hullSintered === hullTotal && vacuumLeaks === 0;
      if (sealed) sealedRooms++;

      // Pressurization / O2 ramp: rises when sealed + powered scrubber, drops immediately on vacuum leak!
      if (sealed && scrubberPowered) {
        roomO2[room.id] = Math.min(1, roomO2[room.id] + 0.08 * dtScale);
      } else if (!sealed) {
        roomO2[room.id] = Math.max(0, roomO2[room.id] - 0.15 * dtScale);
      } else {
        roomO2[room.id] = Math.max(0, roomO2[room.id] - 0.01 * dtScale);
      }

      const breathable = sealed && scrubberPowered && roomO2[room.id] >= 0.95;
      if (breathable) breathableRooms++;

      roomReports.push({
        id: room.id,
        key: room.key,
        name: room.name,
        excavatedPct: Math.round((interiorExcavated / Math.max(1, interiorTotal)) * 100),
        hullPct: Math.round((hullSintered / Math.max(1, hullTotal)) * 100),
        vacuumLeaks,
        sealed,
        scrubberInstalled,
        scrubberPowered,
        o2Pct: Math.round(roomO2[room.id] * 100),
        co2Ppm: sealed && scrubberPowered ? Math.round(410 + (1 - roomO2[room.id]) * 1800) : 0,
        breathable,
      });
    }

    // Isolation check: verify each of the 5 units has a placed BULKHEAD_DOOR to Lobby
    // and ZERO direct air adjacency to any other non-Lobby room!
    let isolationPassed = sealedRooms === plan.rooms.length;
    if (isolationPassed) {
      const compId = new Int16Array(N_VOX).fill(-1);
      let nextComp = 0;
      const roomComp = new Map();

      for (const room of plan.rooms) {
        const cx = Math.floor((room.x0 + room.x1) / 2);
        const cz = Math.floor((room.z0 + room.z1) / 2);
        // Find an interior air voxel inside this room at y=4 (clear of floor fixtures)
        let seedIdx = -1;
        for (let z = room.z0 + 1; z < room.z1 && seedIdx === -1; z++) {
          for (let x = room.x0 + 1; x < room.x1; x++) {
            const i = idx3(x, 4, z);
            if (!BLOCK_META[voxels[i]].airtight) {
              seedIdx = i;
              break;
            }
          }
        }
        if (seedIdx === -1) {
          isolationPassed = false;
          break;
        }
        if (compId[seedIdx] !== -1) {
          // Two different rooms share an unsealed air compartment!
          isolationPassed = false;
          break;
        }
        const cid = nextComp++;
        roomComp.set(room.id, cid);
        let qh = 0;
        let qt = 0;
        compId[seedIdx] = cid;
        queue[qt++] = seedIdx;
        while (qh < qt) {
          const cur = queue[qh++];
          const x = cur % WORLD_W;
          const rem = (cur - x) / WORLD_W;
          const z = rem % WORLD_D;
          const y = (rem - z) / WORLD_D;
          for (let d = 0; d < 6; d++) {
            const nx = x + DIRS6[d][0];
            const ny = y + DIRS6[d][1];
            const nz = z + DIRS6[d][2];
            if (nx < 0 || nx >= WORLD_W || ny < 0 || ny >= WORLD_H || nz < 0 || nz >= WORLD_D) continue;
            const ni = idx3(nx, ny, nz);
            if (compId[ni] !== -1) continue;
            if (!BLOCK_META[voxels[ni]].airtight) {
              compId[ni] = cid;
              queue[qt++] = ni;
            }
          }
        }
      }

      // Also verify every module door is actually BULKHEAD_DOOR (and outer is AIRLOCK_DOOR)
      if (isolationPassed) {
        for (const room of plan.rooms) {
          if (room.doorToLobby) {
            const d3 = voxels[idx3(room.doorToLobby.x, 3, room.doorToLobby.z)];
            const d4 = voxels[idx3(room.doorToLobby.x, 4, room.doorToLobby.z)];
            if (d3 !== BLOCK.BULKHEAD_DOOR || d4 !== BLOCK.BULKHEAD_DOOR) isolationPassed = false;
          }
          if (room.outerDoor) {
            const o3 = voxels[idx3(room.outerDoor.x, 3, room.outerDoor.z)];
            const o4 = voxels[idx3(room.outerDoor.x, 4, room.outerDoor.z)];
            if (o3 !== BLOCK.AIRLOCK_DOOR || o4 !== BLOCK.AIRLOCK_DOOR) isolationPassed = false;
          }
        }
      }
    }

    return {
      totalRooms: plan.rooms.length,
      sealedRooms,
      breathableRooms,
      isolationPassed,
      rooms: roomReports,
    };
  }

  _solvePlumbing(voxels, plan, elec) {
    const { plumbedMask, poweredMask, queue } = this;
    plumbedMask.fill(0);
    let head = 0;
    let tail = 0;

    const wt = plan.wasteTerminus;
    const wtIdx = idx3(wt.x, wt.y, wt.z);
    const wasteUnitPlaced = voxels[wtIdx] === BLOCK.WASTE_UNIT;
    const wasteUnitOnline = wasteUnitPlaced && poweredMask[wtIdx] === 1;

    if (wasteUnitPlaced) {
      plumbedMask[wtIdx] = 1;
      queue[tail++] = wtIdx;
    }

    while (head < tail) {
      const cur = queue[head++];
      const x = cur % WORLD_W;
      const rem = (cur - x) / WORLD_W;
      const z = rem % WORLD_D;
      const y = (rem - z) / WORLD_D;

      for (let d = 0; d < 6; d++) {
        const nx = x + DIRS6[d][0];
        const ny = y + DIRS6[d][1];
        const nz = z + DIRS6[d][2];
        if (nx < 0 || nx >= WORLD_W || ny < 0 || ny >= WORLD_H || nz < 0 || nz >= WORLD_D) continue;
        const ni = idx3(nx, ny, nz);
        if (plumbedMask[ni]) continue;
        if (PLUMB_NODES[voxels[ni]]) {
          plumbedMask[ni] = 1;
          queue[tail++] = ni;
        }
      }
    }

    let totalPipes = 0;
    let connectedPipes = 0;
    for (let i = 0; i < N_VOX; i++) {
      if (voxels[i] === BLOCK.PIPE) {
        totalPipes++;
        if (plumbedMask[i]) connectedPipes++;
      }
    }

    const fixtureStatus = plan.wetFixtures.map((f) => {
      const fi = idx3(f.x, f.y, f.z);
      const installed =
        voxels[fi] === BLOCK.BATH_FIXTURE ||
        voxels[fi] === BLOCK.KITCHEN_UNIT ||
        voxels[fi] === BLOCK.LAB_BENCH;
      const connected = installed && plumbedMask[fi] === 1;
      return { ...f, installed, connected };
    });

    const connectedFixtures = fixtureStatus.filter((f) => f.connected).length;

    return {
      wasteUnitPlaced,
      wasteUnitOnline,
      totalPipes,
      connectedPipes,
      totalFixtures: fixtureStatus.length,
      connectedFixtures,
      fixtures: fixtureStatus,
    };
  }

  _solveLighting(voxels, plan) {
    const { lightMap, poweredMask, queue } = this;
    lightMap.fill(0);
    let head = 0;
    let tail = 0;

    // 1. Direct lunar skylight down open sky columns
    for (let z = 0; z < WORLD_D; z++) {
      for (let x = 0; x < WORLD_W; x++) {
        for (let y = WORLD_H - 1; y >= 0; y--) {
          const i = idx3(x, y, z);
          if (BLOCK_META[voxels[i]].opaque) break;
          lightMap[i] = 15;
          queue[tail++] = i;
        }
      }
    }

    // 2. Powered ceiling LIGHT blocks emit level 14 directly downward into Y=4 interior
    let totalLights = 0;
    let poweredLights = 0;
    for (let y = 1; y < WORLD_H; y++) {
      for (let z = 0; z < WORLD_D; z++) {
        for (let x = 0; x < WORLD_W; x++) {
          const i = idx3(x, y, z);
          if (voxels[i] === BLOCK.LIGHT) {
            totalLights++;
            if (poweredMask[i]) {
              poweredLights++;
              lightMap[i] = 15;
              const below = idx3(x, y - 1, z);
              if (!BLOCK_META[voxels[below]].opaque && lightMap[below] < 14) {
                lightMap[below] = 14;
                queue[tail++] = below;
              }
            }
          }
        }
      }
    }

    // 3. 3D BFS light propagation
    while (head < tail) {
      const cur = queue[head++];
      const lv = lightMap[cur];
      if (lv <= 1) continue;
      const x = cur % WORLD_W;
      const rem = (cur - x) / WORLD_W;
      const z = rem % WORLD_D;
      const y = (rem - z) / WORLD_D;

      for (let d = 0; d < 6; d++) {
        const nx = x + DIRS6[d][0];
        const ny = y + DIRS6[d][1];
        const nz = z + DIRS6[d][2];
        if (nx < 0 || nx >= WORLD_W || ny < 0 || ny >= WORLD_H || nz < 0 || nz >= WORLD_D) continue;
        const ni = idx3(nx, ny, nz);
        if (BLOCK_META[voxels[ni]].opaque) continue;
        const nextLv = lv - 1;
        if (nextLv > lightMap[ni]) {
          lightMap[ni] = nextLv;
          queue[tail++] = ni;
        }
      }
    }

    // Evaluate per-room interior light coverage at Y=3..4
    let litRooms = 0;
    const roomLight = [];
    for (const room of plan.rooms) {
      let cells = 0;
      let lit = 0;
      let avg = 0;
      for (let z = room.z0 + 1; z < room.z1; z++) {
        for (let x = room.x0 + 1; x < room.x1; x++) {
          const i = idx3(x, 4, z);
          if (voxels[i] === BLOCK.AIR) {
            cells++;
            avg += lightMap[i];
            if (lightMap[i] >= 5) lit++;
          }
        }
      }
      const pct = cells > 0 ? Math.round((lit / cells) * 100) : 0;
      const ok = cells > 0 && pct >= 95;
      if (ok) litRooms++;
      roomLight.push({
        id: room.id,
        name: room.name,
        litPct: pct,
        avgLux: cells > 0 ? Number((avg / cells).toFixed(1)) : 0,
        ok,
      });
    }

    return {
      totalLights,
      poweredLights,
      totalRooms: plan.rooms.length,
      litRooms,
      rooms: roomLight,
    };
  }
}
