// Hybrid Stigmergy Morphogen Grammar:
// Organizes the underground base into developmentally staged seeds ("waves"):
//   Wave 0: Entry Ramp (Surface -> Y=3) + Surface Solar Array
//   Wave 1: Main Airlock -> Central Lobby (activated once ramp reaches airlock threshold)
//   Wave 2: 5 Isolated Units off Lobby via lateral-inhibition bulkhead portals:
//           Mechanics (Generators + Waste Recycler), Storage (ISRU Depot),
//           Habitat + Bathrooms, Kitchen, Science Lab
//
// Crucially, agents do NOT execute a global build list in fixed order:
// Instead, each active morphogen seed marks local target voxel states, and ONLY voxels
// that satisfy local physical prerequisites (dig frontier exposed to air, walls adjacent
// to excavated cavities, pipes/conduits extending from active junctions, fixtures inside
// sealed/floored rooms) emit local work cues for autonomous threshold-switching agents.

import { WORLD_W, WORLD_H, WORLD_D, BLOCK, ROOM_ID, idx3 } from './constants.js';
import { PAD_SURFACE_Y } from './terrain.js';

export const ROOM_SPECS = Object.freeze([
  {
    id: ROOM_ID.AIRLOCK,
    key: 'airlock',
    name: 'Main Airlock',
    wave: 1,
    x0: 22, x1: 26, z0: 29, z1: 33, // interior x:23..25, z:30..32
    doorToLobby: { x: 24, z: 29 },
    outerDoor: { x: 24, z: 33 },
    needsPlumbing: false,
  },
  {
    id: ROOM_ID.LOBBY,
    key: 'lobby',
    name: 'Central Lobby',
    wave: 2,
    x0: 19, x1: 29, z0: 17, z1: 29, // interior x:20..28, z:18..28
    needsPlumbing: false,
  },
  {
    id: ROOM_ID.MECHANICS,
    key: 'mechanics',
    name: 'Mechanics',
    wave: 3,
    x0: 29, x1: 41, z0: 17, z1: 23, // interior x:30..40, z:18..22
    doorToLobby: { x: 29, z: 20 },
    needsPlumbing: true, // Houses the Waste Disposal / Recycler terminus
  },
  {
    id: ROOM_ID.STORAGE,
    key: 'storage',
    name: 'Storage',
    wave: 3,
    x0: 29, x1: 39, z0: 25, z1: 31, // interior x:30..38, z:26..30
    doorToLobby: { x: 29, z: 27 },
    needsPlumbing: false,
  },
  {
    id: ROOM_ID.HABITAT,
    key: 'habitat',
    name: 'Habitat + Bathrooms',
    wave: 3,
    x0: 5, x1: 19, z0: 17, z1: 23, // interior x:6..18, z:18..22 (bathroom x:6..9, partition x:10, living x:11..18)
    doorToLobby: { x: 19, z: 20 },
    bathroomX1: 9,
    partitionX: 10,
    needsPlumbing: true,
  },
  {
    id: ROOM_ID.KITCHEN,
    key: 'kitchen',
    name: 'Kitchen',
    wave: 3,
    x0: 9, x1: 19, z0: 25, z1: 31, // interior x:10..18, z:26..30
    doorToLobby: { x: 19, z: 27 },
    needsPlumbing: true,
  },
  {
    id: ROOM_ID.SCIENCE_LAB,
    key: 'science_lab',
    name: 'Science Lab',
    wave: 3,
    x0: 20, x1: 28, z0: 8, z1: 17, // interior x:21..27, z:9..16
    doorToLobby: { x: 24, z: 17 },
    needsPlumbing: true,
  },
]);

// Task category enum stored per morphogen target voxel
export const TASK_KIND = Object.freeze({
  NONE: 0,
  EXCAVATE: 1, // Must become AIR
  SINTER: 2,   // FLOOR, WALL, RAMP, PARTITION, AIRLOCK_DOOR, BULKHEAD_DOOR
  PLUMB: 3,    // Sub-floor PIPE (Y=2)
  WIRE: 4,     // GENERATOR, SOLAR, CONDUIT, LIGHT
  OUTFIT: 5,   // SCRUBBER, WASTE_UNIT, BUNK, BATH_FIXTURE, KITCHEN_UNIT, STORAGE_RACK, WORKBENCH, LAB_BENCH
});

export function taskKindForBlock(blockId) {
  if (blockId === BLOCK.AIR) return TASK_KIND.EXCAVATE;
  if (
    blockId === BLOCK.FLOOR ||
    blockId === BLOCK.WALL ||
    blockId === BLOCK.RAMP ||
    blockId === BLOCK.PARTITION ||
    blockId === BLOCK.AIRLOCK_DOOR ||
    blockId === BLOCK.BULKHEAD_DOOR
  ) {
    return TASK_KIND.SINTER;
  }
  if (blockId === BLOCK.PIPE) return TASK_KIND.PLUMB;
  if (
    blockId === BLOCK.CONDUIT ||
    blockId === BLOCK.GENERATOR ||
    blockId === BLOCK.SOLAR ||
    blockId === BLOCK.LIGHT
  ) {
    return TASK_KIND.WIRE;
  }
  return TASK_KIND.OUTFIT;
}

export function buildMorphogenPlan() {
  const N = WORLD_W * WORLD_H * WORLD_D;
  // targetBlock: 255 = untouched terrain; otherwise desired BLOCK id
  const targetBlock = new Uint8Array(N).fill(255);
  // roomMap: ROOM_ID for interior walkable voxels (Y=3..4) and walls
  const roomMap = new Uint8Array(N).fill(ROOM_ID.NONE);
  // waveMap: developmental seed ID (0=ramp/solar, 1=airlock, 2=lobby, 3..7=5 isolated rooms)
  const waveMap = new Uint8Array(N).fill(255);
  // priority: helps break local ties within the same voxel layer (dig -> floor/pipe -> wall/door -> ceiling/conduit -> fixtures)
  const phaseOrder = new Uint8Array(N).fill(0);

  const setTarget = (x, y, z, block, wave, order, room = ROOM_ID.NONE) => {
    const i = idx3(x, y, z);
    targetBlock[i] = block;
    waveMap[i] = Math.min(waveMap[i], wave);
    phaseOrder[i] = order;
    if (room !== ROOM_ID.NONE) roomMap[i] = room;
  };

  // --- WAVE 0: Stepped Entry Ramp (z=41 down to z=34) & Surface Solar Array ---
  // Ramp descends smoothly 1 voxel per Z from y=9 (at z=41) to y=2 (at z=34), 3 voxels wide interior (x=23..25)
  for (let z = 34; z <= 41; z++) {
    const floorY = 2 + (z - 34); // z=34 -> 2, z=41 -> 9
    for (let x = 22; x <= 26; x++) {
      const isSideWall = x === 22 || x === 26;
      if (isSideWall) {
        // Side retaining walls along the ramp
        for (let y = floorY; y <= Math.min(PAD_SURFACE_Y, floorY + 2); y++) {
          setTarget(x, y, z, BLOCK.WALL, 0, 2);
        }
      } else {
        // Stepped ramp floor
        setTarget(x, floorY, z, BLOCK.RAMP, 0, 2);
        // Clear 3 voxels of headroom above the ramp step so agents walk down smoothly
        for (let y = floorY + 1; y <= Math.min(PAD_SURFACE_Y + 1, floorY + 3); y++) {
          setTarget(x, y, z, BLOCK.AIR, 0, 1);
        }
      }
    }
  }

  // Surface Solar Array beside lander pad (x=18..20, z=40..41, y=11) + conduit link into ramp wall
  for (let z = 40; z <= 41; z++) {
    for (let x = 18; x <= 20; x++) {
      setTarget(x, PAD_SURFACE_Y, z, BLOCK.FLOOR, 0, 2);
      setTarget(x, PAD_SURFACE_Y + 1, z, BLOCK.SOLAR, 0, 5);
    }
  }
  // Surface-to-underground electrical feeder conduit from Solar (20,11,40) -> (22,10,40) down ramp wall (x=22) -> Airlock ceiling (22,5,33)
  setTarget(21, PAD_SURFACE_Y + 1, 40, BLOCK.CONDUIT, 0, 5);
  setTarget(22, PAD_SURFACE_Y + 1, 40, BLOCK.CONDUIT, 0, 5);
  for (let z = 40; z >= 33; z--) {
    const cy = Math.max(5, 2 + (z - 34) + 2); // descends cleanly along x=22 ramp wall to y=5 at z=33
    setTarget(22, cy, z, BLOCK.CONDUIT, 0, 5);
    if (z < 40) {
      const prevY = Math.max(5, 2 + (z + 1 - 34) + 2);
      if (prevY > cy) {
        setTarget(22, prevY, z, BLOCK.CONDUIT, 0, 5); // 6-connected staircase continuity!
      }
    }
  }
  // Bridge (22,5,33) -> (24,5,33) across Airlock ceiling
  setTarget(23, 5, 33, BLOCK.CONDUIT, 1, 5);
  setTarget(24, 5, 33, BLOCK.CONDUIT, 1, 5);

  // --- ROOM SHELLS (Waves 1, 2, 3..7) ---
  // Map each room spec to a wave index: airlock=1, lobby=2, mechanics=3, storage=4, habitat=5, kitchen=6, science_lab=7
  const roomWave = {
    [ROOM_ID.AIRLOCK]: 1,
    [ROOM_ID.LOBBY]: 2,
    [ROOM_ID.MECHANICS]: 3,
    [ROOM_ID.STORAGE]: 4,
    [ROOM_ID.HABITAT]: 5,
    [ROOM_ID.KITCHEN]: 6,
    [ROOM_ID.SCIENCE_LAB]: 7,
  };

  for (const room of ROOM_SPECS) {
    const wv = roomWave[room.id];
    for (let z = room.z0; z <= room.z1; z++) {
      for (let x = room.x0; x <= room.x1; x++) {
        const isBorder = x === room.x0 || x === room.x1 || z === room.z0 || z === room.z1;
        // Sub-floor foundation at Y=2
        setTarget(x, 2, z, BLOCK.FLOOR, wv, 2);
        // Airtight sintered ceiling at Y=5
        setTarget(x, 5, z, BLOCK.WALL, wv, 3);
        if (isBorder) {
          // Airtight perimeter walls at Y=3..4
          setTarget(x, 3, z, BLOCK.WALL, wv, 3);
          setTarget(x, 4, z, BLOCK.WALL, wv, 3);
        } else {
          // Interior walkable volume at Y=3..4
          let rId = room.id;
          if (room.id === ROOM_ID.HABITAT && x <= room.bathroomX1) {
            rId = ROOM_ID.BATHROOM;
          }
          setTarget(x, 3, z, BLOCK.AIR, wv, 1, rId);
          setTarget(x, 4, z, BLOCK.AIR, wv, 1, rId);
        }
      }
    }
  }

  // --- ISOLATED BULKHEAD DOORS & MAIN AIRLOCK DOOR (Y=3..4, airtight seals) ---
  // Outer Main Airlock Door (surface ramp -> Airlock)
  setTarget(24, 3, 33, BLOCK.AIRLOCK_DOOR, 1, 4, ROOM_ID.AIRLOCK);
  setTarget(24, 4, 33, BLOCK.AIRLOCK_DOOR, 1, 4, ROOM_ID.AIRLOCK);

  // Inner Airlock -> Lobby Bulkhead Door
  setTarget(24, 3, 29, BLOCK.BULKHEAD_DOOR, 1, 4, ROOM_ID.AIRLOCK);
  setTarget(24, 4, 29, BLOCK.BULKHEAD_DOOR, 1, 4, ROOM_ID.AIRLOCK);

  // 5 Isolated Unit Bulkhead Doors (each module connects ONLY to Lobby)
  const moduleDoors = [
    { x: 29, z: 20, wave: 3, room: ROOM_ID.MECHANICS },
    { x: 29, z: 27, wave: 4, room: ROOM_ID.STORAGE },
    { x: 19, z: 20, wave: 5, room: ROOM_ID.HABITAT },
    { x: 19, z: 27, wave: 6, room: ROOM_ID.KITCHEN },
    { x: 24, z: 17, wave: 7, room: ROOM_ID.SCIENCE_LAB },
  ];
  for (const d of moduleDoors) {
    setTarget(d.x, 3, d.z, BLOCK.BULKHEAD_DOOR, d.wave, 4, d.room);
    setTarget(d.x, 4, d.z, BLOCK.BULKHEAD_DOOR, d.wave, 4, d.room);
  }

  // Habitat Internal Bathroom Partition Wall (x=10, z=18..22, doorway open at z=20)
  for (let z = 18; z <= 22; z++) {
    if (z === 20) continue;
    setTarget(10, 3, z, BLOCK.PARTITION, 5, 4, ROOM_ID.HABITAT);
    setTarget(10, 4, z, BLOCK.PARTITION, 5, 4, ROOM_ID.HABITAT);
  }

  // --- SUB-FLOOR PLUMBING & WASTE DISPOSAL NETWORK (Y=2) ---
  // Strictly 6-connected sub-floor pipe graph connecting:
  //   Habitat Bathrooms (6,3,18) & (6,3,21), Kitchen Sink (11,3,26), Science Lab Sink (21,3,13)
  //   -> Lobby Sub-floor Trunk -> Mechanics Waste Disposal / Recycler (33,3,22)
  const pipeLine = (x0, z0, x1, z1, wave) => {
    const dx = Math.sign(x1 - x0);
    const dz = Math.sign(z1 - z0);
    let x = x0;
    let z = z0;
    while (true) {
      setTarget(x, 2, z, BLOCK.PIPE, wave, 3);
      if (x === x1 && z === z1) break;
      if (x !== x1) x += dx;
      else if (z !== z1) z += dz;
    }
  };
  // Habitat Bathroom wet wall & main east-west drain (z=21, x=6..33)
  pipeLine(6, 18, 6, 21, 5);      // Bathroom fixtures vertical drop (6,18..21)
  pipeLine(6, 21, 19, 21, 5);     // Bathroom -> Habitat door sub-floor
  pipeLine(19, 21, 29, 21, 2);    // Lobby central sub-floor trunk
  pipeLine(29, 21, 33, 21, 3);    // Mechanics inlet trunk
  pipeLine(33, 21, 33, 22, 3);    // Connects directly under WASTE_UNIT at (33,3,22)
  // Kitchen Sink (11,3,26) -> Lobby sub-floor trunk at (22,2,21)
  pipeLine(11, 26, 22, 26, 6);
  pipeLine(22, 26, 22, 21, 2);
  // Science Lab Sink (21,3,13) -> Lobby sub-floor trunk at (24,2,21)
  pipeLine(21, 13, 24, 13, 7);
  pipeLine(24, 13, 24, 21, 7);

  // --- CEILING ELECTRICAL CONDUIT GRID (Y=5) + VERTICAL RISERS (Y=4) ---
  // Strictly 6-connected power grid from Generators (Mechanics) + Solar (Surface) to EVERY powered fixture
  const conduitLine = (x0, z0, x1, z1, wave) => {
    const dx = Math.sign(x1 - x0);
    const dz = Math.sign(z1 - z0);
    let x = x0;
    let z = z0;
    while (true) {
      setTarget(x, 5, z, BLOCK.CONDUIT, wave, 5);
      if (x === x1 && z === z1) break;
      if (x !== x1) x += dx;
      else if (z !== z1) z += dz;
    }
  };

  // North-South Central Spine: Science Lab (z=9) -> Lobby -> Airlock (z=33)
  conduitLine(24, 9, 24, 17, 7);
  conduitLine(24, 17, 24, 29, 2);
  conduitLine(24, 29, 24, 33, 1);

  // North East-West Trunk (z=20): Habitat Bathroom (x=8) -> Habitat -> Lobby -> Mechanics Generators (x=38)
  conduitLine(8, 20, 19, 20, 5);
  conduitLine(19, 20, 29, 20, 2);
  conduitLine(29, 20, 38, 20, 3);

  // South East-West Trunk (z=28): Kitchen (x=11) -> Lobby -> Storage (x=37)
  conduitLine(11, 28, 19, 28, 6);
  conduitLine(19, 28, 29, 28, 2);
  conduitLine(29, 28, 37, 28, 4);

  // Branch conduits in Y=5 to every room's lights, scrubbers, generators, waste unit, and benches
  // Airlock scrubber branch
  conduitLine(23, 31, 24, 31, 1);
  // Lobby lights & scrubber branches
  conduitLine(21, 20, 21, 26, 2);
  conduitLine(27, 20, 27, 26, 2);
  // Mechanics branches (Generators at (38,19)&(38,21), Waste at (33,22), Scrubber at (30,22), Workbenches at (34,18)&(36,18))
  conduitLine(38, 19, 38, 21, 3);
  conduitLine(33, 20, 33, 22, 3);
  conduitLine(30, 20, 30, 22, 3);
  conduitLine(34, 18, 34, 20, 3);
  conduitLine(36, 18, 36, 20, 3);
  // Storage branches (Scrubber at (37,26))
  conduitLine(37, 26, 37, 28, 4);
  // Habitat branches (Scrubber at (18,18))
  conduitLine(18, 18, 18, 20, 5);
  // Kitchen branches (Galley at (11,26)&(13,26)&(11,30), Scrubber at (17,30))
  conduitLine(11, 26, 11, 30, 6);
  conduitLine(13, 26, 13, 28, 6);
  conduitLine(17, 28, 17, 30, 6);
  // Science Lab branches (Benches at (21,10)&(21,13)&(27,10)&(27,13), Lights at (23,11)&(25,11))
  conduitLine(21, 10, 27, 10, 7);
  conduitLine(21, 13, 27, 13, 7);
  conduitLine(23, 11, 25, 11, 7);
  conduitLine(24, 10, 24, 11, 7);

  // --- CEILING LIGHTS (Y=5, embedded directly in the powered conduit grid!) ---
  const lights = [
    { x: 24, z: 31, wave: 1 }, // Main Airlock
    { x: 21, z: 22, wave: 2 }, // Lobby NW
    { x: 27, z: 22, wave: 2 }, // Lobby NE
    { x: 21, z: 26, wave: 2 }, // Lobby SW
    { x: 27, z: 26, wave: 2 }, // Lobby SE
    { x: 32, z: 20, wave: 3 }, // Mechanics W
    { x: 36, z: 20, wave: 3 }, // Mechanics E
    { x: 32, z: 28, wave: 4 }, // Storage W
    { x: 36, z: 28, wave: 4 }, // Storage E
    { x: 8,  z: 20, wave: 5 }, // Habitat Bathroom
    { x: 13, z: 20, wave: 5 }, // Habitat Living W
    { x: 16, z: 20, wave: 5 }, // Habitat Living E
    { x: 12, z: 28, wave: 6 }, // Kitchen W
    { x: 16, z: 28, wave: 6 }, // Kitchen E
    { x: 23, z: 11, wave: 7 }, // Science Lab NW
    { x: 25, z: 11, wave: 7 }, // Science Lab NE
    { x: 24, z: 15, wave: 7 }, // Science Lab S
  ];
  for (const l of lights) {
    setTarget(l.x, 5, l.z, BLOCK.LIGHT, l.wave, 6);
  }

  // --- POWERED MACHINES & ROOM FIXTURES (Y=3) + VERTICAL CONDUIT RISERS (Y=4) ---
  const placePoweredMachine = (x, z, block, wave, room) => {
    setTarget(x, 3, z, block, wave, 6, room);
    setTarget(x, 4, z, BLOCK.CONDUIT, wave, 5, room); // Vertical riser connects Y=3 unit directly to Y=5 ceiling bus!
  };

  // Generators (Dual Redundant RTG/Micro-Reactors in Mechanics)
  placePoweredMachine(38, 19, BLOCK.GENERATOR, 3, ROOM_ID.MECHANICS);
  placePoweredMachine(38, 21, BLOCK.GENERATOR, 3, ROOM_ID.MECHANICS);

  // Waste Disposal & Water Recycler (Mechanics, sitting right over (33,2,22) pipe terminus!)
  placePoweredMachine(33, 22, BLOCK.WASTE_UNIT, 3, ROOM_ID.MECHANICS);

  // Mechanics Workbenches
  placePoweredMachine(34, 18, BLOCK.WORKBENCH, 3, ROOM_ID.MECHANICS);
  placePoweredMachine(36, 18, BLOCK.WORKBENCH, 3, ROOM_ID.MECHANICS);

  // Air Scrubbers — ONE IN EVERY PRESSURIZED UNIT + LOBBY + AIRLOCK (7 total)
  placePoweredMachine(23, 31, BLOCK.SCRUBBER, 1, ROOM_ID.AIRLOCK);
  placePoweredMachine(21, 24, BLOCK.SCRUBBER, 2, ROOM_ID.LOBBY);
  placePoweredMachine(30, 22, BLOCK.SCRUBBER, 3, ROOM_ID.MECHANICS);
  placePoweredMachine(37, 26, BLOCK.SCRUBBER, 4, ROOM_ID.STORAGE);
  placePoweredMachine(18, 18, BLOCK.SCRUBBER, 5, ROOM_ID.HABITAT);
  placePoweredMachine(17, 30, BLOCK.SCRUBBER, 6, ROOM_ID.KITCHEN);
  placePoweredMachine(24, 9,  BLOCK.SCRUBBER, 7, ROOM_ID.SCIENCE_LAB);

  // Habitat Living Quarters Bunks & Bathroom Fixtures (Toilet + Shower/Sink on wet wall)
  setTarget(12, 3, 18, BLOCK.BUNK, 5, 6, ROOM_ID.HABITAT);
  setTarget(15, 3, 18, BLOCK.BUNK, 5, 6, ROOM_ID.HABITAT);
  setTarget(12, 3, 22, BLOCK.BUNK, 5, 6, ROOM_ID.HABITAT);
  setTarget(15, 3, 22, BLOCK.BUNK, 5, 6, ROOM_ID.HABITAT);
  // Bathroom wet fixtures directly above Y=2 pipes at (6,2,18) and (6,2,21)
  setTarget(6, 3, 18, BLOCK.BATH_FIXTURE, 5, 6, ROOM_ID.BATHROOM);
  setTarget(6, 3, 21, BLOCK.BATH_FIXTURE, 5, 6, ROOM_ID.BATHROOM);

  // Kitchen Galley (Sink at (11,3,26) directly above Y=2 pipe, Stove at (13,3,26), Cold Storage/Prep at (11,3,30))
  placePoweredMachine(11, 26, BLOCK.KITCHEN_UNIT, 6, ROOM_ID.KITCHEN);
  placePoweredMachine(13, 26, BLOCK.KITCHEN_UNIT, 6, ROOM_ID.KITCHEN);
  placePoweredMachine(11, 30, BLOCK.KITCHEN_UNIT, 6, ROOM_ID.KITCHEN);

  // Storage Cargo & ISRU Depot Racks
  setTarget(32, 3, 26, BLOCK.STORAGE_RACK, 4, 6, ROOM_ID.STORAGE);
  setTarget(35, 3, 26, BLOCK.STORAGE_RACK, 4, 6, ROOM_ID.STORAGE);
  setTarget(32, 3, 30, BLOCK.STORAGE_RACK, 4, 6, ROOM_ID.STORAGE);
  setTarget(35, 3, 30, BLOCK.STORAGE_RACK, 4, 6, ROOM_ID.STORAGE);
  setTarget(38, 3, 28, BLOCK.STORAGE_RACK, 4, 6, ROOM_ID.STORAGE);

  // Science Lab Benches (Lab Sink at (21,3,13) directly above Y=2 pipe!)
  placePoweredMachine(21, 10, BLOCK.LAB_BENCH, 7, ROOM_ID.SCIENCE_LAB);
  placePoweredMachine(21, 13, BLOCK.LAB_BENCH, 7, ROOM_ID.SCIENCE_LAB);
  placePoweredMachine(27, 10, BLOCK.LAB_BENCH, 7, ROOM_ID.SCIENCE_LAB);
  placePoweredMachine(27, 13, BLOCK.LAB_BENCH, 7, ROOM_ID.SCIENCE_LAB);

  // Collect flat list of all morphogen target cells for fast frontier evaluation
  const targets = [];
  for (let y = 0; y < WORLD_H; y++) {
    for (let z = 0; z < WORLD_D; z++) {
      for (let x = 0; x < WORLD_W; x++) {
        const i = idx3(x, y, z);
        if (targetBlock[i] !== 255) {
          targets.push({
            idx: i,
            x,
            y,
            z,
            block: targetBlock[i],
            wave: waveMap[i],
            order: phaseOrder[i],
            kind: taskKindForBlock(targetBlock[i]),
            room: roomMap[i],
          });
        }
      }
    }
  }

  return {
    targetBlock,
    roomMap,
    waveMap,
    phaseOrder,
    targets,
    wetFixtures: [
      { x: 6, y: 3, z: 18, label: 'Habitat Bathroom (North)' },
      { x: 6, y: 3, z: 21, label: 'Habitat Bathroom (South)' },
      { x: 11, y: 3, z: 26, label: 'Kitchen Sink' },
      { x: 21, y: 3, z: 13, label: 'Science Lab Drain' },
    ],
    wasteTerminus: { x: 33, y: 3, z: 22 },
    storageDepot: { x: 31, y: 3, z: 28 },
    rooms: ROOM_SPECS,
  };
}
