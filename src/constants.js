// Canonical 3D voxel block IDs, room identifiers, roles, and material costs.
// Block IDs are kept compact (uint8) and mapped cleanly to WarpCraft MaterialTables.

export const WORLD_W = 48; // X: 0..47
export const WORLD_H = 18; // Y: 0..17 (vertical; Y=0 bedrock, Y=2 subfloor, Y=3..4 base interior, Y=5 ceiling, Y=12+ surface)
export const WORLD_D = 48; // Z: 0..47

export const BLOCK = Object.freeze({
  AIR: 0,               // Vacuum / unpressurized open space
  BEDROCK: 1,           // Deep impenetrable lunar basalt
  REGOLITH: 2,          // Excavatable lunar regolith / soil
  ORE_VEIN: 3,          // Surface/subsurface ilmenite metallic ore
  ICE_VEIN: 4,          // Shadowed crater water-ice deposit
  LANDER: 5,            // Surface lander habitat/cargo module
  SOLAR: 6,             // Surface solar array panel
  FLOOR: 7,             // Sintered lunar regolith foundation/floor slab
  WALL: 8,              // Sintered airtight pressure bulkhead wall / ceiling
  RAMP: 9,              // Stepped pressurized/lined entry ramp floor
  AIRLOCK_DOOR: 10,     // Exterior airtight main airlock door
  BULKHEAD_DOOR: 11,    // Interior isolated module bulkhead door
  PARTITION: 12,        // Non-structural interior partition wall (e.g. bathroom privacy wall)
  CONDUIT: 13,          // Ceiling / riser electrical power bus conduit
  PIPE: 14,             // Sub-floor water / waste disposal plumbing pipe
  GENERATOR: 15,        // Primary / backup RTG-nuclear power generator
  WASTE_UNIT: 16,       // Waste disposal & blackwater/greywater recycler
  SCRUBBER: 17,         // CO2 / O2 atmospheric air scrubber
  LIGHT: 18,            // Ceiling LED lighting fixture
  BUNK: 19,             // Habitat living quarters bunk/bed
  BATH_FIXTURE: 20,     // Habitat bathroom toilet / shower-sink unit
  KITCHEN_UNIT: 21,     // Kitchen galley / stove / sink unit
  STORAGE_RACK: 22,     // Storage cargo & ISRU depot rack
  WORKBENCH: 23,        // Mechanics repair & fabrication bench
  LAB_BENCH: 24,        // Science lab analysis & cleanroom bench
});

export const BLOCK_META = Object.freeze({
  [BLOCK.AIR]:          { name: 'air',          ascii: '.', solid: false, opaque: false, airtight: false, color: [0.00, 0.00, 0.00], emissive: 0.0 },
  [BLOCK.BEDROCK]:      { name: 'bedrock',      ascii: 'B', solid: true,  opaque: true,  airtight: true,  color: [0.16, 0.17, 0.20], emissive: 0.0 },
  [BLOCK.REGOLITH]:     { name: 'regolith',     ascii: '#', solid: true,  opaque: true,  airtight: true,  color: [0.43, 0.44, 0.47], emissive: 0.0 },
  [BLOCK.ORE_VEIN]:     { name: 'ore_vein',     ascii: 'O', solid: true,  opaque: true,  airtight: true,  color: [0.76, 0.50, 0.25], emissive: 0.12 },
  [BLOCK.ICE_VEIN]:     { name: 'ice_vein',     ascii: 'I', solid: true,  opaque: true,  airtight: true,  color: [0.48, 0.80, 0.94], emissive: 0.18 },
  [BLOCK.LANDER]:       { name: 'lander',       ascii: 'L', solid: true,  opaque: true,  airtight: true,  color: [0.88, 0.72, 0.28], emissive: 0.15 },
  [BLOCK.SOLAR]:        { name: 'solar',        ascii: 'S', solid: true,  opaque: true,  airtight: false, color: [0.16, 0.34, 0.68], emissive: 0.20 },
  [BLOCK.FLOOR]:        { name: 'floor',        ascii: '_', solid: true,  opaque: true,  airtight: true,  color: [0.56, 0.58, 0.62], emissive: 0.0 },
  [BLOCK.WALL]:         { name: 'wall',         ascii: 'W', solid: true,  opaque: true,  airtight: true,  color: [0.70, 0.73, 0.77], emissive: 0.0 },
  [BLOCK.RAMP]:         { name: 'ramp',         ascii: 'R', solid: true,  opaque: true,  airtight: true,  color: [0.52, 0.55, 0.60], emissive: 0.0 },
  [BLOCK.AIRLOCK_DOOR]: { name: 'airlock_door', ascii: 'A', solid: false, opaque: false, airtight: true,  color: [0.95, 0.52, 0.14], emissive: 0.35 },
  [BLOCK.BULKHEAD_DOOR]:{ name: 'bulkhead_door',ascii: 'D', solid: false, opaque: false, airtight: true,  color: [0.24, 0.66, 0.78], emissive: 0.22 },
  [BLOCK.PARTITION]:    { name: 'partition',    ascii: 'P', solid: true,  opaque: true,  airtight: false, color: [0.64, 0.69, 0.74], emissive: 0.0 },
  [BLOCK.CONDUIT]:      { name: 'conduit',      ascii: 'C', solid: true,  opaque: true,  airtight: true,  color: [0.95, 0.78, 0.18], emissive: 0.42 },
  [BLOCK.PIPE]:         { name: 'pipe',         ascii: 'p', solid: true,  opaque: true,  airtight: true,  color: [0.22, 0.62, 0.96], emissive: 0.30 },
  [BLOCK.GENERATOR]:    { name: 'generator',    ascii: 'G', solid: true,  opaque: true,  airtight: false, color: [0.98, 0.58, 0.12], emissive: 0.75 },
  [BLOCK.WASTE_UNIT]:   { name: 'waste_unit',   ascii: 'U', solid: true,  opaque: true,  airtight: false, color: [0.18, 0.72, 0.64], emissive: 0.45 },
  [BLOCK.SCRUBBER]:     { name: 'scrubber',     ascii: 'X', solid: true,  opaque: true,  airtight: false, color: [0.22, 0.88, 0.58], emissive: 0.62 },
  [BLOCK.LIGHT]:        { name: 'light',        ascii: '*', solid: true,  opaque: true,  airtight: true,  color: [1.00, 0.96, 0.78], emissive: 0.95 },
  [BLOCK.BUNK]:         { name: 'bunk',         ascii: 'H', solid: true,  opaque: true,  airtight: false, color: [0.38, 0.58, 0.86], emissive: 0.08 },
  [BLOCK.BATH_FIXTURE]: { name: 'bath_fixture', ascii: 'T', solid: true,  opaque: true,  airtight: false, color: [0.84, 0.93, 0.98], emissive: 0.16 },
  [BLOCK.KITCHEN_UNIT]: { name: 'kitchen_unit', ascii: 'K', solid: true,  opaque: true,  airtight: false, color: [0.86, 0.42, 0.34], emissive: 0.12 },
  [BLOCK.STORAGE_RACK]: { name: 'storage_rack', ascii: 'M', solid: true,  opaque: true,  airtight: false, color: [0.74, 0.62, 0.38], emissive: 0.06 },
  [BLOCK.WORKBENCH]:    { name: 'workbench',    ascii: 'E', solid: true,  opaque: true,  airtight: false, color: [0.82, 0.48, 0.24], emissive: 0.12 },
  [BLOCK.LAB_BENCH]:    { name: 'lab_bench',    ascii: 'Q', solid: true,  opaque: true,  airtight: false, color: [0.36, 0.80, 0.74], emissive: 0.24 },
});

export const ROOM_ID = Object.freeze({
  NONE: 0,
  AIRLOCK: 1,
  LOBBY: 2,
  HABITAT: 3,
  BATHROOM: 4,
  KITCHEN: 5,
  STORAGE: 6,
  MECHANICS: 7,
  SCIENCE_LAB: 8,
});

export const ROOM_NAMES = Object.freeze({
  [ROOM_ID.NONE]:        'Exterior / Rock',
  [ROOM_ID.AIRLOCK]:     'Main Airlock',
  [ROOM_ID.LOBBY]:       'Central Lobby',
  [ROOM_ID.HABITAT]:     'Habitat (Living)',
  [ROOM_ID.BATHROOM]:    'Habitat Bathroom',
  [ROOM_ID.KITCHEN]:     'Kitchen',
  [ROOM_ID.STORAGE]:     'Storage',
  [ROOM_ID.MECHANICS]:   'Mechanics',
  [ROOM_ID.SCIENCE_LAB]: 'Science Lab',
});

export const ROLES = Object.freeze([
  'forage',
  'excavate',
  'sinter',
  'plumb',
  'wire',
  'outfit',
]);

export const ROLE_META = Object.freeze({
  forage:   { label: 'Forage (ISRU)',   color: '#38bdf8', rgb: [0.22, 0.74, 0.97] },
  excavate: { label: 'Excavate',        color: '#f59e0b', rgb: [0.96, 0.62, 0.04] },
  sinter:   { label: 'Sinter Hull',     color: '#fb7185', rgb: [0.98, 0.44, 0.52] },
  plumb:    { label: 'Plumb & Waste',   color: '#60a5fa', rgb: [0.38, 0.65, 0.98] },
  wire:     { label: 'Wire & Power',    color: '#facc15', rgb: [0.98, 0.80, 0.08] },
  outfit:   { label: 'Life Support/Fit',color: '#34d399', rgb: [0.20, 0.83, 0.60] },
});

// Resource costs per placed block type (consumed from lander + Storage ISRU inventory).
// Excavation of REGOLITH automatically recycles sintered regolith spoil into inventory!
export const BLOCK_COST = Object.freeze({
  [BLOCK.FLOOR]:         { regolith: 1, metal: 0, ice: 0, components: 0 },
  [BLOCK.WALL]:          { regolith: 1, metal: 0, ice: 0, components: 0 },
  [BLOCK.RAMP]:          { regolith: 1, metal: 0, ice: 0, components: 0 },
  [BLOCK.PARTITION]:     { regolith: 1, metal: 0, ice: 0, components: 0 },
  [BLOCK.AIRLOCK_DOOR]:  { regolith: 0, metal: 3, ice: 0, components: 2 },
  [BLOCK.BULKHEAD_DOOR]: { regolith: 0, metal: 2, ice: 0, components: 1 },
  [BLOCK.CONDUIT]:       { regolith: 0, metal: 1, ice: 0, components: 0 },
  [BLOCK.PIPE]:          { regolith: 0, metal: 1, ice: 0.25, components: 0 },
  [BLOCK.SOLAR]:         { regolith: 0, metal: 2, ice: 0, components: 1 },
  [BLOCK.GENERATOR]:     { regolith: 0, metal: 4, ice: 0, components: 3 },
  [BLOCK.WASTE_UNIT]:    { regolith: 0, metal: 3, ice: 2, components: 2 },
  [BLOCK.SCRUBBER]:      { regolith: 0, metal: 2, ice: 2, components: 1 },
  [BLOCK.LIGHT]:         { regolith: 0, metal: 1, ice: 0, components: 0 },
  [BLOCK.BUNK]:          { regolith: 1, metal: 1, ice: 0, components: 0 },
  [BLOCK.BATH_FIXTURE]:  { regolith: 0, metal: 2, ice: 2, components: 1 },
  [BLOCK.KITCHEN_UNIT]:  { regolith: 0, metal: 2, ice: 1, components: 1 },
  [BLOCK.STORAGE_RACK]:  { regolith: 1, metal: 1, ice: 0, components: 0 },
  [BLOCK.WORKBENCH]:     { regolith: 0, metal: 2, ice: 0, components: 1 },
  [BLOCK.LAB_BENCH]:     { regolith: 0, metal: 2, ice: 1, components: 1 },
});

// Power generation (+) and demand (-) in kW for the electrical continuity & budget solver.
export const POWER_RATING_KW = Object.freeze({
  [BLOCK.GENERATOR]:    25.0, // Dual RTG/micro-reactors in Mechanics = 50 kW steady base load
  [BLOCK.SOLAR]:         4.0, // Surface solar array panels boost charging/surplus
  [BLOCK.AIRLOCK_DOOR]: -2.5,
  [BLOCK.SCRUBBER]:     -3.0,
  [BLOCK.WASTE_UNIT]:   -4.0,
  [BLOCK.LIGHT]:        -0.6,
  [BLOCK.KITCHEN_UNIT]: -1.5,
  [BLOCK.LAB_BENCH]:    -2.0,
  [BLOCK.WORKBENCH]:    -1.5,
});

export function idx3(x, y, z) {
  return (y * WORLD_D + z) * WORLD_W + x;
}

export function inBounds(x, y, z) {
  return x >= 0 && x < WORLD_W && y >= 0 && y < WORLD_H && z >= 0 && z < WORLD_D;
}

export const DIRS6 = Object.freeze([
  [1, 0, 0], [-1, 0, 0],
  [0, 1, 0], [0, -1, 0],
  [0, 0, 1], [0, 0, -1],
]);

export function mulberry32(seed) {
  let a = seed >>> 0;
  return function rng() {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
