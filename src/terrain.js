// Procedural lunar terrain generator: cratered mare regolith, subsurface bedrock,
// landing zone pad, exposed ilmenite metal ore veins, and shadowed crater water-ice pockets.

import { WORLD_W, WORLD_H, WORLD_D, BLOCK, idx3, mulberry32 } from './constants.js';

export const LANDER_POS = Object.freeze({ x: 24, z: 44 });
export const PAD_SURFACE_Y = 10; // Solid ground up to Y=10; walkable surface at Y=11 (5-voxel overburden above base ceiling Y=5)

export function generateLunarTerrain(seed = 42) {
  const rng = mulberry32(seed);
  const voxels = new Uint8Array(WORLD_W * WORLD_H * WORLD_D);
  const surfaceY = new Uint8Array(WORLD_W * WORLD_D);

  // Generate 5–7 craters positioned outside the landing pad so the lander sits on flat mare
  const craters = [];
  const numCraters = 6;
  for (let i = 0; i < numCraters; i++) {
    let cx, cz, r;
    for (let attempt = 0; attempt < 30; attempt++) {
      cx = 5 + rng() * (WORLD_W - 10);
      cz = 5 + rng() * (WORLD_D - 10);
      r = 3.5 + rng() * 5.0;
      const dPad = Math.hypot(cx - LANDER_POS.x, cz - (LANDER_POS.z - 2));
      if (dPad > r + 5.5) break;
    }
    const hasIce = i < 3; // Shadowed craters trap polar water-ice pockets
    craters.push({ cx, cz, r, depth: 1.5 + rng() * 1.4, rim: 0.7 + rng() * 0.9, hasIce });
  }

  // Generate ore ridge centers around perimeter for surface/shallow foraging
  const oreClusters = [];
  const angles = [0.25, 1.05, 2.05, 2.85, 3.85, 5.25];
  for (let i = 0; i < angles.length; i++) {
    const a = angles[i] + (rng() - 0.5) * 0.35;
    const dist = 16 + rng() * 6;
    const ox = Math.max(3, Math.min(WORLD_W - 4, Math.round(24 + Math.cos(a) * dist)));
    const oz = Math.max(3, Math.min(WORLD_D - 5, Math.round(23 + Math.sin(a) * dist)));
    oreClusters.push({ x: ox, z: oz, r: 2.3 + rng() * 1.5 });
  }

  // Generate gentle multi-frequency lunar surface topography
  const p1 = rng() * Math.PI * 2;
  const p2 = rng() * Math.PI * 2;
  for (let z = 0; z < WORLD_D; z++) {
    for (let x = 0; x < WORLD_W; x++) {
      // Base height around PAD_SURFACE_Y (10)
      let h = PAD_SURFACE_Y
        + 0.7 * Math.sin(x * 0.17 + p1) * Math.cos(z * 0.15 + p2)
        + 0.4 * Math.cos((x + z) * 0.23 + p1 * 1.7);

      // Apply craters (bowl depression + raised rim)
      for (const c of craters) {
        const d = Math.hypot(x - c.cx, z - c.cz) / c.r;
        if (d < 1.0) {
          h -= c.depth * (1.0 - d * d);
        } else if (d < 1.45) {
          const t = (d - 1.0) / 0.45;
          h += c.rim * Math.sin(t * Math.PI);
        }
      }

      // Flatten the landing pad and entry ramp zone smoothly around (24, 34..46) and solar pad (17..21, 38..42)
      const dxPad = Math.max(0, Math.abs(x - 24) - 6);
      const dzPad = Math.max(0, Math.abs(z - 40) - 6);
      const dFlat = Math.hypot(dxPad, dzPad);
      if (dFlat < 5) {
        const blend = dFlat / 5;
        h = PAD_SURFACE_Y * (1 - blend) + h * blend;
      }

      // Keep at least 3 layers of overburden above the base ceiling (Y=5 -> surfaceY >= 8)
      const sy = Math.max(8, Math.min(13, Math.round(h)));
      surfaceY[z * WORLD_W + x] = sy;

      for (let y = 0; y <= sy; y++) {
        voxels[idx3(x, y, z)] = y === 0 ? BLOCK.BEDROCK : BLOCK.REGOLITH;
      }
    }
  }

  // Deposit Ilmenite Ore Veins on/just below crater rims and surface clusters
  const oreNodes = [];
  for (const cl of oreClusters) {
    for (let dz = -3; dz <= 3; dz++) {
      for (let dx = -3; dx <= 3; dx++) {
        const x = cl.x + dx;
        const z = cl.z + dz;
        if (x < 2 || x >= WORLD_W - 2 || z < 2 || z >= WORLD_D - 2) continue;
        // Keep landing pad & solar area clean
        if (x >= 16 && x <= 28 && z >= 34 && z <= 46) continue;
        const d = Math.hypot(dx, dz);
        if (d <= cl.r && rng() < 0.72) {
          const sy = surfaceY[z * WORLD_W + x];
          voxels[idx3(x, sy, z)] = BLOCK.ORE_VEIN;
          oreNodes.push({ x, y: sy, z });
          if (d < cl.r * 0.65 && sy - 1 >= 7) {
            voxels[idx3(x, sy - 1, z)] = BLOCK.ORE_VEIN;
            oreNodes.push({ x, y: sy - 1, z });
          }
        }
      }
    }
  }

  // Deposit Water-Ice Veins inside shadowed crater bowls (and guarantee minimum count)
  const iceNodes = [];
  for (const c of craters) {
    if (!c.hasIce) continue;
    const cx = Math.round(c.cx);
    const cz = Math.round(c.cz);
    for (let dz = -3; dz <= 3; dz++) {
      for (let dx = -3; dx <= 3; dx++) {
        const x = cx + dx;
        const z = cz + dz;
        if (x < 2 || x >= WORLD_W - 2 || z < 2 || z >= WORLD_D - 2) continue;
        if (x >= 16 && x <= 28 && z >= 34 && z <= 46) continue;
        const d = Math.hypot(dx, dz);
        if (d <= c.r * 0.55 && rng() < 0.75) {
          const sy = surfaceY[z * WORLD_W + x];
          voxels[idx3(x, sy, z)] = BLOCK.ICE_VEIN;
          iceNodes.push({ x, y: sy, z });
        }
      }
    }
  }

  // Fallback guaranteed ice patch if crater placement yielded too few ice voxels
  if (iceNodes.length < 18) {
    const fallbackCenters = [{ x: 10, z: 10 }, { x: 38, z: 10 }];
    for (const fc of fallbackCenters) {
      for (let dz = -2; dz <= 2; dz++) {
        for (let dx = -2; dx <= 2; dx++) {
          if (Math.hypot(dx, dz) > 2.2) continue;
          const x = fc.x + dx;
          const z = fc.z + dz;
          const sy = surfaceY[z * WORLD_W + x];
          if (voxels[idx3(x, sy, z)] === BLOCK.REGOLITH) {
            voxels[idx3(x, sy, z)] = BLOCK.ICE_VEIN;
            iceNodes.push({ x, y: sy, z });
          }
        }
      }
    }
  }

  // Place the Lunar Lander on the flat pad at (23..25, 11..12, 43..45)
  for (let z = 43; z <= 45; z++) {
    for (let x = 23; x <= 25; x++) {
      voxels[idx3(x, PAD_SURFACE_Y, z)] = BLOCK.FLOOR;
      voxels[idx3(x, PAD_SURFACE_Y + 1, z)] = BLOCK.LANDER;
      if (x === 24 && z === 44) {
        voxels[idx3(x, PAD_SURFACE_Y + 2, z)] = BLOCK.LANDER; // Upper lander beacon tower
      }
    }
  }

  return {
    voxels,
    surfaceY,
    craters,
    oreNodes,
    iceNodes,
    landerDropoff: { x: 24, y: PAD_SURFACE_Y + 1, z: 42 },
  };
}
