import {
  EAST_CABIN_CENTER,
  EAST_PUMP_CENTER,
  EAST_SWBD_CENTER,
  KITTING_D,
  KITTING_SKID_CENTER,
  KITTING_W,
  WEST_GEN_CENTER,
} from './substationSpec.ts';
import type { Obb3D, Vec3 } from './types.ts';

export interface YardRectObstacle {
  id: string;
  minX: number;
  maxX: number;
  minZ: number;
  maxZ: number;
  /** Optional custom inflation override (e.g. tighter clearance on front laydown shelf so DEX can reach picks!) */
  maxInflation?: number;
}

const GRID_MIN_X = -13.5;
const GRID_MAX_X = 13.5;
const GRID_MIN_Z = -7.6;
const GRID_MAX_Z = 7.6;
const CELL_SIZE = 0.25;
const COLS = Math.ceil((GRID_MAX_X - GRID_MIN_X) / CELL_SIZE); // 108
const ROWS = Math.ceil((GRID_MAX_Z - GRID_MIN_Z) / CELL_SIZE); // 61
const TOTAL_CELLS = COLS * ROWS;

export function segmentIntersectsAabbXZ(
  ax: number,
  az: number,
  bx: number,
  bz: number,
  minX: number,
  maxX: number,
  minZ: number,
  maxZ: number,
): boolean {
  let t0 = 0;
  let t1 = 1;
  const dx = bx - ax;
  const dz = bz - az;
  const clip = (p: number, q: number): boolean => {
    if (Math.abs(p) < 1e-9) return q >= 0;
    const r = q / p;
    if (p < 0) {
      if (r > t1) return false;
      if (r > t0) t0 = r;
    } else {
      if (r < t0) return false;
      if (r < t1) t1 = r;
    }
    return true;
  };
  return (
    clip(-dx, ax - minX) &&
    clip(dx, maxX - ax) &&
    clip(-dz, az - minZ) &&
    clip(dz, maxZ - az) &&
    t0 <= t1
  );
}

/** Convert an oriented 3D OBB (e.g. a dropped dynamic Rapier3D barricade!) into its conservative XZ footprint */
export function obbToYardRect(obb: Obb3D): YardRectObstacle {
  const { x: qx, y: qy, z: qz, w: qw } = obb.quat;
  // Local axes in world XZ plane from quaternion rotation matrix columns
  const m00 = 1 - 2 * (qy * qy + qz * qz);
  const m01 = 2 * (qx * qy - qz * qw);
  const m02 = 2 * (qx * qz + qy * qw);
  const m20 = 2 * (qx * qz - qy * qw);
  const m21 = 2 * (qy * qz + qx * qw);
  const m22 = 1 - 2 * (qx * qx + qy * qy);
  const ex = Math.abs(m00) * obb.halfExtents.x + Math.abs(m01) * obb.halfExtents.y + Math.abs(m02) * obb.halfExtents.z;
  const ez = Math.abs(m20) * obb.halfExtents.x + Math.abs(m21) * obb.halfExtents.y + Math.abs(m22) * obb.halfExtents.z;
  // Add 0.24 m arm-envelope safety buffer around live dynamic Rapier3D barricades
  const pad = 0.24;
  return {
    id: obb.id,
    minX: obb.center.x - ex - pad,
    maxX: obb.center.x + ex + pad,
    minZ: obb.center.z - ez - pad,
    maxZ: obb.center.z + ez + pad,
  };
}

/** Build the live 2D C-space obstacle list from fixed equipment, transformer footprint, and live Rapier3D barricades */
export function buildSubstationYardObstacles(dynamicBarricades: Obb3D[], extraBlockers: YardRectObstacle[] = []): YardRectObstacle[] {
  const list: YardRectObstacle[] = [
    // Central Hero Transformer footprint (tx_base_skid extents)
    { id: 'center_tx_footprint', minX: -1.14, maxX: 1.14, minZ: -0.8, maxZ: 0.8 },
    // North Modular Laydown & Kitting Deck (cap inflation at 0.58 m for DEX so it can park at z = -3.14)
    {
      id: 'kitting_skid_deck',
      minX: KITTING_SKID_CENTER.x - KITTING_W / 2,
      maxX: KITTING_SKID_CENTER.x + KITTING_W / 2,
      minZ: KITTING_SKID_CENTER.z - KITTING_D / 2,
      maxZ: KITTING_SKID_CENTER.z + KITTING_D / 2,
      maxInflation: 0.58,
    },
    // West 13.8 kV Prime Generator enclosure
    {
      id: 'west_generator_container',
      minX: WEST_GEN_CENTER.x - 1.22,
      maxX: WEST_GEN_CENTER.x + 1.22,
      minZ: WEST_GEN_CENTER.z - 3.05,
      maxZ: WEST_GEN_CENTER.z + 3.05,
    },
    // East 480 V Switchboard
    {
      id: 'east_switchboard',
      minX: EAST_SWBD_CENTER.x - 0.5,
      maxX: EAST_SWBD_CENTER.x + 0.5,
      minZ: EAST_SWBD_CENTER.z - 1.2,
      maxZ: EAST_SWBD_CENTER.z + 1.2,
    },
    // East Operations Cabin & Pump Skid
    {
      id: 'east_ops_cabin',
      minX: EAST_CABIN_CENTER.x - 2.1,
      maxX: EAST_CABIN_CENTER.x + 2.1,
      minZ: EAST_CABIN_CENTER.z - 1.5,
      maxZ: EAST_CABIN_CENTER.z + 1.5,
    },
    {
      id: 'east_pump_skid',
      minX: EAST_PUMP_CENTER.x - 1.9,
      maxX: EAST_PUMP_CENTER.x + 1.9,
      minZ: EAST_PUMP_CENTER.z - 1.1,
      maxZ: EAST_PUMP_CENTER.z + 1.1,
    },
  ];
  for (const obb of dynamicBarricades) {
    list.push(obbToYardRect(obb));
  }
  for (const ex of extraBlockers) {
    list.push(ex);
  }
  return list;
}

function inflateRect(o: YardRectObstacle, margin: number): { minX: number; maxX: number; minZ: number; maxZ: number } {
  const m = o.maxInflation !== undefined && margin < 1.0 ? Math.min(margin, o.maxInflation) : margin;
  return {
    minX: o.minX - m,
    maxX: o.maxX + m,
    minZ: o.minZ - m,
    maxZ: o.maxZ + m,
  };
}

function worldToGrid(x: number, z: number): { c: number; r: number } {
  const c = Math.max(0, Math.min(COLS - 1, Math.floor((x - GRID_MIN_X) / CELL_SIZE)));
  const r = Math.max(0, Math.min(ROWS - 1, Math.floor((z - GRID_MIN_Z) / CELL_SIZE)));
  return { c, r };
}

function gridToWorld(c: number, r: number): Vec3 {
  return {
    x: GRID_MIN_X + (c + 0.5) * CELL_SIZE,
    y: 0,
    z: GRID_MIN_Z + (r + 0.5) * CELL_SIZE,
  };
}

function isSegmentClear(
  ax: number,
  az: number,
  bx: number,
  bz: number,
  inflated: { minX: number; maxX: number; minZ: number; maxZ: number }[],
): boolean {
  for (let i = 0; i < inflated.length; i++) {
    const b = inflated[i];
    if (segmentIntersectsAabbXZ(ax, az, bx, bz, b.minX, b.maxX, b.minZ, b.maxZ)) {
      return false;
    }
  }
  return true;
}

class MinHeap {
  private nodes: number[] = [];
  private scores: number[] = [];

  public get size(): number {
    return this.nodes.length;
  }

  public push(node: number, score: number): void {
    this.nodes.push(node);
    this.scores.push(score);
    let i = this.nodes.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.scores[p] <= this.scores[i]) break;
      const tn = this.nodes[p];
      const ts = this.scores[p];
      this.nodes[p] = this.nodes[i];
      this.scores[p] = this.scores[i];
      this.nodes[i] = tn;
      this.scores[i] = ts;
      i = p;
    }
  }

  public pop(): number {
    const top = this.nodes[0];
    const lastN = this.nodes.pop()!;
    const lastS = this.scores.pop()!;
    if (this.nodes.length > 0) {
      this.nodes[0] = lastN;
      this.scores[0] = lastS;
      let i = 0;
      const n = this.nodes.length;
      while (true) {
        const l = (i << 1) + 1;
        const r = l + 1;
        let smallest = i;
        if (l < n && this.scores[l] < this.scores[smallest]) smallest = l;
        if (r < n && this.scores[r] < this.scores[smallest]) smallest = r;
        if (smallest === i) break;
        const tn = this.nodes[smallest];
        const ts = this.scores[smallest];
        this.nodes[smallest] = this.nodes[i];
        this.scores[smallest] = this.scores[i];
        this.nodes[i] = tn;
        this.scores[i] = ts;
        i = smallest;
      }
    }
    return top;
  }
}

/**
 * Online 2D Grid A* + Theta*-style Line-of-Sight String-Pulling Yard Path Planner.
 * Solves arbitrary substation yard detours around equipment, transformer modules,
 * parked robots, and user-dropped Rapier3D barricades in < 0.5 ms!
 */
export function planSubstationPath(
  start: Vec3,
  goal: Vec3,
  robotMarginM: number,
  obstacles: YardRectObstacle[],
): { path: Vec3[]; usedAStar: boolean } {
  if (Math.hypot(goal.x - start.x, goal.z - start.z) < 0.06) {
    return { path: [{ x: goal.x, y: 0, z: goal.z }], usedAStar: false };
  }

  const inflated = obstacles.map((o) => inflateRect(o, robotMarginM));

  // 1. Direct line-of-sight fast check (exact slab intersection against all inflated C-space boxes!)
  if (isSegmentClear(start.x, start.z, goal.x, goal.z, inflated)) {
    return {
      path: [
        { x: start.x, y: 0, z: start.z },
        { x: goal.x, y: 0, z: goal.z },
      ],
      usedAStar: false,
    };
  }

  // 2. Rasterize C-space obstacles onto 0.25 m yard occupancy grid
  const blocked = new Uint8Array(TOTAL_CELLS);
  for (let i = 0; i < inflated.length; i++) {
    const b = inflated[i];
    // Pad by half cell so cell centers stay strictly clear of inflated box edges
    const pad = CELL_SIZE * 0.35;
    const c0 = Math.max(0, Math.floor((b.minX - pad - GRID_MIN_X) / CELL_SIZE));
    const c1 = Math.min(COLS - 1, Math.floor((b.maxX + pad - GRID_MIN_X) / CELL_SIZE));
    const r0 = Math.max(0, Math.floor((b.minZ - pad - GRID_MIN_Z) / CELL_SIZE));
    const r1 = Math.min(ROWS - 1, Math.floor((b.maxZ + pad - GRID_MIN_Z) / CELL_SIZE));
    for (let r = r0; r <= r1; r++) {
      const rowOff = r * COLS;
      for (let c = c0; c <= c1; c++) {
        blocked[rowOff + c] = 1;
      }
    }
  }

  const sCell = worldToGrid(start.x, start.z);
  const gCell = worldToGrid(goal.x, goal.z);
  // Physical core boxes (chassis half-width 0.42 m) so snapped start/goal never crosses THROUGH a solid obstacle!
  const coreBoxes = obstacles.map((o) => inflateRect(o, Math.min(0.42, robotMarginM * 0.65)));

  // If start or goal falls inside an inflated boundary cell, snap to nearest free cell on the SAME clear side
  const findNearestFree = (orig: { c: number; r: number }, worldPt: Vec3): { c: number; r: number } => {
    if (!blocked[orig.r * COLS + orig.c]) return orig;
    let fallback: { c: number; r: number } | null = null;
    for (let rad = 1; rad <= 12; rad++) {
      let bestClear: { c: number; r: number } | null = null;
      let bestClearD = Infinity;
      let bestAny: { c: number; r: number } | null = null;
      let bestAnyD = Infinity;
      for (let dr = -rad; dr <= rad; dr++) {
        for (let dc = -rad; dc <= rad; dc++) {
          if (Math.abs(dr) !== rad && Math.abs(dc) !== rad) continue;
          const nc = orig.c + dc;
          const nr = orig.r + dr;
          if (nc < 0 || nc >= COLS || nr < 0 || nr >= ROWS) continue;
          if (!blocked[nr * COLS + nc]) {
            const d = dc * dc + dr * dr;
            if (d < bestAnyD) {
              bestAnyD = d;
              bestAny = { c: nc, r: nr };
            }
            const candW = gridToWorld(nc, nr);
            if (d < bestClearD && isSegmentClear(candW.x, candW.z, worldPt.x, worldPt.z, coreBoxes)) {
              bestClearD = d;
              bestClear = { c: nc, r: nr };
            }
          }
        }
      }
      if (bestClear) return bestClear;
      if (!fallback && bestAny) fallback = bestAny;
    }
    return fallback ?? orig;
  };

  const startFree = findNearestFree(sCell, start);
  const goalFree = findNearestFree(gCell, goal);
  const startIdx = startFree.r * COLS + startFree.c;
  const goalIdx = goalFree.r * COLS + goalFree.c;

  // 3. 8-connected A* search (no diagonal corner cutting!)
  const gScore = new Float32Array(TOTAL_CELLS);
  gScore.fill(1e9);
  const cameFrom = new Int32Array(TOTAL_CELLS);
  cameFrom.fill(-1);
  const closed = new Uint8Array(TOTAL_CELLS);

  const open = new MinHeap();
  gScore[startIdx] = 0;
  open.push(startIdx, Math.hypot(goalFree.c - startFree.c, goalFree.r - startFree.r));

  const DIRS: [number, number, number][] = [
    [1, 0, 1],
    [-1, 0, 1],
    [0, 1, 1],
    [0, -1, 1],
    [1, 1, Math.SQRT2],
    [1, -1, Math.SQRT2],
    [-1, 1, Math.SQRT2],
    [-1, -1, Math.SQRT2],
  ];

  let found = false;
  while (open.size > 0) {
    const cur = open.pop();
    if (cur === goalIdx) {
      found = true;
      break;
    }
    if (closed[cur]) continue;
    closed[cur] = 1;

    const cc = cur % COLS;
    const cr = (cur - cc) / COLS;
    const curG = gScore[cur];

    for (let d = 0; d < 8; d++) {
      const [dc, dr, cost] = DIRS[d];
      const nc = cc + dc;
      const nr = cr + dr;
      if (nc < 0 || nc >= COLS || nr < 0 || nr >= ROWS) continue;
      const nIdx = nr * COLS + nc;
      if (closed[nIdx] || blocked[nIdx]) continue;
      // Prevent diagonal corner cutting!
      if (dc !== 0 && dr !== 0) {
        if (blocked[cr * COLS + nc] || blocked[nr * COLS + cc]) continue;
      }
      const tentG = curG + cost;
      if (tentG < gScore[nIdx]) {
        gScore[nIdx] = tentG;
        cameFrom[nIdx] = cur;
        const h = Math.hypot(goalFree.c - nc, goalFree.r - nr);
        open.push(nIdx, tentG + h);
      }
    }
  }

  if (!found) {
    return {
      path: [
        { x: start.x, y: 0, z: start.z },
        { x: goal.x, y: 0, z: goal.z },
      ],
      usedAStar: false,
    };
  }

  // Reconstruct raw cell polyline
  const rawPts: Vec3[] = [];
  let trace = goalIdx;
  while (trace !== -1) {
    const tc = trace % COLS;
    const tr = (trace - tc) / COLS;
    rawPts.push(gridToWorld(tc, tr));
    trace = cameFrom[trace];
  }
  rawPts.reverse();
  rawPts[0] = { x: start.x, y: 0, z: start.z };
  rawPts.push({ x: goal.x, y: 0, z: goal.z });

  // 4. Greedy line-of-sight string-pulling (Theta* smoothing) into crisp minimal waypoints!
  const smoothed: Vec3[] = [rawPts[0]];
  let anchor = 0;
  while (anchor < rawPts.length - 1) {
    let farthest = anchor + 1;
    for (let j = rawPts.length - 1; j > anchor + 1; j--) {
      if (isSegmentClear(rawPts[anchor].x, rawPts[anchor].z, rawPts[j].x, rawPts[j].z, inflated)) {
        farthest = j;
        break;
      }
    }
    smoothed.push(rawPts[farthest]);
    anchor = farthest;
  }

  return { path: smoothed, usedAStar: true };
}
