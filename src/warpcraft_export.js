// WarpCraft-compatible world exporter:
// Outputs:
//   1. JSON snapshot with dense [X, Y, Z] voxel grid (mapped to WarpCraft's Z-up convention),
//      MaterialTables color/emissive specs, SpawnPose, and RenderActors agent poses.
//   2. Multi-layer ASCII floorplan slices compatible with warpcraft/engine/ascii_layout.py.
//   3. Ready-to-run Python loader script targeting Astera-org/warpcraft-engine (warpcraft.api).

import { WORLD_W, WORLD_H, WORLD_D, BLOCK_META, idx3 } from './constants.js';

export function exportWarpCraftPayload(sim) {
  // WarpCraft uses [X, Y_horizontal, Z_vertical] (Z-up) for SourceWorld dense voxel grids!
  // Map our [x, y_up, z_horiz] -> WarpCraft [x, z_horiz, y_up] cleanly.
  const shape = [WORLD_W, WORLD_D, WORLD_H];
  const voxelsZUp = new Array(WORLD_W * WORLD_D * WORLD_H);
  for (let x = 0; x < WORLD_W; x++) {
    for (let z = 0; z < WORLD_D; z++) {
      for (let y = 0; y < WORLD_H; y++) {
        // C-order [x, z, y]
        voxelsZUp[(x * WORLD_D + z) * WORLD_H + y] = sim.voxels[idx3(x, y, z)];
      }
    }
  }

  const materials = {};
  for (const [id, meta] of Object.entries(BLOCK_META)) {
    materials[id] = {
      id: Number(id),
      name: meta.name,
      ascii: meta.ascii,
      solid: meta.solid,
      opaque: meta.opaque,
      airtight: meta.airtight,
      rgb: meta.color,
      emissive: meta.emissive,
    };
  }

  const actors = sim.agents.map((a) => ({
    id: a.id,
    role: a.role,
    state: a.state,
    // WarpCraft Z-up global block coordinates [x, y_horiz, z_up]
    position: [Number(a.x.toFixed(2)), Number(a.z.toFixed(2)), Number(a.y.toFixed(2))],
    yaw: Number(a.yaw.toFixed(3)),
  }));

  return {
    format: 'warpcraft-colonize-v1',
    coordinate_convention: 'X_east, Y_south, Z_up (WarpCraft SourceWorld compatible)',
    seed: sim.seed,
    tick: sim.tick,
    shape,
    spawn_pose: {
      position: [24.5, 23.5, 3.0], // Central Lobby walkable center
      yaw: 0.0,
      pitch: 0.0,
    },
    cameras: {
      overview_cutaway: { eye: [24.0, 46.0, 20.0], yaw: 3.14159, pitch: -0.62 },
      lobby_fpv: { eye: [24.5, 27.5, 4.2], yaw: 3.14159, pitch: -0.08 },
      mechanics_power: { eye: [31.0, 20.5, 4.2], yaw: 1.5708, pitch: -0.05 },
    },
    materials,
    actors,
    verification: sim.systemsSummary ? sim.systemsSummary.ready : null,
    voxels_rle: encodeRLE(voxelsZUp),
  };
}

function encodeRLE(arr) {
  const out = [];
  if (arr.length === 0) return out;
  let cur = arr[0];
  let run = 1;
  for (let i = 1; i < arr.length; i++) {
    if (arr[i] === cur) {
      run++;
    } else {
      out.push([cur, run]);
      cur = arr[i];
      run = 1;
    }
  }
  out.push([cur, run]);
  return out;
}

export function exportAsciiSlices(sim, layers = [2, 3, 5, 10]) {
  const chunks = [];
  const layerLabels = {
    2: 'Y=2 Sub-floor Foundation & Plumbing Pipes (p)',
    3: 'Y=3 Main Base Floor (Airlock A, Doors D, Generators G, Waste U, Scrubbers X, Bunks H, Bath T, Kitchen K, Storage M, Lab Q)',
    5: 'Y=5 Ceiling Slab, Electrical Conduits (C) & Ceiling Lights (*)',
    10: 'Y=10 Lunar Surface Regolith, Craters, Ore (O), Ice (I), Ramp (R), Lander Pad',
  };
  for (const y of layers) {
    chunks.push(`=== ${layerLabels[y] || `Y=${y}`} ===`);
    for (let z = 0; z < WORLD_D; z++) {
      let row = '';
      for (let x = 0; x < WORLD_W; x++) {
        const b = sim.voxels[idx3(x, y, z)];
        row += BLOCK_META[b]?.ascii ?? '?';
      }
      chunks.push(row);
    }
    chunks.push('');
  }
  return chunks.join('\n');
}

export function generateWarpCraftPythonLoader() {
  return `"""Load an exported colonize moonbase snapshot into Astera-org/warpcraft-engine.

Usage (requires warpcraft >= 0.2.0 and Python >= 3.13):
    uv run python exports/load_in_warpcraft.py exports/moonbase_warpcraft.json --exec-mode 0
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import numpy as np


def decode_rle(rle: list[list[int]], shape: tuple[int, int, int]) -> np.ndarray:
    flat = np.empty(int(np.prod(shape)), dtype=np.uint8)
    offset = 0
    for val, count in rle:
        flat[offset : offset + count] = val
        offset += count
    return flat.reshape(shape)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--exec-mode", type=int, default=0, help="0=CPU, 1=CUDA")
    parser.add_argument("--out", type=Path, default=Path("moonbase_warpcraft_fpv.png"))
    args = parser.parse_args()

    payload = json.loads(args.snapshot.read_text())
    voxels = decode_rle(payload["voxels_rle"], tuple(payload["shape"]))
    print(f"Decoded moonbase voxel grid {voxels.shape} (seed={payload['seed']}, tick={payload['tick']})")

    import torch
    from PIL import Image
    from warpcraft.api import SourceWorld, SpawnPose, WorldOptions, create_world

    spawn = payload["spawn_pose"]
    source = SourceWorld(
        voxels=voxels,
        spawn_pose=SpawnPose(
            position=tuple(spawn["position"]),
            yaw=float(spawn["yaw"]),
            pitch=float(spawn["pitch"]),
        ),
    )
    world = create_world(
        source,
        options=WorldOptions(num_worlds=1, exec_mode=args.exec_mode, render_width=256, render_height=256),
    )
    world.render()
    frame = world.frame.rgba[0].cpu().numpy()
    Image.fromarray(frame).save(args.out)
    print(f"Rendered WarpCraft frame -> {args.out}")


if __name__ == "__main__":
    main()
`;
}
