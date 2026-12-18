"""Load an exported colonize moonbase snapshot into Astera-org/warpcraft-engine.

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
