#!/usr/bin/env python3
"""Generate standard rectangular fenced arena occupancy map + calibration bundle.

Outputs (compatible with Arena.load & validate_map_revision):
  - map.pgm       (binary P5 occupancy grid, free=254, wall=0)
  - map.yaml      (Nav2 map_server metadata)
  - arena.yaml    (schema_version: 1 arena boundary & starts)
  - manifest.json (complete alohamini2edu map revision with SHA-256 checksums)
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml


def generate_arena_map(
    out_dir: Path,
    *,
    width: float = 3.0,
    height: float = 3.0,
    resolution: float = 0.025,
    wall_cells: int = 2,
    start_inset: float = 0.75,
) -> Path:
    if width <= 1.0 or height <= 1.0:
        raise ValueError(f"Arena dimensions must exceed 1.0m: {width}x{height}")
    if resolution <= 0.0 or wall_cells < 1:
        raise ValueError("resolution must be > 0 and wall_cells >= 1")
    if not (0.48 <= start_inset < width / 2.0):
        raise ValueError(f"start_inset={start_inset} must lie in [0.48, {width / 2.0})")

    out_dir.mkdir(parents=True, exist_ok=True)
    nx = int(round(width / resolution))
    ny = int(round(height / resolution))
    w = nx + 2 * wall_cells
    h = ny + 2 * wall_cells

    grid = np.zeros((h, w), dtype=np.uint8)
    grid[wall_cells : wall_cells + ny, wall_cells : wall_cells + nx] = 254

    header = f"P5\n{w} {h}\n255\n".encode("ascii")
    pgm_bytes = header + grid.tobytes()
    pgm_path = out_dir / "map.pgm"
    pgm_path.write_bytes(pgm_bytes)

    origin_x = round(-wall_cells * resolution, 6)
    origin_y = round(-wall_cells * resolution, 6)
    map_cfg = {
        "image": "map.pgm",
        "mode": "trinary",
        "resolution": float(resolution),
        "origin": [origin_x, origin_y, 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
    }
    map_yaml_bytes = yaml.safe_dump(map_cfg, sort_keys=False, allow_unicode=True).encode("utf-8")
    map_yaml_path = out_dir / "map.yaml"
    map_yaml_path.write_bytes(map_yaml_bytes)

    arena_cfg = {
        "schema_version": 1,
        "map_origin": [0.0, 0.0, 0.0],
        "size": [round(float(width), 4), round(float(height), 4)],
        "obstacles": [],
        "starts": {
            "sword_a": [round(float(start_inset), 4), round(float(height) / 2.0, 4), 0.0],
            "shield_b": [round(float(width - start_inset), 4), round(float(height) / 2.0, 4), 3.14159],
        },
    }
    arena_yaml_path = out_dir / "arena.yaml"
    arena_yaml_path.write_text(yaml.safe_dump(arena_cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")

    manifest = {
        "schema_version": 1,
        "name": f"arena_{width:g}x{height:g}_empty",
        "revision": f"synthetic-{width:g}x{height:g}",
        "status": "complete",
        "robot_model": "alohamini2edu",
        "model_asset_revision": 9,
        "created_at": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "grid": "map.yaml",
        "pose_graph": None,
        "metadata": {
            "map_frame": "map",
            "odom_frame": "odom",
            "base_frame": "base_link",
            "generator": "scripts/onboard/generate_arena_map.py",
        },
        "files": {
            "map.yaml": hashlib.sha256(map_yaml_bytes).hexdigest(),
            "map.pgm": hashlib.sha256(pgm_bytes).hexdigest(),
        },
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return out_dir


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--width", type=float, default=3.0)
    parser.add_argument("--height", type=float, default=3.0)
    parser.add_argument("--resolution", type=float, default=0.025)
    parser.add_argument("--wall-cells", type=int, default=2)
    parser.add_argument("--start-inset", type=float, default=0.75)
    args = parser.parse_args()
    out = generate_arena_map(
        args.out_dir,
        width=args.width,
        height=args.height,
        resolution=args.resolution,
        wall_cells=args.wall_cells,
        start_inset=args.start_inset,
    )
    print(f"Generated arena map at {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
