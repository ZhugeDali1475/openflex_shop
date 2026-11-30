#!/usr/bin/env python3
"""Rewrite the L1 E1 draft around the final v9 thesis_shelf geometry."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def canonical_hash(value):
    return hashlib.sha256(json.dumps(value, ensure_ascii=False, sort_keys=True,
                                     separators=(",", ":")).encode()).hexdigest()


def migrate(input_path: Path, output_path: Path) -> None:
    data = yaml.safe_load(input_path.read_text(encoding="utf-8")) or {}
    geometry = {
        "source_files": [
            "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_v9_scene.yaml",
            "local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml",
        ],
        "calibrated": False,
        "shelf_group": "thesis_shelf",
        "shelf": {
            "center_x_m": 1.10,
            "center_y_m": 1.18,
            "half_width_x_m": 0.405,
            "front_y_m": 2.11,
            "back_clear_boundary_y_m": 0.25,
            "board_top_z_m": [0.06, 0.86, 1.66],
            "back_panel": {
                "dimensions_m": [0.005, 1.86, 1.65],
                "center_m": [1.10, 1.18, 0.825],
            },
            "boards": {"dimensions_m": [0.805, 1.86, 0.02]},
            "side_walls": {
                "dimensions_m": [0.005, 1.86, 1.65],
                "center_x_m": [0.695, 1.505],
            },
        },
        "delivery_table": {
            "center_m": [2.4, 3.6, 0.75],
            "top_dimensions_m": [1.2, 0.8, 0.03],
        },
    }
    geometry_payload = {
        "frame_id": data["frame_id"],
        "shelf": geometry["shelf"],
        "delivery_table": geometry["delivery_table"],
        "shelf_group": geometry["shelf_group"],
    }
    geometry["geometry_sha256"] = canonical_hash(geometry_payload)
    data["scene_geometry"] = geometry
    data["target_rule"]["category_coordinates_m"] = {
        "target_depth": {"near": 2.01, "middle": 1.78, "far": 1.55},
        "target_height": {"low": 0.16, "middle": 0.96, "high": 1.76},
        "target_side": {"left": 1.35, "right": 0.85},
    }
    data["obstacle_rule"]["adjacent"][0]["center_offset_from_target_m"] = [0.0, 0.04, 0.0]
    for row in data["conditions"]:
        row["target_position_m"] = [
            data["target_rule"]["category_coordinates_m"]["target_side"][row["side"]],
            data["target_rule"]["category_coordinates_m"]["target_depth"][row["depth"]],
            data["target_rule"]["category_coordinates_m"]["target_height"][row["height"]],
        ]
    output_path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
    print(json.dumps({"result": "PASS", "geometry_sha256": geometry["geometry_sha256"],
                      "conditions": len(data["conditions"])}, ensure_ascii=False))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    migrate(args.input.resolve(), args.output.resolve())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
