#!/usr/bin/env python3
"""Generate the v9 visual-grasp shelf collision scene from the frozen manifest.

The Stage-5 visual grasp chain (:mod:`openflex_roboos_bridge.visual_grasp_scene`)
loads static shelf collision geometry from a YAML whose ``frame_id`` equals the
MoveIt planning frame.  This script derives that YAML from the *frozen* E1 scene
geometry so the visual chain and the E1 experiment cannot drift apart.

It does not modify the frozen manifest, does not read any simulator object pose
and produces no result; it only rewrites frozen box geometry into the shelf-scene
schema.

Box convention mirrors ``run_l1_e1_moveit_batch``/``diagnose_l1_e1_scene_effect``:
boards are placed with their *top* z at ``board_top_z_m`` (so the box centre is
at that same value, as in the E1 runner).  The frozen manifest labels the scene
``map``; that frame is emitted verbatim.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Mapping

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_FROZEN = (
    ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config"
    / "l1_e1_scene_target_frozen.yaml"
)


def shelf_boxes(frozen: Mapping) -> list:
    shelf = frozen["scene_geometry"]["shelf"]
    center_x = float(shelf["center_x_m"])
    center_y = float(shelf["center_y_m"])
    boxes = []

    back = shelf["back_panel"]
    boxes.append({
        "id": "v9_shelf_back",
        "shape": "box",
        "dimensions": [float(v) for v in back["dimensions_m"]],
        "position": [float(v) for v in back["center_m"]],
        "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        "group": "shelf_shell",
    })

    board_dims = [float(v) for v in shelf["boards"]["dimensions_m"]]
    for index, top_z in enumerate(shelf["board_top_z_m"]):
        boxes.append({
            "id": f"v9_shelf_board_{index}",
            "shape": "box",
            "dimensions": list(board_dims),
            "position": [center_x, center_y, float(top_z)],
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
            "group": "shelf_boards",
        })

    wall_dims = [float(v) for v in shelf["side_walls"]["dimensions_m"]]
    for index, wall_x in enumerate(shelf["side_walls"]["center_x_m"]):
        boxes.append({
            "id": f"v9_shelf_side_{index}",
            "shape": "box",
            "dimensions": list(wall_dims),
            "position": [float(wall_x), center_y, 0.825],
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
            "group": "shelf_shell",
        })
    return boxes


def build_document(frozen: Mapping) -> dict:
    frame_id = str(frozen.get("frame_id", "")).strip()
    if not frame_id:
        raise SystemExit("frozen manifest does not declare a frame_id")
    return {
        "calibrated": False,
        "frame_id": frame_id,
        "provenance": (
            "derived from l1_e1_scene_target_frozen.yaml scene_geometry; "
            "digital scene only, not physical shelf calibration"
        ),
        "source_geometry_sha256": frozen["scene_geometry"].get("geometry_sha256"),
        "collision_objects": shelf_boxes(frozen),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frozen-manifest", type=Path, default=DEFAULT_FROZEN)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    frozen = yaml.safe_load(args.frozen_manifest.read_text(encoding="utf-8"))
    document = build_document(frozen)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        yaml.safe_dump(document, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"wrote {args.output} ({len(document['collision_objects'])} boxes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
