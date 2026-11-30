#!/usr/bin/env python3
"""Audit the frozen v9 E1 scene, target, budget and reset-state manifest."""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
EXPECTED = set(itertools.product(("low", "middle", "high"), ("near", "middle", "far"),
                                 ("left", "right"), ("none", "adjacent")))


def canonical_hash(value: Any) -> str:
    return hashlib.sha256(json.dumps(value, ensure_ascii=False, sort_keys=True,
                                     separators=(",", ":")).encode()).hexdigest()


def _forbidden(value: Any) -> bool:
    if isinstance(value, dict):
        for key, child in value.items():
            name = str(key).lower()
            if name in {"object_id", "mujoco_object_id", "ground_truth_pose", "oracle"}:
                return True
            if "oracle" in name or "mujoco_object_id" in name or _forbidden(child):
                return True
    elif isinstance(value, list):
        return any(_forbidden(item) for item in value)
    return False


def audit(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if data.get("status") != "frozen" or data.get("formal_execution_allowed") is not True:
        raise ValueError("manifest is not formally frozen")
    if _forbidden(data):
        raise ValueError("frozen manifest contains forbidden identity/oracle fields")
    geometry = data["scene_geometry"]
    shelf = geometry["shelf"]
    payload = {"frame_id": data["frame_id"], "shelf": shelf,
               "delivery_table": geometry["delivery_table"],
               "shelf_group": geometry["shelf_group"]}
    if canonical_hash(payload) != geometry["geometry_sha256"]:
        raise ValueError("v9 geometry hash mismatch")
    coords = data["target_rule"]["category_coordinates_m"]
    rows = data["conditions"]
    keys = {(row["height"], row["depth"], row["side"], row["obstacle"]) for row in rows}
    if len(rows) != 36 or keys != EXPECTED:
        raise ValueError("frozen E1 conditions do not cover exactly 36 categories")
    for row in rows:
        expected = [coords["target_side"][row["side"]], coords["target_depth"][row["depth"]],
                    coords["target_height"][row["height"]]]
        if row["target_position_m"] != expected:
            raise ValueError("condition target does not match v9 category mapping")
        x, y, z = expected
        if not (shelf["center_x_m"] - shelf["half_width_x_m"] + 0.02 <= x <=
                shelf["center_x_m"] + shelf["half_width_x_m"] - 0.02):
            raise ValueError("target x outside v9 shelf envelope")
        if not (shelf["back_clear_boundary_y_m"] + 0.02 <= y <= shelf["front_y_m"] - 0.02):
            raise ValueError("target y outside v9 shelf envelope")
        if not all(math.isfinite(float(v)) for v in expected):
            raise ValueError("target contains non-finite value")
    initial = data["initial_state"]
    state = initial["robot_state"]
    if initial["status"] != "frozen" or not initial["source"] or not state["velocities_all_zero"]:
        raise ValueError("initial state is not frozen and settled")
    if len(state["joint_positions"]) != 29:
        raise ValueError("frozen RobotState must contain 29 physical joints")
    state_payload = {"frame_id": state["frame_id"],
                     "base_planar_joint": state["base_planar_joint"],
                     "joint_positions": state["joint_positions"],
                     "velocities_all_zero": state["velocities_all_zero"]}
    if canonical_hash(state_payload) != state["state_sha256"] or initial["sha256"] != state["state_sha256"]:
        raise ValueError("frozen RobotState hash mismatch")
    contract = data["common_execution_contract"]
    if contract["budget"] != {"wall_time_sec": 5.0, "planning_attempts": 1, "max_path_points": 1000}:
        raise ValueError("unexpected E1 budget")
    if contract["success_gate"]["execution"] != "forbidden":
        raise ValueError("E1 execution must remain forbidden")
    return {"scope": "FROZEN_L1_E1_MANIFEST_AUDIT", "status": "PASS", "conditions": len(rows),
            "methods": contract["methods"], "robot_state_sha256": state["state_sha256"],
            "geometry_sha256": geometry["geometry_sha256"], "formal_execution_allowed": True}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(audit(args.manifest.resolve()), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
