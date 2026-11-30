#!/usr/bin/env python3
"""Audit the draft E1 numeric scene/target supplement without freezing it."""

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
DEFAULT_MANIFEST = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_supplement.yaml"
EXPECTED = set(itertools.product(
    ("low", "middle", "high"), ("near", "middle", "far"),
    ("left", "right"), ("none", "adjacent")))
FORBIDDEN = {"object_id", "mujoco_object_id", "ground_truth_pose", "oracle"}


def _canonical_hash(value: Any) -> str:
    payload = json.dumps(value, ensure_ascii=False, sort_keys=True,
                         separators=(",", ":"))
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def _has_forbidden(value: Any) -> bool:
    if isinstance(value, dict):
        for key, child in value.items():
            lowered = str(key).lower()
            if lowered in FORBIDDEN or "oracle" in lowered or "mujoco_object_id" in lowered:
                return True
            if _has_forbidden(child):
                return True
    elif isinstance(value, list):
        return any(_has_forbidden(child) for child in value)
    return False


def audit(path: Path = DEFAULT_MANIFEST) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if data.get("status") != "draft_not_frozen" or data.get("formal_execution_allowed") is not False:
        raise ValueError("supplement must remain draft_not_frozen and disable formal execution")
    if _has_forbidden(data):
        raise ValueError("supplement contains forbidden runtime/object identity fields")
    geometry = data.get("scene_geometry", {})
    if geometry.get("calibrated") is not False:
        raise ValueError("geometry must be explicitly marked digital-scene-only")
    shelf = geometry.get("shelf", {})
    geometry_payload = {
        "frame_id": data.get("frame_id"),
        "shelf": shelf,
        "delivery_table": geometry.get("delivery_table", {}),
        "shelf_group": geometry.get("shelf_group"),
    }
    if _canonical_hash(geometry_payload) != geometry.get("geometry_sha256"):
        raise ValueError("scene geometry hash does not match declared digital geometry")

    conditions = data.get("conditions", [])
    keys = [(row.get("height"), row.get("depth"), row.get("side"), row.get("obstacle"))
            for row in conditions]
    if len(keys) != 36 or set(keys) != EXPECTED or len(set(keys)) != len(keys):
        raise ValueError("conditions must cover each of the 36 E1 geometry categories exactly once")
    rule = data.get("target_rule", {})
    coords = rule.get("category_coordinates_m", {})
    for row in conditions:
        expected_xyz = [coords["target_side"][row["side"]],
                        coords["target_depth"][row["depth"]],
                        coords["target_height"][row["height"]]]
        xyz = row.get("target_position_m")
        if xyz != expected_xyz or len(xyz) != 3 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                for v in xyz):
            raise ValueError("condition target does not match finite category mapping")
        if not (shelf["back_clear_boundary_y_m"] + rule["safe_clearance_m"] <= xyz[1] <= shelf["front_y_m"] - rule["safe_clearance_m"]):
            raise ValueError("target violates shelf front/back clearance")
        if not (shelf["center_x_m"] - shelf["half_width_x_m"] + rule["safe_clearance_m"] <= xyz[0] <=
                shelf["center_x_m"] + shelf["half_width_x_m"] - rule["safe_clearance_m"]):
            raise ValueError("target violates shelf lateral clearance")

    initial = data.get("initial_state", {})
    unresolved = (initial.get("status") == "unresolved" and initial.get("source") is None
                  and initial.get("robot_state") is None and initial.get("sha256") is None)
    if not unresolved:
        raise ValueError("draft may not claim an unreviewed initial state is frozen")
    candidate = initial.get("candidate_reset_profile", {})
    if candidate.get("status") != "candidate_only_not_frozen":
        raise ValueError("reset profile must remain explicitly candidate-only")
    for key, relative in {
        "mujoco_yaml": "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/mujoco.yaml",
        "bridge_node": "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/openflex_thesis_mujoco/bridge_node.py",
        "moveit_initial_positions_yaml": "openflex_ws/src/openflex_integrated/openarmx_integrated_moveit_config/config/initial_positions.yaml",
    }.items():
        actual = hashlib.sha256((ROOT / relative).read_bytes()).hexdigest()
        if candidate.get("source_sha256", {}).get(key) != actual:
            raise ValueError(f"candidate reset source hash is stale: {key}")
    candidate_payload = {
        "base_planar_joint": candidate.get("base_planar_joint"),
        "joint_positions": candidate.get("joint_positions"),
        "velocities_all_zero": candidate.get("velocities_all_zero"),
    }
    joint_positions = candidate.get("joint_positions", {})
    expected_joint_names = {
        "fl_steering_joint", "fl_wheel_joint", "fr_steering_joint", "fr_wheel_joint",
        "bl_steering_joint", "bl_wheel_joint", "br_steering_joint", "br_wheel_joint",
        "lift_joint", *(f"openarmx_left_joint{i}" for i in range(1, 8)),
        "openarmx_left_finger_joint1", "openarmx_left_finger_joint2",
        *(f"openarmx_right_joint{i}" for i in range(1, 8)),
        "openarmx_right_finger_joint1", "openarmx_right_finger_joint2",
        "openarmx_head_pitch_joint", "openarmx_head_yaw_joint",
    }
    if set(joint_positions) != expected_joint_names or any(
            isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
            for value in joint_positions.values()):
        raise ValueError("candidate reset profile must cover all declared movable joints with finite values")
    if _canonical_hash(candidate_payload) != candidate.get("candidate_state_sha256"):
        raise ValueError("candidate reset state hash mismatch")
    methods = data["common_execution_contract"]["methods"]
    if len(methods) != 4 or len(set(methods)) != 4:
        raise ValueError("E1 supplement must name the four protocol methods exactly once")
    return {
        "scope": "DRAFT_SCENE_TARGET_SUPPLEMENT_AUDIT_NOT_FROZEN_NOT_RESULTS",
        "status": data["status"],
        "formal_execution_allowed": False,
        "conditions": len(conditions),
        "methods": methods,
        "initial_state_resolved": False,
        "geometry_sha256": geometry["geometry_sha256"],
        "candidate_state_sha256": candidate["candidate_state_sha256"],
        "supplement_sha256": _canonical_hash(data),
        "checks": {
            "draft_gate_closed": True,
            "digital_geometry_hash_stable": True,
            "all_36_conditions_unique": True,
            "targets_finite_and_in_shelf_envelope": True,
            "initial_state_explicitly_unresolved": True,
            "candidate_reset_profile_sources_and_hashes_valid": True,
            "no_forbidden_identity_fields": True,
            "four_methods_declared": True,
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    args = parser.parse_args()
    result = audit(args.manifest.resolve())
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
