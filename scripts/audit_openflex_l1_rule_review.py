#!/usr/bin/env python3
"""Static review of the draft E1 target, obstacle and success rules.

This is a fail-closed review aid, not an approval or a frozen manifest.  It
checks arithmetic and source-geometry consistency and reports any geometry
that still requires methodological review.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_supplement.yaml"
DEFAULT_SOURCE = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_v9_scene.yaml"


def _canonical_hash(value: Any) -> str:
    payload = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def _bounds(center: float, size: float) -> tuple[float, float]:
    half = size / 2.0
    return center - half, center + half


def review(manifest_path: Path = DEFAULT_MANIFEST, source_path: Path = DEFAULT_SOURCE) -> dict[str, Any]:
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8")) or {}
    source = yaml.safe_load(source_path.read_text(encoding="utf-8")) or {}
    shelf = manifest["scene_geometry"]["shelf"]
    rule = manifest["obstacle_rule"]["adjacent"][0]
    target_rule = manifest["target_rule"]
    findings: list[dict[str, Any]] = []

    def finding(code: str, severity: str, message: str, **details: Any) -> None:
        findings.append({"code": code, "severity": severity, "message": message, **details})

    quaternion = target_rule["orientation_xyzw"]
    qnorm = math.sqrt(sum(float(value) ** 2 for value in quaternion))
    if abs(qnorm - 1.0) > 1e-9:
        finding("target_orientation_not_unit", "blocking", "target orientation is not a unit quaternion", norm=qnorm)

    heights = target_rule["category_coordinates_m"]["target_height"]
    boards = shelf["board_top_z_m"]
    for name, value, board in zip(("low", "middle", "high"), heights.values(), boards):
        if abs(float(value) - float(board) - 0.10) > 1e-9:
            finding("target_height_offset_mismatch", "blocking", "target height is not 0.10 m above its shelf board",
                    height=name, target=value, board_top=board)

    min_target_y = shelf["back_clear_boundary_y_m"] + target_rule["safe_clearance_m"]
    max_target_y = shelf["front_y_m"] - target_rule["safe_clearance_m"]
    min_target_x = shelf["center_x_m"] - shelf["half_width_x_m"] + target_rule["safe_clearance_m"]
    max_target_x = shelf["center_x_m"] + shelf["half_width_x_m"] - target_rule["safe_clearance_m"]
    for row in manifest["conditions"]:
        x, y, z = (float(value) for value in row["target_position_m"])
        if not (min_target_y <= y <= max_target_y):
            finding("target_y_out_of_bounds", "blocking", "target violates front/back clearance", condition=row, min_y=min_target_y, max_y=max_target_y)
        if not (min_target_x <= x <= max_target_x):
            finding("target_x_out_of_bounds", "blocking", "target violates lateral clearance", condition=row, min_x=min_target_x, max_x=max_target_x)
        if row["obstacle"] != "adjacent":
            continue
        offset = rule["center_offset_from_target_m"]
        obstacle_center = (x + float(offset[0]), y + float(offset[1]), z + float(offset[2]))
        dimensions = tuple(float(value) for value in rule["dimensions_m"])
        obstacle_x = _bounds(obstacle_center[0], dimensions[0])
        obstacle_y = _bounds(obstacle_center[1], dimensions[1])
        back_panel = shelf["back_panel"]
        back_x = _bounds(float(back_panel["center_m"][0]), float(back_panel["dimensions_m"][0]))
        back_y = _bounds(float(back_panel["center_m"][1]), float(back_panel["dimensions_m"][1]))
        overlaps_back = obstacle_x[1] > back_x[0] and obstacle_x[0] < back_x[1] and obstacle_y[1] > back_y[0] and obstacle_y[0] < back_y[1]
        if overlaps_back:
            finding("adjacent_obstacle_overlaps_back_panel", "blocking",
                    "adjacent obstacle box overlaps the digital shelf back panel",
                    condition={key: row[key] for key in ("height", "depth", "side", "obstacle")},
                    obstacle_x=list(obstacle_x), back_panel_x=list(back_x), overlap_m=min(obstacle_x[1], back_x[1]) - max(obstacle_x[0], back_x[0]))
        if (obstacle_center[0] - dimensions[0] / 2.0 < min_target_x or
                obstacle_center[0] + dimensions[0] / 2.0 > max_target_x or
                obstacle_center[1] - dimensions[1] / 2.0 < min_target_y or
                obstacle_center[1] + dimensions[1] / 2.0 > max_target_y):
            finding("adjacent_obstacle_clearance", "blocking", "adjacent obstacle violates shelf envelope",
                    condition=row, center=obstacle_center)

    source_objects = {item["id"]: item for item in source.get("collision_objects", [])}
    expected_source = {
        "thesis_shelf_volume": ([0.805, 1.86, 1.65], [1.10, 1.18, 0.825]),
    }
    source_match = True
    for object_id, (dimensions, position) in expected_source.items():
        actual = source_objects.get(object_id)
        if actual is None or actual.get("dimensions") != dimensions or actual.get("position") != position:
            source_match = False
            finding("source_geometry_mismatch", "blocking", "supplement shelf geometry differs from source scene", object_id=object_id)

    success_gate = manifest["common_execution_contract"]["success_gate"]
    if success_gate.get("execution") != "forbidden":
        finding("execution_not_forbidden", "blocking", "success gate must forbid execution")
    if "collision-checked" not in success_gate.get("path", ""):
        finding("path_gate_missing_collision_check", "blocking", "path gate must require collision checking")

    blocking = [item for item in findings if item["severity"] == "blocking"]
    # Quantify non-binding remediation choices for the design review.  These
    # are deliberately reported rather than applied to the draft manifest.
    back_front_x = float(shelf["back_clear_boundary_y_m"])
    obstacle_half_x = float(rule["dimensions_m"][1]) / 2.0
    required_gap = float(target_rule["safe_clearance_m"])
    current_far_x = float(target_rule["category_coordinates_m"]["target_depth"]["far"])
    return {
        "scope": "DRAFT_L1_RULE_REVIEW_NOT_APPROVAL_NOT_RESULTS",
        "review_status": "blocked_pending_methodological_review" if blocking else "review_pending_manual_approval",
        "formal_execution_allowed": False,
        "can_freeze": False,
        "checked_at_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "manifest_sha256": hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
        "supplement_sha256": _canonical_hash(manifest),
        "source_scene_sha256": hashlib.sha256(source_path.read_bytes()).hexdigest(),
        "geometry_sha256": manifest["scene_geometry"]["geometry_sha256"],
        "checks": {
            "target_orientation_unit": not any(item["code"] == "target_orientation_not_unit" for item in findings),
            "target_height_offsets_consistent": not any(item["code"] == "target_height_offset_mismatch" for item in findings),
            "targets_within_safe_envelope": not any(item["code"].startswith("target_") and item["code"] != "target_orientation_not_unit" for item in findings),
            "source_geometry_matches_supplement": source_match,
            "success_gate_plan_only_and_collision_checked": not any(item["code"] in {"execution_not_forbidden", "path_gate_missing_collision_check"} for item in findings),
            "no_blocking_geometry_findings": not blocking,
        },
        "remediation_options": [
            {
                "name": "translate_adjacent_box_frontward",
                "change": "center_offset_from_target_m[0]",
                "current_m": float(rule["center_offset_from_target_m"][0]),
                "maximum_m_for_declared_clearance": max_target_y - required_gap - obstacle_half_x - current_far_x,
                "example_m": 0.04,
                "effect": "保留 0.08 m 障碍尺寸和 v9 far 目标坐标，沿货架深度方向保持在前表面内",
            },
            {
                "name": "shrink_adjacent_box_depth",
                "change": "dimensions_m[0]",
                "maximum_m_for_declared_clearance": 2.0 * (max_target_y - required_gap - current_far_x),
                "effect": "保持障碍中心不变，但改变已声明的 0.08 m 深度尺寸",
            },
            {
                "name": "move_far_target_forward",
                "change": "target_depth.far",
                "maximum_m_for_declared_clearance": max_target_y - required_gap - obstacle_half_x,
                "effect": "保持障碍规则不变，但改变 v9 far 类别目标坐标",
            },
        ],
        "findings": findings,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = review(args.manifest.resolve(), args.source.resolve())
    if args.output:
        output = args.output.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        result["output_path"] = str(output)
        with output.open("x", encoding="utf-8") as handle:
            handle.write(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
