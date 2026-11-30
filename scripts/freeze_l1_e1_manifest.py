#!/usr/bin/env python3
"""Freeze the reviewed E1 supplement with a measured deterministic reset state."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DRAFT = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_supplement.yaml"


def canonical_hash(value: Any) -> str:
    encoded = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


def freeze(draft_path: Path, capture_path: Path, output_path: Path) -> dict[str, Any]:
    manifest = yaml.safe_load(draft_path.read_text(encoding="utf-8")) or {}
    capture = json.loads(capture_path.read_text(encoding="utf-8"))
    if manifest.get("status") != "draft_not_frozen":
        raise ValueError("input supplement is not the expected draft")
    if manifest.get("formal_execution_allowed") is not False:
        raise ValueError("input supplement must keep formal execution disabled")
    if not capture.get("velocities_all_zero"):
        raise ValueError("reset capture is not settled")

    positions = {
        str(name): round(float(value), 3)
        for name, value in sorted(capture["joint_positions"].items())
    }
    robot_state = {
        "frame_id": "odom",
        "base_planar_joint": {
            "frame_id": "odom",
            "xy_yaw": [round(float(value), 3) for value in capture["base_planar_joint"]["xy_yaw"]],
        },
        "joint_positions": positions,
        "velocities_all_zero": True,
    }
    robot_state["state_sha256"] = canonical_hash(robot_state)
    manifest["supplement_version"] = "l1_e1_scene_target_supplement_v1_frozen"
    manifest["status"] = "frozen"
    manifest["formal_execution_allowed"] = True
    manifest["freeze"] = {
        "source_draft": str(draft_path.relative_to(ROOT)),
        "reset_capture": str(capture_path.relative_to(ROOT)),
        "reset_capture_sha256": hashlib.sha256(capture_path.read_bytes()).hexdigest(),
        "position_quantization_m_or_rad": 0.001,
        "robot_state_sha256": robot_state["state_sha256"],
        "review_decision": "adjacent_obstacle_translated_frontward_to_remove_back_panel_overlap",
    }
    manifest["initial_state"] = {
        "status": "frozen",
        "source": str(capture_path.relative_to(ROOT)),
        "robot_state": robot_state,
        "sha256": robot_state["state_sha256"],
        "candidate_reset_profile": {
            **manifest["initial_state"]["candidate_reset_profile"],
            "status": "frozen",
            "joint_positions": positions,
            "base_planar_joint": robot_state["base_planar_joint"],
            "candidate_state_sha256": robot_state["state_sha256"],
            "missing_validation": [],
        },
        "requirement": "Frozen measured nominal reset state; plan-only execution uses this exact state.",
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(yaml.safe_dump(manifest, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return {
        "result": "PASS",
        "output": str(output_path),
        "status": manifest["status"],
        "formal_execution_allowed": manifest["formal_execution_allowed"],
        "conditions": len(manifest["conditions"]),
        "methods": len(manifest["common_execution_contract"]["methods"]),
        "robot_state_sha256": robot_state["state_sha256"],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--draft", type=Path, default=DEFAULT_DRAFT)
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(freeze(args.draft.resolve(), args.capture.resolve(), args.output.resolve()),
                     ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
