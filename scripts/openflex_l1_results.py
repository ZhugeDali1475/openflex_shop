#!/usr/bin/env python3
"""Create and validate honest L1 result records without inventing measurements.

The initializer emits ``not_run`` rows only. Solver observations must be
appended by a real backend adapter and carry provenance for the frozen trial.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from audit_openflex_l1_protocol import audit  # noqa: E402


E1_FIELDS = {
    "ik_status", "trajectory_validation_status", "failure_stage", "elapsed_sec",
    "arm_joint_delta_l2", "lift_delta_m", "base_translation_m",
    "base_yaw_delta_rad", "collision_free", "budget_exhausted",
}
E2_FIELDS = {
    "selected_station_id", "selected_arm", "selected_lift_band",
    "arrival_reachable", "manipulation_feasible", "approach_path_valid",
    "retreat_path_valid", "planning_calls", "elapsed_sec", "failure_stage",
}
FORBIDDEN = {"object_id", "mujoco_object_id", "ground_truth_pose", "oracle"}
STATUSES = {"not_run", "observed", "harness_failure"}


def _finite_nonnegative(value: Any, name: str) -> None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    if value < 0:
        raise ValueError(f"{name} must be non-negative")


def _contains_forbidden_identity(value: Any, path: str = "record") -> bool:
    if isinstance(value, dict):
        for key, child in value.items():
            normalized = str(key).lower()
            if normalized in FORBIDDEN or "oracle" in normalized or "mujoco_object_id" in normalized:
                if child not in (None, "", False):
                    return True
            if _contains_forbidden_identity(child, f"{path}.{key}"):
                return True
    elif isinstance(value, list):
        return any(_contains_forbidden_identity(child, path) for child in value)
    return False


def validate_result(row: dict[str, Any], manifest_row: dict[str, Any]) -> None:
    """Validate one persisted row against its exact frozen manifest identity."""
    for key in ("trial_id", "experiment", "protocol_version", "condition", "repetition", "scenario_id", "seed"):
        if row.get(key) != manifest_row.get(key):
            raise ValueError(f"{key} does not match frozen manifest")
    status = row.get("status")
    if status not in STATUSES:
        raise ValueError("status must be 'not_run' or 'observed'")
    if _contains_forbidden_identity(row):
        raise ValueError("result contains forbidden simulation identity/Oracle data")
    if status == "not_run":
        if row.get("observation") is not None:
            raise ValueError("not_run result must not contain solver observations")
        if row.get("provenance") is not None:
            raise ValueError("not_run result must not claim backend provenance")
        return

    if status == "harness_failure":
        if row.get("provenance") is not None:
            raise ValueError("harness_failure must not claim backend provenance")
        if not isinstance(row.get("error"), str) or not row["error"].strip():
            raise ValueError("harness_failure requires an error description")
        if not isinstance(row.get("observation"), dict) or row["observation"].get("failure_stage") != "harness":
            raise ValueError("harness_failure must explicitly record failure_stage=harness")
        return

    observation = row.get("observation")
    provenance = row.get("provenance")
    if not isinstance(observation, dict) or not isinstance(provenance, dict):
        raise ValueError("observed result requires observation and provenance objects")
    required = E1_FIELDS if row["experiment"].startswith("E1_") else E2_FIELDS
    missing = required - observation.keys()
    if missing:
        raise ValueError(f"observed result missing metrics: {sorted(missing)}")
    for field in ("backend", "code_revision", "scene_hash", "start_state_hash", "seed"):
        if not provenance.get(field):
            raise ValueError(f"observed result provenance missing {field}")
    if isinstance(provenance["seed"], bool) or not isinstance(provenance["seed"], int):
        raise ValueError("provenance seed must be an integer")
    if provenance["seed"] != row["seed"]:
        raise ValueError("provenance seed does not match frozen trial seed")
    _finite_nonnegative(observation["elapsed_sec"], "elapsed_sec")
    if row["experiment"].startswith("E1_"):
        for field in ("ik_status", "trajectory_validation_status", "failure_stage"):
            if not isinstance(observation[field], str) or not observation[field].strip():
                raise ValueError(f"{field} must be a non-empty string")
        for field in ("arm_joint_delta_l2", "lift_delta_m", "base_translation_m"):
            _finite_nonnegative(observation[field], field)
        yaw_delta = observation["base_yaw_delta_rad"]
        if isinstance(yaw_delta, bool) or not isinstance(yaw_delta, (int, float)) or not math.isfinite(yaw_delta):
            raise ValueError("base_yaw_delta_rad must be finite")
        if not isinstance(observation["collision_free"], bool) or not isinstance(observation["budget_exhausted"], bool):
            raise ValueError("collision_free and budget_exhausted must be booleans")
    else:
        for field in ("selected_station_id", "selected_arm", "selected_lift_band", "failure_stage"):
            if not isinstance(observation[field], str) or not observation[field].strip():
                raise ValueError(f"{field} must be a non-empty string")
        if isinstance(observation["planning_calls"], bool) or not isinstance(observation["planning_calls"], int) or observation["planning_calls"] < 0:
            raise ValueError("planning_calls must be a non-negative integer")
        for field in ("arrival_reachable", "manipulation_feasible", "approach_path_valid", "retreat_path_valid"):
            if not isinstance(observation[field], bool):
                raise ValueError(f"{field} must be boolean")


def initialize_rows(protocol_path: Path) -> list[dict[str, Any]]:
    manifest = audit(protocol_path)["rows"]
    return [
        {
            "trial_id": trial["trial_id"],
            "experiment": trial["experiment"],
            "protocol_version": trial["protocol_version"],
            "condition": trial["condition"],
            "repetition": trial["repetition"],
            "scenario_id": trial["scenario_id"],
            "seed": trial["seed"],
            "status": "not_run",
            "observation": None,
            "provenance": None,
        }
        for trial in manifest
    ]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, default=ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_core_experiment_protocol.yaml")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    rows = initialize_rows(args.protocol.resolve())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")
    print(json.dumps({"scope": "NOT_RUN_INITIALIZATION_NOT_RESULTS", "rows": len(rows),
                      "observed": 0, "not_run": len(rows), "output": str(args.output)},
                     ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
