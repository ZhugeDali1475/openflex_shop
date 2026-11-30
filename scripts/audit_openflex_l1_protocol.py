#!/usr/bin/env python3
"""Freeze and audit the L1 core-method experiment manifest.

This command only expands the checked-in protocol into a deterministic JSONL
manifest and audits its dimensions/identity boundaries.  It does not start
ROS, call MoveIt, read MuJoCo object memory, or claim any solver result.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments"
sys.path.insert(0, str(BRIDGE))
from openflex_thesis_experiments.trial_matrix import expand_protocol  # noqa: E402

PROTOCOL = BRIDGE / "config/l1_core_experiment_protocol.yaml"


def _hash_rows(rows: list[dict]) -> str:
    payload = "\n".join(json.dumps(row, ensure_ascii=False, sort_keys=True)
                         for row in rows) + "\n"
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def audit(protocol_path: Path = PROTOCOL) -> dict:
    protocol = yaml.safe_load(protocol_path.read_text(encoding="utf-8")) or {}
    if protocol.get("layer") != "L1" or protocol.get("frozen") is not True:
        raise ValueError("L1 protocol must explicitly be frozen")
    rows = expand_protocol(protocol)
    by_experiment: dict[str, list[dict]] = {}
    for row in rows:
        # Match repeated methods on the same scenario/repetition with common
        # random numbers.  The seed is derived from the frozen base seed and
        # repetition, never from method or trial order.
        scenario_condition = {key: value for key, value in row["condition"].items()
                              if key != "method"}
        scenario_payload = json.dumps(
            {"experiment": row["experiment"], "condition": scenario_condition},
            ensure_ascii=False, sort_keys=True)
        row["scenario_id"] = hashlib.sha256(scenario_payload.encode("utf-8")).hexdigest()[:16]
        row["seed"] = int(protocol["randomization"]["seed"]) + int(row["repetition"]) - 1
        by_experiment.setdefault(row["experiment"], []).append(row)
    e1 = by_experiment.get("E1_hierarchical_whole_body_ik", [])
    e2 = by_experiment.get("E2_conditioned_stand_and_path", [])
    if len(e1) != 3 * 3 * 2 * 2 * 4 * 10:
        raise ValueError(f"E1 dimension mismatch: {len(e1)}")
    if len(e2) != 2 * 2 * 2 * 2 * 4 * 2:
        raise ValueError(f"E2 dimension mismatch: {len(e2)}")
    ids = [row["trial_id"] for row in rows]
    if len(ids) != len(set(ids)) or ids != sorted(ids):
        raise ValueError("manifest IDs must be unique and deterministic")
    serialized = json.dumps(rows, ensure_ascii=False, sort_keys=True)
    forbidden = ("mujoco_object_id", "object_id", "oracle", "ground_truth_pose")
    if any(token in serialized.lower() for token in forbidden):
        raise ValueError("L1 manifest contains a forbidden truth/object identity")
    checks = {
        "protocol_frozen": True,
        "layer_is_L1": True,
        "e1_expected_rows": len(e1) == 1440,
        "e2_expected_rows": len(e2) == 128,
        "unique_sorted_ids": True,
        "no_simulation_object_identity": True,
        "methods_explicit": all(row["condition"].get("method") for row in rows),
        "common_random_numbers_explicit": all(row.get("scenario_id") and isinstance(row.get("seed"), int)
                                               for row in rows),
        "metrics_explicit": all(row["required_metrics"] for row in rows),
    }
    return {
        "scope": "phase_C1_L1_protocol_freeze_NOT_RESULTS",
        "physical_verification": False,
        "robot_motion_executed": False,
        "ros_started": False,
        "protocol": str(protocol_path.relative_to(ROOT)),
        "protocol_version": protocol["protocol_version"],
        "seed": protocol["randomization"]["seed"],
        "rows_total": len(rows),
        "experiments": {name: len(items) for name, items in by_experiment.items()},
        "manifest_sha256": _hash_rows(rows),
        "checks": checks,
        "passed": all(checks.values()),
        "rows": rows,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, default=PROTOCOL)
    parser.add_argument("--manifest")
    parser.add_argument("--audit-output")
    args = parser.parse_args(argv)
    result = audit(args.protocol.resolve())
    rows = result.pop("rows")
    if args.manifest:
        path = Path(args.manifest)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("\n".join(json.dumps(row, ensure_ascii=False, sort_keys=True)
                                      for row in rows) + "\n", encoding="utf-8")
    if args.audit_output:
        path = Path(args.audit_output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8")
    print(json.dumps({key: result[key] for key in
                      ("protocol_version", "rows_total", "experiments",
                       "manifest_sha256", "passed")}, ensure_ascii=False, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
