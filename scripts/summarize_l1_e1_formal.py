#!/usr/bin/env python3
"""Summarize a corrected E1 formal run without inventing measurements.

Reads the per-method ``<method>.jsonl`` files written by
``run_l1_e1_formal.py``, re-validates every record against the frozen protocol
manifest with ``openflex_l1_results.validate_result``, and reports honest
per-method and per-scenario counts.  Failed trials stay in the denominator.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import run_l1_e1_moveit_batch as batchmod  # noqa: E402
from openflex_l1_results import validate_result  # noqa: E402

SCENARIO_KEYS = ("target_height", "target_depth", "target_side", "local_obstacle")


def load_protocol(path: Path) -> dict:
    rows = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            row = json.loads(line)
            rows[row["trial_id"]] = row
    return rows


def _mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def summarize(run_dir: Path, output: Path) -> dict:
    protocol_path = run_dir / "l1_protocol_manifest_1568.jsonl"
    protocol = load_protocol(protocol_path)
    methods: dict[str, dict] = {}
    overall_validated = 0
    for method in sorted(batchmod.METHODS):
        path = run_dir / f"{method}.jsonl"
        if not path.exists():
            continue
        rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
        for row in rows:
            manifest_row = protocol.get(row["trial_id"])
            if manifest_row is None:
                raise ValueError(f"{method}: trial {row['trial_id']} not in protocol manifest")
            validate_result(row, manifest_row)
            overall_validated += 1
        observations = [row["observation"] for row in rows]
        successful = [o for o in observations if o["collision_free"]]
        scenario: dict[tuple, dict] = {}
        for row in rows:
            condition = row["condition"]
            key = tuple(condition[name] for name in SCENARIO_KEYS)
            bucket = scenario.setdefault(key, {"repetitions": 0, "plan_success": 0, "ik_success": 0})
            bucket["repetitions"] += 1
            bucket["ik_success"] += int(row["observation"]["ik_status"] == "success")
            bucket["plan_success"] += int(row["observation"]["collision_free"])
        methods[method] = {
            "rows": len(rows),
            "repetitions": max((row["repetition"] for row in rows), default=0),
            "ik_success": sum(1 for o in observations if o["ik_status"] == "success"),
            "plan_success": len(successful),
            "harness_failure": sum(1 for o in observations if o["failure_stage"] == "harness"),
            "budget_exhausted": sum(1 for o in observations if o["budget_exhausted"]),
            "failure_stage": _tally(o["failure_stage"] for o in observations),
            "mean_success_arm_joint_delta_l2": _mean([o["arm_joint_delta_l2"] for o in successful]),
            "mean_success_lift_delta_m": _mean([o["lift_delta_m"] for o in successful]),
            "mean_success_base_translation_m": _mean([o["base_translation_m"] for o in successful]),
            "mean_success_base_yaw_delta_rad": _mean([o["base_yaw_delta_rad"] for o in successful]),
            "scenarios": {
                "_".join(key): value for key, value in sorted(scenario.items())
            },
        }
    result = {
        "scope": "E1_FORMAL_MOVEIT_PLAN_ONLY_SUMMARY",
        "physical_verification": False,
        "trajectory_execution": False,
        "protocol_manifest": str(protocol_path),
        "protocol_manifest_sha256": hashlib.sha256(protocol_path.read_bytes()).hexdigest(),
        "rows_validated": overall_validated,
        "methods": methods,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return result


def _tally(values) -> dict:
    tally: dict[str, int] = {}
    for value in values:
        tally[value] = tally.get(value, 0) + 1
    return dict(sorted(tally.items()))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = summarize(args.run_dir, args.output)
    print(json.dumps({
        "rows_validated": result["rows_validated"],
        "methods": {name: {"rows": stats["rows"], "ik_success": stats["ik_success"],
                           "plan_success": stats["plan_success"],
                           "harness_failure": stats["harness_failure"]}
                    for name, stats in result["methods"].items()},
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
