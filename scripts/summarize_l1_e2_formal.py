#!/usr/bin/env python3
"""Summarize a frozen E2 station-selection run without inventing measurements.

Reads the per-policy ``<method>.jsonl`` files written by ``run_l1_e2_formal.py``,
re-validates every record against the frozen protocol manifest with
``openflex_l1_results.validate_result``, and reports honest per-policy counts.
Failed trials stay in the denominator.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import openflex_e2_station_selection as e2  # noqa: E402
from openflex_l1_results import validate_result  # noqa: E402


def _tally(values) -> dict:
    tally: dict[str, int] = {}
    for value in values:
        tally[value] = tally.get(value, 0) + 1
    return dict(sorted(tally.items()))


def _mean(values):
    return sum(values) / len(values) if values else 0.0


def summarize(run_dir: Path, output: Path) -> dict:
    protocol_path = run_dir / "l1_protocol_manifest_1568.jsonl"
    protocol = {json.loads(line)["trial_id"]: json.loads(line)
                for line in protocol_path.read_text(encoding="utf-8").splitlines() if line.strip()}
    methods: dict[str, dict] = {}
    overall_validated = 0
    for method in e2.POLICIES:
        path = run_dir / f"{method}.jsonl"
        if not path.exists():
            continue
        rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
        for row in rows:
            manifest_row = protocol[row["trial_id"]]
            validate_result(row, manifest_row)
            overall_validated += 1
        observations = [row["observation"] for row in rows]
        by_diag: dict[str, dict] = {}
        for row in rows:
            diag = row["condition"]["diagnostic_task"]
            bucket = by_diag.setdefault(diag, {"rows": 0, "manipulation_feasible": 0,
                                               "approach_valid": 0, "retreat_valid": 0,
                                               "condition_match": 0})
            bucket["rows"] += 1
            bucket["manipulation_feasible"] += int(row["observation"]["manipulation_feasible"])
            bucket["approach_valid"] += int(row["observation"]["approach_path_valid"])
            bucket["retreat_valid"] += int(row["observation"]["retreat_path_valid"])
            bucket["condition_match"] += int(
                bool(row["provenance"].get("selected_condition_matches_kappa")))
        methods[method] = {
            "rows": len(rows),
            "manipulation_feasible": sum(1 for o in observations if o["manipulation_feasible"]),
            "approach_path_valid": sum(1 for o in observations if o["approach_path_valid"]),
            "retreat_path_valid": sum(1 for o in observations if o["retreat_path_valid"]),
            "arrival_reachable": sum(1 for o in observations if o["arrival_reachable"]),
            "condition_matched": sum(1 for row in rows
                                     if row["provenance"].get("selected_condition_matches_kappa")),
            "full_gate": sum(1 for o in observations if (
                o["arrival_reachable"] and o["manipulation_feasible"]
                and o["approach_path_valid"] and o["retreat_path_valid"])),
            "failure_stage": _tally(o["failure_stage"] for o in observations),
            "selected_stations": _tally(o["selected_station_id"] for o in observations),
            "mean_planning_calls": _mean([o["planning_calls"] for o in observations]),
            "mean_elapsed_sec": _mean([o["elapsed_sec"] for o in observations]),
            "by_diagnostic": by_diag,
        }
    result = {
        "scope": "E2_FORMAL_MOVEIT_PLAN_ONLY_SUMMARY",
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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = summarize(args.run_dir, args.output)
    print(json.dumps({
        "rows_validated": result["rows_validated"],
        "methods": {name: {key: stats[key] for key in
                           ("rows", "manipulation_feasible", "approach_path_valid",
                            "retreat_path_valid", "full_gate", "condition_matched")}
                    for name, stats in result["methods"].items()},
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
