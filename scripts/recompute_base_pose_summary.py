#!/usr/bin/env python3
"""Recompute P0 summaries from the stored per-base rows (no simulator needed).

The probe records every sampled base in ``result.json``.  When the aggregation
contract changes (new tolerance fields, dual recommendation, axis tolerance),
this script replays the stored rows through the current pure logic so the
evidence can be re-read without re-running the (deterministic but slow) IK
sweep.  It never invents rows: the denominator is exactly what the probe
recorded.
"""

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import base_pose_feasibility as bpf


def grid_from(summary: dict) -> bpf.GridSpec:
    grid = summary["grid"]
    return bpf.GridSpec(
        center_xyyaw=tuple(float(value) for value in grid["center_xyyaw"]),
        span_x=float(grid["span_x_m"]), span_y=float(grid["span_y_m"]),
        span_yaw=float(grid["span_yaw_rad"]),
        step_x=float(grid["step_x_m"]), step_y=float(grid["step_y_m"]),
        step_yaw=float(grid["step_yaw_rad"]))


def recompute(run: Path) -> dict:
    result_path = run / "result.json"
    result = json.loads(result_path.read_text())
    backup = run / "result.pre_recompute.json"
    if not backup.exists():
        backup.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    for task, data in (result.get("tasks") or {}).items():
        coarse = data.get("coarse") or {}
        rows = coarse.get("per_base") or []
        coarse_summary = bpf.summarize(task, rows, grid_from(coarse["summary"]))
        coarse["summary"] = coarse_summary
        fine = data.get("fine")
        if fine and fine.get("per_base"):
            fine_summary = bpf.summarize(task, fine["per_base"],
                                         grid_from(fine["summary"]))
            fine["summary"] = fine_summary
        (run / f"summary_{task}.json").write_text(json.dumps(
            {"task": task, "coarse": coarse_summary,
             "fine": (fine or {}).get("summary")}, indent=2, sort_keys=True) + "\n")
        print(json.dumps({
            "task": task,
            "nominal_feasible": coarse_summary["nominal_feasible"],
            "nominal_exact": coarse_summary["nominal_task_orientation_feasible"],
            "feasible_fraction": coarse_summary["feasible_base_fraction"],
            "exact_fraction": coarse_summary["task_orientation_feasible_fraction"],
            "recommended": coarse_summary["recommended_base_xyyaw"],
            "recommended_exact": coarse_summary["recommended_task_orientation_feasible"],
            "exact_recommended": coarse_summary["exact_recommended_base_xyyaw"],
            "nominal_axis": (coarse_summary["nominal_tolerance"] or {}).get("axis"),
            "recommended_axis": (coarse_summary["recommended_tolerance"] or {}).get("axis"),
        }, indent=2))
    result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", type=Path, required=True)
    arguments = parser.parse_args(argv)
    recompute(arguments.run.resolve())
    print(arguments.run.resolve() / "result.json")


if __name__ == "__main__":
    main()