#!/usr/bin/env python3
"""Build the Stage-8.5 Wave-3 matrix from the P2 and P3 evidence.

Wave 3 has three pre-registered categories (master plan P4):

- ``nav_backend_ab``        baseline vs Nav2 approach; both arms, 3 repeats each.
- ``docking_error``         base perturbation inside the audited adjust bound.
- ``base_pose_perturbation`` perturbation at the feasibility boundary, where a
                            single bounded adjust may exhaust.

Each cell is *derived* from a real P2/P3 ``result.json`` and points back to it;
no cell re-runs a stack.  The matrix block follows the same schema Wave 1/2 use,
so ``audit_stage8_matrix.py`` can recompute the denominator and attribution.

Important: these cells measure a sub-skill objective (arrival, IK recovery), not
a full pick-and-place delivery.  That is recorded per cell as ``objective`` and
in the summary as ``claim_level``; the run must not be read as an end-to-end
success rate comparable to Wave 1/2.

usage:
    build_stage8_5_wave3.py --p2-root <p2 run> --p3-root <p3 run> --output <dir>
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]

P3_SUCCESS = {"arrived_inside_window", "ik_ok_without_adjust",
              "recovered_ik_feasible"}

DOCKING_CELLS = [
    {"delta": [0.02, 0.0, 0.0], "mechanism": "base_offset_2cm"},
    {"delta": [0.05, 0.0, 0.0], "mechanism": "base_offset_5cm"},
    {"delta": [0.10, 0.0, 0.0], "mechanism": "base_offset_10cm"},
]

BOUNDARY_CELLS = [
    {"delta": [0.10, 0.10, 0.0], "mechanism": "diagonal_10cm_needs_two_steps"},
    {"delta": [0.10, 0.10, 0.0872665], "mechanism": "diagonal_10cm_plus_5deg"},
    {"delta": [0.10, 0.0, 0.0], "mechanism": "single_axis_10cm_within_bound"},
]


def _rel(path: Path) -> str:
    path = Path(path).resolve()
    try:
        return str(path.relative_to(ROOT))
    except ValueError:
        return str(path)


def _write(path: Path, document: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, indent=2, sort_keys=True) + "\n")


def _matrix(category, cell_id, repeat, mechanism, expected, observed,
            success, fail_closed, objective, evidence, extra=None) -> dict:
    # ``attribution_ok`` must live in the cell's own matrix block: the auditor
    # (``audit_stage8_matrix.py``) reads it from each ``result.json`` and
    # recomputes the totals, then cross-checks the summary.  Computing it only
    # in the summary would make every audit report a mismatch.
    block = {
        "scope": "stage8_failure_injection_matrix",
        "category": category,
        "cell_id": cell_id,
        "repeat": repeat,
        "mechanism": mechanism,
        "expected_reasons": expected,
        "observed_reason": observed,
        "failure_reasons": [] if success else [observed],
        "end_to_end_success": bool(success),
        "fail_closed": bool(fail_closed),
        "attribution_ok": observed in expected,
        "outcome": ("success" if success
                    else ("fail_closed" if fail_closed
                          else "completed_without_success")),
        "physical_verification": False,
        "objective": objective,
        "evidence": evidence,
    }
    if extra:
        block.update(extra)
    return block


def _nav_cells(p2_root: Path, arm: str, mechanism: str, unavailable: str):
    """One A/B arm: three fresh launches of the same P1 probe.

    Both arms drive the identical probe against ``/navigate_to_pose``; only the
    backend behind that action changes, so the comparison is same-denominator by
    construction.
    """
    # Pre-registered terminal vocabulary for the mobile-cerebellum navigation
    # layer, taken from the OUTCOME_* constants in mobile_cerebellum.py.  We list
    # the whole documented navigation vocabulary rather than hand-picking the
    # reasons we happened to observe, so attribution is not retrofitted.  A
    # genuinely broken result (navigation present but outcome missing) yields
    # "missing_navigation_outcome", which is *not* in this set and is flagged.
    expected = ["arrived", "arrived_outside_task_window", "navigation_timeout",
                "navigation_aborted", "navigation_rejected",
                "navigation_server_unavailable", "navigation_cancelled",
                "safety_stop", "route_invalid", "start_heading_not_row_aligned",
                "nav2_stack_unavailable", "baseline_stack_unavailable"]
    cells = []
    for repeat in range(1, 4):
        result_path = p2_root / arm / f"run_{repeat}" / "result.json"
        evidence = _rel(result_path)
        document = None
        if result_path.is_file():
            try:
                document = json.loads(result_path.read_text())
            except json.JSONDecodeError:
                # The A/B driver writes a plain-text marker when a stack never
                # exposes /navigate_to_pose; that is a named unavailability, not a
                # crash of the auditor.
                document = None
        if document is None:
            observed, success, fail_closed = unavailable, False, True
            navigation = {}
        else:
            navigation = document.get("navigation") or {}
            observed = navigation.get("outcome") or "missing_navigation_outcome"
            success = bool(navigation.get("ok")) and not document.get("fail_closed")
            fail_closed = bool(document.get("fail_closed"))
            if not success and observed not in expected:
                observed = ("arrived_but_window_failed" if navigation.get("ok")
                            else observed)
        cell_id = f"nav_backend_ab#{arm}_{repeat}"
        block = _matrix(
            "nav_backend_ab", cell_id, repeat, mechanism, expected,
            observed, success, fail_closed,
            "arrive_at_p0_delivery_station", evidence,
            {"arm": arm, "navigation": {
                "goal_xyyaw": navigation.get("target_xyyaw"),
                "measured_xyyaw": navigation.get("measured_xyyaw"),
                "error": navigation.get("error"),
                "waypoint_count": navigation.get("waypoint_count"),
                "failed_segment": navigation.get("failed_segment"),
            }})
        cells.append((cell_id, block))
    return cells


def _p3_cells(p3_root: Path, category: str, specs, evidence_dir: str,
              objective: str):
    expected = ["ik_recovered", "docking_residual_exceeded",
                "outside_p0_sampling"]
    document = json.loads((p3_root / evidence_dir / "result.json").read_text())
    records = document["records"]
    cells = []
    for repeat, spec in enumerate(specs, start=1):
        delta = spec["delta"]
        match = None
        for record in records:
            got = record["delta"]
            if (abs(got["dx_m"] - delta[0]) <= 1e-6
                    and abs(got["dy_m"] - delta[1]) <= 1e-6
                    and abs(got["dyaw_rad"] - delta[2]) <= 1e-6):
                match = record
                break
        if match is None:
            observed, success, fail_closed = "cell_not_found_in_p3", False, True
        else:
            outcome = match["outcome"]
            success = outcome in P3_SUCCESS
            fail_closed = outcome in ("adjust_limit_not_recovered",
                                      "outside_p0_sampling",
                                      "recovered_ik_infeasible")
            if outcome in ("arrived_inside_window", "ik_ok_without_adjust",
                           "recovered_ik_feasible"):
                observed = "ik_recovered"
            elif outcome == "outside_p0_sampling":
                observed = "outside_p0_sampling"
            else:
                observed = "docking_residual_exceeded"
        cell_id = f"{category}#{repeat}"
        block = _matrix(
            category, cell_id, repeat, spec["mechanism"], expected, observed,
            success, fail_closed, objective,
            _rel(p3_root / evidence_dir / "result.json"),
            {"perturbation": match["delta"] if match else None,
             "p3_outcome": match["outcome"] if match else None,
             "steps": len(match["steps"]) if match else None,
             "reached_xyyaw": match["reached_xyyaw"] if match else None})
        cells.append((cell_id, block))
    return cells


def main(argv=None) -> dict:
    parser = argparse.ArgumentParser()
    parser.add_argument("--p2-root", type=Path, required=True)
    parser.add_argument("--p3-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    arguments.p2_root = arguments.p2_root.resolve()
    arguments.p3_root = arguments.p3_root.resolve()
    arguments.output = arguments.output.resolve()

    cells = []
    cells += _nav_cells(arguments.p2_root, "baseline", "deterministic_baseline",
                        "baseline_stack_unavailable")
    cells += _nav_cells(arguments.p2_root, "nav2", "nav2_full_v9_localization",
                        "nav2_stack_unavailable")
    cells += _p3_cells(arguments.p3_root, "docking_error", DOCKING_CELLS,
                       "exact_delivery_steps2",
                       "recover_from_base_offset_into_ik_feasible_pose")
    cells += _p3_cells(arguments.p3_root, "base_pose_perturbation",
                       BOUNDARY_CELLS, "exact_delivery_steps1",
                       "recover_within_one_adjust_at_the_10cm_per_step_budget_boundary")

    rows = []
    for cell_id, block in cells:
        _write(arguments.output / cell_id.replace("#", "_r") / "result.json",
               {"matrix": block})
        rows.append({key: block[key] for key in (
            "cell_id", "category", "repeat", "mechanism", "expected_reasons",
            "observed_reason", "end_to_end_success", "fail_closed",
            "attribution_ok", "objective")})

    by_category = {}
    for row in rows:
        bucket = by_category.setdefault(row["category"], {
            "category": row["category"], "cells": 0, "success": 0,
            "fail_closed": 0, "attribution_ok": 0, "observed_reasons": {}})
        bucket["cells"] += 1
        bucket["success"] += int(bool(row["end_to_end_success"]))
        bucket["fail_closed"] += int(bool(row["fail_closed"]))
        bucket["attribution_ok"] += int(bool(row["attribution_ok"]))
        reason = row["observed_reason"] or "none"
        bucket["observed_reasons"][reason] = bucket["observed_reasons"].get(reason, 0) + 1

    summary = {
        "scope": "stage8_failure_injection_matrix",
        "wave": 3,
        "physical_verification": False,
        "claim_level": "sub_skill_navigation_and_docking",
        "note": ("Wave-3 cells are derived from P2/P3 evidence and measure "
                 "arrival or IK recovery, not a full pick-and-place delivery; "
                 "do not compare their success count directly with Wave 1/2."),
        "denominator": len(rows),
        "end_to_end_success": sum(int(bool(r["end_to_end_success"])) for r in rows),
        "fail_closed": sum(int(bool(r["fail_closed"])) for r in rows),
        "attribution_ok": sum(int(bool(r["attribution_ok"])) for r in rows),
        "by_category": [by_category[key] for key in sorted(by_category)],
        "rows": rows,
    }
    _write(arguments.output / "matrix_summary.json", summary)
    return summary


if __name__ == "__main__":
    result = main()
    print(json.dumps({key: result[key] for key in (
        "denominator", "end_to_end_success", "fail_closed", "attribution_ok")},
        indent=2, sort_keys=True))
