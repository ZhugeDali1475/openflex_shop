#!/usr/bin/env python3
"""P3 probe: bounded base adjustment + IK-retry recovery around a P0 station.

P1 answers "can the cerebellum *arrive* at the P0 task pose".  P3 answers the
next question: when the arrival is off by a perturbation, does one bounded
``adjust_base`` nudge bring the base somewhere the arm can actually manipulate?

The IK oracle is the P0 feasibility table itself (``feasible_region_<task>.csv``),
which already measured, per base pose, whether any admissible orientation solved
IK.  Reusing it keeps P3 reproducible without a second MuJoCo/MoveIt sweep and
keeps the denominator honest: a pose outside the sampled region is reported as
``outside_p0_sampling`` rather than silently counted as a failure or a success.

This probe is ROS-free.  It evaluates the *decision* the cerebellum makes; it does
not move a base.  Any assumed execution residual is passed explicitly on the
command line and echoed into the report so it can never be mistaken for a
measurement.

usage:
    probe_mobile_cerebellum_p3.py --feasibility-dir <p0 run> --task delivery \
        --output <dir>
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import mobile_cerebellum as mc  # noqa: E402

OUTCOME_INSIDE_WINDOW = "arrived_inside_window"
OUTCOME_IK_OK_NO_ADJUST = "ik_ok_without_adjust"
OUTCOME_RECOVERED = "recovered_ik_feasible"
OUTCOME_RECOVERED_INFEASIBLE = "recovered_ik_infeasible"
OUTCOME_NOT_RECOVERED = "adjust_limit_not_recovered"
OUTCOME_UNSAMPLED = "outside_p0_sampling"


def _round(value: float, places: int = 6) -> float:
    return round(float(value), places)


def load_feasibility_table(feasibility_dir: Path, task: str,
                           plan: dict | None = None) -> list[dict]:
    """Load the P0 per-base feasibility rows for one task.

    The fine scan samples *around* the verified centre and therefore does not
    contain the centre itself; the centre only appears in ``summary_<task>.json``
    as the verified nominal.  It is injected here as a feasible sample because
    the plan would not exist otherwise, and leaving it out makes an exact
    correction look like it landed on an infeasible neighbour.
    """
    path = Path(feasibility_dir) / f"feasible_region_{task}.csv"
    if not path.is_file():
        raise FileNotFoundError(f"missing P0 feasibility table: {path}")
    rows = []
    with path.open(newline="") as handle:
        for raw in csv.DictReader(handle):
            rows.append({
                "phase": raw["phase"],
                "xyyaw": [_round(raw["base_x"]), _round(raw["base_y"]),
                          _round(raw["base_yaw"])],
                "offset": [_round(raw["offset_x"]), _round(raw["offset_y"]),
                           _round(raw["offset_yaw"])],
                "feasible": raw["feasible"] == "True",
                "task_orientation_feasible":
                    raw["task_orientation_feasible"] == "True",
                "feasible_attempts": int(raw["feasible_attempts"] or 0),
                "attempt_total": int(raw["attempt_total"] or 0),
            })
    if plan and plan.get("base_xyyaw"):
        rows.append({
            "phase": "plan_center",
            "xyyaw": [_round(value) for value in plan["base_xyyaw"]],
            "offset": [0.0, 0.0, 0.0],
            "feasible": True,
            "task_orientation_feasible": bool(
                plan.get("exact_task_orientation_feasible")),
            "feasible_attempts": 1,
            "attempt_total": 1,
        })
    return rows


def nearest_feasibility(rows: list[dict], pose: list[float],
                        max_xy_m: float = 0.03,
                        max_yaw_rad: float = math.radians(1.5)) -> dict:
    """Nearest sampled base pose, or an explicit unsampled verdict.

    Distance is normalised per axis so that a yaw error cannot be compared to a
    metre error directly.  Both axes must be inside their window for the lookup
    to count; otherwise the caller is told the pose was never sampled.
    """
    best, best_score = None, None
    for row in rows:
        dx = pose[0] - row["xyyaw"][0]
        dy = pose[1] - row["xyyaw"][1]
        dyaw = mc.normalize_angle(pose[2] - row["xyyaw"][2])
        xy = math.hypot(dx, dy)
        if xy > max_xy_m or abs(dyaw) > max_yaw_rad:
            continue
        score = (xy / max_xy_m) ** 2 + (abs(dyaw) / max_yaw_rad) ** 2
        if best_score is None or score < best_score:
            best, best_score = row, score
    if best is None:
        return {"sampled": False, "feasible": None, "sample": None}
    return {
        "sampled": True,
        "feasible": best["feasible"],
        "sample": {
            "phase": best["phase"],
            "xyyaw": best["xyyaw"],
            "feasible": best["feasible"],
            "task_orientation_feasible": best["task_orientation_feasible"],
            "feasible_attempts": best["feasible_attempts"],
            "attempt_total": best["attempt_total"],
        },
    }


def apply_steps_exactly(current: list[float], steps: list[dict]) -> list[float]:
    """Apply the planner's body-frame steps in order, as the contract defines them."""
    pose = list(current)
    for step in steps:
        pose = mc.compose_adjust(pose, step["dx_m"], step["dy_m"],
                                 step["dyaw_rad"])["target_xyyaw"]
    return pose


def evaluate_perturbation(plan: dict, table: list[dict], delta: list[float],
                          max_steps: int, max_lookup_xy: float,
                          max_lookup_yaw: float,
                          residual_xy_m: float = 0.0,
                          residual_yaw_rad: float = 0.0) -> dict:
    target = list(plan["base_xyyaw"])
    arrival = [target[0] + delta[0], target[1] + delta[1],
               mc.normalize_angle(target[2] + delta[2])]
    window = mc.clamps_for_task(plan)
    error = mc.pose_error(arrival, target)
    record = {
        "delta": {"dx_m": delta[0], "dy_m": delta[1], "dyaw_rad": delta[2],
                  "dyaw_deg": math.degrees(delta[2])},
        "arrival_xyyaw": arrival,
        "arrival_error": error,
        "inside_window": mc.within_window(arrival, target,
                                          window["xy_tolerance_m"],
                                          window["yaw_tolerance_rad"]),
        "arrival_ik": nearest_feasibility(table, arrival, max_lookup_xy,
                                          max_lookup_yaw),
        "steps": [],
        "reached_xyyaw": arrival,
        "reached_ik": None,
        "outcome": None,
    }
    if record["inside_window"]:
        record["outcome"] = OUTCOME_INSIDE_WINDOW
        return record
    if record["arrival_ik"]["sampled"] and record["arrival_ik"]["feasible"]:
        record["outcome"] = OUTCOME_IK_OK_NO_ADJUST
        return record

    recovery = mc.plan_recovery(error, window["xy_tolerance_m"],
                                window["yaw_tolerance_rad"], max_steps=max_steps)
    record["steps"] = recovery["steps"]
    record["recovery_plan"] = {
        "residual_xy_m": recovery["residual_xy_m"],
        "residual_yaw_rad": recovery["residual_yaw_rad"],
        "requires_reobservation": recovery["requires_reobservation"],
    }
    if recovery["requires_reobservation"]:
        record["outcome"] = OUTCOME_NOT_RECOVERED
        return record

    reached = apply_steps_exactly(arrival, recovery["steps"])
    record["reached_xyyaw"] = reached
    record["window_inside_window"] = mc.within_window(
        reached, target, window["xy_tolerance_m"], window["yaw_tolerance_rad"])
    record["reached_ik"] = nearest_feasibility(table, reached, max_lookup_xy,
                                               max_lookup_yaw)
    if not record["reached_ik"]["sampled"]:
        record["outcome"] = OUTCOME_UNSAMPLED
    elif record["reached_ik"]["feasible"]:
        record["outcome"] = OUTCOME_RECOVERED
    else:
        record["outcome"] = OUTCOME_RECOVERED_INFEASIBLE
    record["residual_robust"] = _residual_robust(
        table, reached, residual_xy_m, residual_yaw_rad,
        max_lookup_xy, max_lookup_yaw)
    return record


def _residual_robust(table: list[dict], pose: list[float], residual_xy_m: float,
                     residual_yaw_rad: float, max_lookup_xy: float,
                     max_lookup_yaw: float) -> dict | None:
    """IK feasibility inside an assumed execution-residual disc.

    ``all_feasible`` is a conservative bound (every probed point must be feasible);
    ``feasible_fraction`` is the graded share of probed points that are.  ``None``
    means no residual was requested.
    """
    if residual_xy_m <= 0.0 and residual_yaw_rad <= 0.0:
        return None
    angles = ([math.radians(degrees) for degrees in range(0, 360, 45)]
              if residual_xy_m > 0.0 else [0.0])
    feasible = total = 0
    for angle in angles:
        candidate = [pose[0] + residual_xy_m * math.cos(angle),
                     pose[1] + residual_xy_m * math.sin(angle),
                     pose[2]]
        for sign in (1.0, -1.0):
            probe = [candidate[0], candidate[1],
                     mc.normalize_angle(candidate[2] + sign * residual_yaw_rad)]
            lookup = nearest_feasibility(table, probe, max_lookup_xy,
                                         max_lookup_yaw)
            total += 1
            if lookup["sampled"] and lookup["feasible"]:
                feasible += 1
    return {
        "all_feasible": feasible == total,
        "feasible_fraction": round(feasible / total, 4),
        "probes": total,
    }


def _magnitudes(values: list[float]) -> list[float]:
    return sorted({round(abs(value), 9) for value in values} - {0.0})


def summarize(task: str, plan: dict, records: list[dict], max_steps: int,
              max_lookup_xy: float, max_lookup_yaw: float) -> dict:
    counts: dict[str, int] = {}
    for record in records:
        counts[record["outcome"]] = counts.get(record["outcome"], 0) + 1
    total = len(records)
    ik_recovered = (counts.get(OUTCOME_INSIDE_WINDOW, 0)
                    + counts.get(OUTCOME_IK_OK_NO_ADJUST, 0)
                    + counts.get(OUTCOME_RECOVERED, 0))
    resolved = total - counts.get(OUTCOME_UNSAMPLED, 0)
    # Geometry recovery does not depend on IK sampling: it only asks whether the
    # bounded steps reach the task window, which is defined for every cell.
    window_recovered = sum(
        1 for record in records
        if record["outcome"] == OUTCOME_INSIDE_WINDOW
        or record.get("window_inside_window"))
    robust_cells = [record for record in records
                    if record.get("residual_robust") is not None]
    robust_recovered = sum(1 for record in robust_cells
                           if record["residual_robust"]["all_feasible"])
    residual_fractions = [record["residual_robust"]["feasible_fraction"]
                          for record in robust_cells]

    def rate(numerator, denominator):
        return None if denominator == 0 else round(numerator / denominator, 4)

    def by_axis(axis: str, getter) -> list[dict]:
        curve = []
        for magnitude in _magnitudes([getter(record["delta"]) for record in records]):
            subset = [record for record in records
                      if abs(getter(record["delta"])) == magnitude]
            ik_ok = sum(1 for record in subset if record["outcome"] in (
                OUTCOME_INSIDE_WINDOW, OUTCOME_IK_OK_NO_ADJUST,
                OUTCOME_RECOVERED))
            sampled = sum(1 for record in subset
                          if record["outcome"] != OUTCOME_UNSAMPLED)
            window_ok = sum(
                1 for record in subset
                if record["outcome"] == OUTCOME_INSIDE_WINDOW
                or record.get("window_inside_window"))
            curve.append({
                "axis": axis,
                "magnitude": magnitude,
                "unit": "deg" if axis == "dyaw" else "m",
                "cells": len(subset),
                "window_recovered": window_ok,
                "window_rate": rate(window_ok, len(subset)),
                "ik_recovered": ik_ok,
                "sampled": sampled,
                "ik_recovery_rate": rate(ik_ok, sampled),
            })
        return curve

    tolerance_curve = (
        by_axis("dx", lambda delta: delta["dx_m"])
        + by_axis("dy", lambda delta: delta["dy_m"])
        + by_axis("dyaw", lambda delta: delta["dyaw_deg"]))

    return {
        "task": task,
        "base_xyyaw": plan["base_xyyaw"],
        "station_quality": plan["station_quality"],
        "window": mc.clamps_for_task(plan),
        "max_steps": max_steps,
        "lookup": {"max_xy_m": max_lookup_xy, "max_yaw_rad": max_lookup_yaw},
        "cells": total,
        "counts": dict(sorted(counts.items())),
        "ik_recovered": ik_recovered,
        "sampled": resolved,
        "ik_recovery_rate": rate(ik_recovered, resolved),
        "window_recovered": window_recovered,
        "window_recovery_rate": rate(window_recovered, total),
        "robust_recovered": robust_recovered,
        "robust_cells": len(robust_cells),
        "robust_rate": rate(robust_recovered, len(robust_cells)),
        "robust_fraction_mean": (None if not residual_fractions else
                                 round(sum(residual_fractions)
                                       / len(residual_fractions), 4)),
        "unsampled": counts.get(OUTCOME_UNSAMPLED, 0),
        "coverage": rate(resolved, total),
        "tolerance_curve": tolerance_curve,
    }


def perturb_grid(xy_values_m: list[float], yaw_values_rad: list[float]):
    for dx, dy, dyaw in itertools.product(xy_values_m, xy_values_m, yaw_values_rad):
        yield [dx, dy, dyaw]


def main(argv=None) -> dict:
    parser = argparse.ArgumentParser()
    parser.add_argument("--feasibility-dir", type=Path, required=True)
    parser.add_argument("--task", choices=("pickup", "delivery"), required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--xy-offsets-cm", default="-10,-5,-2,0,2,5,10")
    parser.add_argument("--yaw-offsets-deg", default="-5,-3,-1,0,1,3,5")
    parser.add_argument("--max-steps", type=int, default=2)
    parser.add_argument("--lookup-xy-m", type=float, default=0.03)
    parser.add_argument("--lookup-yaw-deg", type=float, default=1.5)
    parser.add_argument("--execution-residual-xy-m", type=float, default=0.0,
                        help="assumed adjust execution residual (P1 measured "
                             "7.1 mm); used only for the robustness bound")
    parser.add_argument("--execution-residual-yaw-deg", type=float, default=0.0,
                        help="assumed adjust yaw residual (P1 measured 0.46 deg)")
    arguments = parser.parse_args(argv)

    xy_values = [float(value) / 100.0
                 for value in arguments.xy_offsets_cm.split(",")]
    yaw_values = [math.radians(float(value))
                  for value in arguments.yaw_offsets_deg.split(",")]

    plan = mc.load_task_base_plan(arguments.feasibility_dir, arguments.task)
    table = load_feasibility_table(arguments.feasibility_dir, arguments.task,
                                   plan=plan)
    records = [
        evaluate_perturbation(plan, table, delta, arguments.max_steps,
                              arguments.lookup_xy_m,
                              math.radians(arguments.lookup_yaw_deg),
                              arguments.execution_residual_xy_m,
                              math.radians(arguments.execution_residual_yaw_deg))
        for delta in perturb_grid(xy_values, yaw_values)
    ]
    report = {
        "scope": "stage8_5_p3_base_adjust_recovery",
        "physical_verification": False,
        "note": ("IK oracle is the P0 per-base feasibility table; no base was "
                 "moved in this probe.  Residual robustness is an assumption, "
                 "not a measurement."),
        "feasibility_dir": str(Path(arguments.feasibility_dir).resolve()),
        "assumed_execution_residual": {
            "xy_m": arguments.execution_residual_xy_m,
            "yaw_rad": math.radians(arguments.execution_residual_yaw_deg),
            "source": "P1 measured arrival residual" if (
                arguments.execution_residual_xy_m > 0.0
                or arguments.execution_residual_yaw_deg > 0.0) else None,
        },
        "summary": summarize(arguments.task, plan, records, arguments.max_steps,
                             arguments.lookup_xy_m,
                             math.radians(arguments.lookup_yaw_deg)),
        "records": records,
    }
    arguments.output.mkdir(parents=True, exist_ok=True)
    (arguments.output / "result.json").write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n")
    return report


if __name__ == "__main__":
    result = main()
    summary = result["summary"]
    print(json.dumps({
        "task": summary["task"],
        "window_recovery_rate": summary["window_recovery_rate"],
        "window_recovered": summary["window_recovered"],
        "robust_rate": summary["robust_rate"],
        "robust_recovered": summary["robust_recovered"],
        "robust_fraction_mean": summary["robust_fraction_mean"],
        "ik_recovery_rate": summary["ik_recovery_rate"],
        "ik_recovered": summary["ik_recovered"],
        "sampled": summary["sampled"],
        "unsampled": summary["unsampled"],
        "coverage": summary["coverage"],
        "counts": summary["counts"],
    }, indent=2, sort_keys=True))
