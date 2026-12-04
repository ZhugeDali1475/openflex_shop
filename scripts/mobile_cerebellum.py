"""Pure mobile-cerebellum contract (P1) and recovery primitives (P3).

This module is deliberately ROS-free and MuJoCo-free so the contract can be
unit-tested and reused by probes, the task layer and offline audit scripts.

Vocabulary
----------
brain        the task layer that decides *what* to do
cerebellum   this layer: turns "go to this task pose" into a navigation goal,
             confirms arrival, and performs a bounded, audited base adjustment
             when the arrival is outside the task's manipulation window

The cerebellum never silently "tries again" until success.  Every attempt
returns a named terminal state, and every requested plan carries the P0
feasibility map that justified it.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Iterable, Mapping, Sequence

MAX_ADJUST_XY_M = 0.10
MAX_ADJUST_YAW_RAD = math.radians(5.0)

# Terminal states.  ``ok`` states are only the two that assert the base is where
# the task needs it; everything else is a named failure that stays in the
# denominator.
OUTCOME_ARRIVED = "arrived"
OUTCOME_ARRIVED_OUT_OF_TOLERANCE = "arrived_outside_task_window"
OUTCOME_TIMEOUT = "navigation_timeout"
OUTCOME_ABORTED = "navigation_aborted"
OUTCOME_REJECTED = "navigation_rejected"
OUTCOME_NO_SERVER = "navigation_server_unavailable"
OUTCOME_SAFETY_STOP = "safety_stop"
OUTCOME_RETENTION_LOST = "object_retention_lost"
OUTCOME_CANCELLED = "navigation_cancelled"
OUTCOME_ADJUST_LIMIT = "adjust_limit_exceeded"
OUTCOME_ADJUST_REJECTED = "adjust_rejected"
OUTCOME_STOPPED = "stopped"
OUTCOME_RETREATED = "retreated"

NAVIGATION_STATUS_MAP = {
    4: OUTCOME_ARRIVED,          # GoalStatus.STATUS_SUCCEEDED
    5: OUTCOME_CANCELLED,        # STATUS_CANCELED
    6: OUTCOME_ABORTED,          # STATUS_ABORTED
}


def normalize_angle(angle: float) -> float:
    """Wrap to ``(-pi, pi]`` so yaw comparisons are unambiguous."""
    value = math.fmod(float(angle) + math.pi, 2.0 * math.pi)
    if value <= 0.0:
        value += 2.0 * math.pi
    return value - math.pi


def validate_xyyaw(xyyaw: Sequence[float]) -> tuple[float, float, float]:
    if len(xyyaw) != 3:
        raise ValueError("base pose must be (x, y, yaw)")
    values = tuple(float(value) for value in xyyaw)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("base pose must be finite")
    return values  # type: ignore[return-value]


def pose_error(measured: Sequence[float], target: Sequence[float]) -> dict:
    """Planar error from ``measured`` to ``target``.

    ``dx``/``dy`` are in the *target frame* (what a base controller would need),
    while ``distance_m`` is the Euclidean norm.  ``dyaw`` is wrapped.
    """
    mx, my, myaw = validate_xyyaw(measured)
    tx, ty, tyaw = validate_xyyaw(target)
    dx_map, dy_map = tx - mx, ty - my
    dx = math.cos(tyaw) * dx_map + math.sin(tyaw) * dy_map
    dy = -math.sin(tyaw) * dx_map + math.cos(tyaw) * dy_map
    dyaw = normalize_angle(tyaw - myaw)
    return {
        "dx_m": dx, "dy_m": dy,
        "distance_m": math.hypot(dx_map, dy_map),
        "dyaw_rad": dyaw, "dyaw_deg": math.degrees(dyaw),
        "signed_distance_m": math.copysign(math.hypot(dx_map, dy_map), dx_map)
        if abs(dx_map) > 1.0e-12 else 0.0,
    }


def within_window(measured: Sequence[float], target: Sequence[float],
                  xy_tolerance_m: float, yaw_tolerance_rad: float) -> bool:
    if xy_tolerance_m < 0 or yaw_tolerance_rad < 0:
        raise ValueError("tolerances must be non-negative")
    error = pose_error(measured, target)
    return (error["distance_m"] <= xy_tolerance_m + 1.0e-9
            and abs(error["dyaw_rad"]) <= yaw_tolerance_rad + 1.0e-9)


def compose_adjust(current: Sequence[float], dx: float, dy: float, dyaw: float,
                   max_xy_m: float = MAX_ADJUST_XY_M,
                   max_yaw_rad: float = MAX_ADJUST_YAW_RAD) -> dict:
    """Bounded body-frame base adjustment.

    The brain may ask for a nudge, but the cerebellum refuses to move the base
    further than the audited window.  Over-limit requests return a *clamped*
    target with ``clamped=True`` so the caller has to decide whether the clamped
    pose is still useful; the cerebellum never exceeds the bound.
    """
    cx, cy, cyaw = validate_xyyaw(current)
    for name, value in (("dx", dx), ("dy", dy), ("dyaw", dyaw)):
        if not math.isfinite(float(value)):
            raise ValueError(f"{name} must be finite")
    if max_xy_m <= 0 or max_yaw_rad <= 0:
        raise ValueError("adjustment bounds must be positive")
    requested_xy = math.hypot(float(dx), float(dy))
    clamped_xy = requested_xy > max_xy_m + 1.0e-12
    scale = (max_xy_m / requested_xy) if clamped_xy else 1.0
    clamped_yaw = abs(float(dyaw)) > max_yaw_rad + 1.0e-12
    yaw_scale = (max_yaw_rad / abs(float(dyaw))) if clamped_yaw else 1.0
    body_dx, body_dy = float(dx) * scale, float(dy) * scale
    world_dx = math.cos(cyaw) * body_dx - math.sin(cyaw) * body_dy
    world_dy = math.sin(cyaw) * body_dx + math.cos(cyaw) * body_dy
    target = (cx + world_dx, cy + world_dy, normalize_angle(cyaw + float(dyaw) * yaw_scale))
    return {
        "target_xyyaw": list(target),
        "requested": {"dx_m": float(dx), "dy_m": float(dy), "dyaw_rad": float(dyaw)},
        "applied": {"dx_m": body_dx, "dy_m": body_dy,
                    "dyaw_rad": float(dyaw) * yaw_scale},
        "clamped": bool(clamped_xy or clamped_yaw),
        "clamped_xy": clamped_xy, "clamped_yaw": clamped_yaw,
        "max_xy_m": max_xy_m, "max_yaw_rad": max_yaw_rad,
    }


def classify_navigation(status: int, error: Mapping | None,
                        xy_tolerance_m: float, yaw_tolerance_rad: float) -> dict:
    """Map a navigation action status + measured error to a named outcome."""
    outcome = NAVIGATION_STATUS_MAP.get(int(status), OUTCOME_ABORTED)
    detail = None
    if outcome == OUTCOME_ARRIVED and error is not None:
        inside = (float(error["distance_m"]) <= xy_tolerance_m + 1.0e-9
                  and abs(float(error["dyaw_rad"])) <= yaw_tolerance_rad + 1.0e-9)
        if not inside:
            outcome = OUTCOME_ARRIVED_OUT_OF_TOLERANCE
            detail = "action_succeeded_but_measured_pose_outside_task_window"
    return {"outcome": outcome, "status": int(status), "detail": detail,
            "inside_task_window": outcome == OUTCOME_ARRIVED}


def relocalize(samples: Sequence[Sequence[float]],
               outlier_xy_m: float = 0.02,
               outlier_yaw_rad: float = math.radians(2.0)) -> dict:
    """Robust base-pose estimate from a short window of measured poses.

    The first sample is the reference; later samples more than ``outlier`` away
    from the running median are rejected before averaging.  This is the
    "arrival consistency" primitive: it never trusts a single coasting sample.
    """
    poses = [validate_xyyaw(sample) for sample in samples]
    if not poses:
        raise ValueError("relocalize needs at least one sample")
    median = _component_median(poses)
    kept = [pose for pose in poses
            if math.hypot(pose[0] - median[0], pose[1] - median[1]) <= outlier_xy_m
            and abs(normalize_angle(pose[2] - median[2])) <= outlier_yaw_rad]
    if not kept:
        kept = poses
    count = len(kept)
    mean_x = sum(pose[0] for pose in kept) / count
    mean_y = sum(pose[1] for pose in kept) / count
    mean_yaw = math.atan2(sum(math.sin(pose[2]) for pose in kept) / count,
                          sum(math.cos(pose[2]) for pose in kept) / count)
    spread_xy = max(math.hypot(pose[0] - mean_x, pose[1] - mean_y) for pose in kept)
    spread_yaw = max(abs(normalize_angle(pose[2] - mean_yaw)) for pose in kept)
    return {
        "pose_xyyaw": [mean_x, mean_y, normalize_angle(mean_yaw)],
        "samples": count, "rejected": len(poses) - count,
        "spread_xy_m": spread_xy, "spread_yaw_rad": spread_yaw,
        "stable": bool(spread_xy <= outlier_xy_m and spread_yaw <= outlier_yaw_rad),
    }


def _component_median(poses: Sequence[Sequence[float]]) -> tuple[float, float, float]:
    values = [sorted(pose[index] for pose in poses) for index in range(2)]
    yaws = sorted(normalize_angle(pose[2]) for pose in poses)
    middle = len(poses) // 2
    if len(poses) % 2:
        return values[0][middle], values[1][middle], yaws[middle]
    return ((values[0][middle - 1] + values[0][middle]) / 2.0,
            (values[1][middle - 1] + values[1][middle]) / 2.0,
            yaws[middle])


def plan_recovery(error: Mapping, xy_tolerance_m: float,
                   yaw_tolerance_rad: float,
                   max_steps: int = 2,
                   gain_xy: float = 1.0, gain_yaw: float = 1.0) -> dict:
    """Turn an arrival error into a bounded sequence of corrective nudges.

    Returns ``steps`` (each a body-frame delta) and the residual that remains if
    every step is applied exactly.  A residual outside the window means the
    cerebellum must ask the brain for a re-observation instead of pretending the
    recovery succeeded.
    """
    if max_steps <= 0:
        raise ValueError("max_steps must be positive")
    dx = -float(error["dx_m"]) * gain_xy
    dy = -float(error["dy_m"]) * gain_xy
    dyaw = -float(error["dyaw_rad"]) * gain_yaw
    steps = []
    remaining_xy = math.hypot(dx, dy)
    remaining_yaw = abs(dyaw)
    for index in range(max_steps):
        if remaining_xy <= 1.0e-9 and remaining_yaw <= 1.0e-9:
            break
        step_xy = math.hypot(dx, dy)
        scale = (MAX_ADJUST_XY_M / step_xy) if step_xy > MAX_ADJUST_XY_M else 1.0
        yaw_scale = (MAX_ADJUST_YAW_RAD / abs(dyaw)) if abs(dyaw) > MAX_ADJUST_YAW_RAD else 1.0
        applied = {"dx_m": dx * scale, "dy_m": dy * scale, "dyaw_rad": dyaw * yaw_scale,
                   "index": index}
        steps.append(applied)
        dx -= applied["dx_m"]
        dy -= applied["dy_m"]
        dyaw -= applied["dyaw_rad"]
        remaining_xy = math.hypot(dx, dy)
        remaining_yaw = abs(dyaw)
        if remaining_xy <= xy_tolerance_m and remaining_yaw <= yaw_tolerance_rad:
            break
    residual_inside = (remaining_xy <= xy_tolerance_m + 1.0e-9
                       and remaining_yaw <= yaw_tolerance_rad + 1.0e-9)
    return {
        "steps": steps,
        "residual_xy_m": remaining_xy,
        "residual_yaw_rad": remaining_yaw,
        "residual_inside_window": residual_inside,
        "requires_reobservation": not residual_inside,
        "initial_error": dict(error),
    }


# ---------------------------------------------------------------------------
# P0 feasibility-map driven task base selection
# ---------------------------------------------------------------------------
TASKS = ("pickup", "delivery")


def _summary_layers(document: Mapping) -> tuple[dict, dict]:
    """Normalise the probe's ``{task, coarse, fine}`` file to (coarse, fine).

    Flat summaries (hand-written fixtures, older runs) are passed through with an
    empty fine layer.
    """
    if isinstance(document.get("coarse"), Mapping):
        return dict(document["coarse"]), dict(document.get("fine") or {})
    return dict(document), {}


def _station_quality(pocket_info: Mapping | None, tolerance: Mapping | None) -> str:
    if not pocket_info or not pocket_info.get("center_feasible"):
        return "infeasible"
    fraction = float(pocket_info.get("feasible_fraction") or 0.0)
    box = tolerance or {}
    dense_box = (float(box.get("dx_m") or 0.0) > 0.0
                 or float(box.get("dy_m") or 0.0) > 0.0
                 or float(box.get("dyaw_rad") or 0.0) > 0.0)
    if fraction >= 0.95 and dense_box:
        return "dense"
    if fraction <= 0.0:
        return "isolated"
    return "fragmented"


def load_task_base_plan(feasibility_dir: Path | str, task: str) -> dict:
    """Read the P0 summary and return the base plan a task should navigate to.

    Preference order:
      1. the densely verified fine-scan centre (the probe refines its own top
         coarse candidate at 1 cm / 0.5 deg resolution);
      2. the robust coarse recommendation (widest wrist freedom + margin);
      3. the exact-orientation recommendation (no wrist adjustment needed);
      4. nominal base, explicitly marked ``fallback=True``.

    ``station_quality`` is the operational verdict from the local neighbourhood:
    ``dense`` (base error is absorbed), ``fragmented`` (only a thin sheet is
    feasible), ``isolated`` (a lucky sample) or ``infeasible``.  A fragmented or
    isolated station must be treated by the task layer as "expect a P3
    adjustment", never as a safe nominal pose.
    """
    if task not in TASKS:
        raise ValueError(f"unknown task: {task}")
    root = Path(feasibility_dir)
    summary_path = root / f"summary_{task}.json"
    document = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    coarse, fine = _summary_layers(document)

    def usable(entry):
        return bool(entry and entry.get("feasible"))

    chosen, source, fallback = None, None, True
    fine_center = fine.get("nominal") or {}
    if usable(fine_center):
        chosen, source, fallback = fine_center, "fine_verified", False
        tolerance = fine.get("nominal_tolerance") or {}
        pocket_info = fine.get("nominal_pocket")
    if chosen is None:
        robust = coarse.get("recommended")
        exact = coarse.get("exact_recommended")
        nominal = coarse.get("nominal")
        if usable(robust):
            chosen, source, fallback = robust, "recommended_robust", False
            tolerance = coarse.get("recommended_tolerance") or {}
            pocket_info = coarse.get("recommended_pocket")
        elif usable(exact):
            chosen, source, fallback = exact, "recommended_exact", False
            tolerance = coarse.get("exact_recommended_tolerance") or {}
            pocket_info = coarse.get("exact_recommended_pocket")
        elif usable(nominal):
            chosen, source, fallback = nominal, "nominal_any_orientation", False
            tolerance = coarse.get("nominal_tolerance") or {}
            pocket_info = coarse.get("nominal_pocket")
        elif coarse.get("recommended_base_xyyaw"):
            chosen = {"base_xyyaw": coarse["recommended_base_xyyaw"], "best": None}
            source, fallback = "recommended_without_window", True
            tolerance, pocket_info = {}, None
        else:
            chosen = {"base_xyyaw": coarse.get("nominal_xyyaw"), "best": None}
            source, fallback = "nominal_without_window", True
            tolerance, pocket_info = {}, None
    best = (chosen or {}).get("best") or {}
    exact_feasible = bool((chosen or {}).get("task_orientation_feasible"))
    return {
        "task": task,
        "source": source,
        "fallback": fallback,
        "base_xyyaw": list(chosen.get("base_xyyaw") or []) or None,
        "exact_task_orientation_feasible": exact_feasible,
        "requires_wrist_yaw_adjustment": bool(not exact_feasible and usable(chosen)),
        "station_quality": _station_quality(pocket_info, tolerance),
        "pocket": pocket_info,
        "joint_margin_rad": best.get("joint_margin_rad"),
        "manipulability_min_sv": best.get("manipulability_min_sv"),
        "tolerance": tolerance,
        "axis_tolerance": (tolerance or {}).get("axis"),
        "feasibility_dir": str(root),
    }


def clamps_for_task(plan: Mapping, default_xy: float = 0.05,
                    default_yaw_rad: float = math.radians(2.0)) -> dict:
    """Confirmation window used to decide whether the base may manipulate.

    We consume at most half of the validated tolerance.  When the feasible set is
    a thin sheet the axis-aligned box collapses; the single-axis reach is then
    the only honest number, and half of it is used.  This window is deliberately
    *not* the navigation goal tolerance: it is the test applied to the measured
    residual before IK is attempted.
    """
    tolerance = plan.get("tolerance") or {}
    axis = tolerance.get("axis") or {}
    dx = float(tolerance.get("dx_m") or 0.0)
    dy = float(tolerance.get("dy_m") or 0.0)
    dyaw = float(tolerance.get("dyaw_rad") or 0.0)
    x_reach = float(axis.get("x_plus") or 0.0) + float(axis.get("x_minus") or 0.0)
    y_reach = float(axis.get("y_plus") or 0.0) + float(axis.get("y_minus") or 0.0)
    yaw_reach = float(axis.get("yaw_plus") or 0.0) + float(axis.get("yaw_minus") or 0.0)
    if dx > 0.0 or dy > 0.0:
        xy = min(default_xy, max(dx, dy) / 2.0)
        source = "p0_half_box"
    elif x_reach > 0.0 or y_reach > 0.0:
        xy = min(default_xy, max(x_reach, y_reach) / 2.0)
        source = "p0_half_axis"
    else:
        xy = default_xy
        source = "default"
    if dyaw > 0.0:
        yaw = min(default_yaw_rad, dyaw / 2.0)
    elif yaw_reach > 0.0:
        yaw = min(default_yaw_rad, yaw_reach / 2.0)
    else:
        yaw = default_yaw_rad
    return {
        "xy_tolerance_m": max(0.005, xy),
        "yaw_tolerance_rad": max(math.radians(0.5), yaw),
        "source": source,
        "p0_box": {"dx_m": dx, "dy_m": dy, "dyaw_rad": dyaw},
        "p0_axis": axis or None,
        "station_quality": plan.get("station_quality"),
    }


def navigation_tolerance(plan: Mapping, default_xy: float = 0.03,
                         default_yaw_rad: float = math.radians(2.0)) -> dict:
    """Goal tolerance for the *navigation* skill (not the manipulation window).

    Arriving within a few centimetres is what a mobile base can actually promise;
    whether that arrival is manipulable is a separate question answered by
    :func:`clamps_for_task` and, if it fails, by the P3 recovery.
    """
    return {
        "xy_tolerance_m": float(default_xy),
        "yaw_tolerance_rad": float(default_yaw_rad),
        "station_quality": plan.get("station_quality"),
        "expect_adjustment": plan.get("station_quality") in ("fragmented", "isolated"),
    }