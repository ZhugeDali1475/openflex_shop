"""ROS-free logic for the P0 base-pose feasibility map.

The P0 experiment asks a single question:

    For the *exact* grasp / release TCP pose that the task needs, which planar
    base poses can the right arm still solve, and how far can the base drift
    before the task becomes infeasible?

Everything in this module is deterministic, ROS-free and MuJoCo-free so it can
be unit-tested without a simulator.  The probe (``probe_base_pose_feasibility``)
supplies the measured IK/collision rows; this module owns the grid, the
orientation perturbations, the per-base aggregation, the tolerance box and the
CSV/JSON schema.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from typing import Iterable, Mapping, Sequence

import numpy as np


TASKS = ("pickup", "delivery")
# A solution exactly on a joint limit is technically valid but not a usable
# operating point.  The map marks it ``feasible`` only above this margin; the
# raw margin is always recorded so a stricter/looser threshold can be replayed.
FEASIBILITY_MARGIN_RAD = 0.02


# ---------------------------------------------------------------------------
# deterministic grid
# ---------------------------------------------------------------------------
def _levels(span: float, step: float) -> list[float]:
    """Symmetric inclusive levels ``[-span, ..., +span]`` with a fixed step."""
    if not (math.isfinite(span) and math.isfinite(step)) or span < 0 or step <= 0:
        raise ValueError("grid span must be finite and non-negative; step must be positive")
    if span == 0:
        return [0.0]
    count = int(round(span / step))
    if count < 1:
        raise ValueError("grid step is larger than the span")
    if abs(count * step - span) > 1.0e-9:
        raise ValueError("grid span must be an integer multiple of the step")
    return [round(index * step, 9) for index in range(-count, count + 1)]


@dataclass(frozen=True)
class GridSpec:
    """Planar base grid centred on ``center_xyyaw``."""

    center_xyyaw: tuple[float, float, float]
    span_x: float = 0.10
    span_y: float = 0.10
    span_yaw: float = math.radians(5.0)
    step_x: float = 0.05
    step_y: float = 0.05
    step_yaw: float = math.radians(2.5)

    def __post_init__(self) -> None:
        values = (*self.center_xyyaw, self.span_x, self.span_y, self.span_yaw,
                  self.step_x, self.step_y, self.step_yaw)
        if len(self.center_xyyaw) != 3 or not all(math.isfinite(value) for value in values):
            raise ValueError("grid requires a finite (x, y, yaw) centre")
        self.offsets()  # validate span/step consistency at construction time

    def offsets(self) -> tuple[list[float], list[float], list[float]]:
        return (_levels(self.span_x, self.step_x),
                _levels(self.span_y, self.step_y),
                _levels(self.span_yaw, self.step_yaw))

    def poses(self) -> list[tuple[float, float, float]]:
        x_offsets, y_offsets, yaw_offsets = self.offsets()
        cx, cy, cyaw = self.center_xyyaw
        return [(round(cx + dx, 9), round(cy + dy, 9), round(cyaw + dyaw, 9))
                for dx in x_offsets for dy in y_offsets for dyaw in yaw_offsets]

    def count(self) -> int:
        x_offsets, y_offsets, yaw_offsets = self.offsets()
        return len(x_offsets) * len(y_offsets) * len(yaw_offsets)

    def as_dict(self) -> dict:
        return {
            "center_xyyaw": list(self.center_xyyaw),
            "span_x_m": self.span_x, "span_y_m": self.span_y,
            "span_yaw_rad": self.span_yaw, "span_yaw_deg": math.degrees(self.span_yaw),
            "step_x_m": self.step_x, "step_y_m": self.step_y,
            "step_yaw_rad": self.step_yaw, "step_yaw_deg": math.degrees(self.step_yaw),
            "pose_count": self.count(),
        }


def pose_key(base_xyyaw: Sequence[float]) -> tuple[float, float, float]:
    if len(base_xyyaw) != 3 or not all(math.isfinite(value) for value in base_xyyaw):
        raise ValueError("base pose must be a finite (x, y, yaw)")
    return tuple(round(float(value), 9) for value in base_xyyaw)  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# quaternion helpers (xyzw, the ROS convention)
# ---------------------------------------------------------------------------
def normalize_quaternion(quaternion: Sequence[float]) -> tuple[float, float, float, float]:
    values = np.asarray(quaternion, dtype=float)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError("quaternion must be four finite values")
    norm = float(np.linalg.norm(values))
    if norm < 1.0e-9:
        raise ValueError("quaternion must be non-zero")
    values = values / norm
    return tuple(float(value) for value in values)  # type: ignore[return-value]


def quaternion_multiply(left: Sequence[float], right: Sequence[float]) -> tuple[float, float, float, float]:
    lx, ly, lz, lw = normalize_quaternion(left)
    rx, ry, rz, rw = normalize_quaternion(right)
    return normalize_quaternion((
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ))


def quaternion_about_axis(axis: Sequence[float], angle: float) -> tuple[float, float, float, float]:
    values = np.asarray(axis, dtype=float)
    if values.shape != (3,) or not np.isfinite(values).all():
        raise ValueError("axis must be three finite values")
    norm = float(np.linalg.norm(values))
    if norm < 1.0e-9:
        raise ValueError("axis must be non-zero")
    values = values / norm
    half = 0.5 * float(angle)
    sine = math.sin(half)
    return normalize_quaternion((values[0] * sine, values[1] * sine, values[2] * sine, math.cos(half)))


def quaternion_rotate(quaternion: Sequence[float], vector: Sequence[float]) -> tuple[float, float, float]:
    """Rotate a 3-vector by an xyzw quaternion."""
    q = normalize_quaternion(quaternion)
    v = np.asarray(vector, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("vector must be three finite values")
    rotation = quaternion_matrix(q)
    return tuple(float(value) for value in rotation @ v)  # type: ignore[return-value]


def quaternion_matrix(quaternion: Sequence[float]) -> np.ndarray:
    x, y, z, w = normalize_quaternion(quaternion)
    return np.asarray([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def orientation_variants(quaternion_xyzw: Sequence[float],
                         yaw_offsets_rad: Iterable[float]) -> list[dict]:
    """The task orientation plus bounded wrist-yaw perturbations.

    The perturbation is applied about the TCP approach axis (the TCP z axis),
    so it changes the gripper yaw without changing the approach direction.
    This is the degree of freedom a base-placement method may exploit without
    redefining the grasp/release task.
    """
    base = normalize_quaternion(quaternion_xyzw)
    approach = quaternion_rotate(base, (0.0, 0.0, 1.0))
    variants = [{"label": "task_orientation", "offset_yaw_rad": 0.0,
                 "offset_yaw_deg": 0.0, "quaternion_xyzw": list(base)}]
    for offset in yaw_offsets_rad:
        if abs(float(offset)) < 1.0e-12:
            continue
        rotated = quaternion_multiply(
            quaternion_about_axis(approach, float(offset)), base)
        variants.append({
            "label": f"yaw_{math.degrees(offset):+.1f}deg",
            "offset_yaw_rad": float(offset),
            "offset_yaw_deg": math.degrees(float(offset)),
            "quaternion_xyzw": list(rotated),
        })
    return variants


# ---------------------------------------------------------------------------
# per-solution metrics
# ---------------------------------------------------------------------------
def joint_margin(positions: Mapping[str, float],
                 ranges: Mapping[str, Sequence[float]]) -> dict:
    """Distance of each joint to its nearest limit, in radians/metres."""
    per_joint: dict[str, float] = {}
    missing: list[str] = []
    for name, limits in ranges.items():
        if len(limits) != 2 or not all(math.isfinite(value) for value in limits):
            continue
        lower, upper = float(limits[0]), float(limits[1])
        if upper - lower <= 1.0e-9:
            continue
        if name not in positions or not math.isfinite(float(positions[name])):
            missing.append(name)
            continue
        value = float(positions[name])
        per_joint[name] = min(value - lower, upper - value)
    minimum = min(per_joint.values()) if per_joint else None
    minimum_joint = (min(per_joint, key=per_joint.get) if per_joint else None)
    return {
        "min_margin_rad": minimum,
        "min_joint": minimum_joint,
        "joints": per_joint,
        "missing_joints": missing,
    }


def manipulability(jacobian: Sequence[Sequence[float]] | np.ndarray) -> dict:
    """Singular-value summary of a 6xN (or 3xN) TCP Jacobian.

    ``min_singular_value`` mixes translational and rotational rows; the
    translational-only value is reported separately because it is the
    interpretable "weakest Cartesian direction" in metres per radian.
    """
    matrix = np.asarray(jacobian, dtype=float)
    if matrix.ndim != 2 or matrix.shape[0] not in (3, 6) or matrix.shape[1] < 1:
        raise ValueError("Jacobian must be 3xN or 6xN")
    if not np.isfinite(matrix).all():
        raise ValueError("Jacobian must be finite")
    singular = np.linalg.svd(matrix, compute_uv=False)
    smallest = float(singular[-1]) if singular.size else 0.0
    largest = float(singular[0]) if singular.size else 0.0
    translational = (np.linalg.svd(matrix[:3, :], compute_uv=False)
                     if matrix.shape[0] == 6 else singular)
    translational_smallest = float(translational[-1]) if translational.size else 0.0
    return {
        "min_singular_value": smallest,
        "max_singular_value": largest,
        "translational_min_singular_value": translational_smallest,
        "condition_number": (largest / smallest if smallest > 1.0e-9 else None),
        "singular_values": [float(value) for value in singular],
    }


# ---------------------------------------------------------------------------
# aggregation
# ---------------------------------------------------------------------------
def _feasible(row: Mapping) -> bool:
    margin = row.get("joint_margin_rad")
    return bool(row.get("ik_success") and row.get("state_valid")
                and not row.get("mujoco_contact")
                and margin is not None and float(margin) >= FEASIBILITY_MARGIN_RAD)


def row_failure_reason(row: Mapping) -> str | None:
    """Named reason for an infeasible row; keep an explicit reason verbatim."""
    reason = row.get("failure_reason")
    if reason:
        return str(reason)
    if not row.get("ik_success"):
        return "ik_failed"
    if not row.get("state_valid"):
        return "state_invalid"
    if row.get("mujoco_contact"):
        return "mujoco_environment_contact"
    margin = row.get("joint_margin_rad")
    if margin is not None and float(margin) < FEASIBILITY_MARGIN_RAD:
        return "joint_limit_margin"
    return None


def per_base_summary(task: str, base_xyyaw: Sequence[float], rows: Sequence[Mapping],
                     grid: GridSpec) -> dict:
    """Collapse all orientations/seeds tried at one base into one record."""
    if not rows:
        raise ValueError("per-base summary needs at least one row")
    orientation_rows = [row for row in rows if row.get("seed_role") == "primary"]
    orientation_total = len({row.get("orientation_label") for row in orientation_rows})
    feasible_rows = [row for row in rows if _feasible(row)]
    task_orientation_row = next(
        (row for row in rows
         if row.get("orientation_label") == "task_orientation"
         and row.get("seed_role") == "primary"), None)
    best = None
    if feasible_rows:
        best = max(feasible_rows, key=lambda row: (
            float(row.get("joint_margin_rad") or 0.0),
            float(row.get("manipulability_min_sv") or 0.0),
            -abs(float(row.get("offset_yaw_rad") or 0.0)),
        ))
    return {
        "task": task,
        "base_xyyaw": [float(value) for value in base_xyyaw],
        "offset_from_center": [round(float(base_xyyaw[index] - grid.center_xyyaw[index]), 9)
                               for index in range(3)],
        "orientation_total": orientation_total,
        "attempt_total": len(rows),
        "feasible": bool(feasible_rows),
        "feasible_attempts": len(feasible_rows),
        "feasible_orientation_count": len({row.get("orientation_label") for row in feasible_rows}),
        "task_orientation_feasible": bool(task_orientation_row and _feasible(task_orientation_row)),
        "ik_success_count": sum(1 for row in rows if row.get("ik_success")),
        "state_invalid_count": sum(1 for row in rows
                                   if row.get("ik_success") and not row.get("state_valid")),
        "mujoco_contact_count": sum(1 for row in rows if row.get("mujoco_contact")),
        "base_navigation_contact": bool(rows[0].get("base_navigation_contact")),
        "best": None if best is None else {
            "orientation_label": best.get("orientation_label"),
            "offset_yaw_deg": best.get("offset_yaw_deg"),
            "seed_role": best.get("seed_role"),
            "seed_name": best.get("seed_name"),
            "lift_seed": best.get("lift_seed"),
            "joint_margin_rad": best.get("joint_margin_rad"),
            "manipulability_min_sv": best.get("manipulability_min_sv"),
            "translational_min_sv": best.get("translational_min_sv"),
            "condition_number": best.get("condition_number"),
            "tcp_error_m": best.get("tcp_error_m"),
            "tcp_angle_error_deg": best.get("tcp_angle_error_deg"),
        },
        "failure_histogram": _histogram(row_failure_reason(row) for row in rows),
    }


def _histogram(reasons: Iterable) -> dict:
    counts: dict[str, int] = {}
    for reason in reasons:
        if not reason:
            continue
        counts[str(reason)] = counts.get(str(reason), 0) + 1
    return dict(sorted(counts.items()))


def box_tolerance(per_base: Sequence[Mapping], center_xyyaw: Sequence[float],
                  x_levels: Sequence[float], y_levels: Sequence[float],
                  yaw_levels: Sequence[float]) -> dict:
    """Largest symmetric base box around ``center`` whose samples are all feasible.

    The box is axis-aligned in (x, y, yaw).  Only poses actually present in the
    sampled Cartesian grid are checked; the returned half-extents are therefore
    conservative for the discrete experiment (never larger than the sampled box).
    """
    index = {pose_key(entry["base_xyyaw"]): entry for entry in per_base}
    center = pose_key(center_xyyaw)
    if center not in index:
        raise ValueError("tolerance centre is not part of the sampled grid")
    center_entry = index[center]
    axis = _axis_tolerance(index, center)
    if not center_entry.get("feasible"):
        return {
            "center_xyyaw": list(center), "center_feasible": False,
            "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": 0.0, "dyaw_deg": 0.0,
            "sampled_poses_in_box": 1, "all_feasible": False,
            "axis": axis,
        }
    candidates = []
    for hx in sorted({abs(level) for level in x_levels}):
        for hy in sorted({abs(level) for level in y_levels}):
            for hyaw in sorted({abs(level) for level in yaw_levels}):
                inside = [entry for key, entry in index.items()
                          if abs(key[0] - center[0]) <= hx + 1.0e-9
                          and abs(key[1] - center[1]) <= hy + 1.0e-9
                          and abs(key[2] - center[2]) <= hyaw + 1.0e-9]
                all_feasible = bool(inside) and all(entry.get("feasible") for entry in inside)
                if all_feasible:
                    candidates.append((hx, hy, hyaw, len(inside)))
    if not candidates:
        return {
            "center_xyyaw": list(center), "center_feasible": True,
            "dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": 0.0, "dyaw_deg": 0.0,
            "sampled_poses_in_box": 1, "all_feasible": True,
            "axis": axis,
        }

    def volume(item):
        return (item[0] / max(x_levels) if max(x_levels) else 0.0) * \
               (item[1] / max(y_levels) if max(y_levels) else 0.0) * \
               (item[2] / max(yaw_levels) if max(yaw_levels) else 0.0)

    chosen = max(candidates, key=lambda item: (volume(item), item[3], item[0], item[1], item[2]))
    return {
        "center_xyyaw": list(center), "center_feasible": True,
        "dx_m": float(chosen[0]), "dy_m": float(chosen[1]),
        "dyaw_rad": float(chosen[2]), "dyaw_deg": math.degrees(chosen[2]),
        "sampled_poses_in_box": int(chosen[3]), "all_feasible": True,
        "axis": axis,
    }


def _axis_levels(index: Mapping) -> list[list[float]]:
    return [sorted({key[axis] for key in index}) for axis in range(3)]


def _neighbour_keys(index: Mapping, center: tuple[float, float, float],
                    levels: Sequence[Sequence[float]] | None = None) -> list[tuple]:
    """Keys one grid step away on at least one axis (float-drift free)."""
    levels = levels or _axis_levels(index)
    positions = []
    for axis, values in enumerate(levels):
        start = min(range(len(values)), key=lambda i: abs(values[i] - center[axis]))
        positions.append([start + offset for offset in (-1, 0, 1)
                          if 0 <= start + offset < len(values)])
    keys = []
    for ix in positions[0]:
        for iy in positions[1]:
            for iw in positions[2]:
                key = (levels[0][ix], levels[1][iy], levels[2][iw])
                if key != center:
                    keys.append(key)
    return keys


def _axis_tolerance(index: Mapping, center: tuple[float, float, float]) -> dict:
    """Per-axis reach of the feasible set through the centre.

    A rectangular box hides a diagonal feasible sheet (the delivery case): the
    box collapses to zero while each axis alone still tolerates real error.  The
    axis report keeps that information without pretending the corners are safe.
    Walking the sorted grid levels avoids accumulating float error when the
    sampled spacing is not exactly representable.
    """
    result = {}
    levels = _axis_levels(index)
    for name, axis in (("x", 0), ("y", 1), ("yaw", 2)):
        values = levels[axis]
        start = min(range(len(values)), key=lambda i: abs(values[i] - center[axis]))
        for sign, label in ((1, "plus"), (-1, "minus")):
            reach = 0.0
            position = start
            while True:
                position += sign
                if position < 0 or position >= len(values):
                    break
                key = list(center)
                key[axis] = values[position]
                entry = index.get(pose_key(key))
                if entry is None or not entry.get("feasible"):
                    break
                reach = abs(values[position] - center[axis])
            result[f"{name}_{label}"] = reach
    return result


def pocket(per_base: Sequence[Mapping], base_xyyaw: Sequence[float]) -> dict:
    """Local robustness: how many of the sampled 26-neighbours are feasible.

    A base can be feasible yet isolated (every tiny base error leaves the map).
    That distinction is what separates "a station" from "a lucky sample", and it
    is the quantity a docking controller actually cares about.
    """
    index = {pose_key(entry["base_xyyaw"]): entry for entry in per_base}
    center = pose_key(base_xyyaw)
    entry = index.get(center)
    neighbours = feasible = 0
    for key in _neighbour_keys(index, center):
        other = index.get(key)
        if other is None:
            continue
        neighbours += 1
        if other.get("feasible"):
            feasible += 1
    return {
        "neighbours": neighbours,
        "feasible_neighbours": feasible,
        "feasible_fraction": (feasible / neighbours) if neighbours else 0.0,
        "isolated": neighbours > 0 and feasible == 0,
        "center_feasible": bool(entry and entry.get("feasible")),
    }


def _step_for(index: Mapping, position: int) -> float:
    values = sorted({key[position] for key in index})
    if len(values) < 2:
        return 1.0
    steps = [abs(right - left) for left, right in zip(values, values[1:]) if right > left]
    return min(steps) if steps else 1.0


def recommendation(per_base: Sequence[Mapping], nominal_xyyaw: Sequence[float]) -> dict | None:
    """Most robust feasible base: widest wrist freedom, then margin."""
    feasible = [entry for entry in per_base if entry.get("feasible")]
    if not feasible:
        return None
    nominal = pose_key(nominal_xyyaw)

    def score(entry):
        best = entry.get("best") or {}
        distance = math.dist(pose_key(entry["base_xyyaw"])[:2], nominal[:2])
        return (
            int(entry.get("feasible_orientation_count") or 0),
            float(best.get("joint_margin_rad") or 0.0),
            float(best.get("manipulability_min_sv") or 0.0),
            -distance,
            -abs(float(entry["base_xyyaw"][2]) - float(nominal[2])),
        )

    return max(feasible, key=score)


def exact_recommendation(per_base: Sequence[Mapping],
                         nominal_xyyaw: Sequence[float]) -> dict | None:
    """Best base whose *exact* recorded task orientation is feasible."""
    feasible = [entry for entry in per_base
                if entry.get("feasible") and entry.get("task_orientation_feasible")]
    if not feasible:
        return None
    nominal = pose_key(nominal_xyyaw)

    def score(entry):
        best = entry.get("best") or {}
        distance = math.dist(pose_key(entry["base_xyyaw"])[:2], nominal[:2])
        return (
            float(best.get("joint_margin_rad") or 0.0),
            float(best.get("manipulability_min_sv") or 0.0),
            -distance,
            -abs(float(entry["base_xyyaw"][2]) - float(nominal[2])),
        )

    return max(feasible, key=score)


def summarize(task: str, per_base: Sequence[Mapping], grid: GridSpec) -> dict:
    nominal_key = pose_key(grid.center_xyyaw)
    nominal = next((entry for entry in per_base
                    if pose_key(entry["base_xyyaw"]) == nominal_key), None)
    best = recommendation(per_base, grid.center_xyyaw)
    exact = exact_recommendation(per_base, grid.center_xyyaw)
    x_levels, y_levels, yaw_levels = grid.offsets()
    nominal_tolerance = box_tolerance(per_base, grid.center_xyyaw,
                                      x_levels, y_levels, yaw_levels)
    best_tolerance = (box_tolerance(per_base, best["base_xyyaw"],
                                    x_levels, y_levels, yaw_levels)
                      if best is not None else None)
    exact_tolerance = (box_tolerance(per_base, exact["base_xyyaw"],
                                     x_levels, y_levels, yaw_levels)
                       if exact is not None else None)
    nominal_pocket = pocket(per_base, grid.center_xyyaw)
    best_pocket = (pocket(per_base, best["base_xyyaw"]) if best is not None else None)
    exact_pocket = (pocket(per_base, exact["base_xyyaw"]) if exact is not None else None)
    feasible_bases = [entry for entry in per_base if entry.get("feasible")]
    task_orientation_bases = [entry for entry in per_base
                              if entry.get("task_orientation_feasible")]
    return {
        "task": task,
        "nominal_xyyaw": list(grid.center_xyyaw),
        "nominal": nominal,
        "nominal_feasible": bool(nominal and nominal.get("feasible")),
        "nominal_task_orientation_feasible": bool(
            nominal and nominal.get("task_orientation_feasible")),
        "grid": grid.as_dict(),
        "sampled_bases": len(per_base),
        "feasible_bases": len(feasible_bases),
        "feasible_base_fraction": (len(feasible_bases) / len(per_base) if per_base else 0.0),
        "task_orientation_feasible_bases": len(task_orientation_bases),
        "task_orientation_feasible_fraction": (
            len(task_orientation_bases) / len(per_base) if per_base else 0.0),
        "nominal_tolerance": nominal_tolerance,
        "recommended_base_xyyaw": (None if best is None else list(best["base_xyyaw"])),
        "recommended": best,
        "recommended_task_orientation_feasible": bool(
            best and best.get("task_orientation_feasible")),
        "recommended_tolerance": best_tolerance,
        "exact_recommended_base_xyyaw": (
            None if exact is None else list(exact["base_xyyaw"])),
        "exact_recommended": exact,
        "exact_recommended_tolerance": exact_tolerance,
        "nominal_pocket": nominal_pocket,
        "recommended_pocket": best_pocket,
        "exact_recommended_pocket": exact_pocket,
        "failure_histogram": _histogram(
            reason for entry in per_base for reason, count in
            (entry.get("failure_histogram") or {}).items() for _ in range(count)),
    }


def flatten_rows(task: str, phase: str, rows: Sequence[Mapping]) -> list[dict]:
    """Stable CSV rows (one per attempted base/orientation/seed)."""
    output = []
    for row in rows:
        output.append({
            "task": task,
            "phase": phase,
            "base_x": float(row["base_xyyaw"][0]),
            "base_y": float(row["base_xyyaw"][1]),
            "base_yaw": float(row["base_xyyaw"][2]),
            "offset_x": float(row.get("offset_from_center", [0.0, 0.0, 0.0])[0]),
            "offset_y": float(row.get("offset_from_center", [0.0, 0.0, 0.0])[1]),
            "offset_yaw": float(row.get("offset_from_center", [0.0, 0.0, 0.0])[2]),
            "orientation_label": row.get("orientation_label"),
            "offset_yaw_deg": row.get("offset_yaw_deg"),
            "seed_role": row.get("seed_role"),
            "lift_seed": row.get("lift_seed"),
            "ik_success": bool(row.get("ik_success")),
            "state_valid": bool(row.get("state_valid")),
            "mujoco_contact": bool(row.get("mujoco_contact")),
            "base_navigation_contact": bool(row.get("base_navigation_contact")),
            "feasible": _feasible(row),
            "joint_margin_rad": row.get("joint_margin_rad"),
            "joint_margin_joint": row.get("joint_margin_joint"),
            "min_singular_value": row.get("manipulability_min_sv"),
            "translational_min_singular_value": row.get("translational_min_sv"),
            "condition_number": row.get("condition_number"),
            "tcp_error_m": row.get("tcp_error_m"),
            "tcp_angle_error_deg": row.get("tcp_angle_error_deg"),
            "failure_reason": row_failure_reason(row),
        })
    return output


# ---------------------------------------------------------------------------
# provenance helpers
# ---------------------------------------------------------------------------
def sha256_file(path) -> str | None:
    try:
        return hashlib.sha256(open(path, "rb").read()).hexdigest()
    except OSError:
        return None


def canonical_json(data) -> str:
    return json.dumps(data, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def reference_hashes(reference: Mapping) -> dict:
    """Hash every file listed in a reference provenance block."""
    hashes = {}
    for label, path in (reference.get("provenance") or {}).items():
        hashes[label] = {"path": str(path), "sha256": sha256_file(path)}
    return hashes