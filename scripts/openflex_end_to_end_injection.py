#!/usr/bin/env python3
"""Deterministic, ROS-free failure-injection helpers for the Stage-8 matrix.

This module contains only pure logic:

* deterministic RGB-D frame edits that reproduce the Stage-3 fail-closed
  conditions (``absent`` / ``wrong_class`` / ``occluded`` / ``ambiguous`` /
  ``invalid_depth``) on a *live* frame.  Every edit is applied to a copy and is
  reported verbatim in ``perception_injection`` so the evidence stays auditable;
* registered-slot geometry helpers used by ``derive_stage8_fault_scenes.py`` to
  move the single red product to another slot of the frozen fixture;
* the Stage-8 failure-injection cell table (``MATRIX_CELLS``) and the
  expected/acceptable named terminals used by the driver and tests.

The image contract imports no ROS and performs no motion.  The edit functions
never read the MuJoCo oracle object id: the edit anchor is the *image-derived*
visible candidate (or the authorized selected candidate), exactly as in
``audit_openflex_target_search.py``.
"""

from __future__ import annotations

from copy import deepcopy
import math
from pathlib import Path
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

# Same layout the Stage-3 audit and the Stage-6/7 probes use, so this module is
# importable both inside the sourced ROS environment and in a bare test run.
_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))
sys.path.insert(0, str(_ROOT / "openflex_ws/src/openflex_thesis"))

try:  # importable both under ROS (sourced ws) and in a bare ROS-free test run
    from openflex_roboos_bridge.target_search_contract import (
        CameraIntrinsics,
        CameraPose,
        analyze_frame,
        depth_valid_fraction,
        resolve_search_target,
    )
except ImportError:  # pragma: no cover - the tests add the ws path themselves
    from target_search_contract import (  # type: ignore
        CameraIntrinsics,
        CameraPose,
        analyze_frame,
        depth_valid_fraction,
        resolve_search_target,
    )


RED = (220, 40, 40)
BLUE = (40, 60, 220)
GREY = (150, 150, 150)

# Stage-8 failure-injection categories (the frozen master-plan matrix).  Only the
# Wave-1 subset is executed in this pass; the Wave-2 kinds are declared here so
# the driver/contract is stable.
PERCEPTION_EDITS = ("absent", "wrong_class", "occluded", "ambiguous", "invalid_depth")
WAVE1_PERCEPTION = ("absent", "wrong_class", "occluded", "ambiguous", "invalid_depth")

# Named terminal each edit must produce through the *real* Stage-6 perception
# contract (``analyze_frame`` + ``resolve_search_target``).  ``invalid_depth`` may
# resolve as ``not_authorizable`` (candidate loses its depth) or
# ``target_absent`` (no usable candidate); the depth gate is the authoritative
# refusal and is recorded separately.
EXPECTED_REASONS: Dict[str, Tuple[str, ...]] = {
    "absent": ("target_absent",),
    "wrong_class": ("wrong_class",),
    "occluded": ("target_occluded",),
    "ambiguous": ("ambiguous_candidates",),
    "invalid_depth": ("below_confidence", "not_authorizable", "target_absent",
                      "invalid_depth"),
}

# Wave-1 condition-variable categories (not forced failures): a slot shift or an
# approach-order variation may succeed or fail; both are recorded and counted.
CONDITION_CATEGORIES = ("random_slot", "observation_order")

# Wave-2 forced-failure categories (each must fail closed on a named terminal).
WAVE2_CATEGORIES = ("unreachable_grasp", "navigation_failure", "placement_failure")

# Expected terminal families for the Wave-2 categories.  A trailing ``*`` is a
# prefix family (the exact phase is kept in ``observed_reason``); everything
# else is an exact named terminal.  ``no_candidate_with_reachable_ik`` is the
# real Stage-6 IK gate; the navigation cell injects a goal that is geometrically
# inside the wall/structure clearance, so either the bounded baseline abort or a
# MuJoCo safety stop is the honest terminal; the placement cell's trapped
# release point makes the real place planner reject the plan.
CATEGORY_EXPECTED_REASONS: Dict[str, Tuple[str, ...]] = {
    "unreachable_grasp": ("no_candidate_with_reachable_ik",),
    "navigation_failure": ("approach_failed:unreachable_goal",
                           "approach_failed:mujoco_safety_stop"),
    "placement_failure": ("closed_loop:place_plan_rejected:*",),
}

MATRIX_CELLS: Tuple[Dict[str, str], ...] = (
    {"category": "random_slot", "kind": "scene_variant", "wave": "1"},
    {"category": "observation_order", "kind": "approach_order", "wave": "1"},
    {"category": "target_absent", "kind": "perception_edit", "edit": "absent", "wave": "1"},
    {"category": "wrong_class", "kind": "perception_edit", "edit": "wrong_class", "wave": "1"},
    {"category": "occluded", "kind": "perception_edit", "edit": "occluded", "wave": "1"},
    {"category": "ambiguous", "kind": "perception_edit", "edit": "ambiguous", "wave": "1"},
    {"category": "invalid_depth", "kind": "perception_edit", "edit": "invalid_depth", "wave": "1"},
    {"category": "unreachable_grasp", "kind": "scene_variant", "wave": "2"},
    {"category": "navigation_failure", "kind": "unreachable_goal", "wave": "2"},
    {"category": "placement_failure", "kind": "blocked_delivery", "wave": "2"},
)


# --------------------------------------------------------------------------- #
# Deterministic frame edits (Stage-3 mechanism, reused verbatim)
# --------------------------------------------------------------------------- #
def paint(rgb, depth_mm, center, radius, color, depth_m):
    """Paint a square patch into a *copy* (mutates the arrays passed in)."""
    u, v = int(center[0]), int(center[1])
    radius = int(radius)
    y0, y1 = max(0, v - radius), min(rgb.shape[0], v + radius)
    x0, x1 = max(0, u - radius), min(rgb.shape[1], u + radius)
    rgb[y0:y1, x0:x1] = color
    depth_mm[y0:y1, x0:x1] = int(round(depth_m * 1000))
    return (y0, y1, x0, x1)


def _visible_target_candidate(analysis, color):
    visible = [c for c in analysis.candidates
               if c.color == color and c.visible
               and c.depth_m is not None and c.pose_xyzyaw is not None]
    return visible


def _pick_target_candidate(analysis, resolution, color):
    """Prefer the authorized selected candidate; else the unique visible one."""
    if resolution is not None and getattr(resolution, "selected_candidate_id", None):
        for candidate in analysis.candidates:
            if candidate.candidate_id == resolution.selected_candidate_id:
                return candidate
    visible = _visible_target_candidate(analysis, color)
    if len(visible) != 1:
        return None
    return visible[0]


def _secondary_pixel(center, cover, width, height):
    """Find an in-frame, non-overlapping slot for a second red instance.

    Falls back to smaller second-instance radii so a large target blob near an
    image edge cannot make the ambiguity edit impossible (which would surface as
    a probe exception instead of the intended ``ambiguous_candidates``).
    """
    for radius in (cover, max(8, cover // 2), 8):
        gap = 2 * cover + radius + 4
        for du, dv in ((gap, 0), (-gap, 0), (0, -gap), (0, gap),
                       (gap, gap), (-gap, -gap), (gap, -gap), (-gap, gap)):
            u2, v2 = center[0] + du, center[1] + dv
            if radius <= u2 < width - radius and radius <= v2 < height - radius:
                return (u2, v2), radius
    return None


def _apply_patch_edit(kind, rgb, depth_mm, analysis, resolution, color):
    """Return (edited_rgb, edited_depth, detail, expected_point_map)."""
    target = _pick_target_candidate(analysis, resolution, color)
    if target is None:
        raise ValueError(f"perception edit '{kind}' needs one image-derived target candidate")
    x0, y0, x1, y1 = target.bbox_px
    center = (int((x0 + x1) // 2), int((y0 + y1) // 2))
    cover = max(x1 - x0, y1 - y0) // 2 + 4
    expected_depth = float(target.depth_m)
    anchor = tuple(float(value) for value in target.pose_xyzyaw[:3])
    edited_rgb, edited_depth = rgb.copy(), depth_mm.copy()
    expected_point_map = None

    if kind == "absent":
        paint(edited_rgb, edited_depth, center, cover, GREY, expected_depth + 0.35)
        detail = "grey patch painted 0.35 m behind the image-derived target (target colour cleared)"
    elif kind == "wrong_class":
        paint(edited_rgb, edited_depth, center, cover, BLUE, expected_depth)
        detail = "blue patch painted over the image-derived target (wrong colour class)"
    elif kind == "occluded":
        paint(edited_rgb, edited_depth, center, cover, GREY, expected_depth - 0.25)
        expected_point_map = anchor
        detail = "grey occluder painted 0.25 m in front of the image-derived target anchor"
    elif kind == "ambiguous":
        second = _secondary_pixel(center, cover, rgb.shape[1], rgb.shape[0])
        if second is None:
            raise ValueError("no in-frame space for the second red instance")
        (u2, v2), radius = second
        # A bare red patch can merge with the fixture's red trim into one long
        # stripe, which the extractor's aspect-ratio gate then discards, leaving
        # a single candidate (no ambiguity).  Paint a grey ring first so the
        # synthetic instance is a connected component of its own.
        paint(edited_rgb, edited_depth, (u2, v2), radius + 3, GREY, expected_depth)
        paint(edited_rgb, edited_depth, (u2, v2), radius, RED, expected_depth)
        detail = ("second red instance painted clear of the first with an "
                  f"isolating grey ring (radius={radius}px, "
                  "multi-instance ambiguity)")
    else:  # pragma: no cover - guarded by callers
        raise ValueError(f"unknown patch edit {kind}")
    return edited_rgb, edited_depth, detail, expected_point_map


def edit_and_resolve(kind, ctx, color="red", target_query="红色的快递盒"):
    """Apply a deterministic edit to a captured perception context.

    ``ctx`` is the dict produced by ``OnlineVisualGraspExecuteProbe._detect``
    (``rgb``/``depth_mm``/``intrinsics``/``transform``/``analysis``/
    ``resolution``).  Returns a dict with the edited arrays, the re-analysed
    ``analysis``/``resolution`` and a fully recorded ``perception_injection``
    block.  It never touches the original context in place.
    """
    rgb = np.asarray(ctx["rgb"])
    depth_mm = np.asarray(ctx["depth_mm"])
    intrinsics: CameraIntrinsics = ctx["intrinsics"]
    transform = ctx["transform"]
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    camera_pose = CameraPose((translation.x, translation.y, translation.z),
                             (rotation.x, rotation.y, rotation.z, rotation.w))

    base_analysis = ctx.get("analysis") or analyze_frame(
        rgb, depth_mm, intrinsics, camera_pose, color=color)
    base_resolution = ctx.get("resolution") or resolve_search_target(
        base_analysis, target_query, color=color, object_id=None)

    record = {
        "category": kind,
        "mechanism": "deterministic_frame_edit_on_live_settled_frame",
        "source": "image_derived_candidate_not_registered_slot",
        "edit": None,
        "base_outcome": getattr(base_resolution, "outcome", None),
        "base_reason": getattr(base_resolution, "reason", None),
        "expected_reasons": list(EXPECTED_REASONS.get(kind, ())),
    }

    if kind == "invalid_depth":
        edited_rgb = rgb.copy()
        edited_depth = np.zeros_like(depth_mm)
        detail = "depth channel zeroed on the live frame (invalid-depth variant)"
        edited_analysis = analyze_frame(
            edited_rgb, edited_depth, intrinsics, camera_pose, color=color)
        edited_resolution = resolve_search_target(
            edited_analysis, target_query, color=color, object_id=None)
        live_fraction = float(depth_valid_fraction(depth_mm))
        edited_fraction = float(depth_valid_fraction(edited_depth))
        gate = _active_search_depth_gate(
            live_fraction, edited_fraction, base_analysis, base_resolution,
            edited_analysis, edited_resolution)
        record.update({
            "edit": detail,
            "live_depth_valid_fraction": round(live_fraction, 6),
            "edited_depth_valid_fraction": round(edited_fraction, 6),
            "active_search_depth_gate": gate,
            "observed_reason": getattr(edited_resolution, "reason", None),
            "observed_outcome": getattr(edited_resolution, "outcome", None),
        })
        record["passed"] = (
            edited_fraction == 0.0
            and gate.get("invalid_decision") == "invalid_depth"
            and record["observed_reason"] in EXPECTED_REASONS["invalid_depth"])
        return {
            "rgb": edited_rgb, "depth_mm": edited_depth,
            "analysis": edited_analysis, "resolution": edited_resolution,
            "perception_injection": record,
        }

    edited_rgb, edited_depth, detail, expected_point_map = _apply_patch_edit(
        kind, rgb, depth_mm, base_analysis, base_resolution, color)
    edited_analysis = analyze_frame(
        edited_rgb, edited_depth, intrinsics, camera_pose,
        expected_point_map=expected_point_map, color=color)
    edited_resolution = resolve_search_target(
        edited_analysis, target_query, color=color, object_id=None)
    record.update({
        "edit": detail,
        "expected_point_map": list(expected_point_map) if expected_point_map else None,
        "observed_reason": getattr(edited_resolution, "reason", None),
        "observed_outcome": getattr(edited_resolution, "outcome", None),
    })
    expected = EXPECTED_REASONS.get(kind, ())
    record["passed"] = (
        getattr(edited_resolution, "outcome", None) == "failed"
        and getattr(edited_resolution, "reason", None) in expected)
    return {
        "rgb": edited_rgb, "depth_mm": edited_depth,
        "analysis": edited_analysis, "resolution": edited_resolution,
        "perception_injection": record,
    }


def _active_search_depth_gate(live_fraction, edited_fraction, base_analysis,
                              base_resolution, edited_analysis, edited_resolution):
    """Feed the real frame fractions through the real ``ActiveSearch`` gate.

    Mirrors ``audit_openflex_target_search.depth_gate_probe``: the live fraction
    is accepted and the zeroed variant is refused with the named
    ``invalid_depth`` terminal.  ROS-free.
    """
    from openflex_roboos_bridge.active_search import ActiveSearch
    from openflex_roboos_bridge.shelf_viewpoints import Viewpoint

    now = time.time()
    viewpoint = Viewpoint("stage8_matrix_depth_gate", (0.0, 0.0), 0.0, 0.5, (-0.5, 0.5))
    accepted = ActiveSearch(viewpoints=[viewpoint]).submit(
        viewpoint, frame_timestamp_sec=now, now_sec=now,
        depth_valid_fraction=live_fraction, resolution=base_resolution)
    refused = ActiveSearch(viewpoints=[viewpoint]).submit(
        viewpoint, frame_timestamp_sec=now, now_sec=now,
        depth_valid_fraction=edited_fraction, resolution=edited_resolution)
    return {
        "mode": "active_search_depth_gate",
        "live_decision": accepted.outcome,
        "invalid_decision": refused.outcome,
        "passed": accepted.outcome != "invalid_depth" and refused.outcome == "invalid_depth",
    }


def frame_fraction(depth_mm):
    return float(depth_valid_fraction(depth_mm))


def approach_order_waypoints(pickup_xy_yaw, turn_row_y, offset_m):
    """Pure, safe "observe first" waypoint order for the observation-order cell.

    The extra observation row lies strictly between the normal turn row and the
    pickup viewpoint, so no waypoint is ever beyond ``turn_row_y`` (which would
    push the base into the wall behind the home pose).
    """
    px, py, pyaw = (float(value) for value in pickup_xy_yaw)
    offset = abs(float(offset_m))
    pre_row = min(float(turn_row_y) - offset, float(turn_row_y))
    pre_row = max(pre_row, py + 0.2)
    return [(px, float(turn_row_y), pyaw), (px, pre_row, pyaw), (px, py, pyaw)]


def reason_matches(reason, expected):
    """Match a named terminal against an expected list, allowing ``*`` families."""
    if not reason:
        return False
    for item in expected or ():
        if item == reason:
            return True
        if item.endswith("*") and reason.startswith(item[:-1]):
            return True
    return False


# Real Stage-6 named terminals that can be the root cause of an unreachable or
# otherwise un-graspable target.  The first one recorded by the grasp leg is the
# attributed root cause; the top-level ``upstream_carry_not_successful`` is only
# the propagation of that root cause.
GRASP_ROOT_TERMINALS = (
    "no_candidate_with_reachable_ik",
    "no_visible_candidate",
    "not_authorizable",
    "below_confidence",
    "target_absent",
    "wrong_class",
    "target_occluded",
    "ambiguous_candidates",
)


def grasp_root_cause(report):
    """Return the Stage-6 root-cause terminal recorded by the grasp attempts.

    ``EndToEndProbe`` wraps a failed grasp as ``closed_loop:upstream_carry_not_
    successful``; the actual geometric refusal stays in the grasp attempt's
    ``failure_reasons`` (and in the nested carry/grasp report).  This helper is
    pure so the attribution rule is unit-testable without ROS.
    """
    attempts = report.get("grasp_attempts") or []
    for attempt in reversed(attempts):
        for reason in (attempt.get("failure_reasons") or []):
            if isinstance(reason, str) and reason in GRASP_ROOT_TERMINALS:
                return reason
    closed = report.get("closed_loop") or {}
    grasp = ((closed.get("carry") or {}).get("grasp")) or {}
    for reason in (grasp.get("failure_reasons") or []):
        if isinstance(reason, str) and reason in GRASP_ROOT_TERMINALS:
            return reason
    return None


def unreachable_goal_waypoints(unreachable_goal):
    """A single, deliberately unreachable approach goal (Wave-2 navigation cell).

    The goal lies inside the structure/wall clearance, i.e. the deterministic
    baseline's proportional controller cannot satisfy it without the footprint
    entering a forbidden region.  The baseline is bounded by its own action
    timeout, so the cell ends fail-closed rather than driving forever.
    """
    return [tuple(float(value) for value in unreachable_goal)]


# The frozen delivery surface is the ``thesis_delivery_top`` box (centre
# (-2.40, 3.60, 0.765), half 0.60 x 0.40).  The audited happy-path release
# centre is (-1.8525, 3.5991, 0.86); the blocker is a static box resting on the
# table that occupies that release volume.  It is far behind the delivery base
# (-1.30, 3.60), so the carry leg stays clear; the real place planner's
# MuJoCo environment audit / IK rejects the occupied release point.
DELIVERY_SURFACE_CENTER_TOP = (-2.40, 3.60, 0.765)
DELIVERY_SURFACE_HALF_XY = (0.60, 0.40)
HAPPY_PATH_RELEASE_CENTER = (-1.8525, 3.5991, 0.86)

DEFAULT_DELIVERY_BLOCKER = {
    "name": "stage8_delivery_blocker",
    "center_world_m": (-1.9300, 3.6000, 0.8650),
    "half_size_m": (0.1000, 0.0900, 0.1000),
}


def summarize_place_candidates(probe):
    """Compact per-candidate placement evidence from a place-probe result.

    Keeps the navigation-guard verdict and the contacting body pair, so a
    blocked-delivery cell can show *why* the real planner had no candidate
    (the carried object intersecting the injected static blocker), not just the
    aggregate ``no_valid_base_and_ik_candidate`` terminal.
    """
    if not isinstance(probe, dict):
        return None
    entries = []
    for candidate in probe.get("candidates") or []:
        navigation = candidate.get("navigation") or {}
        entries.append({
            "base_xyyaw": candidate.get("base_xyyaw"),
            "accepted": navigation.get("accepted"),
            "reason": navigation.get("reason"),
            "bodies": navigation.get("bodies"),
            "distance_m": navigation.get("distance_m"),
            "release_rejected": candidate.get("release_rejected"),
        })
    return entries


def validate_delivery_blocker(blocker=None):
    """Keep the blocker resting on the frozen delivery surface and inside it."""
    blocker = blocker or DEFAULT_DELIVERY_BLOCKER
    cx, cy, cz = (float(value) for value in blocker["center_world_m"])
    hx, hy, hz = (float(value) for value in blocker["half_size_m"])
    surface_x, surface_y, surface_top = DELIVERY_SURFACE_CENTER_TOP
    half_x, half_y = DELIVERY_SURFACE_HALF_XY
    errors = []
    if not (surface_x - half_x <= cx - hx and cx + hx <= surface_x + half_x):
        errors.append("blocker x band is not inside the delivery surface")
    if not (surface_y - half_y <= cy - hy and cy + hy <= surface_y + half_y):
        errors.append("blocker y band is not inside the delivery surface")
    if abs((cz - hz) - surface_top) > 0.002:
        errors.append(
            f"blocker bottom {(cz - hz):.4f} is not on the table top {surface_top:.4f}")
    # The blocker must occupy the audited release point's volume, otherwise it
    # would not be a blocked-delivery injection.
    rx, ry, rz = HAPPY_PATH_RELEASE_CENTER
    if not (cx - hx <= rx <= cx + hx and cy - hy <= ry <= cy + hy
            and cz - hz <= rz <= cz + hz):
        errors.append("blocker does not occupy the audited release centre")
    return {"ok": not errors, "errors": errors}


# --------------------------------------------------------------------------- #
# Registered-slot geometry (used by the scene derivation CLI)
# --------------------------------------------------------------------------- #
def object_center_for_product(product, object_half_size_m=(0.035, 0.03, 0.08),
                              support_gap_m=0.003):
    """Replicate the single-red builder's placement for one source product."""
    support = product["support_bounds"]
    bounds = product["world_mesh_bounds"]
    support_center_x = (support["min"][0] + support["max"][0]) / 2.0
    slot_center_y = (bounds["min"][1] + bounds["max"][1]) / 2.0
    z = support["max"][2] + object_half_size_m[2] + support_gap_m
    return (support_center_x, slot_center_y, z)


def validate_object_position(position, product, object_half_size_m=(0.035, 0.03, 0.08),
                             margin_m=0.02):
    """Ensure a derived object stays on its support and inside the slot band."""
    support = product["support_bounds"]
    x, y, z = position
    errors = []
    if not (support["min"][0] - margin_m <= x <= support["max"][0] + margin_m):
        errors.append(f"x={x:.4f} outside support x band")
    if not (support["min"][1] - margin_m <= y <= support["max"][1] + margin_m):
        errors.append(f"y={y:.4f} outside support y band")
    expected_z = support["max"][2] + object_half_size_m[2]
    if abs(z - expected_z) > 0.02:
        errors.append(f"z={z:.4f} not on support top (expected ~{expected_z:.4f})")
    return {"ok": not errors, "errors": errors}


def selected_slots(source_manifest, shelf_id="shelf_group_2", face="neg",
                   levels=(1, 2, 3)):
    products = source_manifest.get("products", [])
    chosen = [p for p in products
              if p.get("shelf_id") == shelf_id and p.get("face") == face
              and p.get("level") in levels]
    chosen.sort(key=lambda p: (p.get("level"), p.get("slot_id", "")))
    return chosen


# --------------------------------------------------------------------------- #
# Matrix cell enumeration
# --------------------------------------------------------------------------- #
def enumerate_cells(wave="1", repeats=3):
    cells = []
    for cell in MATRIX_CELLS:
        if str(cell.get("wave")) != str(wave):
            continue
        for repeat in range(1, repeats + 1):
            entry = dict(cell)
            entry["repeat"] = repeat
            entry["cell_id"] = f"{cell['category']}#{repeat}"
            cells.append(entry)
    return cells


# --------------------------------------------------------------------------- #
# Self-check (ROS-free): synthetic frames, no robot
# --------------------------------------------------------------------------- #
def _synthetic_context():
    width, height = 160, 120
    rgb = np.zeros((height, width, 3), np.uint8)
    rgb[:] = 30
    rgb[40:80, 60:100] = RED
    depth = np.full((height, width), 1000, np.uint16)
    intrinsics = CameraIntrinsics.from_k(
        width, height, [100.0, 0.0, 80.0, 0.0, 100.0, 60.0, 0.0, 0.0, 1.0])
    pose = CameraPose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    analysis = analyze_frame(rgb, depth, intrinsics, pose, color="red")
    resolution = resolve_search_target(analysis, "红色的快递盒", color="red", object_id=None)

    class _T:
        def __init__(self, xyz):
            self.x, self.y, self.z = xyz

    class _R:
        def __init__(self, q):
            self.x, self.y, self.z, self.w = q

    class _Transform:
        def __init__(self):
            self.transform = type("Inner", (), {})()
            self.transform.translation = _T((0.0, 0.0, 0.0))
            self.transform.rotation = _R((0.0, 0.0, 0.0, 1.0))

    return {"rgb": rgb, "depth_mm": depth, "intrinsics": intrinsics,
            "transform": _Transform(), "analysis": analysis, "resolution": resolution}


if __name__ == "__main__":
    ctx = _synthetic_context()
    print("base:", ctx["resolution"].outcome, ctx["resolution"].reason)
    for _kind in PERCEPTION_EDITS:
        result = edit_and_resolve(_kind, ctx)
        rec = result["perception_injection"]
        print(f"{_kind:14s} -> {rec['observed_outcome']}/{rec['observed_reason']} "
              f"passed={rec['passed']}")