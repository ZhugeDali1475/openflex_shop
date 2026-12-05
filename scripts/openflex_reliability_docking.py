"""ROS-free D1-b docking/recovery decision for the Stage 8.6 delivery station.

D1-b picks the docking target as the *nearest contact-free feasible* P0 cell
(the P0 plan centre can carry an incidental sweep contact in its record), then
checks the measured arrival against ``clamps_for_task``.  When the residual is
outside that window it executes at most two bounded body-frame nudges
(<= 0.10 m / 5 deg each) and re-checks IK/collision against the P0 feasibility
table after every step.

This module is deliberately ROS-free so the decision can be unit-tested and the
P3 recovery rates can be reproduced without moving a base.  The P0 table is a
*measured* oracle (IK + MuJoCo contact audit from the P0 sweep), not a live
planning result; the probe still runs the authoritative place-planning probe
before executing.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import mobile_cerebellum as mc  # noqa: E402

OUTCOME_DOCKING_READY = 'docking_ready'
OUTCOME_INSIDE_WINDOW = 'inside_window'
OUTCOME_DOCKING_RESIDUAL = 'docking_residual_exceeded'
OUTCOME_NO_FEASIBLE = 'no_feasible_place_base'
OUTCOME_OUTSIDE_SAMPLING = 'docking_outside_p0_sampling'
OUTCOME_NAVIGATION_FAILED = 'docking_navigation_failed'
OUTCOME_MODE_REJECTED = 'docking_mode_rejected'
OUTCOME_SAFETY_STOP = 'safety_stop'
OUTCOME_ODOMETRY_UNAVAILABLE = 'base_odometry_unavailable'

DEFAULT_MAX_STEPS = 2
DEFAULT_LOOKUP_XY_M = 0.03
DEFAULT_LOOKUP_YAW_RAD = math.radians(1.5)

# D1-b target selection: search radius around the P0 plan centre for the nearest
# contact-free feasible cell.  The measured delivery centre can be flagged with
# an incidental MuJoCo contact, so the target is the closest admissible neighbour
# (often the same XY with a small yaw offset; a bounded nudge reaches it).
DEFAULT_TARGET_SEARCH_XY_M = 0.05
DEFAULT_TARGET_SEARCH_YAW_RAD = math.radians(2.0)

# A real P0 row this close to the plan centre already carries the centre's
# measured contact audit; the synthetic centre row must not mask it.
_PLAN_CENTER_PRESENT_XY_M = 0.005
_PLAN_CENTER_PRESENT_YAW_RAD = math.radians(0.5)


def load_feasibility_rows(feasibility_dir, task, plan=None):
    """Load the P0 per-base rows used as the D1-b IK/collision oracle.

    The synthetic ``plan_center`` row is injected only when no real P0 row is
    already close to the centre (same convention as the P3 probe).  When the
    sweep does contain the centre — as the delivery fine/coarse grids do — the
    real row is kept, so its measured ``mujoco_contact_count`` is not masked by
    an assumed contact-free centre.
    """
    if task not in mc.TASKS:
        raise ValueError(f'unknown task: {task}')
    path = Path(feasibility_dir) / f'feasible_region_{task}.csv'
    if not path.is_file():
        raise FileNotFoundError(f'missing P0 feasibility table: {path}')
    rows = []
    with path.open(newline='') as handle:
        for raw in csv.DictReader(handle):
            rows.append({
                'phase': raw['phase'],
                'xyyaw': [round(float(raw['base_x']), 6),
                          round(float(raw['base_y']), 6),
                          round(float(raw['base_yaw']), 6)],
                'offset': [round(float(raw['offset_x']), 6),
                           round(float(raw['offset_y']), 6),
                           round(float(raw['offset_yaw']), 6)],
                'feasible': raw['feasible'] == 'True',
                'task_orientation_feasible':
                    raw['task_orientation_feasible'] == 'True',
                'feasible_attempts': int(raw['feasible_attempts'] or 0),
                'attempt_total': int(raw['attempt_total'] or 0),
                'mujoco_contact_count': int(raw.get('mujoco_contact_count') or 0),
                'base_navigation_contact':
                    raw.get('base_navigation_contact') == 'True',
                'joint_margin_rad': float(raw.get('best_joint_margin_rad') or 0.0),
                'manipulability_min_sv':
                    float(raw.get('best_manipulability_min_sv') or 0.0),
            })
    if plan and plan.get('base_xyyaw'):
        center = [round(float(value), 6) for value in plan['base_xyyaw']]
        present = any(
            math.hypot(row['xyyaw'][0] - center[0], row['xyyaw'][1] - center[1])
            <= _PLAN_CENTER_PRESENT_XY_M
            and abs(mc.normalize_angle(row['xyyaw'][2] - center[2]))
            <= _PLAN_CENTER_PRESENT_YAW_RAD
            for row in rows)
        if not present:
            rows.append({
                'phase': 'plan_center',
                'xyyaw': center,
                'offset': [0.0, 0.0, 0.0],
                'feasible': True,
                'task_orientation_feasible': bool(
                    plan.get('exact_task_orientation_feasible')),
                'feasible_attempts': 1,
                'attempt_total': 1,
                'mujoco_contact_count': 0,
                'base_navigation_contact': False,
                'joint_margin_rad': float(plan.get('joint_margin_rad') or 0.0),
                'manipulability_min_sv':
                    float(plan.get('manipulability_min_sv') or 0.0),
            })
    return rows


def sample_is_feasible(sample):
    """A P0 sample is usable only if IK succeeded and no contact was recorded."""
    if not sample:
        return False
    return bool(sample.get('feasible')
                and not sample.get('base_navigation_contact')
                and int(sample.get('mujoco_contact_count') or 0) <= 0)


def nearest_feasibility(rows, pose, max_xy_m=DEFAULT_LOOKUP_XY_M,
                        max_yaw_rad=DEFAULT_LOOKUP_YAW_RAD):
    """Nearest P0 sample inside the lookup window, else an explicit unsampled."""
    best, best_score = None, None
    for row in rows:
        dx = float(pose[0]) - row['xyyaw'][0]
        dy = float(pose[1]) - row['xyyaw'][1]
        dyaw = mc.normalize_angle(float(pose[2]) - row['xyyaw'][2])
        xy = math.hypot(dx, dy)
        if xy > max_xy_m or abs(dyaw) > max_yaw_rad:
            continue
        score = (xy / max_xy_m) ** 2 + (abs(dyaw) / max_yaw_rad) ** 2
        if best_score is None or score < best_score:
            best, best_score = row, score
    if best is None:
        return {'sampled': False, 'feasible': None, 'sample': None}
    return {'sampled': True, 'feasible': sample_is_feasible(best),
            'sample': best}


def nearest_feasible_cell(rows, pose, max_xy_m=DEFAULT_LOOKUP_XY_M,
                          max_yaw_rad=DEFAULT_LOOKUP_YAW_RAD):
    """Nearest P0 sample that is IK-feasible *and* contact-free within a window.

    ``nearest_feasibility`` reports the nearest sample even when that sample is
    contact-flagged; docking must instead find the nearest admissible neighbour,
    so a centre row with a recorded sweep contact does not fail the station.
    """
    best, best_score = None, None
    best_xy = best_dyaw = None
    for row in rows:
        if not sample_is_feasible(row):
            continue
        dx = float(pose[0]) - row['xyyaw'][0]
        dy = float(pose[1]) - row['xyyaw'][1]
        dyaw = mc.normalize_angle(float(pose[2]) - row['xyyaw'][2])
        xy = math.hypot(dx, dy)
        if xy > max_xy_m or abs(dyaw) > max_yaw_rad:
            continue
        score = (xy / max_xy_m) ** 2 + (abs(dyaw) / max_yaw_rad) ** 2
        if best_score is None or score < best_score:
            best, best_score, best_xy, best_dyaw = row, score, xy, dyaw
    if best is None:
        return None
    return {'sample': best, 'xy_m': best_xy, 'dyaw_rad': best_dyaw,
            'score': best_score}


def select_docking_target(plan, rows, max_xy_m=DEFAULT_TARGET_SEARCH_XY_M,
                          max_yaw_rad=DEFAULT_TARGET_SEARCH_YAW_RAD):
    """Pick the D1-b docking target: nearest contact-free feasible P0 cell.

    ``load_task_base_plan`` selects the P0 nominal centre, but its recorded
    sweep may carry an incidental MuJoCo contact that the strict D1-b oracle
    rejects.  Docking there would turn a successful carry into a needless
    fail-closed, so the target becomes the closest contact-free feasible cell
    (frequently the same XY with a small yaw offset).  If no admissible cell is
    within the search window the station is unusable and the caller must fail
    closed with a named terminal.
    """
    center = [float(value) for value in plan['base_xyyaw']]
    chosen = nearest_feasible_cell(rows, center, max_xy_m, max_yaw_rad)
    center_lookup = nearest_feasibility(rows, center, max_xy_m, max_yaw_rad)
    center_sample = center_lookup.get('sample') or {}
    result = {
        'ok': chosen is not None,
        'outcome': None if chosen is not None else OUTCOME_NO_FEASIBLE,
        'plan_center_xyyaw': center,
        'plan_center_nearest_sample': (
            center_sample.get('phase') if center_lookup.get('sampled') else None),
        'plan_center_nearest_feasible': (
            center_lookup.get('feasible') if center_lookup.get('sampled') else None),
        'plan_center_contact_count': (
            center_sample.get('mujoco_contact_count')
            if center_lookup.get('sampled') else None),
        'search_xy_m': float(max_xy_m),
        'search_yaw_rad': float(max_yaw_rad),
    }
    if chosen is None:
        result.update(target_xyyaw=center, target_source='none')
        return result
    result.update(
        target_xyyaw=[float(value) for value in chosen['sample']['xyyaw']],
        target_source='nearest_contact_free_p0_cell',
        target_phase=chosen['sample'].get('phase'),
        target_offset_xy_m=chosen['xy_m'],
        target_offset_yaw_rad=chosen['dyaw_rad'],
        target_joint_margin_rad=chosen['sample'].get('joint_margin_rad'),
    )
    return result


def plan_docking(current, target, clamps, max_steps=DEFAULT_MAX_STEPS):
    """Decide whether the measured arrival may manipulate, or which nudges follow.

    Returns the whole planned recovery sequence; the probe executes one step at
    a time and recomputes from the *measured* pose after each step.
    """
    window_xy = float(clamps['xy_tolerance_m'])
    window_yaw = float(clamps['yaw_tolerance_rad'])
    error = mc.pose_error(current, target)
    inside = mc.within_window(current, target, window_xy, window_yaw)
    if inside:
        return {'ok': True, 'outcome': OUTCOME_INSIDE_WINDOW, 'inside': True,
                'error': error, 'steps': [], 'recovery': None}
    recovery = mc.plan_recovery(error, window_xy, window_yaw,
                                max_steps=max_steps)
    ok = bool(recovery['steps'])
    return {'ok': ok,
            'outcome': OUTCOME_DOCKING_RESIDUAL if not ok else OUTCOME_INSIDE_WINDOW,
            'inside': False, 'error': error,
            'steps': recovery['steps'], 'recovery': recovery}


def next_adjust_step(current, target, clamps, remaining_steps):
    """Plan the next bounded body-frame nudge from the current measured pose."""
    recovery = mc.plan_recovery(
        mc.pose_error(current, target),
        float(clamps['xy_tolerance_m']), float(clamps['yaw_tolerance_rad']),
        max_steps=max(1, int(remaining_steps)))
    if not recovery['steps']:
        return {'ok': False, 'step': None, 'recovery': recovery}
    return {'ok': True, 'step': recovery['steps'][0], 'recovery': recovery}


def apply_steps_exactly(current, steps):
    """Apply body-frame steps in order (audit/test helper; never moves a base)."""
    pose = list(current)
    for step in steps:
        pose = mc.compose_adjust(
            pose, step['dx_m'], step['dy_m'], step['dyaw_rad'])['target_xyyaw']
    return pose


def classify_docking(inside_window, lookup, steps_used, max_steps):
    """Named D1-b terminal for the final measured/IK check."""
    if not inside_window:
        return OUTCOME_DOCKING_RESIDUAL
    if not lookup.get('sampled'):
        return OUTCOME_OUTSIDE_SAMPLING
    if not lookup.get('feasible'):
        return OUTCOME_NO_FEASIBLE
    return OUTCOME_DOCKING_READY


def summarize_plan(plan):
    """JSON-safe subset of ``load_task_base_plan`` for probe evidence."""
    if not plan:
        return None
    keys = ('task', 'source', 'fallback', 'base_xyyaw',
            'exact_task_orientation_feasible', 'requires_wrist_yaw_adjustment',
            'station_quality', 'joint_margin_rad', 'manipulability_min_sv',
            'tolerance', 'axis_tolerance', 'feasibility_dir')
    return {key: plan.get(key) for key in keys}