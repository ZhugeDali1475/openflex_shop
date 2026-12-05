"""ROS-free D1-e place-plan candidate selection (P0 joint margin / manipulability).

D1-b docks to the *nearest* contact-free feasible P0 cell, which minimises base
travel.  The delivery station is P0-``fragmented``: several admissible cells sit
inside the same bounded docking window, yet their measured joint-limit margin
differs by more than 2x, so the nearest cell can be the worst-conditioned one.

D1-e keeps the D1-b admissibility gate and the same bounded window untouched --
it never widens what counts as feasible -- but *ranks* the admissible cells by a
combined joint-margin / manipulability score and returns a bounded (``<= 4``)
ordered candidate list.  The probe then attempts the plan from the
best-conditioned cell instead of the first/near one, and a rejected plan can fall
through the remaining candidates (the bounded dry-run retries) instead of
repeating the same deterministic rejection.

This module is deliberately ROS-free so the ranking is unit-testable.  It only
reorders cells the oracle already accepts.
"""

from __future__ import annotations

from copy import deepcopy
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import mobile_cerebellum as mc  # noqa: E402
from openflex_reliability_docking import sample_is_feasible  # noqa: E402

# Bounded candidate set: at most this many ordered candidates are returned for
# the bounded dry-run retries (the frozen ``PLACE_PLAN_ATTEMPTS`` is 4).
DEFAULT_MAX_CANDIDATES = 4
# Joint-margin is the primary conditioning signal; manipulability breaks near
# ties.  Both are normalised over the admissible set before combining so the
# weights are scale-free.
MARGIN_WEIGHT = 0.6
MANIPULABILITY_WEIGHT = 0.4

OUTCOME_BEST_CELL = 'best_joint_margin_cell'
OUTCOME_NO_CANDIDATE = 'no_candidate_cell'
# D1-e: named terminal once the bounded (<=4) dry-run retries over the ranked
# candidate cells are exhausted without a valid place path.
OUTCOME_PLACE_PLAN_REJECTED = 'place_plan_rejected'


def _unit(value, low, high):
    if high - low <= 1e-12:
        return 1.0
    return (value - low) / (high - low)


def score_cells(cells):
    """Attach a normalised ``score`` to each admissible cell (higher is better)."""
    margins = [cell['row']['joint_margin_rad'] for cell in cells]
    manips = [cell['row']['manipulability_min_sv'] for cell in cells]
    margin_low, margin_high = min(margins), max(margins)
    manip_low, manip_high = min(manips), max(manips)
    for cell in cells:
        row = cell['row']
        cell['score'] = (
            MARGIN_WEIGHT * _unit(row['joint_margin_rad'], margin_low, margin_high)
            + MANIPULABILITY_WEIGHT * _unit(
                row['manipulability_min_sv'], manip_low, manip_high))
        cell['joint_margin_rad'] = float(row['joint_margin_rad'])
        cell['manipulability_min_sv'] = float(row['manipulability_min_sv'])
        cell['xyyaw'] = [float(value) for value in row['xyyaw']]
    return cells


def rank_candidate_cells(rows, center, max_xy_m, max_yaw_rad,
                         limit=DEFAULT_MAX_CANDIDATES):
    """Order admissible P0 cells by joint-margin/manipulability within a window.

    Admissibility is exactly the D1-b gate (``sample_is_feasible``) plus the same
    ``max_xy_m`` / ``max_yaw_rad`` window around the P0 plan centre.  Cells are
    ranked by score (descending), then by proximity (ascending) to break ties.
    """
    cells = []
    for row in rows:
        if not sample_is_feasible(row):
            continue
        xy = math.hypot(float(center[0]) - row['xyyaw'][0],
                        float(center[1]) - row['xyyaw'][1])
        dyaw = abs(mc.normalize_angle(float(center[2]) - row['xyyaw'][2]))
        if xy > max_xy_m or dyaw > max_yaw_rad:
            continue
        cells.append({'row': row, 'xy_m': xy, 'dyaw_rad': dyaw})
    if not cells:
        return []
    score_cells(cells)
    cells.sort(key=lambda cell: (-cell['score'], cell['xy_m'], cell['dyaw_rad']))
    return cells[:int(limit)]


def select_best_cell(rows, center, max_xy_m, max_yaw_rad,
                     limit=DEFAULT_MAX_CANDIDATES):
    """Pick the best joint-margin/manipulability cell and list the candidates."""
    ranked = rank_candidate_cells(rows, center, max_xy_m, max_yaw_rad, limit)
    result = {
        'ok': bool(ranked),
        'outcome': OUTCOME_BEST_CELL if ranked else OUTCOME_NO_CANDIDATE,
        'plan_center_xyyaw': [float(value) for value in center],
        'search_xy_m': float(max_xy_m),
        'search_yaw_rad': float(max_yaw_rad),
        'max_candidates': int(limit),
        'candidate_count': len(ranked),
        'candidates': [
            {'xyyaw': cell['xyyaw'],
             'score': float(cell['score']),
             'joint_margin_rad': cell['joint_margin_rad'],
             'manipulability_min_sv': cell['manipulability_min_sv'],
             'offset_xy_m': float(cell['xy_m']),
             'offset_yaw_rad': float(cell['dyaw_rad'])}
            for cell in ranked],
    }
    if not ranked:
        result.update(target_xyyaw=[float(value) for value in center],
                      target_source='none')
        return result
    best = ranked[0]
    result.update(
        target_xyyaw=list(best['xyyaw']),
        target_source='best_joint_margin_manipulability_cell',
        target_score=float(best['score']),
        target_joint_margin_rad=best['joint_margin_rad'],
        target_manipulability_min_sv=best['manipulability_min_sv'],
        target_offset_xy_m=float(best['xy_m']),
        target_offset_yaw_rad=float(best['dyaw_rad']),
    )
    return result


def candidate_sequence(selection):
    """Ordered ``[x, y, yaw]`` candidates for the bounded dry-run retries."""
    if not selection or not selection.get('ok'):
        return []
    return [list(candidate['xyyaw']) for candidate in selection['candidates']]


def annotate_place_result(result, enabled, state):
    """Record the bound-ranked candidate plan and name an exhausted plan.

    The bounded (``<= 4``) dry-run retries themselves stay in the frozen
    ``place_planning_attempts`` list (one record per attempt); this only
    annotates which bound-ranked candidate set was tried and names the
    exhausted plan ``place_plan_rejected`` instead of leaving the frozen
    terminal ambiguous.  Pure helper so the naming contract is unit-testable.
    """
    if not enabled or not isinstance(result, dict):
        return result
    state = state or {}
    selection = state.get('selection') or {}
    result['d1e_candidate_count'] = selection.get('candidate_count')
    result['d1e_max_candidates'] = state.get('max_candidates')
    result['d1e_candidate_sequence'] = deepcopy(state.get('candidate_sequence'))
    if result.get('place_paths_valid'):
        result['d1e_outcome'] = 'place_plan_ready'
    else:
        result['d1e_outcome'] = OUTCOME_PLACE_PLAN_REJECTED
    return result


def annotate_attempts(attempts, enabled, state):
    """Attach the D1-e bound-ranked candidate record to each dry-run attempt.

    The frozen retry loop records one summary per attempt in
    ``place_planning_attempts``; this augments each record with the bound
    candidate set and a named per-attempt terminal so the whole attempt history
    -- including which attempt succeeded and why earlier ones were rejected --
    is recomputable from the run report.
    """
    if not enabled or not isinstance(attempts, list):
        return attempts
    state = state or {}
    selection = state.get('selection') or {}
    sequence = candidate_sequence(selection)
    bounded = state.get('max_candidates')
    for index, attempt in enumerate(attempts):
        if not isinstance(attempt, dict):
            continue
        attempt['d1e_attempt'] = index
        attempt['d1e_candidate_count'] = selection.get('candidate_count')
        attempt['d1e_max_candidates'] = bounded
        attempt['d1e_candidate_sequence'] = deepcopy(sequence)
        attempt['d1e_outcome'] = (
            'place_plan_ready' if attempt.get('place_paths_valid')
            else OUTCOME_PLACE_PLAN_REJECTED)
    return attempts
