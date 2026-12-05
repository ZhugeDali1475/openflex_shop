"""ROS-free contract tests for the Stage 8.6 D1-e place-plan candidate ranking.

D1-e keeps the D1-b admissibility gate and window, but ranks the admissible P0
cells by a combined joint-margin / manipulability score and returns a bounded
(<= 4) ordered candidate list -- so the plan is attempted from the
best-conditioned cell instead of the first/near one.
"""

import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))

import openflex_reliability_candidates as cand  # noqa: E402

CENTER = [-1.30, 3.55, 3.228859117]


def _row(x, y, yaw, margin, manip, feasible=True, contact=0):
    return {
        'xyyaw': [x, y, yaw],
        'feasible': feasible,
        'base_navigation_contact': False,
        'mujoco_contact_count': contact,
        'joint_margin_rad': margin,
        'manipulability_min_sv': manip,
    }


def test_rank_prefers_best_margin_over_nearest():
    rows = [
        _row(-1.30, 3.55, CENTER[2], 0.02, 0.15),   # nearest, worst margin
        _row(-1.31, 3.53, CENTER[2] + 0.0175, 0.11, 0.15),  # 2.2 cm, best margin
    ]
    ranked = cand.rank_candidate_cells(rows, CENTER, 0.05, math.radians(2.0))
    assert ranked[0]['xyyaw'][:2] == [-1.31, 3.53]
    assert ranked[0]['joint_margin_rad'] == pytest.approx(0.11)


def test_rank_excludes_contacts_and_out_of_window_cells():
    rows = [
        _row(-1.30, 3.55, CENTER[2], 0.09, 0.2, contact=1),  # contact-flagged
        _row(-1.30, 3.55, CENTER[2], 0.09, 0.2, feasible=False),
        _row(-1.45, 3.55, CENTER[2], 0.30, 0.3),  # 15 cm: outside window
        _row(-1.32, 3.54, CENTER[2], 0.04, 0.2),  # admissible
    ]
    ranked = cand.rank_candidate_cells(rows, CENTER, 0.05, math.radians(2.0))
    assert [cell['xyyaw'][:2] for cell in ranked] == [[-1.32, 3.54]]


def test_candidate_sequence_is_bounded_and_score_ordered():
    rows = [
        _row(-1.30, 3.55, CENTER[2], 0.01, 0.10),
        _row(-1.31, 3.54, CENTER[2], 0.02, 0.11),
        _row(-1.32, 3.54, CENTER[2], 0.03, 0.12),
        _row(-1.31, 3.53, CENTER[2], 0.04, 0.13),
        _row(-1.32, 3.55, CENTER[2], 0.05, 0.14),
    ]
    selection = cand.select_best_cell(rows, CENTER, 0.05, math.radians(2.0),
                                      limit=4)
    assert selection['ok'] is True
    assert selection['candidate_count'] == 4
    sequence = cand.candidate_sequence(selection)
    assert len(sequence) == 4
    scores = [c['score'] for c in selection['candidates']]
    assert scores == sorted(scores, reverse=True)
    # The best-margin cell is first.
    assert selection['target_joint_margin_rad'] == pytest.approx(0.05)


def test_select_best_cell_reports_provenance():
    rows = [_row(-1.31, 3.53, CENTER[2] + 0.0175, 0.11, 0.15)]
    selection = cand.select_best_cell(rows, CENTER, 0.05, math.radians(2.0))
    assert selection['target_source'] == \
        'best_joint_margin_manipulability_cell'
    assert selection['target_xyyaw'] == [-1.31, 3.53, CENTER[2] + 0.0175]
    assert selection['target_joint_margin_rad'] == pytest.approx(0.11)
    assert selection['target_manipulability_min_sv'] == pytest.approx(0.15)
    assert selection['candidate_count'] == 1


def test_select_best_cell_fails_closed_without_admissible_cell():
    rows = [_row(-1.30, 3.55, CENTER[2], 0.09, 0.2, contact=1)]
    selection = cand.select_best_cell(rows, CENTER, 0.05, math.radians(2.0))
    assert selection['ok'] is False
    assert selection['outcome'] == cand.OUTCOME_NO_CANDIDATE
    assert cand.candidate_sequence(selection) == []


def test_annotate_place_result_names_ready_and_rejected_terminals():
    rows = [
        _row(-1.31, 3.53, CENTER[2], 0.11, 0.15),
        _row(-1.30, 3.55, CENTER[2], 0.02, 0.10),
    ]
    selection = cand.select_best_cell(rows, CENTER, 0.05, math.radians(2.0))
    state = {
        'selection': selection,
        'max_candidates': 4,
        'candidate_sequence': cand.candidate_sequence(selection),
    }
    ready = cand.annotate_place_result(
        {'place_paths_valid': True}, True, state)
    assert ready['d1e_outcome'] == 'place_plan_ready'
    assert ready['d1e_candidate_count'] == 2
    assert ready['d1e_max_candidates'] == 4
    assert ready['d1e_candidate_sequence'] == cand.candidate_sequence(selection)
    rejected = cand.annotate_place_result(
        {'place_paths_valid': False, 'blocked_at': 'no_valid_base_and_ik_candidate'},
        True, state)
    assert rejected['d1e_outcome'] == cand.OUTCOME_PLACE_PLAN_REJECTED
    # Disabled D1-e leaves the frozen result untouched.
    untouched = {'place_paths_valid': False, 'blocked_at': 'x'}
    assert cand.annotate_place_result(untouched, False, state) is untouched


def test_annotate_attempts_marks_each_dry_run_attempt():
    rows = [
        _row(-1.31, 3.53, CENTER[2], 0.11, 0.15),
        _row(-1.30, 3.55, CENTER[2], 0.02, 0.10),
    ]
    selection = cand.select_best_cell(rows, CENTER, 0.05, math.radians(2.0))
    state = {
        'selection': selection,
        'max_candidates': 4,
        'candidate_sequence': cand.candidate_sequence(selection),
    }
    attempts = [
        {'place_paths_valid': False, 'blocked_at': 'place_collision_audit'},
        {'place_paths_valid': True, 'blocked_at': None},
    ]
    annotated = cand.annotate_attempts(attempts, True, state)
    assert [a['d1e_attempt'] for a in annotated] == [0, 1]
    assert annotated[0]['d1e_outcome'] == cand.OUTCOME_PLACE_PLAN_REJECTED
    assert annotated[1]['d1e_outcome'] == 'place_plan_ready'
    assert annotated[1]['d1e_candidate_count'] == 2
    assert annotated[1]['d1e_max_candidates'] == 4
    # Disabled D1-e leaves the frozen attempt records untouched.
    plain = [{'place_paths_valid': False}]
    assert cand.annotate_attempts(plain, False, state) is plain
