"""ROS-free contract tests for the Stage 8.6 D2 standoff / close split.

D2 cannot meet the plan's literal 0.3-0.5 m Nav2 standoff on this map: the
delivery station is 0.83 m from the corridor row, Nav2's shelf-adjacent
localization degrades, and the audited P3 budget is <= 2 x 0.10 m.  The contract
records that deviation and refuses any split whose bounds are exceeded.
"""

import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))

import mobile_cerebellum as mc  # noqa: E402
import openflex_nav_standoff as d2  # noqa: E402

# The audited D1-e delivery cell (Stage 8.6 run1 best cell).
STATION = [-1.31, 3.53, 3.246312]


def test_nominal_split_is_bounded_and_records_spec_deviation():
    plan = d2.plan_standoff_close(STATION)
    assert plan['ok'] is True
    assert plan['standoff_xyyaw'] == pytest.approx([-1.31, 2.70, 3.246312])
    assert plan['approach_xyyaw'][:2] == pytest.approx([-1.31, 3.38])
    assert plan['gap_m'] == pytest.approx(0.83)
    assert plan['final_leg_m'] == pytest.approx(0.68)
    assert plan['p3_budget_m'] == pytest.approx(0.15)
    assert plan['p3_budget_m'] < d2.P3_MAX_STEPS * d2.P3_STEP_XY_M
    # The literal band is not reachable; it must be recorded, not hidden.
    assert plan['standoff_distance_in_plan_literal_band'] is False
    assert 'standoff_distance_out_of_plan_literal_band' in plan['deviations']
    assert plan['final_leg_m'] <= plan['bounds']['max_final_leg_m'] + 1.0e-12


def test_oversized_final_leg_is_a_named_refusal():
    plan = d2.plan_standoff_close(STATION, max_final_leg_m=0.50)
    assert plan['ok'] is False
    assert plan['reason'] == 'final_leg_exceeds_bound'


def test_p3_budget_beyond_two_steps_is_refused():
    plan = d2.plan_standoff_close(STATION, p3_budget_m=0.30)
    assert plan['ok'] is False
    assert plan['reason'] == 'p3_budget_exceeds_two_bounded_steps'
    assert 'p3_budget_exceeds_two_bounded_steps' in plan['deviations']


def test_station_not_beyond_corridor_row_is_unparseable():
    plan = d2.plan_standoff_close([-1.31, 2.70, 0.0])
    assert plan['ok'] is False
    assert plan['outcome'] == d2.OUTCOME_GEOMETRY_UNPARSEABLE


def test_non_finite_station_is_unparseable():
    plan = d2.plan_standoff_close([math.nan, 3.53, 0.0])
    assert plan['ok'] is False
    assert plan['reason'] == 'station_xyyaw_not_finite'


@pytest.mark.parametrize('outcome,expected', [
    (mc.OUTCOME_CANCELLED, d2.OUTCOME_NAV2_NO_VALID_PATH),
    (mc.OUTCOME_ABORTED, d2.OUTCOME_NAV2_GOAL_ABORTED),
    (mc.OUTCOME_TIMEOUT, d2.OUTCOME_STANDOFF_TIMEOUT),
    (mc.OUTCOME_SAFETY_STOP, d2.OUTCOME_SAFETY_STOP),
])
def test_standoff_outcome_mapping(outcome, expected):
    assert d2.classify_standoff({'outcome': outcome}) == expected


def test_standoff_arrived_within_transit_tolerance_is_ready():
    # The Stage-8.6 D2 recon reached exactly this pose (action succeeded but
    # ~6.1 cm outside the requested 0.05 m; Nav2's own goal checker is 0.06 m).
    report = {'outcome': mc.OUTCOME_ARRIVED_OUT_OF_TOLERANCE,
              'measured_xyyaw': [-1.2738, 2.7492, 3.2093],
              'target_xyyaw': [-1.31, 2.70, 3.246312]}
    assert d2.classify_standoff(
        report, [-1.31, 2.70, 3.246312]) == d2.OUTCOME_STANDOFF_READY


def test_standoff_arrived_but_far_is_named_timeout():
    report = {'outcome': mc.OUTCOME_ARRIVED_OUT_OF_TOLERANCE,
              'measured_xyyaw': [-1.10, 2.55, 3.20],
              'target_xyyaw': [-1.31, 2.70, 3.246312]}
    assert d2.classify_standoff(
        report, [-1.31, 2.70, 3.246312]) == d2.OUTCOME_STANDOFF_TIMEOUT


def test_standoff_empty_report_is_named_not_silent():
    assert d2.classify_standoff(None) == d2.OUTCOME_NAV2_NO_VALID_PATH


def test_final_leg_reached_and_failed():
    reached = {'measured_xyyaw': [-1.31, 3.33, 3.246312],
               'target_xyyaw': [-1.31, 3.33, 3.246312]}
    assert d2.classify_final_leg(reached) == mc.OUTCOME_ARRIVED
    missed = {'measured_xyyaw': [-1.31, 3.20, 3.246312],
              'target_xyyaw': [-1.31, 3.33, 3.246312]}
    assert d2.classify_final_leg(missed) == d2.OUTCOME_FINAL_LEG_FAILED
    assert d2.classify_final_leg(None) == d2.OUTCOME_FINAL_LEG_FAILED


def test_close_classification_names_exhaustion_and_safety():
    assert d2.classify_close(True, 0) == d2.OUTCOME_CLOSE_READY
    assert d2.classify_close(False, 2) == d2.OUTCOME_ADJUST_EXHAUSTED
    assert d2.classify_close(False, 1) == d2.OUTCOME_CLOSE_RESIDUAL
    assert d2.classify_close(False, 0, safety_stop=True) == d2.OUTCOME_SAFETY_STOP


def test_close_steps_use_the_p3_sign_convention():
    # current slightly *below* the target: applying the step must move the base
    # *towards* the target (an earlier sign bug drove it away).
    current = [-1.31, 3.35, 3.246312]
    target = [-1.31, 3.53, 3.246312]
    clamps = {'xy_tolerance_m': 0.005, 'yaw_tolerance_rad': math.radians(0.5)}
    plan = d2.plan_close_steps(current, target, clamps, max_steps=2)
    assert plan['ok'] is True
    step = plan['step']
    assert math.hypot(step['dx_m'], step['dy_m']) <= mc.MAX_ADJUST_XY_M + 1.0e-12
    composed = mc.compose_adjust(current, step['dx_m'], step['dy_m'],
                                 step['dyaw_rad'])['target_xyyaw']
    assert abs(composed[1] - target[1]) < abs(current[1] - target[1])


def test_acceptance_requires_all_three_and_no_safety_stop():
    good = d2.d2_acceptance(d2.OUTCOME_STANDOFF_READY, d2.OUTCOME_CLOSE_READY, True)
    assert good['accept'] is True
    assert d2.d2_acceptance(d2.OUTCOME_NAV2_GOAL_ABORTED,
                            d2.OUTCOME_CLOSE_READY, True)['accept'] is False
    assert d2.d2_acceptance(d2.OUTCOME_STANDOFF_READY,
                            d2.OUTCOME_ADJUST_EXHAUSTED, True)['accept'] is False
    assert d2.d2_acceptance(d2.OUTCOME_STANDOFF_READY,
                            d2.OUTCOME_CLOSE_READY, False)['accept'] is False
    assert d2.d2_acceptance(d2.OUTCOME_STANDOFF_READY, d2.OUTCOME_CLOSE_READY,
                            True, safety_stop=True)['accept'] is False
