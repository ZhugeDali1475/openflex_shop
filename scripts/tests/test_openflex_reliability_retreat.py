"""ROS-free contract tests for the Stage 8.6 D1-a vertical-extraction retreat.

The pure helpers must reproduce the released pose from the frozen Stage-7
artifact and prove that the shifted reverse-retrace starts exactly at the
measured lifted pose, because the frozen executor rejects any start drift over
0.02 m.
"""

import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))

import openflex_reliability_geometry as g  # noqa: E402


# Stage-7 run6 audited place-end joint state (lift_joint first).
PLACE_END = [
    -0.24943839854700492, 0.8241070019135969, 0.00022031917509103912,
    -0.12721271464180564, 1.6283350760495954, 1.1687459437291368,
    0.683896581164487, -1.2481110896260472,
]
# The same audited place plan starts at this transport/preplace posture.
PLAN_START = [
    -0.46287223697973107, -0.5673102170635709, 3.199259990508979,
    1.501188863955821, 0.6677619767846436, 1.351167191650075,
    -0.7432861554484048, -1.1534299864180275,
]


def test_required_height_uses_payload_plus_margin_and_floor():
    assert g.required_lift_height(0.16) == pytest.approx(0.18)
    assert g.required_lift_height(0.20) == pytest.approx(0.22)
    assert g.required_lift_height(0.01) == pytest.approx(0.18)
    assert g.required_lift_height(0.16, margin_m=0.05, minimum_m=0.0) == pytest.approx(0.21)
    with pytest.raises(ValueError):
        g.required_lift_height(-0.01)
    with pytest.raises(ValueError):
        g.required_lift_height(float('nan'))


def test_select_joint_positions_reorders_and_rejects_missing():
    names = ['wheel', *g.RIGHT_ARM_JOINTS, g.LIFT_JOINT]
    positions = [9.0, *range(1, 8), -0.25]
    selected_names, selected = g.select_joint_positions(names, positions)
    assert selected_names == list(g.RETREAT_JOINTS)
    assert selected[0] == pytest.approx(-0.25)
    assert selected[1:] == [pytest.approx(v) for v in range(1, 8)]
    with pytest.raises(ValueError):
        g.select_joint_positions([g.LIFT_JOINT], [0.1])
    with pytest.raises(ValueError):
        g.select_joint_positions([g.LIFT_JOINT], [0.1, 0.2])


def test_vertical_lift_moves_only_the_lift_joint():
    plan = g.vertical_lift_plan(
        list(g.RETREAT_JOINTS), PLACE_END, 0.18,
        duration_sec=2.0, max_step_m=0.005)
    assert plan['clamped'] is False
    assert plan['start_lift_m'] == pytest.approx(PLACE_END[0])
    assert plan['target_lift_m'] == pytest.approx(PLACE_END[0] + 0.18)
    assert plan['achieved_height_m'] == pytest.approx(0.18)
    first, last = plan['points'][0], plan['points'][-1]
    assert first['positions'][0] == pytest.approx(PLACE_END[0])
    assert last['positions'][0] == pytest.approx(PLACE_END[0] + 0.18)
    # Every non-lift joint is held at the measured value for the whole move.
    for point in plan['points']:
        assert point['positions'][1:] == pytest.approx(PLACE_END[1:])
    times = [point['time_from_start_sec'] for point in plan['points']]
    assert times[0] == 0.0
    assert times[-1] == pytest.approx(2.0)
    assert all(b > a for a, b in zip(times, times[1:]))
    assert len(plan['points']) == math.ceil(0.18 / 0.005) + 1


def test_vertical_lift_fails_closed_when_the_joint_range_clamps():
    plan = g.vertical_lift_plan(
        list(g.RETREAT_JOINTS), [0.28, *PLACE_END[1:]], 0.18)
    assert plan['clamped'] is True
    assert plan['target_lift_m'] == pytest.approx(0.30)
    assert plan['achieved_height_m'] == pytest.approx(0.02)
    with pytest.raises(ValueError):
        g.vertical_lift_plan(list(g.RETREAT_JOINTS), PLACE_END, 0.0)


def test_reverse_points_are_time_reversed():
    trajectory = [
        {'positions': [0.0, 1.0], 'time_from_start_sec': 0.0},
        {'positions': [0.1, 2.0], 'time_from_start_sec': 1.5},
        {'positions': [0.3, 3.0], 'time_from_start_sec': 4.0},
    ]
    reversed_points = g.reverse_joint_trajectory_points(trajectory)
    assert [p['positions'] for p in reversed_points] == [
        [0.3, 3.0], [0.1, 2.0], [0.0, 1.0]]
    assert [p['time_from_start_sec'] for p in reversed_points] == pytest.approx(
        [0.0, 2.5, 4.0])
    assert g.reverse_joint_trajectory_points([]) == []


def test_shifted_reverse_starts_at_the_measured_lifted_pose():
    """D1-a core invariant: lift, then retrace with a uniform lift offset.

    The frozen executor compares the first trajectory point with the live joint
    state and refuses drift > 0.02 m.  This reproduces the Stage-7 place-end
    state, lifts it, shifts the reversed plan, and checks the start pose.
    """
    lift_plan = g.vertical_lift_plan(
        list(g.RETREAT_JOINTS), PLACE_END, 0.18, max_step_m=0.005)
    measured_after_lift = list(lift_plan['points'][-1]['positions'])
    # The reverse-retrace starts at the old place end; offset it to the lift.
    reversed_plan = g.reverse_joint_trajectory_points([
        {'positions': list(PLAN_START), 'time_from_start_sec': 0.0},
        {'positions': list(PLACE_END), 'time_from_start_sec': 4.0},
    ])
    assert reversed_plan[0]['positions'][0] == pytest.approx(PLACE_END[0])
    offset = g.retreat_lift_offset(
        list(g.RETREAT_JOINTS), reversed_plan[0]['positions'], measured_after_lift)
    assert offset == pytest.approx(0.18)
    shifted = g.offset_lift_joint(list(g.RETREAT_JOINTS), reversed_plan, offset)
    drift = max(
        abs(a - b) for a, b in zip(
            shifted[0]['positions'], measured_after_lift))
    assert drift < 1.0e-9
    # End pose keeps the same 0.18 m lift, so no descent back onto the payload.
    assert shifted[-1]['positions'][0] == pytest.approx(PLAN_START[0] + 0.18)
    # Non-lift joints are untouched by the offset.
    assert shifted[0]['positions'][1:] == pytest.approx(PLACE_END[1:])
    assert shifted[-1]['positions'][1:] == pytest.approx(PLAN_START[1:])


def test_offset_rejects_bad_inputs():
    with pytest.raises(ValueError):
        g.offset_lift_joint(['a'], [{'positions': [0.0],
                                     'time_from_start_sec': 0.0}], 0.1)
    with pytest.raises(ValueError):
        g.offset_lift_joint([g.LIFT_JOINT],
                            [{'positions': [0.0, 1.0],
                              'time_from_start_sec': 0.0}], 0.1)
    with pytest.raises(ValueError):
        g.retreat_lift_offset([g.LIFT_JOINT], [0.0], [0.0, 1.0])


def test_object_metrics_for_d1a_acceptance():
    assert g.object_displacement_m([0, 0, 0], [0.01, 0.02, 0.02]) == pytest.approx(
        math.sqrt(0.0001 + 0.0004 + 0.0004))
    assert g.tilt_deg_from_quaternion([0.0, 0.0, 0.0, 1.0]) == pytest.approx(0.0)
    assert g.tilt_deg_from_quaternion([1.0, 0.0, 0.0, 0.0]) == pytest.approx(180.0)
    half = math.sin(math.pi / 4)
    assert g.tilt_deg_from_quaternion([half, 0.0, 0.0, half]) == pytest.approx(90.0)
    with pytest.raises(ValueError):
        g.object_displacement_m([0, 0], [0, 0, 0])
    with pytest.raises(ValueError):
        g.tilt_deg_from_quaternion([0, 0, 0, 0])