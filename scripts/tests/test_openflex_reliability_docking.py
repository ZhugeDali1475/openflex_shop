"""ROS-free contract tests for the Stage 8.6 D1-b docking/recovery decision.

The delivery P0 station is ``fragmented``: exact P3 two-step recovery reaches a
feasible IK cell for every perturbation, but a 7 mm execution residual has no
robustness margin.  These tests pin the decision arithmetic (bounded steps,
recomputed residuals, IK/collision oracle) without moving a base.
"""

import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))

import mobile_cerebellum as mc  # noqa: E402
import openflex_reliability_docking as dock  # noqa: E402


def _plan(base_xyyaw, tolerance=None, station_quality='fragmented'):
    tolerance = tolerance or {
        'dx_m': 0.0, 'dy_m': 0.0, 'dyaw_rad': math.radians(1.0),
        'axis': {'x_minus': 0.0, 'x_plus': 0.01,
                 'y_minus': 0.0, 'y_plus': 0.02,
                 'yaw_minus': math.radians(1.0),
                 'yaw_plus': math.radians(1.0)},
    }
    return {
        'task': 'delivery', 'source': 'fine_verified', 'fallback': False,
        'base_xyyaw': list(base_xyyaw),
        'exact_task_orientation_feasible': True,
        'station_quality': station_quality,
        'joint_margin_rad': 0.07, 'manipulability_min_sv': 0.145,
        'tolerance': tolerance, 'axis_tolerance': tolerance['axis'],
    }


def _rows():
    # A dense little patch of clearly feasible cells around the plan centre.
    rows = []
    for ix, dx in enumerate((-0.10, -0.05, -0.02, 0.0, 0.02, 0.05, 0.10)):
        for iy, dy in enumerate((-0.10, -0.05, -0.02, 0.0, 0.02, 0.05, 0.10)):
            rows.append({
                'phase': 'fine', 'xyyaw': [-1.3 + dx, 3.55 + dy, 3.228859117],
                'offset': [0.0, 0.0, 0.0], 'feasible': True,
                'task_orientation_feasible': True, 'feasible_attempts': 1,
                'attempt_total': 1, 'mujoco_contact_count': 0,
                'base_navigation_contact': False, 'joint_margin_rad': 0.07,
                'manipulability_min_sv': 0.145,
            })
    rows.append({
        'phase': 'plan_center', 'xyyaw': [-1.3, 3.55, 3.228859117],
        'offset': [0.0, 0.0, 0.0], 'feasible': True,
        'task_orientation_feasible': True, 'feasible_attempts': 1,
        'attempt_total': 1, 'mujoco_contact_count': 0,
        'base_navigation_contact': False, 'joint_margin_rad': 0.07,
        'manipulability_min_sv': 0.145,
    })
    return rows


def test_inside_window_needs_no_adjustment():
    plan = _plan([-1.3, 3.55, 3.228859117])
    clamps = mc.clamps_for_task(plan)
    target = plan['base_xyyaw']
    current = [target[0] + 0.003, target[1] - 0.004, target[2] + math.radians(0.2)]
    decision = dock.plan_docking(current, target, clamps)
    assert decision['inside'] is True
    assert decision['ok'] is True
    assert decision['steps'] == []
    assert decision['outcome'] == dock.OUTCOME_INSIDE_WINDOW


def test_diagonal_14cm_requires_two_bounded_steps():
    plan = _plan([-1.3, 3.55, 3.228859117])
    clamps = mc.clamps_for_task(plan)
    target = plan['base_xyyaw']
    current = [target[0] + 0.10, target[1] + 0.10, target[2]]
    decision = dock.plan_docking(current, target, clamps, max_steps=2)
    assert decision['inside'] is False
    assert len(decision['steps']) == 2
    for step in decision['steps']:
        assert math.hypot(step['dx_m'], step['dy_m']) <= mc.MAX_ADJUST_XY_M + 1e-12
        assert abs(step['dyaw_rad']) <= mc.MAX_ADJUST_YAW_RAD + 1e-12
    reached = dock.apply_steps_exactly(current, decision['steps'])
    assert mc.within_window(reached, target, clamps['xy_tolerance_m'],
                            clamps['yaw_tolerance_rad'])
    assert mc.pose_error(reached, target)['distance_m'] <= 1e-9


@pytest.mark.parametrize('axis', ['dx', 'dy'])
@pytest.mark.parametrize('magnitude', [0.02, 0.05, 0.10])
def test_single_axis_steps_recover(axis, magnitude):
    plan = _plan([-1.3, 3.55, 3.228859117])
    clamps = mc.clamps_for_task(plan)
    target = plan['base_xyyaw']
    current = list(target)
    current[0 if axis == 'dx' else 1] += magnitude
    decision = dock.plan_docking(current, target, clamps, max_steps=2)
    reached = dock.apply_steps_exactly(current, decision['steps'])
    assert mc.within_window(reached, target, clamps['xy_tolerance_m'],
                            clamps['yaw_tolerance_rad'])


def test_recomputed_step_keeps_the_next_nudge_bounded():
    plan = _plan([-1.3, 3.55, 3.228859117])
    clamps = mc.clamps_for_task(plan)
    target = plan['base_xyyaw']
    current = [target[0] + 0.10, target[1] + 0.10, target[2]]
    first = dock.next_adjust_step(current, target, clamps, remaining_steps=2)
    assert first['ok']
    reached = mc.compose_adjust(current, first['step']['dx_m'],
                                first['step']['dy_m'],
                                first['step']['dyaw_rad'])['target_xyyaw']
    second = dock.next_adjust_step(reached, target, clamps, remaining_steps=1)
    assert second['ok']
    final = mc.compose_adjust(reached, second['step']['dx_m'],
                              second['step']['dy_m'],
                              second['step']['dyaw_rad'])['target_xyyaw']
    assert mc.within_window(final, target, clamps['xy_tolerance_m'],
                            clamps['yaw_tolerance_rad'])


def test_unrecoverable_residual_is_named():
    plan = _plan([-1.3, 3.55, 3.228859117])
    clamps = mc.clamps_for_task(plan)
    target = plan['base_xyyaw']
    current = [target[0] + 0.30, target[1], target[2]]
    decision = dock.plan_docking(current, target, clamps, max_steps=2)
    reached = dock.apply_steps_exactly(current, decision['steps'])
    assert not mc.within_window(reached, target, clamps['xy_tolerance_m'],
                                clamps['yaw_tolerance_rad'])
    assert dock.classify_docking(False, {'sampled': True, 'feasible': True},
                                 len(decision['steps']), 2) == \
        dock.OUTCOME_DOCKING_RESIDUAL


def test_ik_oracle_rejects_contact_rows_and_unsampled_poses():
    rows = _rows()
    target = [-1.3, 3.55, 3.228859117]
    lookup = dock.nearest_feasibility(rows, target)
    assert lookup['sampled'] and lookup['feasible']
    assert dock.classify_docking(True, lookup, 0, 2) == \
        dock.OUTCOME_DOCKING_READY

    contact = [dict(rows, mujoco_contact_count=1) for rows in _rows()]
    lookup = dock.nearest_feasibility(contact, target)
    assert lookup['sampled'] and not lookup['feasible']
    assert dock.classify_docking(True, lookup, 0, 2) == \
        dock.OUTCOME_NO_FEASIBLE

    lookup = dock.nearest_feasibility(rows, [9.0, 9.0, 0.0])
    assert not lookup['sampled']
    assert dock.classify_docking(True, lookup, 0, 2) == \
        dock.OUTCOME_OUTSIDE_SAMPLING


def test_feasibility_loader_injects_plan_centre(tmp_path):
    table = tmp_path / 'feasible_region_delivery.csv'
    table.write_text(
        'phase,base_x,base_y,base_yaw,offset_x,offset_y,offset_yaw,feasible,'
        'task_orientation_feasible,orientation_total,attempt_total,'
        'feasible_attempts,feasible_orientation_count,ik_success_count,'
        'state_invalid_count,mujoco_contact_count,base_navigation_contact,'
        'best_orientation_label,best_seed_role,best_joint_margin_rad,'
        'best_manipulability_min_sv,best_tcp_error_m\n'
        'fine,-1.32,3.56,3.21,0.0,0.0,0.0,True,True,5,10,1,1,10,0,0,False,'
        'task_orientation,primary,0.07,0.15,0.0\n')
    plan = _plan([-1.3, 3.55, 3.228859117])
    rows = dock.load_feasibility_rows(tmp_path, 'delivery', plan=plan)
    assert len(rows) == 2
    center = [row for row in rows if row['phase'] == 'plan_center'][0]
    assert dock.sample_is_feasible(center)
    lookup = dock.nearest_feasibility(rows, plan['base_xyyaw'])
    assert lookup['sampled'] and lookup['sample']['phase'] == 'plan_center'


def test_plan_summary_is_json_safe():
    summary = dock.summarize_plan(_plan([-1.3, 3.55, 3.228859117]))
    assert summary['base_xyyaw'] == [-1.3, 3.55, 3.228859117]
    assert summary['station_quality'] == 'fragmented'
    assert set(summary) == {
        'task', 'source', 'fallback', 'base_xyyaw',
        'exact_task_orientation_feasible', 'requires_wrist_yaw_adjustment',
        'station_quality', 'joint_margin_rad', 'manipulability_min_sv',
        'tolerance', 'axis_tolerance', 'feasibility_dir'}


_CSV_HEADER = (
    'phase,base_x,base_y,base_yaw,offset_x,offset_y,offset_yaw,feasible,'
    'task_orientation_feasible,orientation_total,attempt_total,'
    'feasible_attempts,feasible_orientation_count,ik_success_count,'
    'state_invalid_count,mujoco_contact_count,base_navigation_contact,'
    'best_orientation_label,best_seed_role,best_joint_margin_rad,'
    'best_manipulability_min_sv,best_tcp_error_m\n')


def test_loader_does_not_mask_a_real_centre_contact(tmp_path):
    # When the sweep already contains the centre, its measured contact must be
    # kept; the synthetic contact-free centre row must not be injected.
    table = tmp_path / 'feasible_region_delivery.csv'
    table.write_text(
        _CSV_HEADER +
        'fine,-1.3,3.55,3.228859117,0.0,-0.05,0.087266,True,False,5,10,3,1,10,'
        '0,1,False,task_orientation,primary,0.04,0.15,0.0\n')
    plan = _plan([-1.3, 3.55, 3.228859117])
    rows = dock.load_feasibility_rows(tmp_path, 'delivery', plan=plan)
    assert len(rows) == 1
    assert rows[0]['phase'] == 'fine'
    lookup = dock.nearest_feasibility(rows, plan['base_xyyaw'])
    assert lookup['sampled'] and not lookup['feasible']


def test_nearest_feasible_cell_skips_contact_rows():
    center = [-1.3, 3.55, 3.228859117]
    contact = {**_rows()[0], 'xyyaw': list(center), 'mujoco_contact_count': 1}
    clean = {**_rows()[0],
             'xyyaw': [center[0], center[1], center[2] + math.radians(1.0)],
             'mujoco_contact_count': 0}
    chosen = dock.nearest_feasible_cell([contact, clean], center)
    assert chosen is not None
    assert chosen['sample'] is clean
    assert chosen['dyaw_rad'] == pytest.approx(math.radians(-1.0))


def test_select_docking_target_moves_off_a_contact_flagged_centre():
    plan = _plan([-1.3, 3.55, 3.228859117])
    center = plan['base_xyyaw']
    flagged = {**_rows()[0], 'xyyaw': list(center), 'mujoco_contact_count': 1,
               'phase': 'coarse'}
    clean = {**_rows()[0],
             'xyyaw': [center[0], center[1], center[2] + math.radians(1.0)],
             'mujoco_contact_count': 0, 'phase': 'fine'}
    target = dock.select_docking_target(plan, [flagged, clean])
    assert target['ok'] is True
    assert target['target_source'] == 'nearest_contact_free_p0_cell'
    assert target['target_xyyaw'] == clean['xyyaw']
    assert target['plan_center_nearest_feasible'] is False
    assert target['plan_center_contact_count'] == 1
    # A reachable target makes the station dockable; the nudge is bounded.
    clamps = mc.clamps_for_task(plan)
    step = dock.next_adjust_step(center, target['target_xyyaw'], clamps,
                                 remaining_steps=2)
    assert step['ok']
    assert abs(step['step']['dyaw_rad']) <= mc.MAX_ADJUST_YAW_RAD + 1e-12


def test_select_docking_target_fails_closed_when_no_clean_cell():
    plan = _plan([-1.3, 3.55, 3.228859117])
    flagged = {**_rows()[0], 'xyyaw': list(plan['base_xyyaw']),
               'mujoco_contact_count': 1}
    target = dock.select_docking_target(plan, [flagged])
    assert target['ok'] is False
    assert target['outcome'] == dock.OUTCOME_NO_FEASIBLE
    assert target['target_source'] == 'none'
    assert target['target_xyyaw'] == plan['base_xyyaw']