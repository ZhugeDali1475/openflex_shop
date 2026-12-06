#!/usr/bin/env python3
"""Stage 8.6 D2 A/B: Nav2 -> corridor standoff + bounded final leg + P3 close.

Two arms, same frozen scene and same home start:

* **condition A** - the deterministic ``sim_navigation`` baseline drives the
  frozen two-row route straight to the audited P0 delivery station (no Nav2).
* **condition C** - the formal v9 Nav2 chain (``/navigate_to_pose``) drives the
  long-range leg to the **corridor standoff**; the deterministic baseline
  (``/navigate_to_pose_baseline``) drives the bounded final leg to the approach
  point; and the audited P3 adjust (<= 2 bounded steps) closes the residual into
  the P0 manipulation window.

Every leg is a named terminal and stays in the denominator.  Control ownership
always flows through ``/thesis/cmd_vel_selected`` via the ``velocity_arbiter``:
only one navigator is commanded at a time.  ``physical_verification`` stays
false; digital simulation only.

usage:
    probe_openflex_nav_standoff.py --condition C --feasibility-dir <p0 run> \
        --output <dir> --execute
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

import rclpy
from rclpy.node import Node

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import mobile_cerebellum as mc  # noqa: E402
from mobile_cerebellum_ros import MobileCerebellum  # noqa: E402
import openflex_nav_standoff as d2  # noqa: E402
from openflex_reliability_candidates import select_best_cell  # noqa: E402
from openflex_reliability_docking import (  # noqa: E402
    DEFAULT_LOOKUP_XY_M,
    DEFAULT_LOOKUP_YAW_RAD,
    DEFAULT_TARGET_SEARCH_XY_M,
    DEFAULT_TARGET_SEARCH_YAW_RAD,
    load_feasibility_rows,
    nearest_feasibility,
    next_adjust_step,
    select_docking_target,
    summarize_plan,
)

NAV2_ACTION = '/navigate_to_pose'
BASELINE_ACTION = '/navigate_to_pose_baseline'
NAV_TIMEOUT_SEC = 150.0
LEG_TIMEOUT_SEC = 90.0
CLOSE_TIMEOUT_SEC = 60.0
DEFAULT_NAV2_ACTION = NAV2_ACTION
DEFAULT_BASELINE_ACTION = BASELINE_ACTION

# Set by ``main`` so the ``__main__`` block can write the result file.
LAST_ARGUMENTS = None


def write_json(path, document):
    Path(path).write_text(json.dumps(document, indent=2, default=str) + '\n')


def wait_for(node, cerebellums, names, timeout=30.0):
    """Spin until *every* given cerebellum has all the named samples.

    Both the Nav2 and the baseline instances subscribe to the same topics, but
    ``rclpy.spin_once`` services one callback at a time, so one instance can lag
    the other.  The start pose is read from the baseline instance, so the
    readiness gate must cover both, not just the Nav2 one.
    """
    if not isinstance(cerebellums, (list, tuple)):
        cerebellums = [cerebellums]
    deadline = time.monotonic() + timeout
    missing = []
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        missing = [name for name in names
                   for cerebellum in cerebellums
                   if name not in cerebellum.samples]
        if not missing:
            return {'ready': True, 'missing': []}
    return {'ready': False, 'missing': missing}


def safety_stop_of(cerebellum):
    diagnostic = cerebellum.diagnostic(1.0)
    if diagnostic is None:
        return None
    return diagnostic.get('safety_stop')


def close_with_p3(cerebellum, station, window, rows, max_steps,
                  lookup_xy_m=DEFAULT_LOOKUP_XY_M,
                  lookup_yaw_rad=DEFAULT_LOOKUP_YAW_RAD,
                  timeout_sec=CLOSE_TIMEOUT_SEC):
    """Audited P3 close: <= max_steps bounded body-frame nudges into the window."""
    result = {
        'target_xyyaw': [float(value) for value in station],
        'window': dict(window), 'max_steps': int(max_steps),
        'steps': [], 'checks': [], 'steps_used': 0,
        'initial_xyyaw': None, 'final_xyyaw': None,
        'initial_error': None, 'final_error': None,
        'inside_window': False, 'downstream_ik': None,
    }
    current = cerebellum.measured_pose(1.0)
    if current is None:
        result['outcome'] = mc.OUTCOME_TIMEOUT
        return result
    result['initial_xyyaw'] = list(current)
    result['initial_error'] = mc.pose_error(current, station)
    outcome = None
    for attempt in range(int(max_steps) + 1):
        inside = mc.within_window(current, station, window['xy_tolerance_m'],
                                  window['yaw_tolerance_rad'])
        lookup = nearest_feasibility(rows, current, lookup_xy_m, lookup_yaw_rad)
        result['checks'].append({
            'attempt': attempt, 'xyyaw': list(current),
            'inside_window': bool(inside), 'ik': lookup,
        })
        if inside:
            outcome = d2.classify_close(True, attempt, max_steps)
            break
        if attempt >= int(max_steps):
            outcome = d2.classify_close(False, attempt, max_steps)
            break
        planned = next_adjust_step(current, station, window, max_steps - attempt)
        if not planned.get('ok') or planned.get('step') is None:
            outcome = d2.classify_close(False, attempt, max_steps)
            break
        step = planned['step']
        nudge = cerebellum.adjust_base(
            step['dx_m'], step['dy_m'], step['dyaw_rad'],
            timeout_sec=timeout_sec,
            xy_tolerance_m=window['xy_tolerance_m'],
            yaw_tolerance_rad=window['yaw_tolerance_rad'])
        result['steps_used'] += 1
        entry = {'attempt': attempt, 'step': dict(step),
                 'target_xyyaw': nudge.get('target_xyyaw'),
                 'outcome': nudge.get('outcome'), 'ok': nudge.get('ok'),
                 'measured_xyyaw': nudge.get('measured_xyyaw')}
        diagnostic = cerebellum.diagnostic(1.0)
        if diagnostic is not None:
            entry['safety_stop'] = diagnostic.get('safety_stop')
        result['steps'].append(entry)
        if entry.get('safety_stop') is not None:
            outcome = d2.classify_close(False, result['steps_used'], max_steps,
                                        safety_stop=True)
            result['safety_stop'] = entry['safety_stop']
            break
        current = nudge.get('measured_xyyaw') or cerebellum.measured_pose(1.0)
        if current is None:
            outcome = mc.OUTCOME_TIMEOUT
            break
    if current is not None:
        result['final_xyyaw'] = list(current)
        result['final_error'] = mc.pose_error(current, station)
        result['inside_window'] = mc.within_window(
            current, station, window['xy_tolerance_m'], window['yaw_tolerance_rad'])
        result['downstream_ik'] = nearest_feasibility(
            rows, current, lookup_xy_m, lookup_yaw_rad)
    result['outcome'] = outcome
    return result


def main(argv=None):
    global LAST_ARGUMENTS
    parser = argparse.ArgumentParser()
    parser.add_argument('--condition', choices=('A', 'C'), required=True)
    parser.add_argument('--feasibility-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--corridor-row-y', type=float, default=d2.CORRIDOR_ROW_Y)
    parser.add_argument('--max-final-leg-m', type=float,
                        default=d2.DEFAULT_MAX_FINAL_LEG_M)
    parser.add_argument('--p3-budget-m', type=float, default=d2.DEFAULT_P3_BUDGET_M)
    parser.add_argument('--p3-max-steps', type=int, default=d2.P3_MAX_STEPS)
    parser.add_argument('--nav2-action', default=DEFAULT_NAV2_ACTION)
    parser.add_argument('--baseline-action', default=DEFAULT_BASELINE_ACTION)
    parser.add_argument('--execute', action='store_true')
    arguments = parser.parse_args(argv)
    LAST_ARGUMENTS = arguments
    arguments.output.mkdir(parents=True, exist_ok=True)

    report = {
        'scope': 'stage8_6_d2_nav_standoff_ab',
        'mode': 'execute' if arguments.execute else 'plan_only',
        'condition': arguments.condition,
        'physical_verification': False,
        'object_memory_used': False,
        'navigation_regime': (
            'v9_nav2_to_corridor_standoff_plus_deterministic_bounded_final_leg'
            if arguments.condition == 'C' else
            'frozen_e1_truth_map_stack_plus_deterministic_baseline_NOT_nav2'),
        'feasibility_dir': str(arguments.feasibility_dir.resolve()),
        'p0_plan': None, 'station_xyyaw': None, 'd2_plan': None, 'window': None,
        'start_xyyaw': None, 'nav_leg': None, 'standoff_outcome': None,
        'final_leg': None, 'final_leg_outcome': None,
        'corridor_waypoint_reached': None,
        'close': None, 'close_outcome': None,
        'final_xyyaw': None, 'final_error': None, 'inside_window': False,
        'downstream_ik': None, 'downstream_ik_feasible': False,
        'path_length_m': None, 'elapsed_sec': None, 'safety_stop': None,
        'acceptance': None, 'fail_closed': False, 'failure_reasons': [],
        'prerequisite': None,
    }
    reasons = report['failure_reasons']
    started = time.monotonic()

    node = None
    nav2 = None
    baseline = None
    try:
        node = Node('d2_nav_standoff_probe')
        nav2 = MobileCerebellum(node, action_name=arguments.nav2_action)
        baseline = MobileCerebellum(node, action_name=arguments.baseline_action)
        prerequisite = wait_for(node, (nav2, baseline),
                                ('odometry', 'diagnostic', 'control_mode'), 30.0)
        report['prerequisite'] = prerequisite
        if not prerequisite['ready']:
            report['fail_closed'] = True
            reasons.append('prerequisite_topics_missing')
            return report
        if not arguments.execute:
            report['fail_closed'] = True
            reasons.append('d2_requires_execute')
            return report

        start = baseline.measured_pose(1.0)
        report['start_xyyaw'] = start
        if start is None:
            report['fail_closed'] = True
            reasons.append('no_start_odometry')
            return report

        plan = mc.load_task_base_plan(arguments.feasibility_dir, 'delivery')
        report['p0_plan'] = summarize_plan(plan)
        if not plan.get('base_xyyaw'):
            report['fail_closed'] = True
            reasons.append('p0_plan_missing_base')
            return report
        rows = load_feasibility_rows(arguments.feasibility_dir, 'delivery', plan=plan)
        target = select_docking_target(plan, rows, DEFAULT_TARGET_SEARCH_XY_M,
                                       DEFAULT_TARGET_SEARCH_YAW_RAD)
        station = target['target_xyyaw'] if target['ok'] else plan['base_xyyaw']
        selection = select_best_cell(rows, station, DEFAULT_TARGET_SEARCH_XY_M,
                                     DEFAULT_TARGET_SEARCH_YAW_RAD, limit=4)
        if selection.get('ok'):
            station = selection['target_xyyaw']
        report['station_xyyaw'] = [float(value) for value in station]
        report['target_selection'] = target
        report['candidate_selection'] = {
            'target_xyyaw': selection.get('target_xyyaw'),
            'candidate_count': selection.get('candidate_count'),
        }

        d2_plan = d2.plan_standoff_close(
            station, arguments.corridor_row_y, arguments.max_final_leg_m,
            arguments.p3_budget_m)
        report['d2_plan'] = d2_plan
        if not d2_plan.get('ok'):
            report['fail_closed'] = True
            reasons.append(f"d2_geometry:{d2_plan.get('reason')}")
            return report
        standoff = d2_plan['standoff_xyyaw']
        approach = d2_plan['approach_xyyaw']
        window = mc.clamps_for_task(plan)
        report['window'] = window

        path_length = 0.0
        reached_close = False
        if arguments.condition == 'C':
            route = d2.corridor_route(start, standoff, arguments.corridor_row_y)
            report['standoff_route'] = route
            if not route.get('ok'):
                report['fail_closed'] = True
                reasons.append(route.get('reason') or 'standoff_route_invalid')
                return report
            nav_leg = nav2.navigate_route(
                route['route'], timeout_sec=NAV_TIMEOUT_SEC,
                xy_tolerance_m=d2.STANDOFF_XY_TOLERANCE_M,
                yaw_tolerance_rad=d2.STANDOFF_YAW_TOLERANCE_RAD)
            report['nav_leg'] = nav_leg
            path_length += float(route.get('path_length_m') or 0.0)
            report['safety_stop'] = safety_stop_of(nav2)
            outcome = d2.classify_standoff(nav_leg, standoff)
            report['standoff_outcome'] = outcome
            measured = nav_leg.get('measured_xyyaw') if nav_leg else None
            if measured is not None:
                report['standoff_error'] = mc.pose_error(measured, standoff)
                report['standoff_within_plan_tolerance'] = bool(
                    mc.within_window(measured, standoff,
                                     d2.STANDOFF_XY_TOLERANCE_M,
                                     d2.STANDOFF_YAW_TOLERANCE_RAD))
            if outcome != d2.OUTCOME_STANDOFF_READY:
                report['fail_closed'] = True
                reasons.append(f'standoff:{outcome}')
            else:
                final_leg = baseline.navigate_to_task_pose(
                    approach, timeout_sec=LEG_TIMEOUT_SEC,
                    xy_tolerance_m=d2.FINAL_LEG_XY_TOLERANCE_M,
                    yaw_tolerance_rad=d2.FINAL_LEG_YAW_TOLERANCE_RAD,
                    confirm_window=False)
                report['final_leg'] = final_leg
                path_length += float(d2_plan['final_leg_m'])
                report['safety_stop'] = report['safety_stop'] or safety_stop_of(baseline)
                final_outcome = d2.classify_final_leg(final_leg)
                report['final_leg_outcome'] = final_outcome
                if final_outcome != mc.OUTCOME_ARRIVED:
                    report['fail_closed'] = True
                    reasons.append(f'final_leg:{final_outcome}')
                else:
                    reached_close = True
        else:
            # condition A: the deterministic baseline owns the whole route and
            # the corridor waypoint is the second-to-last leg of the frozen
            # two-row bypass.
            route = mc.plan_shelf_bypass_route(start, station,
                                               arguments.corridor_row_y)
            report['standoff_route'] = route
            if not route.get('ok'):
                report['fail_closed'] = True
                reasons.append(route.get('reason') or 'baseline_route_invalid')
                return report
            nav_leg = baseline.navigate_route(
                route['route'], timeout_sec=NAV_TIMEOUT_SEC,
                xy_tolerance_m=d2.STANDOFF_XY_TOLERANCE_M,
                yaw_tolerance_rad=d2.STANDOFF_YAW_TOLERANCE_RAD)
            report['nav_leg'] = nav_leg
            path_length += float(route.get('path_length_m') or 0.0)
            report['safety_stop'] = safety_stop_of(baseline)
            segments = nav_leg.get('segments') or []
            if len(segments) >= 2:
                report['corridor_waypoint_reached'] = bool(
                    (segments[-2] or {}).get('ok'))
            report['standoff_outcome'] = (
                d2.OUTCOME_STANDOFF_READY if nav_leg and nav_leg.get('ok')
                else (nav_leg or {}).get('outcome') or d2.OUTCOME_NAV2_GOAL_ABORTED)
            reached_close = bool(nav_leg and nav_leg.get('ok'))
            if not reached_close:
                report['fail_closed'] = True
                reasons.append(
                    f"baseline_route:{(nav_leg or {}).get('outcome')}")

        if reached_close:
            close = close_with_p3(baseline, station, window, rows,
                                  arguments.p3_max_steps,
                                  timeout_sec=CLOSE_TIMEOUT_SEC)
            report['close'] = close
            report['close_outcome'] = close.get('outcome')
            path_length += sum(
                math.hypot(step['step']['dx_m'], step['step']['dy_m'])
                for step in close.get('steps') or [])
            report['safety_stop'] = report['safety_stop'] or close.get('safety_stop')

        report['final_xyyaw'] = baseline.measured_pose(1.0)
        if report['final_xyyaw'] is not None:
            report['final_error'] = mc.pose_error(report['final_xyyaw'], station)
            report['inside_window'] = mc.within_window(
                report['final_xyyaw'], station, window['xy_tolerance_m'],
                window['yaw_tolerance_rad'])
        lookup = nearest_feasibility(rows, report['final_xyyaw'],
                                     DEFAULT_LOOKUP_XY_M, DEFAULT_LOOKUP_YAW_RAD) \
            if report['final_xyyaw'] is not None else {'feasible': False}
        report['downstream_ik'] = lookup
        report['downstream_ik_feasible'] = bool(lookup.get('feasible'))
        report['path_length_m'] = path_length

        if not report['fail_closed']:
            standoff_outcome = report['standoff_outcome']
            report['acceptance'] = d2.d2_acceptance(
                standoff_outcome, report['close_outcome'],
                report['downstream_ik_feasible'],
                safety_stop=report['safety_stop'] is not None)
            if not report['acceptance']['accept']:
                report['fail_closed'] = True
                reasons.append(
                    'd2_acceptance_false:' + json.dumps(
                        report['acceptance'], sort_keys=True))
        else:
            report['acceptance'] = d2.d2_acceptance(
                report['standoff_outcome'] or d2.OUTCOME_NAV2_NO_VALID_PATH,
                report['close_outcome'],
                report['downstream_ik_feasible'],
                safety_stop=report['safety_stop'] is not None)
        baseline.hold('d2 probe finished')
        return report
    except Exception as error:  # fail closed, keep the traceback in evidence
        report['fail_closed'] = True
        reasons.append('probe_exception')
        report['exception'] = {'type': type(error).__name__, 'message': str(error),
                               'traceback': traceback.format_exc()}
        return report
    finally:
        report['elapsed_sec'] = round(time.monotonic() - started, 3)
        if baseline is not None:
            try:
                baseline.stop(settle_sec=0.3)
            except Exception:
                pass
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    rclpy.init()
    report = main(sys.argv[1:])
    write_json(LAST_ARGUMENTS.output / 'result.json', report)
    print(json.dumps({
        'condition': report.get('condition'),
        'fail_closed': report.get('fail_closed'),
        'failure_reasons': report.get('failure_reasons'),
        'standoff_outcome': report.get('standoff_outcome'),
        'final_leg_outcome': report.get('final_leg_outcome'),
        'close_outcome': report.get('close_outcome'),
        'inside_window': report.get('inside_window'),
        'acceptance': report.get('acceptance'),
    }, indent=2, default=str))
