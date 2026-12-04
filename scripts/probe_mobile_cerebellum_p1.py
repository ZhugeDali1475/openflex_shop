#!/usr/bin/env python3
"""P1 probe: exercise the mobile-cerebellum skill on the baseline nav stack.

This probe does **not** manipulate anything.  It loads the P0 task base plan,
asks the cerebellum to drive the base to that plan through the baseline
``/navigate_to_pose`` action, confirms the measured arrival against the P0
manipulation window, then exercises one bounded ``adjust_base`` and releases the
base to HOLD.

Every outcome is a named terminal state; a failure stays in the denominator of
the single run recorded here.

usage:
    probe_mobile_cerebellum_p1.py --task pickup --feasibility-dir <p0 run> \
        --output <dir>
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


def write_json(path, document):
    Path(path).write_text(json.dumps(document, indent=2, sort_keys=True) + '\n')


def wait_for(node, cerebellum, names, timeout=30.0):
    deadline = time.monotonic() + timeout
    missing = []
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        missing = [name for name in names if name not in cerebellum.samples]
        if not missing:
            return {'ready': True, 'missing': []}
    return {'ready': False, 'missing': missing}


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', choices=('pickup', 'delivery'), default='pickup')
    parser.add_argument('--feasibility-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout-sec', type=float, default=150.0)
    parser.add_argument('--adjust-dx', type=float, default=0.02)
    parser.add_argument('--adjust-dy', type=float, default=0.0)
    parser.add_argument('--skip-adjust', action='store_true')
    parser.add_argument('--via-row-y', type=float, default=None,
                        help='if set, drive a two-row shelf bypass through this '
                             'corridor row instead of a point-to-point goal')
    parser.add_argument('--execute', action='store_true',
                        help='required: this skill moves the base')
    arguments = parser.parse_args(argv)
    arguments.output.mkdir(parents=True, exist_ok=True)

    report = {
        'scope': 'stage8_5_p1_mobile_cerebellum',
        'mode': 'execute' if arguments.execute else 'plan_only',
        'physical_verification': False,
        'task': arguments.task,
        'feasibility_dir': str(arguments.feasibility_dir.resolve()),
        'plan': None, 'navigation': None, 'window_check': None,
        'adjustment': None, 'hold': None,
        'start_xyyaw': None, 'final_xyyaw': None,
        'fail_closed': False, 'failure_reasons': [],
        'prerequisite': None,
    }
    reasons = report['failure_reasons']

    node = Node('mobile_cerebellum_p1_probe')
    cerebellum = MobileCerebellum(node)
    try:
        prerequisite = wait_for(node, cerebellum,
                                ('odometry', 'diagnostic', 'control_mode'), 30.0)
        report['prerequisite'] = prerequisite
        if not prerequisite['ready']:
            report['fail_closed'] = True
            reasons.append('prerequisite_topics_missing')
            return report
        if not arguments.execute:
            report['fail_closed'] = True
            reasons.append('p1_requires_execute')
            return report

        start = cerebellum.measured_pose(1.0)
        report['start_xyyaw'] = start
        if start is None:
            report['fail_closed'] = True
            reasons.append('no_start_odometry')
            return report

        plan = cerebellum.task_base_plan(arguments.feasibility_dir, arguments.task)
        report['plan'] = plan
        if not plan.get('base_xyyaw'):
            report['fail_closed'] = True
            reasons.append('p0_plan_missing_base')
            return report

        navigation_tolerance = mc.navigation_tolerance(plan)
        report['navigation_tolerance'] = navigation_tolerance
        if arguments.via_row_y is not None:
            route_plan = mc.plan_shelf_bypass_route(
                start, plan['base_xyyaw'], arguments.via_row_y)
            report['route_plan'] = route_plan
            if not route_plan['ok']:
                report['fail_closed'] = True
                reasons.append(route_plan['reason'] or 'route_invalid')
                return report
            navigation = cerebellum.navigate_route(
                route_plan['route'], timeout_sec=arguments.timeout_sec,
                xy_tolerance_m=navigation_tolerance['xy_tolerance_m'],
                yaw_tolerance_rad=navigation_tolerance['yaw_tolerance_rad'])
        else:
            navigation = cerebellum.navigate_to_task_pose(
                plan['base_xyyaw'], timeout_sec=arguments.timeout_sec,
                xy_tolerance_m=navigation_tolerance['xy_tolerance_m'],
                yaw_tolerance_rad=navigation_tolerance['yaw_tolerance_rad'])
        report['navigation'] = navigation

        window = mc.clamps_for_task(plan)
        report['window'] = window
        measured = navigation.get('measured_xyyaw')
        if measured is not None:
            error = mc.pose_error(measured, plan['base_xyyaw'])
            inside = mc.within_window(measured, plan['base_xyyaw'],
                                      window['xy_tolerance_m'],
                                      window['yaw_tolerance_rad'])
            report['window_check'] = {
                'measured_xyyaw': measured,
                'error': error,
                'inside_manipulation_window': bool(inside),
                'window': window,
            }

        if not arguments.skip_adjust and not navigation.get('ok'):
            # A bounded body-frame nudge towards the plan, then re-confirm.
            adjustment = cerebellum.adjust_base(
                arguments.adjust_dx, arguments.adjust_dy, 0.0,
                timeout_sec=min(arguments.timeout_sec, 60.0),
                xy_tolerance_m=window['xy_tolerance_m'],
                yaw_tolerance_rad=window['yaw_tolerance_rad'])
            report['adjustment'] = adjustment

        report['hold'] = cerebellum.hold('p1 probe finished')
        report['final_xyyaw'] = cerebellum.measured_pose(1.0)

        if not navigation.get('ok'):
            reasons.append(navigation.get('outcome') or 'navigation_not_ok')
        if report['window_check'] and not report['window_check']['inside_manipulation_window']:
            reasons.append('arrival_outside_manipulation_window')
        if report['adjustment'] and not report['adjustment'].get('ok'):
            reasons.append(report['adjustment'].get('outcome') or 'adjust_not_ok')
        report['fail_closed'] = bool(reasons)
        return report
    except Exception as error:  # fail closed, keep the traceback in the evidence
        report['fail_closed'] = True
        reasons.append('probe_exception')
        report['exception'] = {'type': type(error).__name__, 'message': str(error),
                               'traceback': traceback.format_exc()}
        return report
    finally:
        try:
            cerebellum.stop(settle_sec=0.2)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    arguments = None
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', choices=('pickup', 'delivery'), default='pickup')
    parser.add_argument('--feasibility-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout-sec', type=float, default=150.0)
    parser.add_argument('--adjust-dx', type=float, default=0.02)
    parser.add_argument('--adjust-dy', type=float, default=0.0)
    parser.add_argument('--skip-adjust', action='store_true')
    parser.add_argument('--via-row-y', type=float, default=None)
    parser.add_argument('--execute', action='store_true')
    arguments = parser.parse_args()
    rclpy.init()
    report = main(sys.argv[1:])
    write_json(arguments.output / 'result.json', report)
    print(json.dumps({'fail_closed': report['fail_closed'],
                      'failure_reasons': report['failure_reasons'],
                      'navigation_outcome': (report.get('navigation') or {}).get('outcome'),
                      'inside_window': (report.get('window_check') or {}).get(
                          'inside_manipulation_window'),
                      'residual': (report.get('navigation') or {}).get('error')},
                     indent=2, sort_keys=True))