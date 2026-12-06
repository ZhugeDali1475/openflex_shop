#!/usr/bin/env python3
"""Stage 8.6 D2 end-to-end integration: the delivery navigation segment is run
by the v9 Nav2 chain, not by ``sim_navigation_baseline_not_nav2`` alone.

This is a thin *subclass* of the D1 ``ReliabilityProbe`` (itself a subclass of
the frozen ``EndToEndProbe``); no frozen probe is edited.  The only new
behaviour is the delivery *carry* navigation:

* the pickup-side approach, the corridor rotate and the final leg stay on the
  deterministic baseline (``/navigate_to_pose_baseline``) -- the pickup side was
  never validated with Nav2, and the shelf-adjacent final leg is bounded;
* the corridor translation onto the **standoff** (corridor row at the station
  ``x``) is driven by the formal v9 **Nav2** (``/navigate_to_pose``);
* after the bounded deterministic final leg the audited D1-b / P3 docking
  closes the residual into the P0 window;
* the downstream grasp (Stage 6) and place/release/retreat (Stage 7 + D1) run
  unchanged.

Control ownership still flows through ``/thesis/cmd_vel_selected`` /
``velocity_arbiter``: goals are sent one at a time and awaited, so a single
action owner is commanded at any instant.  ``physical_verification`` stays
false; MuJoCo simulation only.

usage:
    probe_openflex_navstandoff_e2e.py --shelf-scene <frozen yaml> \
        --scene-model <scene.xml> --scene-config <bridge params> \
        --feasibility-dir <p0 run> --output <dir> --execute
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import mobile_cerebellum as mc  # noqa: E402
import openflex_nav_standoff as d2  # noqa: E402
from probe_openflex_carry_deliver import NAV_ACTION  # noqa: E402
from probe_openflex_end_to_end import (  # noqa: E402
    CARRY_TURN_ROW_Y,
    KNOWN_DELIVERY_XY_YAW,
    OBSTACLE_CLEARANCE_M,
    PICKUP_VIEWPOINT_XY_YAW,
)
from probe_openflex_reliability import ReliabilityProbe  # noqa: E402
try:  # Nav2 goal message; the baseline node serves the same action interface.
    from nav2_msgs.action import NavigateToPose  # noqa: E402
except ImportError:  # pragma: no cover - only in ROS-less import contexts
    NavigateToPose = None

BASELINE_ACTION = '/navigate_to_pose_baseline'
SUCCEEDED = int(GoalStatus.STATUS_SUCCEEDED)
D2_MODULE_PATH = ROOT / 'scripts' / 'openflex_nav_standoff.py'


class NavStandoffE2EProbe(ReliabilityProbe):
    """D2 E2E integration probe (delivery Nav2 standoff + P3)."""

    def __init__(self):
        super().__init__()
        # ``self.nav`` (frozen) targets ``/navigate_to_pose`` == Nav2 in the
        # condition-C stack; the deterministic final leg gets its own client.
        self.nav_baseline = ActionClient(self, NavigateToPose, BASELINE_ACTION)
        self._d2_corridor_row_y = d2.CORRIDOR_ROW_Y
        self._d2_max_final_leg_m = d2.DEFAULT_MAX_FINAL_LEG_M
        self._d2_p3_budget_m = d2.DEFAULT_P3_BUDGET_M
        self._d2_plan = None
        self._d2_nav2_targets = ()
        self._d2_nav_calls = []

    # -- D2 delivery navigation split ----------------------------------------
    def _nav2_owns(self, xyyaw):
        for target in self._d2_nav2_targets:
            if all(abs(float(a) - float(b)) <= 1.0e-9
                   for a, b in zip(xyyaw, target)):
                return True
        return False

    def _carry_waypoints(self, base_xy, delivery_xy_yaw, turn_row_y):
        waypoints = super()._carry_waypoints(
            base_xy, delivery_xy_yaw, turn_row_y)
        station = [float(value) for value in delivery_xy_yaw]
        plan = d2.plan_standoff_close(
            station, self._d2_corridor_row_y,
            self._d2_max_final_leg_m, self._d2_p3_budget_m)
        self._d2_plan = plan
        if not plan.get('ok'):
            # Geometry refused: keep the frozen route; the failure surfaces as a
            # named D2 terminal instead of a silent reroute.
            self._d2_nav2_targets = ()
            return waypoints
        approach_y = float(plan['approach_xyyaw'][1])
        # The final (station) waypoint becomes the bounded approach point; the
        # audited P3 docking then closes the last budgeted residual.
        route = [list(point) for point in waypoints]
        route[-1] = [route[-1][0], approach_y, route[-1][2]]
        route = [tuple(point) for point in route]
        # Nav2 owns the corridor standoff leg (the corridor translation onto the
        # station x).  Everything else -- pickup-side, corridor rotate and the
        # final leg -- stays a deterministic baseline translation.
        self._d2_nav2_targets = (tuple(route[-2]),)
        return route

    def _navigate(self, xyyaw, timeout_sec):
        nav2 = self._nav2_owns(xyyaw)
        client = self.nav if nav2 else self.nav_baseline
        client_name = 'nav2' if nav2 else 'baseline'
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(xyyaw[0])
        goal.pose.pose.position.y = float(xyyaw[1])
        goal.pose.pose.orientation.z = math.sin(float(xyyaw[2]) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(xyyaw[2]) / 2.0)
        wrapper, error = self._send_action(
            client, goal, timeout_sec, f'nav2-{client_name}({xyyaw})')
        self._d2_nav_calls.append({
            'target_xyyaw': [float(value) for value in xyyaw],
            'client': client_name,
            'status': (int(wrapper.status) if wrapper is not None else None),
            'ok': bool(wrapper is not None and int(wrapper.status) == SUCCEEDED),
            'error': error,
        })
        return wrapper, error

    # -- reporting -----------------------------------------------------------
    def _d2_report(self):
        station = None
        state = getattr(self, 'd1b_state', None) or {}
        if state.get('target_xyyaw') is not None:
            station = [float(value) for value in state['target_xyyaw']]
        nav2_calls = [c for c in self._d2_nav_calls if c['client'] == 'nav2']
        baseline_calls = [c for c in self._d2_nav_calls if c['client'] == 'baseline']
        return {
            'scope': 'stage8_6_d2_navstandoff_e2e',
            'physical_verification': False,
            'navigation_regime': (
                'v9_nav2_corridor_standoff_plus_deterministic_bounded_final_leg'
                '_plus_p3_shared_with_d1_baseline_pickup'),
            'station_xyyaw': station,
            'standoff_plan': self._d2_plan,
            'nav2_targets': [list(t) for t in self._d2_nav2_targets],
            'nav2_action': NAV_ACTION,
            'baseline_action': BASELINE_ACTION,
            'nav2_call_count': len(nav2_calls),
            'baseline_call_count': len(baseline_calls),
            'nav2_reached': bool(nav2_calls and all(c.get('ok') for c in nav2_calls)),
            'navigation_calls': list(self._d2_nav_calls),
        }

    def run(self, shelf_scene_path, color, execute, output,
            obstacle_margin_m=OBSTACLE_CLEARANCE_M, phase='deliver',
            pickup_xy_yaw=PICKUP_VIEWPOINT_XY_YAW,
            delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW,
            turn_row_y=CARRY_TURN_ROW_Y,
            d2_corridor_row_y=d2.CORRIDOR_ROW_Y,
            d2_max_final_leg_m=d2.DEFAULT_MAX_FINAL_LEG_M,
            d2_p3_budget_m=d2.DEFAULT_P3_BUDGET_M):
        self._d2_corridor_row_y = float(d2_corridor_row_y)
        self._d2_max_final_leg_m = float(d2_max_final_leg_m)
        self._d2_p3_budget_m = float(d2_p3_budget_m)
        self._d2_nav_calls = []
        report = super().run(
            shelf_scene_path, color, execute, output, obstacle_margin_m,
            phase, pickup_xy_yaw, delivery_xy_yaw, turn_row_y)
        report['d2_nav'] = self._d2_report()
        return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--scene-model', type=Path, default=None)
    parser.add_argument('--scene-config', type=Path, default=None)
    parser.add_argument('--color', default='red')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--obstacle-margin', type=float, default=OBSTACLE_CLEARANCE_M)
    parser.add_argument('--grasp-point',
                        choices=('centroid', 'aabb_center', 'centroid_aabb_z',
                                 'support_top_mid'), default='support_top_mid')
    parser.add_argument('--retreat-lift-height', type=float, default=None)
    parser.add_argument('--feasibility-dir', type=Path, required=True,
                        help='D1-b/D1-e P0 delivery-cell plan + IK/collision oracle')
    parser.add_argument('--d1b-max-steps', type=int, default=2)
    parser.add_argument('--docking-timeout', type=float, default=60.0)
    parser.add_argument('--d1b-search-xy-m', type=float, default=0.05)
    parser.add_argument('--d1b-search-yaw-deg', type=float, default=2.0)
    parser.add_argument('--release-drop-clearance', type=float, default=0.002)
    parser.add_argument('--d1c-min-edge-margin', type=float, default=0.020)
    parser.add_argument('--d1e-max-candidates', type=int, default=4)
    parser.add_argument('--pickup-x', type=float, default=PICKUP_VIEWPOINT_XY_YAW[0])
    parser.add_argument('--pickup-y', type=float, default=PICKUP_VIEWPOINT_XY_YAW[1])
    parser.add_argument('--pickup-yaw', type=float, default=PICKUP_VIEWPOINT_XY_YAW[2])
    parser.add_argument('--delivery-x', type=float, default=KNOWN_DELIVERY_XY_YAW[0])
    parser.add_argument('--delivery-y', type=float, default=KNOWN_DELIVERY_XY_YAW[1])
    parser.add_argument('--delivery-yaw', type=float, default=KNOWN_DELIVERY_XY_YAW[2])
    parser.add_argument('--turn-row-y', type=float, default=CARRY_TURN_ROW_Y)
    parser.add_argument('--d2-corridor-row-y', type=float, default=d2.CORRIDOR_ROW_Y)
    parser.add_argument('--d2-max-final-leg-m', type=float,
                        default=d2.DEFAULT_MAX_FINAL_LEG_M)
    parser.add_argument('--d2-p3-budget-m', type=float, default=d2.DEFAULT_P3_BUDGET_M)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    shelf_scene = arguments.shelf_scene.expanduser().resolve(strict=True)
    output = arguments.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = NavStandoffE2EProbe()
    node.grasp_point_mode = arguments.grasp_point
    node.retreat_lift_height = arguments.retreat_lift_height
    node.d1b_max_steps = max(0, int(arguments.d1b_max_steps))
    node.docking_timeout_sec = float(arguments.docking_timeout)
    node.d1b_target_search_xy_m = float(arguments.d1b_search_xy_m)
    node.d1b_target_search_yaw_rad = math.radians(
        float(arguments.d1b_search_yaw_deg))
    node.d1c_enabled = True
    node.d1c_strict_yaw_search = True
    node.d1c_drop_clearance_m = float(arguments.release_drop_clearance)
    node.d1c_min_edge_margin_m = float(arguments.d1c_min_edge_margin)
    node.d1e_enabled = True
    node.d1e_max_candidates = max(1, int(arguments.d1e_max_candidates))
    node.feasibility_dir = arguments.feasibility_dir.expanduser().resolve()
    if not node.feasibility_dir.is_dir():
        raise RuntimeError(f'D1-b feasibility dir missing: {node.feasibility_dir}')
    if arguments.scene_model is not None:
        node.scene_model = arguments.scene_model.expanduser().resolve(strict=True)
    if arguments.scene_config is not None:
        node.scene_config = arguments.scene_config.expanduser().resolve(strict=True)
    try:
        report = node.run(
            shelf_scene, arguments.color, arguments.execute, output,
            arguments.obstacle_margin, 'deliver',
            (arguments.pickup_x, arguments.pickup_y, arguments.pickup_yaw),
            (arguments.delivery_x, arguments.delivery_y, arguments.delivery_yaw),
            arguments.turn_row_y,
            arguments.d2_corridor_row_y, arguments.d2_max_final_leg_m,
            arguments.d2_p3_budget_m)
        report['shelf_scene_sha256'] = hashlib.sha256(
            shelf_scene.read_bytes()).hexdigest()
        report['probe_source_sha256'] = hashlib.sha256(
            Path(__file__).read_bytes()).hexdigest()
        report['d2_nav_standoff_sha256'] = hashlib.sha256(
            D2_MODULE_PATH.read_bytes()).hexdigest()
        if node.scene_model is not None:
            report['scene_model_sha256'] = hashlib.sha256(
                node.scene_model.read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'scope': 'stage8_6_d2_navstandoff_e2e',
                  'mode': 'execute' if arguments.execute else 'plan_only',
                  'physical_verification': False, 'object_memory_used': False,
                  'fail_closed': True,
                  'failure_reasons': [f'probe_exception:{error}'],
                  'error': str(error), 'traceback': traceback.format_exc(),
                  'd2_nav': node._d2_report()}
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()
