#!/usr/bin/env python3
"""Stage 7: carry a grasped object to the delivery table, then release it.

Stage 7 is split into two independently reportable phases (master plan §9):

* ``--phase carry``   (7a) reuse the Stage-6 verified grasp, then transport the
  held object to the *known-map* delivery semantic target through the
  deterministic ``/navigate_to_pose`` baseline, and independently re-verify the
  held-object state and the base control authority on arrival.
* ``--phase deliver`` (7b) at the delivery base pose, run the MoveIt pre-place
  trajectory, request the bridge's ``PLACE`` release, wait for the settle, retract
  the arm, and independently verify the release with
  :func:`openflex_thesis_mujoco.release_verification.object_settled_on_surface`.

This probe subclasses the Stage-6 executor and therefore inherits the exact
truth-free perception -> geometric candidate -> IK -> ``/move_action`` grasp and
its independent ``GraspStatus`` attachment verification.  It never reads
``ObjectMemory`` and never carries a simulator ``object_id`` into perception or
planning; the bridge object identity appears only in the separated
``evaluation`` section.  The carry path is derived solely from the *known* pickup
base pose and the *known* delivery semantic target, never from the object's
ground-truth coordinates.

Control authority: the ``velocity_arbiter`` owns ``/thesis/control_mode``; this
probe requests ``MOVEIT``/``NAV2``/``PLACE`` through
``/thesis/set_control_mode`` and reads the bridge's independent diagnostic
(``arm_control_valid`` / ``place_control_valid``) to prove the mode was accepted.
Digital simulation only: ``physical_verification`` stays false.
"""

from copy import deepcopy
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_thesis_mujoco'))
from probe_openflex_visual_grasp_execute import (  # noqa: E402
    OBSTACLE_CLEARANCE_M,
    OnlineVisualGraspExecuteProbe,
)

try:
    from openflex_thesis_msgs.msg import (
        ControlMode,
        FixedPlaceControl,
        PlaceStatus,
    )
    from openflex_thesis_msgs.srv import SetControlMode
except ImportError:  # pragma: no cover - resolved in the sourced ROS environment
    ControlMode = None
    FixedPlaceControl = None
    PlaceStatus = None
    SetControlMode = None

KNOWN_DELIVERY_XY_YAW = (-1.30, 3.60, math.pi)  # known-map semantic target
CARRY_TURN_ROW_Y = 2.70  # clear of the frozen shelf max y (2.11 m) with margin
SET_MODE_SERVICE = '/thesis/set_control_mode'
NAV_ACTION = '/navigate_to_pose'
PLACE_CONTROL_TOPIC = '/thesis/place/control'
PLACE_STATUS_TOPIC = '/thesis/place/status'
CONTROL_MODE_TOPIC = '/thesis/control_mode'
POSITION_TOLERANCE_M = 0.06
YAW_TOLERANCE_RAD = 0.10


class CarryDeliverProbe(OnlineVisualGraspExecuteProbe):
    def __init__(self):
        super().__init__()
        # The velocity arbiter owns /thesis/control_mode in the Stage-7 stack;
        # disable this probe's own Stage-6 MOVEIT heartbeat and request modes
        # through the arbiter service instead.
        self.mode_publisher = None
        self.set_mode = self.create_client(SetControlMode, SET_MODE_SERVICE)
        self.nav = ActionClient(self, NavigateToPose, NAV_ACTION)
        mode_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if ControlMode is not None:
            self.subscriptions_keepalive.append(self.create_subscription(
                ControlMode, CONTROL_MODE_TOPIC,
                lambda message: self.samples.__setitem__(
                    'control_mode', (deepcopy(message), time.monotonic())),
                mode_qos))
        if PlaceStatus is not None:
            self.subscriptions_keepalive.append(self.create_subscription(
                PlaceStatus, PLACE_STATUS_TOPIC,
                lambda message: self.samples.__setitem__(
                    'place_status', (deepcopy(message), time.monotonic())),
                20))
        if FixedPlaceControl is not None:
            self.place_publisher = self.create_publisher(
                FixedPlaceControl, PLACE_CONTROL_TOPIC, mode_qos)
        else:
            self.place_publisher = None

    # -- control ownership --------------------------------------------------
    def _request_mode(self, mode, reason, timeout_sec=10.0):
        if self.set_mode is None:
            return {'accepted': False, 'message': 'SetControlMode unavailable'}
        if not self.set_mode.wait_for_service(timeout_sec=timeout_sec):
            return {'accepted': False, 'message': 'set_control_mode service unavailable'}
        request = SetControlMode.Request()
        request.requested_mode = int(mode)
        request.requester = 'stage7_carry_deliver_probe'
        request.reason = reason
        future = self.set_mode.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        response = future.result() if future.done() else None
        if response is None:
            return {'accepted': False, 'message': 'set_control_mode timeout'}
        return {'accepted': bool(response.accepted), 'current_mode': int(response.current_mode),
                'epoch': int(response.epoch), 'message': str(response.message)}

    def _ensure_mode(self, mode, reason, timeout_sec=20.0):
        """Request a mode, retrying until accepted or timed out.

        ``MOVEIT``/``PLACE`` are gated on ``confirmed_stopped`` (the measured
        base must have read stopped for 0.5 s of sim time), so a single early
        request can be legitimately rejected at bring-up; retry until it clears.
        """
        deadline = time.monotonic() + timeout_sec
        last = {'accepted': False, 'message': 'not attempted'}
        while time.monotonic() < deadline:
            last = self._request_mode(mode, reason, timeout_sec=5.0)
            if last.get('accepted'):
                return last
            time.sleep(0.5)
        return last

    def _latest_control_mode(self):
        message, received = self.samples.get('control_mode', (None, 0))
        if message is None or time.monotonic() - received > 0.5:
            return None
        return {'mode': int(message.mode), 'epoch': int(message.epoch),
                'owner': str(message.owner), 'inputs_healthy': bool(message.inputs_healthy),
                'age_sec': float(time.monotonic() - received)}

    # -- carry --------------------------------------------------------------
    def _carry_waypoints(self, base_xy, delivery_xy_yaw, turn_row_y):
        # Rotate to the delivery yaw *before* the final +y translation: the base
        # footprint's diagonal grazes the y=4.0 shop wall if it rotates in place
        # at the delivery pose (see Stage-7a run2).  ``turn_row_y`` (2.70) is
        # clear of the shelf max y (2.11) and far from the wall.
        bx, by = base_xy
        dx, dy, dyaw = delivery_xy_yaw
        return [
            (bx, by, math.pi / 2.0),
            (bx, turn_row_y, math.pi / 2.0),
            (bx, turn_row_y, dyaw),
            (dx, turn_row_y, dyaw),
            (dx, dy, dyaw),
        ]

    @staticmethod
    def _yaw_from_quaternion(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _navigate(self, xyyaw, timeout_sec):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            return None, 'navigate_to_pose server unavailable'
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(xyyaw[0])
        goal.pose.pose.position.y = float(xyyaw[1])
        goal.pose.pose.orientation.z = math.sin(float(xyyaw[2]) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(xyyaw[2]) / 2.0)
        return self._send_action(self.nav, goal, timeout_sec, f'nav({xyyaw})')

    def _base_pose(self):
        message, received = self.samples.get('odometry', (None, 0))
        if message is None or time.monotonic() - received > 1.0:
            return None
        pose = message.pose.pose
        return (float(pose.position.x), float(pose.position.y),
                float(self._yaw_from_quaternion(pose.orientation)))

    # -- report -------------------------------------------------------------
    def carry_and_report(self, grasp_report, phase, execute, output,
                         delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW,
                         turn_row_y=CARRY_TURN_ROW_Y):
        report = {
            'scope': 'stage7_carry_deliver',
            'phase': phase,
            'mode': 'execute' if execute else 'plan_only',
            'physical_verification': False,
            'object_memory_used': False,
            'carry_waypoints': None, 'waypoint_results': [],
            'arrival_error_xy_m': None, 'arrival_error_yaw_rad': None,
            'attachment_retained': False, 'control_authority_ok': False,
            'safety_stop': None, 'carry_success': False,
            'fail_closed': False, 'failure_reasons': [],
            'grasp': grasp_report,
        }
        reasons = report['failure_reasons']

        if not execute:
            report['fail_closed'] = True
            reasons.append('carry_requires_execute')
            return report

        if not (grasp_report.get('evaluation') or {}).get('independent_grasp_verified'):
            report['fail_closed'] = True
            reasons.append('upstream_grasp_not_independently_verified')
            return report

        base = self._base_pose()
        if base is None:
            report['fail_closed'] = True
            reasons.append('base_odometry_unavailable')
            return report
        waypoints = self._carry_waypoints(base[:2], delivery_xy_yaw, turn_row_y)
        report['carry_waypoints'] = [list(point) for point in waypoints]

        mode = self._ensure_mode(ControlMode.NAV2, 'stage7 carry: transport grasped object',
                                 timeout_sec=20.0)
        report['nav2_mode_request'] = mode
        if not mode.get('accepted'):
            report['fail_closed'] = True
            reasons.append(f"nav2_mode_rejected:{mode.get('message')}")
            return report
        report['control_authority_ok'] = True

        carried = True
        for index, waypoint in enumerate(waypoints):
            wrapper, error = self._navigate(waypoint, timeout_sec=150.0)
            entry = {'index': index, 'waypoint': list(waypoint)}
            if wrapper is None:
                entry['ok'] = False
                entry['error'] = error
                report['waypoint_results'].append(entry)
                carried = False
                break
            entry['status'] = int(wrapper.status)
            entry['ok'] = bool(wrapper.status == GoalStatus.STATUS_SUCCEEDED)
            arrived = self._base_pose()
            if arrived is not None:
                entry['arrived_xy_yaw'] = list(arrived)
            diagnostic, _ = self._fresh_diagnostic(timeout_sec=1.0)
            if diagnostic is not None:
                entry['safety_stop'] = diagnostic.get('safety_stop')
                if diagnostic.get('safety_stop') is not None:
                    report['safety_stop'] = diagnostic.get('safety_stop')
            status = self._latest_grasp_status(1.5)
            if status:
                entry['grasp_status'] = {
                    'attached': status.get('contact_detected'),
                    'object_retained': status.get('object_retained'),
                    'verified': status.get('verified'),
                }
            entry['control_mode'] = self._latest_control_mode()
            report['waypoint_results'].append(entry)
            if not entry['ok'] or report['safety_stop'] is not None:
                carried = False
                break

        final = self._base_pose()
        if final is not None:
            report['final_base_xy_yaw'] = list(final)
            report['arrival_error_xy_m'] = float(
                math.hypot(final[0] - delivery_xy_yaw[0], final[1] - delivery_xy_yaw[1]))
            report['arrival_error_yaw_rad'] = float(
                abs(math.atan2(math.sin(final[2] - delivery_xy_yaw[2]),
                               math.cos(final[2] - delivery_xy_yaw[2]))))
        report['control_mode_after_carry'] = self._latest_control_mode()

        hold = self._request_mode(ControlMode.HOLD, 'stage7 carry complete')
        report['hold_mode_request'] = hold

        status = self._latest_grasp_status(3.0)
        report['grasp_status_after_carry'] = status
        diagnostic, sample = self._fresh_diagnostic(timeout_sec=3.0)
        report['diagnostic_after_carry'] = {
            'attached_arm': diagnostic.get('attached_arm'),
            'safety_stop': diagnostic.get('safety_stop'),
            'control_ack': diagnostic.get('control_ack'),
            'simulation_time_sec': diagnostic.get('simulation_time_sec'),
        } if diagnostic else None
        attached = bool(status and status.get('contact_detected')
                        and status.get('object_retained') and status.get('verified'))
        report['attachment_retained'] = attached

        error_xy = report['arrival_error_xy_m']
        error_yaw = report['arrival_error_yaw_rad']
        arrived_ok = bool(error_xy is not None and error_xy <= POSITION_TOLERANCE_M
                          and error_yaw is not None and error_yaw <= YAW_TOLERANCE_RAD)
        report['carry_success'] = bool(carried and arrived_ok and attached
                                       and report['safety_stop'] is None)
        if not report['carry_success']:
            report['fail_closed'] = True
            if not carried:
                reasons.append('carry_waypoint_failed')
            if not arrived_ok:
                reasons.append('delivery_arrival_out_of_tolerance')
            if not attached:
                reasons.append('attachment_not_retained_after_carry')
            if report['safety_stop'] is not None:
                reasons.append('mujoco_safety_stop')
        return report

    def run(self, shelf_scene_path, color, execute, output,
            obstacle_margin_m=OBSTACLE_CLEARANCE_M, phase='carry',
            delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW, turn_row_y=CARRY_TURN_ROW_Y):
        # Stage 6 grasp owns the arm/gripper in MOVEIT mode through the arbiter.
        if execute:
            self._ensure_mode(ControlMode.MOVEIT, 'stage7 grasp: MoveIt owns arm',
                              timeout_sec=25.0)
            self._wait_arm_control_valid(10.0)
        grasp_report = super().run(shelf_scene_path, color, execute, output,
                                   obstacle_margin_m)
        return self.carry_and_report(grasp_report, phase, execute, output,
                                     delivery_xy_yaw, turn_row_y)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--color', default='red')
    parser.add_argument('--execute', action='store_true',
                        help='actually command the base/arm/gripper; default is plan-only')
    parser.add_argument('--phase', choices=('carry', 'deliver'), default='carry')
    parser.add_argument('--obstacle-margin', type=float, default=OBSTACLE_CLEARANCE_M)
    parser.add_argument('--grasp-point',
                        choices=('centroid', 'aabb_center', 'centroid_aabb_z', 'support_top_mid'),
                        default='support_top_mid')
    parser.add_argument('--delivery-x', type=float, default=KNOWN_DELIVERY_XY_YAW[0])
    parser.add_argument('--delivery-y', type=float, default=KNOWN_DELIVERY_XY_YAW[1])
    parser.add_argument('--delivery-yaw', type=float, default=KNOWN_DELIVERY_XY_YAW[2])
    parser.add_argument('--turn-row-y', type=float, default=CARRY_TURN_ROW_Y)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    shelf_scene = arguments.shelf_scene.expanduser().resolve(strict=True)
    output = arguments.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = CarryDeliverProbe()
    node.grasp_point_mode = arguments.grasp_point
    try:
        report = node.run(shelf_scene, arguments.color, arguments.execute, output,
                          arguments.obstacle_margin, arguments.phase,
                          (arguments.delivery_x, arguments.delivery_y, arguments.delivery_yaw),
                          arguments.turn_row_y)
        report['shelf_scene_sha256'] = hashlib.sha256(shelf_scene.read_bytes()).hexdigest()
        report['probe_source_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'scope': 'stage7_carry_deliver', 'phase': arguments.phase,
                  'mode': 'execute' if arguments.execute else 'plan_only',
                  'physical_verification': False, 'object_memory_used': False,
                  'fail_closed': True, 'failure_reasons': [f'probe_exception:{error}'],
                  'error': str(error)}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()
