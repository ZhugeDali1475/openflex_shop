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
import subprocess
import sys
import time
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rosidl_runtime_py.set_message import set_message_fields
from trajectory_msgs.msg import JointTrajectory

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_thesis_mujoco'))
from probe_openflex_visual_grasp_execute import (  # noqa: E402
    OBSTACLE_CLEARANCE_M,
    OnlineVisualGraspExecuteProbe,
)
from openflex_thesis_mujoco.release_verification import (  # noqa: E402
    object_settled_on_surface,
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

# -- Stage 7b: delivery / release --------------------------------------------
# The delivery *surface* is frozen static known-map geometry (the v9
# ``thesis_delivery_top`` box, 1.2 x 0.8 m, top face at z=0.765 m).  Derived from
# the frozen runtime config and the frozen MJCF, never from a live object pose.
DELIVERY_DESTINATION = 'sim_delivery_top_left'
DELIVERY_SURFACE_CENTER_TOP = (-2.40, 3.60, 0.765)
DELIVERY_SURFACE_HALF_XY = (0.60, 0.40)
DELIVERY_OBJECT_HALF_SIZE = (0.035, 0.03, 0.08)  # thesis_object_geom / 2
DELIVERY_DROP_CLEARANCE_M = 0.015  # release centre sits one short-drop above settle
LEFT_ARM_JOINTS = tuple(f'openarmx_left_joint{index}' for index in range(1, 8))
RIGHT_ARM_JOINTS = tuple(f'openarmx_right_joint{index}' for index in range(1, 8))
CONTROLLER_ENDPOINTS = {
    'lift': '/lift_joint_controller/follow_joint_trajectory',
    'right_arm': '/right_joint_trajectory_controller/follow_joint_trajectory',
}
RIGHT_FINGER_JOINT = 'openarmx_right_finger_joint1'
PLACE_PROBE_SCRIPT = 'probe_openflex_place_trajectory.py'
PLACE_PROBE_TIMEOUT_SEC = 420.0
PLACE_SETTLE_TIMEOUT_SEC = 20.0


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
        # Stage 7b executes the audited place/retreat joint trajectories through
        # the bridge's own paired controllers (the same servers MoveIt drives).
        self.arm_clients = {
            name: ActionClient(self, FollowJointTrajectory, endpoint)
            for name, endpoint in CONTROLLER_ENDPOINTS.items()
        }
        self.scene_model = None
        self.scene_config = None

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

    # -- deliver / release (7b) ---------------------------------------------
    @staticmethod
    def _trajectory_seconds(trajectory):
        if not trajectory.points:
            return 0.0
        point = trajectory.points[-1]
        return float(point.time_from_start.sec) + float(point.time_from_start.nanosec) / 1e9

    def _send_paired_trajectories(self, trajectory, label):
        """Drive the bridge's lift + right-arm controllers on one joint path.

        Mirrors the reviewed executor: both controller goals are sent before
        either is awaited so the shared time-parameterised path is followed.
        """
        pending = []
        for name, joints in (('lift', ('lift_joint',)),
                             ('right_arm', RIGHT_ARM_JOINTS)):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(joints)
            try:
                indices = [trajectory.joint_names.index(joint) for joint in joints]
            except ValueError as error:
                return {'ok': False, 'error': f'{label}: trajectory misses {error}'}
            for point in trajectory.points:
                converted = deepcopy(point)
                converted.positions = [float(point.positions[index]) for index in indices]
                converted.velocities, converted.accelerations, converted.effort = [], [], []
                goal.trajectory.points.append(converted)
            client = self.arm_clients[name]
            if not client.wait_for_server(timeout_sec=5.0):
                return {'ok': False, 'error': f'{label}: {name} controller unavailable'}
            send = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send, timeout_sec=10.0)
            handle = send.result() if send.done() else None
            if handle is None or not handle.accepted:
                return {'ok': False, 'error': f'{label}: {name} goal rejected'}
            pending.append((name, handle, handle.get_result_async()))
        deadline = time.monotonic() + self._trajectory_seconds(trajectory) + 45.0
        while any(not future.done() for _, _, future in pending) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        statuses, ok = {}, True
        for name, handle, future in pending:
            if not future.done():
                handle.cancel_goal_async()
                statuses[name] = {'status': None, 'error': 'goal timeout'}
                ok = False
                continue
            response = future.result()
            statuses[name] = {'status': int(response.status),
                              'error_code': int(response.result.error_code),
                              'error_string': str(response.result.error_string)}
            if (response.status != GoalStatus.STATUS_SUCCEEDED
                    or response.result.error_code != 0):
                ok = False
        return {'ok': ok, 'controllers': statuses}

    def _execute_trajectory_object(self, trajectory, entry, label):
        """Validate the start pose and drive the bridge controllers on it."""
        entry['planned_points'] = len(trajectory.points)
        entry['duration_sec'] = self._trajectory_seconds(trajectory)
        joints, _ = self.samples.get('joints', (None, 0))
        measured = dict(zip(joints.name, joints.position)) if joints is not None else {}
        drift = {name: abs(measured[name] - float(expected))
                 for name, expected in zip(trajectory.joint_names, trajectory.points[0].positions)
                 if name in measured}
        entry['max_start_drift_m'] = max(drift.values()) if drift else None
        if drift and entry['max_start_drift_m'] > 0.02:
            entry['error'] = 'robot moved since the verified trajectory start'
            return entry
        result = self._send_paired_trajectories(trajectory, label)
        entry.update(result)
        return entry

    def _execute_place_phase(self, phase, label):
        """Send one audited place phase to the bridge controllers."""
        entry = {'phase': phase.get('phase'), 'ok': False,
                 'trajectory_samples_valid': bool(phase.get('trajectory_samples_valid')),
                 'mujoco_environment_samples_valid': bool(
                     phase.get('mujoco_environment_samples_valid'))}
        if not (entry['trajectory_samples_valid']
                and entry['mujoco_environment_samples_valid']):
            entry['error'] = 'phase was not sample-audited end to end'
            return entry
        trajectory = JointTrajectory()
        # ``set_message_fields`` mutates its source: it replaces nested point
        # dicts with message objects.  Always feed it a throwaway copy so the
        # loaded probe report stays a plain JSON structure for later reuse.
        set_message_fields(trajectory, deepcopy(
            phase['planning_response']['trajectory']['joint_trajectory']))
        return self._execute_trajectory_object(trajectory, entry, label)

    @staticmethod
    def _reversed_joint_trajectory(joint_trajectory_ordered):
        """Time-reverse an audited joint trajectory (end pose -> start pose).

        The retreat retraces the already-audited pre-place/place path backwards
        with the now-empty gripper, so it never needs a *new* collision-avoiding
        plan against the freshly released box (which the legacy fixed retract
        target grazes by ~0.07 mm on the v9 model).
        """
        trajectory = JointTrajectory()
        set_message_fields(trajectory, deepcopy(joint_trajectory_ordered))
        if not trajectory.points:
            return trajectory
        total = (float(trajectory.points[-1].time_from_start.sec)
                 + float(trajectory.points[-1].time_from_start.nanosec) / 1e9)
        reversed_points = []
        for point in reversed(trajectory.points):
            converted = deepcopy(point)
            elapsed = float(point.time_from_start.sec) + float(point.time_from_start.nanosec) / 1e9
            remaining = max(0.0, total - elapsed)
            converted.time_from_start.sec = int(remaining)
            converted.time_from_start.nanosec = int(round((remaining - int(remaining)) * 1e9))
            reversed_points.append(converted)
        trajectory.points = reversed_points
        return trajectory

    def _retreat_by_reversing_plan(self, place_report, report):
        """Retreat by retracing the audited place plan end pose -> transport."""
        phases = place_report.get('phases') or []
        if not phases:
            report['failure_reasons'].append('retreat_no_audited_plan_to_reverse')
            return False
        ok = True
        for phase in reversed(phases):
            joint_trajectory = phase.get('planning_response', {}).get(
                'trajectory', {}).get('joint_trajectory')
            if not joint_trajectory:
                report['failure_reasons'].append(
                    f"retreat_missing_trajectory:{phase.get('phase')}")
                ok = False
                break
            entry = {'phase': f"reverse:{phase.get('phase')}", 'ok': False,
                     'trajectory_samples_valid': bool(phase.get('trajectory_samples_valid')),
                     'mujoco_environment_samples_valid': bool(
                         phase.get('mujoco_environment_samples_valid'))}
            trajectory = self._reversed_joint_trajectory(joint_trajectory)
            entry = self._execute_trajectory_object(
                trajectory, entry, f"retreat:reverse:{phase.get('phase')}")
            report['retreat_phases'].append(entry)
            if not entry.get('ok'):
                ok = False
                break
        return ok

    def _run_place_probe(self, extra_arguments, label):
        """Run the reviewed planning-only place probe and load its report.

        The probe is planning-only (``trajectory_execution: false``); it computes
        and sample-audits the pre-place/place/retreat joint trajectories against
        the exact frozen MuJoCo model, and this probe executes them through the
        bridge controllers.  The delivery target it returns is derived from the
        frozen table geometry and the measured base, never from the object's
        map ground-truth position.
        """
        if self.scene_model is None or self.scene_config is None:
            return {'blocked_at': 'scene_model_or_config_unset',
                    'error': 'run() must be given the frozen scene model and config'}
        script = ROOT / 'scripts' / PLACE_PROBE_SCRIPT
        command = ['/usr/bin/python3', str(script),
                   '--model-path', str(self.scene_model),
                   '--destination', DELIVERY_DESTINATION, *extra_arguments]
        environment = os.environ.copy()
        environment['OPENFLEX_SIM_SCENE_MODEL'] = str(self.scene_model)
        environment['OPENFLEX_SIM_SCENE_CONFIG'] = str(self.scene_config)
        started = time.monotonic()
        try:
            process = subprocess.run(command, cwd=str(ROOT), env=environment,
                                     capture_output=True, text=True,
                                     timeout=PLACE_PROBE_TIMEOUT_SEC)
        except subprocess.TimeoutExpired:
            return {'blocked_at': f'{label}_probe_timeout',
                    'error': f'place probe exceeded {PLACE_PROBE_TIMEOUT_SEC:.0f}s'}
        result = {'_probe_returncode': process.returncode,
                  '_probe_elapsed_sec': round(time.monotonic() - started, 3)}
        path = None
        for line in process.stdout.splitlines():
            stripped = line.strip()
            if stripped.startswith(str(ROOT)) and stripped.endswith('result.json'):
                path = Path(stripped)
        result['_probe_result_path'] = str(path) if path else None
        if path is not None and path.is_file():
            loaded = json.loads(path.read_text())
            if isinstance(loaded, dict):
                result.update(loaded)
                # keep the raw probe provenance visible even after the merge
                result['_probe_returncode'] = process.returncode
        else:
            result.setdefault('error', 'place probe produced no result.json')
        result['_probe_stdout_tail'] = process.stdout[-1500:]
        result['_probe_stderr_tail'] = process.stderr[-1500:]
        return result

    def _wait_place_status(self, object_id, destination_id, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        last = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            message, received = self.samples.get('place_status', (None, 0))
            if message is None or time.monotonic() - received > 1.0:
                continue
            last = {'object_id': str(message.object_id),
                    'destination_id': str(message.destination_id),
                    'target_reached': bool(message.target_reached),
                    'released': bool(message.released),
                    'verified': bool(message.verified),
                    'failure_code': int(message.failure_code),
                    'detail': str(message.detail)}
            if message.object_id != object_id or message.destination_id != destination_id:
                continue
            if message.failure_code:
                return last, 'failure'
            if message.target_reached and message.released and message.verified:
                return last, 'verified'
        return last, 'timeout'

    def deliver_and_report(self, carry_report):
        report = {
            'scope': 'stage7_carry_deliver', 'phase': 'deliver',
            'mode': 'execute',
            'physical_verification': False, 'object_memory_used': False,
            'carry': carry_report,
            'moveit_mode_request': None, 'preplace_executed': False,
            'place_executed': False, 'place_path_phases': [],
            'place_mode_request': None, 'release_requested': False,
            'delivery_target_map': None, 'place_status': None,
            'release_status': None, 'retreat_mode_request': None,
            'retreat_strategy': None, 'retreat_executed': False,
            'retreat_phases': [],
            'independent_release_verified': False,
            'deliver_success': False, 'fail_closed': False, 'failure_reasons': [],
            'evaluation': {'physical_verification': False,
                           'backend': 'MuJoCo_actual_pose_release_with_contact_settling_NOT_PHYSICAL'},
        }
        reasons = report['failure_reasons']
        if not carry_report.get('carry_success'):
            report['fail_closed'] = True
            reasons.append('upstream_carry_not_successful')
            return report

        status = self._latest_grasp_status(3.0)
        retained = bool(status and status.get('contact_detected')
                        and status.get('object_retained') and status.get('verified'))
        report['retained_before_place'] = retained
        if not retained:
            report['fail_closed'] = True
            reasons.append('object_not_retained_before_place')
            return report

        # 1. MoveIt owns the arm again for the pre-place motion.
        mode = self._ensure_mode(ControlMode.MOVEIT, 'stage7 deliver: pre-place arm motion',
                                 timeout_sec=25.0)
        report['moveit_mode_request'] = mode
        if not mode.get('accepted'):
            report['fail_closed'] = True
            reasons.append(f"moveit_mode_rejected:{mode.get('message')}")
            return report
        self._wait_arm_control_valid(10.0)

        # 2. Reviewed planning-only place probe: audited pre-place + place paths.
        place = self._run_place_probe([], 'preplace')
        report['place_plan'] = self._place_probe_summary(place)
        if not place.get('place_paths_valid'):
            report['fail_closed'] = True
            reasons.append(f"place_plan_rejected:{place.get('blocked_at') or place.get('error')}")
            return report
        target = [float(value) for value in place['release_center_map']]
        target[2] -= DELIVERY_DROP_CLEARANCE_M
        report['delivery_target_map'] = target

        # 3. Execute preplace then place through the bridge controllers.
        for phase in place['phases']:
            entry = self._execute_place_phase(phase, f"place:{phase.get('phase')}")
            report['place_path_phases'].append(entry)
            if not entry.get('ok'):
                report['fail_closed'] = True
                reasons.append(f"place_phase_failed:{phase.get('phase')}")
                self._safe_hold('stage7 deliver: place phase failed')
                return report
        report['preplace_executed'] = True
        report['place_executed'] = True

        status = self._latest_grasp_status(3.0)
        if not (status and status.get('object_retained')):
            report['fail_closed'] = True
            reasons.append('object_lost_before_release')
            self._safe_hold('stage7 deliver: object lost before release')
            return report

        # 4. PLACE mode + actual-pose release request.
        diagnostic, _ = self._fresh_diagnostic(timeout_sec=3.0)
        object_id = (diagnostic or {}).get('object_id')
        if FixedPlaceControl is None or self.place_publisher is None or not object_id:
            report['fail_closed'] = True
            reasons.append('place_contract_unavailable')
            self._safe_hold('stage7 deliver: place contract unavailable')
            return report
        report['evaluation']['object_id'] = object_id
        mode = self._ensure_mode(ControlMode.PLACE, 'stage7 deliver: release', timeout_sec=20.0)
        report['place_mode_request'] = mode
        if not mode.get('accepted'):
            report['fail_closed'] = True
            reasons.append(f"place_mode_rejected:{mode.get('message')}")
            self._safe_hold('stage7 deliver: place mode rejected')
            return report

        command = FixedPlaceControl()
        command.header.frame_id = 'map'
        command.delivery_pose.header.frame_id = 'map'
        command.object_id = object_id
        command.destination_id = DELIVERY_DESTINATION
        command.active_arm = 2
        command.reason = 'stage7 deliver: actual-pose release'
        command.delivery_pose.pose.position.x = target[0]
        command.delivery_pose.pose.position.y = target[1]
        command.delivery_pose.pose.position.z = target[2]
        command.delivery_pose.pose.orientation.w = 1.0
        command.header.stamp = self.get_clock().now().to_msg()
        command.delivery_pose.header.stamp = command.header.stamp
        command.enabled = True
        self.place_publisher.publish(command)
        report['release_requested'] = True
        place_status, outcome = self._wait_place_status(
            object_id, DELIVERY_DESTINATION, PLACE_SETTLE_TIMEOUT_SEC)
        report['place_status'] = place_status
        report['release_status'] = outcome

        # Cancel any lingering request regardless of outcome.
        command.enabled = False
        command.header.stamp = self.get_clock().now().to_msg()
        self.place_publisher.publish(command)

        if outcome != 'verified':
            report['fail_closed'] = True
            reasons.append(f'release_not_verified:{outcome}')
            self._safe_hold('stage7 deliver: release not verified')
            return report

        # 5. MoveIt retreat: retrace the audited place plan in reverse with the
        # now-empty gripper, so the arm returns to the transport posture along a
        # path that was already sample-audited (and is strictly less constrained
        # once the payload has been released).
        mode = self._ensure_mode(ControlMode.MOVEIT, 'stage7 deliver: retreat',
                                 timeout_sec=20.0)
        report['retreat_mode_request'] = mode
        if not mode.get('accepted'):
            report['fail_closed'] = True
            reasons.append(f"retreat_mode_rejected:{mode.get('message')}")
            self._safe_hold('stage7 deliver: retreat mode rejected')
            return report
        self._wait_arm_control_valid(10.0)
        report['retreat_strategy'] = 'reverse_audited_place_plan'
        if not self._retreat_by_reversing_plan(place, report):
            report['fail_closed'] = True
            reasons.append('retreat_reverse_retrace_failed')
            self._safe_hold('stage7 deliver: retreat failed')
            return report
        report['retreat_executed'] = True

        # 6. Independent post-retreat release verification.
        report.update(self._verify_release(target))
        diagnostic, _ = self._fresh_diagnostic(timeout_sec=3.0)
        report['safety_stop'] = (diagnostic or {}).get('safety_stop')
        report['deliver_success'] = bool(
            report['independent_release_verified']
            and report.get('safety_stop') is None
            and outcome == 'verified')
        if not report['deliver_success']:
            report['fail_closed'] = True
            if not report['independent_release_verified']:
                reasons.append('independent_release_verification_failed')
            if report.get('safety_stop') is not None:
                reasons.append('mujoco_safety_stop')
            self._safe_hold('stage7 deliver: independent verification failed')
        else:
            self._safe_hold('stage7 deliver: complete')
        return report

    @staticmethod
    def _place_probe_summary(probe):
        if not probe:
            return None
        return {
            'place_paths_valid': bool(probe.get('place_paths_valid')),
            'blocked_at': probe.get('blocked_at'),
            'error': probe.get('error'),
            'selected_base_xyyaw': probe.get('selected_base_xyyaw'),
            'release_center_map': probe.get('release_center_map'),
            'release_rejected': probe.get('release_rejected'),
            'destination_body': probe.get('destination_body'),
            'destination_surface_geom': probe.get('destination_surface_geom'),
            'phases': [{'phase': phase.get('phase'),
                        'trajectory_samples_valid': phase.get('trajectory_samples_valid'),
                        'mujoco_environment_samples_valid': phase.get('mujoco_environment_samples_valid')}
                       for phase in (probe.get('phases') or [])],
            'retreat_clearance_attempts': probe.get('retreat_clearance_attempts'),
            'probe_returncode': probe.get('_probe_returncode'),
            'probe_result_path': probe.get('_probe_result_path'),
        }

    def _verify_release(self, target):
        """Re-observe the settled payload and re-run the settle predicate."""
        diagnostic, _ = self._fresh_diagnostic(timeout_sec=3.0)
        joints, _ = self.samples.get('joints', (None, 0))
        positions = dict(zip(joints.name, joints.position)) if joints is not None else {}
        entry = {'independent_release_verified': False}
        if diagnostic is None:
            entry['error'] = 'no diagnostic for release verification'
            return entry
        report_position = diagnostic['object_pose']['position_m']
        report_orientation = diagnostic['object_pose']['orientation_xyzw']
        velocity = diagnostic['object_velocity_linear_angular']
        gripper_open = bool(positions.get(RIGHT_FINGER_JOINT, 0.0) >= 0.03)
        supported = bool(diagnostic.get('delivery_support_contact'))
        attached = diagnostic.get('attached_arm') is not None
        surface_center = [DELIVERY_SURFACE_CENTER_TOP[0], DELIVERY_SURFACE_CENTER_TOP[1],
                          DELIVERY_SURFACE_CENTER_TOP[2] - 0.02]
        surface_half = [DELIVERY_SURFACE_HALF_XY[0], DELIVERY_SURFACE_HALF_XY[1], 0.02]
        verified = object_settled_on_surface(
            report_position, report_orientation, list(DELIVERY_OBJECT_HALF_SIZE),
            list(target), surface_center, surface_half, list(velocity),
            supported, attached, gripper_open)
        entry.update({
            'independent_release_verified': bool(verified),
            'object_pose_position_m': [float(value) for value in report_position],
            'object_velocity_linear_angular': [float(value) for value in velocity],
            'delivery_support_contact': supported,
            'delivery_support_destination_id': diagnostic.get('delivery_support_destination_id'),
            'attached_arm': diagnostic.get('attached_arm'),
            'gripper_open': gripper_open,
            'target_map': [float(value) for value in target],
            'surface_center_map': surface_center,
            'surface_half_size_xy_m': list(DELIVERY_SURFACE_HALF_XY),
        })
        return entry

    def _safe_hold(self, reason):
        try:
            return self._request_mode(ControlMode.HOLD, reason)
        except Exception as error:  # pragma: no cover - best-effort terminal stop
            return {'accepted': False, 'message': str(error)}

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
        carry_report = self.carry_and_report(grasp_report, phase, execute, output,
                                             delivery_xy_yaw, turn_row_y)
        if phase == 'deliver' and execute:
            return self.deliver_and_report(carry_report)
        return carry_report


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
    parser.add_argument('--scene-model', type=Path, default=None,
                        help='frozen v9 MJCF scene, used by the place planning probe')
    parser.add_argument('--scene-config', type=Path, default=None,
                        help='frozen runtime config, used by the place planning probe')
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
    if arguments.scene_model is not None:
        node.scene_model = arguments.scene_model.expanduser().resolve(strict=True)
    if arguments.scene_config is not None:
        node.scene_config = arguments.scene_config.expanduser().resolve(strict=True)
    try:
        report = node.run(shelf_scene, arguments.color, arguments.execute, output,
                          arguments.obstacle_margin, arguments.phase,
                          (arguments.delivery_x, arguments.delivery_y, arguments.delivery_yaw),
                          arguments.turn_row_y)
        report['shelf_scene_sha256'] = hashlib.sha256(shelf_scene.read_bytes()).hexdigest()
        report['probe_source_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        if node.scene_model is not None:
            report['scene_model_sha256'] = hashlib.sha256(node.scene_model.read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'scope': 'stage7_carry_deliver', 'phase': arguments.phase,
                  'mode': 'execute' if arguments.execute else 'plan_only',
                  'physical_verification': False, 'object_memory_used': False,
                  'fail_closed': True, 'failure_reasons': [f'probe_exception:{error}'],
                  'error': str(error), 'traceback': traceback.format_exc()}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()
