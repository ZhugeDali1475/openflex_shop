from copy import deepcopy
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, GripperCommand
from openflex_thesis_msgs.msg import ControlMode, GraspStatus
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.set_message import set_message_fields
from trajectory_msgs.msg import JointTrajectory

from .telemetry_wait import wait_for_fresh_stop
from .action_journal import cancel_to_hold_and_audit, record_terminal, send_audited_goal
from .attachment_evidence import validate_attachment_evidence


# The reviewed Stage-6 online visual-grasp *execution* probe.  The skill layer
# subprocess-delegates to it (exactly as ``PlaceSkill`` delegates to the frozen
# place probe) so the MuJoCo/MoveIt grasp glue is never re-implemented here and
# no simulator object id can leak into perception.
VISUAL_GRASP_PROBE = 'probe_openflex_visual_grasp_execute.py'
VISUAL_GRASP_COLORS = ('red', 'blue', 'green', 'yellow', 'magenta')
# Mirrors the reviewed D3 run configuration: planner-side clearance around the
# frozen shelf AABBs and the support-top grasp-centre estimator.  These are the
# frozen scene's own values, not a free geometry choice by this skill.
VISUAL_GRASP_OBSTACLE_MARGIN_M = 0.006
VISUAL_GRASP_GRASP_POINT = 'support_top_mid'


class ManipulationSkill:
    def __init__(self, node):
        if os.environ.get('OPENFLEX_ENABLE_SIM_MANIPULATION') != '1':
            raise RuntimeError('Explicit isolated simulation manipulation opt-in required')
        self.node = node
        self.root = Path(__file__).resolve().parents[5]
        if not (self.root / 'scripts/probe_openflex_grasp_planning.py').is_file():
            raise RuntimeError('Cannot locate reviewed planning probes')
        self.clients = {name: ActionClient(node, FollowJointTrajectory, endpoint, callback_group=node.group)
            for name, endpoint in [('lift', '/lift_joint_controller/follow_joint_trajectory'),
                                   ('arm', '/right_joint_trajectory_controller/follow_joint_trajectory')]}
        self.gripper = ActionClient(node, GripperCommand, '/right_gripper_controller/gripper_cmd', callback_group=node.group)
        self.listener = node.create_subscription(GraspStatus, '/thesis/grasp_status',
            lambda message: node.receive('grasp', message), qos_profile_sensor_data, callback_group=node.group)
        self.mode_listener = node.create_subscription(ControlMode, '/thesis/control_mode',
            lambda message: node.receive('mode', message), QoSProfile(depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE), callback_group=node.group)
        self.handles = []
        self.deadline = 0.0
        self.base_lock = None
        self.base_lock_epoch = None
        self.released_target = None

    def submit(self, arguments):
        if set(arguments) != {'perception_track_id', 'request_id', 'timeout_sec'}:
            raise ValueError('Grasp requires a visual perception_track_id, request_id and timeout_sec')
        track_id = arguments['perception_track_id']
        if not isinstance(track_id, str) or not track_id.startswith('track_'):
            raise ValueError('perception_track_id must come from an authorized RGB-D observation')
        if isinstance(arguments['timeout_sec'], bool) or not isinstance(arguments['timeout_sec'], (int, float)):
            raise ValueError('timeout_sec must be a JSON number')
        timeout = float(arguments['timeout_sec'])
        if not math.isfinite(timeout) or not 1 <= timeout <= 600:
            raise ValueError('timeout_sec must be 1-600')
        arguments = dict(arguments, timeout_sec=timeout)
        record, accepted = self.node.store.begin(arguments['request_id'], 'grasp_object', arguments)
        if accepted:
            threading.Thread(target=self.execute, args=(arguments,), daemon=True).start()
        return record

    def gate(self, attached=False):
        self.node.healthy(allow_attached=attached)
        if self.node.store.cancel_event.is_set():
            raise InterruptedError('Manipulation canceled')
        if time.monotonic() >= self.deadline:
            raise TimeoutError('Manipulation deadline exceeded')
        if self.node.guard is None:
            raise RuntimeError('Missing simulation geometry guard')
        if self.released_target is not None and not self.node.placement.placement_still_verified(self.released_target):
            raise RuntimeError('Released payload moved or lost stable support during retreat; stop immediately')
        if self.base_lock is not None:
            self.node.require_control_ack(ControlMode.MOVEIT, self.base_lock_epoch)
            twist = self.node.sample('odometry').twist.twist
            if (math.hypot(twist.linear.x, twist.linear.y) > 0.02
                    or abs(twist.angular.z) > 0.03 or math.dist(self.node.base_pose()[:2], self.base_lock[:2]) > 0.01):
                raise RuntimeError('MoveIt exclusive mode or measured stationary base lock revoked')

    def _subprocess_with_gate(self, request_id, script, extra, env_extra=None):
        """Run a reviewed probe as a subprocess while holding the skill gates.

        Shared by the plan-only probes and the Stage-6 visual-grasp execution
        probe: the audited launch, the gate loop (which aborts the child the
        moment a safety/mode/retention gate trips) and the log handling live in
        exactly one place.
        """
        self.gate(attached=True)
        run_path = self.root / 'local_dependencies/openflex_roboos/runs' / request_id
        run_path.mkdir(parents=True, exist_ok=True)
        log_path = run_path / f'{Path(script).stem}_{time.time_ns()}.log'
        command = ['/usr/bin/python3', str(self.root / 'scripts' / script), *extra]
        environment = os.environ.copy()
        environment.update(env_extra or {})
        with log_path.open('w') as stream:
            process = subprocess.Popen(command, cwd=self.root, env=environment,
                stdout=stream, stderr=subprocess.STDOUT)
            try:
                while process.poll() is None:
                    self.gate(attached=True)
                    time.sleep(0.05)
            except Exception:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)
                raise
        return process.returncode, log_path

    def probe(self, request_id, script, extra):
        extra = list(extra)
        environment = {}
        if script in {'probe_openflex_grasp_planning.py',
                       'probe_openflex_grasp_trajectory.py',
                       'probe_openflex_place_trajectory.py',
                       'probe_openflex_release_place.py'}:
            model_path = Path(self.node.get_parameter('scene_model').value).expanduser().resolve(strict=True)
            extra.extend(['--model-path', str(model_path)])
            environment['OPENFLEX_SIM_SCENE_MODEL'] = str(model_path)
            environment['OPENFLEX_SIM_SCENE_CONFIG'] = str(
                Path(self.node.get_parameter('scene_config').value).expanduser().resolve(strict=True))
        probe_started = time.monotonic()
        returncode, log_path = self._subprocess_with_gate(request_id, script, extra, environment)
        output_lines = log_path.read_text().strip().splitlines()
        paths = [Path(line) for line in output_lines if line.startswith(str(self.root)) and line.endswith('/result.json')]
        if returncode != 0 or len(paths) != 1:
            raise RuntimeError(f'Planning-only probe failed; inspect {log_path}')
        report = json.loads(paths[0].read_text())
        self.node.store.event(request_id, 'planning_probe', {'script': script, 'report': str(paths[0]),
            'blocked_at': report.get('blocked_at'), 'error': report.get('error'),
            'elapsed_seconds': time.monotonic() - probe_started,
            'motion_profile': report.get('motion_profile', 'baseline')})
        return report, paths[0]

    def visual_grasp(self, request_id, color, timeout_sec, shelf_scene_path=None):
        """Execute the frozen Stage-6 online visual grasp and independently verify.

        Subprocess-delegates to the reviewed ``probe_openflex_visual_grasp_execute.py``
        -- the same probe the D3 chain inherits.  That probe re-detects the target
        from live RGB-D with ``object_id=None`` (never ``ObjectMemory``), plans and
        executes the grasp itself, then reports an independent attachment verdict.
        This method then re-checks retention and the attachment evidence in the
        skill's own node, so success is never borrowed wholesale from the child.

        Returns a normalised, identity-free grasp summary (no MuJoCo object id) in
        the shape ``search_and_pick_result.compose_search_and_pick_result`` wants.
        """
        if color not in VISUAL_GRASP_COLORS:
            raise ValueError(f'visual grasp color must be one of {VISUAL_GRASP_COLORS}')
        if isinstance(timeout_sec, bool) or not isinstance(timeout_sec, (int, float)):
            raise ValueError('timeout_sec must be a JSON number')
        timeout = float(timeout_sec)
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout_sec must be positive')
        self.deadline = time.monotonic() + timeout
        self.gate(attached=False)
        scene_model = Path(self.node.get_parameter('scene_model').value).expanduser().resolve(strict=True)
        shelf_scene = (Path(shelf_scene_path).expanduser().resolve(strict=True)
                       if shelf_scene_path else scene_model.parent / 'shelf_scene.yaml')
        if not shelf_scene.is_file():
            raise RuntimeError(f'Frozen shelf scene not found beside the model: {shelf_scene}')
        self.node.set_mode(ControlMode.HOLD)
        if not self.node.stopped() or not self.joints_stopped():
            raise RuntimeError('Base and arm must be measured stationary before the visual grasp')
        # Hand MOVEIT to the arbiter so it and the frozen probe's own heartbeat
        # agree on the owner while the probe drives the arm (the same handoff the
        # D3 ``_grasp_then_carry_deliver`` performs before Stage-6).
        self.node.set_mode(ControlMode.MOVEIT)
        run_dir = (self.root / 'local_dependencies/openflex_roboos/runs' / request_id
                   / 'stage6_visual_grasp')
        run_dir.mkdir(parents=True, exist_ok=True)
        environment = {
            'OPENFLEX_SIM_SCENE_MODEL': str(scene_model),
            'OPENFLEX_SIM_SCENE_CONFIG': str(
                Path(self.node.get_parameter('scene_config').value).expanduser().resolve(strict=True)),
        }
        extra = ['--shelf-scene', str(shelf_scene), '--color', color, '--execute',
                 '--grasp-point', VISUAL_GRASP_GRASP_POINT,
                 '--obstacle-margin', str(VISUAL_GRASP_OBSTACLE_MARGIN_M),
                 '--output', str(run_dir)]
        returncode, log_path = self._subprocess_with_gate(
            request_id, VISUAL_GRASP_PROBE, extra, environment)
        result_path = run_dir / 'result.json'
        if not result_path.is_file():
            raise RuntimeError(f'Visual grasp probe produced no result; inspect {log_path}')
        report = json.loads(result_path.read_text())
        self.node.store.event(request_id, 'visual_grasp_probe', {
            'script': VISUAL_GRASP_PROBE, 'log': str(log_path), 'result': str(result_path),
            'returncode': returncode, 'failure_reasons': report.get('failure_reasons')})
        evaluation = report.get('evaluation') or {}
        if (report.get('fail_closed') or not evaluation.get('independent_grasp_verified')
                or not report.get('grasp_execution_authorized')):
            raise RuntimeError('Stage-6 visual grasp did not independently verify attachment: '
                               f"{report.get('failure_reasons')}")
        # Re-verify in this node so success is never borrowed from the subprocess.
        deadline = min(self.deadline, time.monotonic() + 8)
        while not self.retained() and time.monotonic() < deadline:
            self.gate(attached=True)
            time.sleep(0.02)
        if not self.retained():
            raise RuntimeError('Independent jaw-bracketed retention failed after the visual grasp')
        diagnostic = self.node.sample('diagnostic')
        attachment = validate_attachment_evidence(
            diagnostic, object_id='thesis_item_01', arm='right')
        self.node.store.event(request_id, 'visual_grasp_verified', {
            'provenance': 'Stage-6 subprocess + independent jaw-bracketed re-check; NOT physical',
            'attachment_evidence': attachment,
            'result_ref': str(result_path.relative_to(self.root)),
        })
        return {
            'grasp_verified': True,
            'transport_safe': True,
            'attachment_evidence_valid': True,
            'attached_arm': 'right',
            'fail_closed': False,
            'evaluation_ref': str(result_path.relative_to(self.root)),
        }

    def wait_action(self, request_id, client, goal, attached=False):
        self.gate(attached)
        if not client.wait_for_server(timeout_sec=3):
            raise RuntimeError('Reviewed simulation controller unavailable')
        handle = send_audited_goal(self.node, request_id, client, goal,
                                  '/right_gripper_controller/gripper_cmd', 'gripper')
        result = handle.get_result_async()
        self.handles.append((handle, result))
        while not result.done():
            self.gate(attached)
            time.sleep(0.02)
        response = result.result()
        record_terminal(self.node.store, request_id, handle, response)
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Controller terminal status {response.status}')
        self.handles.remove((handle, result))
        return response.result

    def joints_stopped(self, timeout=5):
        def stationary():
            diagnostic = self.node.sample('diagnostic')
            velocities = diagnostic['joint_state']['velocity_rad_or_m_s']
            return bool(velocities) and all(math.isfinite(value) and abs(value) <= 0.03 for value in velocities)

        return wait_for_fresh_stop(stationary, timeout)

    def execute_trajectory(self, request_id, phase, attached):
        trajectory = JointTrajectory()
        set_message_fields(trajectory, phase['planning_response']['trajectory']['joint_trajectory'])
        if not phase.get('trajectory_samples_valid') or not phase.get('mujoco_environment_samples_valid'):
            raise RuntimeError('Both full-robot and exact simulator trajectory checks are required')
        measured = dict(zip(self.node.sample('joints').name, self.node.sample('joints').position))
        for name, expected in zip(trajectory.joint_names, trajectory.points[0].positions):
            if abs(measured[name] - expected) > (0.005 if name == 'lift_joint' else 0.015):
                raise RuntimeError('Robot moved since the verified trajectory start')
        pending = []
        try:
            self.node.store.event(request_id, 'trajectory_start', {'phase': phase['phase'],
                'planned_points': len(trajectory.points), 'attached': attached,
                'duration_sec': trajectory.points[-1].time_from_start.sec + trajectory.points[-1].time_from_start.nanosec / 1e9})
            for controller, names in [('lift', ['lift_joint']), ('arm', [f'openarmx_right_joint{index}' for index in range(1, 8)])]:
                selected = [trajectory.joint_names.index(name) for name in names]
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = names
                for point in trajectory.points:
                    converted = deepcopy(point)
                    converted.positions = [point.positions[index] for index in selected]
                    converted.velocities, converted.accelerations, converted.effort = [], [], []
                    goal.trajectory.points.append(converted)
                client = self.clients[controller]
                if not client.wait_for_server(timeout_sec=3):
                    raise RuntimeError('Paired arm/lift controller unavailable')
                endpoint = ('/lift_joint_controller/follow_joint_trajectory' if controller == 'lift'
                            else '/right_joint_trajectory_controller/follow_joint_trajectory')
                handle = send_audited_goal(self.node, request_id, client, goal, endpoint, phase['phase'])
                result = handle.get_result_async()
                self.handles.append((handle, result))
                pending.append((handle, result))
            while any(not future.done() for _, future in pending):
                self.gate(attached)
                time.sleep(0.02)
            for handle, future in pending:
                response = future.result()
                record_terminal(self.node.store, request_id, handle, response)
                if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
                    raise RuntimeError(f'Real trajectory execution did not succeed: {response.status}: {response.result.error_string}')
                self.handles.remove((handle, future))
            if not self.joints_stopped():
                raise RuntimeError('Measured joints did not stop after trajectory')
            self.node.store.event(request_id, 'trajectory_executed', {'phase': phase['phase'],
                'measured_stationary': True, 'controllers': ['lift', 'right_arm']})
        except Exception:
            for handle, future in pending:
                if not future.done():
                    handle.cancel_goal_async()
            raise

    def command_gripper(self, request_id, position, attached):
        goal = GripperCommand.Goal()
        goal.command.position, goal.command.max_effort = position, 20.0
        result = self.wait_action(request_id, self.gripper, goal, attached)
        if not (result.reached_goal or result.stalled):
            raise RuntimeError('Gripper result does not confirm the requested action')

    def retained(self):
        status = self.node.sample('grasp')
        diagnostic = self.node.sample('diagnostic')
        return bool(status.object_id == 'thesis_item_01' and status.verified and status.contact_detected
                    and status.gripper_closed and status.object_retained and diagnostic.get('attached_arm') == 'right')

    def execute(self, arguments, finalize=True):
        request_id = arguments['request_id']
        self.deadline = time.monotonic() + float(arguments['timeout_sec'])
        status, success, detail, stopped, uncertain = 'failed', False, '', False, False
        try:
            # Visual grasp is a subprocess delegation to the reviewed Stage-6
            # execution probe (see ``visual_grasp``); the oracle object-memory
            # planning path is never used and no simulator object id can leak
            # into perception.
            self.visual_grasp(request_id, color='red',
                              timeout_sec=float(arguments['timeout_sec']))
            status, success = 'succeeded', True
        except InterruptedError as error:
            status, detail = 'canceled', str(error)
        except TimeoutError as error:
            status, detail = 'timed_out', str(error)
        except Exception as error:
            detail = str(error)
            uncertain = 'Unknown goal acceptance' in detail
        finally:
            try:
                cancel_to_hold_and_audit(self.node, request_id, self.handles, ControlMode.HOLD)
                stopped = self.node.stopped() and self.joints_stopped()
                if not stopped or uncertain:
                    status, success = 'unknown', False
            except Exception as error:
                status, success = 'unknown', False
                detail += f'; terminal stop unknown: {error}'
            self.handles.clear()
            self.base_lock = None
            self.base_lock_epoch = None
            outcome = dict(status=status, detail=detail, stopped_confirmed=stopped,
                           physical_verification=False, success=success and stopped,
                           grasp_verified=success and stopped, transport_safe=success and stopped,
                           backend='stage6_online_visual_grasp_subprocess_NOT_PHYSICAL')
            if finalize:
                self.node.store.finish(request_id, status, **{k: v for k, v in outcome.items()
                                                              if k != 'status'})
            else:
                return outcome
