#!/usr/bin/env python3
"""P0: task-conditioned base-pose feasibility map (plan only).

For the *exact* pickup grasp TCP pose and the *exact* delivery release TCP pose
recorded by the successful end-to-end runs, sweep planar base poses around the
nominal station and ask:

* does MoveIt ``/compute_ik`` find a right_arm_with_lift solution?
* does ``/check_state_validity`` accept the full robot state?
* does MuJoCo report a robot-environment contact at that posture?
* what is the joint-limit margin and the TCP Jacobian manipulability?

No motion is planned or executed.  The frozen scene, shelf YAML and reference
poses are hashed into the result.  Every attempted base is recorded; a base
that fails any check is kept in the denominator.
"""

import argparse
from copy import deepcopy
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

from geometry_msgs.msg import Pose, PoseStamped, Transform
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject,
                             PlanningSceneComponents, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetPlanningScene,
                             GetPositionIK, GetStateValidity)
import rclpy
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from shape_msgs.msg import SolidPrimitive
from tf2_geometry_msgs import do_transform_pose_stamped

ROOT = Path(__file__).resolve().parents[1]
for directory in ['scripts',
                  'openflex_ws/src/openflex_thesis/openflex_roboos_bridge',
                  'openflex_ws/src/openflex_thesis/openflex_thesis_control',
                  'openflex_ws/src/openflex_thesis/openflex_thesis_mujoco']:
    sys.path.insert(0, str(ROOT / directory))

import base_pose_feasibility as bpf
from base_pose_reference import ARM_GROUP_JOINTS, reference_for
from check_openflex_manipulation_safety import SafetyProbe
from openflex_roboos_bridge.navigation_guard import NavigationGuard
from openflex_roboos_bridge.visual_grasp_scene import load_shelf_scene


PLANNING_FRAME = 'map'
EXECUTION_GROUP = 'right_arm_with_lift'
IK_LINK = 'openarmx_right_hand_tcp'
TCP_BODY = 'openarmx_right_hand_tcp'
IK_TIMEOUT_SEC = 1.0
FLOOR_ID = 'openflex_grasp_safety_floor'
WHEELS = {'fl_wheel_link', 'fr_wheel_link', 'bl_wheel_link', 'br_wheel_link'}
BASE_TOKENS = ('base_link', 'wheel_link', 'chassis', 'swerve')


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True) + '\n')


def quaternion_angle_error(left, right):
    dot = abs(sum(float(a) * float(b) for a, b in zip(left, right)))
    dot = min(1.0, max(-1.0, dot))
    return math.degrees(2.0 * math.acos(dot))


class BasePoseFeasibilityProbe(SafetyProbe):
    def __init__(self):
        super().__init__()
        self.ik = self.create_client(GetPositionIK, '/compute_ik')

    # -- planning scene -----------------------------------------------------
    def _apply_scene(self, shelf_scene, margin_m):
        apply_request = ApplyPlanningScene.Request()
        apply_request.scene.is_diff = True
        apply_request.scene.robot_state.is_diff = True

        matrix_query = GetPlanningScene.Request()
        matrix_query.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        matrix = self.call(self.readback, matrix_query).scene.allowed_collision_matrix
        names = list(matrix.entry_names)
        rows = [list(entry.enabled) for entry in matrix.entry_values]
        if FLOOR_ID not in names:
            names.append(FLOOR_ID)
            for row in rows:
                row.append(False)
            rows.append([False] * len(names))
        floor = names.index(FLOOR_ID)
        for index, name in enumerate(names):
            allowed = name in WHEELS
            rows[index][floor] = allowed
            rows[floor][index] = allowed
        matrix.entry_names = names
        matrix.entry_values = [AllowedCollisionEntry(enabled=row) for row in rows]
        apply_request.scene.allowed_collision_matrix = matrix

        floor_collision = CollisionObject()
        floor_collision.header.frame_id = PLANNING_FRAME
        floor_collision.id = FLOOR_ID
        floor_collision.operation = CollisionObject.ADD
        floor_collision.pose.orientation.w = 1.0
        floor_primitive = SolidPrimitive()
        floor_primitive.type = SolidPrimitive.BOX
        floor_primitive.dimensions = [20.0, 20.0, 0.1]
        floor_pose = Pose()
        floor_pose.position.z = -0.05
        floor_pose.orientation.w = 1.0
        floor_collision.primitives = [floor_primitive]
        floor_collision.primitive_poses = [floor_pose]
        apply_request.scene.world.collision_objects.append(floor_collision)

        applied = []
        for index, box in enumerate(shelf_scene.obstacles):
            collision = CollisionObject()
            collision.header.frame_id = PLANNING_FRAME
            collision.id = f'base_pose_shelf_{index:02d}'
            collision.operation = CollisionObject.ADD
            minimum = [box.min_xyz[axis] - margin_m for axis in range(3)]
            maximum = [box.max_xyz[axis] + margin_m for axis in range(3)]
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [maximum[axis] - minimum[axis] for axis in range(3)]
            pose = Pose()
            pose.position.x = (minimum[0] + maximum[0]) / 2.0
            pose.position.y = (minimum[1] + maximum[1]) / 2.0
            pose.position.z = (minimum[2] + maximum[2]) / 2.0
            pose.orientation.w = 1.0
            collision.primitives = [primitive]
            collision.primitive_poses = [pose]
            apply_request.scene.world.collision_objects.append(collision)
            applied.append({'id': collision.id, 'min_xyz': minimum, 'max_xyz': maximum})

        result = self.call(self.apply, apply_request)
        if not result.success:
            raise RuntimeError('P0 planning scene application failed')

        query = GetPlanningScene.Request()
        query.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                                       | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        scene = self.call(self.readback, query).scene
        received = {collision.id for collision in scene.world.collision_objects}
        requested = {entry['id'] for entry in applied} | {FLOOR_ID}
        if not requested.issubset(received):
            raise RuntimeError('P0 planning scene readback missing obstacle geometry')
        read_matrix = scene.allowed_collision_matrix
        if FLOOR_ID not in read_matrix.entry_names:
            raise RuntimeError('P0 planning scene readback missing allowed collision matrix')
        floor_index = list(read_matrix.entry_names).index(FLOOR_ID)
        if any(bool(read_matrix.entry_values[index].enabled[floor_index]) != (name in WHEELS)
               for index, name in enumerate(read_matrix.entry_names)):
            raise RuntimeError('P0 only wheel-floor support contacts may be allowed')
        return {'applied_ids': sorted(requested), 'applied_obstacles': applied,
                'readback_ids': sorted(received)}

    def _measured(self):
        limit = time.monotonic() + 8.0
        while not {'joints', 'odometry', 'diagnostic'}.issubset(self.samples) \
                and time.monotonic() < limit:
            rclpy.spin_once(self, timeout_sec=0.1)
        tf_limit = time.monotonic() + 8.0
        while not (self.tf_buffer.can_transform(PLANNING_FRAME, 'odom', Time())
                   and self.tf_buffer.can_transform(PLANNING_FRAME, 'base_link', Time())):
            if time.monotonic() >= tf_limit:
                raise RuntimeError('map/odom/base_link TF unavailable; planning not authorized')
            rclpy.spin_once(self, timeout_sec=0.05)
        joints = self.fresh('joints')
        odometry = self.fresh('odometry')
        diagnostic = json.loads(self.fresh('diagnostic').data)
        twist = odometry.twist.twist
        if diagnostic.get('safety_stop') is not None or diagnostic.get('attached_arm') is not None:
            raise RuntimeError('Measured robot must be stopped, unattached and free of safety stops')
        if math.hypot(twist.linear.x, twist.linear.y) > 0.02 or abs(twist.angular.z) > 0.03:
            raise RuntimeError('Measured robot is not stopped')
        return joints, odometry, diagnostic

    def _full_state(self, joints, odometry):
        state = RobotState()
        state.joint_state = deepcopy(joints)
        state.multi_dof_joint_state.header.frame_id = 'odom'
        state.multi_dof_joint_state.joint_names = ['base_planar_joint']
        transform = Transform()
        transform.translation.x = odometry.pose.pose.position.x
        transform.translation.y = odometry.pose.pose.position.y
        transform.rotation = deepcopy(odometry.pose.pose.orientation)
        state.multi_dof_joint_state.transforms = [transform]
        return state

    def _set_base(self, state, guard, candidate):
        stamped = PoseStamped()
        stamped.header.frame_id = PLANNING_FRAME
        stamped.pose.position.x, stamped.pose.position.y = candidate[:2]
        stamped.pose.position.z = self.tf_buffer.lookup_transform(
            PLANNING_FRAME, 'base_link', Time()).transform.translation.z
        stamped.pose.orientation.z = math.sin(candidate[2] / 2.0)
        stamped.pose.orientation.w = math.cos(candidate[2] / 2.0)
        transformed = do_transform_pose_stamped(
            stamped, self.tf_buffer.lookup_transform('odom', PLANNING_FRAME, Time()))
        state.multi_dof_joint_state.transforms[0].translation.x = transformed.pose.position.x
        state.multi_dof_joint_state.transforms[0].translation.y = transformed.pose.position.y
        state.multi_dof_joint_state.transforms[0].translation.z = 0.0
        state.multi_dof_joint_state.transforms[0].rotation = transformed.pose.orientation
        guard.data.qpos[guard.base_offsets] = [float(value) for value in candidate]
        mujoco.mj_forward(guard.model, guard.data)

    # -- MuJoCo audit ------------------------------------------------------
    def _set_posture(self, guard, positions, base):
        guard.data.qpos[guard.base_offsets] = [float(value) for value in base]
        for name, value in positions.items():
            joint = mujoco.mj_name2id(guard.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint < 0:
                continue
            if guard.model.jnt_type[joint] not in (mujoco.mjtJoint.mjJNT_HINGE,
                                                   mujoco.mjtJoint.mjJNT_SLIDE):
                continue
            guard.data.qpos[guard.model.jnt_qposadr[joint]] = float(value)
        mujoco.mj_forward(guard.model, guard.data)

    def _contacts(self, guard, only_base=False):
        contacts = []
        for contact in guard.data.contact[:guard.data.ncon]:
            if contact.dist > 0.0:
                continue
            first = int(guard.model.geom_bodyid[contact.geom1])
            second = int(guard.model.geom_bodyid[contact.geom2])
            for robot_body, other in ((first, second), (second, first)):
                if int(guard.model.body_rootid[robot_body]) != guard.robot:
                    continue
                name = mujoco.mj_id2name(guard.model, mujoco.mjtObj.mjOBJ_BODY, robot_body) or ''
                if other == 0 and name.endswith('_wheel_link'):
                    continue  # the four wheels are the intended floor support
                if other in guard.environment or other == 0:
                    if only_base and not any(token in name for token in BASE_TOKENS):
                        continue
                    other_name = (mujoco.mj_id2name(guard.model, mujoco.mjtObj.mjOBJ_BODY, other)
                                  if other else 'world')
                    contacts.append({'bodies': [name, other_name],
                                     'distance_m': float(contact.dist)})
        return contacts

    def _joint_ranges(self, guard):
        ranges = {}
        for name in ARM_GROUP_JOINTS:
            joint = mujoco.mj_name2id(guard.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint < 0 or not guard.model.jnt_limited[joint]:
                continue
            ranges[name] = [float(guard.model.jnt_range[joint][0]),
                            float(guard.model.jnt_range[joint][1])]
        return ranges

    def _manipulability(self, guard):
        tcp = mujoco.mj_name2id(guard.model, mujoco.mjtObj.mjOBJ_BODY, TCP_BODY)
        jacp, jacr = np.zeros((3, guard.model.nv)), np.zeros((3, guard.model.nv))
        mujoco.mj_jac(guard.model, guard.data, jacp, jacr,
                      guard.data.xpos[tcp], tcp)
        columns = []
        for name in ARM_GROUP_JOINTS:
            joint = mujoco.mj_name2id(guard.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint >= 0:
                columns.append(int(guard.model.jnt_dofadr[joint]))
        matrix = np.vstack([jacp[:, columns], jacr[:, columns]])
        return bpf.manipulability(matrix)

    def _tcp_error(self, guard, target_position, target_quaternion):
        tcp = mujoco.mj_name2id(guard.model, mujoco.mjtObj.mjOBJ_BODY, TCP_BODY)
        position_error = math.dist([float(v) for v in guard.data.xpos[tcp]],
                                   [float(v) for v in target_position])
        actual = [float(v) for v in [*guard.data.xquat[tcp][1:], guard.data.xquat[tcp][0]]]
        return position_error, quaternion_angle_error(target_quaternion, actual)

    # -- seed states --------------------------------------------------------
    def _seed_states(self, reference, base_state, mode):
        ordered = list(reference['seeds'].items())
        if mode == 'measured':
            roles = [('primary', 'measured', None)]
        else:
            roles = [(('primary' if index == 0 else 'alternate'), name, values)
                     for index, (name, values) in enumerate(ordered)]
            if mode == 'all':
                roles.append(('fallback', 'measured', None))
        seeds = []
        for role, name, values in roles:
            seed = deepcopy(base_state)
            if values is not None:
                positions = dict(zip(seed.joint_state.name, seed.joint_state.position))
                positions.update({joint: float(value) for joint, value in values.items()})
                seed.joint_state.position = [positions[joint] for joint in seed.joint_state.name]
            seeds.append((role, name, seed))
        return seeds

    # -- one base -----------------------------------------------------------
    def _evaluate_base(self, task, phase, base, grid, target_position,
                       target_quaternion, orientations, seeds, guard, measured_positions,
                       joint_ranges, scene_audit):
        self._set_base(seeds[0][2], guard, base)
        for _, _, seed in seeds:
            self._set_base(seed, guard, base)
        self._set_posture(guard, measured_positions, base)
        base_contacts = self._contacts(guard, only_base=True)
        rows = []
        for orientation in orientations:
            pose = PoseStamped()
            pose.header.frame_id = PLANNING_FRAME
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = [
                float(value) for value in target_position]
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, \
                pose.pose.orientation.w = [float(value) for value in orientation['quaternion_xyzw']]
            for seed_role, seed_name, seed in seeds:
                row = {
                    'task': task, 'phase': phase,
                    'base_xyyaw': [float(value) for value in base],
                    'offset_from_center': [round(float(base[index] - grid.center_xyyaw[index]), 9)
                                           for index in range(3)],
                    'orientation_label': orientation['label'],
                    'offset_yaw_rad': orientation['offset_yaw_rad'],
                    'offset_yaw_deg': orientation['offset_yaw_deg'],
                    'seed_role': seed_role,
                    'seed_name': seed_name,
                    'lift_seed': (float(dict(zip(seed.joint_state.name,
                                                seed.joint_state.position)).get('lift_joint', 0.0))),
                    'base_navigation_contact': bool(base_contacts),
                    'base_navigation_bodies': base_contacts,
                    'ik_success': False, 'state_valid': False,
                    'mujoco_contact': False, 'mujoco_contacts': [],
                    'joint_margin_rad': None, 'joint_margin_joint': None,
                    'manipulability_min_sv': None, 'translational_min_sv': None,
                    'condition_number': None,
                    'tcp_error_m': None, 'tcp_angle_error_deg': None,
                    'failure_reason': None,
                }
                request = GetPositionIK.Request()
                request.ik_request.group_name = EXECUTION_GROUP
                request.ik_request.ik_link_name = IK_LINK
                request.ik_request.robot_state = deepcopy(seed)
                request.ik_request.avoid_collisions = True
                request.ik_request.timeout.sec = int(IK_TIMEOUT_SEC)
                request.ik_request.timeout.nanosec = int((IK_TIMEOUT_SEC % 1) * 1e9)
                request.ik_request.pose_stamped = pose
                response = self.call(self.ik, request)
                row['ik_code'] = int(response.error_code.val)
                if response.error_code.val != 1:
                    row['failure_reason'] = f'ik_no_solution_code_{row["ik_code"]}'
                    rows.append(row)
                    continue
                row['ik_success'] = True
                solved = deepcopy(seed)
                replacements = dict(zip(response.solution.joint_state.name,
                                        response.solution.joint_state.position))
                solved.joint_state.position = [replacements.get(name, position)
                                               for name, position in
                                               zip(solved.joint_state.name,
                                                   solved.joint_state.position)]
                validity = GetStateValidity.Request()
                validity.robot_state = solved
                validity.group_name = ''
                checked = self.call(self.validity, validity)
                row['state_valid'] = bool(checked.valid)
                if not checked.valid:
                    row['failure_reason'] = 'state_invalid'
                    row['moveit_contacts'] = [
                        ordered['body_name_1'] + '|' + ordered['body_name_2']
                        for ordered in message_to_ordereddict(checked)['contacts']]
                    rows.append(row)
                    continue
                positions = dict(zip(solved.joint_state.name, solved.joint_state.position))
                self._set_posture(guard, positions, base)
                arm_contacts = self._contacts(guard, only_base=False)
                row['mujoco_contacts'] = arm_contacts
                row['mujoco_contact'] = bool(arm_contacts)
                margins = bpf.joint_margin(positions, joint_ranges)
                row['joint_margin_rad'] = margins['min_margin_rad']
                row['joint_margin_joint'] = margins['min_joint']
                row['joint_margins'] = margins['joints']
                metrics = self._manipulability(guard)
                row['manipulability_min_sv'] = metrics['min_singular_value']
                row['translational_min_sv'] = metrics['translational_min_singular_value']
                row['condition_number'] = metrics['condition_number']
                row['manipulability_singular_values'] = metrics['singular_values']
                position_error, angle_error = self._tcp_error(
                    guard, target_position, target_quaternion)
                row['tcp_error_m'] = position_error
                row['tcp_angle_error_deg'] = angle_error
                if row['mujoco_contact']:
                    row['failure_reason'] = 'mujoco_environment_contact'
                elif row['joint_margin_rad'] is not None and \
                        row['joint_margin_rad'] < bpf.FEASIBILITY_MARGIN_RAD:
                    row['failure_reason'] = 'joint_limit_margin'
                rows.append(row)
        summary = bpf.per_base_summary(task, base, rows, grid)
        summary['scene_audit'] = scene_audit
        return summary, rows

    def _sweep(self, task, phase, grid, reference, base_state, guard, measured_positions,
               joint_ranges, scene_audit, args):
        target_position = reference['tcp_position_m']
        target_quaternion = reference['tcp_quaternion_xyzw']
        orientations = bpf.orientation_variants(target_quaternion, args.yaw_offsets_rad)
        seeds = self._seed_states(reference, base_state, args.seed_mode)
        poses = grid.poses()
        if args.max_bases and len(poses) > args.max_bases:
            center = bpf.pose_key(grid.center_xyyaw)
            ordered = [pose for pose in poses if bpf.pose_key(pose) == center]
            ordered += [pose for pose in poses if bpf.pose_key(pose) != center]
            poses = ordered[:args.max_bases]
        per_base, attempts = [], []
        for index, base in enumerate(poses, start=1):
            summary, rows = self._evaluate_base(
                task, phase, base, grid, target_position, target_quaternion,
                orientations, seeds, guard, measured_positions, joint_ranges, scene_audit)
            per_base.append(summary)
            attempts.extend(rows)
            print(json.dumps({'task': task, 'phase': phase, 'base': list(base),
                              'feasible': summary['feasible'],
                              'feasible_orientations': summary['feasible_orientation_count'],
                              'index': index, 'total': len(poses)}), flush=True)
        return {
            'per_base': per_base,
            'attempts': attempts,
            'summary': bpf.summarize(task, per_base, grid),
        }


def parse_arguments(argv=None):
    parser = argparse.ArgumentParser(description='P0 base-pose feasibility map (plan only)')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--scene-model', type=Path, required=True)
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--scene-config', type=Path, required=True)
    parser.add_argument('--task', choices=('both', 'pickup', 'delivery'), default='both')
    parser.add_argument('--span-x', type=float, default=0.10)
    parser.add_argument('--span-y', type=float, default=0.10)
    parser.add_argument('--span-yaw-deg', type=float, default=5.0)
    parser.add_argument('--step-x', type=float, default=0.05)
    parser.add_argument('--step-y', type=float, default=0.05)
    parser.add_argument('--step-yaw-deg', type=float, default=2.5)
    parser.add_argument('--fine-span-x', type=float, default=0.02)
    parser.add_argument('--fine-span-y', type=float, default=0.02)
    parser.add_argument('--fine-span-yaw-deg', type=float, default=1.0)
    parser.add_argument('--fine-step-x', type=float, default=0.01)
    parser.add_argument('--fine-step-y', type=float, default=0.01)
    parser.add_argument('--fine-step-yaw-deg', type=float, default=0.5)
    parser.add_argument('--fine-bases', type=int, default=1)
    parser.add_argument('--yaw-offsets-deg', type=str, default='-10,-5,0,5,10')
    parser.add_argument('--obstacle-margin', type=float, default=0.006)
    parser.add_argument('--seed-mode', choices=('reference', 'measured', 'all'),
                        default='reference')
    parser.add_argument('--max-bases', type=int, default=0)
    arguments = parser.parse_args(argv)
    arguments.output = arguments.output.expanduser().resolve()
    arguments.output.mkdir(parents=True, exist_ok=True)
    arguments.yaw_offsets_rad = [
        math.radians(float(value)) for value in arguments.yaw_offsets_deg.split(',')]
    return arguments


def main(argv=None):
    arguments = parse_arguments(argv)
    rclpy.init()
    node = BasePoseFeasibilityProbe()
    result = {
        'scope': 'stage8_5_p0_base_pose_feasibility',
        'mode': 'plan_only',
        'physical_verification': False,
        'trajectory_execution': False,
        'robot_motion_executed': False,
        'fail_closed': False,
        'failure_reasons': [],
        'started_at': datetime.now().isoformat(timespec='seconds'),
        'scene_model_sha256': bpf.sha256_file(arguments.scene_model),
        'shelf_scene_sha256': bpf.sha256_file(arguments.shelf_scene),
        'scene_config_sha256': bpf.sha256_file(arguments.scene_config),
        'probe_source_sha256': bpf.sha256_file(Path(__file__)),
        'obstacle_margin_m': arguments.obstacle_margin,
        'arguments': {
            'task': arguments.task,
            'span_x_m': arguments.span_x, 'span_y_m': arguments.span_y,
            'span_yaw_deg': arguments.span_yaw_deg,
            'step_x_m': arguments.step_x, 'step_y_m': arguments.step_y,
            'step_yaw_deg': arguments.step_yaw_deg,
            'fine_span_x_m': arguments.fine_span_x, 'fine_span_y_m': arguments.fine_span_y,
            'fine_span_yaw_deg': arguments.fine_span_yaw_deg,
            'fine_step_x_m': arguments.fine_step_x, 'fine_step_y_m': arguments.fine_step_y,
            'fine_step_yaw_deg': arguments.fine_step_yaw_deg,
            'fine_bases': arguments.fine_bases,
            'yaw_offsets_deg': arguments.yaw_offsets_deg,
            'seed_mode': arguments.seed_mode,
            'max_bases': arguments.max_bases,
        },
        'tasks': {},
    }
    try:
        shelf_scene = load_shelf_scene(arguments.shelf_scene)
        if shelf_scene.frame_id != PLANNING_FRAME:
            raise RuntimeError(f'Shelf scene frame {shelf_scene.frame_id} != {PLANNING_FRAME}')
        scene_audit = node._apply_scene(shelf_scene, arguments.obstacle_margin)
        result['planning_scene'] = scene_audit

        joints, odometry, diagnostic = node._measured()
        base_state = node._full_state(joints, odometry)
        measured_positions = dict(zip(joints.name, joints.position))
        measured_validity = GetStateValidity.Request()
        measured_validity.robot_state = deepcopy(base_state)
        measured_validity.group_name = ''
        measured = node.call(node.validity, measured_validity)
        result['measured_state_valid'] = bool(measured.valid)
        result['measured_contacts'] = [
            ordered['body_name_1'] + '|' + ordered['body_name_2']
            for ordered in message_to_ordereddict(measured)['contacts']]
        if not measured.valid:
            raise RuntimeError('Measured full-robot state is invalid in the frozen scene')
        result['measured_base_xyyaw'] = [
            float(odometry.pose.pose.position.x), float(odometry.pose.pose.position.y),
            math.atan2(2 * odometry.pose.pose.orientation.w * odometry.pose.pose.orientation.z,
                       1 - 2 * odometry.pose.pose.orientation.z ** 2)]
        result['measured_joint_sample'] = message_to_ordereddict(joints)

        guard = NavigationGuard(arguments.scene_model)
        joint_ranges = node._joint_ranges(guard)
        result['arm_joint_ranges'] = joint_ranges

        tasks = ('pickup', 'delivery') if arguments.task == 'both' else (arguments.task,)
        for task in tasks:
            reference = reference_for(task)
            result.setdefault('reference_hashes', {})[task] = bpf.reference_hashes(reference)
            factory = GridSpecFactory(reference, arguments)
            coarse_grid = factory.coarse()
            coarse = node._sweep(task, 'coarse', coarse_grid, reference, base_state,
                                 guard, measured_positions, joint_ranges, scene_audit,
                                 arguments)
            feasible = [entry for entry in coarse['per_base'] if entry['feasible']]
            fine = None
            if arguments.fine_bases > 0 and feasible:
                ranked = sorted(
                    feasible,
                    key=lambda entry: (
                        int(entry.get('feasible_orientation_count') or 0),
                        float((entry.get('best') or {}).get('joint_margin_rad') or 0.0),
                        float((entry.get('best') or {}).get('manipulability_min_sv') or 0.0)),
                    reverse=True)[:1]
                refine = ranked[0]
                fine_grid = factory.fine(center=refine['base_xyyaw'])
                center_key = bpf.pose_key(fine_grid.center_xyyaw)
                center_entry = next(entry for entry in coarse['per_base']
                                    if bpf.pose_key(entry['base_xyyaw']) == center_key)
                fine_entries, fine_attempts = [], []
                seen = {bpf.pose_key(entry['base_xyyaw']) for entry in coarse['per_base']}
                orientations = bpf.orientation_variants(
                    reference['tcp_quaternion_xyzw'], arguments.yaw_offsets_rad)
                seeds = node._seed_states(reference, base_state, arguments.seed_mode)
                for base in fine_grid.poses():
                    key = bpf.pose_key(base)
                    if key in seen:
                        continue
                    seen.add(key)
                    summary, rows = node._evaluate_base(
                        task, 'fine', base, fine_grid, reference['tcp_position_m'],
                        reference['tcp_quaternion_xyzw'], orientations, seeds,
                        guard, measured_positions, joint_ranges, scene_audit)
                    fine_entries.append(summary)
                    fine_attempts.extend(rows)
                if fine_entries:
                    fine = {
                        'per_base': [center_entry] + fine_entries,
                        'attempts': fine_attempts,
                        'summary': bpf.summarize(task, [center_entry] + fine_entries, fine_grid),
                    }
            result['tasks'][task] = {
                'reference': reference,
                'coarse': {'summary': coarse['summary'], 'per_base': coarse['per_base'],
                           'attempt_count': len(coarse['attempts'])},
                'fine': ({'summary': fine['summary'], 'per_base': fine['per_base'],
                          'attempt_count': len(fine['attempts'])} if fine else None),
            }
            write_json(arguments.output / f'result.json', result)
            write_json(arguments.output / f'summary_{task}.json',
                       {'task': task, 'coarse': result['tasks'][task]['coarse']['summary'],
                        'fine': (result['tasks'][task]['fine'] or {}).get('summary')})
            with open(arguments.output / f'feasible_region_{task}.csv', 'w', newline='') as handle:
                fields = ['phase', 'base_x', 'base_y', 'base_yaw', 'offset_x', 'offset_y',
                          'offset_yaw', 'feasible', 'task_orientation_feasible',
                          'orientation_total', 'attempt_total',
                          'feasible_attempts', 'feasible_orientation_count',
                          'ik_success_count', 'state_invalid_count', 'mujoco_contact_count',
                          'base_navigation_contact', 'best_orientation_label',
                          'best_seed_role', 'best_joint_margin_rad',
                          'best_manipulability_min_sv', 'best_tcp_error_m']
                writer = csv.DictWriter(handle, fieldnames=fields)
                writer.writeheader()
                for phase, entries in (('coarse', coarse['per_base']),
                                       ('fine', (fine or {}).get('per_base') or [])):
                    for entry in entries:
                        best = entry.get('best') or {}
                        writer.writerow({
                            'phase': phase,
                            'base_x': entry['base_xyyaw'][0],
                            'base_y': entry['base_xyyaw'][1],
                            'base_yaw': entry['base_xyyaw'][2],
                            'offset_x': entry['offset_from_center'][0],
                            'offset_y': entry['offset_from_center'][1],
                            'offset_yaw': entry['offset_from_center'][2],
                            'feasible': entry['feasible'],
                            'task_orientation_feasible': entry.get('task_orientation_feasible'),
                            'orientation_total': entry['orientation_total'],
                            'attempt_total': entry['attempt_total'],
                            'feasible_attempts': entry['feasible_attempts'],
                            'feasible_orientation_count': entry['feasible_orientation_count'],
                            'ik_success_count': entry['ik_success_count'],
                            'state_invalid_count': entry['state_invalid_count'],
                            'mujoco_contact_count': entry['mujoco_contact_count'],
                            'base_navigation_contact': entry['base_navigation_contact'],
                            'best_orientation_label': best.get('orientation_label'),
                            'best_seed_role': best.get('seed_role'),
                            'best_joint_margin_rad': best.get('joint_margin_rad'),
                            'best_manipulability_min_sv': best.get('manipulability_min_sv'),
                            'best_tcp_error_m': best.get('tcp_error_m'),
                        })
            with open(arguments.output / f'attempts_{task}.csv', 'w', newline='') as handle:
                rows = bpf.flatten_rows(task, 'coarse', coarse['attempts'])
                if fine:
                    rows += bpf.flatten_rows(task, 'fine', fine['attempts'])
                writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()) if rows else [])
                writer.writeheader()
                writer.writerows(rows)
            result['tasks'][task]['coarse']['per_base'] = coarse['per_base']
        result['finished_at'] = datetime.now().isoformat(timespec='seconds')
        write_json(arguments.output / 'result.json', result)
        print(json.dumps({
            'result': str(arguments.output / 'result.json'),
            'tasks': {task: {
                'coarse_nominal_feasible': value['coarse']['summary']['nominal_feasible'],
                'coarse_feasible_fraction': value['coarse']['summary']['feasible_base_fraction'],
                'recommended_base': value['coarse']['summary']['recommended_base_xyyaw'],
                'nominal_tolerance': value['coarse']['summary']['nominal_tolerance'],
            } for task, value in result['tasks'].items()},
        }, indent=2), flush=True)
    except Exception as error:  # fail-closed, keep a named reason on disk
        result['fail_closed'] = True
        result['failure_reasons'] = [f'probe_exception:{type(error).__name__}:{error}']
        write_json(arguments.output / 'result.json', result)
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


class GridSpecFactory:
    def __init__(self, reference, arguments, center=None):
        self.reference = reference
        self.arguments = arguments
        self.center = center

    def coarse(self):
        return bpf.GridSpec(
            center_xyyaw=tuple(float(value) for value in self.reference['nominal_base_xyyaw']),
            span_x=self.arguments.span_x, span_y=self.arguments.span_y,
            span_yaw=math.radians(self.arguments.span_yaw_deg),
            step_x=self.arguments.step_x, step_y=self.arguments.step_y,
            step_yaw=math.radians(self.arguments.step_yaw_deg))

    def fine(self, center=None):
        return bpf.GridSpec(
            center_xyyaw=tuple(float(value) for value in
                               (center or self.center or self.reference['nominal_base_xyyaw'])),
            span_x=self.arguments.fine_span_x, span_y=self.arguments.fine_span_y,
            span_yaw=math.radians(self.arguments.fine_span_yaw_deg),
            step_x=self.arguments.fine_step_x, step_y=self.arguments.fine_step_y,
            step_yaw=math.radians(self.arguments.fine_step_yaw_deg))


if __name__ == '__main__':
    main()