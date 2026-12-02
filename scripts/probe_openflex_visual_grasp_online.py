#!/usr/bin/env python3
"""Plan-only ONLINE visual grasp probe (Stage 5).

This is the Stage-5 bridge between the online Stage-3 red-object search and the
pure-vision grasp planning chain.  It consumes exactly what the online search
produces and never fabricates an observation:

1. read a fresh head RGB-D frame + camera info + ``map -> head optical`` TF from
   the running v9 bridge;
2. run the same image-derived detection the search uses
   (``analyze_frame`` + ``resolve_search_target(object_id=None)``) and, only when
   a unique red target is authorized, build the ``TargetObservation`` with
   ``observation_from_resolution``; otherwise fail closed and record the reason;
3. segment the product cloud from the target-colour mask and back-project it,
   then fit candidates with the explicit geometric backend
   (:mod:`visual_grasp_geometric`);
4. build the truth-free ``VisualGraspPlanRequest`` (target volume + static shelf
   obstacles) and the plan-only MoveIt binding;
5. apply the collision scene to the real MoveIt planning scene, read it back and
   check the measured start state with ``/check_state_validity``;
6. write the separated perception/evaluation evidence.

It never reads ``ObjectMemory``, never uses a simulator object id, never calls
``/execute_kinematic_path`` and never publishes a controller goal.
"""

from copy import deepcopy
from datetime import datetime
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, Transform
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import CameraInfo, Image
from shape_msgs.msg import SolidPrimitive
from rclpy.time import Time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_roboos_bridge'))
from check_openflex_manipulation_safety import SafetyProbe  # noqa: E402
from openflex_roboos_bridge.target_observation import observation_from_candidate  # noqa: E402
from openflex_roboos_bridge.target_search_contract import (  # noqa: E402
    CameraIntrinsics,
    CameraPose,
    analyze_frame,
    color_mask,
    resolve_search_target,
)
from openflex_roboos_bridge.visual_grasp_evidence import planning_evidence_pair  # noqa: E402
from openflex_roboos_bridge.visual_grasp_geometric import geometric_grasp_candidates  # noqa: E402
from openflex_roboos_bridge.visual_grasp_input import VisualGraspPointCloudInput  # noqa: E402
from openflex_roboos_bridge.visual_grasp_moveit import build_moveit_plan  # noqa: E402
from openflex_roboos_bridge.visual_grasp_scene import build_visual_grasp_plan_request  # noqa: E402

PLANNING_FRAME = 'map'
CAMERA_FRAME = 'thesis_head_color_optical_frame'
COLOR_TOPIC = '/thesis_sim/head/color/image_raw'
DEPTH_TOPIC = '/thesis_sim/head/aligned_depth_to_color/image_raw'
INFO_TOPIC = '/thesis_sim/head/color/camera_info'
DEPTH_METERS_MIN, DEPTH_METERS_MAX = 0.15, 3.0
MIN_PRODUCT_POINTS = 100
SCENE_CLOUD_POINTS = 2048


def _depth_to_meters(message):
    values = np.frombuffer(message.data, dtype=np.uint16).reshape(message.height, message.width)
    return values.astype(np.float32) / 1000.0


def _backproject(rows, cols, depth_m, intrinsics):
    pix = np.asarray(cols, dtype=np.float64)
    piy = np.asarray(rows, dtype=np.float64)
    z = np.asarray(depth_m, dtype=np.float64)
    return np.stack([(pix - intrinsics.cx) * z / intrinsics.fx,
                     (piy - intrinsics.cy) * z / intrinsics.fy, z], axis=1)


class OnlineVisualGraspProbe(SafetyProbe):
    def __init__(self):
        super().__init__()
        self.subscriptions_keepalive.extend([
            self.create_subscription(Image, COLOR_TOPIC,
                lambda message: self.samples.__setitem__('color', (deepcopy(message), time.monotonic())),
                qos_profile_sensor_data),
            self.create_subscription(Image, DEPTH_TOPIC,
                lambda message: self.samples.__setitem__('depth', (deepcopy(message), time.monotonic())),
                qos_profile_sensor_data),
            self.create_subscription(CameraInfo, INFO_TOPIC,
                lambda message: self.samples.__setitem__('camera_info', (deepcopy(message), time.monotonic())),
                qos_profile_sensor_data),
        ])

    def _capture_frame(self):
        deadline = time.monotonic() + 15
        wanted = {'joints', 'odometry', 'camera_info', 'color', 'depth'}
        while not wanted.issubset(self.samples) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        color = self.fresh('color')
        depth = self.fresh('depth')
        info = self.fresh('camera_info')
        joints = self.fresh('joints')
        odometry = self.fresh('odometry')
        tf_deadline = time.monotonic() + 10
        while not self.tf_buffer.can_transform(PLANNING_FRAME, CAMERA_FRAME, Time()):
            if time.monotonic() >= tf_deadline:
                raise RuntimeError('Fresh head-camera TF unavailable; planning not authorized')
            rclpy.spin_once(self, timeout_sec=0.05)
        transform = self.tf_buffer.lookup_transform(PLANNING_FRAME, CAMERA_FRAME, Time())
        return color, depth, info, joints, odometry, transform

    def _recorded_transform(self, parent, child):
        try:
            if not self.tf_buffer.can_transform(parent, child, Time()):
                return None
            transform = self.tf_buffer.lookup_transform(parent, child, Time())
        except Exception:  # diagnostics must never break the plan-only run
            return None
        translation, rotation = transform.transform.translation, transform.transform.rotation
        return {'parent': parent, 'child': child,
                'translation_xyz': [translation.x, translation.y, translation.z],
                'quaternion_xyzw': [rotation.x, rotation.y, rotation.z, rotation.w]}

    def run(self, shelf_scene_path, query, color, margin_px=6):
        color_message, depth_message, info_message, joints, odometry, transform = self._capture_frame()
        translation, rotation = transform.transform.translation, transform.transform.rotation

        rgb = np.frombuffer(color_message.data, dtype=np.uint8).reshape(
            color_message.height, color_message.width, 3).copy()
        depth_mm = np.frombuffer(depth_message.data, dtype=np.uint16).reshape(
            depth_message.height, depth_message.width).copy()
        intrinsics = CameraIntrinsics.from_k(
            info_message.width, info_message.height, list(info_message.k))
        camera_pose = CameraPose((translation.x, translation.y, translation.z),
                                 (rotation.x, rotation.y, rotation.z, rotation.w))

        # -- online image-derived detection (identical contract to SearchSkill) --
        analysis = analyze_frame(rgb, depth_mm, intrinsics, camera_pose, color=color)
        resolution = resolve_search_target(analysis, query, color=color, object_id=None)
        base = {
            'trajectory_execution': False, 'robot_motion_executed': False,
            'grasp_execution_authorized': False, 'object_memory_used': False,
            'trajectory_planned': False, 'physical_verification': False,
            'scope': 'plan_only_visual_grasp_request_and_measured_state',
            'color': color, 'query': query,
            'frame_timestamp_sec': float(color_message.header.stamp.sec
                                         + color_message.header.stamp.nanosec * 1e-9),
            'tf': {'parent': PLANNING_FRAME, 'child': CAMERA_FRAME,
                   'translation_xyz': [translation.x, translation.y, translation.z],
                   'quaternion_xyzw': [rotation.x, rotation.y, rotation.z, rotation.w]},
            'map_to_odom': self._recorded_transform(PLANNING_FRAME, 'odom'),
            'map_to_base_link': self._recorded_transform(PLANNING_FRAME, 'base_link'),
            'detection': resolution.to_dict(),
        }
        if resolution.outcome != 'authorized':
            base['grasp_plan_generated'] = False
            base['fail_closed'] = True
            base['failure_reasons'] = [f'detection:{resolution.reason}']
            base['detail'] = ('no unique localized target colour candidate; '
                              'no grasp request was generated')
            return base

        candidate = next(item for item in analysis.candidates
                         if item.candidate_id == resolution.selected_candidate_id)
        timestamp = float(color_message.header.stamp.sec
                          + color_message.header.stamp.nanosec * 1e-9)
        x0, y0, x1, y1 = candidate.bbox_px
        u, v = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        depth_m = float(candidate.depth_m)
        position_camera = ((u - intrinsics.cx) * depth_m / intrinsics.fx,
                           (v - intrinsics.cy) * depth_m / intrinsics.fy, depth_m)
        depth_roi = depth_mm[max(0, y0):min(depth_mm.shape[0], y1 + 1),
                             max(0, x0):min(depth_mm.shape[1], x1 + 1)]
        roi_fraction = (float(np.count_nonzero(depth_roi > 0) / depth_roi.size)
                        if depth_roi.size else 0.0)
        observation = observation_from_candidate(
            candidate, task_target=query, timestamp_sec=timestamp,
            camera_frame=CAMERA_FRAME, map_frame=PLANNING_FRAME,
            position_camera_xyz=position_camera, depth_valid_fraction=roi_fraction,
            track_id=resolution.selected_perception_track_id, arm_name='right')

        # -- segmented product cloud + scene cloud, both in the camera frame --
        depth_m = _depth_to_meters(depth_message)
        valid = np.isfinite(depth_m) & (depth_m > DEPTH_METERS_MIN) & (depth_m < DEPTH_METERS_MAX)
        target_mask = color_mask(rgb, color)
        region = np.zeros_like(valid)
        region[max(0, y0 - margin_px):min(valid.shape[0], y1 + 1 + margin_px),
               max(0, x0 - margin_px):min(valid.shape[1], x1 + 1 + margin_px)] = True
        product_mask = valid & target_mask & region
        rows, cols = np.nonzero(product_mask)
        product_xyz = _backproject(rows, cols, depth_m[rows, cols], intrinsics)
        if product_xyz.shape[0] < MIN_PRODUCT_POINTS:
            base['grasp_plan_generated'] = False
            base['fail_closed'] = True
            base['failure_reasons'] = [f'product_cloud_points:{product_xyz.shape[0]}']
            base['detail'] = ('not enough target-colour depth points to form a '
                              'target collision volume')
            return base
        vrows, vcols = np.nonzero(valid)
        if vrows.shape[0] > SCENE_CLOUD_POINTS:
            choice = np.random.default_rng(7).choice(vrows.shape[0], SCENE_CLOUD_POINTS, replace=False)
            vrows, vcols = vrows[choice], vcols[choice]
        scene_xyz = _backproject(vrows, vcols, depth_m[vrows, vcols], intrinsics)

        visual_input = VisualGraspPointCloudInput(
            observation, product_xyz.astype(np.float32), scene_xyz.astype(np.float32),
            CAMERA_FRAME, observation.timestamp_sec)
        candidates = geometric_grasp_candidates(visual_input, standoff_m=0.03)
        request = build_visual_grasp_plan_request(
            visual_input, planning_frame=PLANNING_FRAME, shelf_scene=shelf_scene_path,
            tf_parent_frame=PLANNING_FRAME, tf_child_frame=CAMERA_FRAME,
            tf_translation_xyz=(translation.x, translation.y, translation.z),
            tf_quaternion_xyzw=(rotation.x, rotation.y, rotation.z, rotation.w),
            candidates=candidates, joint_names=tuple(joints.name),
            joint_positions=tuple(float(value) for value in joints.position),
            target_padding_m=0.01)
        plan = build_moveit_plan(request, move_group_parameters={
            'allow_trajectory_execution': False, 'moveit_manage_controllers': False})

        # -- apply the truth-free scene and read it back --
        apply_request = ApplyPlanningScene.Request()
        apply_request.scene.is_diff = True
        for box in plan.scene_diff:
            collision = CollisionObject()
            collision.header.frame_id = box.frame_id
            collision.id, collision.operation = box.object_id, CollisionObject.ADD
            primitive = SolidPrimitive()
            primitive.type, primitive.dimensions = SolidPrimitive.BOX, list(box.dimensions_xyz)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = box.position_xyz
            pose.orientation.w = 1.0
            collision.primitives, collision.primitive_poses = [primitive], [pose]
            apply_request.scene.world.collision_objects.append(collision)
        applied = self.call(self.apply, apply_request)
        if not applied.success:
            raise RuntimeError('Visual collision scene application failed')
        query_request = GetPlanningScene.Request()
        query_request.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                                               | PlanningSceneComponents.ROBOT_STATE)
        scene = self.call(self.readback, query_request).scene
        received_ids = {collision.id for collision in scene.world.collision_objects}
        requested_ids = {collision.id for collision in apply_request.scene.world.collision_objects}
        if not requested_ids.issubset(received_ids):
            raise RuntimeError('Planning scene readback missing visual collision geometry')

        # -- measured start state validity (no trajectory) --
        state = RobotState()
        state.joint_state = deepcopy(joints)
        state.multi_dof_joint_state.header.frame_id = 'odom'
        state.multi_dof_joint_state.joint_names = ['base_planar_joint']
        base_transform = Transform()
        base_transform.translation.x = odometry.pose.pose.position.x
        base_transform.translation.y = odometry.pose.pose.position.y
        base_transform.rotation = deepcopy(odometry.pose.pose.orientation)
        state.multi_dof_joint_state.transforms = [base_transform]
        validity_request = GetStateValidity.Request()
        validity_request.group_name, validity_request.robot_state = '', state
        checked = self.call(self.validity, validity_request)

        request_id = datetime.now().strftime('visual_grasp_online_%Y%m%d_%H%M%S_%f')
        evidence = planning_evidence_pair(
            request, request_id=request_id, attempt=1,
            frame_sha256=analysis.frame_sha256, frame_ref=COLOR_TOPIC, depth_ref=DEPTH_TOPIC)

        base.update({
            'grasp_plan_generated': True,
            'fail_closed': False,
            'failure_reasons': [],
            'perception_track_id': observation.perception_track_id,
            'confidence': observation.confidence,
            'candidate_source': 'explicit_geometric_backend',
            'candidate_count': len(candidates),
            'target_cloud_source': 'online_red_color_mask_depth_backprojection',
            'target_point_count': int(product_xyz.shape[0]),
            'scene_point_count': int(scene_xyz.shape[0]),
            'target_observation': observation.to_dict(),
            'planning_request': request.to_planning_payload(),
            'moveit_plan': plan.to_dict(),
            'scene_applied': True,
            'scene_readback_ids': sorted(received_ids),
            'state_valid': bool(checked.valid),
            'contacts': message_to_ordereddict(checked)['contacts'],
            'evidence': evidence,
            'remaining_requirements': [
                'licensed learned grasp model or calibrated gripper frame',
                'IK reachability check of each candidate state',
                'continuous path and attached-object clearance',
                'exclusive MoveIt execution and base lock'],
        })
        return base


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--query', default='红色的快递盒')
    parser.add_argument('--color', default='red')
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    shelf_scene = arguments.shelf_scene.expanduser().resolve(strict=True)
    output = arguments.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = OnlineVisualGraspProbe()
    try:
        report = node.run(shelf_scene, arguments.query, arguments.color)
        report['shelf_scene_sha256'] = hashlib.sha256(shelf_scene.read_bytes()).hexdigest()
        report['probe_source_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'trajectory_execution': False, 'robot_motion_executed': False,
                  'grasp_execution_authorized': False, 'object_memory_used': False,
                  'grasp_plan_generated': False, 'fail_closed': True,
                  'failure_reasons': [f'probe_exception:{error}'], 'error': str(error)}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()
