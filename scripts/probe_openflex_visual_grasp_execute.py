#!/usr/bin/env python3
"""Stage 6: execute a pure-vision grasp and independently verify attachment.

This is the execution half of the Stage-5 plan-only bridge.  It consumes exactly
the online Stage-3 red detection, builds a truth-free grasp plan, and then:

1. re-collects a fresh head RGB-D frame, camera info and ``map -> head optical``
   TF (and, for the arm IK, ``map -> base_link``);
2. runs the same image-derived detection the search uses
   (``analyze_frame`` + ``resolve_search_target(object_id=None)``) and fails
   closed when no unique red target is authorized;
3. segments the product cloud and fits grasp candidates with the explicit
   geometric backend (:mod:`visual_grasp_geometric`); the TCP convention (local
   +z is the inward approach axis) matches the oracle AnyGrasp TCP convention;
4. solves IK (group ``right_arm_with_lift``, link
   ``openarmx_right_hand_tcp``) for a pregrasp and a grasp pose per candidate,
   rejecting any candidate whose IK or measured state collides;
5. opens the gripper, executes pregrasp -> grasp through MoveIt
   (``/move_action`` with ``plan_only=False``; the MuJoCo bridge owns the
   trajectory controllers), closes the gripper and retreats;
6. verifies attachment with the bridge's *independent* ``GraspStatus`` stream
   and the ``/thesis_sim/diagnostic_state`` sample via
   :func:`validate_attachment_evidence`.

It never reads ``ObjectMemory`` and its planning request never carries a
simulator ``object_id``.  The bridge object identity is used only in the
separated *evaluation* section, exactly as the master plan requires.  It is
digital simulation only: ``physical_verification`` stays false.
"""

from copy import deepcopy
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose, PoseStamped, Transform
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetPlanningScene,
    GetPositionIK,
    GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import CameraInfo, Image
from shape_msgs.msg import SolidPrimitive
from tf2_geometry_msgs import do_transform_pose_stamped

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_roboos_bridge'))
from check_openflex_manipulation_safety import SafetyProbe  # noqa: E402
from openflex_roboos_bridge.attachment_evidence import (  # noqa: E402
    AttachmentEvidenceError,
    validate_attachment_evidence,
)
from openflex_roboos_bridge.target_observation import observation_from_candidate  # noqa: E402
from openflex_roboos_bridge.target_search_contract import (  # noqa: E402
    CameraIntrinsics,
    CameraPose,
    analyze_frame,
    color_mask,
    resolve_search_target,
)
from openflex_roboos_bridge.visual_grasp_geometric import geometric_grasp_candidates  # noqa: E402
from openflex_roboos_bridge.visual_grasp_input import VisualGraspPointCloudInput  # noqa: E402
from openflex_roboos_bridge.visual_grasp_scene import build_visual_grasp_plan_request  # noqa: E402

try:
    from openflex_thesis_msgs.msg import ControlMode, GraspStatus
except ImportError:  # pragma: no cover - resolved in the sourced ROS environment
    ControlMode = None
    GraspStatus = None

PLANNING_FRAME = 'map'
CAMERA_FRAME = 'thesis_head_color_optical_frame'
COLOR_TOPIC = '/thesis_sim/head/color/image_raw'
DEPTH_TOPIC = '/thesis_sim/head/aligned_depth_to_color/image_raw'
INFO_TOPIC = '/thesis_sim/head/color/camera_info'
GRASP_STATUS_TOPIC = '/thesis/grasp_status'

EXECUTION_GROUP = 'right_arm_with_lift'
IK_LINK = 'openarmx_right_hand_tcp'
ACTIVE_ARM = 'right'
ARM_JOINT_PREFIX = 'openarmx_right_joint'

DEPTH_METERS_MIN, DEPTH_METERS_MAX = 0.15, 3.0
MIN_PRODUCT_POINTS = 100
SCENE_CLOUD_POINTS = 2048

PREGRASP_STANDOFF_M = 0.12
# Straight vertical rise commanded after the jaws close and before any lateral
# motion.  `oracle_side_up` approaches the target horizontally, so a direct
# retreat to the (same-height) pregrasp drags the just-grasped payload across
# the shelf it rested on; the payload-contact audit then stops the simulator
# mid-lift.  Raising the lift prismatic joint this far first breaks that contact
# with clear margin (measured payload sag is a few mm), after which the lateral
# retreat is safe.
LIFTOFF_HEIGHT_M = 0.05
# Temporary planner-only exclusion volume over the sensed target, installed for
# the pregrasp phase so the open hand cannot sweep the object off the shelf.
# Removed before the aligned approach so the jaws can straddle the target.
TARGET_EXCLUSION_ID = 'visual_grasp_target_exclusion'
TARGET_EXCLUSION_MARGIN_M = 0.02
GRIPPER_OPEN = 0.044
GRIPPER_CLOSED = 0.0
GRIPPER_MAX_EFFORT = 20.0

IK_TIMEOUT_SEC = 1.0
PLANNING_TIME_SEC = 5.0
PLANNING_ATTEMPTS = 3
EXECUTE_PLAN_ATTEMPTS = 4
HEARTBEAT_READY_TIMEOUT_SEC = 10.0
# Planner-side clearance margin around the frozen shelf AABBs.  MoveIt's FCL
# collision meshes and MuJoCo's visual hand meshes differ by a few hundredths of
# a millimetre; without this margin OMPL returns paths that graze the shelf and
# trip the simulator's contact safety stop.  The frozen geometry itself is not
# modified.
OBSTACLE_CLEARANCE_M = 0.006
VELOCITY_SCALING = 0.1
ACCELERATION_SCALING = 0.1


def _depth_to_meters(message):
    values = np.frombuffer(message.data, dtype=np.uint16).reshape(message.height, message.width)
    return values.astype(np.float32) / 1000.0


def _backproject(rows, cols, depth_m, intrinsics):
    pix = np.asarray(cols, dtype=np.float64)
    piy = np.asarray(rows, dtype=np.float64)
    z = np.asarray(depth_m, dtype=np.float64)
    return np.stack([(pix - intrinsics.cx) * z / intrinsics.fx,
                     (piy - intrinsics.cy) * z / intrinsics.fy, z], axis=1)


def _rotate(quaternion_xyzw, vector):
    x, y, z, w = quaternion_xyzw
    vx, vy, vz = vector
    # v' = q * v * q^-1, expanded for a (0, v) quaternion.
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def _pointcloud_rotation_matrix(quaternion_xyzw):
    """Return the 3x3 rotation of an (x, y, z, w) quaternion (for numpy clouds)."""
    x, y, z, w = (float(value) for value in quaternion_xyzw)
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _normalize(v):
    norm = math.sqrt(sum(component * component for component in v))
    if norm < 1e-9:
        return None
    return tuple(component / norm for component in v)


def _quaternion_from_columns(x_axis, y_axis, z_axis):
    """Return the (x, y, z, w) quaternion of an orthonormal frame (columns)."""
    from openflex_roboos_bridge.visual_grasp_geometric import _quaternion_from_matrix
    matrix = [[x_axis[0], y_axis[0], z_axis[0]],
              [x_axis[1], y_axis[1], z_axis[1]],
              [x_axis[2], y_axis[2], z_axis[2]]]
    return _quaternion_from_matrix(matrix)


def _horizontalize_approach(approach, up=(0.0, 0.0, 1.0)):
    """Project an approach axis onto the horizontal plane (side grasp)."""
    horizontal = _normalize((approach[0], approach[1], 0.0))
    return horizontal


def _grasp_orientation(name, approach, up=(0.0, 0.0, 1.0)):
    """Build a TCP orientation (local +z = approach) for a named convention.

    The openarmx ``..._hand_tcp`` frame follows the oracle AnyGrasp convention:
    local +z is the inward approach axis.  ``closing`` is local +x.
    """
    if name == 'approach_geometric':
        return None  # caller keeps the fitted orientation
    if name == 'side_closing_vertical':
        a = _horizontalize_approach(approach, up)
        if a is None:
            return None
        x_axis = up
        y_axis = _cross(a, x_axis)
        return _quaternion_from_columns(x_axis, y_axis, a)
    if name == 'side_closing_horizontal':
        a = _horizontalize_approach(approach, up)
        if a is None:
            return None
        x_axis = _normalize(_cross(up, a))
        y_axis = _cross(a, x_axis)
        return _quaternion_from_columns(x_axis, y_axis, a)
    if name == 'oracle_side_up':
        # Simulator-native horizontal side grasp.  This reproduces the frame
        # ``oracle_anygrasp_node`` builds (TCP +z = horizontal inward approach,
        # +y = horizontal jaw-closing axis, +x = vertical), which the bridge's
        # measured ``attach_geometry`` (jaw span on TCP +y) is calibrated for.
        a = _horizontalize_approach(approach, up)
        if a is None:
            return None
        y_axis = _normalize(_cross(up, a))
        if y_axis is None:
            return None
        x_axis = _cross(y_axis, a)
        return _quaternion_from_columns(x_axis, y_axis, a)
    if name == 'top_down':
        a = (0.0, 0.0, -1.0)
        x_axis = (1.0, 0.0, 0.0)
        y_axis = _cross(a, x_axis)
        return _quaternion_from_columns(x_axis, y_axis, a)
    raise ValueError(f'unknown grasp orientation convention: {name}')


# Ordered by preference.  The simulator-native horizontal-approach
# horizontal-jaw frames come first because the MuJoCo bridge tests the object
# centre against a gravity-aligned jaw span, so a vertical-jaw frame (which IK
# can also solve) cannot actually bracket this tall box.
GRASP_ORIENTATION_CONVENTIONS = (
    'oracle_side_up', 'side_closing_vertical',
    'approach_geometric', 'side_closing_horizontal', 'top_down',
)


class OnlineVisualGraspExecuteProbe(SafetyProbe):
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
        if GraspStatus is not None:
            self.subscriptions_keepalive.append(self.create_subscription(
                GraspStatus, GRASP_STATUS_TOPIC,
                lambda message: self.samples.__setitem__('grasp_status', (deepcopy(message), time.monotonic())),
                10))
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.move_group = ActionClient(self, MoveGroup, '/move_action')
        self.gripper = ActionClient(
            self, GripperCommand, '/right_gripper_controller/gripper_cmd')
        # Mission-level ownership heartbeat.  The MuJoCo bridge only accepts arm
        # and gripper goals while ``/thesis/control_mode`` reports ``MOVEIT`` with
        # ``inputs_healthy`` and a fresh (<0.5 s) receipt.  In the full mission
        # that heartbeat comes from ``velocity_arbiter``; this isolated probe
        # asserts the same ownership itself and still relies on the bridge's
        # *independent* measured-twist gate (``_arm_control_valid``) to refuse
        # motion unless the base is actually stopped.
        if ControlMode is not None:
            mode_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.mode_publisher = self.create_publisher(
                ControlMode, '/thesis/control_mode', mode_qos)
        else:
            self.mode_publisher = None
        self._mode_epoch = 0
        self._mode_stop = threading.Event()
        self._mode_thread = None
        self.applied_obstacles = []
        # Grasp-point estimator: 'centroid' (Stage-5 cloud centroid) or
        # 'aabb_center' (centre of the segmented target volume).  The centroid
        # of a single-view cloud sits on the visible faces and reads several
        # centimetres above a tall box's true centre; the AABB centre recovers
        # the volumetric centre from the same visual evidence.
        self.grasp_point_mode = 'centroid'
        self.ik_survey = False

    def _start_mode_heartbeat(self):
        if self.mode_publisher is None or self._mode_thread is not None:
            return
        self._mode_epoch += 1
        self._mode_stop.clear()

        def loop():
            while not self._mode_stop.is_set():
                message = ControlMode()
                message.header.stamp = self.get_clock().now().to_msg()
                message.mode = ControlMode.MOVEIT
                message.epoch = self._mode_epoch
                message.owner = 'visual_grasp_probe'
                message.reason = 'stage6_visual_grasp_execution'
                message.inputs_healthy = True
                self.mode_publisher.publish(message)
                time.sleep(0.05)

        self._mode_thread = threading.Thread(target=loop, daemon=True)
        self._mode_thread.start()

    def _stop_mode_heartbeat(self):
        if self._mode_thread is None:
            return
        self._mode_stop.set()
        self._mode_thread.join(timeout=2.0)
        self._mode_thread = None
        # Fail closed: return ownership to HOLD so the bridge stops accepting
        # motion the moment the probe is finished.
        if self.mode_publisher is not None:
            message = ControlMode()
            message.header.stamp = self.get_clock().now().to_msg()
            message.mode = ControlMode.HOLD
            message.epoch = self._mode_epoch + 1
            message.owner = 'visual_grasp_probe'
            message.reason = 'stage6_execution_complete'
            message.inputs_healthy = True
            self.mode_publisher.publish(message)

    # -- perception ---------------------------------------------------------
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
                raise RuntimeError('Fresh head-camera TF unavailable; execution not authorized')
            rclpy.spin_once(self, timeout_sec=0.05)
        transform = self.tf_buffer.lookup_transform(PLANNING_FRAME, CAMERA_FRAME, Time())
        return color, depth, info, joints, odometry, transform

    def _recorded_transform(self, parent, child):
        try:
            if not self.tf_buffer.can_transform(parent, child, Time()):
                return None
            transform = self.tf_buffer.lookup_transform(parent, child, Time())
        except Exception:
            return None
        translation, rotation = transform.transform.translation, transform.transform.rotation
        return {'parent': parent, 'child': child,
                'translation_xyz': [translation.x, translation.y, translation.z],
                'quaternion_xyzw': [rotation.x, rotation.y, rotation.z, rotation.w]}

    def _achieved_tcp(self, timeout_sec=5.0):
        """Measured ``map -> openarmx_right_hand_tcp`` after a motion phase.

        The MuJoCo PD servos plus gravity compensation need not land exactly on
        the commanded pose, so the executed TCP is read back to separate a plan
        that never reached the object from a plan that reached it and missed.
        """
        deadline = time.monotonic() + timeout_sec
        while not self.tf_buffer.can_transform(PLANNING_FRAME, IK_LINK, Time()):
            if time.monotonic() >= deadline:
                return None
            rclpy.spin_once(self, timeout_sec=0.05)
        return self._recorded_transform(PLANNING_FRAME, IK_LINK)

    def _detect(self, color):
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
        analysis = analyze_frame(rgb, depth_mm, intrinsics, camera_pose, color=color)
        resolution = resolve_search_target(
            analysis, '红色的快递盒', color=color, object_id=None)
        context = {
            'color_message': color_message, 'depth_message': depth_message,
            'joints': joints, 'odometry': odometry, 'transform': transform,
            'intrinsics': intrinsics, 'rgb': rgb, 'depth_mm': depth_mm,
            'analysis': analysis, 'resolution': resolution,
        }
        return context

    def _fit(self, context, color, shelf_scene_path):
        analysis, resolution = context['analysis'], context['resolution']
        intrinsics = context['intrinsics']
        depth_mm, rgb = context['depth_mm'], context['rgb']
        transform = context['transform']
        translation, rotation = transform.transform.translation, transform.transform.rotation
        candidate = next(item for item in analysis.candidates
                         if item.candidate_id == resolution.selected_candidate_id)
        timestamp = float(context['color_message'].header.stamp.sec
                          + context['color_message'].header.stamp.nanosec * 1e-9)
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
            candidate, task_target='红色的快递盒', timestamp_sec=timestamp,
            camera_frame=CAMERA_FRAME, map_frame=PLANNING_FRAME,
            position_camera_xyz=position_camera, depth_valid_fraction=roi_fraction,
            track_id=resolution.selected_perception_track_id, arm_name=ACTIVE_ARM)

        depth_m = _depth_to_meters(context['depth_message'])
        valid = np.isfinite(depth_m) & (depth_m > DEPTH_METERS_MIN) & (depth_m < DEPTH_METERS_MAX)
        target_mask = color_mask(rgb, color)
        region = np.zeros_like(valid)
        region[max(0, y0 - 6):min(valid.shape[0], y1 + 7),
               max(0, x0 - 6):min(valid.shape[1], x1 + 7)] = True
        product_mask = valid & target_mask & region
        rows, cols = np.nonzero(product_mask)
        product_xyz = _backproject(rows, cols, depth_m[rows, cols], intrinsics)
        if product_xyz.shape[0] < MIN_PRODUCT_POINTS:
            return None, {'reason': f'product_cloud_points:{product_xyz.shape[0]}'}
        vrows, vcols = np.nonzero(valid)
        if vrows.shape[0] > SCENE_CLOUD_POINTS:
            choice = np.random.default_rng(7).choice(vrows.shape[0], SCENE_CLOUD_POINTS, replace=False)
            vrows, vcols = vrows[choice], vcols[choice]
        scene_xyz = _backproject(vrows, vcols, depth_m[vrows, vcols], intrinsics)

        visual_input = VisualGraspPointCloudInput(
            observation, product_xyz.astype(np.float32), scene_xyz.astype(np.float32),
            CAMERA_FRAME, observation.timestamp_sec)
        context['product_xyz_camera'] = product_xyz
        context['scene_xyz_camera'] = scene_xyz
        context['product_bbox_px'] = (int(x0), int(y0), int(x1), int(y1))
        candidates = geometric_grasp_candidates(visual_input, standoff_m=0.0)
        request = build_visual_grasp_plan_request(
            visual_input, planning_frame=PLANNING_FRAME, shelf_scene=shelf_scene_path,
            tf_parent_frame=PLANNING_FRAME, tf_child_frame=CAMERA_FRAME,
            tf_translation_xyz=(translation.x, translation.y, translation.z),
            tf_quaternion_xyzw=(rotation.x, rotation.y, rotation.z, rotation.w),
            candidates=candidates, joint_names=tuple(context['joints'].name),
            joint_positions=tuple(float(value) for value in context['joints'].position),
            target_padding_m=0.01)
        return request, {'observation': observation, 'product_point_count': int(product_xyz.shape[0])}

    def _cloud_diagnostics(self, context, output):
        """Truth-free statistics of the segmented product cloud (diagnostic).

        The single-view cloud of a tall box is dominated by its visible top
        face, so its centroid reads several centimetres high.  These statistics
        (and the saved clouds) characterise that bias so the grasp-centre
        estimator can be corrected without any ground-truth input.
        """
        product_camera = context.get('product_xyz_camera')
        if product_camera is None:
            return None
        transform = context['transform']
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        matrix = _pointcloud_rotation_matrix(
            (rotation.x, rotation.y, rotation.z, rotation.w))
        origin = np.array([translation.x, translation.y, translation.z], dtype=np.float64)

        def to_map(points):
            return np.asarray(points, dtype=np.float64) @ matrix.T + origin

        product_map = to_map(product_camera)
        scene_camera = context.get('scene_xyz_camera')
        scene_map = to_map(scene_camera) if scene_camera is not None else None
        np.save(output / 'product_cloud_map.npy', product_map)
        if scene_map is not None:
            np.save(output / 'scene_cloud_map.npy', scene_map)
        centroid = product_map.mean(axis=0)
        percentiles = (0, 1, 5, 10, 25, 50, 75, 90, 95, 99, 100)
        stats = {
            'count': int(product_map.shape[0]),
            'bbox_px': list(context.get('product_bbox_px') or ()),
            'centroid_map': [float(value) for value in centroid],
            'aabb_min_map': [float(value) for value in product_map.min(axis=0)],
            'aabb_max_map': [float(value) for value in product_map.max(axis=0)],
            'z_percentiles': {str(p): float(np.percentile(product_map[:, 2], p))
                              for p in percentiles},
            'x_percentiles': {str(p): float(np.percentile(product_map[:, 0], p))
                              for p in percentiles},
            'y_percentiles': {str(p): float(np.percentile(product_map[:, 1], p))
                              for p in percentiles},
        }
        if scene_map is not None and scene_map.shape[0]:
            lateral = np.hypot(scene_map[:, 0] - centroid[0], scene_map[:, 1] - centroid[1])
            near = scene_map[lateral < 0.15]
            bins = np.arange(0.78, 1.10 + 1e-9, 0.005)
            histogram, edges = np.histogram(near[:, 2], bins=bins)
            stats['scene_near_target'] = {
                'radius_m': 0.15,
                'count': int(near.shape[0]),
                'z_histogram_m': [[float(edges[index]), float(edges[index + 1]),
                                   int(histogram[index])]
                                  for index in range(len(histogram)) if histogram[index]],
                'z_percentiles': ({str(p): float(np.percentile(near[:, 2], p))
                                   for p in (0, 5, 25, 50, 75, 95, 100)}
                                  if near.shape[0] else {}),
            }
        return stats

    # -- planning scene -----------------------------------------------------
    def _apply_shelf_scene(self, request, margin_m=0.0):
        """Install the frozen shelf AABBs as planner obstacles.

        ``margin_m`` inflates every obstacle outwards by that many metres.  It
        does NOT change the frozen scene: it is a *planner-side clearance
        margin* that keeps MoveIt's plan strictly away from the shelf, so that
        the small model gap between MoveIt's FCL collision meshes and MuJoCo's
        visual hand meshes (observed as a ~5e-5 m graze) cannot produce an
        unmodelled contact in the simulator.  The applied extents are recorded
        for audit.
        """
        apply_request = ApplyPlanningScene.Request()
        apply_request.scene.is_diff = True
        apply_request.scene.robot_state.is_diff = True
        applied_boxes = []
        self.applied_obstacles = []
        for index, box in enumerate(request.static_obstacles_planning):
            collision = CollisionObject()
            collision.header.frame_id = PLANNING_FRAME
            collision.id = f'visual_shelf_{index:02d}'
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
            collision.primitives, collision.primitive_poses = [primitive], [pose]
            apply_request.scene.world.collision_objects.append(collision)
            applied_boxes.append(collision.id)
            self.applied_obstacles.append(
                {'id': collision.id, 'min_xyz': minimum, 'max_xyz': maximum})
        # The graspable target is intentionally NOT a planning obstacle: the
        # jaws must enclose it.  It is handled by the bridge's independent
        # contact/attachment machinery instead.
        applied = self.call(self.apply, apply_request)
        if not applied.success:
            raise RuntimeError('Visual shelf scene application failed')
        query_request = GetPlanningScene.Request()
        query_request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        scene = self.call(self.readback, query_request).scene
        received_ids = {collision.id for collision in scene.world.collision_objects}
        if not set(applied_boxes).issubset(received_ids):
            raise RuntimeError('Planning scene readback missing shelf geometry')
        return sorted(received_ids)

    # -- arm IK -------------------------------------------------------------
    def _survey_columns(self, request):
        """XY centres to probe in the IK survey (diagnostic only).

        ``OPENFLEX_IK_SURVEY_XY`` entries are ``x:y`` (metres, planning frame);
        the online target's cloud centroid and fitted target volume are added
        when an authorised perception request exists.
        """
        columns = {}
        for token in os.environ.get('OPENFLEX_IK_SURVEY_XY', '').split(','):
            token = token.strip()
            if token:
                x, y = token.split(':')
                columns[f'xy({x},{y})'] = (float(x), float(y), 0.0)
        if request is not None:
            payload = request.to_planning_payload()
            candidate = payload['candidates'][0]
            columns.setdefault('centroid', tuple(candidate['position_planning_xyz']))
            aabb = request.target_aabb_planning
            columns.setdefault('aabb', tuple(
                (aabb.min_xyz[i] + aabb.max_xyz[i]) / 2.0 for i in range(3)))
        return columns

    def _ik_survey(self, columns, context):
        """Diagnostic: which (grasp centre, approach, horizontal jaw) solve IK?

        Enumerates approach directions and, for each, a jaw-closing axis that is
        horizontal (the simulator-native horizontal-jaw grasp), plus the cloud
        centroid and target-volume centres, so reachability can be separated
        from the perception estimate without another stack bring-up.
        """
        measured = context['joints']
        lift_seeds = [float(value) for value in
                      os.environ.get('OPENFLEX_IK_SEED_LIFTS', '0.0').split(',')]

        def seed_with_lift(lift):
            state = RobotState()
            state.joint_state = deepcopy(measured)
            positions = list(state.joint_state.position)
            for index, name in enumerate(state.joint_state.name):
                if name == 'lift_joint':
                    positions[index] = lift
            state.joint_state.position = positions
            state.is_diff = True
            return state

        up = (0.0, 0.0, 1.0)
        approaches = {'a+x': (1.0, 0.0, 0.0), 'a-x': (-1.0, 0.0, 0.0),
                      'a+y': (0.0, 1.0, 0.0), 'a-y': (0.0, -1.0, 0.0),
                      'a-z_top': (0.0, 0.0, -1.0)}
        rows = []
        for a_label, approach in approaches.items():
            a = _normalize(approach)
            if abs(a[2]) < 0.9:
                c = _normalize(_cross(up, a))
                jaws = [('j+c', c), ('j-c', (-c[0], -c[1], -c[2]))]
            else:
                jaws = [('j+x', (1.0, 0.0, 0.0)), ('j-x', (-1.0, 0.0, 0.0))]
            for j_label, jaw in jaws:
                x_axis = _cross(jaw, a)
                quaternion = _quaternion_from_columns(x_axis, jaw, a)
                for column_label, column in columns.items():
                    for height in (0.90, 0.94, 0.98, 1.02):
                        centre = (column[0], column[1], height)
                        pregrasp = tuple(centre[i] - PREGRASP_STANDOFF_M * a[i]
                                         for i in range(3))
                        for lift in lift_seeds:
                            seed = seed_with_lift(lift)
                            pre_state, pre_err = self._solve_ik(
                                self._pose_to_base(pregrasp, quaternion), seed, measured)
                            if pre_state is None:
                                rows.append({'xy': column_label, 'z': height,
                                             'approach': a_label, 'jaw': j_label,
                                             'lift': lift, 'pregrasp': False,
                                             'error': pre_err})
                                continue
                            grasp_state, grasp_err = self._solve_ik(
                                self._pose_to_base(centre, quaternion), pre_state, measured)
                            rows.append({'xy': column_label, 'z': height,
                                         'approach': a_label, 'jaw': j_label,
                                         'lift': lift, 'pregrasp': True,
                                         'grasp': grasp_state is not None,
                                         'error': grasp_err})
        return {'columns': {k: list(v) for k, v in columns.items()}, 'rows': rows}

    def _current_robot_state(self, context):
        state = RobotState()
        state.joint_state = deepcopy(context['joints'])
        state.multi_dof_joint_state.header.frame_id = 'odom'
        state.multi_dof_joint_state.joint_names = ['base_planar_joint']
        base_transform = Transform()
        base_transform.translation.x = context['odometry'].pose.pose.position.x
        base_transform.translation.y = context['odometry'].pose.pose.position.y
        base_transform.rotation = deepcopy(context['odometry'].pose.pose.orientation)
        state.multi_dof_joint_state.transforms = [base_transform]
        return state

    def _pose_to_base(self, position_map, quaternion_map):
        deadline = time.monotonic() + 10.0
        while not self.tf_buffer.can_transform('base_link', PLANNING_FRAME, Time()):
            if time.monotonic() >= deadline:
                raise RuntimeError('base_link <- map TF unavailable')
            rclpy.spin_once(self, timeout_sec=0.05)
        transform = self.tf_buffer.lookup_transform('base_link', PLANNING_FRAME, Time())
        pose = PoseStamped()
        pose.header.frame_id = PLANNING_FRAME
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position_map
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = quaternion_map
        return do_transform_pose_stamped(pose, transform)

    def _solve_ik(self, pose_base, seed, measured_joints, avoid_collisions=True):
        request = GetPositionIK.Request()
        request.ik_request.group_name = EXECUTION_GROUP
        request.ik_request.ik_link_name = IK_LINK
        request.ik_request.pose_stamped = pose_base
        request.ik_request.avoid_collisions = bool(avoid_collisions)
        if seed is not None:
            request.ik_request.robot_state = deepcopy(seed)
        else:
            request.ik_request.robot_state.joint_state = deepcopy(measured_joints)
            request.ik_request.robot_state.is_diff = True
        request.ik_request.timeout.sec = int(IK_TIMEOUT_SEC)
        request.ik_request.timeout.nanosec = int((IK_TIMEOUT_SEC % 1) * 1e9)
        response = self.call(self.ik, request)
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS:
            return None, (response.error_code.val if response else None)
        validity = GetStateValidity.Request()
        validity.robot_state = response.solution
        validity.group_name = ''
        checked = self.call(self.validity, validity)
        if checked is None or not checked.valid:
            return None, 'state_invalid'
        return response.solution, None

    def _sensed_target_geometry(self, request, context):
        """Sensed target centre plus the top/support heights and half extents.

        A single-view cloud of this tall box is essentially only its visible top
        face (measured: >90% of the points at the top plane), so neither the
        centroid nor the fitted volume recovers the grasp height.  The box rests
        on a *known frozen scene surface*: taking the highest frozen obstacle
        whose footprint contains the sensed lateral centre and whose top is
        below the sensed top face gives the support height, and the midpoint of
        top and support is the physical centre.  This uses the frozen scene
        geometry (already loaded as planning obstacles) plus the sensed cloud,
        never the object's ground truth.
        """
        product_camera = context.get('product_xyz_camera')
        if product_camera is None:
            return None
        transform = context['transform']
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        matrix = _pointcloud_rotation_matrix(
            (rotation.x, rotation.y, rotation.z, rotation.w))
        origin = np.array([translation.x, translation.y, translation.z], dtype=np.float64)
        points = np.asarray(product_camera, dtype=np.float64) @ matrix.T + origin
        centroid = points.mean(axis=0)
        top_z = float(np.percentile(points[:, 2], 75))
        support_z = None
        for box in request.static_obstacles_planning:
            minimum, maximum = box.min_xyz, box.max_xyz
            if not (minimum[0] <= centroid[0] <= maximum[0]
                    and minimum[1] <= centroid[1] <= maximum[1]):
                continue
            if maximum[2] <= top_z - 0.02:
                support_z = (maximum[2] if support_z is None
                             else max(support_z, maximum[2]))
        if support_z is None:
            return None
        return {
            'center': (float(centroid[0]), float(centroid[1]),
                       float((top_z + support_z) / 2.0)),
            'top_z': top_z,
            'support_z': float(support_z),
            'half_x': float(0.035 + TARGET_EXCLUSION_MARGIN_M),
            'half_y': float(0.030 + TARGET_EXCLUSION_MARGIN_M),
            'half_z': float((top_z - support_z) / 2.0 + TARGET_EXCLUSION_MARGIN_M),
        }

    def _support_top_center(self, request, context):
        geometry = self._sensed_target_geometry(request, context)
        return geometry['center'] if geometry else None

    def _set_target_exclusion(self, geometry, add):
        """Add or remove a temporary obstacle over the sensed target volume.

        The graspable box is deliberately *not* a planning obstacle, because the
        jaws must straddle it.  That also lets a free planner route the open
        hand *through* the object on the way to the pregrasp and knock it off the
        shelf (observed: the target displaced ~0.12 m before the jaws close).
        During the pregrasp phase only, an inflated copy of the sensed target is
        installed so every approach stays clear of it; it is removed before the
        straight, aligned approach to the grasp so the jaws can straddle it.
        """
        collision = CollisionObject()
        collision.header.frame_id = PLANNING_FRAME
        collision.id = TARGET_EXCLUSION_ID
        collision.operation = CollisionObject.ADD if add else CollisionObject.REMOVE
        if add:
            half = (geometry['half_x'], geometry['half_y'], geometry['half_z'])
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [2.0 * side for side in half]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = geometry['center']
            pose.orientation.w = 1.0
            collision.primitives, collision.primitive_poses = [primitive], [pose]
        apply_request = ApplyPlanningScene.Request()
        apply_request.scene.is_diff = True
        apply_request.scene.robot_state.is_diff = True
        apply_request.scene.world.collision_objects.append(collision)
        applied = self.call(self.apply, apply_request)
        return bool(applied is not None and applied.success)

    def _lift_state(self, state, height):
        """Copy of ``state`` with the lift prismatic joint raised by ``height``.

        The right-arm chain includes the vertical ``lift_joint``, so raising only
        that joint while holding every other joint fixed is a pure vertical TCP
        rise - exactly what is needed to clear the support before any lateral
        motion.
        """
        lifted = deepcopy(state)
        names = list(lifted.joint_state.name)
        positions = dict(zip(names, lifted.joint_state.position))
        if 'lift_joint' not in positions:
            return None
        positions['lift_joint'] = float(positions['lift_joint']) + float(height)
        lifted.joint_state.name = names
        lifted.joint_state.position = [positions[name] for name in names]
        lifted.joint_state.velocity = [0.0] * len(names)
        lifted.joint_state.effort = [0.0] * len(names)
        return lifted

    def _candidate_states(self, request, context):
        payload = request.to_planning_payload()
        measured = context['joints']
        solved = []
        target_aabb = request.target_aabb_planning
        aabb_center = tuple((target_aabb.min_xyz[axis] + target_aabb.max_xyz[axis]) / 2.0
                            for axis in range(3))
        for candidate in payload['candidates']:
            position_map = candidate['position_planning_xyz']
            if self.grasp_point_mode == 'aabb_center':
                position_map = aabb_center
            elif self.grasp_point_mode == 'centroid_aabb_z':
                # Lateral centre from the cloud centroid (accurate to ~1 cm)
                # and the vertical centre from the fitted target volume.  A
                # single-view cloud of a tall box is dominated by the visible
                # top face, so its centroid reads several centimetres high; the
                # volume's z midpoint recovers the physical grasp height from
                # the same visual evidence.
                position_map = (position_map[0], position_map[1], aabb_center[2])
            elif self.grasp_point_mode == 'support_top_mid':
                estimated = self._support_top_center(request, context)
                if estimated is not None:
                    position_map = estimated
            quaternion_map = candidate['quaternion_xyzw_planning']
            geometric_approach = _rotate(quaternion_map, (0.0, 0.0, 1.0))
            trials = []
            for convention in GRASP_ORIENTATION_CONVENTIONS:
                if convention == 'approach_geometric':
                    orientation = quaternion_map
                else:
                    orientation = _grasp_orientation(convention, geometric_approach)
                if orientation is None:
                    trials.append({'convention': convention, 'ik': False,
                                   'error': 'degenerate_orientation'})
                    continue
                approach = _rotate(orientation, (0.0, 0.0, 1.0))
                if convention == 'top_down':
                    grasp_center = tuple(position_map[axis] + 0.04 * (1 if axis == 2 else 0)
                                         for axis in range(3))
                else:
                    grasp_center = tuple(position_map)
                pregrasp_center = tuple(grasp_center[axis] - PREGRASP_STANDOFF_M * approach[axis]
                                        for axis in range(3))
                grasp_base = self._pose_to_base(grasp_center, orientation)
                pregrasp_base = self._pose_to_base(pregrasp_center, orientation)
                pre_state, pre_err = self._solve_ik(pregrasp_base, None, measured)
                if pre_state is None:
                    trials.append({'convention': convention, 'ik': False,
                                   'error': pre_err, 'stage': 'pregrasp'})
                    continue
                grasp_state, grasp_err = self._solve_ik(grasp_base, pre_state, measured)
                if grasp_state is None:
                    trials.append({'convention': convention, 'ik': False,
                                   'error': grasp_err, 'stage': 'grasp'})
                    continue
                trials.append({'convention': convention, 'ik': True,
                               'pregrasp_state': pre_state, 'grasp_state': grasp_state,
                               'orientation_map': orientation,
                               'grasp_position_map': grasp_center,
                               'pregrasp_position_map': pregrasp_center})
            reachable = [trial for trial in trials if trial.get('ik')]
            entry = {
                'candidate_id': candidate['candidate_id'],
                'required_width_m': candidate.get('required_width_m'),
                'trials': [{k: v for k, v in trial.items() if not k.endswith('_state')}
                           for trial in trials],
            }
            if reachable:
                best = reachable[0]
                lift_state = self._lift_state(best['grasp_state'], LIFTOFF_HEIGHT_M)
                retreat_center = tuple(
                    best['pregrasp_position_map'][axis]
                    + (LIFTOFF_HEIGHT_M if axis == 2 else 0.0) for axis in range(3))
                retreat_state, retreat_err = self._solve_ik(
                    self._pose_to_base(retreat_center, best['orientation_map']),
                    lift_state, measured)
                entry.update(selected_orientation=best['convention'],
                             pregrasp_state=best['pregrasp_state'],
                             grasp_state=best['grasp_state'],
                             liftoff_state=lift_state,
                             retreat_state=retreat_state,
                             retreat_ik_error=retreat_err,
                             retreat_position_map=retreat_center,
                             orientation_map=best['orientation_map'],
                             grasp_position_map=best['grasp_position_map'])
            solved.append(entry)
        return solved

    # -- execution ----------------------------------------------------------
    def _send_action(self, client, goal, timeout_sec, label):
        if not client.wait_for_server(timeout_sec=10.0):
            return None, f'{label}: action server unavailable'
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result() if send_future.done() else None
        if handle is None or not handle.accepted:
            return None, f'{label}: goal rejected'
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout_sec)
        if not result_future.done():
            return None, f'{label}: timeout'
        return result_future.result(), None

    def _move_to_state(self, state, execute, label):
        goal = MoveGroup.Goal()
        goal.request.group_name = EXECUTION_GROUP
        goal.request.num_planning_attempts = PLANNING_ATTEMPTS
        goal.request.allowed_planning_time = PLANNING_TIME_SEC
        goal.request.max_velocity_scaling_factor = VELOCITY_SCALING
        goal.request.max_acceleration_scaling_factor = ACCELERATION_SCALING
        positions = dict(zip(state.joint_state.name, state.joint_state.position))
        constraints = Constraints()
        constraints.name = 'visual_grasp_target'
        for name, position in positions.items():
            if name != 'lift_joint' and not name.startswith(ARM_JOINT_PREFIX):
                continue
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(position)
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        goal.request.goal_constraints.append(constraints)
        goal.request.start_state.is_diff = True
        goal.planning_options.plan_only = not execute
        goal.planning_options.look_around = False
        goal.planning_options.replan = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        timeout = PLANNING_TIME_SEC + (120.0 if execute else 20.0)

        # OMPL is stochastic: an attempt can return a collision-free plan whose
        # time-parameterised interpolation MoveIt then rejects as invalid
        # ("Motion plan was found but it seems to be invalid").  When actually
        # executing we retry with a fresh plan; nothing moves on a rejected plan.
        attempts = EXECUTE_PLAN_ATTEMPTS if execute else 1
        trial_results = []
        for attempt in range(1, attempts + 1):
            wrapper, error = self._send_action(self.move_group, goal, timeout, label)
            if wrapper is None:
                trial_results.append({'attempt': attempt, 'error': error})
                continue
            code = wrapper.result.error_code.val
            planned = len(wrapper.result.planned_trajectory.joint_trajectory.points)
            ok = code == MoveItErrorCodes.SUCCESS
            trial_results.append({'attempt': attempt, 'error_code': int(code),
                                  'planned_points': int(planned)})
            if ok:
                return {'label': label, 'ok': True, 'error_code': int(code),
                        'planned_points': int(planned), 'attempts': attempt,
                        'executed': bool(execute), 'trial_results': trial_results}
        return {'label': label, 'ok': False, 'attempts': attempts,
                'error_code': trial_results[-1].get('error_code') if trial_results else None,
                'trial_results': trial_results, 'executed': False}

    def _move_to_state_with_exclusion(self, state, execute, label, geometry, report):
        """Plan/execute a phase with the sensed target temporarily an obstacle.

        Used for the pregrasp phase only, so the open hand cannot route through
        the object; the exclusion is removed afterwards so the aligned final
        approach can straddle the target.
        """
        used = False
        if geometry is not None:
            used = self._set_target_exclusion(geometry, True)
        report['target_exclusion_used'] = bool(
            report.get('target_exclusion_used') or used)
        try:
            return self._move_to_state(state, execute, label)
        finally:
            if used:
                self._set_target_exclusion(geometry, False)

    def _gripper_command(self, position):
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = GRIPPER_MAX_EFFORT
        wrapper, error = self._send_action(self.gripper, goal, 10.0, 'gripper')
        if wrapper is None:
            return {'ok': False, 'error': error}
        return {'ok': bool(wrapper.status == 4),
                'status': int(wrapper.status),
                'reached_goal': bool(wrapper.result.reached_goal),
                'stalled': bool(wrapper.result.stalled),
                'position': float(wrapper.result.position)}

    def _latest_grasp_status(self, timeout_sec, after=None):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            message, received = self.samples.get('grasp_status', (None, 0))
            if message is not None and (after is None or received > after):
                break
        message, _ = self.samples.get('grasp_status', (None, 0))
        if message is None:
            return None
        return message_to_ordereddict(message)

    def _fresh_diagnostic(self, after=None, timeout_sec=3.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            message, received = self.samples.get('diagnostic', (None, 0))
            if message is not None and (after is None or received > after):
                break
        message, _ = self.samples.get('diagnostic', (None, 0))
        if message is None:
            return None, None
        return json.loads(message.data), message

    def _wait_arm_control_valid(self, timeout_sec):
        """Block until the bridge reports our MOVEIT heartbeat as valid."""
        deadline = time.monotonic() + timeout_sec
        last = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            message, received = self.samples.get('diagnostic', (None, 0))
            if message is None or time.monotonic() - received > 0.5:
                continue
            ack = (json.loads(message.data).get('control_ack') or {})
            last = ack
            if ack.get('arm_control_valid'):
                return ack
        return last

    def run(self, shelf_scene_path, color, execute, output,
            obstacle_margin_m=OBSTACLE_CLEARANCE_M):
        report = {
            'scope': 'stage6_visual_grasp_execution_and_independent_attachment',
            'mode': 'execute' if execute else 'plan_only',
            'trajectory_execution': False, 'robot_motion_executed': False,
            'grasp_execution_authorized': False, 'object_memory_used': False,
            'physical_verification': False, 'color': color,
            'obstacle_margin_m': obstacle_margin_m,
            'phases': [], 'fail_closed': False, 'failure_reasons': [],
        }
        context = self._detect(color)
        resolution = context['resolution']
        report['detection'] = resolution.to_dict()
        report['map_to_odom'] = self._recorded_transform(PLANNING_FRAME, 'odom')
        report['map_to_base_link'] = self._recorded_transform(PLANNING_FRAME, 'base_link')
        if self.ik_survey:
            # Diagnostic reachability sweep.  It may run without an authorised
            # target (the camera loses this shelf pick from close range), so it
            # is the only path that permits an unauthorised detection.
            if resolution.outcome == 'authorized':
                request, _fit = self._fit(context, color, shelf_scene_path)
            else:
                request = None
            columns = self._survey_columns(request)
            if not columns:
                report.update(fail_closed=True,
                              failure_reasons=['ik_survey:no_columns'])
                return report
            report['ik_survey'] = self._ik_survey(columns, context)
            return report
        if resolution.outcome != 'authorized':
            report.update(fail_closed=True,
                          failure_reasons=[f'detection:{resolution.reason}'])
            return report

        request, fit = self._fit(context, color, shelf_scene_path)
        if request is None:
            report.update(fail_closed=True, failure_reasons=[fit['reason']])
            return report
        observation = fit['observation']
        report['perception'] = request.to_planning_payload()
        report['target_point_count'] = fit['product_point_count']
        report['candidate_source'] = 'explicit_geometric_backend'
        report['grasp_point_mode'] = self.grasp_point_mode
        report['target_aabb_planning'] = request.target_aabb_planning.to_dict()
        report['cloud_diagnostics'] = self._cloud_diagnostics(context, output)
        geometry = self._sensed_target_geometry(request, context)
        report['support_top_center_estimate_map'] = (
            list(geometry['center']) if geometry else None)
        report['target_exclusion_geometry'] = (
            {key: (list(value) if isinstance(value, tuple) else value)
             for key, value in geometry.items()} if geometry else None)
        report['scene_readback_ids'] = self._apply_shelf_scene(request, obstacle_margin_m)
        report['applied_obstacles'] = list(self.applied_obstacles)

        states = self._candidate_states(request, context)
        report['candidate_states'] = [
            {key: value for key, value in entry.items() if not key.endswith('_state')}
            for entry in states]
        best = next((entry for entry in states if entry.get('grasp_state') is not None), None)
        if best is None:
            report.update(fail_closed=True,
                          failure_reasons=['no_candidate_with_reachable_ik'])
            return report
        report['selected_candidate'] = best['candidate_id']
        report['selected_orientation'] = best.get('selected_orientation')

        def state_report(state):
            return {'joint_names': list(state.joint_state.name),
                    'joint_positions': [float(value) for value in state.joint_state.position]}

        report['pregrasp_solution'] = state_report(best['pregrasp_state'])
        report['grasp_solution'] = state_report(best['grasp_state'])
        if best.get('liftoff_state') is not None:
            report['liftoff_solution'] = state_report(best['liftoff_state'])
        report['retreat_ik_solved'] = best.get('retreat_state') is not None
        report['retreat_position_map'] = (
            list(best['retreat_position_map']) if best.get('retreat_position_map') else None)

        def record_phase(entry):
            report['phases'].append(entry)
            return entry

        if not execute:
            # Dry run: solve IK and ask MoveIt to plan every segment, but never
            # command the gripper or the arm.
            report['commands_sent'] = False
            record_phase(self._move_to_state_with_exclusion(
                best['pregrasp_state'], False, 'pregrasp', geometry, report))
            record_phase(self._move_to_state(best['grasp_state'], False, 'grasp'))
            if best.get('liftoff_state') is not None:
                record_phase(self._move_to_state(
                    best['liftoff_state'], False, 'liftoff'))
            retreat_state = best.get('retreat_state') or best['pregrasp_state']
            record_phase(self._move_to_state(retreat_state, False, 'retreat'))
            report['plan_only_complete'] = all(
                phase.get('ok') for phase in report['phases'])
            return report

        report['commands_sent'] = True
        self._start_mode_heartbeat()
        attachment_sample = None
        try:
            ownership = self._wait_arm_control_valid(HEARTBEAT_READY_TIMEOUT_SEC)
            report['moveit_ownership'] = ownership
            if not (ownership and ownership.get('arm_control_valid')):
                report.update(fail_closed=True,
                              failure_reasons=['moveit_ownership_not_valid'])
                return report
            record_phase(self._gripper_command(GRIPPER_OPEN))
            record_phase(self._move_to_state_with_exclusion(
                best['pregrasp_state'], True, 'pregrasp', geometry, report))
            report['achieved_tcp_after_pregrasp'] = self._achieved_tcp()
            report['commanded_grasp_map'] = {
                'position_map': list(best.get('grasp_position_map') or []),
                'orientation_xyzw_map': list(best.get('orientation_map') or []),
            }
            approach = self._move_to_state(best['grasp_state'], True, 'grasp')
            record_phase(approach)
            report['achieved_tcp_after_grasp'] = self._achieved_tcp()
            diag_after_grasp, _ = self._fresh_diagnostic(timeout_sec=1.5)
            if diag_after_grasp:
                report['diagnostic_after_grasp'] = {
                    'object_pose': diag_after_grasp.get('object_pose'),
                    'attached_arm': diag_after_grasp.get('attached_arm'),
                    'contacts': diag_after_grasp.get('contacts'),
                }
            if approach.get('ok'):
                record_phase(self._gripper_command(GRIPPER_CLOSED))
                close_stamp = time.monotonic()
                report['grasp_status_after_close'] = self._latest_grasp_status(
                    3.0, after=close_stamp)
                if best.get('liftoff_state') is not None:
                    record_phase(self._move_to_state(
                        best['liftoff_state'], True, 'liftoff'))
                    report['grasp_status_after_liftoff'] = (
                        self._latest_grasp_status(3.0, after=close_stamp)
                        or report.get('grasp_status_after_close'))
                retreat_state = best.get('retreat_state') or best['pregrasp_state']
                retreat = self._move_to_state(retreat_state, True, 'retreat')
                record_phase(retreat)
                report['grasp_status_after_retreat'] = (
                    self._latest_grasp_status(3.0, after=close_stamp)
                    or report.get('grasp_status_after_liftoff')
                    or report.get('grasp_status_after_close'))
                attachment_sample, _ = self._fresh_diagnostic(after=close_stamp)
            if any(phase.get('executed') for phase in report['phases']):
                report['trajectory_execution'] = True
                report['robot_motion_executed'] = True
        finally:
            self._stop_mode_heartbeat()

        # -- independent attachment verification (evaluation section) -------
        status = (report.get('grasp_status_after_retreat')
                  or report.get('grasp_status_after_close'))
        report['evaluation'] = {'mujoco_object_id': 'thesis_item_01',
                                'physical_verification': False,
                                'grasp_status': status}
        if status:
            report['evaluation']['independent_grasp_verified'] = bool(
                status.get('contact_detected') and status.get('gripper_closed')
                and status.get('object_retained') and status.get('verified'))
            report['grasp_execution_authorized'] = report['evaluation']['independent_grasp_verified']
        if attachment_sample is not None:
            report['evaluation']['diagnostic_stamp'] = attachment_sample.get('stamp')
            report['evaluation']['diagnostic_attached_arm'] = attachment_sample.get('attached_arm')
            try:
                report['evaluation']['attachment_evidence'] = validate_attachment_evidence(
                    attachment_sample, object_id='thesis_item_01', arm=ACTIVE_ARM)
            except AttachmentEvidenceError as error:
                report['evaluation']['attachment_evidence_error'] = str(error)
        return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--color', default='red')
    parser.add_argument('--execute', action='store_true',
                        help='actually command the arm/gripper; default is plan-only')
    parser.add_argument('--obstacle-margin', type=float, default=OBSTACLE_CLEARANCE_M,
                        help='planner-side clearance margin (m) around frozen shelf AABBs')
    parser.add_argument('--grasp-point',
                        choices=('centroid', 'aabb_center', 'centroid_aabb_z',
                                 'support_top_mid'),
                        default='centroid',
                        help='grasp-centre estimator from the segmented target volume')
    parser.add_argument('--ik-survey', action='store_true',
                        help='diagnostic: sweep grasp centres/conventions and report IK only')
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    shelf_scene = arguments.shelf_scene.expanduser().resolve(strict=True)
    output = arguments.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = OnlineVisualGraspExecuteProbe()
    node.grasp_point_mode = arguments.grasp_point
    node.ik_survey = arguments.ik_survey
    try:
        report = node.run(shelf_scene, arguments.color, arguments.execute, output,
                          arguments.obstacle_margin)
        report['shelf_scene_sha256'] = hashlib.sha256(shelf_scene.read_bytes()).hexdigest()
        report['probe_source_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'mode': 'execute' if arguments.execute else 'plan_only',
                  'trajectory_execution': False, 'robot_motion_executed': False,
                  'grasp_execution_authorized': False, 'object_memory_used': False,
                  'physical_verification': False, 'fail_closed': True,
                  'failure_reasons': [f'probe_exception:{error}'], 'error': str(error)}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()
