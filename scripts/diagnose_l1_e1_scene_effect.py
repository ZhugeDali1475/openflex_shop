#!/usr/bin/env python3
"""Diagnose how the frozen E1 collision scene changes plan-only outcomes.

For each of the 36 frozen conditions, against the running plan-only
``move_group``, this records four independent probes:

  ``reach_ik``  IK with ``avoid_collisions=False`` and an empty world scene
                (pure kinematic reachability, no collision gate);
  ``free_ik``   IK with ``avoid_collisions=True`` and an empty world scene
                (collision gate active but no world obstacles);
  ``scene_ik``  IK with ``avoid_collisions=True`` and the frozen
                shelf-plus-local-obstacle scene applied;
  ``scene_plan`` plan-only path in the frozen scene.

This is diagnostic evidence for the Stage-4 attribution, not an E1 result.
It starts no controller, base bridge, grasp executor or Oracle, sends no
motion command, and never reads a simulator object pose.
"""

from __future__ import annotations

import argparse
from copy import deepcopy
import json
from pathlib import Path
import time

import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseStamped, Transform
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ROOT = Path(__file__).resolve().parents[1]
SCENE_NAMES = (
    "l1_v9_shelf_back", "l1_v9_shelf_board_0", "l1_v9_shelf_board_1",
    "l1_v9_shelf_board_2", "l1_v9_shelf_side_0", "l1_v9_shelf_side_1",
    "l1_v9_local_obstacle",
)


def _box(object_id: str, dimensions: list, center: list) -> CollisionObject:
    primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in dimensions])
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in center)
    pose.orientation.w = 1.0
    header = CollisionObject().header
    header.frame_id = "map"
    return CollisionObject(id=object_id, header=header, primitives=[primitive],
                           primitive_poses=[pose], operation=CollisionObject.ADD)


def _remove(object_id: str) -> CollisionObject:
    header = CollisionObject().header
    header.frame_id = "map"
    return CollisionObject(id=object_id, header=header, operation=CollisionObject.REMOVE)


class Diagnostic(Node):
    def __init__(self, manifest: dict):
        super().__init__("l1_e1_scene_effect_diagnostic")
        self.manifest = manifest
        self.budget = manifest["common_execution_contract"]["budget"]
        frozen = manifest["initial_state"]["robot_state"]
        self.state = RobotState()
        self.state.joint_state = JointState()
        self.state.joint_state.name = list(frozen["joint_positions"])
        self.state.joint_state.position = [float(frozen["joint_positions"][n]) for n in self.state.joint_state.name]
        self.state.joint_state.velocity = [0.0] * len(self.state.joint_state.name)
        transform = Transform()
        base = frozen["base_planar_joint"]["xy_yaw"]
        transform.translation.x, transform.translation.y = float(base[0]), float(base[1])
        transform.rotation.w = 1.0
        self.state.multi_dof_joint_state.joint_names = ["base_planar_joint"]
        self.state.multi_dof_joint_state.transforms = [transform]
        self.state.multi_dof_joint_state.header.frame_id = "odom"
        self.state.is_diff = False
        self._ik = self.create_client(GetPositionIK, "/compute_ik")
        self._apply = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self._move = ActionClient(self, MoveGroup, "/move_action")
        self._have_joints = False
        self.create_subscription(JointState, "/joint_states", self._joint, 20)

    def _joint(self, message: JointState) -> None:
        self._have_joints = True

    def wait_ready(self, timeout: float = 30.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._have_joints and self._ik.service_is_ready() and self._apply.service_is_ready() and self._move.server_is_ready():
                return
        raise RuntimeError("MoveIt diagnostic services are not ready")

    def _call(self, client, request, timeout: float = 10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("service timeout")
        return future.result()

    def apply_scene(self, condition: dict | None) -> None:
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [_remove(name) for name in SCENE_NAMES]
        self._call(self._apply, ApplyPlanningScene.Request(scene=scene))
        if condition is None:
            return
        shelf = self.manifest["scene_geometry"]["shelf"]
        objects = [_box("l1_v9_shelf_back", shelf["back_panel"]["dimensions_m"], shelf["back_panel"]["center_m"])]
        for index, z in enumerate(shelf["board_top_z_m"]):
            objects.append(_box(f"l1_v9_shelf_board_{index}", shelf["boards"]["dimensions_m"],
                                [shelf["center_x_m"], shelf["center_y_m"], float(z)]))
        for index, x in enumerate(shelf["side_walls"]["center_x_m"]):
            objects.append(_box(f"l1_v9_shelf_side_{index}", shelf["side_walls"]["dimensions_m"],
                                [float(x), shelf["center_y_m"], 0.825]))
        if condition["obstacle"] == "adjacent":
            rule = self.manifest["obstacle_rule"]["adjacent"][0]
            target, offset = condition["target_position_m"], rule["center_offset_from_target_m"]
            objects.append(_box("l1_v9_local_obstacle", rule["dimensions_m"],
                                [target[0] + offset[0], target[1] + offset[1], target[2] + offset[2]]))
        scene.world.collision_objects = objects
        self._call(self._apply, ApplyPlanningScene.Request(scene=scene))

    def _pose(self, condition: dict) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "odom"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = condition["target_position_m"]
        pose.pose.orientation.w = 1.0
        return pose

    def ik(self, condition: dict, avoid_collisions: bool):
        request = GetPositionIK.Request()
        request.ik_request.group_name = "right_whole_body"
        request.ik_request.ik_link_name = "openarmx_right_hand"
        request.ik_request.pose_stamped = self._pose(condition)
        request.ik_request.robot_state = deepcopy(self.state)
        request.ik_request.avoid_collisions = avoid_collisions
        request.ik_request.timeout.sec = 5
        return self._call(self._ik, request, timeout=8.0)

    def plan(self, condition: dict):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = "right_whole_body"
        request.start_state = deepcopy(self.state)
        request.allowed_planning_time = float(self.budget["wall_time_sec"])
        request.num_planning_attempts = int(self.budget["planning_attempts"])
        pose = self._pose(condition).pose
        position = PositionConstraint()
        position.header.frame_id = "odom"
        position.link_name = "openarmx_right_hand"
        position.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.01])]
        position.constraint_region.primitive_poses = [pose]
        position.weight = 1.0
        orientation = OrientationConstraint()
        orientation.header.frame_id = "odom"
        orientation.link_name = "openarmx_right_hand"
        orientation.orientation = pose.orientation
        orientation.absolute_x_axis_tolerance = 0.10
        orientation.absolute_y_axis_tolerance = 0.10
        orientation.absolute_z_axis_tolerance = 0.10
        orientation.weight = 1.0
        request.goal_constraints = [Constraints(position_constraints=[position], orientation_constraints=[orientation])]
        goal.planning_options.plan_only = True
        goal.planning_options.look_around = False
        goal.planning_options.replan = False
        goal.planning_options.planning_scene_diff.is_diff = True
        future = self._move.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            return None
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=8.0)
        result = result_future.result()
        return None if result is None else result.result


def _status(response) -> str:
    if response is None:
        return "no_result"
    return "success" if response.error_code.val == MoveItErrorCodes.SUCCESS else f"moveit_error_{response.error_code.val}"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--label", required=True, help="launch-config label, e.g. hierarchical_routed")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    manifest = yaml.safe_load(args.manifest.read_text(encoding="utf-8"))
    rclpy.init()
    node = Diagnostic(manifest)
    rows = []
    try:
        node.wait_ready()
        for index, condition in enumerate(manifest["conditions"], start=1):
            record = {"index": index, "height": condition["height"], "depth": condition["depth"],
                      "side": condition["side"], "obstacle": condition["obstacle"]}
            node.apply_scene(None)
            record["reach_ik"] = _status(node.ik(condition, avoid_collisions=False))
            record["free_ik"] = _status(node.ik(condition, avoid_collisions=True))
            node.apply_scene(condition)
            record["scene_ik"] = _status(node.ik(condition, avoid_collisions=True))
            record["scene_plan"] = _status(node.plan(condition))
            rows.append(record)
            print(json.dumps(record, ensure_ascii=False), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    counts = {
        key: sum(1 for row in rows if row[key] == "success")
        for key in ("reach_ik", "free_ik", "scene_ik", "scene_plan")
    }
    result = {"scope": "E1_SCENE_EFFECT_DIAGNOSTIC_NOT_RESULTS", "label": args.label,
              "manifest": str(args.manifest), "counts": counts, "rows": rows}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"label": args.label, **counts}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
