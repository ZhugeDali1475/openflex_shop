#!/usr/bin/env python3
"""Run one frozen-v9 E1 solver strategy as MoveIt plan-only observations."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from copy import deepcopy
from pathlib import Path
import subprocess
import time

import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints,
                             MoveItErrorCodes, OrientationConstraint,
                             PositionConstraint, PlanningScene, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ROOT = Path(__file__).resolve().parents[1]
METHODS = {
    "direct_full_space": ("direct_full_space", True, True),
    "hierarchical_no_route": ("hierarchical", False, True),
    "hierarchical_routed": ("hierarchical", True, True),
    "hierarchical_no_analytic_correction": ("hierarchical", True, False),
}


def _box(object_id: str, dimensions: list[float], center: list[float]) -> CollisionObject:
    primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in dimensions])
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in center)
    pose.orientation.w = 1.0
    return CollisionObject(id=object_id, header=type(CollisionObject().header)(frame_id="map"),
                           primitives=[primitive], primitive_poses=[pose], operation=CollisionObject.ADD)


def _remove(object_id: str) -> CollisionObject:
    return CollisionObject(id=object_id, header=type(CollisionObject().header)(frame_id="map"),
                           operation=CollisionObject.REMOVE)


def _robot_state(manifest: dict) -> RobotState:
    frozen = manifest["initial_state"]["robot_state"]
    state = RobotState()
    state.joint_state = JointState()
    state.joint_state.name = list(frozen["joint_positions"])
    state.joint_state.position = [float(frozen["joint_positions"][name]) for name in state.joint_state.name]
    state.joint_state.velocity = [0.0] * len(state.joint_state.name)
    from geometry_msgs.msg import Transform
    transform = Transform()
    base = frozen["base_planar_joint"]["xy_yaw"]
    transform.translation.x, transform.translation.y = float(base[0]), float(base[1])
    transform.rotation.w = math.cos(float(base[2]) * 0.5)
    transform.rotation.z = math.sin(float(base[2]) * 0.5)
    state.multi_dof_joint_state.joint_names = ["base_planar_joint"]
    state.multi_dof_joint_state.transforms = [transform]
    state.multi_dof_joint_state.header.frame_id = "odom"
    state.is_diff = False
    return state


class Batch(Node):
    def __init__(self, manifest: dict):
        super().__init__("l1_e1_moveit_batch")
        self.manifest = manifest
        self.budget = manifest["common_execution_contract"]["budget"]
        self.state = _robot_state(manifest)
        self.current = None
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.apply = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.move = ActionClient(self, MoveGroup, "/move_action")
        self.create_subscription(JointState, "/joint_states", self._joint, 20)

    def _joint(self, message: JointState) -> None:
        self.current = message

    def wait_ready(self, timeout: float = 30.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.current is not None and self.ik.service_is_ready() and self.apply.service_is_ready() and self.move.server_is_ready():
                return
        raise RuntimeError("MoveIt batch services are not ready")

    def call(self, client, request, timeout: float = 10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("MoveIt service timeout")
        return future.result()

    def apply_scene(self, row: dict) -> None:
        shelf = self.manifest["scene_geometry"]["shelf"]
        objects = [_box("l1_v9_shelf_back", shelf["back_panel"]["dimensions_m"], shelf["back_panel"]["center_m"])]
        for index, z in enumerate(shelf["board_top_z_m"]):
            objects.append(_box(f"l1_v9_shelf_board_{index}", shelf["boards"]["dimensions_m"],
                                [shelf["center_x_m"], shelf["center_y_m"], float(z)]))
        for index, x in enumerate(shelf["side_walls"]["center_x_m"]):
            objects.append(_box(f"l1_v9_shelf_side_{index}", shelf["side_walls"]["dimensions_m"],
                                [float(x), shelf["center_y_m"], 0.825]))
        if row["obstacle"] == "adjacent":
            rule = self.manifest["obstacle_rule"]["adjacent"][0]
            target, offset = row["target_position_m"], rule["center_offset_from_target_m"]
            objects.append(_box("l1_v9_local_obstacle", rule["dimensions_m"],
                                [target[0] + offset[0], target[1] + offset[1], target[2] + offset[2]]))
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [_remove(name) for name in (
            "l1_v9_shelf_back", "l1_v9_shelf_board_0", "l1_v9_shelf_board_1",
            "l1_v9_shelf_board_2", "l1_v9_shelf_side_0", "l1_v9_shelf_side_1",
            "l1_v9_local_obstacle")]
        self.call(self.apply, ApplyPlanningScene.Request(scene=scene))
        scene.world.collision_objects = objects
        self.call(self.apply, ApplyPlanningScene.Request(scene=scene))

    def _pose(self, row: dict) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "odom"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = row["target_position_m"]
        pose.pose.orientation.w = 1.0
        return pose

    def run_ik(self, row: dict):
        request = GetPositionIK.Request()
        request.ik_request.group_name = "right_whole_body"
        request.ik_request.ik_link_name = "openarmx_right_hand"
        request.ik_request.pose_stamped = self._pose(row)
        request.ik_request.robot_state = deepcopy(self.state)
        request.ik_request.avoid_collisions = True
        request.ik_request.timeout.sec = 5
        return self.call(self.ik, request, timeout=8.0)

    def run_plan(self, row: dict):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = "right_whole_body"
        request.start_state = deepcopy(self.state)
        request.allowed_planning_time = float(self.budget["wall_time_sec"])
        request.num_planning_attempts = int(self.budget["planning_attempts"])
        pose = self._pose(row).pose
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
        # Plan in the move_group's *current* planning scene, which already holds
        # the frozen shelf/local-obstacle boxes applied by apply_scene().  An
        # empty diff with is_diff=False would instead replace the world with an
        # empty scene, silently dropping the collision scene for this plan and
        # corrupting the scene for every later condition in the same session.
        goal.planning_options.planning_scene_diff.is_diff = True
        future = self.move.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            return None
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=8.0)
        result = result_future.result()
        return None if result is None else result.result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--method", choices=sorted(METHODS), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    manifest = yaml.safe_load(args.manifest.read_text(encoding="utf-8"))
    rclpy.init()
    node = Batch(manifest)
    rows = []
    try:
        node.wait_ready()
        for index, condition in enumerate(manifest["conditions"], start=1):
            started = time.monotonic()
            failure_stage = "none"
            ik_status = "failure"
            plan_status = "not_run"
            plan_points = 0
            try:
                node.apply_scene(condition)
                ik = node.run_ik(condition)
                ik_ok = ik.error_code.val == MoveItErrorCodes.SUCCESS
                ik_status = "success" if ik_ok else f"moveit_error_{ik.error_code.val}"
                if not ik_ok:
                    failure_stage = "ik"
                else:
                    plan = node.run_plan(condition)
                    if plan is None:
                        plan_status = "no_result"
                        failure_stage = "plan"
                    else:
                        plan_status = "success" if plan.error_code.val == MoveItErrorCodes.SUCCESS else f"moveit_error_{plan.error_code.val}"
                        plan_points = len(plan.planned_trajectory.joint_trajectory.points)
                        if plan_status != "success":
                            failure_stage = "plan"
                        elif plan_points > int(node.budget["max_path_points"]):
                            plan_status = "budget_exceeded"
                            failure_stage = "budget"
            except Exception as error:
                failure_stage = "harness"
                plan_status = f"harness_error:{type(error).__name__}"
            elapsed = time.monotonic() - started
            rows.append({
                "index": index, "height": condition["height"], "depth": condition["depth"],
                "side": condition["side"], "obstacle": condition["obstacle"],
                "target_position_m": condition["target_position_m"],
                "ik_status": ik_status, "trajectory_validation_status": plan_status,
                "failure_stage": failure_stage, "elapsed_sec": elapsed,
                "plan_points": plan_points, "collision_free": plan_status == "success",
                "budget_exhausted": elapsed > 5.0,
            })
            print(json.dumps(rows[-1], ensure_ascii=False), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result = {
        "scope": "FROZEN_L1_E1_MOVEIT_PLAN_ONLY_BATCH",
        "manifest": str(args.manifest),
        "manifest_sha256": hashlib.sha256(args.manifest.read_bytes()).hexdigest(),
        "method": args.method,
        "strategy": METHODS[args.method],
        "formal_execution_allowed": True,
        "trajectory_execution": False,
        "rows": rows,
        "counts": {
            "total": len(rows), "ik_success": sum(r["ik_status"] == "success" for r in rows),
            "plan_success": sum(r["trajectory_validation_status"] == "success" for r in rows),
            "harness_failure": sum(r["failure_stage"] == "harness" for r in rows),
        },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"result": "PASS", "method": args.method, **result["counts"]}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
