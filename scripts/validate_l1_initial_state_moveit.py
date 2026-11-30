#!/usr/bin/env python3
"""Read-only MoveIt validity audit for the draft L1 reset candidate.

The script never executes a trajectory and never reads a simulator object
pose.  It constructs the candidate RobotState and the declared digital shelf
geometry from the supplement, then asks MoveIt's state-validity service whether
that state is collision-free for each of the 36 geometry categories.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
import os
from pathlib import Path
from typing import Any

import rclpy
import yaml
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_supplement.yaml"


def _canonical_hash(value: Any) -> str:
    payload = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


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


def _robot_state(candidate: dict[str, Any]) -> RobotState:
    state = RobotState()
    positions = candidate["joint_positions"]
    state.joint_state = JointState()
    state.joint_state.name = list(positions)
    state.joint_state.position = [float(positions[name]) for name in state.joint_state.name]
    state.joint_state.velocity = [0.0] * len(state.joint_state.name)
    multi = state.multi_dof_joint_state
    multi.joint_names = ["base_planar_joint"]
    transform = type(multi.transforms[0])() if multi.transforms else None
    if transform is None:
        from geometry_msgs.msg import Transform
        transform = Transform()
    base = candidate["base_planar_joint"]["xy_yaw"]
    transform.translation.x, transform.translation.y = float(base[0]), float(base[1])
    transform.rotation.w = math.cos(float(base[2]) * 0.5)
    transform.rotation.z = math.sin(float(base[2]) * 0.5)
    multi.transforms = [transform]
    multi.header.frame_id = candidate["base_planar_joint"]["frame_id"]
    return state


class ValidityAudit(Node):
    def __init__(self, manifest: Path):
        super().__init__("l1_initial_state_validity_audit")
        self.manifest_path = manifest
        self.manifest = yaml.safe_load(manifest.read_text(encoding="utf-8"))
        self.apply_client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.validity_client = self.create_client(GetStateValidity, "/check_state_validity")

    def _call(self, client, request, label: str):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"service unavailable: {label}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"service timeout: {label}")
        return future.result()

    def _scene(self, row: dict[str, Any]) -> PlanningScene:
        geometry = self.manifest["scene_geometry"]
        shelf = geometry["shelf"]
        objects = [
            _box("l1_shelf_back", shelf["back_panel"]["dimensions_m"], shelf["back_panel"]["center_m"]),
        ]
        for index, z in enumerate(shelf["board_top_z_m"]):
            objects.append(_box(f"l1_shelf_board_{index}", shelf["boards"]["dimensions_m"],
                                [shelf["center_x_m"], shelf["center_y_m"], float(z)]))
        for index, x in enumerate(shelf["side_walls"]["center_x_m"]):
            objects.append(_box(f"l1_shelf_side_{index}", shelf["side_walls"]["dimensions_m"],
                                [float(x), shelf["center_y_m"], 0.825]))
        if row["obstacle"] == "adjacent":
            rule = self.manifest["obstacle_rule"]["adjacent"][0]
            target = row["target_position_m"]
            offset = rule["center_offset_from_target_m"]
            center = [target[0] + offset[0], target[1] + offset[1], target[2] + offset[2]]
            objects.append(_box("l1_local_obstacle", rule["dimensions_m"], center))
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [_remove(obj_id) for obj_id in (
            "l1_shelf_back", "l1_shelf_board_0", "l1_shelf_board_1", "l1_shelf_board_2",
            "l1_shelf_side_0", "l1_shelf_side_1", "l1_local_obstacle")]
        self._call(self.apply_client, ApplyPlanningScene.Request(scene=scene), "apply_planning_scene(remove)")
        scene.world.collision_objects = objects
        return scene

    def run(self) -> dict[str, Any]:
        candidate = self.manifest["initial_state"]["candidate_reset_profile"]
        state = _robot_state(candidate)
        manifest_bytes = self.manifest_path.read_bytes()
        results = []
        for row in self.manifest["conditions"]:
            self._call(self.apply_client, ApplyPlanningScene.Request(scene=self._scene(row)),
                       "apply_planning_scene(add)")
            # An empty group asks MoveIt to validate the complete RobotState,
            # including the inactive arm and the planar virtual joint.
            request = GetStateValidity.Request(robot_state=state, group_name="")
            response = self._call(self.validity_client, request, "check_state_validity")
            results.append({
                "height": row["height"], "depth": row["depth"], "side": row["side"],
                "obstacle": row["obstacle"], "valid": bool(response.valid),
                "contacts": len(response.contacts),
                "target_position_m": list(row["target_position_m"]),
                "target_orientation_xyzw": list(self.manifest["target_rule"]["orientation_xyzw"]),
            })
        frozen = self.manifest.get("status") == "frozen"
        return {
            "scope": "FROZEN_L1_INITIAL_STATE_VALIDITY_AUDIT" if frozen else "DRAFT_L1_INITIAL_STATE_VALIDITY_AUDIT_NOT_FROZEN",
            "checked_at_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
            "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", ""),
            "manifest_path": str(self.manifest_path),
            "manifest_sha256": hashlib.sha256(manifest_bytes).hexdigest(),
            "supplement_sha256": _canonical_hash(self.manifest),
            "geometry_sha256": self.manifest["scene_geometry"]["geometry_sha256"],
            "candidate_state_sha256": candidate["candidate_state_sha256"],
            "validity_group": "",
            "formal_execution_allowed": frozen,
            "robot_motion_executed": False,
            "initial_state_resolved": frozen,
            "results": results,
            "valid_count": sum(1 for item in results if item["valid"]),
            "total": len(results),
        }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument(
        "--output", type=Path,
        help="可选 JSON 审计文件；使用独占创建，拒绝覆盖已有证据",
    )
    args = parser.parse_args()
    rclpy.init()
    node = ValidityAudit(args.manifest.resolve())
    try:
        result = node.run()
        if args.output is not None:
            output = args.output.resolve()
            output.parent.mkdir(parents=True, exist_ok=True)
            result["output_path"] = str(output)
            # Path.open('x') is intentionally used so a rerun cannot silently
            # replace an earlier audit artifact.
            encoded = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
            with output.open("x", encoding="utf-8") as handle:
                handle.write(encoded)
        print(json.dumps(result, ensure_ascii=False, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
