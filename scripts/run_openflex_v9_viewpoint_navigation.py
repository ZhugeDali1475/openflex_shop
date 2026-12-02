#!/usr/bin/env python3
"""Drive the formal v9 Nav2 chain to every frozen shelf viewpoint.

Simulation-only evidence collector.  It sends one ``NavigateToPose`` goal per
generated shelf viewpoint in the map frame, records the goal status, arrival
error and peak selected velocity, then returns the velocity arbiter to HOLD.
It never starts grasping, never commands MoveIt and never reads the target pose
or MuJoCo object id.

Run it with the v9 Nav2 launch already up (``scripts/run_openflex_v9_nav2.sh``):

    python3 scripts/run_openflex_v9_viewpoint_navigation.py \
        --output artifacts/v9_viewpoint_navigation.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from openflex_roboos_bridge.known_map_contract import load_known_map_profile  # noqa: E402

DEFAULT_PROFILE = (ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments"
                   / "config/known_map_profile.yaml")

_STATUS_NAMES = {
    0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING",
    4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED",
}


def _quaternion_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _yaw_error(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--goal-timeout", type=float, default=90.0)
    parser.add_argument("--ready-timeout", type=float, default=180.0)
    parser.add_argument("--settle-sec", type=float, default=2.0)
    parser.add_argument("--only", nargs="*", default=None,
                        help="optional viewpoint ids to visit (default: all)")
    parser.add_argument("--stop-on-failure", action="store_true",
                        help="stop the batch at the first non-success goal")
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    output = args.output.resolve()

    profile = load_known_map_profile(args.profile)
    viewpoints = []
    for viewpoint in profile.build_viewpoints(root=ROOT):
        viewpoints.append({
            "viewpoint_id": viewpoint.viewpoint_id,
            "x": float(viewpoint.position_xy[0]),
            "y": float(viewpoint.position_xy[1]),
            "yaw": float(viewpoint.yaw_rad),
        })
    if args.only:
        # Preserve the caller's order for the selected ids (default: profile
        # order).  This lets a probe run a clear-the-start leg before a harder
        # group without changing which viewpoints are visited.
        order = {vid: index for index, vid in enumerate(dict.fromkeys(args.only))}
        viewpoints = [item for item in viewpoints if item["viewpoint_id"] in order]
        viewpoints.sort(key=lambda item: order[item["viewpoint_id"]])
    if not viewpoints:
        raise SystemExit("no viewpoints selected")

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                           ReliabilityPolicy)
    from geometry_msgs.msg import Twist, PoseStamped
    from std_msgs.msg import Bool
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from openflex_thesis_msgs.srv import SetControlMode
    import tf2_ros

    LIFECYCLE_ACTIVE = 3

    class ViewpointNavigator(Node):
        def __init__(self):
            super().__init__("openflex_v9_viewpoint_navigator")
            self.localization_ok = False
            self.nav_max_linear = 0.0
            self.nav_max_angular = 0.0
            self.selected_max_linear = 0.0
            self.selected_max_angular = 0.0
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

            latched = QoSProfile(depth=1,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Bool, "/localization_ok", self._on_localization, latched)
            self.create_subscription(Twist, "/thesis/nav_cmd_vel", self._on_nav_cmd, 50)
            self.create_subscription(Twist, "/thesis/cmd_vel_selected",
                                     self._on_selected_cmd, 50)
            self._action = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self._mode_client = self.create_client(SetControlMode, "/thesis/set_control_mode")
            self._bt_state_client = self.create_client(GetState, "/bt_navigator/get_state")

        def _call(self, client, request, timeout=2.0):
            if not client.wait_for_service(timeout_sec=timeout):
                return None
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            return future.result() if future.done() else None

        def bt_active(self):
            response = self._call(self._bt_state_client, GetState.Request())
            return response is not None and response.current_state.id == LIFECYCLE_ACTIVE

        def _on_localization(self, msg):
            self.localization_ok = bool(msg.data)

        def _on_nav_cmd(self, msg):
            self.nav_max_linear = max(self.nav_max_linear, abs(float(msg.linear.x)))
            self.nav_max_angular = max(self.nav_max_angular, abs(float(msg.angular.z)))

        def _on_selected_cmd(self, msg):
            self.selected_max_linear = max(self.selected_max_linear,
                                           abs(float(msg.linear.x)))
            self.selected_max_angular = max(self.selected_max_angular,
                                            abs(float(msg.angular.z)))

        def reset_velocity_peaks(self):
            self.nav_max_linear = self.nav_max_angular = 0.0
            self.selected_max_linear = self.selected_max_angular = 0.0

        def map_pose(self):
            try:
                transform = self.tf_buffer.lookup_transform(
                    "map", "base_link", rclpy.time.Time())
            except Exception:  # noqa: BLE001 - TF may not be ready yet
                return None
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            yaw = math.atan2(2.0 * (rotation.w * rotation.z),
                            1.0 - 2.0 * rotation.z * rotation.z)
            return [float(translation.x), float(translation.y), float(yaw)]

        def set_mode(self, mode, reason, timeout=10.0):
            request = SetControlMode.Request()
            request.requested_mode = int(mode)
            request.requester = "run_openflex_v9_viewpoint_navigation"
            request.reason = reason
            response = self._call(self._mode_client, request, timeout=timeout)
            if response is None:
                return {"accepted": False, "message": "no response"}
            return {"accepted": bool(response.accepted),
                    "current_mode": int(response.current_mode),
                    "epoch": int(response.epoch),
                    "message": str(response.message)}

        def wait_ready(self, timeout):
            deadline = time.time() + timeout
            self.get_logger().info("waiting for localization and an ACTIVE Nav2 stack")
            while time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.2)
                if not self.localization_ok:
                    continue
                if not self._action.server_is_ready():
                    continue
                # The action server is advertised while bt_navigator is still
                # configuring; goals are only accepted once the lifecycle node
                # is ACTIVE. Require two consecutive ACTIVE samples.
                if self.bt_active():
                    rclpy.spin_once(self, timeout_sec=0.3)
                    if self.bt_active():
                        return True
            return False

        def navigate(self, viewpoint, timeout):
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = viewpoint["x"]
            goal.pose.pose.position.y = viewpoint["y"]
            qx, qy, qz, qw = _quaternion_from_yaw(viewpoint["yaw"])
            goal.pose.pose.orientation.x = qx
            goal.pose.pose.orientation.y = qy
            goal.pose.pose.orientation.z = qz
            goal.pose.pose.orientation.w = qw

            self.reset_velocity_peaks()
            start = self.map_pose()
            record = {
                "viewpoint_id": viewpoint["viewpoint_id"],
                "goal_map": [viewpoint["x"], viewpoint["y"], viewpoint["yaw"]],
                "map_pose_start": start,
                "status": "UNKNOWN",
                "goal_status": 0,
                "arrival_error_m": None,
                "arrival_yaw_error_rad": None,
                "max_nav_linear_mps": 0.0,
                "max_nav_angular_rps": 0.0,
                "max_selected_linear_mps": 0.0,
                "max_selected_angular_rps": 0.0,
                "duration_sec": None,
                "message": "",
            }
            self.get_logger().info(f"goal {viewpoint['viewpoint_id']} "
                                   f"({viewpoint['x']:.3f}, {viewpoint['y']:.3f})")
            send_future = self._action.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=timeout)
            if not send_future.done() or send_future.result() is None:
                record.update(status="FAILED", message="goal not accepted in time")
                return record
            goal_handle = send_future.result()
            if not goal_handle.accepted:
                record.update(status="REJECTED", goal_status=1,
                              message="goal rejected by server")
                return record

            started = time.time()
            result_future = goal_handle.get_result_async()
            while not result_future.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                if time.time() - started > timeout:
                    cancel = goal_handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(self, cancel, timeout_sec=5.0)
                    record.update(status="TIMEOUT", message=f"exceeded {timeout:.0f}s")
                    break
            if result_future.done():
                result = result_future.result()
                status = int(result.status)
                record["goal_status"] = status
                record["status"] = _STATUS_NAMES.get(status, str(status))
                result_msg = getattr(result.result, "error_msg", "") if result.result else ""
                record["message"] = str(result_msg)
                record["duration_sec"] = round(time.time() - started, 3)
            end = self.map_pose()
            record["map_pose_after"] = end
            if end is not None:
                record["arrival_error_m"] = round(
                    math.hypot(end[0] - viewpoint["x"], end[1] - viewpoint["y"]), 4)
                record["arrival_yaw_error_rad"] = round(
                    _yaw_error(end[2], viewpoint["yaw"]), 4)
            record["max_nav_linear_mps"] = round(self.nav_max_linear, 4)
            record["max_nav_angular_rps"] = round(self.nav_max_angular, 4)
            record["max_selected_linear_mps"] = round(self.selected_max_linear, 4)
            record["max_selected_angular_rps"] = round(self.selected_max_angular, 4)
            if args.settle_sec > 0.0:
                deadline = time.time() + args.settle_sec
                while time.time() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.1)
            return record

    rclpy.init()
    node = ViewpointNavigator()
    report = {
        "scope": "v9_known_map_viewpoint_navigation_MuJoCo_NOT_PHYSICAL",
        "physical_verification": False,
        "object_detection_or_grasp": False,
        "profile_id": profile.profile_id,
        "map_id": profile.map_id,
        "viewpoint_count": len(viewpoints),
        "ready": False,
        "mode_nav2": None,
        "mode_hold": None,
        "results": [],
        "success_count": 0,
        "attempt_count": 0,
        "stopped_on_failure": False,
    }
    try:
        report["ready"] = node.wait_ready(args.ready_timeout)
        if not report["ready"]:
            report["message"] = "localization or Nav2 action server never became ready"
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
            print(json.dumps({"result": "NOT_READY", "output": str(output)}))
            return 2
        report["mode_nav2"] = node.set_mode(1, "v9 viewpoint navigation batch")
        for viewpoint in viewpoints:
            record = node.navigate(viewpoint, args.goal_timeout)
            report["results"].append(record)
            report["attempt_count"] += 1
            if record["status"] == "SUCCEEDED":
                report["success_count"] += 1
            elif args.stop_on_failure:
                report["stopped_on_failure"] = True
                break
    finally:
        report["mode_hold"] = node.set_mode(0, "v9 viewpoint navigation batch complete")
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({"result": "DONE",
                      "success": report["success_count"],
                      "attempts": report["attempt_count"],
                      "output": str(output)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
