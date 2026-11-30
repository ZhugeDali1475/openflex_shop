#!/usr/bin/env python3
"""Drive a bounded MuJoCo base path for sensor-only map collection.

The action controller follows odom-frame waypoints through the simulator's
normal velocity arbiter.  The map itself is built only from simulated LiDAR,
IMU, FAST-LIO2 and PGO outputs; this script never subscribes to or writes a
MuJoCo object pose.  It stops and returns the arbiter to HOLD on every exit.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

from openflex_thesis_msgs.srv import SetControlMode

ROOT = Path(__file__).resolve().parents[1]
NAV2, HOLD = 1, 0


def quaternion_z_w(yaw: float):
    return math.sin(float(yaw) / 2.0), math.cos(float(yaw) / 2.0)


class MappingDriver(Node):
    def __init__(self):
        super().__init__("openflex_mujoco_mapping_driver")
        self.navigation = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.mode = self.create_client(SetControlMode, "/thesis/set_control_mode")
        self.lio = None
        self.wheel = None
        self.pgo_clouds = 0
        self.create_subscription(Odometry, "/fastlio2/lio_odom", self._on_lio, 20)
        self.create_subscription(Odometry, "/swerve_drive_controller/odom", self._on_wheel, 20)
        from sensor_msgs.msg import PointCloud2
        self.create_subscription(PointCloud2, "/pgo/global_cloud", self._on_cloud, 5)

    def _on_lio(self, message):
        self.lio = message

    def _on_wheel(self, message):
        self.wheel = message

    def _on_cloud(self, _message):
        self.pgo_clouds += 1

    @staticmethod
    def _pose(message):
        if message is None:
            return None
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        return [
            round(float(message.pose.pose.position.x), 6),
            round(float(message.pose.pose.position.y), 6),
            round(float(yaw), 6),
        ]

    def spin_until(self, predicate, timeout: float, detail: str):
        deadline = time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return
        raise RuntimeError(detail)

    def set_mode(self, mode: int, timeout: float = 5.0):
        self.spin_until(lambda: self.mode.service_is_ready(), timeout,
                        "control mode service unavailable")
        request = SetControlMode.Request()
        request.requested_mode = int(mode)
        request.requester = "openflex_mujoco_mapping_driver"
        request.reason = "bounded sensor-only map collection"
        future = self.mode.call_async(request)
        self.spin_until(lambda: future.done(), timeout, "control mode request timed out")
        response = future.result()
        if response is None or not response.accepted:
            raise RuntimeError(f"control mode {mode} rejected: {getattr(response, 'message', '')}")

    def navigate(self, x: float, y: float, yaw: float, timeout: float):
        self.spin_until(lambda: self.navigation.server_is_ready(), 10.0,
                        "sim navigation action unavailable")
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "odom"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = quaternion_z_w(yaw)
        future = self.navigation.send_goal_async(goal)
        self.spin_until(lambda: future.done(), 10.0, "navigation goal submission timed out")
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f"mapping waypoint rejected: ({x}, {y}, {yaw})")
        result_future = handle.get_result_async()
        deadline = time.monotonic() + float(timeout)
        while not result_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not result_future.done():
            cancel = handle.cancel_goal_async()
            self.spin_until(lambda: cancel.done(), 3.0, "navigation cancel timed out")
            raise TimeoutError(f"mapping waypoint timed out: ({x}, {y}, {yaw})")
        result = result_future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"mapping waypoint failed with status {getattr(result, 'status', None)}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--waypoint-timeout", type=float, default=90.0)
    parser.add_argument("--startup-timeout", type=float, default=45.0)
    parser.add_argument(
        "--waypoints-json",
        type=Path,
        help="optional JSON file containing [[x, y, yaw], ...] odom waypoints",
    )
    arguments = parser.parse_args(argv)
    # The audited runtime fixture has two shelves centred at x=+/-1.1, y=1.18
    # and two delivery counters at y=3.6.  The painted divider at y=0 is
    # collision-enabled in this fixture, so the short scan stays in the upper
    # half and crosses the full width above both shelves.
    fixed_yaw = -math.pi / 2.0
    default_waypoints = (
        (0.00, 2.80, fixed_yaw),
        (-2.00, 2.80, fixed_yaw),
        (2.00, 2.80, fixed_yaw),
        (0.00, 2.80, fixed_yaw),
        (0.00, 3.60, fixed_yaw),
    )
    waypoints = default_waypoints
    if arguments.waypoints_json is not None:
        try:
            loaded = json.loads(arguments.waypoints_json.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as error:
            raise ValueError(f"invalid --waypoints-json: {error}") from error
        if not isinstance(loaded, list) or not loaded:
            raise ValueError("--waypoints-json must contain a non-empty list")
        waypoints = tuple(tuple(float(value) for value in point) for point in loaded)
        if any(len(point) != 3 or not all(math.isfinite(value) for value in point)
               for point in waypoints):
            raise ValueError("each mapping waypoint must be [finite x, y, yaw]")
    rclpy.init(args=argv)
    node = MappingDriver()
    report = {
        "scope": "mujoco_sensor_only_map_collection_NOT_PHYSICAL",
        "ground_truth_pose_used_for_mapping": False,
        "oracle_used": False,
        "arm_lift_gripper_commanded": False,
        "waypoints_odom": [list(point) for point in waypoints],
        "completed_waypoints": 0,
        "pgo_global_cloud_messages": 0,
        "telemetry_waypoints": [],
        "result": "FAIL",
    }
    try:
        node.spin_until(lambda: node.lio is not None, arguments.startup_timeout,
                        "FAST-LIO2 odometry did not become available")
        node.set_mode(NAV2)
        for waypoint in waypoints:
            node.navigate(*waypoint, timeout=arguments.waypoint_timeout)
            report["completed_waypoints"] += 1
            report["telemetry_waypoints"].append({
                "target_odom": list(waypoint),
                "wheel_odom": node._pose(node.wheel),
                "lio_odom": node._pose(node.lio),
            })
        node.set_mode(HOLD)
        node.spin_until(lambda: node.pgo_clouds > 0, 20.0,
                        "PGO did not publish a global cloud after motion")
        report["pgo_global_cloud_messages"] = node.pgo_clouds
        report["result"] = "PASS"
    except Exception as error:
        report["error"] = f"{type(error).__name__}: {error}"
        try:
            node.set_mode(HOLD)
        except Exception as stop_error:
            report["stop_error"] = str(stop_error)
    finally:
        report["pgo_global_cloud_messages"] = node.pgo_clouds
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                                    encoding="utf-8")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

