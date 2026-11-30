#!/usr/bin/env python3
"""Capture the deterministic nominal MuJoCo reset as a frozen L1 RobotState."""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


class Capture(Node):
    def __init__(self) -> None:
        super().__init__("capture_l1_initial_state")
        self.joint_state: JointState | None = None
        self.odom: Odometry | None = None
        self.create_subscription(JointState, "/joint_states", self._joint, 20)
        self.create_subscription(Odometry, "/swerve_drive_controller/odom", self._odom, 20)
        self.reset = self.create_client(Trigger, "/thesis_sim/reset_nominal")

    def _joint(self, message: JointState) -> None:
        self.joint_state = message

    def _odom(self, message: Odometry) -> None:
        self.odom = message

    def wait_for(self, predicate, timeout: float, label: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return
        raise TimeoutError(label)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=20.0)
    args = parser.parse_args()

    rclpy.init()
    node = Capture()
    try:
        node.wait_for(lambda: node.reset.service_is_ready(), args.timeout, "reset service unavailable")
        node.wait_for(lambda: node.joint_state is not None and node.odom is not None,
                      args.timeout, "initial state topics unavailable")
        future = node.reset.call_async(Trigger.Request())
        node.wait_for(lambda: future.done(), args.timeout, "nominal reset timed out")
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f"nominal reset rejected: {getattr(response, 'message', '')}")
        node.wait_for(lambda: node.joint_state is not None and node.odom is not None,
                      args.timeout, "state not published after reset")
        # Position actuators need a short settling interval after reset.  Do
        # not freeze the first transient joint sample as an experiment state.
        stable_samples = 0
        deadline = time.monotonic() + min(args.timeout, 12.0)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.joint_state is None:
                continue
            velocities = [abs(float(value)) for value in node.joint_state.velocity]
            if velocities and max(velocities) <= 0.005:
                stable_samples += 1
                if stable_samples >= 5:
                    break
            else:
                stable_samples = 0
        if stable_samples < 5:
            raise TimeoutError("nominal reset did not settle all joint velocities")
        joints = node.joint_state
        odom = node.odom
        assert joints is not None and odom is not None
        positions = {name: float(value) for name, value in zip(joints.name, joints.position)}
        velocities = {name: float(value) for name, value in zip(joints.name, joints.velocity)}
        state = {
            "frame_id": "odom",
            "base_planar_joint": {
                "frame_id": "odom",
                "xy_yaw": [float(odom.pose.pose.position.x), float(odom.pose.pose.position.y),
                           0.0],
            },
            "joint_positions": positions,
            "joint_velocities": velocities,
            "velocities_all_zero": all(abs(value) <= 0.005 for value in velocities.values()),
            "reset_service": "/thesis_sim/reset_nominal",
            "reset_response": response.message,
            "captured_at_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        }
        encoded = json.dumps(state, ensure_ascii=False, sort_keys=True, indent=2) + "\n"
        state["state_sha256"] = hashlib.sha256(encoded.encode("utf-8")).hexdigest()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(state, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
                               encoding="utf-8")
        print(json.dumps({"result": "PASS", "joint_count": len(positions),
                          "velocities_all_zero": state["velocities_all_zero"],
                          "state_sha256": state["state_sha256"]}, ensure_ascii=False))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
