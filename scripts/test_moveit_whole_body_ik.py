#!/usr/bin/env python3
"""Read-only whole-body IK smoke test for the running MoveIt instance."""

from copy import deepcopy
import sys
import time

from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetPositionIK
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener


class WholeBodyIKSmokeTest(Node):
    def __init__(self) -> None:
        super().__init__("moveit_whole_body_ik_smoke_test")
        self.latest_joint_state = None
        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 20)
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_joint_state(self, message: JointState) -> None:
        self.latest_joint_state = message

    def wait_until_ready(self, timeout_sec: float = 30.0) -> None:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (
                self.latest_joint_state is not None
                and self.ik_client.service_is_ready()
                and self.tf_buffer.can_transform(
                    "base_link", "openarmx_right_hand", rclpy.time.Time()
                )
            ):
                return
        raise RuntimeError("MoveIt, joint state, or hand TF did not become ready")

    def run(self) -> None:
        transform = self.tf_buffer.lookup_transform(
            "base_link", "openarmx_right_hand", rclpy.time.Time()
        )
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "base_link"
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = deepcopy(transform.transform.rotation)

        state = RobotState()
        state.joint_state = deepcopy(self.latest_joint_state)
        state.is_diff = False
        request = GetPositionIK.Request()
        request.ik_request.group_name = "right_whole_body"
        request.ik_request.ik_link_name = "openarmx_right_hand"
        request.ik_request.pose_stamped = pose
        request.ik_request.robot_state = state
        request.ik_request.avoid_collisions = False
        request.ik_request.timeout.sec = 2
        started = time.monotonic()
        future = self.ik_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        elapsed_ms = (time.monotonic() - started) * 1000.0
        response = future.result()
        if response is None:
            raise RuntimeError("/compute_ik returned no response")
        success = response.error_code.val == MoveItErrorCodes.SUCCESS
        names = set(response.solution.joint_state.name)
        expected = {
            "base_planar_joint/x",
            "base_planar_joint/y",
            "base_planar_joint/theta",
            "lift_joint",
            *(f"openarmx_right_joint{i}" for i in range(1, 8)),
        }
        variables = len(names & expected)
        print(
            "whole_body_compute_ik",
            f"success={success}",
            f"error={response.error_code.val}",
            "group_dof=11",
            f"returned_physical_variables={variables}",
            f"solution_names={len(response.solution.joint_state.name)}",
            f"elapsed_ms={elapsed_ms:.3f}",
        )
        if not success:
            raise RuntimeError(f"whole-body IK failed with error {response.error_code.val}")
        # MoveIt serializes only physical joint variables in RobotState; the
        # planar virtual joint contributes x/y/theta to the 11-DOF plugin group
        # but is intentionally absent from this response message.
        if variables != 8:
            raise RuntimeError(
                f"whole-body IK returned {variables}/8 expected physical variables; "
                f"names={response.solution.joint_state.name}"
            )


def main() -> int:
    rclpy.init()
    node = WholeBodyIKSmokeTest()
    try:
        node.wait_until_ready()
        node.run()
        print("moveit_whole_body_ik_smoke_test_ok")
        return 0
    except (RuntimeError, TransformException) as error:
        print(f"moveit_whole_body_ik_smoke_test_failed: {error}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
