#!/usr/bin/env python3
"""Publish one explicit map initial pose for the v9 ICP localization gate."""

import argparse

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def _quaternion_from_yaw(yaw):
    import math

    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class InitialPosePublisher(Node):
    def __init__(self, x, y, yaw):
        super().__init__("openflex_initial_pose_publisher")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", qos)
        self.message = PoseWithCovarianceStamped()
        self.message.header.frame_id = "map"
        self.message.pose.pose.position.x = float(x)
        self.message.pose.pose.position.y = float(y)
        qx, qy, qz, qw = _quaternion_from_yaw(float(yaw))
        self.message.pose.pose.orientation.x = qx
        self.message.pose.pose.orientation.y = qy
        self.message.pose.pose.orientation.z = qz
        self.message.pose.pose.orientation.w = qw
        # ICP treats non-zero x/y/yaw covariance as an explicit operator prior;
        # zero covariance is reserved for an untrusted/default pose.
        self.message.pose.covariance[0] = 0.01
        self.message.pose.covariance[7] = 0.01
        self.message.pose.covariance[35] = 0.05
        # Publish exactly once.  Repeating /initialpose while ICP is running a
        # grid alignment cancels the active worker and can prevent a candidate
        # from reaching the continuous stability gate.
        self.published = False
        self.timer = self.create_timer(0.20, self._publish)

    def _publish(self):
        # A one-shot publisher can exit before DDS discovery delivers its
        # transient-local sample to ICP. Wait for the subscriber instead of
        # repeating /initialpose while an alignment worker may be running.
        if self.publisher.get_subscription_count() < 1:
            return
        self.message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.message)
        self.published = True
        self.timer.cancel()
        # Keep the node alive until the reliable/transient-local sample has had
        # a chance to match the already-started ICP subscribers.
        self.create_timer(0.35, self._finish)

    def _finish(self):
        if self.published:
            raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--yaw", type=float, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = InitialPosePublisher(args.x, args.y, args.yaw)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
