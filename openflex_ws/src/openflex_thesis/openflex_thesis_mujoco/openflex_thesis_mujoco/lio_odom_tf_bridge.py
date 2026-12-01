"""Estimator-only FAST-LIO odometry TF bridge.

The simulator starts FAST-LIO with its own sensor-origin odometry frame. That
frame has the same incremental motion as wheel odometry, but its initial
translation can differ by the LiDAR/IMU initialization offset. The v9 launch
anchors the first LIO sample to the first wheel sample before publishing
``odom -> base_link``; later estimator-relative motion is preserved.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class LioOdomTfBridge(Node):
    def __init__(self):
        super().__init__("lio_odom_tf_bridge")
        self.declare_parameter("odom_topic", "/fastlio2/lio_odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("wheel_odom_topic", "/swerve_drive_controller/odom")
        self.declare_parameter("align_to_wheel_odom", False)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.align_to_wheel_odom = bool(self.get_parameter("align_to_wheel_odom").value)
        # Which source owns the continuous odom->base_link frame.  "lio" keeps
        # the estimator odometry (wheel-anchored).  "wheel" makes the accurate
        # chassis wheel odometry authoritative for the local frame; FAST-LIO
        # still supplies /fastlio2/body_cloud (published in base_link, i.e.
        # robot-relative) and the global correction comes from ICP's map->odom.
        # This removes the estimator's weakly-observable forward drift from
        # Nav2's odom frame entirely.
        self.declare_parameter("odom_source", "lio")
        self.odom_source = str(self.get_parameter("odom_source").value)
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value), self.on_odom, 20)
        self.wheel_subscription = self.create_subscription(
            Odometry, str(self.get_parameter("wheel_odom_topic").value),
            self.on_wheel_odom, 20)
        self.latest_wheel_pose = None
        self.lio_anchor = None
        self.wheel_anchor = None

    @staticmethod
    def _yaw(quaternion):
        return math.atan2(
            2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
        )

    @staticmethod
    def _wrap(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def on_wheel_odom(self, msg):
        if msg.header.frame_id != self.odom_frame or msg.child_frame_id != self.base_frame:
            return
        self.latest_wheel_pose = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            self._yaw(msg.pose.pose.orientation),
        )
        if self.odom_source == "wheel":
            self._broadcast(self.latest_wheel_pose, msg.header)

    def _broadcast(self, pose, header):
        x, y, yaw = pose
        tf = TransformStamped()
        tf.header = header
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        # The simulated navigation base is planar. Raw estimator z/roll/pitch
        # initialization belongs to estimator state, not the Nav2 footprint.
        tf.transform.translation.z = 0.0
        tf.transform.rotation.z = math.sin(yaw / 2.0)
        tf.transform.rotation.w = math.cos(yaw / 2.0)
        self.broadcaster.sendTransform(tf)

    def _aligned_pose(self, msg):
        lio_pose = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            self._yaw(msg.pose.pose.orientation),
        )
        if not self.align_to_wheel_odom:
            return lio_pose
        if self.lio_anchor is None:
            if self.latest_wheel_pose is None:
                return None
            self.lio_anchor = lio_pose
            self.wheel_anchor = self.latest_wheel_pose
            self.get_logger().info(
                "Anchoring FAST-LIO odometry to wheel odometry at "
                f"x={self.wheel_anchor[0]:.3f} "
                f"y={self.wheel_anchor[1]:.3f} "
                f"yaw={math.degrees(self.wheel_anchor[2]):.1f}deg"
            )
        ax, ay, ayaw = self.lio_anchor
        wx, wy, wyaw = self.wheel_anchor
        dx_world = lio_pose[0] - ax
        dy_world = lio_pose[1] - ay
        c_lio, s_lio = math.cos(ayaw), math.sin(ayaw)
        dx = c_lio * dx_world + s_lio * dy_world
        dy = -s_lio * dx_world + c_lio * dy_world
        c_wheel, s_wheel = math.cos(wyaw), math.sin(wyaw)
        return (
            wx + c_wheel * dx - s_wheel * dy,
            wy + s_wheel * dx + c_wheel * dy,
            self._wrap(wyaw + self._wrap(lio_pose[2] - ayaw)),
        )

    def on_odom(self, msg):
        if msg.header.frame_id != self.odom_frame:
            self.get_logger().warning(
                f"rejecting odometry frame {msg.header.frame_id!r}; expected {self.odom_frame!r}")
            return
        if msg.child_frame_id != self.base_frame:
            self.get_logger().warning(
                f"rejecting odometry child {msg.child_frame_id!r}; expected {self.base_frame!r}")
            return
        if self.odom_source == "wheel":
            # odom->base_link is owned by the wheel odometry callback; the
            # estimator only contributes the robot-relative body cloud (and,
            # optionally, the yaw-jump diagnostic consumed by ICP).
            return
        pose = self._aligned_pose(msg)
        if pose is None:
            return
        self._broadcast(pose, msg.header)


def main():
    rclpy.init()
    node = LioOdomTfBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
