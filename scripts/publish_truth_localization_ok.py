#!/usr/bin/env python3
"""Condition-B ``/localization_ok`` source driven by the simulator's truth TF.

This is a *new derived* helper for the isolated **condition B** experiment
(real Nav2 co-hosted with the frozen Stage-6 visual grasp).  The v9
``velocity_arbiter`` / ``cmd_vel_safety_gate`` / ``wait_for_localization_ready``
chain all gate base motion on a latched ``/localization_ok`` (``Bool``).  In
condition C that flag is owned by ICP; in condition B ICP is intentionally
*not* started (its ``map->odom`` offset is what breaks the ground-truth
``map``-frame grasp), so a substitute is required.

The substitute is deliberately minimal and **fail-closed**: it re-publishes
``True`` on ``/localization_ok`` only while a fresh ground-truth ``map->odom``
transform - published by the MuJoCo bridge when
``publish_ground_truth_tf`` is enabled - keeps arriving on ``/tf``.  Before the
first transform, and after ``freshness_sec`` without one, it publishes
``False`` (and, because the topic is latched, a late subscriber still sees the
closed state).  Thus losing the simulator/truth-TF stream stops the base, it
never silently reports a healthy localization that no longer exists.

This leaks simulator pose into the navigation gate by design: condition B is
reported *separately* and is never merged with the ICP condition C.  Every
record it feeds stays ``physical_verification=false``.
"""

from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


class TruthLocalizationOk(Node):
    """Latch ``/localization_ok`` from the freshness of the truth TF edge."""

    def __init__(self, freshness_sec: float, publish_rate_hz: float) -> None:
        super().__init__("publish_truth_localization_ok")
        self.declare_parameter("localization_topic", "/localization_ok")
        self.declare_parameter("tf_topic", "/tf")
        self.declare_parameter("truth_parent_frame", "map")
        self.declare_parameter("truth_child_frame", "odom")
        self.declare_parameter("freshness_sec", float(freshness_sec))
        self.declare_parameter("publish_rate_hz", float(publish_rate_hz))

        self.localization_topic = str(
            self.get_parameter("localization_topic").value)
        self.tf_topic = str(self.get_parameter("tf_topic").value)
        self.truth_parent = str(
            self.get_parameter("truth_parent_frame").value)
        self.truth_child = str(
            self.get_parameter("truth_child_frame").value)
        self.freshness_sec = max(
            1.0e-3, float(self.get_parameter("freshness_sec").value))
        rate = max(1.0e-3, float(self.get_parameter("publish_rate_hz").value))

        self.latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.publisher = self.create_publisher(
            Bool, self.localization_topic, self.latched)
        self.create_subscription(TFMessage, self.tf_topic, self._on_tf, 100)
        self.last_truth_wall: float | None = None
        self.last_reported: bool | None = None
        self.timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f"condition-B truth localization gate: {self.localization_topic} <- "
            f"{self.tf_topic} ({self.truth_parent}->{self.truth_child}) "
            f"freshness<={self.freshness_sec:.2f}s "
            f"(simulator pose; NOT ICP; isolated condition B)")

    def _on_tf(self, msg: TFMessage) -> None:
        seen = False
        for transform in msg.transforms:
            if (transform.header.frame_id == self.truth_parent
                    and transform.child_frame_id == self.truth_child):
                seen = True
                break
        if seen:
            self.last_truth_wall = time.monotonic()

    def _is_fresh(self, now: float) -> bool:
        return (self.last_truth_wall is not None
                and now - self.last_truth_wall <= self.freshness_sec)

    def _tick(self) -> None:
        fresh = self._is_fresh(time.monotonic())
        message = Bool()
        message.data = fresh
        self.publisher.publish(message)
        if fresh != self.last_reported:
            if fresh:
                self.get_logger().warn(
                    f"condition-B localization gate OPEN: fresh "
                    f"{self.truth_parent}->{self.truth_child} truth TF received "
                    f"(simulator pose; drive enabled)")
            else:
                self.get_logger().error(
                    f"condition-B localization gate CLOSED: no fresh "
                    f"{self.truth_parent}->{self.truth_child} truth TF within "
                    f"{self.freshness_sec:.2f}s (base latched at zero)")
            self.last_reported = fresh


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freshness-sec", type=float, default=2.0)
    parser.add_argument("--publish-rate-hz", type=float, default=2.0)
    args = parser.parse_args()
    rclpy.init()
    node = TruthLocalizationOk(args.freshness_sec, args.publish_rate_hz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
