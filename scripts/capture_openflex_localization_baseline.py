#!/usr/bin/env python3
"""Capture synchronized stationary FAST-LIO, wheel odometry, ICP and TF data."""

import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_delta(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def pose_sample(message):
    pose = message.pose.pose
    twist = message.twist.twist
    return {
        "stamp_sec": stamp_seconds(message.header.stamp),
        "frame_id": message.header.frame_id,
        "child_frame_id": message.child_frame_id,
        "x": float(pose.position.x),
        "y": float(pose.position.y),
        "z": float(pose.position.z),
        "yaw": yaw_from_quaternion(pose.orientation),
        "vx": float(twist.linear.x),
        "vy": float(twist.linear.y),
        "wz": float(twist.angular.z),
        "covariance": [float(v) for v in message.pose.covariance],
    }


class BaselineCapture(Node):
    def __init__(self):
        super().__init__("openflex_stationary_localization_capture")
        self.wheel = []
        self.lio = []
        self.quality = []
        self.localization = []
        self.tf_map_odom = []
        self.create_subscription(
            Odometry, "/swerve_drive_controller/odom", self.on_wheel, 50,
        )
        self.create_subscription(
            Odometry, "/fastlio2/lio_odom", self.on_lio, 50,
        )
        self.create_subscription(
            DiagnosticArray, "/localization_quality", self.on_quality, 20,
        )
        localization_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            Bool, "/localization_ok", self.on_localization, localization_qos,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self.capture_tf)

    def on_wheel(self, message):
        self.wheel.append(pose_sample(message))

    def on_lio(self, message):
        self.lio.append(pose_sample(message))

    def on_quality(self, message):
        for status in message.status:
            if status.name == "icp_registration":
                self.quality.append({
                    "stamp_sec": stamp_seconds(message.header.stamp),
                    "level": int.from_bytes(status.level, byteorder="little"),
                    "message": status.message,
                    "values": {item.key: item.value for item in status.values},
                })

    def on_localization(self, message):
        self.localization.append({
            "stamp_sec": stamp_seconds(self.get_clock().now().to_msg()),
            "healthy": bool(message.data),
        })

    def capture_tf(self):
        try:
            transform = self.tf_buffer.lookup_transform("map", "odom", rclpy.time.Time())
        except Exception:
            return
        tf = transform.transform
        self.tf_map_odom.append({
            "stamp_sec": stamp_seconds(transform.header.stamp),
            "x": float(tf.translation.x),
            "y": float(tf.translation.y),
            "z": float(tf.translation.z),
            "yaw": yaw_from_quaternion(tf.rotation),
        })


def span(values):
    return max(values) - min(values) if values else None


def drift_metrics(samples):
    if not samples:
        return {"samples": 0}
    first, last = samples[0], samples[-1]
    return {
        "samples": len(samples),
        "stamp_start_sec": first["stamp_sec"],
        "stamp_end_sec": last["stamp_sec"],
        "span_x_m": span([sample["x"] for sample in samples]),
        "span_y_m": span([sample["y"] for sample in samples]),
        "span_z_m": span([sample["z"] for sample in samples]),
        "span_yaw_rad": span([sample["yaw"] for sample in samples]),
        "delta_x_m": last["x"] - first["x"],
        "delta_y_m": last["y"] - first["y"],
        "delta_yaw_rad": angle_delta(last["yaw"], first["yaw"]),
        "max_abs_vx_mps": max((abs(sample["vx"]) for sample in samples if "vx" in sample), default=None),
        "max_abs_vy_mps": max((abs(sample["vy"]) for sample in samples if "vy" in sample), default=None),
        "max_abs_wz_rps": max((abs(sample["wz"]) for sample in samples if "wz" in sample), default=None),
    }


def synchronized_delta_metrics(wheel, lio, tolerance_sec=0.15):
    if not wheel or not lio:
        return {"pairs": 0, "tolerance_sec": tolerance_sec}
    pairs = []
    for wheel_sample in wheel:
        lio_sample = min(lio, key=lambda sample: abs(sample["stamp_sec"] - wheel_sample["stamp_sec"]))
        stamp_error = abs(lio_sample["stamp_sec"] - wheel_sample["stamp_sec"])
        if stamp_error <= tolerance_sec:
            pairs.append((wheel_sample, lio_sample, stamp_error))
    if not pairs:
        return {"pairs": 0, "tolerance_sec": tolerance_sec}
    wheel0, lio0 = pairs[0][0], pairs[0][1]
    position_errors = []
    yaw_errors = []
    for w, l, _ in pairs:
        wheel_dx, wheel_dy = w["x"] - wheel0["x"], w["y"] - wheel0["y"]
        lio_dx, lio_dy = l["x"] - lio0["x"], l["y"] - lio0["y"]
        position_errors.append(math.hypot(lio_dx - wheel_dx, lio_dy - wheel_dy))
        yaw_errors.append(angle_delta(
            angle_delta(l["yaw"], lio0["yaw"]),
            angle_delta(w["yaw"], wheel0["yaw"])))
    return {
        "pairs": len(pairs),
        "tolerance_sec": tolerance_sec,
        "max_stamp_error_sec": max(pair[2] for pair in pairs),
        "relative_position_error_max_m": max(position_errors),
        "relative_position_error_rmse_m": math.sqrt(
            sum(value * value for value in position_errors) / len(position_errors)),
        "relative_yaw_error_max_rad": max(abs(value) for value in yaw_errors),
    }


def run(args):
    rclpy.init()
    node = BaselineCapture()
    started = time.monotonic()
    try:
        deadline = started + args.seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        rclpy.shutdown()

    duration = time.monotonic() - started
    report = {
        "scope": "v9_stationary_localization_baseline_MuJoCo_NOT_PHYSICAL",
        "physical_verification": False,
        "commanded_motion": False,
        "duration_wall_sec": duration,
        "wheel_odometry": drift_metrics(node.wheel),
        "fastlio_odometry": drift_metrics(node.lio),
        "synchronized_wheel_lio": synchronized_delta_metrics(node.wheel, node.lio),
        "map_to_odom_tf": drift_metrics(node.tf_map_odom),
        "localization_healthy_samples": sum(1 for item in node.localization if item["healthy"]),
        "localization_samples": len(node.localization),
        "icp_quality_samples": len(node.quality),
        "icp_quality_first": node.quality[0] if node.quality else None,
        "icp_quality_last": node.quality[-1] if node.quality else None,
        "localization_first": node.localization[0] if node.localization else None,
        "localization_last": node.localization[-1] if node.localization else None,
    }
    output = Path(args.output).expanduser() if args.output else Path(
        "/tmp/openflex_v9_stationary_localization.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "output": str(output),
        "duration_wall_sec": round(duration, 2),
        "wheel_odometry": report["wheel_odometry"],
        "fastlio_odometry": report["fastlio_odometry"],
        "synchronized_wheel_lio": report["synchronized_wheel_lio"],
        "map_to_odom_tf": report["map_to_odom_tf"],
        "localization_healthy_samples": report["localization_healthy_samples"],
        "localization_samples": report["localization_samples"],
        "icp_quality_samples": report["icp_quality_samples"],
    }, indent=2))
    node.destroy_node()
    if not node.wheel or not node.lio:
        return 1
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--output", default="")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0.0:
        parser.error("--seconds must be finite and positive")
    raise SystemExit(run(args))


if __name__ == "__main__":
    main()
