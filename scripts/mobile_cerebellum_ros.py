"""ROS wrapper for the mobile-cerebellum contract (P1/P3).

The pure contract lives in :mod:`mobile_cerebellum`; this module only wires it
to the existing ``/navigate_to_pose`` action, the odometry/diagnostic topics and
the base ``cmd_vel`` topic.  It deliberately does **not** own the arm and does
not plan manipulation: the cerebellum moves the base and reports a named
terminal state, then the task layer decides whether to manipulate.

Usage (from a probe, with the node *not* already spinning in an executor)::

    cerebellum = MobileCerebellum(self)
    plan = cerebellum.task_base_plan('/path/to/p0/run', 'pickup')
    clamps = mc.clamps_for_task(plan)
    result = cerebellum.navigate_to_task_pose(
        plan['base_xyyaw'], timeout_sec=60.0, **clamps)

If the caller already runs a multi-threaded executor, pass ``spin=None`` and the
wrapper will use non-blocking polls (it will still wait on the action future via
a zero-timeout spin loop).
"""

from __future__ import annotations

import math
import time
from typing import Callable, Mapping, Sequence

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

import mobile_cerebellum as mc


class MobileCerebellum:
    def __init__(self, node: Node, action_name: str = "/navigate_to_pose",
                 odometry_topic: str = "/swerve_drive_controller/odom",
                 command_topic: str = "/thesis/nav_cmd_vel",
                 diagnostic_topic: str = "/thesis_sim/diagnostic_state",
                 spin: Callable[[float], None] | None = None) -> None:
        self.node = node
        self.nav = ActionClient(node, NavigateToPose, action_name)
        self.samples: dict[str, tuple] = {}
        self.spin = spin or self._default_spin
        node.create_subscription(Odometry, odometry_topic, self._on_odometry, 20)
        node.create_subscription(String, diagnostic_topic, self._on_diagnostic, 10)
        self.command = node.create_publisher(Twist, command_topic, 10)

    # -- plumbing -----------------------------------------------------------
    def _default_spin(self, timeout: float) -> None:
        rclpy.spin_once(self.node, timeout_sec=max(0.0, timeout))

    def _on_odometry(self, message: Odometry) -> None:
        self.samples["odometry"] = (message, time.monotonic())

    def _on_diagnostic(self, message: String) -> None:
        self.samples["diagnostic"] = (message, time.monotonic())

    def _sample(self, name: str, max_age: float = 1.0):
        entry = self.samples.get(name)
        if entry is None:
            return None
        message, received = entry
        if time.monotonic() - received > max_age:
            return None
        return message

    @staticmethod
    def _yaw(orientation) -> float:
        return math.atan2(2.0 * (orientation.w * orientation.z
                                 + orientation.x * orientation.y),
                          1.0 - 2.0 * (orientation.y * orientation.y
                                       + orientation.z * orientation.z))

    def measured_pose(self, max_age: float = 1.0):
        message = self._sample("odometry", max_age)
        if message is None:
            return None
        pose = message.pose.pose
        return [float(pose.position.x), float(pose.position.y),
                float(self._yaw(pose.orientation))]

    def diagnostic(self, max_age: float = 1.0):
        message = self._sample("diagnostic", max_age)
        if message is None:
            return None
        try:
            import json

            return json.loads(message.data)
        except (TypeError, ValueError):
            return None

    # -- actions ------------------------------------------------------------
    def stop(self, settle_sec: float = 1.5) -> dict:
        """Publish zero velocity and confirm the base has actually stopped."""
        deadline = time.monotonic() + max(0.2, settle_sec)
        stopped = False
        while time.monotonic() < deadline:
            self.command.publish(Twist())
            self.spin(0.1)
            message = self._sample("odometry", 1.0)
            if message is not None:
                twist = message.twist.twist
                if math.hypot(twist.linear.x, twist.linear.y) <= 0.01 \
                        and abs(twist.angular.z) <= 0.02:
                    stopped = True
                    break
        self.command.publish(Twist())
        return {"outcome": mc.OUTCOME_STOPPED if stopped else mc.OUTCOME_TIMEOUT,
                "ok": stopped, "stopped": stopped}

    def _send_goal(self, target_xyyaw: Sequence[float], timeout_sec: float) -> dict:
        x, y, yaw = mc.validate_xyyaw(target_xyyaw)
        if not self.nav.wait_for_server(timeout_sec=5.0):
            return {"ok": False, "outcome": mc.OUTCOME_NO_SERVER,
                    "status": None, "detail": "navigate_to_pose server unavailable"}
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        send_future = self.nav.send_goal_async(goal)
        deadline = time.monotonic() + 10.0
        while not send_future.done() and time.monotonic() < deadline:
            self.spin(0.05)
        if not send_future.done():
            return {"ok": False, "outcome": mc.OUTCOME_TIMEOUT, "status": None,
                    "detail": "goal acceptance timed out"}
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return {"ok": False, "outcome": mc.OUTCOME_REJECTED, "status": None,
                    "detail": "goal rejected"}

        result_future = handle.get_result_async()
        deadline = time.monotonic() + float(timeout_sec)
        canceled = False
        while not result_future.done():
            if time.monotonic() >= deadline:
                if not canceled:
                    handle.cancel_goal_async()
                    canceled = True
                if time.monotonic() >= deadline + 5.0:
                    return {"ok": False, "outcome": mc.OUTCOME_TIMEOUT,
                            "status": None, "detail": "goal timeout"}
            self.spin(0.05)
        wrapper = result_future.result()
        status = int(wrapper.status) if wrapper is not None else None
        return {"ok": status == GoalStatus.STATUS_SUCCEEDED,
                "outcome": mc.NAVIGATION_STATUS_MAP.get(status, mc.OUTCOME_ABORTED),
                "status": status,
                "detail": None}

    def _health(self, allow_attached: bool) -> dict | None:
        diagnostic = self.diagnostic(1.0)
        if diagnostic is None:
            return None
        attached = diagnostic.get("attached_arm")
        if diagnostic.get("safety_stop") is not None:
            return {"outcome": mc.OUTCOME_SAFETY_STOP, "detail": "safety_stop active"}
        if attached is not None and not allow_attached:
            return {"outcome": mc.OUTCOME_RETENTION_LOST,
                    "detail": f"unexpected attached_arm={attached}"}
        return None

    def navigate_to_task_pose(self, target_xyyaw: Sequence[float],
                              timeout_sec: float = 60.0,
                              xy_tolerance_m: float = 0.02,
                              yaw_tolerance_rad: float = 0.03,
                              stop_first: bool = True,
                              allow_attached: bool = False,
                              confirm_window: bool = True) -> dict:
        """Navigate, then confirm the *measured* pose is inside the task window."""
        target = mc.validate_xyyaw(target_xyyaw)
        started = time.monotonic()
        report = {
            "ok": False, "outcome": None, "target_xyyaw": list(target),
            "tolerance": {"xy_tolerance_m": xy_tolerance_m,
                          "yaw_tolerance_rad": yaw_tolerance_rad},
            "measured_xyyaw": None, "error": None, "action_status": None,
            "stopped_before": None, "detail": None, "attempts": [],
            "elapsed_sec": None, "named_failures": [],
        }
        health = self._health(allow_attached)
        if health is not None:
            report.update(ok=False, outcome=health["outcome"], detail=health["detail"])
            report["named_failures"].append(health["outcome"])
            report["elapsed_sec"] = round(time.monotonic() - started, 3)
            return report
        if stop_first:
            stop = self.stop()
            report["stopped_before"] = stop
            if not stop["ok"]:
                report.update(ok=False, outcome=mc.OUTCOME_TIMEOUT,
                              detail="base did not stop before navigation")
                report["named_failures"].append("base_not_stopped")
                report["elapsed_sec"] = round(time.monotonic() - started, 3)
                return report
        action = self._send_goal(target, timeout_sec)
        report["action_status"] = action.get("status")
        report["attempts"].append(action)
        if not action["ok"]:
            report.update(ok=False, outcome=action["outcome"],
                          detail=action.get("detail"))
            report["named_failures"].append(action["outcome"])
            report["elapsed_sec"] = round(time.monotonic() - started, 3)
            return report

        settle = self.stop()
        report["stopped_after"] = settle
        samples = []
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            self.spin(0.05)
            pose = self.measured_pose(0.5)
            if pose is not None:
                samples.append(pose)
        measured = (mc.relocalize(samples)["pose_xyyaw"] if samples
                    else self.measured_pose(1.0))
        report["measured_xyyaw"] = measured
        if measured is None:
            report.update(ok=False, outcome=mc.OUTCOME_TIMEOUT,
                          detail="no odometry after arrival")
            report["named_failures"].append("no_odometry_after_arrival")
            report["elapsed_sec"] = round(time.monotonic() - started, 3)
            return report
        error = mc.pose_error(measured, target)
        report["error"] = error
        report["relocalization"] = mc.relocalize(samples) if samples else None
        classification = mc.classify_navigation(status=4, error=error,
                                                xy_tolerance_m=xy_tolerance_m,
                                                yaw_tolerance_rad=yaw_tolerance_rad)
        report["outcome"] = classification["outcome"]
        report["detail"] = classification["detail"]
        report["ok"] = bool(classification["inside_task_window"] or not confirm_window)
        if not report["ok"]:
            report["named_failures"].append(classification["outcome"])
        report["elapsed_sec"] = round(time.monotonic() - started, 3)
        return report

    def adjust_base(self, dx: float, dy: float, dyaw: float,
                    timeout_sec: float = 30.0,
                    xy_tolerance_m: float = 0.01,
                    yaw_tolerance_rad: float = 0.01,
                    max_xy_m: float = mc.MAX_ADJUST_XY_M,
                    max_yaw_rad: float = mc.MAX_ADJUST_YAW_RAD) -> dict:
        """Bounded body-frame nudge, then a fresh arrival confirmation."""
        current = self.measured_pose(1.0)
        if current is None:
            return {"ok": False, "outcome": mc.OUTCOME_ADJUST_REJECTED,
                    "detail": "no measured base pose"}
        plan = mc.compose_adjust(current, dx, dy, dyaw,
                                 max_xy_m=max_xy_m, max_yaw_rad=max_yaw_rad)
        if plan["clamped"]:
            # keep the clamped target, but say so explicitly
            pass
        result = self.navigate_to_task_pose(
            plan["target_xyyaw"], timeout_sec=timeout_sec,
            xy_tolerance_m=xy_tolerance_m, yaw_tolerance_rad=yaw_tolerance_rad)
        result["adjust_plan"] = plan
        result["adjust_clamped"] = plan["clamped"]
        if plan["clamped"]:
            result["named_failures"].append("adjust_clamped_to_audited_bound")
        return result

    def dock_to_shelf(self, approach_xyyaw: Sequence[float],
                      timeout_sec: float = 120.0,
                      xy_tolerance_m: float = 0.02,
                      yaw_tolerance_rad: float = 0.03,
                      retries: int = 1) -> dict:
        """Approach a shelf station tightly, with a bounded corrective retry.

        The first arrival is checked against the task window; if it is outside,
        a single P3 recovery nudge is attempted and the residual is reported.
        """
        result = self.navigate_to_task_pose(
            approach_xyyaw, timeout_sec=timeout_sec,
            xy_tolerance_m=xy_tolerance_m, yaw_tolerance_rad=yaw_tolerance_rad)
        result["dock"] = True
        result["recovery"] = None
        if result["ok"] or result.get("error") is None or retries <= 0:
            return result
        recovery = mc.plan_recovery(result["error"], xy_tolerance_m,
                                    yaw_tolerance_rad, max_steps=retries)
        if not recovery["steps"]:
            return result
        nudge = self.adjust_base(
            recovery["steps"][0]["dx_m"], recovery["steps"][0]["dy_m"],
            recovery["steps"][0]["dyaw_rad"], timeout_sec=timeout_sec,
            xy_tolerance_m=xy_tolerance_m, yaw_tolerance_rad=yaw_tolerance_rad)
        result["recovery"] = {"plan": recovery, "result": nudge}
        result["ok"] = bool(nudge.get("ok"))
        result["outcome"] = nudge.get("outcome")
        result["measured_xyyaw"] = nudge.get("measured_xyyaw", result.get("measured_xyyaw"))
        if nudge.get("error") is not None:
            result["error"] = nudge["error"]
        return result

    def retreat(self, distance_m: float = 0.10, timeout_sec: float = 30.0) -> dict:
        """Back off along the current heading by ``distance_m`` (bounded)."""
        if distance_m <= 0:
            raise ValueError("retreat distance must be positive")
        result = self.adjust_base(-abs(distance_m), 0.0, 0.0,
                                  timeout_sec=timeout_sec)
        result["retreat"] = True
        result["retreat_distance_m"] = abs(distance_m)
        return result

    # -- task base plan -----------------------------------------------------
    @staticmethod
    def task_base_plan(feasibility_dir, task: str) -> dict:
        return mc.load_task_base_plan(feasibility_dir, task)