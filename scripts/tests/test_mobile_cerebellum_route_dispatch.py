"""Dispatch tests for ``MobileCerebellum.navigate_route``.

These tests do not need a running graph: the wrapper's ROS surface is replaced by
recording stubs so the only thing under test is *which goals get sent, in which
order, and with which per-leg flags*.  That is exactly where a slicing mistake is
invisible to a pure-geometry test: the route planner can be perfect while the
wrapper drops its first waypoint.
"""

import math
from pathlib import Path
import sys
import types

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

pytest.importorskip("rclpy", reason="navigate_route lives in the ROS wrapper")

import mobile_cerebellum_ros as mcros  # noqa: E402


class _Recorder:
    """Stand-in for ``MobileCerebellum`` that records every leg it is asked to drive."""

    def __init__(self, health=None):
        self.targets = []
        self.flags = []
        self.modes = []
        self.hold_calls = 0
        self._health_result = health

    # --- stubbed ROS surface -------------------------------------------------
    def _health(self, allow_attached):
        return self._health_result

    def control_mode(self, max_age=1.0):
        return {"mode": mcros.MODE_NAV2}

    def set_mode(self, mode, reason, timeout_sec=8.0):
        self.modes.append((mode, reason))
        return {"accepted": True, "mode": mode, "message": "ok"}

    def hold(self, reason="release", timeout_sec=5.0):
        self.hold_calls += 1
        return {"ok": True, "accepted": True}

    def _navigate_impl(self, target_xyyaw, timeout_sec=60.0, xy_tolerance_m=0.02,
                       yaw_tolerance_rad=0.03, stop_first=True,
                       allow_attached=False, confirm_window=True,
                       acquire_control=True):
        self.targets.append(list(target_xyyaw))
        self.flags.append({"confirm_window": confirm_window,
                           "acquire_control": acquire_control,
                           "timeout_sec": timeout_sec})
        return {"ok": True, "outcome": mcros.mc.OUTCOME_ARRIVED,
                "detail": None, "measured_xyyaw": list(target_xyyaw),
                "error": {"distance_m": 0.0}, "relocalization": None,
                "named_failures": []}


def _bind(recorder):
    """Attach the recorder's bound methods to an uninitialised wrapper instance.

    ``getattr(recorder, name)`` is already bound to ``recorder``, so it is copied
    onto the instance as-is: wrapping it again with ``types.MethodType`` would
    bind ``self`` twice and turn every call into an arity error.
    """
    wrapper = object.__new__(mcros.MobileCerebellum)
    for name in ("_health", "control_mode", "set_mode", "hold",
                 "_navigate_impl"):
        setattr(wrapper, name, getattr(recorder, name))
    return wrapper


def _bypass_route():
    return mcros.mc.plan_shelf_bypass_route(
        [0.0, 3.6, -math.pi / 2.0], [-1.3, 3.55, 3.2288], turn_row_y=2.70)


def test_navigate_route_drives_every_waypoint_including_the_first():
    route = _bypass_route()["route"]
    assert len(route) == 4

    recorder = _Recorder()
    wrapper = _bind(recorder)
    report = wrapper.navigate_route(route, timeout_sec=90.0,
                                    waypoint_timeout_sec=30.0)

    assert report["ok"] is True
    assert report["outcome"] == mcros.mc.OUTCOME_ARRIVED
    # Dropping points[0] is the bug this test exists for: the first waypoint is
    # the pure-translation leg onto the corridor row.
    assert recorder.targets == [list(point) for point in route]
    assert recorder.targets[0] == pytest.approx([0.0, 2.70, -math.pi / 2.0])


def test_navigate_route_confirms_only_the_final_leg():
    route = _bypass_route()["route"]
    recorder = _Recorder()
    wrapper = _bind(recorder)
    wrapper.navigate_route(route, timeout_sec=90.0, waypoint_timeout_sec=30.0)

    confirm = [flag["confirm_window"] for flag in recorder.flags]
    assert confirm == [False, False, False, True]
    # Control is acquired once by navigate_route, never inside the legs.
    assert all(flag["acquire_control"] is False for flag in recorder.flags)
    # Transit legs get the waypoint budget, the last leg the full budget.
    assert [flag["timeout_sec"] for flag in recorder.flags] == [30.0, 30.0, 30.0, 90.0]


def test_navigate_route_acquires_and_releases_control_once():
    recorder = _Recorder()
    wrapper = _bind(recorder)
    report = wrapper.navigate_route(_bypass_route()["route"])

    assert recorder.modes == [(mcros.MODE_NAV2, "navigate_route")]
    assert recorder.hold_calls == 1
    assert report["control_mode_after"] == {"mode": mcros.MODE_NAV2}


def test_navigate_route_stops_at_the_first_failing_leg():
    route = _bypass_route()["route"]
    recorder = _Recorder()

    calls = {"count": 0}

    def failing_impl(target_xyyaw, **kwargs):
        calls["count"] += 1
        recorder.targets.append(list(target_xyyaw))
        if calls["count"] == 2:
            return {"ok": False, "outcome": mcros.mc.OUTCOME_TIMEOUT,
                    "detail": "leg timed out", "measured_xyyaw": None,
                    "error": None, "named_failures": [mcros.mc.OUTCOME_TIMEOUT]}
        return {"ok": True, "outcome": mcros.mc.OUTCOME_ARRIVED, "detail": None,
                "measured_xyyaw": list(target_xyyaw), "error": None,
                "relocalization": None, "named_failures": []}

    wrapper = _bind(recorder)
    wrapper._navigate_impl = failing_impl
    report = wrapper.navigate_route(route)

    assert report["ok"] is False
    assert report["failed_segment"] == 1
    assert report["named_failures"] == [mcros.mc.OUTCOME_TIMEOUT]
    # Legs after the failure must not be attempted.
    assert recorder.targets == [list(point) for point in route[:2]]
    assert recorder.hold_calls == 1


def test_navigate_route_rejects_an_empty_route():
    recorder = _Recorder()
    wrapper = _bind(recorder)
    report = wrapper.navigate_route([])

    assert report["ok"] is False
    assert report["outcome"] == mcros.mc.OUTCOME_ROUTE_INVALID
    assert recorder.hold_calls == 0


def test_navigate_route_accepts_a_single_waypoint_route():
    # A base already on the corridor row only needs the sideways shift.
    recorder = _Recorder()
    wrapper = _bind(recorder)
    report = wrapper.navigate_route([[-1.3, 2.70, math.pi]])

    assert report["ok"] is True
    assert recorder.targets == [[-1.3, 2.70, math.pi]]
    assert recorder.flags[0]["confirm_window"] is True


def test_navigate_route_reports_a_health_refusal_without_driving():
    recorder = _Recorder(health={"outcome": mcros.mc.OUTCOME_SAFETY_STOP,
                                 "detail": "safety_stop active"})
    wrapper = _bind(recorder)
    report = wrapper.navigate_route(_bypass_route()["route"])

    assert report["ok"] is False
    assert report["outcome"] == mcros.mc.OUTCOME_SAFETY_STOP
    assert recorder.targets == []
    assert recorder.modes == []
