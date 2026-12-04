"""ROS-free tests for the P3 base-adjust / IK-retry probe.

The probe itself does not move a base: it evaluates the cerebellum's recovery
decision against the P0 per-base IK feasibility table.  These tests pin the
pieces that are easy to get wrong -- nearest-sample lookup, body-frame step
application, and the named outcome for a perturbation that exceeds the audited
adjust bound.
"""

import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import mobile_cerebellum as mc  # noqa: E402
import probe_mobile_cerebellum_p3 as p3  # noqa: E402


def _plan():
    return {
        "task": "delivery",
        "base_xyyaw": [0.0, 0.0, 0.0],
        "station_quality": "fragmented",
        "exact_task_orientation_feasible": False,
        "tolerance": {
            "dx_m": 0.02, "dy_m": 0.02, "dyaw_rad": math.radians(1.0),
            "axis": {"x_plus": 0.01, "x_minus": 0.01,
                     "y_plus": 0.01, "y_minus": 0.01,
                     "yaw_plus": 0.01, "yaw_minus": 0.01},
        },
    }


def _table():
    rows = [{"phase": "plan_center", "xyyaw": [0.0, 0.0, 0.0],
             "offset": [0.0, 0.0, 0.0], "feasible": True,
             "task_orientation_feasible": False, "feasible_attempts": 1,
             "attempt_total": 1}]
    for dx in (-0.02, -0.01, 0.0, 0.01, 0.02):
        for dy in (-0.02, -0.01, 0.0, 0.01, 0.02):
            for dyaw in (-0.0175, -0.0087, 0.0, 0.0087, 0.0175):
                if dx == 0.0 and dy == 0.0 and dyaw == 0.0:
                    continue
                rows.append({"phase": "fine", "xyyaw": [dx, dy, dyaw],
                             "offset": [dx, dy, dyaw], "feasible": True,
                             "task_orientation_feasible": False,
                             "feasible_attempts": 1, "attempt_total": 1})
    return rows


def test_nearest_feasibility_finds_the_exact_centre():
    lookup = p3.nearest_feasibility(_table(), [0.0, 0.0, 0.0])
    assert lookup["sampled"] is True
    assert lookup["feasible"] is True
    assert lookup["sample"]["phase"] == "plan_center"


def test_nearest_feasibility_refuses_to_extrapolate():
    lookup = p3.nearest_feasibility(_table(), [0.5, 0.0, 0.0],
                                    max_xy_m=0.03)
    assert lookup["sampled"] is False
    assert lookup["feasible"] is None


def test_perturbation_inside_the_window_needs_no_adjustment():
    record = p3.evaluate_perturbation(_plan(), _table(), [0.0, 0.0, 0.0],
                                      max_steps=2, max_lookup_xy=0.03,
                                      max_lookup_yaw=math.radians(1.5))
    assert record["outcome"] == p3.OUTCOME_INSIDE_WINDOW
    assert record["steps"] == []


def test_perturbation_outside_the_window_recovers_by_adjusting():
    record = p3.evaluate_perturbation(_plan(), _table(), [0.05, 0.0, 0.0],
                                      max_steps=2, max_lookup_xy=0.03,
                                      max_lookup_yaw=math.radians(1.5))
    assert record["outcome"] == p3.OUTCOME_RECOVERED
    assert len(record["steps"]) == 1
    assert record["reached_xyyaw"] == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    assert record["window_inside_window"] is True


def test_perturbation_beyond_one_adjust_step_is_named_not_recovered():
    record = p3.evaluate_perturbation(_plan(), _table(), [0.25, 0.0, 0.0],
                                      max_steps=1, max_lookup_xy=0.03,
                                      max_lookup_yaw=math.radians(1.5))
    assert record["outcome"] == p3.OUTCOME_NOT_RECOVERED
    assert record["recovery_plan"]["requires_reobservation"] is True


def test_apply_steps_exactly_lands_on_the_target():
    measured = [0.0, 0.0, 0.0]
    target = [0.10, -0.10, math.radians(5.0)]
    error = mc.pose_error(measured, target)
    plan = mc.plan_recovery(error, xy_tolerance_m=0.005,
                            yaw_tolerance_rad=math.radians(0.5), max_steps=2)
    reached = p3.apply_steps_exactly(measured, plan["steps"])
    assert reached == pytest.approx(target, abs=1e-9)


def test_residual_robustness_is_absent_without_a_residual():
    record = p3.evaluate_perturbation(_plan(), _table(), [0.05, 0.0, 0.0],
                                      max_steps=2, max_lookup_xy=0.03,
                                      max_lookup_yaw=math.radians(1.5))
    assert record["residual_robust"] is None


def test_residual_robustness_reports_a_fraction():
    record = p3.evaluate_perturbation(_plan(), _table(), [0.05, 0.0, 0.0],
                                      max_steps=2, max_lookup_xy=0.03,
                                      max_lookup_yaw=math.radians(1.5),
                                      residual_xy_m=0.002,
                                      residual_yaw_rad=math.radians(0.1))
    robust = record["residual_robust"]
    assert robust["probes"] == 16
    assert 0.0 <= robust["feasible_fraction"] <= 1.0
    assert robust["all_feasible"] is (robust["feasible_fraction"] == 1.0)
