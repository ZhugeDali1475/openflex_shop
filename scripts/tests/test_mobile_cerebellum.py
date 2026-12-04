"""ROS-free contract tests for the P1 mobile cerebellum and P3 recovery."""

import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import mobile_cerebellum as mc


def test_normalize_angle_wraps_to_open_pi():
    assert mc.normalize_angle(0.0) == pytest.approx(0.0)
    assert mc.normalize_angle(math.pi) == pytest.approx(math.pi, abs=1e-12)
    assert mc.normalize_angle(-math.pi) == pytest.approx(math.pi, abs=1e-12)
    assert mc.normalize_angle(3 * math.pi) == pytest.approx(math.pi, abs=1e-12)


def test_pose_error_is_target_frame():
    error = mc.pose_error([1.0, 2.0, math.pi / 2], [1.0 + 0.1, 2.0, math.pi / 2])
    # target frame yaw = +90deg, so a +x map error becomes a -y body error
    assert error["dx_m"] == pytest.approx(0.0, abs=1e-9)
    assert error["dy_m"] == pytest.approx(-0.1, abs=1e-9)
    assert error["distance_m"] == pytest.approx(0.1)


def test_within_window_checks_both_axes():
    assert mc.within_window([1.0, 2.0, 0.0], [1.01, 2.0, 0.01], 0.02, 0.02)
    assert not mc.within_window([1.0, 2.0, 0.0], [1.03, 2.0, 0.0], 0.02, 0.02)
    assert not mc.within_window([1.0, 2.0, 0.0], [1.0, 2.0, 0.1], 0.02, 0.02)


def test_compose_adjust_bounds_xy_and_yaw():
    result = mc.compose_adjust([0.0, 0.0, 0.0], dx=0.5, dy=0.0, dyaw=1.0)
    assert result["clamped"] is True
    assert result["applied"]["dx_m"] == pytest.approx(mc.MAX_ADJUST_XY_M)
    assert result["applied"]["dyaw_rad"] == pytest.approx(mc.MAX_ADJUST_YAW_RAD)
    target = result["target_xyyaw"]
    assert target[0] == pytest.approx(mc.MAX_ADJUST_XY_M)
    assert target[2] == pytest.approx(mc.MAX_ADJUST_YAW_RAD)


def test_compose_adjust_rotates_body_frame():
    # facing +y (yaw=90deg): body +x is world +y
    result = mc.compose_adjust([0.0, 0.0, math.pi / 2], dx=0.02, dy=0.0, dyaw=0.0)
    target = result["target_xyyaw"]
    assert target[0] == pytest.approx(0.0, abs=1e-9)
    assert target[1] == pytest.approx(0.02, abs=1e-9)


def test_compose_adjust_rejects_non_finite():
    with pytest.raises(ValueError):
        mc.compose_adjust([0.0, 0.0, 0.0], dx=float("nan"), dy=0.0, dyaw=0.0)


def test_relocalize_rejects_outliers():
    samples = [[0.0, 0.0, 0.0], [0.001, 0.0, 0.0], [5.0, 5.0, 0.0],
               [-0.001, 0.001, 0.001]]
    result = mc.relocalize(samples)
    assert result["rejected"] == 1
    assert result["samples"] == 3
    assert result["pose_xyyaw"][0] == pytest.approx(0.0, abs=1e-3)
    assert result["pose_xyyaw"][1] == pytest.approx(0.000333, abs=1e-3)


def test_relocalize_requires_samples():
    with pytest.raises(ValueError):
        mc.relocalize([])


def test_classify_navigation_distinguishes_outside_window():
    error = {"dx_m": 0.05, "dy_m": 0.0, "distance_m": 0.05,
             "dyaw_rad": 0.0, "dyaw_deg": 0.0}
    inside = mc.classify_navigation(4, error, 0.10, 0.05)
    assert inside["outcome"] == mc.OUTCOME_ARRIVED
    outside = mc.classify_navigation(4, error, 0.02, 0.05)
    assert outside["outcome"] == mc.OUTCOME_ARRIVED_OUT_OF_TOLERANCE
    assert outside["inside_task_window"] is False
    assert mc.classify_navigation(6, None, 0.02, 0.05)["outcome"] == mc.OUTCOME_ABORTED


def test_plan_recovery_steps_toward_target_and_reports_residual():
    error = {"dx_m": 0.25, "dy_m": 0.0, "distance_m": 0.25,
             "dyaw_rad": 0.0, "dyaw_deg": 0.0}
    plan = mc.plan_recovery(error, xy_tolerance_m=0.005, yaw_tolerance_rad=0.005,
                            max_steps=2)
    assert plan["steps"]
    assert len(plan["steps"]) == 2
    assert plan["steps"][0]["dx_m"] < 0.0
    assert plan["residual_xy_m"] == pytest.approx(0.05, abs=1e-9)
    assert plan["requires_reobservation"] is True


def test_plan_recovery_is_bounded_and_never_exceeds_window():
    error = {"dx_m": 0.03, "dy_m": -0.02, "distance_m": math.hypot(0.03, 0.02),
             "dyaw_rad": 0.04, "dyaw_deg": math.degrees(0.04)}
    plan = mc.plan_recovery(error, xy_tolerance_m=0.005, yaw_tolerance_rad=0.005,
                            max_steps=2)
    assert len(plan["steps"]) == 1
    assert plan["steps"][0]["dx_m"] == pytest.approx(-0.03)
    assert plan["steps"][0]["dyaw_rad"] == pytest.approx(-0.04)
    assert plan["requires_reobservation"] is False


def test_plan_recovery_can_finish_inside_window():
    error = {"dx_m": 0.004, "dy_m": 0.0, "distance_m": 0.004,
             "dyaw_rad": 0.001, "dyaw_deg": 0.057}
    plan = mc.plan_recovery(error, xy_tolerance_m=0.01, yaw_tolerance_rad=0.01)
    assert plan["residual_inside_window"] is True
    assert plan["requires_reobservation"] is False


def _write_summary(tmp_path, task, summary):
    (tmp_path / f"summary_{task}.json").write_text(mc.json.dumps(summary))


def test_load_task_base_plan_prefers_robust_and_flags_wrist_adjustment(tmp_path):
    _write_summary(tmp_path, "pickup", {
        "task": "pickup",
        "nominal_xyyaw": [0.25, 0.6, 0.0],
        "nominal": {"base_xyyaw": [0.25, 0.6, 0.0], "feasible": True,
                    "task_orientation_feasible": False, "best": None},
        "recommended": {"base_xyyaw": [0.25, 0.7, 0.0873], "feasible": True,
                        "task_orientation_feasible": False,
                        "best": {"joint_margin_rad": 0.15,
                                 "manipulability_min_sv": 0.19}},
        "recommended_tolerance": {"dx_m": 0.02, "dy_m": 0.02, "dyaw_rad": 0.017,
                                  "axis": {"x_plus": 0.02, "x_minus": 0.02}},
        "exact_recommended": {"base_xyyaw": [0.3, 0.65, 0.0873], "feasible": True,
                              "task_orientation_feasible": True,
                              "best": {"joint_margin_rad": 0.10}},
        "exact_recommended_tolerance": {"dx_m": 0.0, "dy_m": 0.05, "dyaw_rad": 0.043},
    })
    plan = mc.load_task_base_plan(tmp_path, "pickup")
    assert plan["source"] == "recommended_robust"
    assert plan["fallback"] is False
    assert plan["base_xyyaw"] == pytest.approx([0.25, 0.7, 0.0873])
    assert plan["exact_task_orientation_feasible"] is False
    assert plan["requires_wrist_yaw_adjustment"] is True
    assert plan["axis_tolerance"]["x_plus"] == pytest.approx(0.02)


def test_load_task_base_plan_falls_back_to_nominal(tmp_path):
    _write_summary(tmp_path, "delivery", {
        "task": "delivery",
        "nominal_xyyaw": [-1.3, 3.6, math.pi],
        "nominal": {"base_xyyaw": [-1.3, 3.6, math.pi], "feasible": True,
                    "task_orientation_feasible": True, "best": None},
        "recommended": None,
        "exact_recommended": None,
    })
    plan = mc.load_task_base_plan(tmp_path, "delivery")
    assert plan["source"] == "nominal_any_orientation"
    assert plan["fallback"] is False
    assert plan["base_xyyaw"] == pytest.approx([-1.3, 3.6, math.pi])
    assert plan["requires_wrist_yaw_adjustment"] is False


def test_clamps_use_half_the_p0_box():
    plan = {"tolerance": {"dx_m": 0.10, "dy_m": 0.10, "dyaw_rad": 0.087}}
    clamps = mc.clamps_for_task(plan, default_xy=0.05, default_yaw_rad=0.03)
    assert clamps["xy_tolerance_m"] == pytest.approx(0.05)
    assert clamps["yaw_tolerance_rad"] == pytest.approx(0.03)
    assert clamps["source"] == "p0_half_box"


def test_clamps_default_when_no_box():
    clamps = mc.clamps_for_task({}, default_xy=0.02, default_yaw_rad=0.01)
    assert clamps["source"] == "default"
    assert clamps["xy_tolerance_m"] == pytest.approx(0.02)


def test_clamps_use_single_axis_when_box_collapses():
    # delivery-like: the symmetric box is empty, only a diagonal sheet is feasible
    plan = {"tolerance": {"dx_m": 0.0, "dy_m": 0.0, "dyaw_rad": 0.0,
                          "axis": {"x_plus": 0.05, "x_minus": 0.05,
                                   "y_plus": 0.0, "y_minus": 0.0,
                                   "yaw_plus": 0.0, "yaw_minus": 0.0}}}
    clamps = mc.clamps_for_task(plan, default_xy=0.05)
    assert clamps["source"] == "p0_half_axis"
    assert clamps["xy_tolerance_m"] == pytest.approx(0.05)


def test_load_task_base_plan_reads_nested_probe_summary_and_prefers_fine(tmp_path):
    _write_summary(tmp_path, "pickup", {
        "task": "pickup",
        "coarse": {
            "nominal_xyyaw": [0.25, 0.6, 0.0],
            "nominal": {"base_xyyaw": [0.25, 0.6, 0.0], "feasible": True,
                        "task_orientation_feasible": False},
            "recommended": {"base_xyyaw": [0.25, 0.7, 0.0873], "feasible": True,
                            "task_orientation_feasible": False,
                            "best": {"joint_margin_rad": 0.15}},
            "recommended_tolerance": {"dx_m": 0.05, "dy_m": 0.10, "dyaw_rad": 0.043},
            "recommended_pocket": {"feasible_fraction": 0.46, "center_feasible": True,
                                   "isolated": False, "neighbours": 26,
                                   "feasible_neighbours": 12},
        },
        "fine": {
            "nominal_xyyaw": [0.25, 0.69, 0.096],
            "nominal": {"base_xyyaw": [0.25, 0.7, 0.0873], "feasible": True,
                        "task_orientation_feasible": False,
                        "best": {"joint_margin_rad": 0.11}},
            "nominal_tolerance": {"dx_m": 0.02, "dy_m": 0.02, "dyaw_rad": 0.017,
                                  "axis": {"x_plus": 0.02, "x_minus": 0.02}},
            "nominal_pocket": {"feasible_fraction": 1.0, "center_feasible": True,
                               "isolated": False, "neighbours": 26,
                               "feasible_neighbours": 26},
        },
    })
    plan = mc.load_task_base_plan(tmp_path, "pickup")
    assert plan["source"] == "fine_verified"
    assert plan["base_xyyaw"] == pytest.approx([0.25, 0.7, 0.0873])
    assert plan["station_quality"] == "dense"
    assert plan["requires_wrist_yaw_adjustment"] is True
    assert plan["tolerance"]["dx_m"] == pytest.approx(0.02)


def test_station_quality_marks_isolated_and_fragmented():
    assert mc._station_quality({"feasible_fraction": 0.0, "center_feasible": True,
                                "isolated": True}, {"dx_m": 0.0, "dy_m": 0.0,
                                                    "dyaw_rad": 0.0}) == "isolated"
    assert mc._station_quality({"feasible_fraction": 0.4, "center_feasible": True,
                                "isolated": False}, {"dx_m": 0.0, "dy_m": 0.0,
                                                     "dyaw_rad": 0.0}) == "fragmented"
    assert mc._station_quality({"feasible_fraction": 1.0, "center_feasible": True,
                                "isolated": False}, {"dx_m": 0.02, "dy_m": 0.02,
                                                     "dyaw_rad": 0.01}) == "dense"
    assert mc._station_quality(None, {}) == "infeasible"


def test_navigation_tolerance_flags_adjustment_for_fragmented_station():
    plan = {"station_quality": "fragmented"}
    tolerance = mc.navigation_tolerance(plan, default_xy=0.025)
    assert tolerance["xy_tolerance_m"] == pytest.approx(0.025)
    assert tolerance["expect_adjustment"] is True