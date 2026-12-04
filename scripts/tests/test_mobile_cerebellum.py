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
    # ``error`` is pose_error's target-minus-measured convention, so the step has
    # the same sign as the error: it moves towards the target, not away from it.
    error = {"dx_m": 0.25, "dy_m": 0.0, "distance_m": 0.25,
             "dyaw_rad": 0.0, "dyaw_deg": 0.0}
    plan = mc.plan_recovery(error, xy_tolerance_m=0.005, yaw_tolerance_rad=0.005,
                            max_steps=2)
    assert plan["steps"]
    assert len(plan["steps"]) == 2
    assert plan["steps"][0]["dx_m"] > 0.0
    assert plan["residual_xy_m"] == pytest.approx(0.05, abs=1e-9)
    assert plan["requires_reobservation"] is True


def test_plan_recovery_is_bounded_and_never_exceeds_window():
    error = {"dx_m": 0.03, "dy_m": -0.02, "distance_m": math.hypot(0.03, 0.02),
             "dyaw_rad": 0.04, "dyaw_deg": math.degrees(0.04)}
    plan = mc.plan_recovery(error, xy_tolerance_m=0.005, yaw_tolerance_rad=0.005,
                            max_steps=2)
    assert len(plan["steps"]) == 1
    # The correction is rotated from the target frame into the body frame.
    assert plan["steps"][0]["dx_m"] == pytest.approx(0.0308, abs=1e-4)
    assert plan["steps"][0]["dy_m"] == pytest.approx(-0.0188, abs=1e-4)
    assert plan["steps"][0]["dyaw_rad"] == pytest.approx(0.04)
    assert plan["requires_reobservation"] is False


def test_plan_recovery_body_frame_rotation_lands_exactly():
    # With a yaw error the target-frame correction must be rotated into the body
    # frame; otherwise compose_adjust leaves an ~10 cm * sin(dyaw) sideways bias.
    measured = [0.0, 0.0, 0.0]
    target = [0.10, -0.10, math.radians(5.0)]
    error = mc.pose_error(measured, target)
    plan = mc.plan_recovery(error, xy_tolerance_m=0.005,
                            yaw_tolerance_rad=math.radians(0.5), max_steps=2)
    pose = measured
    for step in plan["steps"]:
        pose = mc.compose_adjust(pose, step["dx_m"], step["dy_m"],
                                 step["dyaw_rad"])["target_xyyaw"]
    after = mc.pose_error(pose, target)
    assert after["distance_m"] <= 0.005
    assert abs(after["dyaw_rad"]) <= math.radians(0.5)


def test_plan_recovery_actually_reduces_the_pose_error():
    # Regression guard for the inverted-sign bug: applying the planned steps via
    # compose_adjust must move the measured pose *closer* to the target.
    measured = [0.0, 0.0, 0.0]
    target = [0.06, -0.03, math.radians(4.0)]
    error = mc.pose_error(measured, target)
    plan = mc.plan_recovery(error, xy_tolerance_m=0.005,
                            yaw_tolerance_rad=math.radians(0.5), max_steps=2)
    pose = measured
    for step in plan["steps"]:
        pose = mc.compose_adjust(pose, step["dx_m"], step["dy_m"],
                                 step["dyaw_rad"])["target_xyyaw"]
    before = mc.pose_error(measured, target)
    after = mc.pose_error(pose, target)
    assert after["distance_m"] < before["distance_m"]
    assert abs(after["dyaw_rad"]) < abs(before["dyaw_rad"])
    assert after["distance_m"] <= 0.005 + 1e-9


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


def test_bypass_route_counts_the_leg_from_the_measured_start():
    # The first leg is the one the row-alignment guard is actually judging, so it
    # must appear in ``segments``; computing geometry from waypoints alone would
    # hide it and under-report the path length.
    plan = mc.plan_shelf_bypass_route([0.0, 3.6, -math.pi / 2.0],
                                      [-1.3, 3.55, 3.2288],
                                      turn_row_y=2.70)
    assert plan["ok"] is True
    assert plan["reason"] is None
    assert plan["segment_count"] == len(plan["segments"]) == 4
    first = plan["segments"][0]
    assert first["kind"] == "translate"
    assert first["translation_m"] == pytest.approx(0.90)
    assert first["from_xyyaw"] == pytest.approx([0.0, 3.6, -math.pi / 2.0])
    assert plan["path_length_m"] == pytest.approx(0.90 + 1.30 + 0.85)
    assert plan["path_length_m"] == pytest.approx(
        sum(segment["translation_m"] for segment in plan["segments"]))


def test_bypass_route_drops_degenerate_stops():
    # Already on the corridor row and already facing the goal yaw: the first two
    # raw points ask the base to do nothing and must not become waypoints.
    start = [0.0, 2.70, 3.2288]
    plan = mc.plan_shelf_bypass_route(start, [-1.3, 3.55, 3.2288],
                                      turn_row_y=2.70)
    assert plan["ok"] is True
    assert all(point != list(start) for point in plan["route"])
    assert plan["segment_count"] == 2
    assert [segment["kind"] for segment in plan["segments"]] == [
        "translate", "translate"]
    assert plan["path_length_m"] == pytest.approx(1.30 + 0.85)


def test_bypass_route_refuses_an_unaligned_start_heading():
    # Facing +x is 90 deg off the row axis: the base would have to rotate next to
    # the shop wall, which Stage 7a run 2 already showed grazes it.
    plan = mc.plan_shelf_bypass_route([0.0, 3.6, 0.0], [-1.3, 3.55, 3.2288],
                                      turn_row_y=2.70)
    assert plan["ok"] is False
    assert plan["reason"] == "start_heading_not_row_aligned"
    assert plan["row_alignment_rad"] > plan["row_alignment_tolerance_rad"]


def test_bypass_route_accepts_clearing_the_row_from_below():
    # The same geometry must work when the base approaches the corridor row from
    # the other side: leg 1 then points +y instead of -y, and that heading is
    # just as admissible.
    plan = mc.plan_shelf_bypass_route([0.0, 1.80, math.pi / 2.0],
                                      [-1.3, 3.55, 0.0], turn_row_y=2.70)
    assert plan["ok"] is True
    assert plan["row_alignment_rad"] == pytest.approx(0.0, abs=1e-12)
    assert plan["segments"][0]["kind"] == "translate"
    assert plan["segments"][0]["translation_m"] == pytest.approx(0.90)
    assert plan["segments"][0]["to_xyyaw"][1] == pytest.approx(2.70)


def test_bypass_route_exempts_a_start_already_on_the_row():
    # No leg 1 exists, so no heading requirement applies; judging the start yaw
    # here would reject a perfectly drivable sideways shift.
    plan = mc.plan_shelf_bypass_route([0.0, 2.70, math.pi], [-1.3, 2.70, math.pi],
                                      turn_row_y=2.70)
    assert plan["ok"] is True
    assert plan["segment_count"] == 1
    assert plan["segments"][0]["translation_m"] == pytest.approx(1.30)
    assert plan["path_length_m"] == pytest.approx(1.30)
