"""ROS-free contract tests for the P0 base-pose feasibility map."""

import math
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import base_pose_feasibility as bpf
import base_pose_reference as reference


def test_grid_is_symmetric_and_ordered():
    grid = bpf.GridSpec((0.25, 0.60, 0.0), span_x=0.10, span_y=0.10,
                        span_yaw=math.radians(5.0), step_x=0.05, step_y=0.05,
                        step_yaw=math.radians(2.5))
    poses = grid.poses()
    assert grid.count() == len(poses) == 125
    assert poses[0] == (0.15, 0.50, pytest.approx(math.radians(-5.0)))
    assert poses[62] == (0.25, 0.60, pytest.approx(0.0))
    assert poses[-1] == (0.35, 0.70, pytest.approx(math.radians(5.0)))
    assert len({bpf.pose_key(pose) for pose in poses}) == 125


def test_grid_rejects_inconsistent_step():
    with pytest.raises(ValueError):
        bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.10, step_x=0.03)


def test_zero_span_is_the_centre_only():
    grid = bpf.GridSpec((1.0, 2.0, 3.0), span_x=0.0, span_y=0.0, span_yaw=0.0,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    assert grid.poses() == [(1.0, 2.0, 3.0)]


def test_quaternion_helpers_preserve_norm_and_approach():
    q = reference.PICKUP["tcp_quaternion_xyzw"]
    assert abs(np.linalg.norm(q) - 1.0) < 1.0e-9
    identity = (0.0, 0.0, 0.0, 1.0)
    assert bpf.quaternion_multiply(q, identity) == pytest.approx(q)
    rotated = bpf.quaternion_multiply(bpf.quaternion_about_axis((0.0, 0.0, 1.0), math.pi),
                                      (1.0, 0.0, 0.0, 0.0))
    assert rotated == pytest.approx((0.0, 1.0, 0.0, 0.0), abs=1.0e-9)
    variants = bpf.orientation_variants(q, [0.0, math.radians(5.0), math.radians(-5.0)])
    assert len(variants) == 3
    approach = bpf.quaternion_rotate(q, (0.0, 0.0, 1.0))
    for variant in variants:
        values = variant["quaternion_xyzw"]
        assert abs(np.linalg.norm(values) - 1.0) < 1.0e-9
        rotated_approach = bpf.quaternion_rotate(values, (0.0, 0.0, 1.0))
        assert rotated_approach == pytest.approx(approach, abs=1.0e-9)


def test_joint_margin_reports_nearest_limit():
    margins = bpf.joint_margin({"a": 0.10, "b": 0.95}, {"a": (-1.0, 1.0), "b": (0.0, 1.0)})
    assert margins["min_margin_rad"] == pytest.approx(0.05)
    assert margins["min_joint"] == "b"
    assert margins["joints"] == pytest.approx({"a": 0.90, "b": 0.05})
    assert margins["missing_joints"] == []


def test_manipulability_of_identity_is_one():
    metrics = bpf.manipulability(np.eye(6, 8))
    assert metrics["min_singular_value"] == pytest.approx(1.0)
    assert metrics["translational_min_singular_value"] == pytest.approx(1.0)
    assert metrics["condition_number"] == pytest.approx(1.0)


def _row(base, margin=0.10, feasible_kwargs=None):
    values = {
        "base_xyyaw": list(base), "offset_from_center": [0.0, 0.0, 0.0],
        "orientation_label": "task_orientation", "offset_yaw_rad": 0.0,
        "offset_yaw_deg": 0.0, "seed_role": "primary", "seed_name": "seed",
        "lift_seed": -0.4, "ik_success": True, "state_valid": True,
        "mujoco_contact": False, "joint_margin_rad": margin,
        "manipulability_min_sv": 0.5, "translational_min_sv": 0.6,
        "condition_number": 2.0, "tcp_error_m": 0.001,
        "tcp_angle_error_deg": 0.1, "failure_reason": None,
        "base_navigation_contact": False,
    }
    values.update(feasible_kwargs or {})
    return values


def test_per_base_summary_keeps_failures_and_picks_best():
    base = (0.25, 0.60, 0.0)
    rows = [
        _row(base, margin=0.10),
        _row(base, margin=0.20, feasible_kwargs={"orientation_label": "yaw_+5"}),
        _row(base, margin=0.0, feasible_kwargs={"seed_role": "alternate",
                                               "mujoco_contact": True,
                                               "failure_reason": "mujoco_environment_contact"}),
    ]
    summary = bpf.per_base_summary("pickup", base, rows, bpf.GridSpec(base))
    assert summary["feasible"] is True
    assert summary["orientation_total"] == 2
    assert summary["feasible_attempts"] == 2
    assert summary["mujoco_contact_count"] == 1
    assert summary["best"]["joint_margin_rad"] == pytest.approx(0.20)
    assert summary["best"]["orientation_label"] == "yaw_+5"


def test_low_margin_is_not_feasible():
    base = (0.0, 0.0, 0.0)
    summary = bpf.per_base_summary("pickup", base, [_row(base, margin=0.001)],
                                   bpf.GridSpec(base))
    assert summary["feasible"] is False
    assert summary["failure_histogram"] == {"joint_limit_margin": 1}


def test_box_tolerance_finds_largest_symmetric_box():
    grid = bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.02, span_y=0.02, span_yaw=0.02,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    per_base = []
    for x, y, yaw in grid.poses():
        feasible = abs(x) <= 0.01 + 1e-9 and abs(y) <= 0.01 + 1e-9 and abs(yaw) <= 0.01 + 1e-9
        per_base.append({"base_xyyaw": [x, y, yaw], "offset_from_center": [x, y, yaw],
                         "feasible": feasible})
    tolerance = bpf.box_tolerance(per_base, (0.0, 0.0, 0.0),
                                  *grid.offsets())
    assert tolerance["center_feasible"] is True
    assert tolerance["dx_m"] == pytest.approx(0.01)
    assert tolerance["dy_m"] == pytest.approx(0.01)
    assert tolerance["dyaw_rad"] == pytest.approx(0.01)
    assert tolerance["sampled_poses_in_box"] == 27


def test_box_tolerance_marks_infeasible_centre():
    grid = bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.02, span_y=0.0, span_yaw=0.0,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    per_base = [{"base_xyyaw": [x, 0.0, 0.0], "feasible": False} for x, _, _ in grid.poses()]
    tolerance = bpf.box_tolerance(per_base, (0.0, 0.0, 0.0), *grid.offsets())
    assert tolerance["center_feasible"] is False
    assert tolerance["dx_m"] == 0.0


def test_summarize_and_recommendation():
    grid = bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.02, span_y=0.0, span_yaw=0.0,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    per_base = []
    for x, y, yaw in grid.poses():
        feasible = x == pytest.approx(0.01)
        per_base.append({
            "base_xyyaw": [x, y, yaw], "offset_from_center": [x, y, yaw],
            "feasible": feasible, "feasible_orientation_count": 1 if feasible else 0,
            "best": {"joint_margin_rad": 0.2, "manipulability_min_sv": 0.4} if feasible else None,
            "failure_histogram": {} if feasible else {"ik_no_solution_code_-31": 1},
        })
    summary = bpf.summarize("pickup", per_base, grid)
    assert summary["nominal_feasible"] is False
    assert summary["feasible_bases"] == 1
    assert summary["recommended_base_xyyaw"] == pytest.approx([0.01, 0.0, 0.0])
    assert summary["failure_histogram"] == {"ik_no_solution_code_-31": 4}


def test_flatten_rows_schema_and_feasibility_flag():
    rows = [_row((0.0, 0.0, 0.0))]
    flat = bpf.flatten_rows("pickup", "coarse", rows)
    assert flat[0]["feasible"] is True
    assert flat[0]["task"] == "pickup"
    assert flat[0]["phase"] == "coarse"
    assert set(flat[0]) >= {"base_x", "base_y", "base_yaw", "ik_success", "state_valid",
                             "mujoco_contact", "joint_margin_rad", "failure_reason"}


def test_task_orientation_feasible_is_stricter_than_any_orientation_feasible():
    base = (0.0, 0.0, 0.0)
    rows = [
        _row(base, margin=0.0, feasible_kwargs={"failure_reason": "joint_limit_margin"}),
        _row(base, margin=0.10, feasible_kwargs={"orientation_label": "yaw_-10",
                                                 "offset_yaw_rad": math.radians(-10.0),
                                                 "offset_yaw_deg": -10.0}),
    ]
    summary = bpf.per_base_summary("pickup", base, rows, bpf.GridSpec(base))
    assert summary["feasible"] is True
    assert summary["feasible_orientation_count"] == 1
    assert summary["task_orientation_feasible"] is False


def test_summarize_reports_task_orientation_counts():
    grid = bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.02, span_y=0.0, span_yaw=0.0,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    per_base = []
    for x, y, yaw in grid.poses():
        feasible = abs(x) <= 0.01 + 1e-9
        per_base.append({
            "base_xyyaw": [x, y, yaw], "offset_from_center": [x, y, yaw],
            "feasible": feasible, "feasible_orientation_count": 1 if feasible else 0,
            "task_orientation_feasible": bool(x == pytest.approx(0.0)),
            "best": {"joint_margin_rad": 0.2, "manipulability_min_sv": 0.4} if feasible else None,
            "failure_histogram": {} if feasible else {"ik_failed": 1},
        })
    summary = bpf.summarize("pickup", per_base, grid)
    assert summary["nominal_task_orientation_feasible"] is True
    assert summary["task_orientation_feasible_bases"] == 1
    assert summary["task_orientation_feasible_fraction"] == pytest.approx(1 / 5)


def test_axis_tolerance_exposes_cross_shaped_feasible_set():
    grid = bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.02, span_y=0.02, span_yaw=0.02,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    # feasible is a cross: only one axis may move at a time
    per_base = []
    for x, y, yaw in grid.poses():
        alone_x = abs(y) <= 1e-9 and abs(yaw) <= 1e-9 and abs(x) <= 0.02 + 1e-9
        alone_yaw = abs(x) <= 1e-9 and abs(y) <= 1e-9 and abs(yaw) <= 0.02 + 1e-9
        per_base.append({"base_xyyaw": [x, y, yaw], "feasible": alone_x or alone_yaw})
    tolerance = bpf.box_tolerance(per_base, (0.0, 0.0, 0.0), *grid.offsets())
    # the box can only capture one arm of the cross; the axis report keeps both
    assert not (tolerance["dx_m"] > 0.0 and tolerance["dyaw_rad"] > 0.0)
    assert tolerance["axis"]["x_plus"] == pytest.approx(0.02)
    assert tolerance["axis"]["x_minus"] == pytest.approx(0.02)
    assert tolerance["axis"]["yaw_plus"] == pytest.approx(0.02)
    assert tolerance["axis"]["y_plus"] == 0.0


def test_dual_recommendation_prefers_robust_and_exact_separately():
    grid = bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.01, span_y=0.0, span_yaw=0.01,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    per_base = []
    for x, y, yaw in grid.poses():
        if x == pytest.approx(0.0):
            # nominal: flexible (3 orientations) but exact orientation infeasible
            per_base.append({
                "base_xyyaw": [x, y, yaw], "offset_from_center": [x, y, yaw],
                "feasible": True, "feasible_orientation_count": 3,
                "task_orientation_feasible": False,
                "best": {"joint_margin_rad": 0.08, "manipulability_min_sv": 0.3},
                "failure_histogram": {},
            })
        else:
            per_base.append({
                "base_xyyaw": [x, y, yaw], "offset_from_center": [x, y, yaw],
                "feasible": True, "feasible_orientation_count": 1,
                "task_orientation_feasible": True,
                "best": {"joint_margin_rad": 0.05, "manipulability_min_sv": 0.2},
                "failure_histogram": {},
            })
    summary = bpf.summarize("pickup", per_base, grid)
    assert summary["recommended_base_xyyaw"] == pytest.approx([0.0, 0.0, 0.0])
    assert summary["recommended_task_orientation_feasible"] is False
    assert summary["exact_recommended_base_xyyaw"] is not None
    assert abs(summary["exact_recommended_base_xyyaw"][0]) == pytest.approx(0.01)
    assert summary["exact_recommended_base_xyyaw"] != summary["recommended_base_xyyaw"]


def test_reference_poses_are_normalized_and_finite():
    for task, data in reference.REFERENCES.items():
        assert data["task"] == task
        assert all(math.isfinite(value) for value in data["tcp_position_m"])
        quaternion = data["tcp_quaternion_xyzw"]
        assert abs(np.linalg.norm(quaternion) - 1.0) < 1.0e-9
        assert all(math.isfinite(value) for value in quaternion)
        assert set(data["seeds"]) == ({"pregrasp", "grasp"} if task == "pickup"
                                      else {"preplace", "place"})
        for seed in data["seeds"].values():
            assert set(seed) == set(reference.ARM_GROUP_JOINTS)
            assert all(math.isfinite(value) for value in seed.values())


def test_reference_provenance_hashes_exist():
    for data in reference.REFERENCES.values():
        hashes = bpf.reference_hashes(data)
        for label, entry in hashes.items():
            assert entry["sha256"], f"missing provenance artefact: {label} ({entry['path']})"

def test_pocket_distinguishes_dense_station_from_isolated_sample():
    grid = bpf.GridSpec((0.0, 0.0, 0.0), span_x=0.02, span_y=0.0, span_yaw=0.0,
                        step_x=0.01, step_y=0.01, step_yaw=0.01)
    dense = [{"base_xyyaw": [x, y, yaw], "feasible": True}
             for x, y, yaw in grid.poses()]
    isolated = [{"base_xyyaw": [x, y, yaw], "feasible": abs(x) <= 1e-9}
                for x, y, yaw in grid.poses()]
    assert bpf.pocket(dense, (0.0, 0.0, 0.0))["feasible_fraction"] == pytest.approx(1.0)
    pocket = bpf.pocket(isolated, (0.0, 0.0, 0.0))
    assert pocket["isolated"] is True
    assert pocket["feasible_fraction"] == 0.0
