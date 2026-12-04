"""ROS-free contract tests for the Stage-8 failure-injection matrix.

Covers the pure logic only: deterministic frame edits resolve to the expected
named terminals through the real perception contract, scene derivation stays on
the registered slot/support band and never mutates the frozen fixture, and the
matrix enumeration/aggregation counts every cell in the denominator.
"""

import json
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

import openflex_end_to_end_injection as injection  # noqa: E402
import derive_stage8_fault_scenes as derivation  # noqa: E402
import matrix_openflex_end_to_end as driver  # noqa: E402
import stage7_bridge_params  # noqa: E402


RED = (220, 40, 40)


def _context():
    width, height = 160, 120
    rgb = np.zeros((height, width, 3), np.uint8)
    rgb[:] = 30
    rgb[40:80, 60:100] = RED
    depth = np.full((height, width), 1000, np.uint16)
    intrinsics = injection.CameraIntrinsics.from_k(
        width, height, [100.0, 0.0, 80.0, 0.0, 100.0, 60.0, 0.0, 0.0, 1.0])
    pose = injection.CameraPose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    analysis = injection.analyze_frame(rgb, depth, intrinsics, pose, color="red")
    resolution = injection.resolve_search_target(
        analysis, "红色的快递盒", color="red", object_id=None)

    class _T:
        def __init__(self, xyz):
            self.x, self.y, self.z = xyz

    class _R:
        def __init__(self, q):
            self.x, self.y, self.z, self.w = q

    class _Transform:
        def __init__(self):
            self.transform = type("Inner", (), {})()
            self.transform.translation = _T((0.0, 0.0, 0.0))
            self.transform.rotation = _R((0.0, 0.0, 0.0, 1.0))

    return {"rgb": rgb, "depth_mm": depth, "intrinsics": intrinsics,
            "transform": _Transform(), "analysis": analysis, "resolution": resolution}


@pytest.mark.parametrize("kind,expected", [
    ("absent", "target_absent"),
    ("wrong_class", "wrong_class"),
    ("occluded", "target_occluded"),
    ("ambiguous", "ambiguous_candidates"),
])
def test_patch_edits_resolve_to_expected_named_terminal(kind, expected):
    result = injection.edit_and_resolve(kind, _context())
    record = result["perception_injection"]
    assert record["passed"] is True
    assert record["observed_outcome"] == "failed"
    assert record["observed_reason"] == expected
    assert record["expected_reasons"] == list(injection.EXPECTED_REASONS[kind])


def test_invalid_depth_refused_by_real_active_search_gate():
    result = injection.edit_and_resolve("invalid_depth", _context())
    record = result["perception_injection"]
    assert record["passed"] is True
    assert record["edited_depth_valid_fraction"] == 0.0
    gate = record["active_search_depth_gate"]
    assert gate["invalid_decision"] == "invalid_depth"
    assert gate["passed"] is True
    assert record["observed_reason"] in injection.EXPECTED_REASONS["invalid_depth"]


def test_edit_does_not_mutate_source_context():
    context = _context()
    before_rgb = context["rgb"].copy()
    before_depth = context["depth_mm"].copy()
    injection.edit_and_resolve("wrong_class", context)
    assert np.array_equal(context["rgb"], before_rgb)
    assert np.array_equal(context["depth_mm"], before_depth)


def test_wave1_enumerates_seven_categories_times_repeats():
    cells = injection.enumerate_cells(wave="1", repeats=3)
    assert len(cells) == 21
    categories = {cell["category"] for cell in cells}
    assert categories == {
        "random_slot", "observation_order", "target_absent", "wrong_class",
        "occluded", "ambiguous", "invalid_depth"}


def test_random_slot_sample_is_deterministic_and_distinct():
    first = driver.plan_random_slots(3, 20261203)
    second = driver.plan_random_slots(3, 20261203)
    first_ids = [slot["slot_id"] + f"@L{slot['level']}" for slot in first]
    second_ids = [slot["slot_id"] + f"@L{slot['level']}" for slot in second]
    assert first_ids == second_ids
    assert len(set(first_ids)) == 3


def test_random_slot_observation_preserves_happy_path_offset(tmp_path):
    specs = driver.build_cell_specs("1", 3, 20261203, tmp_path / "scenes")
    variants = [spec for spec in specs if spec["kind"] == "scene_variant"]
    assert len(variants) == 3
    for spec in variants:
        slot_y = spec["slot_plan"]["position_world_m"][1]
        assert abs(spec["pickup_y"] - slot_y
                   - driver.OBSERVATION_LATERAL_OFFSET_M) < 1e-9
    baseline = next(spec for spec in variants
                    if abs(spec["slot_plan"]["position_world_m"][1]
                           - driver.BASELINE_OBJECT_Y) < 1e-9)
    assert abs(baseline["pickup_y"] - driver.HAPPY_PATH_PICKUP_Y) < 1e-9


def test_registered_slot_center_is_on_support():
    manifest = json.loads(driver.SOURCE_MANIFEST.read_text())
    products = injection.selected_slots(manifest)
    assert products
    for product in products:
        center = injection.object_center_for_product(product)
        validation = injection.validate_object_position(center, product)
        assert validation["ok"], (product["slot_id"], validation)


def test_derive_scene_moves_only_the_object_and_keeps_frozen_source(tmp_path):
    frozen = derivation.DEFAULT_FROZEN
    frozen_scene = frozen / "scene.xml"
    frozen_hash_before = derivation.sha256(frozen_scene)
    out = tmp_path / "slot_variant"
    record = derivation.derive(
        frozen, driver.SOURCE_MANIFEST, out,
        slot_id="sim_shelf2_neg_L2_slot3", case="random_slot")
    assert record["validation"]["ok"] is True
    assert record["frozen_scene_sha256"] == frozen_hash_before
    assert derivation.sha256(frozen_scene) == frozen_hash_before
    assert (out / "derivation.json").exists()
    # The derived position is exactly the registered slot center.
    derived = json.loads((out / "derivation.json").read_text())
    assert derived["new_position_world_m"][1] == 1.83


def test_summary_counts_every_cell_in_denominator():
    rows = [
        {"category": "target_absent", "observed_reason": "target_absent",
         "attribution_ok": True, "end_to_end_success": False, "fail_closed": True},
        {"category": "target_absent", "observed_reason": "target_absent",
         "attribution_ok": True, "end_to_end_success": False, "fail_closed": True},
        {"category": "random_slot", "observed_reason": None,
         "attribution_ok": False, "end_to_end_success": True, "fail_closed": False},
    ]
    summary = driver.summarise(rows)
    assert summary["denominator"] == 3
    assert summary["fail_closed"] == 2
    assert summary["end_to_end_success"] == 1
    bucket = {item["category"]: item for item in summary["by_category"]}
    assert bucket["target_absent"]["cells"] == 2
    assert bucket["target_absent"]["attribution_ok"] == 2


def _noisy_context():
    """A live-frame stand-in with red fixture trim near the second instance."""
    context = _context()
    context["rgb"][58:62, 100:160] = RED
    context["depth_mm"][58:62, 100:160] = 1000
    return context


def test_ambiguous_edit_is_isolated_from_red_trim():
    # Without the grey isolation ring a painted red instance merges with the
    # fixture's red trim, is rejected by the aspect gate, and no ambiguity is
    # reported.  The edit must still produce a second visible candidate.
    result = injection.edit_and_resolve("ambiguous", _noisy_context())
    record = result["perception_injection"]
    assert record["passed"] is True
    assert record["observed_reason"] == "ambiguous_candidates"
    red = [c for c in result["analysis"].candidates
           if c.color == "red" and c.visible]
    assert len(red) >= 2


@pytest.mark.parametrize("offset", [0.5, 0.8, 1.1])
def test_approach_order_stays_between_turn_row_and_pickup(offset):
    waypoints = injection.approach_order_waypoints((0.25, 0.60, 0.0), 2.7, offset)
    ys = [point[1] for point in waypoints]
    assert ys[0] == 2.7
    assert ys[-1] == 0.6
    assert all(0.6 <= value <= 2.7 for value in ys)
    assert ys[1] < 2.7


def test_wave2_enumerates_three_categories_times_repeats():
    cells = injection.enumerate_cells(wave="2", repeats=3)
    assert len(cells) == 9
    assert {cell["category"] for cell in cells} == {
        "unreachable_grasp", "navigation_failure", "placement_failure"}


def test_wave2_specs_are_named_and_deterministic(tmp_path):
    first = driver.build_cell_specs("2", 3, 20261203, tmp_path / "scenes")
    second = driver.build_cell_specs("2", 3, 20261203, tmp_path / "scenes")
    assert [(spec["category"], spec["repeat"], spec["kind"]) for spec in first] == \
           [(spec["category"], spec["repeat"], spec["kind"]) for spec in second]
    unreachable = [spec for spec in first if spec["category"] == "unreachable_grasp"]
    assert len(unreachable) == 3
    for spec in unreachable:
        assert spec["slot_plan"]["slot_id"] == driver.UNREACHABLE_GRASP_SLOT
        assert spec["slot_plan"]["level"] == 3
        assert abs(spec["pickup_y"] - spec["slot_plan"]["position_world_m"][1]
                   - driver.OBSERVATION_LATERAL_OFFSET_M) < 1e-9
        assert spec["expected_reasons"] == ["no_candidate_with_reachable_ik"]
    navigation = [spec for spec in first if spec["category"] == "navigation_failure"]
    for spec in navigation:
        assert spec["unreachable_goal"] == list(driver.NAVIGATION_GOAL_XY_YAW)
        assert spec["nav_timeout_sec"] == driver.NAVIGATION_TIMEOUT_SEC
        assert spec["expected_reasons"] == list(
            injection.CATEGORY_EXPECTED_REASONS["navigation_failure"])
    placement = [spec for spec in first if spec["category"] == "placement_failure"]
    for spec in placement:
        assert spec["blocker"]["name"] == "stage8_delivery_blocker"
        assert spec["expected_reasons"] == list(
            injection.CATEGORY_EXPECTED_REASONS["placement_failure"])


def test_unreachable_goal_is_a_single_injected_waypoint():
    goal = (2.9, 3.6, 0.0)
    assert injection.unreachable_goal_waypoints(goal) == [goal]


def test_grasp_root_cause_prefers_stage6_terminal():
    report = {
        "closed_loop": {"carry": {"grasp": {
            "failure_reasons": ["no_candidate_with_reachable_ik"]}}},
        "grasp_attempts": [{
            "failure_reasons": ["no_candidate_with_reachable_ik"]}],
    }
    assert injection.grasp_root_cause(report) == "no_candidate_with_reachable_ik"
    assert injection.grasp_root_cause({}) is None


def test_reason_matches_named_prefix_families():
    expected = ["closed_loop:place_plan_rejected:*"]
    assert injection.reason_matches(
        "closed_loop:place_plan_rejected:preplace_collision_audit", expected)
    assert not injection.reason_matches(
        "closed_loop:independent_release_verification_failed", expected)
    assert injection.reason_matches(
        "approach_failed:mujoco_safety_stop",
        ["approach_failed:unreachable_goal", "approach_failed:mujoco_safety_stop"])


def test_derive_blocked_delivery_keeps_object_and_adds_blocker(tmp_path):
    frozen = derivation.DEFAULT_FROZEN
    frozen_hash_before = derivation.sha256(frozen / "scene.xml")
    out = tmp_path / "blocked_delivery"
    record = derivation.derive(
        frozen, driver.SOURCE_MANIFEST, out, case="placement_failure",
        blocker=injection.DEFAULT_DELIVERY_BLOCKER)
    assert record["blocker_validation"]["ok"] is True
    assert record["edits"][0]["operation"] == "add_static_box"
    assert record["frozen_scene_sha256"] == frozen_hash_before
    assert derivation.sha256(frozen / "scene.xml") == frozen_hash_before
    # The object keeps the frozen baseline position.
    frozen_position = derivation._frozen_object_position(frozen)
    assert record["new_position_world_m"] == frozen_position
    root = derivation.ET.parse(out / "scene.xml").getroot()
    world = root.find("worldbody")
    body = world.find(
        "body[@name='stage8_delivery_blocker']")
    assert body is not None
    geom = body.find("geom[@name='stage8_delivery_blocker_geom']")
    assert geom is not None
    assert geom.get("type") == "box"
    assert [float(value) for value in geom.get("size").split()] == \
           list(injection.DEFAULT_DELIVERY_BLOCKER["half_size_m"])


def test_delivery_blocker_validation_rejects_bad_geometry():
    bad = {"name": "bad", "center_world_m": (0.0, 0.0, 0.0),
           "half_size_m": (0.1, 0.1, 0.1)}
    result = injection.validate_delivery_blocker(bad)
    assert result["ok"] is False
    assert result["errors"]


def test_summarize_place_candidates_keeps_contact_evidence():
    probe = {"candidates": [
        {"base_xyyaw": [-1.3, 3.6, 3.14],
         "navigation": {"accepted": False, "reason": "robot_environment_contact",
                        "bodies": ["thesis_object", "stage8_delivery_blocker"],
                        "distance_m": -0.053},
         "release_rejected": None},
        {"base_xyyaw": [-1.3, 2.8, 3.14],
         "navigation": {"accepted": True},
         "release_rejected": None},
    ]}
    summary = injection.summarize_place_candidates(probe)
    assert summary[0]["accepted"] is False
    assert summary[0]["bodies"] == ["thesis_object", "stage8_delivery_blocker"]
    assert summary[0]["distance_m"] == -0.053
    assert summary[1]["accepted"] is True
    assert injection.summarize_place_candidates(None) is None


def test_derived_config_overrides_only_nominal_pose(tmp_path):
    frozen = derivation.DEFAULT_FROZEN / "runtime.yaml"
    before = frozen.read_bytes()
    document = stage7_bridge_params.build(
        frozen, stage7_bridge_params.STAGE7_LEFT_ARM_PARK,
        object_nominal_pose=[0.9475, 1.83, 0.943],
        pickup_pose=[0.25, 1.83, 0.0])
    parameters = document["openflex_thesis_mujoco_bridge"]["ros__parameters"]
    assert parameters["object_nominal_pose"][:3] == [0.9475, 1.83, 0.943]
    assert abs(parameters["object_nominal_pose"][3] - 3.141592653589793) < 1e-9
    mission = document["thesis_mujoco_mission_client"]["ros__parameters"]
    assert mission["pickup_observation_pose"] == [0.25, 1.83, 0.0]
    assert mission["pickup_navigation_pose"] == [0.25, 1.83, 0.0]
    # rclpy refuses YAML aliases, which yaml.safe_dump emits when the same list
    # object is assigned to two keys.  The generated config must dump clean.
    rendered = yaml.safe_dump(document, sort_keys=False)
    assert "&id" not in rendered and "*id" not in rendered
    assert frozen.read_bytes() == before