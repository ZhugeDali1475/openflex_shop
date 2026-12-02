"""ROS-free integration: online-style observation -> v9 plan-only grasp request."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from generate_openflex_v9_shelf_scene import build_document  # noqa: E402
from openflex_roboos_bridge.target_observation import TargetObservation  # noqa: E402
from openflex_roboos_bridge.visual_grasp_input import VisualGraspPointCloudInput  # noqa: E402
from openflex_roboos_bridge.visual_grasp_moveit import build_moveit_plan  # noqa: E402
from openflex_roboos_bridge.visual_grasp_planning import GraspCandidatePose  # noqa: E402
from openflex_roboos_bridge.visual_grasp_scene import build_visual_grasp_plan_request  # noqa: E402
import yaml  # noqa: E402

CAMERA_FRAME = "thesis_head_color_optical_frame"
FROZEN = (
    ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config"
    / "l1_e1_scene_target_frozen.yaml"
)


def _observation():
    return TargetObservation(
        perception_track_id="track_online_red_001", task_target="red", color="red",
        bbox_px=(100, 120, 140, 160), position_camera_xyz=(0.02, -0.03, 0.60),
        position_map_xyz=(1.10, 1.90, 0.86), depth_valid_fraction=0.97,
        timestamp_sec=100.0, camera_frame=CAMERA_FRAME, map_frame="map",
        tf_valid=True, confidence=0.8,
        metadata={"arm_name": "right", "source": "online_red_detection"},
    )


def _visual_input(observation):
    product = np.zeros((200, 3), dtype=np.float32)
    product[:, 0] = np.linspace(-0.02, 0.02, 200)
    product[:, 1] = np.linspace(-0.03, 0.03, 200)
    product[:, 2] = np.linspace(0.55, 0.65, 200)
    scene = np.zeros((150, 3), dtype=np.float32)
    return VisualGraspPointCloudInput(observation, product, scene, CAMERA_FRAME, 100.0)


def test_v9_scene_request_has_target_plus_shelf_and_no_identity():
    frozen = yaml.safe_load(FROZEN.read_text(encoding="utf-8"))
    scene = build_document(frozen)
    observation = _observation()
    visual_input = _visual_input(observation)
    candidate = GraspCandidatePose(
        candidate_id="online_candidate_0", position_camera_xyz=(0.02, -0.03, 0.60),
        quaternion_xyzw=(0.0, 0.0, 0.0, 1.0), score=0.5, required_width_m=0.05)
    request = build_visual_grasp_plan_request(
        visual_input, planning_frame="map", shelf_scene=scene,
        tf_parent_frame="map", tf_child_frame=CAMERA_FRAME,
        tf_translation_xyz=(0.5, 1.9, 1.2), tf_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        candidates=[candidate], joint_names=("j1", "j2"), joint_positions=(0.1, 0.2),
        target_padding_m=0.01)
    assert len(request.static_obstacles_planning) == 6
    payload = request.to_planning_payload()
    # target volume plus 6 shelf boxes, and no simulator identity anywhere
    assert payload["object_memory_used"] is False
    assert payload["oracle_input"] is False
    assert set(payload["collision_scene"]) == {"target_aabb", "static_obstacles"}
    assert len(payload["collision_scene"]["static_obstacles"]) == 6


def test_v9_moveit_binding_is_plan_only_and_identity_free():
    frozen = yaml.safe_load(FROZEN.read_text(encoding="utf-8"))
    scene = build_document(frozen)
    observation = _observation()
    visual_input = _visual_input(observation)
    candidate = GraspCandidatePose(
        candidate_id="online_candidate_0", position_camera_xyz=(0.02, -0.03, 0.60),
        quaternion_xyzw=(0.0, 0.0, 0.0, 1.0), score=0.5, required_width_m=0.05)
    request = build_visual_grasp_plan_request(
        visual_input, planning_frame="map", shelf_scene=scene,
        tf_parent_frame="map", tf_child_frame=CAMERA_FRAME,
        tf_translation_xyz=(0.5, 1.9, 1.2), tf_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        candidates=[candidate], joint_names=("j1", "j2"), joint_positions=(0.1, 0.2))
    binding = build_moveit_plan(request, move_group_parameters={
        "allow_trajectory_execution": False, "moveit_manage_controllers": False})
    payload = binding.to_dict()
    assert payload["plan_only"] is True
    assert payload["trajectory_execution"] is False
    assert payload["robot_motion_executed"] is False
    assert payload["object_memory_used"] is False
    # 1 visual target volume + 6 shelf boxes, all in the planning frame
    assert len(payload["scene_diff"]) == 7
    assert all(box["frame_id"] == "map" for box in payload["scene_diff"])
    assert payload["scene_diff"][0]["id"].startswith("visual_target_")


def test_target_volume_is_derived_from_product_cloud():
    frozen = yaml.safe_load(FROZEN.read_text(encoding="utf-8"))
    scene = build_document(frozen)
    observation = _observation()
    visual_input = _visual_input(observation)
    candidate = GraspCandidatePose(
        candidate_id="c0", position_camera_xyz=(0.0, 0.0, 0.6),
        quaternion_xyzw=(0.0, 0.0, 0.0, 1.0))
    request = build_visual_grasp_plan_request(
        visual_input, planning_frame="map", shelf_scene=scene,
        tf_parent_frame="map", tf_child_frame=CAMERA_FRAME,
        tf_translation_xyz=(0.0, 0.0, 0.0), tf_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        candidates=[candidate], joint_names=("j1",), joint_positions=(0.0,))
    low = request.target_aabb_planning.min_xyz
    high = request.target_aabb_planning.max_xyz
    # cloud spans ~0.04 x 0.06 x 0.10 in camera frame with identity transform
    assert high[0] - low[0] == __import__("pytest").approx(0.04, abs=1e-3)
    assert high[2] - low[2] == __import__("pytest").approx(0.10, abs=1e-3)
