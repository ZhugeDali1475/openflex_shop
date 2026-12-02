"""Offline checks for the explicit geometric grasp-candidate backend."""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from openflex_roboos_bridge.target_observation import TargetObservation  # noqa: E402
from openflex_roboos_bridge.visual_grasp_geometric import (  # noqa: E402
    VisualGraspGeometricError,
    geometric_grasp_candidates,
)
from openflex_roboos_bridge.visual_grasp_input import VisualGraspPointCloudInput  # noqa: E402

CAMERA_FRAME = "thesis_head_color_optical_frame"


def _observation():
    return TargetObservation(
        perception_track_id="track_online_red_001", task_target="red", color="red",
        bbox_px=(100, 120, 140, 160), position_camera_xyz=(0.02, -0.03, 0.60),
        position_map_xyz=(1.10, 1.90, 0.86), depth_valid_fraction=0.97,
        timestamp_sec=100.0, camera_frame=CAMERA_FRAME, map_frame="map",
        tf_valid=True, confidence=0.9,
        metadata={"arm_name": "right", "source": "online_red_detection"},
    )


def _visual_input(product, scene=None):
    observation = _observation()
    if scene is None:
        scene = np.zeros((150, 3), dtype=np.float32)
        scene[:, 2] = np.linspace(0.5, 0.7, 150)
    return VisualGraspPointCloudInput(
        observation, np.asarray(product, dtype=np.float32),
        np.asarray(scene, dtype=np.float32), CAMERA_FRAME, 100.0)


def _box_face():
    """A thin front-facing box face spanning 0.08 x 0.05 m at z=0.6."""
    xs = np.linspace(-0.04, 0.04, 20)
    ys = np.linspace(-0.025, 0.025, 12)
    grid = np.array([[x, y, 0.60] for x in xs for y in ys], dtype=np.float32)
    return grid


def test_candidates_are_identity_free_and_well_formed():
    candidates = geometric_grasp_candidates(_visual_input(_box_face()))
    assert len(candidates) == 3
    for candidate in candidates:
        assert candidate.candidate_id.startswith("geometric_grasp_")
        assert "mujoco" not in candidate.candidate_id.lower()
        assert all(math.isfinite(v) for v in candidate.position_camera_xyz)
        norm = math.sqrt(sum(v * v for v in candidate.quaternion_xyzw))
        assert abs(norm - 1.0) < 1e-9
        assert candidate.required_width_m > 0.0


def test_approach_axis_points_toward_product():
    # Product centroid on +z: the candidate must sit on the viewing ray.
    candidates = geometric_grasp_candidates(_visual_input(_box_face()))
    position = candidates[0].position_camera_xyz
    assert abs(position[0]) < 1e-6 and abs(position[1]) < 1e-6
    # approach (third column) is the unit centroid direction.
    assert abs(position[2] - 0.60) < 1e-6


def test_required_width_matches_minor_extent():
    cloud = _box_face()  # 0.08 (x) by 0.05 (y)
    candidates = geometric_grasp_candidates(_visual_input(cloud))
    # The minimum-extent in-plane direction is the 0.05 m y-axis.
    assert abs(candidates[0].required_width_m - 0.05) < 1e-3


def test_standoff_moves_candidate_towards_camera():
    base = geometric_grasp_candidates(_visual_input(_box_face()))[0]
    shifted = geometric_grasp_candidates(_visual_input(_box_face()), standoff_m=0.05)[0]
    assert shifted.position_camera_xyz[2] < base.position_camera_xyz[2]
    assert abs((base.position_camera_xyz[2] - shifted.position_camera_xyz[2]) - 0.05) < 1e-9


def test_fitting_is_deterministic():
    assert geometric_grasp_candidates(_visual_input(_box_face())) == \
           geometric_grasp_candidates(_visual_input(_box_face()))


def test_rejects_non_visual_input():
    try:
        geometric_grasp_candidates("not-a-visual-input")
    except VisualGraspGeometricError:
        return
    raise AssertionError("expected VisualGraspGeometricError")
