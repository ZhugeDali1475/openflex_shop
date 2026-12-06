"""ROS-free contract tests for the skill-layer ``search_and_pick`` composition.

Stage 8.6 wires the natural-language composite skill onto the v9 pure-vision
chain *inside* the formal skill layer::

    SearchSkill (in-process v9 ActiveSearch)
        -> ManipulationSkill.visual_grasp (Stage-6 subprocess, frozen probe)
        -> PlaceSkill (frozen place probe)
        -> search_and_pick_result composition

Only the ROS-free fold (:meth:`SearchSkill._compose`) is exercised here: a
genuinely unique pure-vision observation *and* an independently verified Stage-6
attachment *and* a verified placement are required for ``success=true``; anything
else is fail-closed and named, and the simulator ``object_id`` can never appear.
"""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from openflex_roboos_bridge.search_skill import SearchSkill  # noqa: E402
from openflex_roboos_bridge.search_and_pick_result import (  # noqa: E402
    SearchAndPickContractError,
)


ARGUMENTS = {"request_id": "r1", "query": "红色商品", "color": "red", "timeout_sec": 600.0}


def observation(track="track_8a67dd56908d_color_red_2"):
    return {
        "perception_track_id": track,
        "task_target": "红色商品",
        "color": "red",
        "bbox_px": [1, 2, 3, 4],
        "position_camera_xyz": [0.0, 0.0, 0.9],
        "position_map_xyz": [0.9122, 0.5344, 0.9566],
        "depth_valid_fraction": 0.77,
        "timestamp_sec": 1.0,
        "camera_frame": "thesis_head_color_optical_frame",
        "map_frame": "map",
        "tf_valid": True,
        "confidence": 0.99,
        "source": "rgbd_visual_observation",
        "mujoco_object_id": None,
        "physical_verification": False,
    }


def found_report():
    return {
        "outcome": "found",
        "finished": True,
        "detail": "unique red candidate",
        "viewpoints_total": 6,
        "viewpoints_observed": 1,
        "history": [],
        "color": "red",
        "map_profile": {"profile_id": "known_map_v9"},
    }


def grasp(verified=True):
    return {"grasp_verified": verified, "transport_safe": True,
            "attachment_evidence_valid": True, "attached_arm": "right",
            "fail_closed": False, "evaluation_ref": "runs/r1/stage6_visual_grasp/result.json"}


def place(success=True):
    return {"status": "succeeded" if success else "failed", "success": success,
            "detail": "" if success else "post-retreat placement disagreed",
            "stopped_confirmed": True, "place_verified": success}


def compose(*, search_report=None, obs=None, grasp_summary=None, place_outcome=None,
            detail="", stopped=True):
    return SearchSkill._compose(
        object.__new__(SearchSkill), ARGUMENTS,
        search_report if search_report is not None else found_report(),
        obs if obs is not None else observation(),
        grasp_summary if grasp_summary is not None else grasp(),
        place_outcome if place_outcome is not None else place(),
        detail, stopped)


def test_verified_observation_grasp_and_place_authorize_the_composite():
    result = compose()
    assert result["success"] is True
    search = result["search"]
    assert search["outcome"] == "authorized"
    assert search["attachment_verified"] is True
    assert search["perception_track_id"] == "track_8a67dd56908d_color_red_2"
    assert search["selected_object_id"] is None
    assert search["grasp"] == {
        "grasp_verified": True, "transport_safe": True,
        "attachment_evidence_valid": True,
        "backend": "skill_layer_stage6_visual_grasp_then_place_skill_NOT_PHYSICAL",
        "attached_arm": "right",
        "evaluation_ref": "runs/r1/stage6_visual_grasp/result.json",
        "physical_verification": False,
    }
    assert result["physical_verification"] is False


def test_found_image_without_a_verified_place_is_named_and_fail_closed():
    result = compose(place_outcome=place(success=False))
    assert result["success"] is False
    assert result["search"]["outcome"] == "grasp_backend_failed"
    assert result["failure_reasons"] == ["grasp_backend:attachment_not_verified"]


def test_search_failure_is_folded_onto_a_named_reason_without_grasp():
    report = {"outcome": "not_found", "finished": True, "detail": "no unique target",
              "viewpoints_total": 6, "viewpoints_observed": 6, "history": [],
              "color": "red", "map_profile": None}
    result = compose(search_report=report, obs=None, grasp_summary=None, place_outcome=None)
    assert result["success"] is False
    assert result["search"]["outcome"] == "target_absent"
    assert result["search"]["selected_object_id"] is None


def test_stopped_not_confirmed_never_authorizes():
    result = compose(stopped=False)
    assert result["success"] is False
    assert "stopped_not_confirmed" in result["failure_reasons"]


def test_simulator_identity_in_the_observation_is_a_hard_contract_violation():
    leaked = dict(observation(), object_id="thesis_item_01")
    with pytest.raises(SearchAndPickContractError):
        compose(obs=leaked)
