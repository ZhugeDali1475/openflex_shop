import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from openflex_roboos_bridge.known_map_contract import (  # noqa: E402
    KnownMapError,
    load_known_map_profile,
)


PROFILE = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml"


@pytest.fixture(autouse=True)
def runtime_scene_environment(monkeypatch):
    scene = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/sim_shelf_scene.yaml"
    monkeypatch.setenv("OPENFLEX_SIM_SHELF_SCENE_CONFIG", str(scene))


def test_known_map_profile_is_frozen_and_has_no_target_prior():
    profile = load_known_map_profile(PROFILE)
    profile.validate()
    data = profile.to_dict()
    assert data["profile_id"] == "retail_known_map_l1_v4_v9_mid360_floor"
    assert data["map_id"].startswith("retail_fixture_sim_static_shelf_v9_")
    assert data["map_version"] == 4
    assert data["frozen"] is True
    assert data["frame_id"] == "map"
    assert data["target_pose_available"] is False
    assert data["mujoco_object_id_available"] is False
    assert data["viewpoint"]["source"] == "static_shelf_geometry"


def test_known_map_profile_validates_frozen_scene_and_builds_viewpoints():
    profile = load_known_map_profile(PROFILE)
    profile.validate_files(root=ROOT)
    viewpoints = profile.build_viewpoints(root=ROOT)
    assert len(viewpoints) >= 4
    assert any("shelf_group_1" in viewpoint.viewpoint_id for viewpoint in viewpoints)
    assert any("thesis_shelf" in viewpoint.viewpoint_id for viewpoint in viewpoints)
    assert all(viewpoint.viewpoint_id.startswith("shelf_view_") for viewpoint in viewpoints)


def test_known_map_navigation_coverage_accepts_free_full_footprints():
    profile = load_known_map_profile(PROFILE)
    report = profile.navigation_coverage(root=ROOT)
    assert report["summary"] == {"free": 12, "unknown": 0, "occupied": 0}
    # Every complete padded footprint is free, so the fail-closed startup gate
    # must accept the frozen profile instead of rejecting it.
    assert profile.validate_navigation_coverage(root=ROOT)["summary"] == report["summary"]


def test_known_map_navigation_coverage_gate_stays_fail_closed():
    profile = load_known_map_profile(PROFILE)
    # An oversized footprint reaches off the observed free corridor, so the
    # fail-closed startup gate must refuse the mission.
    huge = {"half_length_m": 1.5, "half_width_m": 1.5, "footprint_padding_m": 0.02}
    report = profile.navigation_coverage(root=ROOT, **huge)
    assert report["summary"] != {"free": 12, "unknown": 0, "occupied": 0}
    with pytest.raises(KnownMapError, match="complete viewpoints"):
        profile.validate_navigation_coverage(root=ROOT, **huge)


@pytest.mark.parametrize("field,value", [
    ("target_pose", [1.0, 2.0, 0.8]),
    ("mujoco_object_id", "thesis_item_01"),
    ("nominal_pose_xyzyaw", [1.0, 2.0, 0.8, 0.0]),
])
def test_target_priors_are_rejected(tmp_path, field, value):
    data = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    data["mission"][field] = value
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(KnownMapError, match="target prior"):
        load_known_map_profile(path)


def test_known_map_requires_frozen_semantics_only_profile(tmp_path):
    data = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    data["map"]["frozen"] = False
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(KnownMapError, match="frozen"):
        load_known_map_profile(path)


def test_localization_quality_is_fail_closed():
    profile = load_known_map_profile(PROFILE)
    with pytest.raises(KnownMapError):
        profile.validate_localization({"converged": False})
    profile.validate_localization({"converged": True, "localization_healthy": True,
                                  "position_rmse_m": 0.01, "yaw_rmse_rad": 0.01})


def test_known_map_profile_names_route_unreachable_group1_stands():
    profile = load_known_map_profile(PROFILE)
    report = profile.validate_navigation_reachability(root=ROOT)
    # The complete-footprint gate still passes for all 12 stands ...
    assert report["summary"] == {"free": 12, "unknown": 0, "occupied": 0}
    # ... but route reachability splits the six reachable thesis stands from the
    # six named route-unreachable shelf_group_1 back-pocket stands.
    reachable = report["route_reachability"]["reachable_viewpoints"]
    unreachable = report["route_reachability"]["route_unreachable_viewpoints"]
    assert len(reachable) == 6 and len(unreachable) == 6
    assert all("thesis_shelf" in vid for vid in reachable)
    assert all("shelf_group_1" in vid for vid in unreachable)


def test_reachable_viewpoints_excludes_route_unreachable_stands():
    profile = load_known_map_profile(PROFILE)
    ids = [viewpoint.viewpoint_id for viewpoint in profile.reachable_viewpoints(root=ROOT)]
    assert len(ids) == 6
    assert all("shelf_group_1" not in vid for vid in ids)
    report = profile.validate_navigation_reachability(root=ROOT)
    assert ids == report["route_reachability"]["reachable_viewpoints"]


def test_route_unreachable_ids_must_be_generated(tmp_path):
    data = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    data["viewpoint"]["route_unreachable_viewpoints"] = ["shelf_view_ghost_00"]
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    profile = load_known_map_profile(path)
    with pytest.raises(KnownMapError, match="does not generate"):
        profile.validate_navigation_reachability(root=ROOT)


def test_profile_without_unreachable_names_keeps_every_stand_reachable(tmp_path):
    data = yaml.safe_load(PROFILE.read_text(encoding="utf-8"))
    data["viewpoint"].pop("route_unreachable_viewpoints", None)
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    profile = load_known_map_profile(path)
    report = profile.validate_navigation_reachability(root=ROOT)
    assert report["route_reachability"]["route_unreachable_viewpoints"] == []
    assert len(report["route_reachability"]["reachable_viewpoints"]) == 12

