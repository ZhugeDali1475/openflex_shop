"""Offline checks for the v9 visual-grasp shelf scene generator."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

import yaml  # noqa: E402

from generate_openflex_v9_shelf_scene import build_document, shelf_boxes  # noqa: E402
from openflex_roboos_bridge.visual_grasp_scene import load_shelf_scene  # noqa: E402

FROZEN = (
    ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config"
    / "l1_e1_scene_target_frozen.yaml"
)


def _frozen():
    return yaml.safe_load(FROZEN.read_text(encoding="utf-8"))


def test_shelf_boxes_match_frozen_geometry():
    frozen = _frozen()
    shelf = frozen["scene_geometry"]["shelf"]
    boxes = shelf_boxes(frozen)
    # 1 back panel + 3 boards + 2 side walls
    assert len(boxes) == 6
    by_id = {box["id"]: box for box in boxes}
    assert by_id["v9_shelf_back"]["position"] == [float(v) for v in shelf["back_panel"]["center_m"]]
    for index, top_z in enumerate(shelf["board_top_z_m"]):
        assert by_id[f"v9_shelf_board_{index}"]["position"][2] == float(top_z)
    for index, wall_x in enumerate(shelf["side_walls"]["center_x_m"]):
        assert by_id[f"v9_shelf_side_{index}"]["position"][0] == float(wall_x)


def test_document_declares_single_frame_and_geometry_hash():
    doc = build_document(_frozen())
    assert doc["frame_id"] == "map"
    assert doc["calibrated"] is False
    assert doc["source_geometry_sha256"] == _frozen()["scene_geometry"]["geometry_sha256"]


def test_generated_document_loads_as_shelf_scene():
    scene = load_shelf_scene(build_document(_frozen()))
    assert scene.frame_id == "map"
    assert len(scene.obstacles) == 6
    assert len(scene.object_ids) == 6
    groups = {name for name, _ in scene.obstacle_groups}
    assert groups == {"shelf_shell", "shelf_boards"}
