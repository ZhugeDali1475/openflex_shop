import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from audit_openflex_known_map_profile import audit  # noqa: E402


PROFILE = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml"


def test_known_map_audit_hashes_static_scene_without_runtime_identity(tmp_path, monkeypatch):
    scene = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/sim_shelf_scene.yaml"
    monkeypatch.setenv("OPENFLEX_SIM_SHELF_SCENE_CONFIG", str(scene))
    output = tmp_path / "known_map_audit.json"
    record = audit(PROFILE, root=ROOT, output=output)
    assert output.is_file()
    assert record["assets"]["navigation_map"]["sha256"]
    assert record["assets"]["static_scene"]["sha256"]
    assert record["viewpoints"]
    assert record["target_pose_used"] is False
    assert record["mujoco_object_id_used"] is False
    assert record["oracle_used"] is False
    assert record["profile"]["profile_id"] == "retail_known_map_l1_v4_v9_mid360_floor"
    assert len(record["viewpoints"]) >= 4
    saved = json.loads(output.read_text(encoding="utf-8"))

    def keys(value):
        if isinstance(value, dict):
            for key, child in value.items():
                yield key
                yield from keys(child)
        elif isinstance(value, list):
            for child in value:
                yield from keys(child)

    assert "object_id" not in set(keys(saved))
    assert "mujoco_object_id" not in set(keys(saved))


def test_known_map_audit_never_overwrites(tmp_path, monkeypatch):
    scene = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/sim_shelf_scene.yaml"
    monkeypatch.setenv("OPENFLEX_SIM_SHELF_SCENE_CONFIG", str(scene))
    output = tmp_path / "known_map_audit.json"
    audit(PROFILE, root=ROOT, output=output)
    with pytest.raises(FileExistsError):
        audit(PROFILE, root=ROOT, output=output)

