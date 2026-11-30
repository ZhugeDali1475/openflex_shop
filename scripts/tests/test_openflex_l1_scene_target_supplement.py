import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from audit_openflex_l1_scene_target_supplement import audit  # noqa: E402


def test_scene_target_supplement_is_complete_but_not_frozen():
    report = audit()
    assert report["status"] == "draft_not_frozen"
    assert report["formal_execution_allowed"] is False
    assert report["conditions"] == 36
    assert report["initial_state_resolved"] is False
    assert all(report["checks"].values())


def test_scene_target_supplement_hash_is_stable():
    first = audit()
    second = audit()
    assert first["geometry_sha256"] == second["geometry_sha256"]
    assert first["supplement_sha256"] == second["supplement_sha256"]
