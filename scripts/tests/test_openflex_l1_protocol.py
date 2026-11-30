import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from audit_openflex_l1_protocol import audit  # noqa: E402


def test_l1_protocol_is_frozen_and_dimensions_are_explicit():
    report = audit()
    assert report["passed"] is True
    assert report["rows_total"] == 1568
    assert report["experiments"] == {
        "E1_hierarchical_whole_body_ik": 1440,
        "E2_conditioned_stand_and_path": 128,
    }
    assert report["checks"]["no_simulation_object_identity"] is True


def test_l1_manifest_is_deterministic():
    first = audit()
    second = audit()
    assert first["manifest_sha256"] == second["manifest_sha256"]
    assert first["rows"][0]["trial_id"] == "E1_hierarchical_whole_body_ik-0001"


def test_methods_share_scenario_identity_and_seed():
    rows = audit()["rows"]
    e1 = [row for row in rows if row["experiment"] == "E1_hierarchical_whole_body_ik"]
    groups = {}
    for row in e1:
        key = tuple((name, value) for name, value in row["condition"].items() if name != "method") + (("repetition", row["repetition"]),)
        groups.setdefault(key, []).append(row)
    assert all(len(group) == 4 for group in groups.values())
    assert all(len({row["scenario_id"] for row in group}) == 1 for group in groups.values())
    assert all(len({row["seed"] for row in group}) == 1 for group in groups.values())
