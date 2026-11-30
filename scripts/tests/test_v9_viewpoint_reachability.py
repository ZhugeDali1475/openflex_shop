from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from audit_openflex_v9_viewpoint_reachability import audit  # noqa: E402


PROFILE = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml"


def test_frozen_map_audit_uses_nav2_trinary_semantics_and_all_viewpoints(tmp_path):
    report = audit(PROFILE, root=ROOT, footprint=(0.46, 0.45, 0.02),
                   output=tmp_path / "viewpoint_audit.json")
    assert len(report["viewpoints"]) == 12
    # The rebuilt frozen map covers every stand center and full padded footprint.
    assert {item["center_state"] for item in report["viewpoints"]} == {"free"}
    assert all(item["footprint_state"] in {"free", "unknown", "occupied"}
               for item in report["viewpoints"])
    states = {item["footprint_state"] for item in report["viewpoints"]}
    assert sum(item["footprint_state"] == "free" for item in report["viewpoints"]) == 12
    assert sum(item["footprint_state"] == "unknown" for item in report["viewpoints"]) == 0
    assert "occupied" not in states
    assert report["physical_verification"] is False
    assert report["simulator_state_used"] is False
