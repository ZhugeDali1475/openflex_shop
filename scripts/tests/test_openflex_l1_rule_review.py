from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from audit_openflex_l1_rule_review import review  # noqa: E402


def test_rule_review_has_no_blocking_geometry_findings_after_v9_migration():
    report = review()
    assert report["review_status"] == "review_pending_manual_approval"
    assert report["formal_execution_allowed"] is False
    assert report["can_freeze"] is False
    assert report["findings"] == []
    assert report["checks"]["no_blocking_geometry_findings"]


def test_non_blocking_arithmetic_and_source_checks_pass():
    report = review()
    assert report["checks"]["target_orientation_unit"]
    assert report["checks"]["target_height_offsets_consistent"]
    assert report["checks"]["targets_within_safe_envelope"]
    assert report["checks"]["source_geometry_matches_supplement"]
    assert report["checks"]["success_gate_plan_only_and_collision_checked"]


def test_review_reports_non_binding_remediation_options():
    report = review()
    options = {item["name"]: item for item in report["remediation_options"]}
    assert options["translate_adjacent_box_frontward"]["maximum_m_for_declared_clearance"] > 0.0
    assert options["shrink_adjacent_box_depth"]["maximum_m_for_declared_clearance"] > 0.0
    assert options["move_far_target_forward"]["maximum_m_for_declared_clearance"] > 0.0
