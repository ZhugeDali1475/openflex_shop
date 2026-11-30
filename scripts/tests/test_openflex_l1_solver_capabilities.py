import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from audit_openflex_l1_solver_capabilities import audit  # noqa: E402


def test_solver_capability_audit_does_not_alias_unsupported_ablations():
    report = audit()
    assert report["methods"]["hierarchical_routed"]["supported"] is True
    assert report["methods"]["hierarchical_no_route"]["supported"] is True
    assert report["methods"]["direct_full_space"]["supported"] is True
    assert report["methods"]["hierarchical_no_analytic_correction"]["supported"] is True
    assert report["all_protocol_methods_supported"] is True


def test_routing_ablation_preserves_default_routed_configuration():
    config = (ROOT / "openflex_ws/src/openflex_integrated/openarmx_integrated_moveit_config/config/kinematics.yaml").read_text(encoding="utf-8")
    assert config.count("stage_zero_routing_enabled: true") == 2
    assert config.count("stage_c_analytic_correction_enabled: true") == 2
