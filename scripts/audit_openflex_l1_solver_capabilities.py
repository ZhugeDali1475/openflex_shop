#!/usr/bin/env python3
"""Audit which frozen E1 strategies the current IK plugin can actually select."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PLUGIN = ROOT / "openflex_ws/src/openflex_integrated/openarmx_integrated_moveit_config/src/openflex_kinematics_plugin.cpp"
HEADER = ROOT / "openflex_ws/src/openflex_integrated/openarmx_integrated_moveit_config/include/openarmx_integrated_moveit_config/openflex_kinematics_plugin.hpp"


def audit(plugin_path: Path = PLUGIN, header_path: Path = HEADER) -> dict:
    source = plugin_path.read_text(encoding="utf-8")
    header = header_path.read_text(encoding="utf-8")
    routing_switch = (
        "stage_zero_routing_enabled" in source
        and "stage_zero_routing_enabled" in header
        and "? routeStageZero(target, seed)" in source
        and ": InitialRoute::SEQUENTIAL" in source
    )
    analytic_correction_switch = (
        "stage_c_analytic_correction_enabled" in source
        and "stage_c_analytic_correction_enabled" in header
        and "if (parameters_.stage_c_analytic_correction_enabled)" in source
    )
    direct_solver = (
        "whole_body_solver_strategy" in source
        and "solveWholeBodyDirect" in source
        and "getJacobian(full_group_" in source
        and '"direct_full_space"' in source
    )
    # The names below are protocol method labels, not aliases that may be
    # silently mapped to a different algorithm.
    methods = {
        "direct_full_space": {
            "supported": direct_solver,
            "reason": "direct 11-DOF damped-least-squares strategy is exposed"
            if direct_solver else "no direct 11-DOF numerical solver strategy is exposed",
        },
        "hierarchical_no_route": {
            "supported": routing_switch,
            "reason": "Stage 0 disabled; A/B/C remain sequential" if routing_switch else "routing switch absent",
        },
        "hierarchical_routed": {
            "supported": routing_switch,
            "reason": "Stage 0 route with A/B/C fall-through" if routing_switch else "routing switch absent",
        },
        "hierarchical_no_analytic_correction": {
            "supported": analytic_correction_switch,
            "reason": "Stage C correction disabled through an explicit ablation switch"
            if analytic_correction_switch else "Stage C analytic XY/lift correction has no independent disable switch",
        },
    }
    return {
        "scope": "static_capability_audit_NOT_RESULTS",
        "plugin": str(plugin_path.relative_to(ROOT)),
        "methods": methods,
        "supported_methods": [name for name, value in methods.items() if value["supported"]],
        "all_protocol_methods_supported": all(value["supported"] for value in methods.values()),
        "passed": True,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    report = audit()
    print(json.dumps(report, ensure_ascii=False, indent=2) if args.json else
          "\n".join(f"{name}: {'SUPPORTED' if info['supported'] else 'UNSUPPORTED'} — {info['reason']}"
                    for name, info in report["methods"].items()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
