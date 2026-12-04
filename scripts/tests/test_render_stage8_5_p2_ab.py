"""ROS-free test for the Stage-8.5 P2 A/B report renderer."""

import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import render_stage8_5_p2_ab as p2  # noqa: E402


def _write(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document))


def _result(ok, outcome, err=None, reasons=None):
    return {
        "fail_closed": not ok,
        "failure_reasons": reasons or [],
        "navigation": {
            "ok": ok, "outcome": outcome,
            "error": {"distance_m": err, "dyaw_deg": -0.46 if err is not None else None}
                     if err is not None else {},
            "waypoint_count": 4 if err is not None else None,
            "elapsed_sec": 39.0 if err is not None else 173.0,
            "named_failures": [outcome] if not ok else [],
        },
        "window_check": {"inside_manipulation_window": ok},
    }


def test_p2_report_keeps_both_arms_and_names_failures(tmp_path):
    _write(tmp_path / "baseline" / "run_1" / "result.json",
           _result(True, "arrived", err=0.0072))
    _write(tmp_path / "nav2" / "run_1" / "result.json",
           _result(False, "navigation_cancelled", reasons=["navigation_cancelled"]))
    (tmp_path / "nav2" / "run_2").mkdir(parents=True)
    (tmp_path / "nav2" / "run_2" / "result.json").write_text(
        "nav2 stack did not reach active lifecycle / map TF\n")
    report = p2.render(tmp_path)
    assert "| baseline | 1 / 1 | 1.000 |" in report
    assert "| nav2 | 0 / 2 | 0.000 |" in report
    assert "navigation_cancelled" in report
    assert "stack_unavailable" in report
