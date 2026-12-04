"""ROS-free tests for the Stage-8.5 Wave-3 matrix builder.

The important property is that the builder's output is *auditable* by
``audit_stage8_matrix.py``: every cell's ``result.json`` must carry the same
``attribution_ok`` / ``end_to_end_success`` / ``fail_closed`` that the summary
row records, and the summary totals must equal what the auditor recomputes.
These tests build a synthetic P2/P3 tree and check exactly that, plus the
outcome-to-terminal mapping.
"""

import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import build_stage8_5_wave3 as wave3  # noqa: E402
import probe_mobile_cerebellum_p3 as p3  # noqa: E402


def _write(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document))


def _nav2_result(outcome="arrived", ok=True, fail_closed=False):
    return {
        "fail_closed": fail_closed,
        "navigation": {
            "ok": ok, "outcome": outcome, "target_xyyaw": [-1.3, 3.55, 3.228859117],
            "measured_xyyaw": [-1.2993, 3.5429, 3.2288],
            "error": {"distance_m": 0.007, "dyaw_deg": -0.46},
            "waypoint_count": 4, "failed_segment": None,
        },
        "window_check": {"inside_manipulation_window": ok},
    }


def _record(delta, outcome):
    return {"delta": {"dx_m": delta[0], "dy_m": delta[1], "dyaw_rad": delta[2]},
            "outcome": outcome, "steps": [{"dx_m": 0.0}] if outcome not in (
                "adjust_limit_not_recovered",) else [{"dx_m": 0.1}],
            "reached_xyyaw": [-1.3, 3.55, 3.228859117]}


def _p3_doc(records):
    return {"records": records}


def _build_fixture(tmp_path):
    p2 = tmp_path / "p2"
    # baseline arm: 3 successful arrivals.
    for r in (1, 2, 3):
        _write(p2 / "baseline" / f"run_{r}" / "result.json", _nav2_result())
    # nav2 arm: one arrival, one plain-text "stack unavailable" marker, one abort.
    _write(p2 / "nav2" / "run_1" / "result.json", _nav2_result())
    (p2 / "nav2" / "run_2").mkdir(parents=True)
    (p2 / "nav2" / "run_2" / "result.json").write_text(
        "nav2 stack did not expose /navigate_to_pose\n")
    _write(p2 / "nav2" / "run_3" / "result.json",
           _nav2_result(outcome="navigation_aborted", ok=False, fail_closed=True))

    p3 = tmp_path / "p3"
    docking = [
        _record([0.02, 0.0, 0.0], "recovered_ik_feasible"),
        _record([0.05, 0.0, 0.0], "ik_ok_without_adjust"),
        _record([0.10, 0.0, 0.0], "recovered_ik_feasible"),
    ]
    boundary = [
        _record([0.10, 0.10, 0.0], "adjust_limit_not_recovered"),
        _record([0.10, 0.10, math.radians(5.0)], "outside_p0_sampling"),
        _record([0.10, 0.0, 0.0], "recovered_ik_feasible"),
    ]
    _write(p3 / "exact_delivery_steps2" / "result.json", _p3_doc(docking))
    _write(p3 / "exact_delivery_steps1" / "result.json", _p3_doc(boundary))
    return p2, p3


def _audit_recompute(output):
    cells = []
    for path in sorted(output.glob("*/result.json")):
        matrix = json.loads(path.read_text())["matrix"]
        cells.append(matrix)
    return {
        "denominator": len(cells),
        "end_to_end_success": sum(int(bool(c["end_to_end_success"])) for c in cells),
        "fail_closed": sum(int(bool(c["fail_closed"])) for c in cells),
        "attribution_ok": sum(int(bool(c["attribution_ok"])) for c in cells),
    }


def test_matrix_block_carries_attribution_ok():
    block = wave3._matrix("cat", "cat#1", 1, "m", ["a", "b"], "a", True, False,
                          "obj", "evidence")
    assert block["attribution_ok"] is True
    block2 = wave3._matrix("cat", "cat#2", 1, "m", ["a"], "z", False, True,
                           "obj", "evidence")
    assert block2["attribution_ok"] is False


def test_nav_cells_name_unavailable_stack_and_invalid_json(tmp_path):
    p2, _ = _build_fixture(tmp_path)
    baseline = dict(wave3._nav_cells(p2, "baseline", "deterministic_baseline",
                                     "baseline_stack_unavailable"))
    nav2 = dict(wave3._nav_cells(p2, "nav2", "nav2_truth_tf",
                                 "nav2_stack_unavailable"))
    assert baseline["nav_backend_ab#baseline_1"]["observed_reason"] == "arrived"
    assert baseline["nav_backend_ab#baseline_1"]["end_to_end_success"] is True
    run1 = nav2["nav_backend_ab#nav2_1"]
    run2 = nav2["nav_backend_ab#nav2_2"]
    run3 = nav2["nav_backend_ab#nav2_3"]
    assert run1["observed_reason"] == "arrived" and run1["end_to_end_success"]
    assert run2["observed_reason"] == "nav2_stack_unavailable"
    assert run2["fail_closed"] is True and not run2["end_to_end_success"]
    assert run3["observed_reason"] == "navigation_aborted"
    assert run3["attribution_ok"] is True


def test_navigation_cancelled_is_attributed(tmp_path):
    # The observed final-approach failure is navigation_cancelled; it is a named
    # terminal in the pre-registered navigation vocabulary, so attribution holds.
    p2 = tmp_path / "p2"
    _write(p2 / "nav2" / "run_1" / "result.json",
           _nav2_result(outcome="navigation_cancelled", ok=False, fail_closed=True))
    cells = dict(wave3._nav_cells(p2, "nav2", "nav2_truth_tf",
                                  "nav2_stack_unavailable"))
    cell = cells["nav_backend_ab#nav2_1"]
    assert cell["observed_reason"] == "navigation_cancelled"
    assert cell["fail_closed"] is True
    assert cell["attribution_ok"] is True


def test_p3_cells_map_outcomes_to_named_terminals(tmp_path):
    _, p3 = _build_fixture(tmp_path)
    docking = dict(wave3._p3_cells(
        p3, "docking_error", wave3.DOCKING_CELLS, "exact_delivery_steps2", "obj"))
    boundary = dict(wave3._p3_cells(
        p3, "base_pose_perturbation", wave3.BOUNDARY_CELLS,
        "exact_delivery_steps1", "obj"))
    assert docking["docking_error#1"]["observed_reason"] == "ik_recovered"
    assert docking["docking_error#2"]["observed_reason"] == "ik_recovered"
    assert docking["docking_error#3"]["end_to_end_success"] is True
    assert boundary["base_pose_perturbation#1"]["observed_reason"] == \
        "docking_residual_exceeded"
    assert boundary["base_pose_perturbation#1"]["fail_closed"] is True
    assert boundary["base_pose_perturbation#2"]["observed_reason"] == \
        "outside_p0_sampling"
    assert boundary["base_pose_perturbation#3"]["end_to_end_success"] is True


def test_summary_matches_auditor_recompute(tmp_path):
    p2, p3 = _build_fixture(tmp_path)
    output = tmp_path / "out"
    summary = wave3.main(["--p2-root", str(p2), "--p3-root", str(p3),
                          "--output", str(output)])
    recomputed = _audit_recompute(output)
    for key in ("denominator", "end_to_end_success", "fail_closed",
                "attribution_ok"):
        assert summary[key] == recomputed[key], key
    assert summary["denominator"] == 12  # 3 baseline + 3 nav2 + 3 docking + 3 boundary

    # Every summary row must equal its cell's matrix block on the audited keys.
    on_disk = {}
    for path in sorted(output.glob("*/result.json")):
        block = json.loads(path.read_text())["matrix"]
        on_disk[block["cell_id"]] = block
    for row in summary["rows"]:
        block = on_disk[row["cell_id"]]
        for key in ("observed_reason", "attribution_ok", "end_to_end_success",
                    "fail_closed"):
            assert row[key] == block[key], (row["cell_id"], key)

    assert summary["wave"] == 3
    assert summary["claim_level"] == "sub_skill_navigation_and_docking"
