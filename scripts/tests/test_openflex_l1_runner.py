import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from audit_openflex_l1_protocol import audit  # noqa: E402
from openflex_l1_runner import L1Budget, run_batch, write_results  # noqa: E402


class GoodBackend:
    def solve(self, row, budget):
        assert budget.wall_time_sec == 2.0
        if row["experiment"].startswith("E1_"):
            observation = {
                "ik_status": "success", "trajectory_validation_status": "valid",
                "failure_stage": "none", "elapsed_sec": 0.2,
                "arm_joint_delta_l2": 0.1, "lift_delta_m": 0.02,
                "base_translation_m": 0.03, "base_yaw_delta_rad": 0.01,
                "collision_free": True, "budget_exhausted": False,
            }
        else:
            observation = {
                "selected_station_id": "station_01", "selected_arm": "right",
                "selected_lift_band": "middle", "arrival_reachable": True,
                "manipulation_feasible": True, "approach_path_valid": True,
                "retreat_path_valid": True, "planning_calls": 2,
                "elapsed_sec": 0.2, "failure_stage": "none",
            }
        return {"observation": observation, "provenance": {
            "backend": "fake_moveit_plan_only", "code_revision": "test",
            "scene_hash": "scene", "start_state_hash": "state", "seed": row["seed"],
        }}


class BrokenBackend:
    def solve(self, row, budget):
        raise RuntimeError("MoveIt services unavailable")


def test_runner_preserves_manifest_order_and_common_seed():
    rows = audit()["rows"][:2]
    results = run_batch(rows, GoodBackend(), L1Budget(wall_time_sec=2.0))
    assert [row["trial_id"] for row in results] == [row["trial_id"] for row in rows]
    assert all(row["status"] == "observed" for row in results)


def test_backend_exception_becomes_counted_harness_failure():
    rows = audit()["rows"][:1]
    result = run_batch(rows, BrokenBackend(), L1Budget())[0]
    assert result["observation"]["failure_stage"] == "harness"
    assert result["status"] == "harness_failure"
    assert "unavailable" in result["error"]


def test_duplicate_manifest_ids_are_rejected():
    rows = audit()["rows"][:1]
    with pytest.raises(ValueError, match="unique"):
        run_batch([rows[0], rows[0]], GoodBackend(), L1Budget())


def test_result_writer_refuses_overwrite(tmp_path):
    path = tmp_path / "results.jsonl"
    rows = run_batch(audit()["rows"][:1], GoodBackend(), L1Budget())
    write_results(path, rows)
    with pytest.raises(FileExistsError):
        write_results(path, rows)
