import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from openflex_l1_results import initialize_rows, validate_result  # noqa: E402


@pytest.fixture
def rows():
    return initialize_rows(ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_core_experiment_protocol.yaml")


def test_initializer_records_only_explicit_not_run_rows(rows):
    assert len(rows) == 1568
    assert all(row["status"] == "not_run" for row in rows)
    assert all(row["observation"] is None and row["provenance"] is None for row in rows)
    manifest = {row["trial_id"]: row for row in rows}
    validate_result(rows[0], manifest[rows[0]["trial_id"]])


def test_observed_result_requires_full_metrics_and_provenance(rows):
    row = dict(rows[0])
    manifest = dict(row)
    row.update(status="observed", observation={}, provenance={})
    with pytest.raises(ValueError, match="missing metrics"):
        validate_result(row, manifest)


def test_result_cannot_smuggle_simulator_identity(rows):
    row = dict(rows[0])
    row["debug"] = {"object_id": "item_1"}
    with pytest.raises(ValueError, match="forbidden"):
        validate_result(row, rows[0])


def test_not_run_cannot_claim_fake_observation(rows):
    row = dict(rows[0])
    row["observation"] = {"ik_status": "success"}
    with pytest.raises(ValueError, match="must not contain"):
        validate_result(row, rows[0])
