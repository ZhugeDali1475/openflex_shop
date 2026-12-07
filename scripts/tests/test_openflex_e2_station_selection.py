import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import openflex_e2_station_selection as e2  # noqa: E402


def _supplement():
    return e2.load_supplement()


class PredProbe:
    """Predicate-driven stand-in for the MoveIt adapter.

    ``free`` costs 1 planning call, ``endpoint`` 1, ``path`` 2 (approach+retreat).
    """

    def __init__(self, free=lambda s: False, endpoint=lambda s: False, path=lambda s: False):
        self._free = free
        self._endpoint = endpoint
        self._path = path
        self.calls = 0

    def free(self, station):
        self.calls += 1
        ok = bool(self._free(station))
        return {"free_reachable": ok}

    def endpoint(self, station):
        self.calls += 1
        ok = bool(self._endpoint(station))
        return {"manipulation_feasible": ok, "status": "success" if ok else "ik_no_solution"}

    def path(self, station):
        self.calls += 2
        ok = bool(self._path(station))
        return {"approach_path_valid": ok, "retreat_path_valid": ok,
                "statuses": {"approach": "success" if ok else "no_plan",
                             "retreat": "success" if ok else "no_plan"}}


def _match(supplement, height, depth, side, diagnostic):
    return {"target_height": height, "target_depth": depth,
            "target_side": side, "diagnostic_task": diagnostic}


def test_supplement_frozen_and_policies_exact():
    supplement = _supplement()
    assert supplement["status"] == "frozen"
    assert [entry["id"] for entry in supplement["policies"]] == list(e2.POLICIES)
    assert set(supplement["rosters"]) == {"condition_mixture", "blocked_direct_transfer"}
    assert len(e2.stations_of(supplement, "condition_mixture")) == 24
    assert len(e2.stations_of(supplement, "blocked_direct_transfer")) == 16


def test_condition_and_target_remap():
    supplement = _supplement()
    assert e2.required_band({"target_height": "low"}, supplement) == "low"
    assert e2.required_band({"target_height": "high"}, supplement) == "high"
    assert e2.lift_band_range(supplement, "low") == (-0.65, -0.35)
    pos = e2.target_position({"target_side": "left", "target_depth": "far",
                              "target_height": "high"}, supplement)
    assert pos == [1.35, 1.78, 1.36]


def test_b0_picks_fixed_station_and_reports_path():
    supplement = _supplement()
    probe = PredProbe(endpoint=lambda s: s.id == "cm_low_105_245",
                      path=lambda s: s.id == "cm_low_105_245")
    result = e2.select("B0_fixed_station", supplement,
                       _match(supplement, "low", "near", "right", "condition_mixture"), probe)
    assert result["selected_station_id"] == "cm_low_105_245"
    assert result["failure_stage"] == "none"
    assert result["planning_calls"] == 3  # endpoint(1) + path(2)


def test_b1_uses_free_score_and_can_mix_condition():
    supplement = _supplement()
    # Only high-band stations are free-reachable for a LOW target: B1 accepts
    # one (condition mixing) and the band-constrained endpoint then fails.
    probe = PredProbe(free=lambda s: s.lift_band == "high")
    result = e2.select("B1_reachability_score", supplement,
                       _match(supplement, "low", "near", "right", "condition_mixture"), probe)
    assert result["selected_station"]["lift_band"] == "high"
    assert result["selected_condition_matches_kappa"] is False
    assert result["failure_stage"] == "manipulation_infeasible"
    assert result["planning_calls"] == 24 + 3  # free over all + endpoint + path


def test_b2_matching_band_and_is_path_blind():
    supplement = _supplement()
    probe = PredProbe(endpoint=lambda s: s.lift_band == "low", path=lambda s: False)
    result = e2.select("B2_condition_preserving", supplement,
                       _match(supplement, "low", "near", "right", "condition_mixture"), probe)
    assert result["selected_station"]["lift_band"] == "low"
    assert result["selected_condition_matches_kappa"] is True
    assert result["failure_stage"] == "approach_path_invalid"


def test_b3_requires_path_and_searches_past_blocked_station():
    supplement = _supplement()
    probe = PredProbe(endpoint=lambda s: s.lift_band == "low",
                      path=lambda s: s.id.endswith("_245") and s.base_xyyaw[0] >= 1.25)
    result = e2.select("B3_condition_and_path_validation", supplement,
                       _match(supplement, "low", "near", "right", "condition_mixture"), probe)
    assert result["selected_station"]["lift_band"] == "low"
    assert result["failure_stage"] == "none"
    assert float(result["selected_station"]["base_xyyaw"][0]) >= 1.25


def test_b3_fails_closed_when_no_station_is_path_valid():
    supplement = _supplement()
    probe = PredProbe(endpoint=lambda s: s.lift_band == "low", path=lambda s: False)
    result = e2.select("B3_condition_and_path_validation", supplement,
                       _match(supplement, "low", "far", "right", "condition_mixture"), probe)
    assert result["failure_stage"] == "pool_exhausted"
    assert result["selected_condition_matches_kappa"] is True


def test_forbidden_identity_is_rejected():
    with pytest.raises(ValueError):
        e2._check_no_forbidden_identity({"object_id": 7})
    with pytest.raises(ValueError):
        e2._check_no_forbidden_identity({"nested": {"ground_truth_pose": [1, 2, 3]}})
