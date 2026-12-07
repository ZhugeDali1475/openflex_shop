#!/usr/bin/env python3
"""ROS-free station-selection policies for the E2 ablation (B0-B3). v4.

This module owns the *decision* layer of E2 and deliberately does not call ROS
or MoveIt.  It reads the frozen E2 supplement
(``l1_e2_station_frozen.yaml``), builds the task condition kappa, and drives the
four selection policies over a candidate probe supplied by a MoveIt adapter:

    probe.free(station)      -> {"free_reachable": bool}
    probe.endpoint(station)  -> {"manipulation_feasible": bool, "status": str}
    probe.path(station)      -> {"approach_path_valid": bool,
                                 "retreat_path_valid": bool, "statuses": {...}}

``free`` is the collision-free, lift-band-ignoring IK reachability used by the
reachability scorer (B1) -- it is a *score*, not the executed feasibility.
``endpoint`` is the band-constrained IK feasibility (configuration validity);
``path`` is the *deterministic* collision-aware local insertion/retreat validity
(the v4 supplement replaced the non-reproducible sampling planner with a fixed
resolution ``/check_state_validity`` sweep).  This mirrors the frozen E2 metrics
and the thesis split "IK-only = configuration valid" vs "continuous path =
trajectory valid".

Every station the policy actually probes is returned in ``probes`` and the
returned ``planning_calls`` is read from the probe's own counter, so the
selection cost is measured, never assumed.  The module is deterministic,
fail-closed and free of any simulation object identity or Oracle field.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Mapping, Protocol, Sequence

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SUPPLEMENT = (
    ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config"
    / "l1_e2_station_frozen.yaml"
)

POLICIES = ("B0_fixed_station", "B1_reachability_score",
            "B2_condition_preserving", "B3_condition_and_path_validation")
FORBIDDEN_IDENTITY = ("object_id", "mujoco_object_id", "ground_truth_pose", "oracle")


class Probe(Protocol):
    calls: int

    def free(self, station: "Station") -> Mapping: ...
    def endpoint(self, station: "Station") -> Mapping: ...
    def path(self, station: "Station") -> Mapping: ...


@dataclass(frozen=True)
class Station:
    id: str
    base_xyyaw: tuple[float, float, float]
    work_arm: str
    lift_band: str

    def as_dict(self) -> dict[str, Any]:
        return {"id": self.id, "base_xyyaw": list(self.base_xyyaw),
                "work_arm": self.work_arm, "lift_band": self.lift_band}


def _check_no_forbidden_identity(value: Any) -> None:
    if isinstance(value, dict):
        for key, child in value.items():
            normalized = str(key).lower()
            if normalized in FORBIDDEN_IDENTITY and child not in (None, "", False):
                raise ValueError(f"forbidden simulation identity field leaked: {key}")
            _check_no_forbidden_identity(child)
    elif isinstance(value, (list, tuple)):
        for child in value:
            _check_no_forbidden_identity(child)


def load_supplement(path: Path = DEFAULT_SUPPLEMENT) -> dict:
    supplement = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if supplement.get("status") != "frozen":
        raise ValueError("E2 supplement must explicitly be frozen")
    if supplement.get("layer") != "L1":
        raise ValueError("E2 supplement must be layer L1")
    if supplement.get("plan_only") is not True or supplement.get("execution") != "forbidden":
        raise ValueError("E2 supplement must be plan-only with execution forbidden")
    _check_no_forbidden_identity(supplement)
    policy_ids = [str(entry["id"]) for entry in supplement["policies"]]
    if policy_ids != list(POLICIES):
        raise ValueError(f"E2 policies must be exactly {POLICIES}")
    for roster_name, entries in supplement["rosters"].items():
        ids = [str(entry["id"]) for entry in entries]
        if len(set(ids)) != len(ids):
            raise ValueError(f"duplicate station id in roster {roster_name}")
        for entry in entries:
            base = entry["base_xyyaw"]
            if len(base) != 3 or not all(math.isfinite(float(v)) for v in base):
                raise ValueError(f"station {entry['id']} needs a finite (x, y, yaw)")
    return supplement


def stations_of(supplement: Mapping, diagnostic_task: str) -> tuple[Station, ...]:
    roster = _roster_for(supplement, diagnostic_task)
    return tuple(
        Station(str(entry["id"]), tuple(float(v) for v in entry["base_xyyaw"]),
                str(entry["work_arm"]), str(entry["lift_band"]))
        for entry in roster
    )


def _roster_for(supplement: Mapping, diagnostic_task: str) -> list:
    for entry in supplement["diagnostic_tasks"]:
        if str(entry["id"]) == diagnostic_task:
            return supplement["rosters"][str(entry["roster"])]
    raise ValueError(f"unknown diagnostic_task {diagnostic_task!r}")


def fixed_station_id(supplement: Mapping, diagnostic_task: str) -> str:
    return str(supplement["fixed_station_id"][diagnostic_task])


def required_band(task_condition: Mapping, supplement: Mapping) -> str:
    rule = supplement["condition_rule"]["lift_band_for_height"]
    height = str(task_condition["target_height"])
    if height not in rule:
        raise ValueError(f"no lift band rule for target_height={height!r}")
    return str(rule[height])


def lift_band_range(supplement: Mapping, band: str) -> tuple[float, float]:
    table = supplement["condition_rule"]["lift_joint_band"]
    if band not in table:
        raise ValueError(f"unknown lift band {band!r}")
    low, high = (float(v) for v in table[band])
    return low, high


def target_position(task_condition: Mapping, supplement: Mapping) -> list[float]:
    rule = supplement["target_remap"]["category_coordinates_m"]
    return [
        float(rule["target_side"][task_condition["target_side"]]),
        float(rule["target_depth"][task_condition["target_depth"]]),
        float(rule["target_height"][task_condition["target_height"]]),
    ]


def _distance(station: Station, target_xy: Sequence[float]) -> float:
    return math.dist(station.base_xyyaw[:2], (float(target_xy[0]), float(target_xy[1])))


def _failure_stage(endpoint: Mapping, path: Mapping) -> str:
    if not endpoint.get("manipulation_feasible"):
        return "manipulation_infeasible"
    if not path.get("approach_path_valid"):
        return "approach_path_invalid"
    if not path.get("retreat_path_valid"):
        return "retreat_path_invalid"
    return "none"


def select(policy: str, supplement: Mapping, task_condition: Mapping,
           probe: Probe) -> dict:
    """Run one selection policy and return the selected station + measured cost.

    ``probe`` is the MoveIt adapter; this module only decides which stations to
    probe, in what order, and when to accept.  Failures stay in the record with
    a named ``failure_stage``.
    """
    if policy not in POLICIES:
        raise ValueError(f"unknown E2 policy {policy!r}")
    diagnostic_task = str(task_condition["diagnostic_task"])
    stations = stations_of(supplement, diagnostic_task)
    kappa = required_band(task_condition, supplement)
    target = target_position(task_condition, supplement)
    target_xy = (target[0], target[1])
    probes: list[dict] = []

    def record(kind: str, station: Station, result: Mapping) -> dict:
        entry = {"kind": kind, "station_id": station.id, "result": dict(result)}
        probes.append(entry)
        _check_no_forbidden_identity(entry)
        return entry["result"]

    def matching():
        return sorted((s for s in stations if s.lift_band == kappa),
                      key=lambda s: (_distance(s, target_xy), s.id))

    if policy == "B0_fixed_station":
        selected = next(s for s in stations if s.id == fixed_station_id(supplement, diagnostic_task))
        endpoint = record("endpoint", selected, probe.endpoint(selected))
        path = record("path", selected, probe.path(selected))
        failure_stage = _failure_stage(endpoint, path)

    elif policy == "B1_reachability_score":
        ranked = []
        for station in stations:
            free = record("free", station, probe.free(station))
            if free.get("free_reachable"):
                ranked.append(station)
        selected = min(ranked, key=lambda s: (_distance(s, target_xy), s.id)) if ranked else stations[0]
        endpoint = record("endpoint", selected, probe.endpoint(selected))
        path = record("path", selected, probe.path(selected))
        failure_stage = _failure_stage(endpoint, path)

    elif policy == "B2_condition_preserving":
        pool = matching()
        selected = None
        endpoint = path = None
        for station in pool:
            endpoint = record("endpoint", station, probe.endpoint(station))
            if endpoint.get("manipulation_feasible"):
                selected = station
                break
        if selected is None:
            selected = pool[0] if pool else stations[0]
            path = {"approach_path_valid": False, "retreat_path_valid": False}
            failure_stage = "manipulation_infeasible"
        else:
            path = record("path", selected, probe.path(selected))
            failure_stage = _failure_stage(endpoint, path)

    else:  # B3_condition_and_path_validation
        pool = matching()
        selected = None
        endpoint = path = None
        for station in pool:
            endpoint = record("endpoint", station, probe.endpoint(station))
            path = record("path", station, probe.path(station))
            if (endpoint.get("manipulation_feasible")
                    and path.get("approach_path_valid") and path.get("retreat_path_valid")):
                selected = station
                break
        if selected is None:
            selected = pool[0] if pool else stations[0]
            failure_stage = "pool_exhausted"
        else:
            failure_stage = _failure_stage(endpoint, path)

    return {
        "policy": policy,
        "diagnostic_task": diagnostic_task,
        "kappa": {"work_arm": supplement["condition_rule"]["work_arm"], "lift_band": kappa},
        "selected_station_id": selected.id,
        "selected_station": selected.as_dict(),
        "selected_condition_matches_kappa": selected.lift_band == kappa,
        "planning_calls": int(getattr(probe, "calls", 0)),
        "failure_stage": failure_stage,
        "probes": probes,
    }
