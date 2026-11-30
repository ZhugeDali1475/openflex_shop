#!/usr/bin/env python3
"""Fail-closed, ROS-free orchestration contract for the L1 backend.

This module deliberately does not solve IK or call ROS.  A MoveIt adapter can
implement ``solve`` and return measured observations; adapter exceptions remain
in the batch as explicit ``failure_stage=harness`` rows.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Protocol, Sequence

from openflex_l1_results import validate_result


@dataclass(frozen=True)
class L1Budget:
    """Common budget handed to every method for one trial."""

    wall_time_sec: float = 5.0
    planning_attempts: int = 1
    max_path_points: int = 1000

    def __post_init__(self) -> None:
        if not math.isfinite(self.wall_time_sec) or self.wall_time_sec <= 0.0:
            raise ValueError("wall_time_sec must be finite and positive")
        if type(self.planning_attempts) is not int or self.planning_attempts <= 0:
            raise ValueError("planning_attempts must be a positive integer")
        if type(self.max_path_points) is not int or self.max_path_points <= 0:
            raise ValueError("max_path_points must be a positive integer")


class L1Backend(Protocol):
    def solve(self, manifest_row: dict[str, Any], budget: L1Budget) -> dict[str, Any]:
        """Return only measured ``observation`` and ``provenance`` mappings."""


def _failure_row(manifest_row: dict[str, Any], error: Exception) -> dict[str, Any]:
    return {
        **{key: manifest_row[key] for key in (
            "trial_id", "experiment", "protocol_version", "condition", "repetition",
            "scenario_id", "seed")},
        "status": "harness_failure",
        "observation": {"failure_stage": "harness"},
        "provenance": None,
        "error": f"{type(error).__name__}: {error}",
    }


def run_trial(manifest_row: dict[str, Any], backend: L1Backend, budget: L1Budget) -> dict[str, Any]:
    """Run one row and validate the returned observation before accepting it."""
    try:
        returned = backend.solve(dict(manifest_row), budget)
        if not isinstance(returned, dict):
            raise TypeError("backend.solve must return a mapping")
        row = {
            **{key: manifest_row[key] for key in (
                "trial_id", "experiment", "protocol_version", "condition", "repetition",
                "scenario_id", "seed")},
            "status": "observed",
            "observation": returned.get("observation"),
            "provenance": returned.get("provenance"),
        }
        validate_result(row, manifest_row)
        return row
    except Exception as error:  # fail closed; never drop an attempted trial
        row = _failure_row(manifest_row, error)
        validate_result(row, manifest_row)
        return row


def run_batch(manifest_rows: Sequence[dict[str, Any]], backend: L1Backend,
              budget: L1Budget) -> tuple[dict[str, Any], ...]:
    """Execute rows in manifest order, preserving one output for every input."""
    seen: set[str] = set()
    output = []
    for row in manifest_rows:
        trial_id = row.get("trial_id")
        if not isinstance(trial_id, str) or not trial_id or trial_id in seen:
            raise ValueError("manifest trial IDs must be non-empty and unique")
        seen.add(trial_id)
        output.append(run_trial(row, backend, budget))
    return tuple(output)


def write_results(path: Path, rows: Sequence[dict[str, Any]]) -> None:
    """Write once; refusing overwrite protects previously collected evidence."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")
