#!/usr/bin/env python3
"""Stage-8 failure-injection matrix driver.

Enumerates the matrix cells, derives any scene variants, writes one
``injection.json`` per cell, runs the frozen stack through
``run_openflex_end_to_end_matrix.sh`` and aggregates every cell (success AND
failure) into ``matrix_summary.json``.

Wave 1 (this pass):
  random_slot, observation_order,
  target_absent, wrong_class, occluded, ambiguous, invalid_depth

Wave 2 (declared, not run here):
  unreachable_grasp, navigation_failure, placement_failure

No frozen probe or frozen asset is modified.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from openflex_end_to_end_injection import (  # noqa: E402
    CATEGORY_EXPECTED_REASONS,
    DEFAULT_DELIVERY_BLOCKER,
    EXPECTED_REASONS,
    enumerate_cells,
    selected_slots,
    object_center_for_product,
)
from derive_stage8_fault_scenes import (  # noqa: E402
    DEFAULT_FROZEN,
    DEFAULT_SOURCE,
    derive,
)

# The Stage-8 happy-path observation pose is (0.25, 0.60) for an object at
# y=0.53, i.e. a calibrated lateral offset of +0.07 m from the object row.  A
# moved slot must keep that offset (an exact head-on pose put the arm at an IK
# singularity for the baseline slot in the second pass), so derive
# ``pickup_y = slot_y + offset`` rather than ``pickup_y = slot_y``.
BASELINE_OBJECT_Y = 0.53
HAPPY_PATH_PICKUP_Y = 0.60
OBSERVATION_LATERAL_OFFSET_M = HAPPY_PATH_PICKUP_Y - BASELINE_OBJECT_Y

RUNNER = ROOT / "scripts/run_openflex_end_to_end_matrix.sh"
SOURCE_MANIFEST = DEFAULT_SOURCE / "manifest.json"


# Deterministic, pre-registered coverage schedule for the three random-slot
# repeats: (lateral slot band y, shelf level).  The design separates the two
# factors that the frozen fixture confounds:
#   * lateral adaptation is tested at the calibrated shelf level, where the
#     relative object/base geometry is identical to the happy path;
#   * the low-shelf observation envelope is probed separately at L1, because
#     the fixed chest camera cannot see under the shelf board above it.
# The high-shelf (L3) IK reach limit is deliberately left to Wave 2's
# ``unreachable_grasp`` category rather than double-counted here.
RANDOM_SLOT_STRATA = ((0.53, 2), (1.83, 2), (1.18, 1))

# Wave-2 pre-registered targets.  The high-shelf slot was observed visible but
# IK-unreachable in the Stage-8 smoke sweep (all six bounded nudges exhausted);
# it is repeated three times so the category is a repeatability sample, not a
# lucky slot draw.  The navigation goal lies inside the right-wall footprint
# clearance (the deterministic baseline cannot satisfy it without entering a
# forbidden region); its own action timeout bounds the cell.  The delivery
# blocker is registered in ``openflex_end_to_end_injection`` and validated to
# rest on the frozen table at the audited release centre.
UNREACHABLE_GRASP_SLOT = "sim_shelf2_neg_L3_slot3"
NAVIGATION_GOAL_XY_YAW = (2.90, 3.60, 0.0)
NAVIGATION_TIMEOUT_SEC = 12


def plan_random_slots(repeats, seed):
    """Deterministic, reproducible slot coverage sample.

    The frozen fixture repeats the same lateral rows across shelf levels, so a
    uniform sample can pick three slots on one row or one level (the first pass
    did both).  Each repeat instead targets a distinct lateral band and a
    different shelf level; the seed only shuffles equally-qualified slots, so
    the sample is reproducible and the recorded slot id is exact.
    """
    manifest = json.loads(SOURCE_MANIFEST.read_text())
    slots = selected_slots(manifest)
    rng = random.Random(seed)
    chosen = []
    for index in range(max(1, repeats)):
        target_y, target_level = RANDOM_SLOT_STRATA[index % len(RANDOM_SLOT_STRATA)]
        pool = [slot for slot in slots
                if abs(float(object_center_for_product(slot)[1]) - target_y) < 1e-6
                and slot.get("level") == target_level]
        if not pool:
            pool = [slot for slot in slots
                    if abs(float(object_center_for_product(slot)[1]) - target_y) < 1e-6]
        if not pool:
            pool = list(slots)
        rng.shuffle(pool)
        chosen.append(pool[0])
    return chosen


def plan_observation_order(repeats):
    return [{"kind": "approach_order", "pre_row_offset_m": 0.8},
            {"kind": "approach_order", "pre_row_offset_m": 1.1},
            {"kind": "approach_order", "pre_row_offset_m": 0.5}][:repeats]


def find_slot_product(slot_id):
    manifest = json.loads(SOURCE_MANIFEST.read_text())
    for slot in selected_slots(manifest):
        if slot.get("slot_id") == slot_id:
            return slot
    raise KeyError(f"registered slot not found: {slot_id}")


def build_cell_specs(wave, repeats, seed, scenes_root):
    cells = enumerate_cells(wave=wave, repeats=repeats)
    random_slots = plan_random_slots(repeats, seed) if str(wave) == "1" else []
    orders = plan_observation_order(repeats)
    specs = []
    for cell in cells:
        category = cell["category"]
        kind = cell["kind"]
        repeat = int(cell["repeat"])
        spec = {
            "category": category,
            "cell_id": cell["cell_id"],
            "repeat": repeat,
            "kind": kind,
            "mechanism": kind,
            "color": "red",
            "expected_reasons": [],
            "scene_dir": str(DEFAULT_FROZEN),
        }
        if kind == "perception_edit":
            spec["edit"] = cell["edit"]
            spec["expected_reasons"] = list(EXPECTED_REASONS[cell["edit"]])
        elif category == "random_slot":
            slot = random_slots[repeat - 1]
            center = object_center_for_product(slot)
            scene_out = scenes_root / f"random_slot_{repeat}"
            spec["scene_dir"] = str(scene_out)
            # Position the observation viewpoint in front of the sampled slot while
            # preserving the calibrated happy-path lateral offset; the frozen
            # camera FOV cannot see a slot 1.3 m off the nominal row, and an
            # exactly head-on pose breaks the arm's IK for the baseline slot.
            spec["pickup_y"] = round(
                float(center[1]) + OBSERVATION_LATERAL_OFFSET_M, 6)
            spec["slot_plan"] = {
                "slot_id": slot.get("slot_id"), "level": slot.get("level"),
                "position_world_m": list(center),
                "pickup_y": spec["pickup_y"],
            }
        elif category == "unreachable_grasp":
            slot = find_slot_product(UNREACHABLE_GRASP_SLOT)
            center = object_center_for_product(slot)
            scene_out = scenes_root / "unreachable_grasp"
            spec["scene_dir"] = str(scene_out)
            spec["pickup_y"] = round(
                float(center[1]) + OBSERVATION_LATERAL_OFFSET_M, 6)
            spec["slot_plan"] = {
                "slot_id": slot.get("slot_id"), "level": slot.get("level"),
                "position_world_m": list(center),
                "pickup_y": spec["pickup_y"],
            }
            spec["expected_reasons"] = list(
                CATEGORY_EXPECTED_REASONS["unreachable_grasp"])
        elif category == "navigation_failure":
            spec["unreachable_goal"] = list(NAVIGATION_GOAL_XY_YAW)
            spec["nav_timeout_sec"] = NAVIGATION_TIMEOUT_SEC
            spec["expected_reasons"] = list(
                CATEGORY_EXPECTED_REASONS["navigation_failure"])
        elif category == "placement_failure":
            scene_out = scenes_root / "placement_failure"
            spec["scene_dir"] = str(scene_out)
            spec["blocker"] = dict(DEFAULT_DELIVERY_BLOCKER)
            spec["expected_reasons"] = list(
                CATEGORY_EXPECTED_REASONS["placement_failure"])
        elif category == "observation_order":
            spec.update(orders[repeat - 1])
        specs.append(spec)
    return specs


def run_cell(spec, out_root, mode, timeout_sec):
    cell_dir = out_root / spec["cell_id"].replace("#", "_r")
    cell_dir.mkdir(parents=True, exist_ok=True)
    injection_path = cell_dir / "injection.json"
    injection_path.write_text(
        json.dumps(spec, ensure_ascii=False, indent=2) + "\n")
    started = time.time()
    command = ["bash", str(RUNNER), str(cell_dir), mode, str(injection_path),
               spec["scene_dir"]]
    timed_out = False
    try:
        process = subprocess.run(command, capture_output=True, text=True,
                                 timeout=timeout_sec)
        returncode = process.returncode
        stdout = process.stdout or ""
        stderr = process.stderr or ""
    except subprocess.TimeoutExpired as error:
        timed_out = True
        returncode = "timeout"
        stdout = (error.stdout or "") if isinstance(error.stdout, str) else ""
        stderr = (error.stderr or "") if isinstance(error.stderr, str) else ""
    elapsed = round(time.time() - started, 1)
    (cell_dir / "runner.stdout").write_text(stdout)
    (cell_dir / "runner.stderr").write_text(stderr)
    result_path = cell_dir / "result.json"
    if result_path.exists() and not timed_out:
        result = json.loads(result_path.read_text())
    else:
        result = {"fail_closed": True,
                  "failure_reasons": ["matrix_runner_timeout" if timed_out
                                      else "matrix_runner_no_result_json"],
                  "matrix": {"category": spec["category"],
                             "cell_id": spec["cell_id"],
                             "observed_reason": ("matrix_runner_timeout" if timed_out
                                                 else None),
                             "attribution_ok": bool(
                                 timed_out and not spec.get("expected_reasons"))}}
    matrix = result.get("matrix") or {}
    row = {
        "cell_id": spec["cell_id"],
        "category": spec["category"],
        "repeat": spec["repeat"],
        "mechanism": spec["kind"],
        "scene_dir": spec["scene_dir"],
        "slot_plan": spec.get("slot_plan"),
        "pickup_y": spec.get("pickup_y"),
        "unreachable_goal": spec.get("unreachable_goal"),
        "nav_timeout_sec": spec.get("nav_timeout_sec"),
        "blocker": spec.get("blocker"),
        "scene_model_sha256": result.get("scene_model_sha256"),
        "expected_reasons": matrix.get("expected_reasons", spec.get("expected_reasons")),
        "observed_reason": matrix.get("observed_reason"),
        "attribution_ok": matrix.get("attribution_ok"),
        "end_to_end_success": bool(result.get("end_to_end_success")),
        "fail_closed": bool(result.get("fail_closed")),
        "failure_reasons": result.get("failure_reasons"),
        "elapsed_sec": elapsed,
        "runner_exit": returncode,
        "result_json": str(result_path),
    }
    if "perception_injection" in matrix:
        row["perception_injection"] = matrix["perception_injection"]
    for key in ("root_cause", "grasp_attempts", "navigation", "scene_variant",
                "place_plan"):
        if key in matrix:
            row[key] = matrix[key]
    return row


def summarise(rows):
    by_category = {}
    for row in rows:
        bucket = by_category.setdefault(row["category"], {
            "category": row["category"], "cells": 0, "success": 0,
            "fail_closed": 0, "attribution_ok": 0, "observed_reasons": {}})
        bucket["cells"] += 1
        bucket["success"] += int(row["end_to_end_success"])
        bucket["fail_closed"] += int(row["fail_closed"])
        bucket["attribution_ok"] += int(bool(row["attribution_ok"]))
        reason = row["observed_reason"] or "none"
        bucket["observed_reasons"][reason] = bucket["observed_reasons"].get(reason, 0) + 1
    return {
        "scope": "stage8_failure_injection_matrix",
        "physical_verification": False,
        "frozen_probes_modified": False,
        "denominator": len(rows),
        "end_to_end_success": sum(int(r["end_to_end_success"]) for r in rows),
        "fail_closed": sum(int(r["fail_closed"]) for r in rows),
        "attribution_ok": sum(int(bool(r["attribution_ok"])) for r in rows),
        "by_category": list(by_category.values()),
        "rows": rows,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wave", default="1")
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--seed", type=int, default=20261203)
    parser.add_argument("--out-root", type=Path,
                        default=ROOT / "artifacts/stage8_failure_injection")
    parser.add_argument("--only", default=None,
                        help="comma-separated categories to run")
    parser.add_argument("--mode", choices=("plan", "execute"), default="execute")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--cell-timeout-sec", type=int, default=1800)
    args = parser.parse_args()

    out_root = args.out_root.expanduser().resolve()
    scenes_root = out_root / "_scenes"
    specs = build_cell_specs(args.wave, args.repeats, args.seed, scenes_root)
    if args.only:
        wanted = {item.strip() for item in args.only.split(",")}
        specs = [spec for spec in specs if spec["category"] in wanted]

    # Derive scene variants once (idempotent if already present).
    for spec in specs:
        if spec["kind"] == "scene_variant":
            scene_out = Path(spec["scene_dir"])
            if not scene_out.exists():
                slot = spec["slot_plan"]
                derive(DEFAULT_FROZEN, SOURCE_MANIFEST, scene_out,
                       slot_id=slot["slot_id"], case=spec["category"])
            spec["scene_dir"] = str(scene_out)
        elif spec["kind"] == "blocked_delivery":
            scene_out = Path(spec["scene_dir"])
            if not scene_out.exists():
                derive(DEFAULT_FROZEN, SOURCE_MANIFEST, scene_out,
                       case=spec["category"], blocker=spec["blocker"])
            spec["scene_dir"] = str(scene_out)

    if args.dry_run:
        print(json.dumps({"wave": args.wave, "repeats": args.repeats,
                          "cells": len(specs), "specs": specs},
                         ensure_ascii=False, indent=2))
        return 0

    rows = []
    for index, spec in enumerate(specs, 1):
        print(f"[{index}/{len(specs)}] {spec['cell_id']} ...", flush=True)
        row = run_cell(spec, out_root, args.mode, args.cell_timeout_sec)
        row["observed_reason"] = row.get("observed_reason")
        rows.append(row)
        print(json.dumps({key: row[key] for key in
                          ("cell_id", "observed_reason", "attribution_ok",
                           "end_to_end_success", "fail_closed", "elapsed_sec")},
                         ensure_ascii=False))
        # Persist incrementally so a long batch is never lost.
        summary = summarise(rows)
        (out_root / "matrix_summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + "\n")

    summary = summarise(rows)
    (out_root / "matrix_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({key: summary[key] for key in
                      ("denominator", "end_to_end_success", "fail_closed",
                       "attribution_ok")}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())