#!/usr/bin/env python3
"""Independently audit a Stage-8 failure-injection matrix run.

Recomputes the denominator, per-cell attribution and per-category counts from
each cell's ``result.json`` and cross-checks them against the driver's
``matrix_summary.json``.  This is a consistency check on the bookkeeping, not a
replacement for the recorded evidence: it never marks a failure as a success and
fails loudly if a cell is missing from either side.

usage:
    python3 scripts/audit_stage8_matrix.py --run-root artifacts/.../<run>
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]

# Frozen-asset hash pins recorded by the Stage-6/7/8 evidence and the v9 fixture.
# The audit refuses a run if any of these bytes changed: a matrix result is only
# meaningful on top of the frozen stack it claims to test.
HASH_PINS = {
    "scripts/probe_openflex_visual_grasp_execute.py":
        "5c8a506524df53bec93fd61b0480de8888e99df4a6f4ec327e6aadcda7419849",
    "scripts/probe_openflex_carry_deliver.py":
        "d46148ec3c0ee8aae352f3c88dd7baacbc1b725c61262d56fd68d6749b6e9d18",
    "scripts/probe_openflex_place_trajectory.py":
        "f029f8f9a2713916d99ba2b6edb6fccad612e0e3f7e12cf6e1f18d78c166c61b",
    "scripts/probe_openflex_end_to_end.py":
        "440ea9422e230efffffe4011b299352d8b729105f5521969d639d132d99e0f9b",
    "local_dependencies/openflex_thesis/"
    "retail_fixture_single_red_runtime_20261116_left_v9/scene.xml":
        "6db3a9bfad3fa6f937856521ece259e06fe1efc578db858251cb630a82257995",
    "local_dependencies/openflex_thesis/"
    "retail_fixture_single_red_runtime_20261116_left_v9/shelf_scene.yaml":
        "9c6083e952e5f040a637572fc34f353f0fe88f35af56c9590a34e74bb85f495c",
}


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1048576), b""):
            digest.update(chunk)
    return digest.hexdigest()


def check_hash_pins():
    results = {}
    for relative, expected in HASH_PINS.items():
        path = ROOT / relative
        actual = sha256(path) if path.exists() else None
        results[relative] = {"expected": expected, "actual": actual,
                             "ok": actual == expected}
    return results


def load_cells(run_root):
    cells = []
    for path in sorted(run_root.glob("*/result.json")):
        if path.parent.name.startswith("_"):
            continue
        document = json.loads(path.read_text())
        matrix = document.get("matrix") or {}
        cells.append({
            "cell_id": matrix.get("cell_id") or path.parent.name,
            "category": matrix.get("category"),
            "result_json": str(path),
            "observed_reason": matrix.get("observed_reason"),
            "attribution_ok": matrix.get("attribution_ok"),
            "end_to_end_success": matrix.get("end_to_end_success"),
            "fail_closed": matrix.get("fail_closed"),
            "expected_reasons": matrix.get("expected_reasons"),
            "has_matrix_block": bool(matrix),
        })
    return cells


def recompute(cells):
    by_category = {}
    for cell in cells:
        bucket = by_category.setdefault(cell["category"], {
            "cells": 0, "success": 0, "fail_closed": 0,
            "attribution_ok": 0, "observed_reasons": {}})
        bucket["cells"] += 1
        bucket["success"] += int(bool(cell["end_to_end_success"]))
        bucket["fail_closed"] += int(bool(cell["fail_closed"]))
        bucket["attribution_ok"] += int(bool(cell["attribution_ok"]))
        reason = cell["observed_reason"] or "none"
        bucket["observed_reasons"][reason] = bucket["observed_reasons"].get(reason, 0) + 1
    return {
        "denominator": len(cells),
        "end_to_end_success": sum(int(bool(c["end_to_end_success"])) for c in cells),
        "fail_closed": sum(int(bool(c["fail_closed"])) for c in cells),
        "attribution_ok": sum(int(bool(c["attribution_ok"])) for c in cells),
        "by_category": by_category,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-root", type=Path, required=True)
    parser.add_argument("--summary", type=Path, default=None)
    args = parser.parse_args()
    run_root = args.run_root.expanduser().resolve(strict=True)
    summary_path = args.summary or (run_root / "matrix_summary.json")
    cells = load_cells(run_root)
    recomputed = recompute(cells)
    summary = json.loads(summary_path.read_text())
    recorded = summary.get("rows") or []

    problems = []
    if not cells:
        problems.append("no result.json cells found")
    if any(not cell["has_matrix_block"] for cell in cells):
        problems.append("a result.json lacks a matrix block")
    recorded_ids = {row.get("cell_id"): row for row in recorded}
    cell_ids = {cell["cell_id"]: cell for cell in cells}
    missing = sorted(set(recorded_ids) - set(cell_ids))
    extra = sorted(set(cell_ids) - set(recorded_ids))
    if missing:
        problems.append(f"cells in summary but no result.json: {missing}")
    if extra:
        problems.append(f"cells with result.json but absent from summary: {extra}")
    for cell_id in sorted(set(recorded_ids) & set(cell_ids)):
        row, cell = recorded_ids[cell_id], cell_ids[cell_id]
        for key in ("observed_reason", "attribution_ok", "end_to_end_success",
                    "fail_closed"):
            if row.get(key) != cell.get(key):
                problems.append(
                    f"{cell_id}: summary {key}={row.get(key)!r} != "
                    f"result.json {cell.get(key)!r}")
    for key in ("denominator", "end_to_end_success", "fail_closed", "attribution_ok"):
        if summary.get(key) != recomputed[key]:
            problems.append(
                f"summary {key}={summary.get(key)!r} != recomputed {recomputed[key]!r}")

    pins = check_hash_pins()
    for relative, pin in pins.items():
        if not pin["ok"]:
            problems.append(
                f"frozen hash pin mismatch: {relative} expected {pin['expected']} "
                f"got {pin['actual']}")

    print(json.dumps({
        "run_root": str(run_root),
        "recomputed": recomputed,
        "summary_totals": {key: summary.get(key) for key in
                           ("denominator", "end_to_end_success", "fail_closed",
                            "attribution_ok")},
        "frozen_hash_pins": pins,
        "problems": problems,
    }, ensure_ascii=False, indent=2, default=str))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())