"""ROS-free test for the Stage-8.5 Wave-3 report renderer."""

import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import render_stage8_5_wave3 as wave3  # noqa: E402


def _write(path, document):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document))


def test_wave3_report_reads_summary_and_cells(tmp_path):
    summary = {
        "denominator": 1, "end_to_end_success": 1, "fail_closed": 0,
        "attribution_ok": 1, "physical_verification": False,
        "by_category": [{"category": "docking_error", "cells": 1, "success": 1,
                         "fail_closed": 0, "attribution_ok": 1,
                         "observed_reasons": {"ik_recovered": 1}}],
    }
    _write(tmp_path / "matrix_summary.json", summary)
    _write(tmp_path / "docking_error_r1" / "result.json",
           {"matrix": {"cell_id": "docking_error#1", "category": "docking_error",
                       "mechanism": "base_offset_2cm",
                       "observed_reason": "ik_recovered",
                       "end_to_end_success": True, "fail_closed": False,
                       "attribution_ok": True}})
    report = wave3.render(tmp_path)
    assert "Wave-3 **只测子技能目标**" in report
    assert "docking_error#1" in report
    assert "ik_recovered" in report
    assert "5" not in report.split("## 总量")[1].split("##")[0]  # denominator is 1
