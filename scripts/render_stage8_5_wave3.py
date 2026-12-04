#!/usr/bin/env python3
"""Render the Stage-8.5 Wave-3 matrix summary as a Chinese evidence report.

The report is generated only from ``matrix_summary.json`` plus a read-back of the
per-cell ``result.json`` blocks, so the numbers cannot drift from the evidence.
It states explicitly that Wave-3 measures arrival / IK recovery (sub-skill), not a
full pick-and-place delivery, and must not be pooled with Wave 1/2.
"""

import argparse
import json
from pathlib import Path

CATEGORY_CN = {
    "nav_backend_ab": "导航后端 A/B（baseline vs Nav2）",
    "docking_error": "到站基座扰动（调姿可恢复）",
    "base_pose_perturbation": "10 cm/步调姿预算边界",
}


def _load(path):
    return json.loads(Path(path).read_text())


def _cells(output):
    cells = {}
    for path in sorted(Path(output).glob("*/result.json")):
        block = _load(path)["matrix"]
        cells[block["cell_id"]] = block
    return cells


def render(output):
    output = Path(output)
    summary = _load(output / "matrix_summary.json")
    cells = _cells(output)
    lines = []
    lines.append("# Stage 8.5 Wave 3 失败注入矩阵（新增三类 cell）\n")
    lines.append("## 口径声明\n")
    lines.append(
        "- Wave-3 **只测子技能目标**：导航到站（`nav_backend_ab`）与到站后 IK 恢复"
        "（`docking_error` / `base_pose_perturbation`），**不是完整取放交付**。")
    lines.append(
        "- 因此它的 `end_to_end_success` 计数**不可与 Wave 1/2 的端到端成功率直接合并**；"
        "此处沿用 `audit_stage8_matrix.py` 的分母/归因/冻结哈希钉口径，但**分开统计**。")
    lines.append(
        f"- 全部 cell 为 `physical_verification={summary.get('physical_verification')}`（仅仿真）。")
    lines.append("")
    lines.append("## 总量\n")
    lines.append("| 指标 | 数值 |")
    lines.append("|---|---:|")
    lines.append(f"| 分母（cell 数） | {summary['denominator']} |")
    lines.append(f"| 子技能成功 | {summary['end_to_end_success']} |")
    lines.append(f"| fail_closed | {summary['fail_closed']} |")
    lines.append(f"| 归因成立 | {summary['attribution_ok']} / {summary['denominator']} |")
    lines.append("")
    lines.append("## 分类统计\n")
    lines.append("| 类别 | cell | 成功 | fail_closed | 归因成立 | 观测终态 |")
    lines.append("|---|---:|---:|---:|---:|---|")
    for bucket in summary["by_category"]:
        reasons = "，".join(f"`{k}`×{v}" for k, v in
                           sorted(bucket["observed_reasons"].items()))
        lines.append(
            f"| {CATEGORY_CN.get(bucket['category'], bucket['category'])} "
            f"| {bucket['cells']} | {bucket['success']} | {bucket['fail_closed']} "
            f"| {bucket['attribution_ok']}/{bucket['cells']} | {reasons} |")
    lines.append("")
    lines.append("## 逐 cell\n")
    lines.append("| cell | 机制 | 观测终态 | 成功 | fail_closed | 归因 |")
    lines.append("|---|---|---|---:|---:|---:|")
    for cell_id in sorted(cells):
        b = cells[cell_id]
        lines.append(
            f"| `{cell_id}` | {b.get('mechanism')} | `{b.get('observed_reason')}` "
            f"| {'是' if b.get('end_to_end_success') else '否'} "
            f"| {'是' if b.get('fail_closed') else '否'} "
            f"| {'是' if b.get('attribution_ok') else '否'} |")
    lines.append("")
    lines.append("## Nav2 A/B 终点误差\n")
    lines.append("| 臂 | cell | 终点距离 (m) | 终点偏航 (°) | 航点数 |")
    lines.append("|---|---|---:|---:|---:|")
    for cell_id in sorted(cells):
        b = cells[cell_id]
        if b.get("category") != "nav_backend_ab":
            continue
        nav = b.get("navigation") or {}
        err = nav.get("error") or {}
        dist = err.get("distance_m")
        dyaw = err.get("dyaw_deg")
        lines.append(
            f"| {b.get('arm')} | `{cell_id}` | "
            f"{'—' if dist is None else f'{dist:.4f}'} | "
            f"{'—' if dyaw is None else f'{dyaw:.3f}'} | "
            f"{nav.get('waypoint_count')} |")
    lines.append("")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True,
                        help="Wave-3 run directory containing matrix_summary.json")
    parser.add_argument("--report", type=Path, default=None)
    args = parser.parse_args()
    report = args.report or (args.output / "STAGE8_5_WAVE3_RESULTS_CN.md")
    report.write_text(render(args.output))
    print(report)


if __name__ == "__main__":
    main()
