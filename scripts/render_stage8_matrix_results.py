#!/usr/bin/env python3
"""Render the Stage-8 failure-injection results markdown from matrix_summary.json.

Keeps the evidence document generated from the machine-readable results so the
denominator and per-cell attribution cannot drift from the recorded `result.json`
files.  Run after ``matrix_openflex_end_to_end.py``.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def render(summary, title="阶段 8 失败注入矩阵 —— Wave 1 结果", notes=""):
    rows = summary.get("rows", [])
    by_category = summary.get("by_category", [])
    lines = []
    add = lines.append

    add(f"# {title}")
    add("")
    add("> 仅仿真（MuJoCo v9 冻结场景），`physical_verification=false`。")
    add("> 本文件由 `scripts/render_stage8_matrix_results.py` 从 "
        "`matrix_summary.json` 自动生成；成功与失败**全部计入分母**，不删除。")
    add("")
    add("## 0. 范围")
    add("")
    add("- 在阶段 8 happy-path 的同一**冻结 E1 真值地图栈 + 确定性导航基线"
        "（`sim_navigation_baseline_not_nav2`，非 Nav2）**上做失败注入。")
    add("- **不修改**任何冻结探针（阶段 6/7/8 happy-path 及规划探针）；注入全部在新增"
        "子类 `scripts/probe_openflex_end_to_end_matrix.py` 与新增派生场景/纯逻辑模块中实现。")
    add("- 感知类注入复用阶段 3 的**确定性帧编辑**机制（在真实停稳帧的副本上编辑，"
        "编辑内容逐条记录）与查询色；编辑锚点取**图像派生的可见候选**，不读槽位/真值坐标。")
    add("")
    add("## 1. 机制与期望终态")
    add("")
    add("| 类别 | 注入机制 | 期望/可接受具名终态 |")
    add("| --- | --- | --- |")
    mechanism = {
        "random_slot": "派生场景：红件移到**注册槽位**（记录 slot_id/坐标/种子），观察点按槽位 y +0.07 m 派生，跑全链路",
        "observation_order": "子类在 approach 中增补一个安全的前置观察航点（记录偏移）",
        "target_absent": "真实停稳帧上以灰块清空目标色 → 真实感知契约拒绝",
        "wrong_class": "真实停稳帧上把目标改涂为蓝色 → `wrong_class`",
        "occluded": "真实停稳帧上在图像派生锚点前 0.25 m 涂遮挡 → `target_occluded`",
        "ambiguous": "真实停稳帧上增加第二个红块 → `ambiguous_candidates`",
        "invalid_depth": "真实停稳帧深度清零，并送入真实 `ActiveSearch` 深度门 → `invalid_depth`",
        "unreachable_grasp": "（Wave 2）派生不可达槽位/位姿",
        "navigation_failure": "（Wave 2）注入不可达语义目标",
        "placement_failure": "（Wave 2）注入被占/碰撞交付位姿",
    }
    expected = {
        "random_slot": "条件变量：成功或具名失败均记录",
        "observation_order": "条件变量：成功或具名失败均记录",
        "target_absent": "`target_absent`",
        "wrong_class": "`wrong_class`",
        "occluded": "`target_occluded`",
        "ambiguous": "`ambiguous_candidates`",
        "invalid_depth": "`invalid_depth`（深度门）+ 感知侧具名拒绝",
        "unreachable_grasp": "`no_candidate_with_reachable_ik`",
        "navigation_failure": "`approach_failed:*` / 超时 / 安全停",
        "placement_failure": "`place_plan_rejected:*` / preplace 执行安全停",
    }
    seen = []
    for row in rows:
        category = row["category"]
        if category not in seen:
            seen.append(category)
            add(f"| {category} | {mechanism.get(category, row.get('mechanism', ''))} "
                f"| {expected.get(category, '')} |")
    add("")
    add("## 2. 分母与总览")
    add("")
    add(f"- 执行分母：**{summary.get('denominator', len(rows))}**")
    add(f"- 端到端成功：**{summary.get('end_to_end_success', 0)}**")
    add(f"- `fail_closed`：**{summary.get('fail_closed', 0)}**")
    add(f"- 归因成立（`attribution_ok`）：**{summary.get('attribution_ok', 0)}**")
    add("")
    add("### 2a. 按类别")
    add("")
    add("| 类别 | 次数 | 成功 | fail_closed | 归因成立 | 观测终态分布 |")
    add("| --- | --- | --- | --- | --- | --- |")
    for item in by_category:
        reasons = ", ".join(f"{key}×{value}" for key, value in
                            sorted(item.get("observed_reasons", {}).items()))
        add(f"| {item['category']} | {item['cells']} | {item['success']} | "
            f"{item['fail_closed']} | {item['attribution_ok']} | {reasons} |")
    add("")
    add("### 2b. 逐 cell")
    add("")
    add("| cell | 机制 | 期望终态 | 观测终态 | fail_closed | 成功 | 归因 | 耗时(s) |")
    add("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for row in rows:
        add(f"| {row['cell_id']} | {row['mechanism']} | "
            f"{','.join(row.get('expected_reasons') or ['(条件)'])} | "
            f"{row.get('observed_reason') or 'none'} | {row.get('fail_closed')} | "
            f"{row.get('end_to_end_success')} | {row.get('attribution_ok')} | "
            f"{row.get('elapsed_sec')} |")
    add("")
    add("## 3. 感知类注入的逐条编辑记录")
    add("")
    add("| cell | 编辑 | 基准帧 | 观测 | passed |")
    add("| --- | --- | --- | --- | --- |")
    for row in rows:
        record = row.get("perception_injection")
        if not record:
            continue
        add(f"| {row['cell_id']} | {record.get('edit')} | "
            f"{record.get('base_outcome')}/{record.get('base_reason')} | "
            f"{record.get('observed_outcome')}/{record.get('observed_reason')} | "
            f"{record.get('passed')} |")
    add("")
    add("## 4. 复现")
    add("")
    add("```bash")
    add("# 枚举/干跑（不启动仿真）")
    add("python3 scripts/matrix_openflex_end_to_end.py --wave 1 --repeats 3 --dry-run")
    add("")
    add("# 全量执行 Wave 1（逐 cell 启动同一冻结栈）")
    add("python3 scripts/matrix_openflex_end_to_end.py --wave 1 --repeats 3 "
        "--out-root artifacts/stage8_failure_injection/<run>")
    add("")
    add("# 独立审计：从每个 result.json 重算分母/归因，校验冻结哈希钉，并与 summary 对账")
    add("python3 scripts/audit_stage8_matrix.py "
        "--run-root artifacts/stage8_failure_injection/<run> "
        "> artifacts/stage8_failure_injection/<run>/matrix_audit.json")
    add("")
    add("# 生成结果文档")
    add("python3 scripts/render_stage8_matrix_results.py "
        "--summary artifacts/stage8_failure_injection/<run>/matrix_summary.json")
    add("```")
    add("")
    add("隔离：`ROS_DOMAIN_ID=83`；`bash /tmp/opencode/e1_env.sh <cmd>`。")
    add("")
    add("## 5. 局限与下一步")
    add("")
    add("- 仅 MuJoCo 仿真，`physical_verification=false`，不作为物理结论。")
    add("- 导航仍为**确定性比例基线（无避障），不是 Nav2**；正式 Nav2 主张属阶段 3。")
    add("- 随机槽位在**冻结单红 fixture 的注册槽位**内抽样；超出单视点可见/可达范围的槽位"
        "会以具名失败记录（不制造成功）。")
    add("- 感知类的模糊/遮挡/无效深度由真实停稳帧的**确定性编辑**复现（单红场景无法自然产生），"
        "每条编辑均在 §3 记录；目标缺失/错类为真实帧上的自然颜色拒绝。")
    add("- 下一步：Wave 2（不可达抓取、导航失败、放置失败）全链路执行，再并入阶段 9 统计。")
    add("")
    if notes.strip():
        add("## 6. 运行谱系与修正记录")
        add("")
        add(notes.strip())
        add("")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=None)
    parser.add_argument("--notes", type=Path, default=None,
                        help="optional markdown appendix (run lineage / fixes)")
    args = parser.parse_args()
    summary = json.loads(Path(args.summary).read_text())
    notes = Path(args.notes).read_text() if args.notes else ""
    output = args.output or (Path(args.summary).parent / "STAGE8_FAILURE_INJECTION_RESULTS_CN.md")
    output.write_text(render(summary, notes=notes), encoding="utf-8")
    print(output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())