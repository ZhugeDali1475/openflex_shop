#!/usr/bin/env python3
"""Render the P0 base-pose feasibility result as a Chinese evidence report."""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path


def fmt(value, digits=4):
    if value is None:
        return "—"
    if isinstance(value, bool):
        return "是" if value else "否"
    if isinstance(value, (int, float)):
        if not math.isfinite(float(value)):
            return "—"
        return f"{float(value):.{digits}f}"
    return str(value)


def load(path):
    return json.loads(Path(path).read_text())


def map_section(per_base, center_offsets, field="task_orientation_feasible",
                title=None, union_yaw=False):
    slice_rows = ([entry for entry in per_base
                   if abs(float(entry["offset_from_center"][2])) <= 1.0e-9]
                  if not union_yaw else per_base)
    if not slice_rows:
        return "_（没有中心偏航切片）_"
    x_values = sorted({round(float(entry["offset_from_center"][0]), 9) for entry in slice_rows})
    y_values = sorted({round(float(entry["offset_from_center"][1]), 9) for entry in slice_rows})
    grouped: dict[tuple[float, float], list] = {}
    for entry in slice_rows:
        key = (round(float(entry["offset_from_center"][0]), 9),
               round(float(entry["offset_from_center"][1]), 9))
        grouped.setdefault(key, []).append(entry)
    lines = [title] if title else []
    lines += ["| y \\ x (m) | " + " | ".join(f"{value:+.2f}" for value in x_values) + " |",
              "| --- | " + " | ".join("---" for _ in x_values) + " |"]
    for y in reversed(y_values):
        cells = []
        for x in x_values:
            entries = grouped.get((x, y))
            feasible = bool(entries and any(entry.get(field) for entry in entries))
            if not entries:
                cells.append("?")
            elif abs(x - center_offsets[0]) <= 1e-9 and abs(y - center_offsets[1]) <= 1e-9:
                cells.append("O" if feasible else "X")
            else:
                cells.append("#" if feasible else ".")
        lines.append(f"| {y:+.2f} | " + " | ".join(cells) + " |")
    lines.append("")
    lines.append("`#` 可行；`.` 不可行；`O` 标称站位可行；`X` 标称站位不可行。"
                 + (" 每个格子表示该 (x, y) 至少一个 yaw 可行。" if union_yaw else ""))
    return "\n".join(lines)


def top_bases(per_base, limit=8):
    feasible = [entry for entry in per_base if entry.get("feasible")]
    feasible.sort(key=lambda entry: (
        int(entry.get("feasible_orientation_count") or 0),
        float((entry.get("best") or {}).get("joint_margin_rad") or 0.0),
        float((entry.get("best") or {}).get("manipulability_min_sv") or 0.0)),
        reverse=True)
    if not feasible:
        return "_没有可行基座位姿。_"
    lines = ["| x (m) | y (m) | yaw (deg) | 精确朝向可行 | 可行朝向数 | 最小关节裕度 (rad) | 最小奇异值 | TCP 误差 (m) |",
             "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for entry in feasible[:limit]:
        best = entry.get("best") or {}
        lines.append("| {} | {} | {} | {} | {} | {} | {} | {} |".format(
            fmt(entry["base_xyyaw"][0], 3), fmt(entry["base_xyyaw"][1], 3),
            fmt(math.degrees(entry["base_xyyaw"][2]), 2),
            fmt(entry.get("task_orientation_feasible")),
            entry.get("feasible_orientation_count"), fmt(best.get("joint_margin_rad"), 4),
            fmt(best.get("manipulability_min_sv"), 4), fmt(best.get("tcp_error_m"), 4)))
    return "\n".join(lines)


def tolerance_section(summary, key):
    tolerance = summary.get(key)
    if not tolerance:
        return "_（没有容忍区间）_"
    axis = tolerance.get("axis") or {}
    lines = ["| 方向 | 容忍半宽 |", "| --- | --- |",
             f"| dx | {fmt(tolerance.get('dx_m'), 3)} m |",
             f"| dy | {fmt(tolerance.get('dy_m'), 3)} m |",
             f"| dyaw | {fmt(tolerance.get('dyaw_deg'), 2)}° |",
             f"| 盒内采样点 | {tolerance.get('sampled_poses_in_box')} |",
             f"| 盒内全部可行 | {fmt(tolerance.get('all_feasible'))} |"]
    if axis:
        lines += ["", "单轴可达距离（其余轴保持在中心）：",
                  "| 轴 | 正向 | 负向 |", "| --- | --- | --- |",
                  f"| x | {fmt(axis.get('x_plus'), 3)} m | {fmt(axis.get('x_minus'), 3)} m |",
                  f"| y | {fmt(axis.get('y_plus'), 3)} m | {fmt(axis.get('y_minus'), 3)} m |",
                  f"| yaw | {fmt(math.degrees(axis.get('yaw_plus') or 0.0), 2)}° | "
                  f"{fmt(math.degrees(axis.get('yaw_minus') or 0.0), 2)}° |"]
    return "\n".join(lines)


def task_section(name, data):
    coarse = data["coarse"]
    fine = data.get("fine")
    summary = coarse["summary"]
    reference = data.get("reference") or {}
    lines = [f"## {name}", ""]
    lines.append("参考任务位姿（记录自成功运行）：")
    lines.append("")
    lines.append(f"- TCP 位置：`{reference.get('tcp_position_m')}`")
    lines.append(f"- TCP 姿态 xyzw：`{reference.get('tcp_quaternion_xyzw')}`")
    lines.append(f"- 标称基座：`{reference.get('nominal_base_xyyaw')}`")
    lines.append(f"- 朝向来源：{reference.get('orientation_label')}")
    lines.append("")
    lines.append("### 粗扫结果")
    lines.append("")
    lines.append("| 指标 | 值 |")
    lines.append("| --- | --- |")
    lines.append(f"| 标称站位可行（任一允许朝向） | {fmt(summary.get('nominal_feasible'))} |")
    lines.append(f"| 标称站位精确任务朝向可行 | {fmt(summary.get('nominal_task_orientation_feasible'))} |")
    lines.append(f"| 采样基座数 | {summary.get('sampled_bases')} |")
    lines.append(f"| 可行基座数（任一允许朝向） | {summary.get('feasible_bases')} |")
    lines.append(f"| 可行基座比例（任一允许朝向） | {fmt(summary.get('feasible_base_fraction'), 4)} |")
    lines.append(f"| 精确任务朝向可行基座数 | {summary.get('task_orientation_feasible_bases')} |")
    lines.append(f"| 精确任务朝向可行比例 | {fmt(summary.get('task_orientation_feasible_fraction'), 4)} |")
    lines.append(f"| 推荐基座（稳健） | `{summary.get('recommended_base_xyyaw')}` |")
    lines.append(f"| 推荐基座精确任务朝向可行 | {fmt(summary.get('recommended_task_orientation_feasible'))} |")
    lines.append(f"| 精确朝向推荐基座 | `{summary.get('exact_recommended_base_xyyaw')}` |")
    for label, key in (("标称站位", "nominal_pocket"),
                       ("稳健推荐站位", "recommended_pocket"),
                       ("精确朝向推荐站位", "exact_recommended_pocket")):
        pocket = summary.get(key)
        if pocket:
            lines.append(
                f"| {label}局部稳健度（26 邻域可行比例） | "
                f"{fmt(pocket.get('feasible_fraction'), 3)} "
                f"({pocket.get('feasible_neighbours')}/{pocket.get('neighbours')})"
                f"{'，孤立点' if pocket.get('isolated') else ''} |")
    lines.append("")
    lines.append("标称站位容忍区间（粗扫离散网格）：")
    lines.append("")
    lines.append(tolerance_section(summary, "nominal_tolerance"))
    lines.append("")
    if summary.get("recommended_base_xyyaw"):
        lines.append("稳健推荐站位容忍区间（粗扫离散网格）：")
        lines.append("")
        lines.append(tolerance_section(summary, "recommended_tolerance"))
        lines.append("")
    if summary.get("exact_recommended_base_xyyaw"):
        lines.append("精确朝向推荐站位容忍区间（粗扫离散网格）：")
        lines.append("")
        lines.append(tolerance_section(summary, "exact_recommended_tolerance"))
        lines.append("")
    lines.append("基座可行域（精确任务朝向，跨 yaw 取并集）：")
    lines.append("")
    nominal = summary.get("nominal") or {}
    center_offsets = [0.0, 0.0, 0.0]
    lines.append(map_section(coarse["per_base"], center_offsets,
                             "task_orientation_feasible",
                             "**精确任务朝向**（不加手腕 yaw 修正）：",
                             union_yaw=True))
    lines.append("")
    lines.append(map_section(coarse["per_base"], center_offsets, "feasible",
                             "**任一允许朝向**（含 ±yaw 手腕修正）：",
                             union_yaw=True))
    lines.append("")
    lines.append("可行基座排序（最多 8 个）：")
    lines.append("")
    lines.append(top_bases(coarse["per_base"]))
    lines.append("")
    lines.append("失败归因计数（基座级）：")
    lines.append("")
    histogram = summary.get("failure_histogram") or {}
    if histogram:
        lines.append("| 原因 | 次数 |")
        lines.append("| --- | --- |")
        for reason, count in sorted(histogram.items()):
            lines.append(f"| `{reason}` | {count} |")
    else:
        lines.append("_无失败归因计数。_")
    lines.append("")
    if fine:
        fine_summary = fine.get("summary") or {}
        lines.append("### 推荐站位细扫")
        lines.append("")
        lines.append("| 指标 | 值 |")
        lines.append("| --- | --- |")
        lines.append(f"| 细扫中心 | `{fine_summary.get('nominal_xyyaw')}` |")
        lines.append(f"| 细扫中心可行（任一允许朝向） | {fmt(fine_summary.get('nominal_feasible'))} |")
        lines.append(f"| 细扫中心精确任务朝向可行 | {fmt(fine_summary.get('nominal_task_orientation_feasible'))} |")
        lines.append(f"| 采样基座数 | {fine_summary.get('sampled_bases')} |")
        lines.append(f"| 可行基座数 | {fine_summary.get('feasible_bases')} |")
        lines.append(f"| 可行基座比例 | {fmt(fine_summary.get('feasible_base_fraction'), 4)} |")
        lines.append("")
        lines.append("细扫中心容忍区间：")
        lines.append("")
        lines.append(tolerance_section(fine_summary, "nominal_tolerance"))
        lines.append("")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    result = load(arguments.result)
    output = arguments.output
    output.mkdir(parents=True, exist_ok=True)
    lines = ["# P0 基座位姿可行域图（pickup + delivery）", ""]
    lines.append(f"- 生成时间：{datetime.now().isoformat(timespec='seconds')}")
    lines.append(f"- 范围：`{result.get('scope')}`")
    lines.append(f"- 模式：`{result.get('mode')}`；`physical_verification={result.get('physical_verification')}`；"
                 f"`trajectory_execution={result.get('trajectory_execution')}`")
    lines.append(f"- 失败闭锁：{fmt(result.get('fail_closed'))}；原因：{result.get('failure_reasons')}")
    lines.append("")
    lines.append("## 方法与边界")
    lines.append("")
    lines.append("对“成功运行记录下来的精确 TCP 抓取位姿 / 释放位姿”做基座平面网格扫描：")
    lines.append("`/compute_ik` 求 8-DOF 右臂+升降解 → `/check_state_validity` 全机器人有效性 → "
                 "MuJoCo 冻结场景环境接触审计 → 关节限位裕度与 TCP 雅可比可操作度。")
    lines.append("")
    lines.append("- 仅规划，不执行任何轨迹；`physical_verification=false`。")
    lines.append("- 冻结场景/货架 YAML 不改；货架碰撞体按 `obstacle_margin_m` 外扩后装入 MoveIt 并回读。")
    lines.append("- 每个基座都计入分母；IK 失败、状态无效、MuJoCo 接触、关节裕度不足都具名记录。")
    lines.append("- 可行定义：IK 成功 + 全机器人状态有效 + 无 MuJoCo 环境接触 + 最小关节裕度 ≥ "
                 "`FEASIBILITY_MARGIN_RAD`。")
    lines.append("")
    lines.append("## 证据哈希")
    lines.append("")
    lines.append("| 文件 | SHA-256 |")
    lines.append("| --- | --- |")
    for label, value in (result.get("reference_hashes") or {}).items():
        if isinstance(value, dict) and "path" in value:
            lines.append(f"| {label} | `{value.get('sha256')}` |")
    lines.append(f"| scene_model | `{result.get('scene_model_sha256')}` |")
    lines.append(f"| shelf_scene | `{result.get('shelf_scene_sha256')}` |")
    lines.append(f"| scene_config | `{result.get('scene_config_sha256')}` |")
    lines.append(f"| probe_source | `{result.get('probe_source_sha256')}` |")
    lines.append("")
    measured = result.get("measured_base_xyyaw")
    if measured:
        lines.append(f"- 实测初始基座：`{measured}`；实测状态有效：{fmt(result.get('measured_state_valid'))}")
        lines.append("")
    for task in ("pickup", "delivery"):
        if task in (result.get("tasks") or {}):
            lines.append(task_section(task, result["tasks"][task]))
            lines.append("")
    lines.append("## 解释与下一步")
    lines.append("")
    lines.append("这张图回答的是“导航终点误差必须控制在多大以内，以及应该把站位选在哪里”，"
                 "而不是“Nav2 本身准不准”。")
    lines.append("")
    lines.append("- 若标称站位可行但容忍区间很窄，P2 的 Nav2 goal tolerance 必须小于该区间，"
                 "否则必须在 P3 加末端相对重定位/有界微调。")
    lines.append("- 若标称站位不可行而附近存在可行站位，说明当前失败不是 IK 算法本身，"
                 "而是“任务条件化站位”没有选对；这正是 P1/P3 要接入的决策变量。")
    lines.append("- 若两个任务的可容忍方向不同（例如 pickup 对 y 敏感、delivery 对 x 敏感），"
                 "站位选择必须按任务条件化，不能用一个固定标称点覆盖所有任务。")
    lines.append("")
    lines.append("下一步：P1 定义移动小脑接口（`navigate_to_task_pose` / `adjust_base`），"
                 "P2 做 approach 段 baseline vs Nav2 A/B，P3 做到达后相对重定位 + IK 恢复，"
                 "P4 新增 Wave 3 矩阵。")
    lines.append("")
    path = output / "BASE_POSE_FEASIBILITY_CN.md"
    path.write_text("\n".join(lines) + "\n")
    print(path)


if __name__ == "__main__":
    main()