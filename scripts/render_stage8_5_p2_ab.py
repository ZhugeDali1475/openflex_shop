#!/usr/bin/env python3
"""Render the Stage-8.5 P2 Nav2 approach A/B as a Chinese evidence report.

Reads every ``<arm>/run_<i>/result.json`` and reports the same denominator for both
arms: arrival success, endpoint error, elapsed time, waypoint count and the named
terminal.  An attempt whose ``result.json`` is a plain-text marker (the stack never
exposed ``/navigate_to_pose``) is counted as a named unavailability, never dropped.
"""

import argparse
import json
from pathlib import Path

ARMS = ("baseline", "nav2")


def _try_load(path):
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text())
    except json.JSONDecodeError:
        return "unavailable"


def _runs(root, arm):
    rows = []
    for run_dir in sorted((root / arm).glob("run_*")):
        path = run_dir / "result.json"
        doc = _try_load(path)
        if doc is None:
            rows.append({"run": run_dir.name, "state": "missing"})
            continue
        if doc == "unavailable":
            rows.append({"run": run_dir.name, "state": "stack_unavailable"})
            continue
        nav = doc.get("navigation") or {}
        rows.append({
            "run": run_dir.name,
            "state": "ok" if nav.get("ok") and not doc.get("fail_closed")
                     else "failed",
            "outcome": (nav.get("outcome")
                        or "，".join(doc.get("failure_reasons") or [])
                        or "fail_closed_unnamed"),
            "error_m": (nav.get("error") or {}).get("distance_m"),
            "error_deg": (nav.get("error") or {}).get("dyaw_deg"),
            "elapsed": nav.get("elapsed_sec"),
            "waypoints": nav.get("waypoint_count"),
            "fail_closed": doc.get("fail_closed"),
            "inside_window": (doc.get("window_check") or {})
                             .get("inside_manipulation_window"),
            "named": nav.get("named_failures") or [],
        })
    return rows


def render(root):
    root = Path(root)
    data = {arm: _runs(root, arm) for arm in ARMS}
    lines = []
    lines.append("# Stage 8.5 P2：Nav2 approach A/B（同分母 3 次重复，仅仿真）\n")
    lines.append("## 设计\n")
    lines.append(
        "- 条件 A：确定性 baseline（`sim_navigation_node` 提供 `/navigate_to_pose`，"
        "用真值里程计直接驱动到点）。")
    lines.append(
        "- 条件 C（本实验采用）：v9 Nav2 链（`bt_navigator` 等提供同一 `/navigate_to_pose`）+ "
        "完整 v9 定位（FAST-LIO2 + ICP）。计划中的条件 B（Nav2 + 真值 TF 隔离导航）**未运行**："
        "当前 `v9_nav2.launch.py` 把 LIO/ICP 与 Nav2 绑在一起，且真值 TF 开关在 launch 内硬编码为关。")
    lines.append(
        "- 两臂跑**同一个** P1 探针、同一 P0 站位、同一起点、同一 `--via-row-y 2.70` 绕架折线，"
        "各 3 次，每次从 home 重新起栈；失败/超时也留在分母里。")
    lines.append(
        "- 就绪判据：两个 lifecycle_manager 均 `Managed nodes are active` 且 ICP `publishing TF map -> odom`，"
        "避免把「起栈未完成」误记为导航失败。")
    lines.append("")
    totals = {}
    for arm in ARMS:
        rows = data[arm]
        attempts = len(rows)
        success = sum(1 for r in rows if r["state"] == "ok")
        totals[arm] = (success, attempts)
    lines.append("## 到达成功率\n")
    lines.append("| 臂 | 成功 / 次数 | 成功率 |")
    lines.append("|---|---:|---:|")
    for arm in ARMS:
        success, attempts = totals[arm]
        rate = "—" if attempts == 0 else f"{success / attempts:.3f}"
        lines.append(f"| {arm} | {success} / {attempts} | {rate} |")
    lines.append("")
    lines.append("## 逐次明细\n")
    lines.append("| 臂 | 运行 | 状态 | 终态 | 终点距离 (m) | 终点偏航 (°) | 耗时 (s) | 航点 | 操作窗 | 具名失败 |")
    lines.append("|---|---|---|---|---:|---:|---:|---:|---|---|")
    for arm in ARMS:
        for r in data[arm]:
            if r["state"] in ("missing", "stack_unavailable"):
                lines.append(f"| {arm} | {r['run']} | {r['state']} | — | — | — | — | — | — | — |")
                continue
            err_m = "—" if r["error_m"] is None else f"{r['error_m']:.4f}"
            err_d = "—" if r["error_deg"] is None else f"{r['error_deg']:.3f}"
            elapsed = "—" if r["elapsed"] is None else f"{r['elapsed']:.1f}"
            named = "，".join(r["named"]) if r["named"] else "—"
            lines.append(
                f"| {arm} | {r['run']} | {r['state']} | `{r['outcome']}` "
                f"| {err_m} | {err_d} | {elapsed} | {r['waypoints']} "
                f"| {r['inside_window']} | {named} |")
    lines.append("")
    lines.append("## 结论口径\n")
    lines.append(
        "- 只有当两臂的成功率并列展示时，A/B 才有意义；单看 Nav2 臂的数字会丢失基线。")
    lines.append(
        "- `物理验证=False`：全部为仿真；Nav2 失败必须落到具名终态，不能算作成功。")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--report", type=Path, default=None)
    args = parser.parse_args()
    report = args.report or (args.root / "P2_NAV2_AB_RESULTS_CN.md")
    report.write_text(render(args.root))
    print(report)


if __name__ == "__main__":
    main()
