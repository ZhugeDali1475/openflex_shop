# P3：有界基座修正 + IK 重试恢复率（stage 8.5）

## 目的

P1 证明小脑能把基座**导航到** P0 任务站位；P3 回答下一问：当到达位姿带有扰动时，
一次有界的 `adjust_base`（上限 10 cm / 5°）能否把基座送回机械臂**真正可操作**的位置。

## 方法

- 输入：P0 的逐站位 IK 可行性表 `feasible_region_<task>.csv`（coarse + fine），
  以及 `summary_<task>.json` 给出的推荐站位。
- 扰动网格：`x,y ∈ {−10,−5,−2,0,+2,+5,+10} cm`，`yaw ∈ {−5,−3,−1,0,+1,+3,+5}°`，
  每个任务 7×7×7 = **343 个 cell**。
- 恢复策略：到达误差在操作窗内 → 不修正；否则用 `plan_recovery` 生成 ≤ `max_steps`
  段 body-frame 修正，经 `compose_adjust` 精确应用后查表判定 IK。
- 判据：
  - `ik_recovery_rate`：修正后落点的最近邻 P0 样本 IK 可行（**主判据**）。
  - `window_recovery_rate`：落点是否进入 `clamps_for_task` 的操作窗（更严格，见下）。
  - `robust_rate` / `robust_fraction_mean`：假设执行残差为 P1 实测的 7.1 mm / 0.46°，
    在落点周围 8 方向 × 2 个 yaw 符号上取最坏情况。

本探针 **不移动基座**，是决策层复算；IK 判据来自 P0 已测数据，不是新的物理实验。

## 结果

| 运行 | cells | 覆盖率 | IK 恢复率 | 操作窗恢复率 | 残差稳健(全可行) | 残差稳健(均值) |
|---|---:|---:|---:|---:|---:|---:|
| pickup, 1 步 | 343 | 1.00 | 0.799 | 0.391 | — | — |
| pickup, 2 步 | 343 | 1.00 | **1.000** | 0.592 | — | — |
| pickup, 2 步 + 7.1 mm 残差 | 343 | 1.00 | 1.000 | 0.592 | **1.000** | 1.000 |
| delivery, 1 步 | 343 | 1.00 | 0.764 | 0.563 | — | — |
| delivery, 2 步 | 343 | 1.00 | **1.000** | 0.799 | — | — |
| delivery, 2 步 + 7.1 mm 残差 | 343 | 1.00 | 1.000 | 0.799 | **0.000** | **0.390** |

分轴（2 步、精确落点）：

| 任务 | 轴 | 2 cm | 5 cm | 10 cm |
|---|---|---:|---:|---:|
| pickup | dx | 1.000 | 1.000 | 1.000 |
| pickup | dy | 1.000 | 1.000 | 1.000 |
| delivery | dx | 1.000 | 1.000 | 1.000 |
| delivery | dy | 1.000 | 1.000 | 1.000 |

（表中为 IK 恢复率；分轴的窗口恢复率与残差稳健数据见各自 `result.json`。）

## 结论

1. **单步不足以覆盖 ±10 cm 对角扰动**。对角 14.1 cm 超过 10 cm 的单次上限，需要第二步；
   单步时 pickup 79.9%、delivery 76.4%，两步时两者均 100%。这与 `MAX_ADJUST_XY_M`
   的审计上限一致，说明恢复必须允许 `max_steps ≥ 2`。
2. **delivery 站位没有残差裕度**。精确落点 100% 可行，但在 P1 实测的 7.1 mm / 0.46°
   执行残差下，8 方向全部可行的 cell 为 0，平均仅 39.0% 方向可行；pickup 为 100%。
   这与 P0 的 `station_quality=fragmented`（fine 扫描 51/125 可行）一致：delivery 的
   可行集是碎裂刀锋状，恢复成功依赖落点精度，而不是鲁棒裕度。
3. **窗口恢复率低于 IK 恢复率是设计使然**。到达即可行（`ik_ok_without_adjust`）时小脑
   不修正，因此小扰动下反而更多 cell 停留在操作窗之外；这不是失败，而是"IK 已可行就
   不额外挪动基座"的策略。真正需要关注的是 `ik_recovery_rate` 与残差稳健度。

## 期间修复的两个契约缺陷

P3 复算暴露出 `plan_recovery` 两处会让修正方向出错的问题，已在 `mobile_cerebellum.py`
修复并加回归测试：

1. **符号反向**：`pose_error` 返回"目标 − 实测"，而 `plan_recovery` 对分量取负，等于把
   基座推离目标。`dock_to_shelf` 正是这样调用，实际会放大误差。
2. **坐标系错配**：修正量在目标系规划，却由 `compose_adjust` 按当前 body 系执行；当存在
   朝向误差时留下约 `10 cm × sin(5°) ≈ 8.7 mm` 的侧向偏差。现改为先旋进 body 系。

## 证据

- `artifacts/stage8_5_success_rate/p3_adjust_recovery/exact_{pickup,delivery}_steps{1,2}/result.json`
- `artifacts/stage8_5_success_rate/p3_adjust_recovery/residual_{pickup,delivery}_steps2/result.json`

复现：

```bash
PYTHONNOUSERSITE=1 python3 scripts/probe_mobile_cerebellum_p3.py \
  --feasibility-dir artifacts/stage8_5_success_rate/base_pose_feasibility/full_20261204_105201 \
  --task delivery --max-steps 2 \
  --output artifacts/stage8_5_success_rate/p3_adjust_recovery/exact_delivery_steps2
```
