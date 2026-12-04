# Stage 8.5 Wave 3 失败注入矩阵（新增三类 cell）

## 口径声明

- Wave-3 **只测子技能目标**：导航到站（`nav_backend_ab`）与到站后 IK 恢复（`docking_error` / `base_pose_perturbation`），**不是完整取放交付**。
- 因此它的 `end_to_end_success` 计数**不可与 Wave 1/2 的端到端成功率直接合并**；此处沿用 `audit_stage8_matrix.py` 的分母/归因/冻结哈希钉口径，但**分开统计**。
- 全部 cell 为 `physical_verification=False`（仅仿真）。

## 总量

| 指标 | 数值 |
|---|---:|
| 分母（cell 数） | 12 |
| 子技能成功 | 7 |
| fail_closed | 5 |
| 归因成立 | 12 / 12 |

## 分类统计

| 类别 | cell | 成功 | fail_closed | 归因成立 | 观测终态 |
|---|---:|---:|---:|---:|---|
| 10 cm/步调姿预算边界 | 3 | 1 | 2 | 3/3 | `docking_residual_exceeded`×2，`ik_recovered`×1 |
| 到站基座扰动（调姿可恢复） | 3 | 3 | 0 | 3/3 | `ik_recovered`×3 |
| 导航后端 A/B（baseline vs Nav2） | 6 | 3 | 3 | 6/6 | `arrived`×3，`navigation_cancelled`×3 |

## 逐 cell

| cell | 机制 | 观测终态 | 成功 | fail_closed | 归因 |
|---|---|---|---:|---:|---:|
| `base_pose_perturbation#1` | diagonal_10cm_needs_two_steps | `docking_residual_exceeded` | 否 | 是 | 是 |
| `base_pose_perturbation#2` | diagonal_10cm_plus_5deg | `docking_residual_exceeded` | 否 | 是 | 是 |
| `base_pose_perturbation#3` | single_axis_10cm_within_bound | `ik_recovered` | 是 | 否 | 是 |
| `docking_error#1` | base_offset_2cm | `ik_recovered` | 是 | 否 | 是 |
| `docking_error#2` | base_offset_5cm | `ik_recovered` | 是 | 否 | 是 |
| `docking_error#3` | base_offset_10cm | `ik_recovered` | 是 | 否 | 是 |
| `nav_backend_ab#baseline_1` | deterministic_baseline | `arrived` | 是 | 否 | 是 |
| `nav_backend_ab#baseline_2` | deterministic_baseline | `arrived` | 是 | 否 | 是 |
| `nav_backend_ab#baseline_3` | deterministic_baseline | `arrived` | 是 | 否 | 是 |
| `nav_backend_ab#nav2_1` | nav2_full_v9_localization | `navigation_cancelled` | 否 | 是 | 是 |
| `nav_backend_ab#nav2_2` | nav2_full_v9_localization | `navigation_cancelled` | 否 | 是 | 是 |
| `nav_backend_ab#nav2_3` | nav2_full_v9_localization | `navigation_cancelled` | 否 | 是 | 是 |

## Nav2 A/B 终点误差

| 臂 | cell | 终点距离 (m) | 终点偏航 (°) | 航点数 |
|---|---|---:|---:|---:|
| baseline | `nav_backend_ab#baseline_1` | 0.0072 | -0.464 | 4 |
| baseline | `nav_backend_ab#baseline_2` | 0.0072 | -0.462 | 4 |
| baseline | `nav_backend_ab#baseline_3` | 0.0071 | -0.449 | 4 |
| nav2 | `nav_backend_ab#nav2_1` | — | — | 4 |
| nav2 | `nav_backend_ab#nav2_2` | — | — | 4 |
| nav2 | `nav_backend_ab#nav2_3` | — | — | 4 |


## 分类结论

- **docking_error（3/3 恢复）**：单轴 2/5/10 cm 的基座扰动，在 2 步有界调姿内全部
  `ik_recovered`。与 P3 一致——单轴 10 cm 恰好等于 `MAX_ADJUST_XY_M` 上限，可恢复。
- **base_pose_perturbation（1/3，2 个 fail_closed）**：对角 10+10 cm（欧氏 14.1 cm，
  超过单步 10 cm 预算）与「对角 10 cm + 5°」均为 `docking_residual_exceeded`（一步不够、需
  两步）；而单轴 10 cm 仍在预算内 `ik_recovered`。这给出「每步 10 cm」调姿预算的清晰边界。
- **nav_backend_ab（baseline 3/3，Nav2 0/3）**：确定性 baseline 三次都 `arrived`（终点
  7.1–7.2 mm）；完整 v9 Nav2（条件 C）三次都在末段贴架站位 `navigation_cancelled`。归因见
  `nav2_stack.log`：ICP `Localization LOST (global_grid_candidate_ambiguity)` + 控制器
  `Failed to make progress`，是定位在货架前退化，而非起栈竞态（就绪门已排除）。

## 必须注意的口径

- 本矩阵 **7/12 是子技能成功**（到站 / IK 恢复），**不是交付成功率**，**不得与 Wave 1/2 的
  端到端成功率合并或直接比较**。Wave-3 的价值在于把失败谱收窄到「哪一步、为什么」。
- `physical_verification=False`：全部仅仿真。

## 验收达成

- 每类 ≥ 3 次：`docking_error` 3、`base_pose_perturbation` 3、`nav_backend_ab` 6（双臂各 3）。✔
- `audit_stage8_matrix.py`：`problems=[]`。✔
- 冻结哈希钉：6/6 通过。✔
- 归因成立：12/12。✔

## 证据

- 矩阵与摘要：`artifacts/stage8_5_success_rate/wave3/run_20261204_delivery/`
  （`matrix_summary.json` + 每个 cell 的 `result.json`）。
- 上游证据：`artifacts/stage8_5_success_rate/p2_nav2_ab/run_20261204_delivery_final/`、
  `artifacts/stage8_5_success_rate/p3_adjust_recovery/`。

复现：

```bash
python3 scripts/build_stage8_5_wave3.py \
  --p2-root artifacts/stage8_5_success_rate/p2_nav2_ab/run_20261204_delivery_final \
  --p3-root artifacts/stage8_5_success_rate/p3_adjust_recovery \
  --output artifacts/stage8_5_success_rate/wave3/run_20261204_delivery
python3 scripts/audit_stage8_matrix.py \
  --run-root artifacts/stage8_5_success_rate/wave3/run_20261204_delivery
python3 scripts/render_stage8_5_wave3.py \
  --output artifacts/stage8_5_success_rate/wave3/run_20261204_delivery
```
