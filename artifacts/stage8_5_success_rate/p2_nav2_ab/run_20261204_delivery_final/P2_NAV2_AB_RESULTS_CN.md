# Stage 8.5 P2：Nav2 approach A/B（同分母 3 次重复，仅仿真）

## 设计

- 条件 A：确定性 baseline（`sim_navigation_node` 提供 `/navigate_to_pose`，用真值里程计直接驱动到点）。
- 条件 C（本实验采用）：v9 Nav2 链（`bt_navigator` 等提供同一 `/navigate_to_pose`）+ 完整 v9 定位（FAST-LIO2 + ICP）。计划中的条件 B（Nav2 + 真值 TF 隔离导航）**未运行**：当前 `v9_nav2.launch.py` 把 LIO/ICP 与 Nav2 绑在一起，且真值 TF 开关在 launch 内硬编码为关。
- 两臂跑**同一个** P1 探针、同一 P0 站位、同一起点、同一 `--via-row-y 2.70` 绕架折线，各 3 次，每次从 home 重新起栈；失败/超时也留在分母里。
- 就绪判据：两个 lifecycle_manager 均 `Managed nodes are active` 且 ICP `publishing TF map -> odom`，避免把「起栈未完成」误记为导航失败。

## 到达成功率

| 臂 | 成功 / 次数 | 成功率 |
|---|---:|---:|
| baseline | 3 / 3 | 1.000 |
| nav2 | 0 / 3 | 0.000 |

## 逐次明细

| 臂 | 运行 | 状态 | 终态 | 终点距离 (m) | 终点偏航 (°) | 耗时 (s) | 航点 | 操作窗 | 具名失败 |
|---|---|---|---|---:|---:|---:|---:|---|---|
| baseline | run_1 | ok | `arrived` | 0.0072 | -0.464 | 39.3 | 4 | True | — |
| baseline | run_2 | ok | `arrived` | 0.0072 | -0.462 | 39.3 | 4 | True | — |
| baseline | run_3 | ok | `arrived` | 0.0071 | -0.449 | 39.5 | 4 | True | — |
| nav2 | run_1 | failed | `navigation_cancelled` | — | — | 174.3 | 4 | None | navigation_cancelled |
| nav2 | run_2 | failed | `navigation_cancelled` | — | — | 173.9 | 4 | None | navigation_cancelled |
| nav2 | run_3 | failed | `navigation_cancelled` | — | — | 174.1 | 4 | None | navigation_cancelled |

## 结论口径

- 只有当两臂的成功率并列展示时，A/B 才有意义；单看 Nav2 臂的数字会丢失基线。
- `物理验证=False`：全部为仿真；Nav2 失败必须落到具名终态，不能算作成功。

## 归因与结论

**A/B 结果（同分母，各 3 次）：baseline `3/3 arrived`，Nav2 `0/3`。**

- baseline 终点误差 7.1–7.2 mm、4 航点、约 39 s，全部落在 P0 操作窗内。它用真值里程计直接
  驱动到点，不受货架代价地图约束，因此是「理想到达」上界。
- Nav2 **三次都在第 3 段（末段 `y=3.55`，贴近货架）失败**，`failed_segment=3`、耗时约
  174 s（末段超时 150 s 后由探针取消），具名终态 `navigation_cancelled`，并伴随
  `arrived_outside_task_window`。前 3 段走廊通行（含 `y=2.70` 绕架）是成功的。
- 失败归因来自 `nav2_stack.log` 的具名日志：末段出现反复
  `icp_registration: Localization LOST (global_grid_candidate_ambiguity)`，控制器
  `Failed to make progress` 后 abort。也就是说，**完整 v9 定位（FAST-LIO2/ICP）在货架前
  退化**，导致 Nav2 无法把基座收进贴近货架的最终站位；这不是起栈竞态（已由就绪门排除：
  两个 lifecycle_manager 均 active 且 ICP 已在发布 `map -> odom` 后才开始）。

**因此结论是：在本场景下，完整 v9 Nav2（条件 C）不能替代确定性 baseline 完成到 P0 货架
站位的最终到达；走廊通行可行，末段贴架段不可行。** 这正好印证计划中「终点误差超出容忍区间
则进入 P3 docking」的拆分思路——Nav2 负责走廊通行到安全 standoff，再由 P3 有界微调完成
最后接近，而不是要求 Nav2 直接顶到货架前的站位。

**未测项（具名阻塞，非结论）：** 条件 B（Nav2 + 真值 TF 隔离导航）未运行，因为当前
`v9_nav2.launch.py` 将 LIO/ICP 与 Nav2 绑定，真值 TF 开关硬编码为关。若要判断「纯 Nav2
导航器」本身的到达能力，需要新增一个真值 TF 变体 launch 后再测。
