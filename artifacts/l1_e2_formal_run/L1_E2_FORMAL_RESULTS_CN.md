# E2（C2）站位选择四策略消融正式结果（128 条，L1 补丁 v4）

- 范围：`4 方法 × 16 冻结条件 × 2 重复 = 128` 条 **plan-only** 记录（E2 冻结矩阵的 128 行）。
- **128/128 全部通过 `openflex_l1_results.validate_result` 校验**（`l1_e2_formal_summary.json`
  `rows_validated=128`）。
- `physical_verification=false`、`trajectory_execution=false`；E2 只做规划与状态有效性检查，
  **未执行任何轨迹**，全部为 MuJoCo 仿真-only，不计物理验证。
- 全部失败计入分母，未修改 E1 的 1440 行冻结 manifest；协议审计
  （`l1_protocol_audit.json` `passed=true`）确认 E1=1440、E2=128 维度不变，重生成 manifest 与归档字节一致
  （`sha256=28de4272…`）。未读取任何仿真物体位姿 / Oracle。

## 补丁来源（明确标注为“新增/打补丁”，不改 E1）

E2 原 128 行冻结矩阵保留为归档、E1 未被改动。本结果由**新写的、明确标注的 L1 补丁**驱动，
配置为 `l1_e2_station_frozen.yaml`
（`supplement_version = l1_e2_station_selection_supplement_v4_neighborhood_whole_body_deterministic_path`，
`supersedes` v3）：

- 冻结 E2 因子层的坐标按 E1 目标规则映射到**实测可达带**（`target_remap`：height `low=0.56/high=1.36`、
  depth `near=2.01/far=1.78`、side `left=1.35/right=0.85`，姿态单位四元数，容差
  `position 0.01 m / orientation 0.1 rad`）。
- 站位模型为**限定邻域整身**：站位=底盘位姿 + 小邻域（10 cm / 5°），在邻域内用碰撞感知
  `right_whole_body` 整身 IK 置入升降带约束求端点。
- B3 的“路径验证”为**确定性碰撞检查**（v4 关键改动）：把端点位姿（解出的 8 关节 + 平面底盘）沿接近轴
  平移 `pre_grasp_offset_m=0.15 m`，对端点↔平移位姿的配置空间段以 `path_check_steps=30` 固定步长采样，
  每个采样点必须通过 `/check_state_validity`。**不再使用采样规划器**。

> 变更理由：v3 及更早的“路径验证”用 `right_arm_with_lift` OMPL plan-only，
> 实测该原语**不可复现**（stow→endpoint 规划成功率仅约 20–60%，且随 attempts/time/tolerance
> **非单调**），导致 B2/B3 满门在重复间翻转；改回预抓取 IK 亦不可复现（冻结整身 IK 插件对多解目标
> 跨调用返回不同解）。故 v4 改为无需 IK、无需规划器的确定性原语。

## 总表（满门 = arrival 有效 ∧ 端点可行 ∧ 接近有效 ∧ 撤离有效）

| 方法 | 满门成功 | 成功率 | 到达有效 | 端点可行 | 接近有效 | 撤离有效 | 条件匹配 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `B0_fixed_station` | **4/32** | 12.50% | 32 | 4 | 4 | 4 | 16 |
| `B1_reachability_score` | **14/32** | 43.75% | 32 | 14 | 14 | 14 | 17 |
| `B2_condition_preserving` | **16/32** | 50.00% | 32 | 16 | 16 | 16 | 32 |
| `B3_condition_and_path_validation` | **16/32** | 50.00% | 32 | 16 | 16 | 16 | 32 |

## 核心消融结论

- **固定站位 → 可达评分 → 条件保留是单调增益**：`B0 4 < B1 14 < B2 16`（分母 32）。
  固定站位（`cm_low_105_245`/`bt_low_105_245`）只在与其带一致的目标上偶然可行（`high/near/right`
  等 2 条件）；可达评分（忽略升降带）会选到带不匹配的站位而失败（条件匹配仅 17/32）；
  条件保留按带匹配后端点可行率翻倍（条件匹配 32/32）。
- **B3 未优于 B2（`B3=B2=16/32`）**：确定性路径验证在本冻结场景内**不区分**——凡端点可行处，
  确定性撤回均一致通过；不存在“端点可行但路径受碰撞阻塞”的站点，因此 B3 的额外校验只增加
  `mean_planning_calls`（B2 38.2 → B3 38.2，且 B3 满门分布与 B2 完全相同）。
- 之前**采样规划变体**曾测到 `B3 12 > B2 8`，但按重复复核该差值由 OMPL 噪声驱动（满门在重复间翻转），
  **不作为可复现结论**；本表 B2/B3 差异为 0 是诚实结果。

## 条件分布（满门成功集中在 `near` 目标）

- `far` 深度目标：全方法 0 成功（端点不可行）。
- `B0` 成功：`{blocked_direct_transfer, condition_mixture} × high/near/right`（2 条件 × 2 重复）。
- `B1` 成功：两诊断任务的 `high/near/{left,right}` 与 `low/near/{left,right}`（7 条件，含 1 处重复抖动）。
- `B2 = B3` 成功：两诊断任务的 `high/near/{left,right}` 与 `low/near/{left,right}`（8 条件 × 2 重复）。

## 失败阶段归因

| 方法 | 端点不可行 | 接近失败 | 撤离失败 | 预算耗尽 | 成功 |
|---|---:|---:|---:|---:|---:|
| `B0_fixed_station` | 28 | 0 | 0 | 0 | 4 |
| `B1_reachability_score` | 18 | 0 | 0 | 0 | 14 |
| `B2_condition_preserving` | 16 | 0 | 0 | 0 | 16 |
| `B3_condition_and_path_validation` | 0 | 0 | 0 | 16 | 16 |

B3 的失败全部具名为 `pool_exhausted`（fail-closed）；由于确定性路径恒通过，其耗尽与 B2 选站一致。

## 可复现性（证明 2 次重复是真实且稳定的采样）

每方法 16 条件的重复间**满门翻转数**：

| 方法 | 满门翻转 | 选站翻转 |
|---|---:|---:|
| `B0_fixed_station` | 0/16 | 0/16 |
| `B1_reachability_score` | 0/16 | 3/16 |
| `B2_condition_preserving` | 0/16 | 0/16 |
| `B3_condition_and_path_validation` | 0/16 | 1/16 |

- B0/B2/B3 的满门结果**完全稳定**（0 翻转），B3 的路径原语确定性由 `pathdet` 探针（8/8 一致）佐证。
- B1 有 3/16 选站抖动、但 0/16 满门抖动：残余来自冻结整身 IK 插件对**去约束（无升降带）多解目标**
  的跨调用差异（B1 的 `free` 评分用去带 IK）。该抖动不改变满门结论，作为残余非确定性如实标注。

## 资产与哈希

| 资产 | sha256 |
|---|---|
| E2 补丁配置 `l1_e2_station_frozen.yaml` (v4) | `5d7a0446…` |
| 选站模块 `scripts/openflex_e2_station_selection.py` | `698f893d…` |
| 执行器 `scripts/run_l1_e2_formal.py` | `fe2151fc…` |
| 汇总 `scripts/summarize_l1_e2_formal.py` | `74cf9f44…` |
| 冻结协议 manifest（E1 1440 + E2 128） | `28de4272…` |
| 冻结初态 `state_sha256` | `cf086116…` |

- 运行 manifest 记为 `git_revision=5b952cf…`、`frozen_manifest_sha256=291c2d8b…`、
  `supplement_sha256=5d7a0446…`、`protocol_manifest_sha256=28de4272…`。
- 现场为单一 plan-only `move_group`（`require_controllers:=false`、能力桥全关），
  每次运行末尾 `cleanup_stack` 关闭 MuJoCo/MoveIt，无执行。
