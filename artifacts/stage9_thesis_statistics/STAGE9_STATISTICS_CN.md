# 阶段 9：论文统计与证据整理（仅仿真，`physical_verification=false`）

本文件是**论文数据层的唯一汇总入口**：把阶段 0–8.6 已归档的全部批次按 §9 要求分项统计，
每条数字都给出**分母**与**证据文件**，失败/超时/基础设施中断一律计入分母、具名归因、不删除。
**不新跑任何实验**；本文件只做已归档证据的合并与核对。

> 硬边界：全部结果 `physical_verification=false`，纯 MuJoCo 仿真，无硬件。
> **条件 A / B / C 分层报告，绝不合并成功率**（见 §0）。
> 冻结探针/资产（`scene.xml`、`shelf_scene.yaml`、`runtime.yaml`、阶段 6/7/8 冻结探针）未改。

---

## 0. 实验分层与分母口径（读图须知）

| 层 | 含义 | 载体 | 本文件出现处 |
| --- | --- | --- | --- |
| **条件 A** | 确定性 baseline（`sim_navigation` / 直达站位） | 真值或估计定位 | §2 对照、§5 D2-A |
| **条件 B** | 真值 TF 隔离（仿真器直接发 `map->odom`/`odom->base_link`，ICP 关）——**仅用于阶段 6 抓取共驻**，位姿泄漏，**单独统计、绝不与 C 合并** | 真实 Nav2（+ 精腿 baseline） | §7 |
| **条件 C** | 正式导航（`publish_ground_truth_tf=false`，ICP 拥有 `map->odom` 与 `/localization_ok`） | 真实 Nav2 | §2、§5、§6 |

**E1/E2/E2E 的分母不可互相合并**：E1 是 plan-only（不执行轨迹），Wave-1/2/3 是失败注入矩阵
（子技能或 fail-closed 计数），端到端批次是完整执行链。各自独立列出。

---

## 1. 导航成功率、到达误差与定位质量

### 1.1 正式 Nav2 十二观察位验收（阶段 2，条件 C）

| 分组 | 分母 | 成功 | 到达误差 | yaw 误差 | 结论 |
| --- | --- | --- | --- | --- | --- |
| thesis 六个观察位（3 次独立单进程重跑 × 6） | 18 | **18/18 `SUCCEEDED`** | `0.020–0.071 m` | `0.013–0.086 rad` | 在线可达且稳定复现 |
| `shelf_group_1` 六个观察位 | 6 | **0/6** | —（稳定卡在 `(-0.43,2.50)`） | — | **具名路线几何不可达**，定位全程健康 |
| 十二点验收合计 | 12 | **6/12** | — | — | 6 可达 / 6 具名 route-unreachable |

- 定位质量（18/18 轮）：`0 MUJOCO_SAFETY_STOP`、`0 DEGRADED/LOST`、`0 dual-ICP`、`0 LIO yaw jump`；
  单测 `recovery_guard_test 22/22`、`pure_rotation_guard_test 12/12`。
- 启动门：静态完整 footprint 门 `free=12/unknown=0/occupied=0`；不可达位由
  `viewpoint.route_unreachable_viewpoints` + `validate_navigation_reachability()` fail-closed 剔除。
- 证据：`artifacts/v9_thesis_all6_wheel_odom_navigation_20261201.json`、
  `..._confirm_...json`、`artifacts/v9_thesis_all6_yaw_freeze_navigation_20261201.json`、
  `artifacts/v9_group1_reachability_probe_20261202.{json,md}`、
  `artifacts/v9_viewpoint_reachability_20261130_fullfree.json`。

### 1.2 导航后端 A/B（阶段 8.5 P2，同分母各 3）

| 臂 | 到达 | 成功率 | 说明 |
| --- | --- | --- | --- |
| baseline（条件 A） | 3/3 | **100%** | 直达站位 |
| 真实 Nav2 贴架末段（条件 C） | 0/3 | **0%** | ICP 定位退化，`navigation_cancelled` |

证据：`artifacts/stage8_5_success_rate/p2_nav2_ab/run_20261204_delivery_final/P2_NAV2_AB_RESULTS_CN.md`。

---

## 2. 红色商品发现率与搜索耗时（阶段 3，条件 C）

| 查询 | 分母（视点） | 在线终态 | 结果 |
| --- | --- | --- | --- |
| 红色商品（存在） | 6 | `outcome=found`、`finished=true` | **在 `viewpoints_observed=1/6` 即发现并授权** |
| 洋红商品（不存在） | 6 | `outcome=not_found` | **6/6 全负居终态**（具名 `wrong_class`/`target_absent`） |

- ActiveSearch 审计：`scripts/audit_openflex_active_search.py`，**13/13 场景 `passed=true`**。
- 证据：`artifacts/v9_stage3_online_search_evidence_20261202.md`（含红/洋红两轮在线日志与逐帧诊断）。

---

## 3. 抓取率、附着率、放置率与端到端

### 3.1 抓取执行（阶段 6，条件 A/真值栈）

| 指标 | 分母 | 结果 |
| --- | --- | --- |
| 闭爪附着 | 7 | **7/7**（6/6 可靠性重跑 + 1 次规范运行） |
| 抬升/撤出 `transport_safe` | 7 | 7/7 |
| 实到位姿 vs 命令误差 | — | `2.4–9.6 mm` |
| 安全停 | 7 | 0 |

证据：`artifacts/stage6_visual_grasp_execute/STAGE6_VISUAL_GRASP_EXECUTE_RESULTS_CN.md`。

### 3.2 携物导航与交付（阶段 7，条件 A/真值栈）

| 子阶段 | 分母 | 成功 |
| --- | --- | --- |
| 7a 携物导航 | 3 | **1/3** |
| 7b 交付/放置 | 3 | **1/3** |

证据：`artifacts/stage7_carry_deliver/STAGE7_CARRY_DELIVER_RESULTS_CN.md`。

### 3.3 端到端 happy-path（阶段 8，条件 A/真值栈）

| 指标 | 分母 | 结果 |
| --- | --- | --- |
| 完整执行链 | 15 | **2/15 = 13.3%** |
| fail-closed | 15 | 13/13 失败均 `fail_closed=true` 且具名阶段 |
| 成功样本误差 | 2 | 到站 `0.00197 m / 0.00241 rad`（门 `0.02 m / 0.03 rad`），零安全停 |

证据：`artifacts/stage8_end_to_end/STAGE8_END_TO_END_RESULTS_CN.md`（`20261203_exec_run1..15`）。

### 3.4 失败注入矩阵（阶段 8 Wave-1/2、8.5 Wave-3，子技能/注入计数，不与端到端合并）

| 矩阵 | 分母（格） | 子技能成功 | `fail_closed` | 归因 | 冻结哈希钉 |
| --- | --- | --- | --- | --- | --- |
| Wave-1 | 21 | 1 | 20 | 21/21 | 通过 |
| Wave-2 | 9 | 0 | 9 | 9/9 | 通过 |
| Wave-3（8.5） | 12 | 7 | 5 | 12/12 | 6/6 |

- Wave-2 具名类别：`unreachable_grasp`（3/3 `no_candidate_with_reachable_ik`）、
  `navigation_failure`（3/3 `approach_failed:mujoco_safety_stop`）、
  `placement_failure`（3/3 `closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate`）。
- 证据：`artifacts/stage8_failure_injection/20261203_wave1_final/`、`..._wave2_final/`、
  `artifacts/stage8_5_success_rate/wave3/run_20261204_delivery/STAGE8_5_WAVE3_RESULTS_CN.md`。

### 3.5 成功率提升收口（阶段 8.6 D1，条件 A/真值栈）

| 指标 | 分母 | 结果 |
| --- | --- | --- |
| D1 总验收端到端 | 20 | **19/20 = 95%**（基线 happy-path `2/15 = 13.3%`） |
| 首次计划即有效 | 20 | 18/20 = 90% |
| 安全停 | 20 | 0 |
| 擦台停 | 20 | 0 |
| 边缘余量 | 20 | 全部 ≥ 20 mm（成功样本 ≥ 26.13 mm） |

- 唯一失败（`run6`）：`closed_loop:place_plan_rejected:place_collision_audit`（用满 4 次有界重试），计入分母。
- 证据：`artifacts/stage8_6_reliability/d1_place_release/D1E_RESULTS_CN.md`（分母 `20261205_d1e_total_run1..20`）。

### 3.6 正式技能层单商品全链路（阶段 8.6，条件 A / 基线载体，MCP 驱动）

载体 = **正式技能层**（`openflex_roboos_bridge.navigation_node` 18553 + MCP 网关 18556）+ 确定性
`sim_navigation` baseline（**非真实 Nav2**）；世界为真值 `map≡world`（`publish_ground_truth_tf=true`、
LIO odom 桥关、ICP 关）。即**基线载体**，与本文件 §7 的真实 Nav2 条件 B 是**两个不同批次的两种载体**，
此处只作条件 A 基线载体的全链路成功率，**不与条件 C 合并**。

| 指标 | 分母 | 结果 |
| --- | --- | --- |
| 全链路 `search_and_pick` 授权 | 5 | **4/5 = 80%** |
| 唯一失败 | — | 轮 4，具名 `no_valid_base_and_ik_candidate`（place 预规划，非心跳/非真值/非超时） |

- 4 次成功均 `succeeded ∧ stopped_confirmed ∧ search_and_pick.success ∧ outcome=authorized ∧ attachment_verified`、
  独立在线 `track_`、`selected_object_id=null`、释放目标一致 `map≈(-1.8473,3.5238,0.845)`。
- 证据：`artifacts/stage8_6_reliability/skill_layer_batch/SKILL_LAYER_BATCH_CN.md`。

### 3.7 真脑在环批次（阶段 8.6，条件 A / 基线载体，每轮真实 NL 分解）

真实 **RoboBrain2.5-4B GGUF** 每轮把中文指令分解为唯一的 `search_and_pick(query,color)`，再经 MCP 驱动
**正式技能层**在同一基线载体上执行全链路；每轮整套世界冷重启、脑与 MuJoCo 不同时占卡。

| 指标 | 分母 | 结果 |
| --- | --- | --- |
| NL 分解通过（`validated=true`） | 5 | **5/5**（各 1 次尝试，均 `search_and_pick(红色商品, red)`） |
| 世界冷启成功 | 5 | **5/5** |
| 全链路 `search_and_pick` 授权 | 5 | **2/5 = 40%**（轮 2/3） |
| 失败 | 3 | 全部在抓取**成功之后**的放置腿、具名：`place_collision_audit`、`no_valid_base_and_ik_candidate`、`postplace_retract_planning` |

- 两次成功均纯视觉 `authorized`（`selected_object_id=null`）、独立在线 `track_`、释放目标一致
  `map≈(-1.84732,3.52380,0.845)`、撤臂后复核通过。
- 3 例失败均 `search_and_pick.search.grasp.grasp_verified=true`（Stage-6 抓取已验证、物体已携物）；
  精确阶段在终态 `detail`（复合的 `outcome=grasp_backend_failed`/`attachment_not_verified` 是复合门折叠）。
- **瓶颈在放置腿执行，不在脑**；属既有放置腿 `/compute_ik` 脆弱性（与 §3.5 D1、§7 条件 B 同源）。
- 证据：`artifacts/stage8_6_reliability/brain_in_loop_batch/BRAIN_IN_LOOP_BATCH_CN.md`（含 `batch_summary.json`
  与 `round_1..5/`）。

---

## 4. E1 四策略（阶段 4，plan-only，分母 360/方法）

冻结协议：`4 方法 × 36 冻结条件 × 10 重复 = 1440`。

| 方法 | IK 成功 | **collision-free 成功** | 成功率（分母 360） |
| --- | --- | --- | --- |
| `direct_full_space` | 0/360 | 0/360 | 0.00% |
| `hierarchical_no_analytic_correction` | 0/360 | 0/360 | 0.00% |
| `hierarchical_routed` | 22/360 | **5/360** | 1.39% |
| `hierarchical_no_route` | 18/360 | **10/360** | 2.78% |

- 校验：**1440/1440 全部通过 `openflex_l1_results.validate_result`**；`trajectory_execution=false`。
- 结论：无路由的层级解在规划成功率上高于启用路由（10/360 vs 5/360）；两个对照方法 IK 全 0。
- 帧不一致 caveat（冻结约定 vs runner）如实记录，未改冻结件。
- 证据：`artifacts/l1_e1_formal_run/L1_E1_FORMAL_RESULTS_CN.md`（manifest SHA `28de4272…`）。

---

## 5. E2 站位选择基线与消融 —— **已完成（plan-only，确定性路径补丁 v4）**

- 协议：`E2_conditioned_stand_and_path`，四法
  `B0_fixed_station / B1_reachability_score / B2_condition_preserving / B3_condition_and_path_validation`，
  `2 高度 × 2 深度 × 2 侧 × 2 诊断任务 × 2 重复 × 4 法 = 128` 行；指标
  `selected_station_id/arrival_reachable/manipulation_feasible/approach_path_valid/retreat_path_valid/...`。
- **128/128 通过 `openflex_l1_results.validate_result`**；冻结 manifest 维度不变
  （`E1 1440 + E2 128`，`l1_protocol_audit.json` `passed=true`，`sha256=28de4272…`）。
- 补丁（**明确标注“新增/打补丁”，不改 E1**）：`l1_e2_station_frozen.yaml` supplement v4；
  B3 的“路径验证”由**不可复现的 OMPL 采样规划**改为**确定性碰撞判别**
  （端点位姿沿接近轴平移 `0.15 m`、`30` 步 `/check_state_validity` 采样，不调 IK/规划器）。
- **结果（满门 = arrival ∧ endpoint ∧ approach ∧ retreat，分母 32）**：

  | 方法 | 满门成功 | 条件匹配 |
  | --- | ---: | ---: |
  | `B0_fixed_station` | **4/32** | 16/32 |
  | `B1_reachability_score` | **14/32** | 17/32 |
  | `B2_condition_preserving` | **16/32** | 32/32 |
  | `B3_condition_and_path_validation` | **16/32** | 32/32 |

- **结论（诚实归因）**：`B0 4 < B1 14 < B2 16 = B3 16`；2 次重复满门翻转 **0/16**。
  固定站位→可达评分→条件保留为**单调增益**；**B3 未优于 B2**：确定性路径验证在本浅槽冻结
  场景内**不区分**（端点可行处确定性退缩一致通过，不存在“端点可行但路径受碰撞阻塞”的站点）。
  早先采样变体曾测到 `B3 12 > B2 8`，经重复复核为 OMPL 噪声，**不作为可复现结论**。
- 证据：`artifacts/l1_e2_formal_run/L1_E2_FORMAL_RESULTS_CN.md` +
  `l1_e2_formal_summary.json` + 四份 `*.jsonl`（运行 manifest 记 `git_revision=5b952cf`、
  supplement `5d7a0446…`）。提交 `df8148e`。`physical_verification=false`、`trajectory_execution=false`。

---

## 6. 失败归因总表（按阶段，具名，全部计入分母）

| 阶段 | 主要具名失败 | 证据 |
| --- | --- | --- |
| 导航（条件 C 贴架） | `navigation_cancelled`（ICP 退化）、`standoff_distance_out_of_plan_literal_band` | P2 / D2 |
| 搜索 | `target_absent`、`wrong_class`、`invalid_depth`、`ExtrapolationException` | 阶段 3 / ActiveSearch 13 场景 |
| 抓取规划 | `no_candidate_with_reachable_ik`、`approach_failed:mujoco_safety_stop` | Wave-2 |
| 抓取执行 | 退化回退推倒载荷、附着独立验证未过 | 阶段 8（run2/3/4） |
| 放置/释放 | `preplace_planning`/`preplace_collision_audit`、`place_collision_audit`、`no_valid_base_and_ik_candidate`、`postplace_retract_planning`、`postplace_clearance_cartesian`、`place_plan_rejected`、释放倾倒 | 阶段 8、D1、条件 B、脑在环（§3.7） |
| 控制/基础设施 | `MoveIt exclusivity revoked mid-trajectory`（心跳缺口，已修 `084360d`）、`retreat_reverse_retrace_failed` | D3 run1、阶段 8 run9 |
| 定位 | `DEGRADED`/`LOST`/`dual_icp_wheel_gate_reject`（退化通道，已由轮式独占 `odom` 处置） | §8 未完成项历史条目 |

---

## 7. 条件 B：真值 TF 隔离 + 真实 Nav2 共驻（**单独报告，永不与 C 合并**）

| 载体 | 分母 | 全链路授权 | 抓取腿 `grasp_verified` | 放置腿 |
| --- | --- | --- | --- | --- |
| 基线载体（`sim_navigation`，非真实 Nav2；**即 §3.6 同一批次，条件 A，此行列作载体对照，不另计**） | 5 | **4/5** | — | — |
| **真实 Nav2**（`v9_nav2.launch.py`，条件 B） | 13 | **1/13** | **13/13** | 1/13 |

- 真实 Nav2 条件 B：粗 Nav2（搜索视点 ~6 cm）+ 精腿 baseline（抓取/投递站位 ~1.7 mm）；
  抓取腿 13/13；放置腿 1/13，失败全部具名（`no_valid_base_and_ik_candidate` /
  `postplace_retract_planning` / `postplace_clearance_cartesian`）。
- 根因（具名，既有脆弱性在 B 载体下放大）：B 下 Stage-6 把物体系统性检出/夹持得更高
  （持物 z≈1.005、夹爪附着 z≈0 对比 baseline 0.982/−7 mm），放大既有放置 `/compute_ik` 脆弱性。
- 证据：`artifacts/stage8_6_reliability/condition_b/CONDITION_B_CN.md`、
  `artifacts/stage8_6_reliability/condition_b_nav2/CONDITION_B_NAV2_RUNTIME_CN.md`（含 13 轮 summary）。

---

## 8. 纯视觉/估计定位 vs Oracle 对照

- 端到端与技能层成功样本均为**纯视觉**：`outcome=authorized` 来自图像派生候选
  （`selected_object_id=null`、`pose_source=image_depth_backprojection_map_frame`），身份门只接受帧派生
  `track_`，仿真/oracle 身份硬拒绝。
- Oracle 对照（阶段 3）：`observe_scene` 可读**显式标记的仿真 Oracle 物体**用于调试，但**绝不**作为检测器；
  所有授权路径不使用身份真值。
- 证据：`SKILL_LAYER_BATCH_CN.md`、`D3_RESULTS_CN.md`、`search_and_pick_result.py`。

---

## 9. 建图准备证据与正式任务

- 地图/profile 成对重建（2026-11-30）：新地图通过完整 footprint 门；
  PGO keyframe odom 改用 `/swerve_drive_controller/odom`，mapping 点云与 keyframe 统一为 `base_link`。
- 证据：`artifacts/v9_mapping_pose_consistency_20261130.json`、
  `artifacts/v9_viewpoint_reachability_20261130_fullfree.json`、
  `artifacts/known_map_profile_audit_v9_20261130_fullfree.json`。

---

## 10. 论文可用性判定与剩余项

**已足以支撑论文的章节**：绪论/系统框架、定位与建图、正式 Nav2（条件 C）、感知与主动搜索、
抓取（阶段 6）、放置/释放（D1）、E1 四策略、失败注入归因、端到端成功率（阶段 8/8.5 与 D1/技能层）、
自然语言→技能→执行全链路（真脑在环，§3.7）。

**进入正式论文统计前仍需的具名项**：

1. ~~**E2 四策略站位选择对照**（B0–B3，128 行）~~ **已完成（§5，`df8148e`；`B0 4 < B1 14 < B2 16 = B3 16`，128/128 校验通过）。**
2. **E2E 共同托管接线**（D2 的 Nav2-standoff→端到端）——当前记为具名阻塞（`integration_wired=false`）。
3. **条件 B 放置腿可靠性**（1/13）——已如实单列，**不卡论文**（可作为局限性）。
4. ~~真脑在环正式批次~~ **已完成（§3.7，分母 5、全链路 2/5；NL 分解 5/5）**。

---

## 11. 机器可读证据索引

见 `artifacts/stage9_thesis_statistics/stage9_evidence_index.json`
（每个数字 → 分母 / 载体 / 条件层 / 证据路径）。

---

## 12. 溯源

- 本文件**不新跑实验**，只合并已归档证据；**未编辑任何冻结探针/资产**。
- 所有被引用证据均为 `physical_verification=false`（其在各自文件中已声明）。
