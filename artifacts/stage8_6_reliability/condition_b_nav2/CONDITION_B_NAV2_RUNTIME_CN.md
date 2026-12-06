# 阶段 8.6 条件 B：真实 Nav2 运行时共驻 + 全链路批次（仅仿真）

本文件记录**条件 B**（真值 TF 隔离 + **真实 Nav2** `v9_nav2.launch.py`）与冻结
Stage-6/7 抓取/放置、正式技能层 `navigation_node` **在同一仿真中运行**的实机态结果。
条件 B 是**隔离的、单独报告**的实验，**永不与条件 C 合并**；全部结果
`physical_verification=false`，仅仿真。

---

## 1. 目的与边界

在真值 `map->odom`/`odom->base_link`（ICP 关）与真值 `/localization_ok` 的世界里，
让**真实 Nav2** 承载移动导航，驱动 MCP `search_and_pick(query,color)` 复合技能完成
「NL → 搜索 → 识别 → 抓取 → 导航到投递台 → 放置」全链路。

- 技能层只把自然语言分解为技能调用；**从不**输出位姿/速度/`object_id`/槽位坐标。
- `selected_object_id=null` 在每个成功轮成立；目标按颜色/图像派生候选选择。
- 遵守 fail-closed 命名（`target_absent`/`wrong_class`/`target_occluded`/
  `ambiguous_candidates`/`invalid_depth`/定位失败等）。

---

## 2. 接线：真实 Nav2（粗）+ 确定性 baseline（精）

真实 Nav2 的目标容差（`nav2_v9.yaml` `goal_checker` xy 0.06 / yaw 0.07；
RotationShim `position_checker.xy_goal_tolerance` 0.10）远粗于冻结 Stage-6
抓取所需，导致抓取站位偏差 ~4 cm / 0.078 rad，Stage-6 pregrasp IK 失败。

采用**已评审 D2 端到端链**的同一模式：**长距离转场由真实 Nav2 承载，精密终端站位由
确定性 baseline 承载**。技能层新增一个**可选、默认关闭**的第二导航后端：

- `navigation_node.py`：新增环境变量 `OPENFLEX_FINE_NAV_ACTION`（默认空）。
  - 空 → 所有腿沿用单一 `/navigate_to_pose`，**既有基线行为逐字节不变**。
  - 非空 → 第二 `ActionClient`；`execute`/`navigate_internal` 新增 `fine=` 形参，
    仅当 `fine=True` 时使用该客户端。
  - 审计事件 `controller_goal_intent.endpoint` 记录**真实使用的 action 名**
    （`/navigate_to_pose` 或 `/navigate_to_pose_baseline`），使粗/精分工可被证据核验。
- `search_skill.py`：抓取站位腿 `navigate_internal(..., fine=True)`。
- `place_skill.py`：投递接近腿 `execute(..., fine=True)`。

运行时分工（round 7 实测）：

| 腿 | action | 实测偏差 |
| --- | --- | --- |
| 搜索货架视点 | `/navigate_to_pose`（真实 Nav2） | ~6 cm（粗） |
| Stage-6 抓取站位 | `/navigate_to_pose_baseline` | ~1.7 mm |
| 投递接近站位 | `/navigate_to_pose_baseline` | ~1.7 mm |

---

## 3. 版本化 runner

`scripts/run_openflex_v9_nav2_search_and_pick.sh`：拉起真实 Nav2（真值开关开、ICP 关、
真值 `/localization_ok`）、`mujoco_moveit.launch.py`、确定性精腿 baseline（
`/navigate_to_pose_baseline`，容差 2 mm / 0.003 rad）、技能 `navigation_node`（18553），
并保持运行。MCP 网关（18556）独立于世界、跨重启常驻，由
`scripts/run_openflex_search_and_pick.py --no-reset-first --only match --rounds 1` 驱动。

每轮为**整套世界冷重启**，保证分母诚实。

---

## 4. 运行时结果（诚实分母）

| 批次 | 轮数 | 授权成功 | 抓取验证 | 备注 |
| --- | --- | --- | --- | --- |
| batch1（`/tmp/opencode/runs/v9condb_batch`） | 5 | **0/5** | 5/5 | |
| batch8（`/tmp/opencode/runs/v9condb_batch8`） | 8 | **1/8** | 8/8 | round 7 授权成功 |
| **合计** | **13** | **1/13** | **13/13** | |

- **抓取腿 13/13 全部 `grasp_verified=true`**：精腿 baseline 使抓取站位达到亚厘米级，
  冻结 Stage-6 视觉抓取在真值 TF 世界中可稳定共驻——这是本条件相对此前
  「载体为 `sim_navigation` baseline」批次的**实质进展**。
- **放置腿 1/13**：唯一成功轮 round 7（`outcome=authorized`、
  `attachment_verified=true`、`selected_object_id=null`、
  `actual_release_settled`、后撤再验证通过）。

---

## 5. 每轮归因明细

batch1（0/5）：

| 轮 | 失败命名 |
| --- | --- |
| 1 | 放置预规划 `no_valid_base_and_ik_candidate` |
| 2 | 释放后后撤 `postplace_retract_planning` |
| 3 | 释放后净空 `postplace_clearance_cartesian` |
| 4 | 放置预规划 `no_valid_base_and_ik_candidate` |
| 5 | 释放后后撤 `postplace_retract_planning` |

batch8（1/8）：round 7 成功；其余 6 轮为放置预规划 `no_valid_base_and_ik_candidate`
（round 2 为「实测基座」`Measured-base place path rejected`），round 8 为
`postplace_retract_planning`。**全部失败计数计入分母，无一省略。**

---

## 6. 根因分析（放置腿 IK 脆弱性）

探针级统计（条件 B 运行窗口）：`place_paths_valid` 探针失败率约 **60%**，而
`sim_navigation` baseline 批次窗口约 **15%**。失败集中在到达投递基座后、冻结/派生
放置规划器的**逆解**（`/compute_ik`，`avoid_collisions`，`-31`）与放置/后撤运动规划。

决定性变量是 **Stage-6 抓取把物体附着到夹爪的偏移**（`attachment_transform`）：

| 世界 | 持物 z（`object_pose`） | 夹爪附着 z 偏移 | 结果 |
| --- | --- | --- | --- |
| baseline 批次（圆盘） | ≈ 0.982 | ≈ −7 mm | 放置 IK 多通过（4/5） |
| 条件 B（本轮多数） | ≈ 1.005 | ≈ 0 mm | 放置 IK 多失败 |

即：条件 B 下**物体被系统性检出/夹持得更高**（约 +24 mm），改变了下压放到台面的
净空，使 `/compute_ik` 在若干偏航（尤其 `object_yaw=1.571`）无解。该差异是
**导航载体**（真实 Nav2 粗腿 → 视点/深度差异）向下游抓取目标的传导，属**既有**放置
腿脆弱性类别，非新缺陷。

> 说明：本轮**未编辑**任何冻结探针/资产；冻结放置规划器的既有弱点
> （`no_valid_base_and_ik_candidate`）是关键成因之一，已在此如实记录、单独归因。

---

## 7. 与心跳/GIL 修复的关系

间歇 ~0.5 s 控制模式心跳缺口（`084360d` 参数化 + 加宽窗口 + 降 GIL）已生效：本批次
世界经 `local_dependencies/overlay_ws`（editable 覆盖 `install_v2` 旧副本）加载修复后
的桥接层，`exclusivity_receipt_max_age_sec=2.0`、`diagnostic_rate_hz=10.0`，控制模式
心跳缺口未再触发。放置失败与心跳无关。

---

## 8. 溯源

**未编辑任何冻结探针/资产。** 冻结 SHA-256（本轮证据所依赖）：

| 资产 | SHA-256 |
| --- | --- |
| `scripts/probe_openflex_visual_grasp_execute.py` | `5c8a506524df53bec93fd61b0480de8888e99df4a6f4ec327e6aadcda7419849` |
| `scripts/probe_openflex_place_trajectory.py` | `f029f8f9a2713916d99ba2b6edb6fccad612e0e3f7e12cf6e1f18d78c166c61b` |
| `scripts/probe_openflex_carry_deliver.py` | `d46148ec3c0ee8aae352f3c88dd7baacbc1b725c61262d56fd68d6749b6e9d18` |
| `scripts/probe_openflex_end_to_end.py` | `440ea9422e230efffffe4011b299352d8b729105f5521969d639d132d99e0f9b` |

派生（本轮使用的放置后端）：

| 资产 | SHA-256 |
| --- | --- |
| `scripts/probe_openflex_release_place.py` | `4300bc4ec6789afa132096ef5b03bbc9c5e921e7d5de12533c0d75ebb043293a` |
| `scripts/openflex_derived_place_probe.py` | `bcce17630552e009e25625395776bbe2266c49f09544cbd6af1ce0875b4b1768` |

**变更（技能层，新增且默认无副作用）**：

- `openflex_roboos_bridge/navigation_node.py`：`OPENFLEX_FINE_NAV_ACTION` 精腿后端；
  `fine=` 形参；审计端点名记录真实 action。
- `openflex_roboos_bridge/search_skill.py`：抓取站位 `fine=True`。
- `openflex_roboos_bridge/place_skill.py`：投递接近 `fine=True`。
- `scripts/run_openflex_v9_nav2_search_and_pick.sh`（新增版本化 runner）。

**证据目录**：

- `artifacts/stage8_6_reliability/condition_b_nav2/rounds_batch1/`（5 轮 summary）
- `artifacts/stage8_6_reliability/condition_b_nav2/rounds_batch8/`（8 轮 summary）

---

## 9. 结论（诚实边界）

- **已达成的运行时共驻**：真实 Nav2（条件 B，真值 TF）与 MoveIt、确定性精腿 baseline、
  正式技能层 `navigation_node` 同域共驻；粗/精导航分工被证据核验；全链路可跑通并
  至少 **1/13** 授权成功（抓取 **13/13**）。
- **未达成**：条件 B 放置腿**不可靠**（1/13），根因见 §6；这是既有放置腿脆弱性在
  条件 B 载体下的放大，单列归因，**绝不与条件 C 合并**。
- 全部 `physical_verification=false`；纯仿真。
