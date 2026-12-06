# 阶段 8.6 条件 B：真值 TF 隔离 + 真 Nav2 与冻结阶段 6 视觉抓取共驻（仅仿真）

本文件记录**条件 B** 的启动接线：让**真实 Nav2 栈**与**冻结的阶段 6 视觉抓取**在同一仿真
中**共驻运行**。条件 B 是**隔离的、单独报告**的实验，**永不与条件 C 合并**。

---

## 1. 为什么要单独一个条件

- **条件 C（默认，`v9_nav2.launch.py` 现状）**：`publish_ground_truth_tf=false`，
  `publish_ground_truth_odom_tf=false`，`start_lio_odom_tf_bridge=true`，由 **ICP 拥有
  `map->odom`** 与 `/localization_ok`。这是正式导航条件。
- 冻结的阶段 6 视觉抓取（`probe_openflex_visual_grasp_execute.py`）在**真值 `map` 帧**内规划；
  它要求 `map ≡ odom ≡ world`（即 `map->odom` 为单位变换）才能与导航正确共驻。
- 条件 C 下 ICP 给出的是**非平凡**的 `map->odom` 偏移（这正是定位的意义），会使真值 `map` 帧的
  抓取规划发散。因此**真值 TF 必须隔离**：条件 B 让**仿真器**直接发布 `map->odom`（纯 z =
  `base_link_height`）与 `odom->base_link`（真值底座位姿），**跳过 ICP**。
- **代价**：条件 B 把仿真位姿泄漏进导航门 → 它只用于「阶段 6 抓取共驻」这一目的，**必须单独
  统计、单独报告**，绝不可与条件 C 的成功率合并。

---

## 2. 接线（`v9_nav2.launch.py`）

新增启动参数，**默认值逐字节复现条件 C**：

| 参数 | 默认（条件 C） | 条件 B 取值 | 作用 |
| --- | --- | --- | --- |
| `publish_ground_truth_tf` | `false` | `true` | 桥接层发布真值 `map->odom` |
| `publish_ground_truth_odom_tf` | `false` | `true` | 桥接层发布真值 `odom->base_link` |
| `start_lio_odom_tf_bridge` | `true` | `false` | 关闭 LIO/轮式 `odom->base_link` 广播 |
| `start_icp_localization` | `true` | `false` | **跳过 ICP**（`IfCondition` 门控） |
| `publish_truth_localization_ok` | `false` | `true` | 启动 `/localization_ok` 真值替代源 |
| `truth_localization_freshness_sec` | `2.0` | `2.0` | 真值 TF 新鲜度窗口 |

- 三个真值 TF 开关经 `mujoco_core.launch.py` 透传到桥接层参数 / `lio_odom_tf_bridge` 门控。
- `icp_node` 新增 `condition=IfCondition(...start_icp_localization)`。
- `start_lio_odom_tf_bridge` / `start_icp_localization` 均在 `DeclareLaunchArgument` 中带说明。
- **FAST-LIO `lio_node` 仍运行**：`body_cloud` 仍是 Nav2 代价地图的 3D 障碍来源；关闭的只是
  `lio_odom_tf_bridge` 这条 TF 边。

---

## 3. fail-closed 的 `/localization_ok` 替代源

`scripts/publish_truth_localization_ok.py`（**新增派生脚本**）：

- 订阅 `/tf`，跟踪 `map->odom` 边的**新鲜度**；仅当 `now - last_truth <= freshness_sec` 时
  锁存 `/localization_ok = True`（`TRANSIENT_LOCAL` `Bool`，与 ICP 的契约一致）。
- **在首帧真值 TF 到达之前，以及超过窗口之后，一律发布 `False`**。由于话题锁存，晚到订阅者
  也会看到闭合状态 → **真值 TF 断流即闭合门、底座锁零**，绝不静默报告「健康定位」。
- `wait_for_localization_ready.py` / `cmd_vel_safety_gate.py` / `velocity_arbiter` 的
  `/localization_ok` 门因此仍被满足，但若仿真/真值流死亡则 fail-closed。

---

## 4. 测试（离线，对源码运行）

| 测试 | 覆盖 |
| --- | --- |
| `scripts/tests/test_openflex_truth_localization_ok.py` | 无真值 TF 时门闭合；仅 `map->odom` 边开门；随真值变旧 fail-closed（3 项） |
| `scripts/tests/test_v9_nav2_launch_wiring.py` | 条件 C 默认值精确；三个真值开关由 `LaunchConfiguration` 透传；`icp_node` 带 `condition`；真值 `/localization_ok` 由名接线 |

全部通过。

---

## 5. 溯源

- 新增：`scripts/publish_truth_localization_ok.py`、`scripts/tests/test_openflex_truth_localization_ok.py`。
- 变更：`openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/launch/v9_nav2.launch.py`、
  `scripts/tests/test_v9_nav2_launch_wiring.py`。
- **未编辑**任何冻结探针/资产。

---

## 6. 运行时回填（部分完成；真实 Nav2 条件 B 仍待跑）

- **已跑**：真值 TF 世界（`publish_ground_truth_tf=true` + `publish_ground_truth_odom_tf=true`（`map≡world`）、
  `start_lio_odom_tf_bridge=false`、ICP 关闭）与冻结 Stage-6 视觉抓取**共驻同跑**：正式技能层全链路批次
  （每轮整套世界冷重启，分母 5）在该真值 TF 世界上跑出 **4/5**。
- **重要边界（更正）**：该批次的**移动导航载体是 `sim_navigation` baseline**
  （`openflex_thesis_mujoco.sim_navigation_node`，非 Nav2），并非本条的**真实 Nav2**（`v9_nav2.launch.py`）。
  因此它证明的是「真值 TF 隔离世界 + 冻结 Stage-6 抓取 + 正式技能层」可共跑；**并不等于**「真实 Nav2
  （条件 B）+ 冻结 Stage-6 抓取」的运行时共驻已验收。
- **已跑（真实 Nav2 运行时共驻，本轮完成）**：以 `v9_nav2.launch.py`（真值开关开、ICP 关）
  拉起**真实 Nav2**，与 MoveIt、**确定性精腿 baseline**（`/navigate_to_pose_baseline`）及正式的
  技能层 `navigation_node` 同域共驻，驱动 MCP `search_and_pick` 全链路。真实 Nav2 承载长距离
  转场（搜索货架视点，~6 cm 粗），确定性 baseline 承载精密终端站位（Stage-6 抓取站位与投递接近，
  ~1.7 mm）。
- **真实 Nav2 条件 B 全链路运行结果（单独报告、不与条件 C 合并、`physical_verification=false`）**：
  - batch1（5 轮，每轮整套世界冷重启）：**0/5**；batch8（8 轮）：**1/8**；**合计 1/13**。
  - **抓取腿 13/13 全部 `grasp_verified=true`**（精腿 baseline 使抓取站位达亚厘米级，冻结 Stage-6
    视觉抓取在真值 TF 世界稳定共驻——相对「载体为 `sim_navigation` baseline」批次的实质进展）。
  - 放置腿 1/13；全部失败已命名归因（`no_valid_base_and_ik_candidate`、
    `postplace_retract_planning`、`postplace_clearance_cartesian`），无一省略。
  - 唯一成功轮 round 7：`outcome=authorized`、`attachment_verified=true`、
    `selected_object_id=null`、`actual_release_settled`、后撤再验证通过。
- 已达成结论：冻结的 `map` 帧抓取/放置规划坐标系与真值 `map->odom`/`odom->base_link` 共存无冲突；
  fail-closed 真值 `/localization_ok` 替身未被触发。
- **未达成（诚实边界）**：条件 B 放置腿不可靠（1/13），根因是既有放置腿 IK 脆弱性在条件 B 载体下
  被放大（详见新报告 §6）。单列归因，绝不与条件 C 合并。
- **证据**：`artifacts/stage8_6_reliability/skill_layer_batch/SKILL_LAYER_BATCH_CN.md`（baseline 载体批次）；
  `artifacts/stage8_6_reliability/condition_b_nav2/CONDITION_B_NAV2_RUNTIME_CN.md`（真实 Nav2 运行时，含 13 轮 summary）。
