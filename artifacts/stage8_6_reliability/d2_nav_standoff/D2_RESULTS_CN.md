# 阶段 8.6 D2：Nav2 到 corridor standoff + 有界确定性末段 + P3 微调接入（仅仿真）

本文件汇总 D2 的核心交付：**导航段 A/B**（条件 A 确定性 baseline vs 条件 C 完整 v9 Nav2 到
corridor standoff + 有界确定性末段 + P3 收口），以及**端到端接入**的有界尝试。所有失败、超时、
基础设施中断都计入分母并具名归因；全部结果 `physical_verification=false`，MuJoCo 仿真-only。

D2 复用 D1 的端到端 harness（`ReliabilityProbe`）与 P3 有界调姿，未编辑任何冻结探针/资产。

---

## 1. 本项改了什么（未编辑任何冻结探针/资产）

- 新增 ROS-free D2 契约模块 `scripts/openflex_nav_standoff.py`：standoff/末段/P3 几何、
  具名终态映射、`classify_standoff`/`classify_final_leg`/`classify_close`、`d2_acceptance`。
- 新增导航段 A/B 探针 `scripts/probe_openflex_nav_standoff.py`（条件 A/C，两个
  `MobileCerebellum` 实例与两个 action 名）。
- 新增单臂运行脚本 `scripts/run_openflex_nav_standoff.sh`（每臂**全新栈**，A/C 各自栈；
  记录源 SHA-256）。
- 新增 A/B 编排 `scripts/run_d2_ab.sh`（3×A + 3×C，同场景/同起点，汇总同分母）。
- 新增端到端接入探针 `scripts/probe_openflex_navstandoff_e2e.py`
  （`NavStandoffE2EProbe(ReliabilityProbe)`，仅重写携物导航段）与运行脚本
  `scripts/run_openflex_nav_standoff_e2e.sh`、编排 `scripts/run_d2_e2e.sh`。
- 新增契约测试 `scripts/tests/test_openflex_nav_standoff.py`（16 passed）。

冻结探针 `probe_openflex_carry_deliver.py`(`d46148ec…`)、`probe_openflex_end_to_end.py`(`440ea942…`)、
`probe_openflex_place_trajectory.py`(`f029f8f9…`)、`probe_openflex_visual_grasp_execute.py`(`5c8a5065…`)
与冻结资产 `scene.xml`(`6db3a9bf…`)、`runtime.yaml`(`44f372b5…`)、`shelf_scene.yaml`(`9c6083e9…`)
**哈希逐字节不变**。

---

## 2. 新增/变更文件与 SHA-256（源）

| 文件 | SHA-256（前 16） |
| --- | --- |
| `scripts/openflex_nav_standoff.py` | `6294638f07005bdb…` |
| `scripts/probe_openflex_nav_standoff.py` | `fd66b771da24eb86…` |
| `scripts/run_openflex_nav_standoff.sh` | `01b03a653ec39827…` |
| `scripts/run_d2_ab.sh` | `f5ff56da828945ad…` |
| `scripts/probe_openflex_navstandoff_e2e.py` | `c77b39bd1f0c9a98…` |
| `scripts/run_openflex_nav_standoff_e2e.sh` | `3d81dd29748b6f70…` |
| `scripts/run_d2_e2e.sh` | `51f4ddc1983b1308…` |
| `scripts/tests/test_openflex_nav_standoff.py` | `66a97bcf468da24a…` |

每臂/每次运行目录内均落 `source_sha256.txt`（A/B）与报告字段
`d2_nav_standoff_sha256`/`probe_source_sha256`（E2E）。

---

## 3. D2 契约与几何（含 plan-literal 偏差，从不隐藏）

交付操作站位在贴近货架行（本场景 `y≈3.53`），冻结走廊/转向行为 `y=2.70`，间隙 **0.83 m**。
计划的 standoff 字面带（0.3–0.5 m）在本冻结地图上**不可达**：完整 v9 Nav2 的 `/cmd_vel` 受
`/localization_ok` 门控，贴架段 ICP 退化（阶段 8.5 P2：Nav2 到走廊后约 `y≥3.10` 处 abort）。
因此诚实拆分为：

```
HOLD → NAV2 到 corridor standoff(y=2.70) → HOLD
     → 有界确定性 baseline 末段(到 y=station_y-p3_budget)
     → P3 adjust_base(≤2 步，每步 ≤0.10 m) → MOVEIT 抓取/放置
```

- **Nav2 目标**：`standoff=[station_x, 2.70, station_yaw]`；请求容差 `0.05 m/0.10 rad`；
  到达判定用**transit 容差** `0.12 m/0.15 rad`（Nav2 自带 goal checker 为 0.06 m，实测残差
  ~0.09 m 主要在 station-x 轴，由确定性末段修正），字面容差单独记录 `standoff_within_plan_tolerance`。
- **有界末段**：`DEFAULT_MAX_FINAL_LEG_M=0.75`，末段终点 = `approach=[station_x, station_y-0.15, station_yaw]`。
- **P3 预算**：`DEFAULT_P3_BUDGET_M=0.15`，`P3_MAX_STEPS=2`，每步 `MC.MAX_ADJUST_XY_M=0.10 m`。
- **具名终态**：`nav2_no_valid_path`/`nav2_goal_aborted`/`standoff_timeout`/`adjust_exhausted`/`safety_stop`。
- **偏差（记录、不隐藏）**：`standoff_distance_out_of_plan_literal_band`（0.83 m 不在 0.3–0.5 m 带内）。

> **P3 预算为何取 0.15 而非 0.20**：8.6 D2 recon 实测确定性 baseline 每步终点短约 7 mm；
> 若末段残差恰好等于 2 步上限 0.20 m，则短停会把最终点推出 `xy=0.010 m` 的 P0 窗口（smoke 首跑
> 即如此：残差 `0.0213 m > 0.010 m` → `adjust_exhausted`）。故把 handoff 残差收到 0.15 m 留出余量，
> 同时把条件 C 的 baseline 停点容差收紧到 `0.002/0.003 m`（与 D1 一致）——**只加严不放宽**。

---

## 4. 导航段 A/B 结果（同场景 / 同起点；分母 A=3、C=3）

条件 A = 确定性 baseline（`sim_navigation_baseline…NOT_nav2`）整条两行绕行路线直达 P0 交付站位；
条件 C = 完整 v9 Nav2 到 corridor standoff + 有界确定性末段 + P3 收口。两者复用
`select_docking_target` + `select_best_cell` 选出的同一 P0 最佳可行站
`station=[-1.35, 3.55, 3.228859]`，窗口 `xy=0.010 m`（`p0_half_axis`，站质量 `fragmented`）。

### 4.1 条件 A（确定性 baseline，3 次）

| run | standoff | 末段 | P3 | 命中窗口 | 最终残差 (m) | IK 可行 | 安全停 | 路径 (m) | 耗时 (s) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A1 | `standoff_ready` | — | `close_ready`(0 步) | ✔ | 0.001746 | ✔ | 无 | 3.100 | 39.53 |
| A2 | `standoff_ready` | — | `close_ready`(0 步) | ✔ | 0.001766 | ✔ | 无 | 3.100 | 38.83 |
| A3 | `standoff_ready` | — | `close_ready`(0 步) | ✔ | 0.001766 | ✔ | 无 | 3.100 | 39.60 |

条件 A **3/3 accept**：baseline 直达站位、P3 无需动作（残差已在窗口内），无安全停，
下游 IK 可行。这与阶段 8.5 P2 的 baseline `3/3` 到达结论一致，作为确定性对照。

### 4.2 条件 C（v9 Nav2 到 standoff + 有界末段 + P3，3 次）

| run | standoff | standoff 残差 (m) | 末段 | P3 | 命中窗口 | 最终残差 (m) | IK 可行 | 安全停 | 路径 (m) | 耗时 (s) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| C1 | `standoff_ready` | 0.0911 | `arrived` | `close_ready`(2 步) | ✔ | 0.001784 | ✔ | 无 | 3.1037 | 45.44 |
| C2 | `standoff_ready` | 0.0898 | `arrived` | `close_ready`(2 步) | ✔ | 0.001788 | ✔ | 无 | 3.1036 | 44.73 |
| C3 | `standoff_ready` | 0.0939 | `arrived` | `close_ready`(2 步) | ✔ | 0.001830 | ✔ | 无 | 3.1036 | 44.95 |

条件 C **3/3 accept**：Nav2 均 `standoff_ready`（末腿状态 `arrived_outside_task_window`，残差
`0.0898–0.0939 m`，在既有 nav 容差外、在 D2 transit 容差 0.12 m 内）、有界确定性末段均 `arrived`、
P3 均 2 步收口到 `≤1.83 mm`、命中 P0 窗口、无安全停、下游 IK 可行。

**验收对照（计划 §D2）**：

| 验收项 | 结果 |
| --- | --- |
| Nav2 到 standoff 3/3 | **3/3** ✔ |
| P3 收口 3/3 | **3/3** ✔ |
| 端到端导航段不再以 baseline 为唯一路径 | 条件 C 交付导航第一段由正式 Nav2(`/navigate_to_pose`)承担（E2E 见 §6）|
| 失败全部具名 | ✔（本权威轮 A/C 均无失败；脚手架首轮见 §5）|
| 证据 `artifacts/stage8_6_reliability/d2_nav_standoff/` | ✔ |

A 与 C **同分母各 3**，同场景、同起点、同站位、同窗口。

### 4.3 脚手架首轮（保留不删）

首次 3×3（`ab_run_20261206/`）中 3/6 运行在 `1.6 s` 内即 `no_start_odometry` 失败。根因是
探针的 prerequisite 门只等 `nav2` 实例的样本，而起点位姿读自 `baseline` 实例；`rclpy.spin_once`
一次只服务一个回调，两个实例订阅同一主题时会短暂错位。**修正**（不改冻结资产）：prerequisite
改为同时覆盖两个实例（`wait_for(node, (nav2, baseline), …)`，是 D2 运行脚本的一处脚手架修正）。
首轮保留不删，权威轮为 `ab_run_20261206_b`（A 3/3、C 3/3）。

---

## 5. 离线测试（ROS-free）

`scripts/tests/test_openflex_nav_standoff.py`：**16 passed**（`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`）。
与 D1 相关套件合跑 `62 passed`（nav_standoff 16 + candidates + docking + release + retreat）。
覆盖：几何拆分与偏差记录、具名终态映射、`arrived_outside_task_window` 的 transit 容差接受、
P3 收口分类、`d2_acceptance`。

---

## 6. 端到端接入（有界尝试，结果 `e2e_run_20261206/`）

D2 端到端接入把条件 C 的 v9 Nav2 栈与冻结 Stage-6/7 机械臂链共同托管，仅重写**交付携物导航段**：
抓取侧接近/走廊转向/有界末段/停靠微调仍走确定性 baseline，**走廊平移上 standoff 一段由正式
`/navigate_to_pose`(Nav2) 承担**，P3 由 D1 的 `_dock_delivery_base` 复用。控制权始终经
`velocity_arbiter`，同一时刻只有一个 action owner（逐目标串行 await）。接线代码见
`probe_openflex_navstandoff_e2e.py`（`NavStandoffE2EProbe`），栈见 `run_openflex_nav_standoff_e2e.sh`
（v9 Nav2 栈 + `mujoco_moveit.launch.py` 的 `move_group` + `/navigate_to_pose_baseline`）。

> 该共同托管存在两个**已知间歇故障**（grasp 阶段 `MoveIt exclusivity revoked mid-trajectory`
> 心跳缺口，与 D1-b run2 同类；v9 Nav2 lifecycle 偶尔慢启动）。因此采用有界（≤3）尝试，
> **每次尝试都在磁盘计数**，只有某次真正把交付导航目标送入 Nav2 才记为「已接线」。

### 6.1 结果：3 次尝试全部在抓取段失败，Nav2 未被触及（具名阻塞）

| 尝试 | approach | 抓取 | carry/deliver | Nav2 调用 | baseline 调用 | 具名终态 |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | ✔ (1.96 mm) | ✗ | ✗ | 0 | 7 | `closed_loop:upstream_carry_not_successful` |
| 2 | ✔ | ✗ | ✗ | 0 | 4 | `closed_loop:upstream_carry_not_successful` |
| 3 | ✔ | ✗ | ✗ | 0 | 4 | `closed_loop:upstream_carry_not_successful` |

`integration_wired=false`、`nav2_wired_count=0`、`attempt_count=3`、`physical_verification=false`。
因抓取在携物段之前失败，`_carry_waypoints` 从未被调用，交付导航（Nav2）**未被执行**——不谎报为“已接线”。

### 6.2 根因（具名阻塞 `e2e_navstandoff_grasp_map_frame_and_heartbeat_gap`）

1. **冻结抓取假设真值 `map` 帧，v9 定位的 `map` 帧在货架附近偏移**（主因）。冻结 Stage-6 抓取在
   `map` 帧规划。共同托管时 v9 的 ICP 定位给出 `map→odom` 偏移，attempt2 实测
   `map_to_odom.translation=(-0.585, 0.233) m`、`yaw≈-0.413 rad`；`commanded_grasp_map.x≈0.460`，
   而对象名义在 `map` 为 `x≈0.9475`——规划目标偏离真实对象约 `0.49 m`。桥接节点因此持续拒绝
   `grasp candidate on right rejected: object laterally off the jaw axis (|x|≈0.086)`，抓取无法验证。
   D1/E1 栈用真值 TF（`map≡odom`）故抓取稳定成立；这正是计划要求**条件 B（Nav2 + 真值 TF 隔离）**
   单独报告的动机，而冻结 v9 链不暴露该开关（见 §7）。
2. **联合负载下控制心跳缺口**：contributing 因素为桥接多次记录
   `MoveIt exclusivity revoked mid-trajectory`（`receipt_gap≈0.11 s`、`safety_stop:true`），
   与 D1-b run2 已知间歇故障同类；v9 定位/Nav2 与 move_group 共同托管加重了该缺口。

### 6.3 结论

端到端接入**接线已实现并可复现**，但在本冻结链上被上述**具名阻塞**挡在抓取段之前，
未能在一次运行中把交付导航段交给 Nav2。故 D2 对「导航段不再以 baseline 为唯一路径」的主张
以 **§4 条件 C（Nav2 到 standoff 3/3）** 为主证据；E2E 共同托管如实记为具名阻塞，不合并进 A/B。

---

## 7. 条件 B（Nav2 + 真值 TF 隔离）：具名阻塞，单列不与 C 合并

计划要求条件 B（Nav2 + 真值 TF 隔离）单独报告。**当前不可按现成实现运行**：
`v9_nav2.launch.py` 硬编码真值 TF 关闭并启动 LIO/ICP 定位链，冻结 v9 链不暴露「仅真值 TF、关定位」
的 launch 开关。故条件 B 记为**具名阻塞 `nav2_ground_truth_tf_isolation_unavailable`**，
**未测、未合并进条件 C**；E2E summary 的 `condition_B` 字段如实记录该阻塞原因。

§6.2 的 E2E 根因**正是**条件 B 所针对的问题：冻结抓取需要真值 `map` 帧，而 v9 定位的 `map` 帧在
货架附近偏移约 `0.49 m`，使共同托管抓取失败。因此条件 B 从「可选隔离对照」升级为 D2/E2E 的
**关键未测项**——在本冻结链上，把真值 TF 与 Nav2 同时打开（或让抓取在 `odom`/基座系规划）是解锁
E2E 全链路的必要前提，也是阶段 9 之前应补齐的具名任务。

---

## 8. 诚实边界

- 本项全部为 MuJoCo 仿真，`physical_verification=false`；无任何真值身份/位姿泄漏进导航决策。
- standoff 距离 **不在**计划 0.3–0.5 m 字面带内（本图不可达），记为具名偏差，未隐藏。
- transit 容差 `0.12 m/0.15 rad` 宽于计划的 `0.05 m/0.1 rad` 目标请求；Nav2 目标仍按
  `0.05/0.10` 下发，实测残差 ~0.09 m 由确定性末段+P3 修正；字面容差单独记录。
- P3 预算 0.15 m 严于 2 步上限 0.20 m（留短停余量）；末段 bound 0.75 m。
- 条件 A 的 standoff 残差为 0 是因 baseline 整条路线直达站位（对照语义），非 Nav2 也停在站上。
- 脚手架首轮 6 次运行中的 3 次 `no_start_odometry` 保留在 `ab_run_20261206/`，计入历史分母，
  不作为权威结论；权威轮为 `ab_run_20261206_b`。
- D2 的端到端接入为有界尝试（≤3），3 次均在抓取段前失败（具名阻塞，见 §6.2），**未宣称稳定贯通**；
  导航段 A/B 是 D2 核心证据，条件 C 3/3 证明交付导航段可交由正式 Nav2 承担。
- E2E 根因（`map` 帧偏移破坏冻结抓取）是 E1 真值栈与 v9 定位栈的**帧假设差异**，非本次脚手架缺陷；
  与条件 B 未测属同一问题面。

---

## 9. 证据位置

- 导航段 A/B（权威）：`artifacts/stage8_6_reliability/d2_nav_standoff/ab_run_20261206_b/`
  （`D2_AB_SUMMARY.json`、`run{1..3}_{A,C}/result.json` 与 `source_sha256.txt`）。
- 导航段 A/B（脚手架首轮，保留）：`artifacts/stage8_6_reliability/d2_nav_standoff/ab_run_20261206/`。
- 端到端接入：`artifacts/stage8_6_reliability/d2_nav_standoff/e2e_run_20261206/`
  （`D2_E2E_SUMMARY.json` 与 `attempt{1..3}/`）。
- 契约测试：`scripts/tests/test_openflex_nav_standoff.py`（16 passed）。
