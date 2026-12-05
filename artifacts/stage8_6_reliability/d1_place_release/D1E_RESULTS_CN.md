# 阶段 8.6 D1-e 放置计划候选选择：运行汇总（仅仿真）

- 日期：2026-12-05
- 模式：`execute`；`physical_verification=false`；`object_memory_used=false`
- 冻结场景/配置：`retail_fixture_single_red_runtime_20261116_left_v9`
- 机制验证运行：`20261205_d1e_run1`（**最终配置，成功**）
- D1 总验收分母：`20261205_d1e_total_run1..20`（见 §6/§7，本文件随总验收一并收口）
- 结论：**D1-e（按 P0 关节裕度/可操作度选择候选，而非“首个可行”，保留有界干跑重试 ≤4 并逐次记录，
  耗尽后具名 `place_plan_rejected`）已实现并验证**。在同一冻结场景/同起点下，停靠目标由 D1-b 的
  “最近无接触可行格”（关节裕度 `0.0204 rad`）改为**最佳条件格**（`0.0467 rad`，约 2.29×），
  偏移仅 `2.236 cm / 1.0°`（仍在同一 D1-b 有界窗口内）。`place_planning_attempts` 与 `blocked_at`
  逐次可复算（每个尝试带 `d1e_attempt` / `d1e_outcome` / 候选集），耗尽时具名 `place_plan_rejected`。
- **D1 总验收（新分母 20，同一冻结场景/同起点）**：**19/20 = 95% 端到端成功**（基线 happy-path
  `2/15 = 13.3%`）；唯一失败为具名 `closed_loop:place_plan_rejected:place_collision_audit`（`run6`，用满 4 次
  有界重试）；20/20 `safety_stop=null`、0 次擦台停、边缘余量全部 ≥ 20 mm、冻结哈希不变（§6.2/§7）。
- 全部结果 `physical_verification=false`；冻结探针/资产未改（SHA 见 §2）。

## 1. 本项改了什么（未编辑任何冻结探针/资产）

D1-e 由三部分组成，全部落在**新增/派生**代码上，冻结探针/场景/配置**逐字节未改**：

1. **新增 ROS-free 候选排序模块** `scripts/openflex_reliability_candidates.py`：在 **D1-b 同一可行门
   （`sample_is_feasible`）与同一有界窗口**（`d1b_target_search_xy_m` / `d1b_target_search_yaw_rad`）内，
   对无接触可行 P0 格按 `0.6 * 归一化关节裕度 + 0.4 * 归一化可操作度` 评分（对可行集内 min-max 归一化，
   尺度无关），降序排序（同分以接近中心者优先），返回**有界**（`DEFAULT_MAX_CANDIDATES=4`）有序候选列表，
   选“最佳条件格”作为停靠目标。**只已在 D1-b 接受的格中做选择，绝不放宽可行门**。
2. **派生规划探针再追加一处字节精确补丁** `scripts/openflex_derived_place_probe.py`：在保持冻结 yaw 顺序
   `[candidate[2]-base[2], π, 0.0, π/2, -π/2]` 与冻结 IK/合法性门不变的前提下，把 D1-c 的“首个
   `preplace`+`place` 双可行 yaw 即接受”改为**对全部候选 yaw 求解并按 `place` 解的最小关节限位裕度
   （`D1E_JOINT_MARGIN`，用冻结 MuJoCo `jnt_range` 计算）排序、取最佳**（候选集仍 `≤ D1E_MAX_CANDIDATES=4`）。
   仅接受双可行 yaw；候选集有界。
3. **`ReliabilityProbe` 接线** `scripts/probe_openflex_reliability.py`：D1-e 默认启用
   （`--disable-d1e`、`--d1e-max-candidates`，默认 4）；记录 `d1e` 溯源（`selection`、
   `candidate_sequence`、`max_candidates`）；对冻结 `place_planning_attempts` 每个尝试追加
   `d1e_attempt` / `d1e_outcome` / `d1e_candidate_count` / `d1e_max_candidates` / `d1e_candidate_sequence`；
   计划耗尽（`place_paths_valid=false`）时具名 `d1e_outcome=place_plan_rejected`。运行摘要与
   `source_sha256.txt` 增加 D1-e 字段与 `openflex_reliability_candidates.py`。

## 2. 新增/变更文件与 SHA-256

| 文件 | SHA-256（前 16） | 说明 |
| --- | --- | --- |
| `scripts/openflex_reliability_candidates.py`（**新增**） | `f9b404c17bff0f99…` | D1-e P0 格排序/选择 + 尝试注记（ROS-free） |
| `scripts/openflex_derived_place_probe.py` | `bcce17630552e009…` | D1-c yaw 补丁 + D1-d 间隙/抬升补丁 + **D1-e yaw 裕度排序补丁**（运行记录的 `derived_patch_sha256`） |
| `scripts/probe_openflex_reliability.py` | `127d6ed58e8eb694…` | D1-e 接线/溯源/尝试注记 |
| `scripts/run_openflex_reliability.sh` | `5365ade8f1aa4812…` | 摘要增加 D1-e 字段；`source_sha256.txt` 纳入候选模块 |
| `scripts/tests/test_openflex_reliability_candidates.py`（**新增**） | `1a6b2d87d5ebdfc9…` | D1-e 契约测试 8 项 |
| `scripts/tests/test_openflex_reliability_release.py` | `c35a8b82d153b246…` | 新增 2 项 D1-e 派生探针契约测试 |
| `scripts/openflex_reliability_docking.py`（D1-b，未改） | `452faf3ded5b481e…` | — |
| `scripts/openflex_reliability_release.py`（D1-c，未改） | `ea35d8d7a0e5ae1f…` | — |
| `scripts/openflex_reliability_geometry.py`（D1-a，未改） | `2b5da209d019a5cb…` | — |
| `scripts/probe_openflex_release_place.py`（D1-c，未改） | `4300bc4ec6789afa…` | 派生探针运行入口 |

冻结探针/资产本轮**未编辑**：

| 冻结文件 | SHA-256（前 16） |
| --- | --- |
| `probe_openflex_carry_deliver.py` | `d46148ec3c0ee8aa…` |
| `probe_openflex_end_to_end.py` | `440ea9422e230eff…` |
| `probe_openflex_place_trajectory.py` | `f029f8f9a2713916…` |
| `probe_openflex_visual_grasp_execute.py` | `5c8a506524df53be…` |
| `scene.xml` | `6db3a9bfad3fa6f9…` |
| `shelf_scene.yaml` | `9c6083e952e5f040…` |
| `runtime.yaml` | `44f372b5f08bb9ba…` |

（各 run 目录 `source_sha256.txt` 记录完整值；`d1c.place_probe.frozen_source_sha256=f029f8f9…`
与 `derived_patch_sha256=bcce1763…` 一并落盘。）

## 3. 派生规划探针：三处字节精确补丁

`scripts/openflex_derived_place_probe.py` 读取冻结 `probe_openflex_place_trajectory.py`、断言冻结 SHA
`f029f8f9…`，对源码施加**三处**（各自校验出现且仅出现一次）字节精确补丁：

1. **D1-c yaw 搜索**：接受条件由“首个 preplace 可行即 `break`”改为“**preplace 与 place 均解出才接受该 yaw**”。
2. **D1-d 台面间隙守卫 + 5 mm 抬升**：审计期临时抬高交付台顶面 `geom_margin` 至 2 mm 并具名拒绝越界连杆；
   preplace 目标抬高 5 mm。
3. **D1-e yaw 裕度排序**：不再在首个双可行 yaw 处停止；对全部候选 yaw 求解，按 `place` 解的最小关节限位裕度
   降序排序、取最佳（候选集 `≤ 4`）。记录 `place_candidate_count` / `place_candidate_margins` /
   `selected_object_yaw` / `selected_joint_margin_rad`。

其余源码逐字节等同冻结源码（0 规划漂移）。冻结文件在盘上未改（离线测试断言 SHA 与盘上摘要一致）。

## 4. 实测候选选择（run1）

D1-b 在 `fragmented` 交付站内选“最近无接触可行格”，D1-e 在同一窗口内改为按关节裕度/可操作度选“最佳条件格”：

| 候选（P0 格 xyyaw） | 距中心 | 关节裕度 (rad) | 可操作度 min_sv | 综合评分 |
| --- | --- | --- | --- | --- |
| `[-1.31, 3.53, 3.246312]`（**D1-e 选中**） | 2.236 cm / 1.0° | **0.04667** | 0.15427 | 0.846 |
| `[-1.32, 3.54, 3.220132]` | 2.236 cm / 0.5° | 0.05570 | 0.13495 | 0.659 |
| `[-1.30, 3.55, 3.246312]` | 0.0 cm / 1.0° | 0.03600 | 0.14888 | 0.570 |
| `[-1.31, 3.54, 3.211406]` | 1.414 cm / 1.0° | 0.03324 | 0.15039 | 0.550 |
| `[-1.31, 3.54, 3.228859]`（D1-b “最近”格，供对照） | 0.0 cm / 0.0° | 0.02040 | 0.15170 | — |

- D1-b “最近”格关节裕度 `0.0204 rad` 恰为近邻可行格中**最低**；D1-e 选中格 `0.0467 rad` 为 **2.29×**，
  说明“最近”并不等于“最良（条件最优）”。
- 偏移仅 `2.236 cm`（`dx=0, dy=-1.0 cm`… 实际 `offset_xy_m=0.02236`）与 `1.0°`（`0.01745 rad`），
  仍在 D1-b 有界窗口 `0.05 m / 2.0°` 内 —— **未放宽停靠窗口**。
- yaw 排序：本运行仅 1 个 `preplace`+`place` 双可行 yaw（`π/2`），故 yaw 排序在此退化（无可比对象），
  记录的 `selected_joint_margin_rad` 为 `place` IK 解的最小限位裕度（该解有一关节贴限位，`0.0`）。
  多可行 yaw 的若干运行见 §6/§7 汇总；该排序仅在**双可行** yaw 间重排，不新增可行 yaw。

## 5. 离线测试（ROS-free）

```
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  scripts/tests/test_openflex_reliability_retreat.py \
  scripts/tests/test_openflex_reliability_docking.py \
  scripts/tests/test_openflex_reliability_release.py \
  scripts/tests/test_openflex_reliability_candidates.py
```

结果：**46 passed**（D1-a 8 + D1-b 17 + D1-c 10 + D1-d 2 + **D1-e 9**）。D1-e 新增覆盖：
候选评分“最佳裕度优先于最近”、接触/越窗/不可行格被排除、候选序列有界且按分排序、溯源字段、
无可行格 fail-closed、`annotate_place_result` / `annotate_attempts` 的 `place_plan_ready` /
`place_plan_rejected` 具名契约、派生探针含 D1-e 裕度排序文本与 `D1E_JOINT_MARGIN` 助手且生成类可 `run`。
每次端到端运行前脚本先跑该套件（`OPENFLEX_RUN_OFFLINE_TESTS=1`，日志 `offline_tests.log`）。

## 6. 运行汇总

### 6.1 机制验证（`20261205_d1e_run1`，分母 1）

| run | 结果 | D1-e 目标（源 `best_joint_margin_manipulability_cell`） | 目标关节裕度 (rad) | 目标可操作度 | 候选数 | 尝试数 | 首次 `blocked_at` | 边缘余量(mm) | 安全停 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `20261205_d1e_run1` | **成功** | `(-1.31, 3.53, 3.2463)` | 0.04667 | 0.15427 | 4 | 1 | `null` | 26.133 | `null` |

### 6.2 D1 总验收分母（`20261205_d1e_total_run1..20`，分母 20）

| 指标 | 值 |
| --- | --- |
| 分母 | **20**（同一冻结场景 `retail_fixture_single_red_runtime_20261116_left_v9` / 同起点 `(0.0, 3.6, -π/2)`） |
| 端到端成功 | **19** |
| 具名 fail-closed | **1** |
| 成功率 | **19/20 = 95%**（基线 happy-path `2/15 = 13.3%`） |
| 失败谱 | `closed_loop:place_plan_rejected:place_collision_audit`（`run6`，用满 4 次有界重试） |
| 尝试数分布 | 1 次：18；2 次：1（`run15` 恢复成功）；4 次：1（`run6` 具名失败） |
| 首次计划即有效 | 18/20 = 90% |
| 放置计划拒绝率 | 1/20 = **5%**（且全部具名 `place_plan_rejected`） |
| 边缘余量 | 26.134–26.153 mm（20/20 ≥ 20 mm） |
| 撤臂后位移 / 倾角 | 最大 9.03e-4 m（≤ 2 cm）；倾角全 `0.0°` |
| 安全停 / violation | `safety_stop=null` 20/20、`MUJOCO_SAFETY_STOP=0`、`violation:true=0` |
| 冻结哈希 | 20/20 `source_sha256.txt` 与当前脚本一致；`scene.xml`/`shelf_scene.yaml` SHA 不变 |
| `physical_verification` | 20/20 `false`（仅仿真）；`object_memory_used=false` |

## 7. D1 总验收（同一冻结场景 / 同起点，新分母 20）

| run | 结果 | 尝试数 | `place_planning_attempts[*].blocked_at` | 边缘余量(mm) | 撤臂后位移(m) | 倾角(°) | 安全停 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `run1` | **成功** | 1 | null | 26.142 | 9.03e-04 | 0.0 | `None` |
| `run2` | **成功** | 1 | null | 26.147 | 6.60e-04 | 0.0 | `None` |
| `run3` | **成功** | 1 | null | 26.138 | 3.52e-12 | 0.0 | `None` |
| `run4` | **成功** | 1 | null | 26.140 | 7.07e-12 | 0.0 | `None` |
| `run5` | **成功** | 1 | null | 26.137 | 1.29e-11 | 0.0 | `None` |
| `run6` | **具名失败** | 4 | place_collision_audit, place_planning, place_collision_audit, place_collision_audit | 26.140 | n/a | n/a | `None` |
| `run7` | **成功** | 1 | null | 26.139 | 4.44e-06 | 0.0 | `None` |
| `run8` | **成功** | 1 | null | 26.146 | 5.89e-04 | 0.0 | `None` |
| `run9` | **成功** | 1 | null | 26.143 | 2.37e-06 | 0.0 | `None` |
| `run10` | **成功** | 1 | null | 26.136 | 6.65e-13 | 0.0 | `None` |
| `run11` | **成功** | 1 | null | 26.143 | 1.91e-12 | 0.0 | `None` |
| `run12` | **成功** | 1 | null | 26.145 | 1.26e-04 | 0.0 | `None` |
| `run13` | **成功** | 1 | null | 26.145 | 3.31e-12 | 0.0 | `None` |
| `run14` | **成功** | 1 | null | 26.141 | 5.48e-12 | 0.0 | `None` |
| `run15` | **成功** | 2 | preplace_planning, null | 26.144 | 1.66e-04 | 0.0 | `None` |
| `run16` | **成功** | 1 | null | 26.140 | 2.68e-12 | 0.0 | `None` |
| `run17` | **成功** | 1 | null | 26.153 | 2.16e-12 | 0.0 | `None` |
| `run18` | **成功** | 1 | null | 26.139 | 5.54e-13 | 0.0 | `None` |
| `run19` | **成功** | 1 | null | 26.134 | 5.71e-12 | 0.0 | `None` |
| `run20` | **成功** | 1 | null | 26.139 | 1.00e-11 | 0.0 | `None` |

- **`place_planning_attempts` / `blocked_at` 逐次可复算**：每个尝试记录 `d1e_attempt` / `d1e_outcome` /
  `d1e_candidate_count=4` / `d1e_max_candidates=4` / 候选集（`run6` 的 4 次尝试逐次 = `place_collision_audit`
  ×3 + `place_planning` ×1，全部 `d1e_outcome=place_plan_rejected`；`run15` 第 1 次 `preplace_planning`→
  `place_plan_rejected`、第 2 次 `place_plan_ready`）。
- **具名耗尽**：`run6` 在 4 次有界重试后仍无有效计划，`d1e.outcome=place_plan_rejected`，
  顶层失败谱 `closed_loop:place_plan_rejected:place_collision_audit`（计入分母）——这正是 D1-e 要求的
  “耗尽后具名 `place_plan_rejected`”。
- **成功运行明细**（19 次）：`place_status.verified=true`、`release_status=verified`、
  `independent_release_verified=true`、`fail_closed=false`、`failure_reasons=[]`；`d1b` 到达
  `1.84–2.00 mm`、`d1b_outcome=d1b_plan_ready`、`docking_ready`、0 步；`d1c` 几何
  `release_center_z=0.847`、`chosen_reach_m=0.5525`、`drop_clearance_m=0.002`；撤臂抬升 `0.17973–0.17976 m`。
- **代码/哈希不变性**：20/20 运行 `source_sha256.txt` 与本机当前脚本完全一致；`scene_model_sha256=6db3a9bf…`、
  `shelf_scene_sha256=9c6083e952e5f040…` 全程不变；冻结探针 SHA 未动（§2）。

## 8. D1-e 验收对照

- 计划验收（§11，行 750–752）：**按 P0 关节裕度/可操作度选择候选，而不是“首个可行”**；保留有界干跑重试
  （≤4 次）并逐次记录；耗尽后具名 `place_plan_rejected`。**验收** = `place_planning_attempts` 与
  `blocked_at` 可复算；拒绝率下降。
- 本条实现与对照：
  1. **“最佳条件而非首个/最近可行”**：§4 实测——D1-b“最近”格裕度 `0.0204`（近邻最低）→ D1-e 最佳格 `0.0467`（2.29×）。
  2. **有界干跑重试 ≤4 并逐次记录**：冻结 `probe_openflex_end_to_end.py` 的 `PLACE_PLAN_ATTEMPTS=4` 保留；
     `place_planning_attempts` 每个尝试含 `place_paths_valid` / `blocked_at` / `d1e_attempt` / `d1e_outcome` / 候选集。
  3. **耗尽具名**：`place_paths_valid=false` 时 `d1e_outcome=place_plan_rejected`（新增 ROS-free 具名契约）。
  4. **可复算**：`place_planning_attempts` 与 `blocked_at` 直接落盘于 `result.json`（见 §6/§7）。
  5. **拒绝率下降**：总验收 20 次中放置计划拒绝仅 **`1/20 = 5%`**（且具名 `place_plan_rejected`，
     计入分母）；机制验证首次计划即 `place_plan_ready`（1 次尝试）。

## 9. 诚实边界

1. D1-e 只在 **D1-b 已接受的无接触可行 P0 格**中排序选择，并在**同一有界窗口**内，**未放宽任何
   IK/碰撞/停靠门**；排序评分（0.6 关节裕度 + 0.4 可操作度）是启发式，非冻结 P0 规划器的直接输出。
2. yaw 排序只在**双可行**（`preplace`+`place` 均解）yaw 间按 `place` IK 解的限位裕度重排；不新增可行 yaw。
   单可行 yaw 时该排序退化（本机制验证运行即如此），候选选择主要由 P0 基座格排序体现。
3. 停靠目标变化使 D1-c 释放几何/边缘余量随之变化（run1 边缘余量 `26.133 mm ≥ 20 mm`，达标）；
   全部为 `physical_verification=false` 的 MuJoCo 仿真结论。
4. 派生规划探针为**冻结源码 + 三处字节精确补丁**（D1-c/D1-d/D1-e）；place 计划属
   `derived_strict_yaw_place_search`（含 D1-d 守卫与 D1-e 裕度排序），非冻结规划器直接输出。
5. 机制验证分母为 1；D1 总验收另立新分母 20（§7）。D1-e“拒绝率下降”以总验收为准：拒绝 `1/20 = 5%`
   （唯一具名 `place_plan_rejected`）；成功率 `19/20 = 95%`，相对基线 `2/15` 有实质提升。
6. D2、D3 尚未开始。

## 10. D1 累计分母

| 子项 | 分母 | 成功 | 说明 |
| --- | --- | --- | --- |
| D1-a | 1 | 1 | 单次验证 |
| D1-b | 3 | 1（修正后 1/2） | run1 设计缺陷、run2 撤臂基础设施中断计入 |
| D1-c | 7 | 3（最终配置 3/3） | run1 基础设施、run2/3/4 具名 fail-closed |
| D1-d | 4 | 4 | 全部成功 |
| D1-e | 1 + 20 | 1 / 19 | 机制验证 1/1；总验收新分母 20 → **19/20**（唯一具名 `place_plan_rejected`） |

D1-a..D1-d 累计分母 `1+3+7+4=15`；D1 总验收另立**同一冻结场景/同起点新分母 20**（§7），
以 §7 为准：**19/20 成功（95%）**，相对基线 `2/15` 有实质提升，失败谱收窄为单一具名
`closed_loop:place_plan_rejected:place_collision_audit`。

## 11. 证据位置

- `20261205_d1e_run1/`：`result.json`（机制验证成功；含 `d1e` / `place_planning_attempts` / `d1c` /
  `closed_loop` / `reliability`）、`source_sha256.txt`、`offline_tests.log`、`bridge_params.yaml`、`*.log`；
  `place_planning_attempts[*].probe_result_path` 指向派生 place 探针 `result.json`
  （含逐 base 候选 `place_candidate_margins` / `selected_object_yaw` 等审计字段）。
- `20261205_d1e_total_run1..20/`：D1 总验收新分母证据（§7）。
- `scripts/openflex_reliability_candidates.py`、`scripts/openflex_derived_place_probe.py`、
  `scripts/probe_openflex_reliability.py`、`scripts/run_openflex_reliability.sh`、
  `scripts/tests/test_openflex_reliability_candidates.py`、`scripts/tests/test_openflex_reliability_release.py`。
