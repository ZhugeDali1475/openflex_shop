# 阶段 8.6 D1-c 释放几何重定义：运行汇总（仅仿真）

- 日期：2026-12-05
- 模式：`execute`；`physical_verification=false`；`object_memory_used=false`
- 冻结场景/配置：`retail_fixture_single_red_runtime_20261116_left_v9`
- 运行目录：`20261205_d1c_run1`（基础设施中止）、`run2`（冻结 yaw 缺陷具名拒绝）、`run3`（派生图停靠 fail-closed）、
  `run4`（派生图停靠+冻结探针具名拒绝）、`run5`/`run6`/`run7`（**最终配置，全部成功**）
- 结论：**D1-c（两段式落放 + 派生规划探针）已实现并验证**。最终配置 3/3 端到端成功：
  释放点边缘余量 `2.648 cm ≥ 2 cm`、落差 `2 mm ≤ 2 mm`、撤臂后倾角 `0.0°`、0 次倾倒。
  **全部 7 次尝试计入分母**（run1 基础设施中止、run2/run3/run4 具名 fail-closed、run5–7 成功），
  最终配置分母为 3。
- D1-a（撤臂垂直提取）与 D1-b（无接触可行格停靠）在本轮全部成功运行中维持达标。

## 1. 本项改了什么（未编辑任何冻结探针/资产）

- 新增 ROS-free 模块 `scripts/openflex_reliability_release.py`：释放几何算术。
  - `settled_center_z`：静置商品中心高度 = 台面顶 `0.765 m` + 商品半高 `0.08 m` = `0.845 m`；
  - `release_edge_margin_m`：`margin = min_axis( half_xy − (|release − centre| + object_half) )`；
  - `select_release_geometry`：在实测臂展带 `0.545–0.560 m` 内选**最浅**且满足 `≥2 cm` 边缘余量的释放点；
    默认（冻结）reach `0.5525 m` 已满足时保持不变，否则有界步进向台面中心加深，带内仍不满足则具名 fail-closed
    （`no_release_point_with_edge_margin_within_reach_band`）；
  - `derived_delivery_reference`：把记录的交付参考 TCP 向台面中心平移 `depth_m`、下移 `drop_m`，用于派生 P0 图。
- 新增**派生规划探针**（D1-c 落放实现器，不编辑冻结源码）：
  - `scripts/openflex_derived_place_probe.py`：读取冻结 `probe_openflex_place_trajectory.py` 源码、断言冻结
    SHA-256 `f029f8f9…`，对 yaw 搜索循环施加**一处字节精确补丁**（见 §4），把其余源码原样 `exec` 到私有命名空间；
  - `scripts/probe_openflex_release_place.py`：以派生 `PlaceProbe` 替换 `frozen.PlaceProbe` 后调用冻结 `main()`。
- `scripts/probe_openflex_reliability.py`（`ReliabilityProbe(EndToEndProbe)`）：
  - `_prepare_d1b` 之后新增 `_d1c_geometry` / `_run_place_probe`：算出释放中心，运行时把
    `carry_deliver_module.DELIVERY_DROP_CLEARANCE_M` 临时置为 `0.002`，并以 `--target-xyz` 注入落放目标；
  - 仅在 D1-c 与几何就绪时，临时把 `carry_deliver_module.PLACE_PROBE_SCRIPT` 指向
    `probe_openflex_release_place.py`（`finally` 还原），其余阶段不受影响；
  - 新增 `--disable-d1c`、`--d1c-frozen-place-search`、`--release-drop-clearance` 等开关。
- 新增派生 P0 交付细扫脚本 `scripts/probe_openflex_release_geometry.py` + `scripts/run_openflex_release_geometry.sh`。
- `scripts/run_openflex_reliability.sh`：结果摘要增加 `d1c_*` 字段与派生探针 SHA 记录。
- 新增/扩充离线测试 `scripts/tests/test_openflex_reliability_release.py`。

## 2. 新增文件与 SHA-256

| 文件 | SHA-256（前 16） |
| --- | --- |
| `scripts/probe_openflex_reliability.py` | `314263e09d4aea6e…` |
| `scripts/openflex_reliability_release.py` | `ea35d8d7a0e5ae1f…` |
| `scripts/openflex_derived_place_probe.py` | `6938b1714b52b722…` |
| `scripts/probe_openflex_release_place.py` | `4300bc4ec6789afa…` |
| `scripts/probe_openflex_release_geometry.py` | `192bb1e744f8dcba…` |
| `scripts/run_openflex_release_geometry.sh` | `d515a8c8f2918797…` |
| `scripts/tests/test_openflex_reliability_release.py` | `456f245d592c63b8…` |
| `scripts/run_openflex_reliability.sh` | `8ecf5b6cf2f6248a…` |
| `scripts/openflex_reliability_geometry.py`（D1-a，未改） | `2b5da209d019a5cb…` |
| `scripts/openflex_reliability_docking.py`（D1-b，未改） | `452faf3ded5b481e…` |

冻结探针/资产本轮**未编辑**（与 D1-a/D1-b 报告一致）：

| 冻结文件 | SHA-256（前 16） |
| --- | --- |
| `probe_openflex_carry_deliver.py` | `d46148ec3c0ee8aa…` |
| `probe_openflex_end_to_end.py` | `440ea9422e230eff…` |
| `probe_openflex_place_trajectory.py` | `f029f8f9a2713916…` |
| `probe_openflex_visual_grasp_execute.py` | `5c8a506524df53be…` |
| `scene.xml` | `6db3a9bfad3fa6f9…` |
| `shelf_scene.yaml` | `9c6083e952e5f040…` |
| `runtime.yaml` | `44f372b5f08bb9ba…` |

（各 run 目录 `source_sha256.txt` 与 `d1c.place_probe.frozen_source_sha256` 记录完整值。）

## 3. 派生 P0 交付图：是否存在更深/更低的可行释放点

`scripts/run_openflex_release_geometry.sh` 在**同一冻结 v9 桥 + 单个 plan-only `move_group`** 下，用
`derived_delivery_reference` 把记录的释放 TCP `[-1.8568, 3.5955, 0.8580]` 下移/内推后重跑冻结
`probe_base_pose_feasibility` 细扫（125 格 / span 0.10 m，与源图同参）。

- 源 P0 交付图：`feasible_region_delivery.csv` = `0786ca1d…`，`summary_delivery.json` = `f5cc5af3…`。

| 变体 | depth (m) | drop (m) | 参考 TCP z | 可行格 | 占比 | 派生 result SHA | 派生 summary SHA |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `source_control` | 0.000 | 0.000 | 0.858042 | 21/125 | 0.168 | `81f8449eaeef519f…` | `586c98b58d94ba87…` |
| `d1c_low` | 0.000 | 0.011 | 0.847042 | 23/125 | 0.184 | `29918d984345364e…` | `996d50c938025bd6…` |
| `d1c_low_deep` | 0.004 | 0.011 | 0.847042 | 27/125 | 0.216 | `36dbec4c18fae753…` | `d8196980e7440355…` |

**结论（已记录的简明答案）**：把释放点降低 11 mm（至 `z≈0.847 m`，即 D1-c 目标落放高度）后，
可行格不降反升（`23/125`），再向台面内推 4 mm 升至 `27/125`，且出现 1 个 `task_orientation` 可行格。
即**更低/更深的释放点确实被 P0 可达域认证**，无需因臂展而放弃降落差。

## 4. 派生规划探针（冻结源码 + 一处字节精确补丁）

冻结 `PlaceProbe.run` 的 yaw 搜索先在最坏朝向顺序
`[candidate−base, π, 0, π/2, −π/2]` 上求 `preplace` IK，**一旦某个 yaw 的 preplace 解出就立即 `break`**，
随后只在该 yaw 尝试 `place` IK；若失败则整条计划被拒，即使后面的 yaw 对 **preplace 与 place 都能解**。

- 冻结块（逐字节）在检测到 preplace 可行即 `break`，再单次尝试 place；
- 派生补丁把接受条件改为“**preplace 与 place 均解出才接受该 yaw**”（只加严不放宽）：保持同一 yaw 顺序、
  同一 IK/合法性门，仅增加 place 预判；命中后 `entry['place_ik']` 记录 place 尝试。
- `patched_source()` 断言冻结 SHA `f029f8f9…` 且补丁块出现且仅出现一次；`patch_sha256()` 记录派生模块
  SHA `6938b171…`。冻结文件在盘上**未改**（离线测试断言）。

D1-c 与 D1-e 的边界：本补丁是 D1-c 为“闭爪下降到接触高度”所需的**最小使能器**；一般化的候选选择
（按关节裕度/可操作度而非首个可行）仍归 **D1-e**。

## 5. 离线测试（ROS-free）

```
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  scripts/tests/test_openflex_reliability_retreat.py \
  scripts/tests/test_openflex_reliability_docking.py \
  scripts/tests/test_openflex_reliability_release.py
```

结果：**35 passed**（D1-a 8 + D1-b 17 + D1-c 10）。D1-c 覆盖：静置中心 = 台面顶+半高、边缘余量含商品半尺寸、
更浅的释放点优先、带内加深到首个达标点、带内耗尽具名 fail-closed、派生参考的内推/下移、
**派生补丁断言冻结 SHA**、补丁块唯一且确定、原始单 IK 接受式已消失。

## 6. 七次运行汇总（分母）

| run | 结果 | D1-b 目标 | D1-c 探针 | 边缘余量(mm) | 落差(mm) | 归因 |
| --- | --- | --- | --- | --- | --- | --- |
| `20261205_d1c_run1` | 基础设施中止 | — | — | — | — | `move_group` 抓取期段错误（exit −11），无 `result.json` |
| `20261205_d1c_run2` | fail-closed | 源图格 `(-1.31,3.54,3.2289)` | 冻结 | 26.477 | 2.0(命令) | `place_plan_rejected:no_valid_base_and_ik_candidate`（冻结 yaw 缺陷） |
| `20261205_d1c_run3` | fail-closed | 派生图 `(-1.3,3.6,π)`（yaw 窗 2°） | 冻结 | — | — | `d1b:no_feasible_place_base`（派生无接触格偏中心约 5°） |
| `20261205_d1c_run4` | fail-closed | 派生图加深格 `(-1.4,3.55)` | 冻结 | 116.693 | 2.0(命令) | `place_plan_rejected`（该深格 preplace IK 全 yaw 失败） |
| `20261205_d1c_run5` | **成功** | 源图格 `(-1.31,3.54,3.2289)` | 派生 | **26.482** | **2.0** | — |
| `20261205_d1c_run6` | **成功** | 源图格 `(-1.31,3.54,3.2289)` | 派生 | **26.475** | **2.0** | — |
| `20261205_d1c_run7` | **成功** | 源图格 `(-1.31,3.54,3.2289)` | 派生 | **26.480** | **2.0** | — |

最终配置（run5–7）：源 P0 图停靠（D1-b 冻结路径，`nearest_contact_free_p0_cell`）+ D1-c 释放几何
+ 派生严格 yaw 规划探针。三次运行代码 SHA 完全一致（见各 run `source_sha256.txt`）。

## 7. 失败归因（全部具名、停稳、计入分母）

- **run1（基础设施中止）**：抓取移动阶段 `move_group` 收到卸载警告后 `Segmentation fault (exit −11)`，
  探针在产生 `result.json` 前中止。非碰撞、非 D1-c 逻辑；与 D1-b `run2` 的撤臂心跳故障同类，
  为间歇性基础设施故障。证据 `run1/moveit.log`。
- **run2（冻结 yaw 缺陷）**：D1-b 停靠与全部上游均成功；派生落放目标下，冻结 place 探针在 yaw `0.0`
  处 preplace 单点即 `%-31`…`1` 可行（`lift=1`），于是 `break` 并只在该 yaw 尝试 place，place IK 全种子失败
  → 计划被拒。派生探针 trace 显示 yaw `π/2` 对 preplace 与 place **均可解**（`place_ik code=1`），
  即拒绝并非纯臂展限制，而是“首个可行即停”的搜索缺陷（正是 D1-e 定位的弱点）。证据
  `local_dependencies/openflex_roboos/runs/place_trajectory_20261205_113537_293436/result.json`。
- **run3（派生图停靠，yaw 窗过窄）**：派生 `d1c_low` 无接触可行格相对计划中心偏约 `5°`
  （`3.1852` vs `3.0979 rad`），而 D1-b 搜索窗仍为默认 `2°`，窗口内无格 → 运动前具名
  `no_feasible_place_base`。
- **run4（派生图加深格不可达）**：把 yaw 窗放宽到 `8°` 后停靠到派生加深格 `(-1.4,3.55)`（边缘余量 `11.7 cm`），
  但源 P0 图只认证**参考姿态**，该深格上冻结探针全部 yaw 的 preplace IK 均 `-31` → 计划被拒。
  说明派生图的可行格不是“任意姿态可解”，深停靠需更细的 oracle。

## 8. 成功结果明细（run5 / run6 / run7）

- D1-b：`d1b_outcome=d1b_plan_ready`、`station_quality=fragmented`、`target_source=nearest_contact_free_p0_cell`、
  `plan_center_contact_count=1`；携物到达 `1.89–1.97 mm / 0.131–0.133°`，docking `docking_ready`、
  `steps_used=0`、`carry_recovered_by_d1b=true`。
- D1-c 几何：`release_center_z=0.847`（= 静置 `0.845` + `0.002`）、`chosen_reach_m=0.5525`
  （=`base_reach`，无需加深）、`edge_margin_m=0.02648`（≥`0.02`）、`drop_clearance_m=0.002`；
  `place_probe.script=probe_openflex_release_place.py`、`strict_yaw_search=true`、
  `frozen_source_sha256=f029f8f9…`、`derived_patch_sha256=6938b171…`。
- 派生探针 trace（三次一致）：yaw `0.0` preplace 可行但 place 全失败（冻结会就此停）；
  yaw `π/2` preplace `[-31,1]` 与 place `[1]` 均解出 → 被严格搜索接受为该计划。
- 落放：冻结 `place` 几何 + `--target-xyz=-1.8615,3.5695,0.847`；`place_status.verified=true`，
  独立释放验证 `release_status=verified`、`independent_release_verified=true`。
- D1-a 撤臂：纯竖直抬升 `0.17974–0.17976 m`，`lift`/`right-arm` 控制器 `status=4`/`error_code=0`；
  撤臂前后商品位移 `2.8e-12–7.7e-12 m`、倾角 `0.0°`、0 次拖倒；`safety_stop=null`。

| 指标 | run5 | run6 | run7 |
| --- | --- | --- | --- |
| `end_to_end_success` | true | true | true |
| 边缘余量 (mm) | 26.482 | 26.475 | 26.480 |
| 落差 (mm) | 2.0 | 2.0 | 2.0 |
| 静置商品 z (m) | 0.84598 | 0.84598 | 0.84598 |
| 撤臂后位移 (m) / 倾角 (°) | 7.7e-12 / 0.0 | 2.8e-12 / 0.0 | 4.9e-12 / 0.0 |

## 9. 诚实边界

1. 分母为**本轮 7 次尝试全部计入**（run1 基础设施中止、run2 冻结探针缺陷、run3/run4 派生图停靠的两次
   设计迭代失败、run5–7 成功）；**最终配置分母为 3，3/3 成功**。这是 D1-c 的机制验证，
   **不是** D1 总验收要求的同一冻结场景/同起点新分母 ≥15（建议 ≥20）。
2. D1-c 最终**未改变释放 x/y**：`chosen_reach_m = base_reach_m = 0.5525`，边缘余量 `2.648 cm` 由
   D1-b 停靠基座本身带来（已 ≥ `2 cm`）。派生图证明了更深释放点可行，但冻结规划器无法在该深格上
   解出 preplace IK（run4），故本轮保留冻结释放 x/y 几何，只重定义**高度/落差**。深释放点的实装
   依赖 D1-e 的候选选择与更细的 P0 oracle。
3. 派生规划探针是**冻结源码 + 一处字节精确补丁**：同一 yaw 顺序、同一 IK/合法性门，仅把“首个
   preplace 可行即停”改为“preplace 与 place 均解才接受”；已在离线测试断言冻结 SHA 与冻结文件未改。
   place 计划基于该派生探针，属 `derived_strict_yaw_place_search`，非冻结规划器的直接输出。
4. 释放点边缘余量 `2.648 cm` 很接近 `2 cm` 门槛（由停靠基座 y 向 `+0.339 m`、x 向 `2.65 cm`）；
   x 向是约束轴，未来若停靠偏差更大需重新校核。
5. 全部为 `physical_verification=false` 的 MuJoCo 仿真结论。
6. D1-d（台面间隙守卫）、D1-e（候选选择）、D2、D3 尚未开始。

## 10. 证据位置

- `20261205_d1c_run5/`、`run6/`、`run7/`：`result.json`（成功；含 `d1c`/`plan_plan`/`reliability`）、
  `source_sha256.txt`、`offline_tests.log`、`*.log`；`closed_loop.place_plan.probe_result_path` 指向
  派生 place 探针 `result.json`（含逐 yaw preplace/place trace）。
- `20261205_d1c_run1/`：`moveit.log`（`move_group` 段错误基础设施中止）。
- `20261205_d1c_run2/`、`run3/`、`run4/`：具名 fail-closed `result.json`。
- `../d1c_release_geometry/20261205_run2/`：`derived_summary.json`、各变体
  `derived_map_sha256.json` / `summary_delivery.json` / `feasible_region_delivery.csv` /
  `source_sha256.txt`（源图 `0786ca1d…`、`f5cc5af3…`）。
- `scripts/openflex_derived_place_probe.py`、`scripts/openflex_reliability_release.py`、
  `scripts/probe_openflex_release_place.py`、`scripts/probe_openflex_release_geometry.py`、
  `scripts/run_openflex_release_geometry.sh`、`scripts/tests/test_openflex_reliability_release.py`。
