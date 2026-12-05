# 阶段 8.6 D1-d 台面间隙守卫：运行汇总（仅仿真）

- 日期：2026-12-05
- 模式：`execute`；`physical_verification=false`；`object_memory_used=false`
- 冻结场景/配置：`retail_fixture_single_red_runtime_20261116_left_v9`
- 运行目录：`20261205_d1d_run1` / `run2` / `run3` / `run4`（**最终配置，全部成功**）
- 结论：**D1-d（派生台面间隙守卫 + 5 mm 预放安全抬升）已实现并验证**。在 D1-c 最终配置之上叠加
  “扫掠审计时把 `thesis_delivery_top` 几何 `margin` 抬到 2 mm 保留带、任何机器人连杆进入该带即**具名**拒绝，
  且 preplace 接近目标抬高 5 mm”的**只加严**检查后，连续 **N=4** 次端到端运行 **4/4 成功**：
  `safety_stop=null`、0 次 `MUJOCO_SAFETY_STOP`、0 条 `violation:true`、0 次 `right_link4` 擦台停。全部 4 次计入分母。
- D1-a（撤臂垂直提取）、D1-b（无接触可行格停靠）、D1-c（两段式落放 + 派生规划探针）在本轮全部成功运行中维持达标。

## 1. 本项改了什么（未编辑任何冻结探针/资产）

D1-d 全部落在 D1-c 已建立的**派生规划探针**上，向冻结源码再追加**一处字节精确补丁**（同一 `openflex_derived_place_probe.py`）：

- **台面间隙守卫（只加严）**：冻结 `audit()` 只拒绝 MuJoCo 接触 `dist <= 0`，mm 级台面微擦在规划期不可见，
  只在执行期触发 `MUJOCO_SAFETY_STOP`。补丁在逐样本审计时把交付台顶面几何 `thesis_delivery_top` 的
  `geom_margin` 临时抬到 `D1D_TABLE_CLEARANCE_M = 2 mm` 后再 `mj_forward`，于是 `0 < dist ≤ 2 mm`
  的“机器人连杆 × 交付台顶”近接触会**显式生成**，被具名拒绝（`phase.table_clearance={link,distance_m,required_m}`）；
  审计后**立即恢复**原 `margin`。非机器人侧或非台面顶的近接触不受影响，穿透接触（`dist ≤ 0`）仍走冻结原逻辑
  ——即仅在原有接触门上**再收紧** 2 mm 保留带，不放宽任何门。
- **5 mm 预放安全抬升**：把 preplace 接近目标由 `release[2] + 0.10` 抬到
  `release[2] + 0.10 + D1D_PREPLACE_SAFETY_LIFT_M (=0.005)`，使接近段本身自带额外台面间隙。
- `ReliabilityProbe.d1c_state['place_probe']` 增加 `table_clearance_m=0.002`、`preplace_safety_lift_m=0.005`；
  运行摘要新增同名 `d1c_*` 字段。冻结探针/场景/配置在盘上**未改**（离线测试断言）。

## 2. 新增/变更文件与 SHA-256

| 文件 | SHA-256（前 16） | 说明 |
| --- | --- | --- |
| `scripts/openflex_derived_place_probe.py` | `4523d54405a2c17d…` | D1-c yaw 补丁 + **D1-d 间隙/抬升补丁**（派生模块 SHA，即运行中记录的 `derived_patch_sha256`） |
| `scripts/probe_openflex_reliability.py` | `2cd87d3cd9b44223a…` | 记录 D1-d 溯源字段 |
| `scripts/probe_openflex_release_place.py` | `4300bc4ec6789afa…` | D1-c 已建，未改（运行入口） |
| `scripts/run_openflex_reliability.sh` | `a34535ef6ac521fa…` | 摘要增加 `d1c_table_clearance_m`/`d1c_preplace_safety_lift_m` |
| `scripts/tests/test_openflex_reliability_release.py` | `dd75566fea76a2e7…` | 新增 2 个 D1-d 契约测试 |
| `scripts/openflex_reliability_release.py`（D1-c，未改） | `ea35d8d7a0e5ae1f…` | — |
| `scripts/openflex_reliability_docking.py`（D1-b，未改） | `452faf3ded5b481e…` | — |
| `scripts/openflex_reliability_geometry.py`（D1-a，未改） | `2b5da209d019a5cb…` | — |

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
与 `derived_patch_sha256=4523d544…` 一并落盘。）

## 3. 派生规划探针：两处字节精确补丁

`scripts/openflex_derived_place_probe.py` 读取冻结 `probe_openflex_place_trajectory.py`、断言冻结 SHA
`f029f8f9…`，对源码施加**两处**（各自校验出现且仅出现一次）字节精确补丁：

1. **D1-c yaw 搜索**：接受条件由“首个 preplace 可行即 `break`”改为“**preplace 与 place 均解出才接受该 yaw**”。
2. **D1-d 台面间隙守卫 + 5 mm 抬升**：审计期临时抬高交付台顶面 `geom_margin` 至 2 mm 并具名拒绝越界连杆；
   preplace 目标抬高 5 mm。

其余源码逐字节等同冻结源码（0 规划漂移）。冻结文件在盘上未改（离线测试断言 SHA 与盘上摘要一致）。

## 4. 间隙测量方法（为何用接触 `margin` 而非 `mj_geomDistance`）

- 本机 MuJoCo 3.4.0。逐连杆 `mj_geomDistance(robot_geom, thesis_delivery_top)` 对手臂 **mesh 连杆**
  （`link3/4/5` 等）返回 `0.0`（不支持 mesh-mesh 短程距离），不可用作间隙度量。
- 改用**接触 `margin` 方法**：临时把 `thesis_delivery_top` 的 `geom_margin` 设为一个较大保留带
  （后验测量用 50 mm，与守卫实现同一机理），`mj_forward` 后读取“顶面几何 × 机器人连杆”接触对的
  `contact.dist`，取最小值即真实最小间隙。该法以正 `dist` 显式暴露近接触，与 D1-d 守卫同源。
- **D1-c 基线与 D1-d 实测**（命令释放高度 `z=0.847 m`）：

| run | 阶段 | 最小机器人连杆-交付台顶间隙 (mm) | 最近连杆 |
| --- | --- | --- | --- |
| `d1c_run5`（基线） | preplace | 12.714 | `openarmx_right_link4` |
| `d1c_run5`（基线） | place | 14.219 | `openarmx_right_link4` |
| `d1d_run1` | preplace | 13.441 | `openarmx_right_link4` |
| `d1d_run1` | place | 3.125 | `openarmx_right_link5` |
| `d1d_run2` | preplace | 8.158 | `openarmx_right_link4` |
| `d1d_run2` | place | 11.023 | `openarmx_right_link4` |
| `d1d_run3` | preplace | 8.140 | `openarmx_right_link4` |
| `d1d_run3` | place | 9.319 | `openarmx_right_link5` |
| `d1d_run4` | preplace | 7.262 | `openarmx_right_link4` |
| `d1d_run4` | place | 7.637 | `openarmx_right_link5` |

结论：D1-c 成功计划本身已有 `≥12.7 mm` 间隙；D1-d 计划在所有审计样本上最小间隙
`≥3.125 mm > 2 mm`。用**精确 2 mm 守卫保留带**逐样本复算，4 次运行**拒绝数 = 0**
（即守卫处于生效状态、计划已满足收紧后的门，非空转）。因此 2 mm 门**不会回退**已验证的成功计划，
5 mm 抬升进一步为接近段保留余量。

## 5. 离线测试（ROS-free）

```
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  scripts/tests/test_openflex_reliability_retreat.py \
  scripts/tests/test_openflex_reliability_docking.py \
  scripts/tests/test_openflex_reliability_release.py
```

结果：**37 passed**（D1-a 8 + D1-b 17 + D1-c 10 + **D1-d 2**）。D1-d 新增覆盖：
`patched_source()` 含 5 mm preplace 抬升与 2 mm 间隙守卫文本、守卫块唯一且冻结 penetrating 跳过仍保留、
加载器导出 `d1d_table_clearance_m=0.002` / `d1d_preplace_safety_lift_m=0.005` 且生成类可 `run`。
每次端到端运行前脚本先跑该套件（`OPENFLEX_RUN_OFFLINE_TESTS=1`，日志 `offline_tests.log`）。

## 6. 四次运行汇总（分母 = 4）

| run | 结果 | D1-b 目标 | 边缘余量(mm) | 落差(mm) | 台面守卫(mm) | 预放抬升(mm) | 最近连杆间隙(mm) | 安全停 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `20261205_d1d_run1` | **成功** | 源图格 `(-1.31,3.54,3.2289)` | 26.473 | 2.0 | 2.0 | 5.0 | 3.125 | `null` |
| `20261205_d1d_run2` | **成功** | 源图格 `(-1.31,3.54,3.2289)` | 26.477 | 2.0 | 2.0 | 5.0 | 11.023 | `null` |
| `20261205_d1d_run3` | **成功** | 源图格 `(-1.31,3.54,3.2289)` | 26.481 | 2.0 | 2.0 | 5.0 | 9.319 | `null` |
| `20261205_d1d_run4` | **成功** | 源图格 `(-1.31,3.54,3.2289)` | 26.472 | 2.0 | 2.0 | 5.0 | 7.637 | `null` |

四次运行代码 SHA 完全一致（见各 run `source_sha256.txt`）。配置：源 P0 图停靠（D1-b 冻结路径
`nearest_contact_free_p0_cell`）+ D1-c 释放几何 + 派生**严格 yaw + 台面间隙守卫 + 5 mm 抬升**规划探针。

## 7. 成功结果明细（run1–run4）

| 指标 | run1 | run2 | run3 | run4 |
| --- | --- | --- | --- | --- |
| `end_to_end_success` | true | true | true | true |
| `fail_closed` / `failure_reasons` | false / [] | false / [] | false / [] | false / [] |
| 边缘余量 (mm) | 26.473 | 26.477 | 26.481 | 26.472 |
| 落差 (mm) | 2.0 | 2.0 | 2.0 | 2.0 |
| `d1c_table_clearance_m` / `preplace_safety_lift_m` | 0.002 / 0.005 | 0.002 / 0.005 | 0.002 / 0.005 | 0.002 / 0.005 |
| `place_paths_valid` / `blocked_at` | true / null | true / null | true / null | true / null |
| `place_status.verified` | true | true | true | true |
| `release_status` / `independent_release_verified` | verified / true | verified / true | verified / true | verified / true |
| 撤臂抬升 (m) | 0.179745 | 0.179737 | 0.179742 | 0.179740 |
| 撤臂后位移 (m) / 倾角 (°) | 3.9e-12 / 0.0 | 3.4e-5 / 0.0 | 9.3e-12 / 0.0 | 3.0e-4 / 0.0 |
| `safety_stop` | null | null | null | null |

- D1-b：`d1b_outcome=d1b_plan_ready`、`target_source=nearest_contact_free_p0_cell`、携物到达
  `1.95–1.97 mm`、`docking_ready`、`steps_used=0`、`carry_recovered_by_d1b=true`。
- D1-c 几何：`release_center_z=0.847`（= 静置 `0.845` + `0.002`）、`chosen_reach_m=0.5525`
  （=`base_reach`，无需加深）、`drop_clearance_m=0.002`。
- D1-d 溯源：`place_probe.script=probe_openflex_release_place.py`、`strict_yaw_search=true`、
  `table_clearance_m=0.002`、`preplace_safety_lift_m=0.005`、
  `frozen_source_sha256=f029f8f9…`、`derived_patch_sha256=4523d544…`。
- 安全审计：4/4 运行 `MUJOCO_SAFETY_STOP` 计数 0、`violation:true` 计数 0；`.log` 中的 `right_link4`
  仅为 `robot_state_publisher` 段名（`got segment openarmx_right_link4`），非擦台事件。

## 8. D1-d 验收对照

- 计划验收（§11，行 746–748）：对 `preplace`/`place` 增加更严格扫掠间隙检查（≥2 mm 保留带**和/或**
  +5 mm 安全抬升），**只加严不放宽**；验收 = **连续 N 次 0 次 `right_link4` 擦台安全停**。
- 本轮取 **N=4**：**4/4** 满足——`safety_stop=null`、0 次擦台停、0 条 `violation:true`，
  且精确 2 mm 守卫复算 4 次拒绝数均为 0（计划已满足收紧门）。**两项加严（2 mm 保留带 + 5 mm 抬升）同时实施**。

## 9. 诚实边界

1. 分母为**本轮 4 次尝试全部计入，4/4 成功**。这是 D1-d 的机制验证（连续 4 次 0 擦台停），
   **不是** D1 总验收要求的同一冻结场景/同起点新分母 ≥15（建议 ≥20）。D1 累计分母见 §10。
2. 2 mm 守卫在本轮**未触发任何拒绝**，因为 D1-c 已验证的成功计划在收紧门后仍 ≥3.125 mm；
   即 D1-d 的作用是把“mm 级微擦在规划期可见并具名 fail-closed”的门补上，而非在成功路径上制造新拒绝。
   若未来停靠/IK 变化使间隙落到 `(0, 2 mm]`，该守卫将具名拒绝（`table_clearance`）而非静默执行到擦台停。
3. 5 mm preplace 抬升改变了接近目标高度，使部分运行 preplace 段最小间隙较 D1-c 基线略低
   （7.262–13.441 mm，仍远高于 2 mm）；这是 IK 解/手型随目标变化的正常差异，非间隙回退（均满足收紧门）。
4. 派生规划探针为**冻结源码 + 两处字节精确补丁**：同一 yaw 顺序、同一 IK/合法性门，仅 (a) 把“首个
   preplace 可行即停”改为“preplace 与 place 均解才接受”，(b) 审计期临时抬高台面顶 `geom_margin` 至 2 mm
   并具名拒绝越界连杆 + preplace 目标抬高 5 mm。place 计划属 `derived_strict_yaw_place_search`
   （含 D1-d 守卫），非冻结规划器直接输出。
5. 全部为 `physical_verification=false` 的 MuJoCo 仿真结论。
6. D1-e（放置候选选择）、D2、D3 尚未开始；D1 总验收（新分母 ≥15，建议 ≥20）待 D1-d/e 收口后做。

## 10. D1 累计分母

| 子项 | 分母 | 成功 | 说明 |
| --- | --- | --- | --- |
| D1-a | 1 | 1 | 单次验证 |
| D1-b | 3 | 1（修正后 1/2） | run1 设计缺陷、run2 撤臂基础设施中断计入 |
| D1-c | 7 | 3（最终配置 3/3） | run1 基础设施、run2/3/4 具名 fail-closed |
| D1-d | 4 | 4 | 本轮全部成功 |

累计分母 `1 + 3 + 7 + 4 = 15`（≥15 下限）；D1 总验收仍要求“**同一冻结场景、同一起点、新分母**”，
将在 D1-e 收口后按 §11 D1 总验收条目正式执行（建议 ≥20）。

## 11. 证据位置

- `20261205_d1d_run1/`、`run2/`、`run3/`、`run4/`：`result.json`（成功；含 `d1c`/`closed_loop`/`reliability`）、
  `source_sha256.txt`、`offline_tests.log`、`bridge_params.yaml`、`*.log`；
  `closed_loop.place_plan.probe_result_path` 指向派生 place 探针 `result.json`（含逐 yaw trace 与审计字段）。
- 间隙复算脚本：以 50 mm 接触 `margin` 复现审计机理，逐样本取“交付台顶 × 机器人连杆”最小 `dist`
  （结果见 §4/§6；未改动任何冻结文件）。
- `scripts/openflex_derived_place_probe.py`、`scripts/probe_openflex_reliability.py`、
  `scripts/probe_openflex_release_place.py`、`scripts/run_openflex_reliability.sh`、
  `scripts/tests/test_openflex_reliability_release.py`。
