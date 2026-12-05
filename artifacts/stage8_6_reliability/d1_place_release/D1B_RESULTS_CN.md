# 阶段 8.6 D1-b 交付格 docking + D1-a 撤臂垂直提取：运行汇总（仅仿真）

- 日期：2026-12-05
- 模式：`execute`；`physical_verification=false`；`object_memory_used=false`
- 冻结场景/配置：`retail_fixture_single_red_runtime_20261116_left_v9`
- 运行目录：`20261205_run1`（修正前）、`20261205_run2`（修正后）、`20261205_run3`（修正后）
- 结论：**D1-b（放置前基座进入最佳可行格 + 有界 P3 调姿）已实现并验证**；修正后 2 次运行中
  `20261205_run3` 端到端成功。**分母 3 全部计入**（run1 修正前具名 fail-closed、run2 修正后
  撤臂基础设施中断、run3 成功）。
- D1-a（撤臂垂直提取）在本轮维持达标：抬升 `0.17975 m`、撤臂前后商品位移 `4.1e-12 m`、倾角 `0.0°`。

## 1. 本项改了什么（未编辑任何冻结探针/资产）

- 新增 `scripts/openflex_reliability_docking.py`（ROS-free）：
  - `load_feasibility_rows`：仅当 P0 表**不含**标称中心时才注入合成 `plan_center` 行（此前无条件
    注入且接触计数置 0，会掩盖真实中心接触）；
  - `nearest_feasible_cell`：在窗口内找**最近的无接触且 IK 可行**的 P0 采样；
  - `select_docking_target`：docking 目标 = 距 P0 标称中心最近的“无接触 + 可行”格；
  - 保留 `plan_docking`/`next_adjust_step`/`classify_docking`（有界 P3 微调，单步 ≤`0.10 m`/`5°`）。
- `scripts/probe_openflex_reliability.py`（`ReliabilityProbe`）：`_prepare_d1b` 改用
  `select_docking_target` 选目标；窗口内无任何无接触可行格时在运动前具名 fail-closed
  （`no_feasible_place_base`，`reason=no_contact_free_feasible_p0_cell`）。D1-a 抬升/倒放路径不变。
- `scripts/run_openflex_reliability.sh`：结果摘要增加 `d1b_target_source`、`d1b_plan_center_xyyaw`、
  `d1b_plan_center_contact`。
- 新增/扩充离线测试 `scripts/tests/test_openflex_reliability_docking.py`。

## 2. 新增文件与 SHA-256

| 文件 | run1（修正前） | run2/run3（修正后） |
| --- | --- | --- |
| `scripts/probe_openflex_reliability.py` | `32e4c1e0…` | `da3d37c6…` |
| `scripts/openflex_reliability_docking.py` | `165a9b94…` | `452faf3d…` |
| `scripts/run_openflex_reliability.sh` | `0d1ad9a6…` | `5444ebd5…` |

`scripts/openflex_reliability_geometry.py` = `2b5da209…`（D1-a，未改）。

冻结探针/资产本轮**未编辑**（与本目录 D1-a 报告一致）：

| 冻结文件 | SHA-256 |
| --- | --- |
| `probe_openflex_carry_deliver.py` | `d46148ec…` |
| `probe_openflex_end_to_end.py` | `440ea942…` |
| `probe_openflex_place_trajectory.py` | `f029f8f9…` |
| `probe_openflex_visual_grasp_execute.py` | `5c8a5065…` |
| `scene.xml` | `6db3a9bf…` |
| `shelf_scene.yaml` | `9c6083e9…` |
| `runtime.yaml` | `44f372b5…` |

（各 run 目录 `source_sha256.txt` 记录完整值。）

## 3. 离线测试（ROS-free）

```
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  scripts/tests/test_openflex_reliability_retreat.py \
  scripts/tests/test_openflex_reliability_docking.py
```

结果：**25 passed**（D1-a 8 + D1-b 17）。D1-b 覆盖：窗口内直达、对角两步有界恢复、单轴恢复、
逐步重算残差、不可恢复具名、IK oracle 拒绝接触/未采样、**中心已存在时不注入合成行**、
**`nearest_feasible_cell` 跳过接触行**、**`select_docking_target` 从不含接触的中心迁到无接触邻格**、
无干净格时具名 fail-closed。

## 4. 三次运行汇总

| run | 结果 | docking | 微调步 | 抬升(m) | 撤臂 | 商品位移(m)/倾角(°) | safety_stop |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `20261205_run1`（修正前） | fail-closed | `no_feasible_place_base` | 0 | 未到达 | 未执行 | — | null |
| `20261205_run2`（修正后） | fail-closed | `docking_ready` | 0 | 0.179755 | 中断 | 2.4e-5 / 0.0 | null |
| `20261205_run3`（修正后） | **成功** | `docking_ready` | 0 | 0.179747 | 完成 | 4.1e-12 / 0.0 | null |

三次运行导航、唯一红候选授权（`selected_object_id=null`）、独立抓取验证均成功；
`20261205_run3` 端到端 `end_to_end_success=true`、`deliver_success=true`、
`release_status=verified`、`independent_release_verified=true`。

## 5. `20261205_run1` 根因（修正前，具名 fail-closed）

- 现象：携物到达 P0 标称格 `(-1.30, 3.55, 3.228859)`，实测误差 `1.95 mm / 0.128°`（远在冻结
  携物到达容差 `6 cm / 0.10 rad` 内，故 `carry_success=true`）；随后 D1-b docking 把这次成功
  降级为 `d1b_docking:no_feasible_place_base`、`fail_closed=true`。
- 根因：D1-b 的 oracle 把**任何**记录到的 MuJoCo 接触视为不可行（`sample_is_feasible` 要求
  `mujoco_contact_count≤0`）。而 P0 选中的标称交付格（`fine.nominal`）在 P0 表里
  `mujoco_contact_count=1`（coarse/fine 行均为 1），尽管 P0 自身判为 `feasible=True`。
- 加剧因素：合成的 `plan_center` 行被注入为“可行且 0 接触”，但 CSV 实际**已包含**该中心行；
  最近邻打分近乎并列时真实 coarse 行胜出、暴露接触，使 oracle 拒绝整个站位。此外最终检查
  只看单个最近采样，从不搜索无接触邻格——而 1.4 cm 外即存在无接触可行格。

## 6. 修正内容（只加严不放宽，见 §1）

- 恢复真实中心接触（中心已在 P0 表时不注入合成行）。
- docking 目标改为“距 P0 中心最近的无接触且 IK 可行格”（本场景选中 `(-1.31, 3.54, 3.228859)`，
  同 yaw、xy 偏 1.414 cm；中心同 XY 的 `+1°` yaw 格亦为无接触可行，作为备选）。
- 无此类格时在运动前具名 fail-closed，不再把成功携物降级。

## 7. 修正后结果（run2 / run3）

- D1-b：两次均 `d1b_outcome=d1b_plan_ready`、`station_quality=fragmented`、
  `target_source=nearest_contact_free_p0_cell`、`plan_center_contact_count=1`；
  实测到达 `1.93–1.98 mm / 0.12–0.14°`，docking `docking_ready`、`steps_used=0`、
  `carry_recovered_by_d1b=true`。
- `run3` 完整链路：唯一红抓取 + 独立附着验证 → 携物到 P0 无接触格 → D1-b docking（0 步）→
  已审计 `preplace`(413 点) / `place`(13 点) → `PlaceStatus.verified` 实际位姿释放 →
  D1-a 纯竖直抬升 `0.179747 m`（`lift`/`right-arm` 控制器 `status=4`/`error_code=0`）→
  统一 `lift` 偏移倒放 `place`(13 点)/`preplace`(413 点)（起始漂移 `0.00080/0.00298 m`，
  均 < `0.02 m` 门槛）→ 独立释放验证通过。
- `run2` 失败根因：撤臂倒放 `reverse:preplace` 中途 `right_arm` 控制器 `status=6`/`error_code=-5`；
  bridge 日志为 **`MoveIt exclusivity revoked mid-trajectory`**（`MUJOCO_SAFETY_AUDIT violation:false`，
  伴随约 `0.46 s` 控制模式/里程发布停顿），即已知的**间歇性撤臂心跳故障**，非碰撞、非 D1-b 基座偏移。

## 8. 诚实边界

1. 分母为**本轮 3 次**（修正前 1 + 修正后 2）；修正后 `1/2` 成功。这是 D1-b 的机制验证，
   **不是** D1 总验收要求的同一冻结场景/同起点新分母 ≥15（建议 ≥20）。
2. D1-b 改变了交付基座：P0 标称格相对阶段 7 旧标称 `(-1.30, 3.60, π)` 偏约 `5 cm / 5°`，
   故锁定的阶段 7/8 已审计关节轨迹是在**新的**基座位姿上执行并重新由冻结 place 规划探针校验；
   本轮未重新逐样本审计派生倒放路径（`audit_scope=derived_uniform_lift_offset_of_audited_plan`）。
3. `run2` 的撤臂中断暴露了一个**独立的**间歇性基础设施故障（长倒放轨迹期间控制/里程发布停顿），
   需在后续（D1-d/撤臂鲁棒性或基础设施）单独处理；本轮如实计入分母。
4. `station_quality=fragmented`：交付台无“致密”可行区；D1-b 不宣称“致密”。
5. 全部为 `physical_verification=false` 的 MuJoCo 仿真结论。
6. D1-c（释放几何）、D1-d（台面间隙）、D1-e（候选选择）、D2、D3 尚未开始。

## 9. 证据位置

- `20261205_run3/result.json`（成功；含 `d1b`/`reliability`/`retreat_phases`）
- `20261205_run2/result.json`（修正后，撤臂中断；`retreat_phases` + `mujoco.log`/`arbiter.log`）
- `20261205_run1/result.json`（修正前，docking fail-closed；含 `d1b.docking.checks`）
- 各 run 目录：`offline_tests.log`、`source_sha256.txt`、`bridge_params.yaml`、`*.log`
