# 阶段 8.6 D1-a 撤臂垂直提取：首跑结果（仅仿真）

- 日期：2026-12-04
- 运行：`scripts/run_openflex_reliability.sh artifacts/stage8_6_reliability/d1_place_release/20261204_run1 execute`
- 模式：`execute`；`physical_verification=false`；`object_memory_used=false`
- 冻结场景/配置：`retail_fixture_single_red_runtime_20261116_left_v9`
- 结论：**1/1 成功**（这是 D1-a 的单次验证跑，**不是** D1 总验收的 ≥15 新分母）

## 1. 改了什么

D1-a 在 `PlaceStatus.verified` 之后、原路倒撤之前插入一次纯竖直提取：

1. 读取释放后的实测关节状态（`lift_joint` + 右臂 7 关节）；
2. 只把 `lift_joint` 抬高 `required_lift_height(0.16 m) = 0.18 m`（关节范围
   `[-0.65, 0.30]`，未触发限位）；
3. 由桥接的 lift / right-arm 两个 `FollowJointTrajectory` 控制器同步执行
   （37 点，2.0 s），确认两个控制器均 `status=4`、`error_code=0`；
4. 读取抬升后实测 `lift_joint`，把**已审计**的倒放 place 计划整体平移
   同一 `lift` 偏移；
5. 执行倒放的 `place` → `preplace`，随后由冻结的
   `deliver_and_report` 继续做独立释放验证。

关键修正：如果抬升后直接调用原
`CarryDeliverProbe._retreat_by_reversing_plan`，倒放轨迹起点仍是释放时的
`lift_joint≈-0.2503`，而实测已抬到 `≈-0.0704`，会被冻结执行器的
`max_start_drift_m > 0.02` 门槛拒绝。因此本实现把整条倒放轨迹统一加
`lift_offset`，使其起点等于抬升后实测位姿。

## 2. 新增文件与 SHA-256

| 文件 | SHA-256 |
| --- | --- |
| `scripts/probe_openflex_reliability.py` | `a0a75a80d0303976b224111399da11748f9772309d78db2ae2448ccbfc5b5fee` |
| `scripts/openflex_reliability_geometry.py` | `2b5da209d019a5cbea695641a44255ebe8e1d111a8396334edee826506ca93d9` |
| `scripts/run_openflex_reliability.sh` | `eba69c73bd52ae9ccb8ed785c3db65fdfb43de79517abcec3b926aec9f7ab327` |
| `scripts/tests/test_openflex_reliability_retreat.py` | `54903e7ec26c75f82e3eac75e9894d3e5c6ef1d4f2ba0d2056d7d2a33720e6be` |

冻结探针/资产未编辑（SHA 与本轮运行一致）：

| 冻结文件 | SHA-256 |
| --- | --- |
| `probe_openflex_carry_deliver.py` | `d46148ec3c0ee8aae352f3c88dd7baacbc1b725c61262d56fd68d6749b6e9d18` |
| `probe_openflex_end_to_end.py` | `440ea9422e230efffffe4011b299352d8b729105f5521969d639d132d99e0f9b` |
| `probe_openflex_place_trajectory.py` | `f029f8f9a2713916d99ba2b6edb6fccad612e0e3f7e12cf6e1f18d78c166c61b` |
| `probe_openflex_visual_grasp_execute.py` | `5c8a506524df53bec93fd61b0480de8888e99df4a6f4ec327e6aadcda7419849` |
| `scene.xml` | `6db3a9bfad3fa6f937856521ece259e06fe1efc578db858251cb630a82257995` |
| `shelf_scene.yaml` | `9c6083e952e5f040a637572fc34f353f0fe88f35af56c9590a34e74bb85f495c` |
| `runtime.yaml` | `44f372b5f08bb9ba584cfc96cab90b483e0fe2901816db0fbff8ab949fbe8e5d` |

`result.json` 内还记录了 `probe_source_sha256` 与
`reliability_geometry_sha256`，与上表一致；`source_sha256.txt` 由运行脚本生成。

## 3. 离线测试（ROS-free）

```
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  scripts/tests/test_openflex_reliability_retreat.py
```

结果：**8 passed**。覆盖：

- `required_lift_height`：商品高度 + 2 cm 与 0.18 m 下限；
- 只移动 `lift_joint`、右臂关节保持不动；
- 抬升轨迹时间单调、端点为起点 + 高度；
- 关节限位夹紧时 `clamped=true`（调用方 fail-closed）；
- 倒放点的时间反转；
- **核心不变量**：抬升后整条倒放轨迹平移，使起点与实测位姿漂移 `<1e-9 m`；
- 物体位移与四元数倾角计算（D1-a 验收指标）。

## 4. 端到端结果

| 字段 | 值 |
| --- | --- |
| `end_to_end_success` | `true` |
| `fail_closed` | `false` |
| `failure_reasons` | `[]` |
| `deliver_success` | `true` |
| `release_status` | `verified` |
| `independent_release_verified` | `true` |
| `safety_stop` | `null` |
| `retreat_strategy` | `vertical_lift_then_reverse_audited_place_plan` |

抬升：

| 字段 | 值 |
| --- | --- |
| 商品高度 | `0.16 m` |
| 要求 / 请求抬升 | `0.18 / 0.18 m` |
| 计划抬升 | `0.18 m`（37 点，2.0 s） |
| 实测抬升 | `0.179747 m`（欠高 `0.000253 m`，在 5 mm 容差内） |
| `lift_joint` 起点 → 目标 | `-0.250298 → -0.070298 m` |
| 倒放轨迹统一偏移 | `0.179906 m` |
| lift 控制器 | `status=4`、`error_code=0` |
| right-arm 控制器 | `status=4`、`error_code=0` |

倒放阶段：

| 阶段 | `ok` | 起始漂移 | 偏移 | 源轨迹已审计 |
| --- | --- | --- | --- | --- |
| `reverse:place` | `true` | `0.000858 m` | `0.179906 m` | `true` |
| `reverse:preplace` | `true` | `0.002050 m` | `0.179906 m` | `true` |

起始漂移均远小于冻结执行器的 `0.02 m` 门槛。

D1-a 验收指标（撤臂前 → 撤臂后）：

| 指标 | 值 | 门槛 |
| --- | --- | --- |
| 商品位移 | `2.9766e-12 m` | `≤0.02 m` |
| 倾角 | `0.0°` | `≈0°` |
| 拖倒/安全停 | `0` | `0` |

物体中心在抬升前后与撤臂后均约
`(-1.853580, 3.599816, 0.845983) m`，姿态四元数不变
（`z=-0.690407, w=-0.723422`），即竖直静置在交付台。

## 5. 诚实边界

1. 这是**一次** `execute` 跑（分母 `1/1`），只能证明 D1-a 路径可贯通且指标达标，
   **不能**替代 D1 总验收要求的同一冻结场景/同起点新分母 ≥15（建议 ≥20）。
2. 倒放轨迹是“已审计轨迹 + 统一抬升偏移”的派生路径；报告用
   `audit_scope=derived_uniform_lift_offset_of_audited_plan` 明确标注它**没有**被
   重新做 MuJoCo 逐样本碰撞审计。若后续要主张严格审计，需对派生路径补审计。
3. 仍为 `physical_verification=false` 的 MuJoCo 仿真结论。
4. D1-b（P3 基座）、D1-c（释放几何）、D1-d（台面间隙）、D1-e（候选选择）尚未开始；
   D2/D3 依赖 D1 收口。
5. 本轮删除/未触碰未跟踪的 `scripts/.run_mapping_fixed_tmp.sh`（可另行清理）。

## 6. 证据位置

- `result.json`（完整报告，含各阶段、控制器状态、SHA）
- `offline_tests.log`（8 passed）
- `source_sha256.txt`
- `bridge_params.yaml`、`mujoco.log`、`moveit.log`、`arbiter.log`、`nav.log`