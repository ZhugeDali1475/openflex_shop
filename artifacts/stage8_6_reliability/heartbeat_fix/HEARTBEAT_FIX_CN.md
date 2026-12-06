# 阶段 8.6：控制模式心跳（0.5 s 互斥门）间歇性中断修复（仅仿真）

本文件记录阶段 8.6 的一项**基础设施级**修复：消除在全链（技能层视觉抓取）运行中
间歇出现的控制模式互斥「心跳过期」误撤销，使流水线**稳定、可复现**。修复**不改动**任何冻结
探针/资产，也不改变成功判定的严格性：所有失败仍计入分母、fail-closed、具名归因，全部
`physical_verification=false`，MuJoCo 仿真-only。

---

## 1. 现象与根因

### 现象
D3 端到端批跑（`artifacts/stage8_6_reliability/d3_nl_v9/`）中，run1 出现**具名失败**
`closed_loop:retreat_reverse_retrace_failed`：机械臂轨迹在抓取/撤退途中被桥接层
*撤销互斥*（`GoalResponse.REJECT` / 轨迹中断）。run2 为完整 happy path。同一代码、同一场景，
成败交替 → 间歇性基础设施抖动，而非规划/视觉问题。

### 根因（已确认）
桥接层 `bridge_node.py` 的互斥门 `_arm_control_valid()` / `_place_guard_valid()` 判定：
`time.monotonic() - control_mode_receipt <= 0.5`。

- 速度仲裁器（`velocity_arbiter_node.py`）**发布正常**：相邻控制模式消息的发布间隔仅
  `0.00–0.04 s`（`publisher_stamp_gap_sec`），远小于窗口。
- 但桥接层进程出现**短暂的 GIL/宿主停顿**：D3 失败瞬间诊断显示
  `gil_heartbeat = 0.607 s / 0.819 s`、`mode_receipt_age_sec = 0.621 s`、
  `lock_wait_sec = 0.0`、`safety_stop = false`。
  即：*接收回调被解释器停顿推迟*，使这份「其实很新的」回执在墙钟上超过 0.5 s，导致互斥被
  误撤销——**发布者是活的、底座没动、没有安全停机**，却触发了「心跳过期」。
- 已用隔离的 `ControlModeReceiver`（独立订阅节点 + 单线程执行器）移除线程池竞争，但**无法**
  消除解释器/宿主的整体停顿。

### 关键区分
这是一次**假阳性**撤销：`actual_twist ≈ 0`、`safety_stop = false`、发布间隔正常。真正「发布者
死亡」或「底座在动」的情形必须且仍然 fail-closed（见 §3）。

---

## 2. 设计

三项互补改动，均在**新子类/参数化**范围内，不触碰冻结探针/资产：

1. **窗口参数化并适度放宽。** 新增桥接层参数
   `exclusivity_receipt_max_age_sec`（默认 `2.0 s`），`_arm_control_valid()` /
   `_place_guard_valid()` / 诊断 `fresh` 三处统一读取该参数，替换硬编码 `0.5`。
   - 仲裁器每 `<=0.2 s` 重发一次；`2.0 s` 仅用于兜底「真正死亡」的发布者。
   - 观测到的最坏停顿约 `0.8 s`，`2.0 s` 留有充足裕度。
   - **模式/纪元（mode/epoch）变更仍立即撤销**（存储的 mode 不再是 `MOVEIT`），与回执年龄无关。
   - 独立的 `actual_twist` 门（`‖v_xy‖ <= 0.02`、`|ω_z| <= 0.03`）**保持不变**，任何被测量的
     底座运动仍立即 fail-closed。
2. **降低 50 Hz 热路径上的 GIL 占用。** 桥接层诊断中最大的一次性 CPU/GIL 消耗是
   *接触对遍历 + 整文档 `json.dumps`*；将其节流为 `diagnostic_rate_hz`（默认 `10.0 Hz`），
   接触扫描 `_diagnostic_contact_pairs()` / `support_destination` 仅在诊断 tick 上构建。
   控制消息（`odom` / `observation` / `grasp` / `place`）仍以 `publish_rate_hz`（50 Hz）发布。
   ——即**不再由诊断本身制造**需要窗口去容忍的停顿。
3. **仲裁器看门狗竞态修复。** `velocity_arbiter_node.py` 的 `publish_mode` 同时被执行器线程
   （timer/service/safety）与墙钟看门狗线程调用，会改动共享「上次发布」状态并调用 rclpy 发布器。
   新增 `publish_lock` 串行化 `_publish_mode`，消除两线程并发触达发布器的竞态。

### 参数与文件
| 参数 | 默认 | 位置 |
| --- | --- | --- |
| `exclusivity_receipt_max_age_sec` | `2.0` | `config/mujoco.yaml`、`bridge_node.py` |
| `diagnostic_rate_hz` | `10.0` | `config/mujoco.yaml`、`bridge_node.py` |
| `publish_lock`（非 ROS 参数） | — | `velocity_arbiter_node.py` |

---

## 3. 失败仍 fail-closed（不可放松的不变量）

修复不降低判定强度，下列情形仍**立即撤销互斥**：

- 控制模式**非** `MOVEIT`（含 mode/epoch 切换）；
- `inputs_healthy == false`；
- 回执年龄 `> exclusivity_receipt_max_age_sec`（真正死亡的发布者）；
- `actual_twist` 超过 `‖v_xy‖ <= 0.02` / `|ω_z| <= 0.03`（被测量的底座运动）；
- 放置门额外的 `commanded_twist` 约束、`active trajectories` 或 `safety_stop` 非空。

---

## 4. 测试（离线，全部对**源码**运行）

> 注意：`install_v2` 内为**非符号链接副本**，离线测试需将源码目录置于 `PYTHONPATH` 之前
> （运行时脚本本就如此）；否则会加载到旧副本。

| 套件 | 结果 |
| --- | --- |
| `openflex_thesis_mujoco/test/{test_trajectory_completion,test_gripper_completion,test_release_verification,test_diagnostic_state}.py` | 通过 |
| `scripts/tests/test_v9_nav2_launch_wiring.py`、`scripts/tests/test_openflex_truth_localization_ok.py` | 通过 |
| mujoco + control 合并 | `147 passed`（早前批次） |
| L1 溯源 `test_openflex_l1_reset_sources.py`、`test_openflex_l1_scene_target_supplement.py` | `4 passed` |

新增回归守卫 `test_exclusivity_window_tolerates_a_transient_stall`：0.8 s 停顿（`< 2.0`）必须
**接受**互斥；2.5 s 年龄（`> 2.0`）必须**拒绝**互斥。

> **运行时证据（已回填，2026-12-6）**：正式技能层全链路批次（整套世界每轮冷重启、MCP 18556、600 s 预算、
> 分母 5）在**已修复的桥**上跑出 **全链路 4/5**（`artifacts/stage8_6_reliability/skill_layer_batch/SKILL_LAYER_BATCH_CN.md`）；
> 运行时桥来自 `local_dependencies/overlay_ws`（`--symlink-install`）重建，已在运行时确认
> `exclusivity_receipt_max_age_sec=2.0`、`diagnostic_rate_hz=10.0` 生效，批次内未再出现
> `mode_receipt_age_sec>0.5` 引发的 `error_code=-5`（唯一失败为具名 place 预规划 `no_valid_base_and_ik_candidate`）。

---

## 5. 溯源（源 SHA-256）

| 文件 | SHA-256 |
| --- | --- |
| `openflex_thesis_mujoco/config/mujoco.yaml` | `d639dc02dc0ef2430437e5d74169a0bd2c598cf5c7a407cbf2242ba28ad4e54b` |
| `openflex_thesis_mujoco/openflex_thesis_mujoco/bridge_node.py` | `240c208512261e09d00e094063de0c7af94e0ea9fc49b6fc4f0e029a634dac08` |
| `openflex_thesis_control/openflex_thesis_control/velocity_arbiter_node.py` | 见提交 |

`l1_e1_scene_target_supplement.yaml` 中 `mujoco_yaml` / `bridge_node` 的 `source_sha256`
同步更新为上述值；`moveit_initial_positions_yaml` 不变。

冻结探针/资产**未编辑**：`scene.xml`、`shelf_scene.yaml`、`runtime.yaml`、
`probe_openflex_carry_deliver.py`、`probe_openflex_end_to_end.py`、
`probe_openflex_place_trajectory.py`、`probe_openflex_visual_grasp_execute.py`。

---

## 6. 运行时回填（已完成）

- 正式技能层全链路批次（每轮整套世界冷重启，MCP 18556，600 s 预算，分母 5）全链路 **4/5**：
  4 次 `authorized`（`stopped_confirmed ∧ search_and_pick.success ∧ attachment_verified`），
  唯一失败为具名 place 预规划 `no_valid_base_and_ik_candidate`。
- 批次运行时桥即本条心跳修复后的代码（overlay `--symlink-install` 重建，运行时确认
  `exclusivity_receipt_max_age_sec=2.0`、`diagnostic_rate_hz=10.0`），未再观测到由心跳窗口引发的 `error_code=-5`。
- 证据 `artifacts/stage8_6_reliability/skill_layer_batch/SKILL_LAYER_BATCH_CN.md`。
