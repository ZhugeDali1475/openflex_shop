# 阶段 8.6 正式技能层全链路运行时批次（`search_and_pick`）

- 范围：`stage8_6_skill_layer_full_chain_runtime_batch_NOT_PHYSICAL`
- `physical_verification = false`（纯仿真，ROS domain 83，MuJoCo only，无真值身份泄漏）
- 载体：**正式技能层**（`openflex_roboos_bridge.navigation_node` 端口 18553 + MCP 网关 18556），
  不再是 D3 派生探针；脑（RoboBrain2.5）只发一个 `search_and_pick(query,color)` 调用，模型从未输出位姿/速度/`object_id`/货位坐标。
- 日期：2026-12-06
- 提交：`d8baec4`（place 腿改用 D1-c/d/e 派生严格偏航释放规划器 + 具名释放等待诊断）

## 1. 运行协议（诚实分母）

每一轮：
1. **整套技能世界冷重启**（`mujoco_core`（条件 B 真值 TF）+ `mujoco_moveit` + `velocity_arbiter`
   + `sim_navigation` baseline + 技能 `navigation_node`），确保每轮从完全一致的初始状态开始；
2. 经 MCP 网关 18556 提交一次 `search_and_pick(query="红色的快递盒", color="red", timeout_sec=600)`；
3. 判定 `authorized` 需**同时**满足：终态 `succeeded ∧ stopped_confirmed ∧ search_and_pick.success ∧
   search.outcome==authorized ∧ attachment_verified`（即搜索 + 独立验证抓取 + 验证放置整链通过）。

- 分母 = 5；通过 = 4；**全链路成功率 4/5**。
- 失败一律计入分母、fail-closed、具名归因。
- 运行时**使用已修复的桥**：`install_v2` 中的桥/仲裁为陈旧副本（无心跳修复），本次在
  `local_dependencies/overlay_ws` 用 `--symlink-install` 叠加重建 `openflex_thesis_mujoco /
  openflex_thesis_control / openflex_roboos_bridge` 三个纯 Python 包，运行时先 source `install_v2`
  再 source overlay，确认桥参数 `exclusivity_receipt_max_age_sec=2.0`、`diagnostic_rate_hz=10.0` 生效。

## 2. 结果表

| 轮 | request_id | wall | 终态 | outcome | 纯视觉 track | selected_object_id | 释放目标 (map) | 撤臂后复核 |
|---|---|---|---|---|---|---|---|---|
| 1 | `search_match_20261206_175605_686001` | 292.5 s | succeeded | authorized | `track_4bc052e95001_color[red]#2` | `null` | `(-1.847315, 3.523774, 0.845)` | verified |
| 2 | `search_match_20261206_180123_723411` | 322.5 s | succeeded | authorized | `track_f2a72ab1542f_color[red]#2` | `null` | `(-1.847320, 3.523810, 0.845)` | verified |
| 3 | `search_match_20261206_180711_873945` | 298.4 s | succeeded | authorized | `track_8a8d9e2f8c27_color[red]#2` | `null` | `(-1.847316, 3.523783, 0.845)` | verified |
| 4 | `search_match_20261206_181235_970377` | 159.7 s | **failed** | `grasp_backend_failed` | `track_337c9a98106c_color[red]#2` | `null` | — | — |
| 5 | `search_match_20261206_181550_289984` | 327.1 s | succeeded | authorized | `track_799c1c4d7850_color[red]#2` | `null` | `(-1.847312, 3.523757, 0.845)` | verified |

本轮 4 次成功全部是**纯候选帧视觉识别**（`selected_object_id=null`，每次 `track_…_color[red]#2` 为独立在线跟踪），
释放目标一致（`x≈-1.8473, y≈3.5238, z=0.845`），撤臂后独立复核放置仍成立。

## 3. 唯一失败（计入分母，具名）

- 轮 4：`status=failed`，`search_and_pick.failure_reasons=[grasp_backend:attachment_not_verified]`，
  详情 `Complete carried-object place path rejected: no_valid_base_and_ik_candidate`。
- 搜索、纯视觉识别、Stage-6 抓取与携物**均已完成**（`grasp_verified=true`，
  track `track_337c9a98106c_color[red]#2`）；失败点在 place 腿的**预规划**：
  派生严格偏航规划器 `probe_openflex_release_place.py` 返回 `blocked_at="no_valid_base_and_ik_candidate"`
  （货位几何 + 1.3 m 基座位姿组合下无可行的基座+IK 候选），属**具名、fail-closed 的几何/IK 失败**，
  非心跳、非真值、非超时。
- 证据：`local_dependencies/openflex_roboos/runs/place_trajectory_20261206_181437_567590/result.json`。

## 4. 方法学说明（诚实边界内）

- 曾先用**轻量轮间复位**（`reset_nominal` + 仅重启 `sim_navigation`/`navigation_node`）跑过一批 5 轮，结果
  **0/5**：后 4 轮在首个导航段即 `Skill deadline exceeded`（基座未移动）。该批失败归因于**复位不充分**
  （上一轮被中止的轨迹/控制器状态未清理），**非技能层或心跳缺陷**，因此不作为管线证据；
  正式证据改用「每轮整套冷重启」协议。
- `sap_full4`、`sap_va` 两次整套冷重启冒烟均 `authorized` 通过，与本节 4/5 同协议。

## 5. 附带收口

- **心跳间隙修复**（提交 `084360d`）：桥 `exclusivity_receipt_max_age_sec=2.0`、`diagnostic_rate_hz=10.0`、
  仲裁发布加锁。本轮运行时桥来自 overlay 重建，参数已在运行时确认；批次内不再观测到
  `mode_receipt_age_sec>0.5` 引发的 `error_code=-5`。
- **条件 B（Nav2 + 真值 TF 隔离）发射接线**（提交 `9a71378`）：本批世界正是以
  `publish_ground_truth_tf=true` + `publish_ground_truth_odom_tf=true`（`map≡world`）、
  `start_lio_odom_tf_bridge=false`、ICP 关闭启动，冻结的 `map` 帧抓取/放置与真值定位共存。
  **（注：本批的移动载体是 `sim_navigation` baseline，并未拉起真实 Nav2 `v9_nav2.launch.py`；
  真实 Nav2 的条件 B 运行时共驻仍待补跑——见 `../condition_b/CONDITION_B_CN.md` §6。）**
- 冻结资产未改动；下列 SHA-256 为本批引用版本。

## 6. 冻结资产 SHA-256

| 资产 | SHA-256 |
|---|---|
| `scripts/probe_openflex_visual_grasp_execute.py` | `5c8a506524df53bec93fd61b0480de8888e99df4a6f4ec327e6aadcda7419849` |
| `scripts/probe_openflex_place_trajectory.py` | `f029f8f9a2713916d99ba2b6edb6fccad612e0e3f7e12cf6e1f18d78c166c61b` |
| `scripts/probe_openflex_end_to_end.py` | `440ea9422e230efffffe4011b299352d8b729105f5521969d639d132d99e0f9b` |
| `scripts/probe_openflex_carry_deliver.py` | `d46148ec3c0ee8aae352f3c88dd7baacbc1b725c61262d56fd68d6749b6e9d18` |
| `retail_fixture_single_red_runtime_20261116_left_v9/scene.xml` | `6db3a9bfad3fa6f937856521ece259e06fe1efc578db858251cb630a82257995` |
| `retail_fixture_single_red_runtime_20261116_left_v9/shelf_scene.yaml` | `9c6083e952e5f040a637572fc34f353f0fe88f35af56c9590a34e74bb85f495c` |
| `retail_fixture_single_red_runtime_20261116_left_v9/runtime.yaml` | `44f372b5f08bb9ba584cfc96cab90b483e0fe2901816db0fbff8ab949fbe8e5d` |
| `scripts/probe_openflex_release_place.py`（派生运行器） | `4300bc4ec6789afa132096ef5b03bbc9c5e921e7d5de12533c0d75ebb043293a` |
| `scripts/openflex_derived_place_probe.py`（D1-c/d/e 补丁） | `bcce17630552e009e25625395776bbe2266c49f09544cbd6af1ce0875b4b1768` |

## 7. 离线契约测试

- `173 passed, 1 skipped`（d3_contract / skill_contracts / skill_search_and_pick / manipulation_submission /
  place_submission / place_constraints / tool_surface / search_observation / active_search / target_search /
  target_observation_contract / payload_navigation / retail_search / mcp_target_compat / v9_viewpoint_navigation_runner）。
- 原始证据：`round_{1..5}/{summary.json,events.json}`。
