# 阶段 7 携物导航与交付 —— 结果（7a：携物导航与到达，7b：预放置/释放/撤臂）

> 仅仿真（MuJoCo v9 冻结场景），`physical_verification=false`。
> 本文件记录阶段 7 的**全部**执行批次（含失败），失败与超时计为分母，不删除。
> 阶段 7 按用户确认拆成 **7a（携物导航与到达）** 与 **7b（预放置/释放/独立释放验证）** 两段，
> 各自独立报告。当前 7a 已完成（见下）；7b 见后文（待补/或已补，见对应小节）。

## 0. 范围与诚实标注

- 复用阶段 6 已验证的**执行抓取 + 独立附着验证**（`independent_grasp_verified=true`），
  **不重复**阶段 3 的定位/建图主张，也**不重复**阶段 6 的抓取验证。
- 携物导航使用**冻结 E1 栈 + 导航基线**：`mujoco_core`（RGB-D + 地面真值 `map` TF）+
  `mujoco_moveit`（仅 `move_group`）+ `velocity_arbiter` + 确定性
  `sim_navigation_baseline_not_nav2`（一个 `/navigate_to_pose` 动作服务端）。
  该基线是**比例控制、无碰撞规避的确定性基线，明确不是 Nav2**；正式 v9 Nav2 主张仍属阶段 3。
  因此本阶段的“导航”证据只能标注为“确定性携物导航基线”，不得宣称 Nav2 携物成功。
- 控制权：`velocity_arbiter` 是 `/thesis/control_mode` 的**唯一发布者**。探针不再直接发布该话题，
  而是通过 `/thesis/set_control_mode` 服务请求 `MOVEIT`/`NAV2`/`PLACE`，并以桥接节点的独立诊断
  字段（`control_ack.arm_control_valid` 等）证明控制权被接受。
- 判据 6（不读商品真值坐标决定交付路径）：携物路径仅由**已知地图**的抓取就地位姿与**已知交付语义目标**
  `(-1.30, 3.60, π)` 生成；`thesis_item_01` / `mujoco_object_id` 等商品身份只出现在分离的
  `evaluation` 小节，感知/规划/导航请求均不携带商品身份或真值坐标。

## 1. 环境与冻结资产（未修改）

- 场景：`local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml`
  （`shelf_scene_sha256 = 9c6083e952e5f040…`，见各 `result.json`）。
- 冻结配置：`runtime.yaml`（交付几何、`environment_body_names`、交付位姿等）**未修改**。
- 冻结 `mujoco.yaml` 中 `inactive_arm_park_positions=[-2.8,-1.2,0.4,1.2,0,0,0]` **未修改**。
  阶段 7 需要更收拢的左臂停放位（见 §3 根因一）。为了不改冻结资产，
  由 `scripts/stage7_bridge_params.py` 在**运行目录**生成一份“冻结 `runtime.yaml` 的完整拷贝 + 单一覆盖键”
  的桥接参数文件，作为 `mujoco_core.launch.py` 的 `experiment_config` 传入
  （启动顺序为 `mujoco.yaml` → `experiment_config` → 显式 launch 参数覆盖）。

## 2. 控制权与流程契约

`scripts/run_openflex_carry_deliver.sh` 启动：v9 MuJoCo 桥接（RGB-D、地面真值 `map` TF）、
单 `move_group`、`velocity_arbiter`（`require_physical_affordance=false`、`use_sim_time=true`）、
`sim_navigation_baseline_not_nav2`（`output_topic=/thesis/nav_cmd_vel`、线速度上限 0.20 m/s）。

`scripts/probe_openflex_carry_deliver.py`（继承阶段 6 探针，`mode_publisher=None`）：

1. 请求并等待 `MOVEIT`（需 `confirmed_stopped`，见 `velocity_arbiter` 规则），复用阶段 6 抓取；
2. 抓取后请求 `NAV2`，按**已知地图**目标位姿逐点执行 `/navigate_to_pose`；
3. 每个航点后读取独立诊断 `safety_stop` 与独立 `GraspStatus`，任一异常即停稳并记录；
4. 到达后重新验证“持物 + 控制权限 + 到达误差 + 停稳”，请求 `HOLD`，全程对照判据 6。

## 3. 两处根因修复（均有前序失败批次佐证）

**根因一：左臂冻结停放位横向伸出 ~0.53 m，在交付台终段擦到 `thesis_delivery_table`。**
证据：`20261203_exec_carry_run1`（安全停：`thesis_delivery_table`–`openarmx_left_link4`，`dist=-9e-05`，到达误差 0.574 m）。
修复：离线在冻结 v9 模型上搜索更收拢、无自碰撞、关节留 ≥0.15 rad 余量的左臂停放位
`[-0.726, -3.121, -1.420, 0.150, 0, 0, 0]`：横向上限由 `0.529 m` 收到 `0.224 m`，
左臂保持在 0.59–1.12 m（高于地面、约在交付台上表面高度且横向让开台沿与近侧台腿）。

**根因二：在交付台位姿 `(-1.3, 3.60)` 原地转向 `π/2→π` 时，底盘的斜对角线擦到店面墙 `wall_top`（`y=4.0`）。**
证据：`20261203_exec_carry_run2_tuck`（安全停：`wall_top`–`base_link`，`dist=-4e-05`，到达误差 0.574→0.018 m 但 yaw 0.944 rad）。
修复：把“转向 `π`”提前到 `y=2.70`（远离交付台与墙、且高于货架顶 `y=2.11`），
随后以 `yaw=π` 纯 +y 平移到 `(-1.3, 3.60)`。离线在冻结模型上以 60 采样/段确认
底盘与左臂对墙/货架/交付台全程无接触。

## 4. 结果与分母（全部执行批次）

| 批次 | 阶段 | 结果 | 关键证据 |
| --- | --- | --- | --- |
| `plan_test_094506` | 7a | 仅规划（未执行） | 4 段抓取规划全 `ok`、检测 `authorized`、栈自检通过 |
| `20261203_exec_carry_run1` | 7a | **失败**：安全停 | 左臂擦交付台；到达误差 xy 0.574 m |
| `20261203_exec_carry_run2_tuck` | 7a | **失败**：安全停 | 底盘擦 `wall_top`；yaw 误差 0.944 rad |
| `20261203_exec_carry_run3_route` | 7a | **成功** | 见下 |

**7a 执行分母 = 3，成功 = 1（1/3）**；失败 2 次均停稳并如实记录（含安全停接触对与距离）。

`20261203_exec_carry_run3_route`（`result.json`）：

- `carry_success=true`，`fail_closed=false`，`failure_reasons=[]`，**无安全停**（`mujoco.log` 中 `MUJOCO_SAFETY_STOP=0`）。
- 抓取独立验证：`independent_grasp_verified=true`，`transport_safe=true`。
- 5 个航点全部 `SUCCEEDED`，每点独立 `GraspStatus` 均 `contact_detected/object_retained/verified=true`。
- 到达误差：位置 `0.0199 m`、yaw `0.0225 rad`（位姿到达门 0.06 m / 0.10 rad）。
- 控制权：`HOLD(0) → MOVEIT(5) → NAV2(1) → HOLD(0)`，均经仲裁器（`owner=nav2/moveit`，
  `arms_control`/`nav2_mode_request`/`hold_mode_request` 均 `accepted`），探针未直接发布 `/thesis/control_mode`。
- 到达后重新验证持物：`attachment_retained=true`；诊断 `control_ack.inputs_healthy=true`。

## 5. 判据对照（阶段 7）

| # | 判据 | 7a 状态 |
| --- | --- | --- |
| 1 | 验证持物状态和控制权限 | ✅ 抓取后 / 每航点 / 到达后独立 `GraspStatus` + 诊断 `control_ack` |
| 2 | 导航到已知交付台语义目标 | ✅（**确定性携物导航基线，非 Nav2**）到达 `(-1.30,3.58)`，误差 0.020 m / 0.022 rad |
| 5 | 失败时安全停止 | ✅ 两个失败批次均在安全停冻结并记录 |
| 6 | 不读商品真值坐标决定路径 | ✅ 路径仅由已知地图坐标生成；商品身份只在 `evaluation` |
| 3 | 预放置/释放/稳定/撤臂 | ⏳ 7b |
| 4 | 独立观测验证已释放且交付台状态正确 | ⏳ 7b |

## 6. 复现

```bash
# 全部执行（7a）；输出目录自定义
bash scripts/run_openflex_carry_deliver.sh <outdir> execute carry
# 仅规划自检
bash scripts/run_openflex_carry_deliver.sh <outdir> plan carry
```

隔离：`ROS_DOMAIN_ID=83`；`bash /tmp/opencode/e1_env.sh <cmd>`（source ROS + `install_v2`）。

## 7. 局限

- 携物导航为**确定性比例基线（无避障）**，不是 Nav2；正式 Nav2 携物属阶段 3/8 的范围。
- 左臂收拢位是阶段 7 引入的、经离线在冻结模型上校验的停放位；其“未修改冻结资产”通过
  运行目录叠加参数实现，冻结 `runtime.yaml`/`mujoco.yaml` 未改动。
- 尚未做随机槽位/多批次统计；单场景、单商品、单批次成功不构成统计成功率。
