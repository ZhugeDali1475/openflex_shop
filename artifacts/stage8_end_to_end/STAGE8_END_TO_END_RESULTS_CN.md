# 阶段 8 端到端已知地图闭环 —— 结果（首个端到端 happy-path 贯通）

> 仅仿真（MuJoCo v9 冻结场景），`physical_verification=false`。
> 本文件记录阶段 8 的**全部**执行批次（含失败），失败、安全停与超时全部计为分母，不删除。
> 按用户确认，阶段 8 **先打通单次端到端 happy-path**（本文件）；失败注入矩阵（随机槽位、
> 观察顺序、目标缺失、错类、遮挡、歧义、无效深度、不可达抓取、导航失败、放置失败）为后续工作。

## 0. 范围与诚实标注

- 本阶段是**已经验证过的各阶段在单进程内的背靠背集成**，不是新的方法主张：
  - 复用阶段 6 的**在线视觉抓取 + 独立附着验证**（`independent_grasp_verified`）；
  - 复用阶段 7 的**携物基线导航 + 已审计预放置/下放 + `PLACE` 实际位姿释放 + 逆序原路撤臂 +
    独立释放验证**（`object_settled_on_surface`）；
  - **不重复**阶段 3 的定位/建图主张，也**不重复**阶段 4 的 E1 统计。
- 导航体制（用户确认，与阶段 7 一致）：**冻结 E1 真值地图栈**（`mujoco_core`，RGB-D +
  地面真值 `map` TF）+ `mujoco_moveit`（仅 `move_group`）+ `velocity_arbiter` + 确定性
  `sim_navigation_baseline_not_nav2`（一个 `/navigate_to_pose` 动作服务端）。该基线是
  **比例控制、无碰撞规避的确定性基线，明确不是 Nav2**；正式 v9 Nav2 主张仍属阶段 3。
  因此本阶段的“导航”证据只能标注为“确定性导航基线”，不得宣称 Nav2 端到端成功。
- 控制权：`velocity_arbiter` 是 `/thesis/control_mode` 的**唯一发布者**。探针不直接发布该话题，
  而是经 `/thesis/set_control_mode` 服务请求 `MOVEIT`/`NAV2`/`PLACE`/`HOLD`，并以桥接节点独立诊断
  字段证明控制权被接受。
- 身份门（判据 6 的延伸）：感知结果 `selected_object_id=null`，只输出纯视觉
  `selected_perception_track_id` 与 `pose_source=image_depth_backprojection_map_frame`；
  交付释放中心由**冻结交付台几何 + 实测底盘位姿**求出，不读商品真值坐标。
  `thesis_item_01` 等 MuJoCo 身份只出现在**分离**的 `evaluation` 小节，以及在释放命令中用于把
  释放绑定到“已夹持商品”，不携带任何真值坐标。

## 1. 环境与冻结资产（未修改）

- 场景：`local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml`
  （`scene_model_sha256 = 6db3a9bfad3fa6f9…`，`shelf_scene_sha256 = 9c6083e952e5f040…`，见各 `result.json`）。
- 冻结配置：`runtime.yaml`（交付几何、`environment_body_names`、交付位姿等）**未修改**。
- 冻结 `mujoco.yaml` 中左臂停放位 **未修改**；复用阶段 7 的 `scripts/stage7_bridge_params.py`
  在**运行目录**生成“冻结 `runtime.yaml` 的完整拷贝 + 单一左臂收拢覆盖键”作为 `experiment_config` 传入
  （启动顺序 `mujoco.yaml` → `experiment_config` → 显式 launch 参数）。
- 冻结优势：阶段 6/7 探针及其源码哈希先例保持不动——本阶段**不修改**
  `probe_openflex_visual_grasp_execute.py`（阶段 6 哈希钉）、`probe_openflex_carry_deliver.py`
  （阶段 7 哈希钉）、`probe_openflex_place_trajectory.py`（规划探针）。所有新增行为都在阶段 8 子类
  `scripts/probe_openflex_end_to_end.py`（`EndToEndProbe(CarryDeliverProbe)`）内实现。

## 2. 控制权与流程契约

`scripts/run_openflex_end_to_end.sh` 启动：v9 MuJoCo 桥接（RGB-D、地面真值 `map` TF，
初始位姿 `(0, 3.6, -π/2)`）、单 `move_group`、`velocity_arbiter`
（`require_physical_affordance=false`、`use_sim_time=true`）、
`sim_navigation_baseline_not_nav2`（`output_topic=/thesis/nav_cmd_vel`，线速度上限 0.20 m/s，
位置/航向停止容差 `0.002 m / 0.003 rad`）。

`scripts/probe_openflex_end_to_end.py` 单进程顺序执行：

1. **搜索/接近**：经仲裁器请求 `NAV2`，用确定性基线两段到达冻结抓取观察位
   `(0.25, 0.60, 0)`——先在 `y=2.70`（货架通道外的转向行）以最终航向进入货架通道，再沿通道直移；
   逐航点读独立诊断 `safety_stop`，任一异常即停稳并记录；到达后校验
   `到达误差 ≤ 0.02 m / 0.03 rad` 且无安全停。
2. **唯一红候选 + 视觉抓取 + 附着验证**：复用阶段 6 在线抓取（新鲜 RGB-D、唯一授权候选、
   IK→连续路径→`plan_only=False` 执行四段运动、独立 `GraspStatus` 附着验证）。
3. **携物 + 预放置/下放 + 释放 + 撤臂 + 独立释放验证**：复用阶段 7 的确定性携物基线导航到已知交付语义目标
   `(-1.30, 3.60, π)`，再执行已逐采样审计的 `preplace`/`place` 关节轨迹，经 `FixedPlaceControl`
   在 `PLACE` 模式完成实际位姿释放，稳定 0.5 s 后以空夹爪逆序原路撤回，并由
   `PlaceStatus.verified` + 独立 `object_settled_on_surface` 验证释放。

**成功判据（探针输出 `end_to_end_success`）**：
`closed_loop.deliver_success` **且** `search_leg.unique_candidate_authorized` **且**
`search_leg.independent_grasp_verified`。不依据任何请求返回值直接宣称成功。

## 3. 阶段 8 的两处健壮性机制（不改冻结探针）

阶段 6 抓取处于机械臂可达边界（实测底盘到目标约 `0.703 m`），在线点云拟合的**毫米级抖动**会让已验证的
`side_closing_vertical` 夹爪 IK 变为 `NO_IK_SOLUTION`，并退化到会**推倒载荷**的
`approach_geometric` 拟合姿态回退。阶段 8 在不改冻结探针的前提下加入两处有界、全程记录的健壮性机制：

**机制一：排除退化回退 + 有界微调重观测。**
- 在本探针进程内把阶段 6 的 `GRASP_ORIENTATION_CONVENTIONS` 过滤掉 `approach_geometric`，使“无可达夹爪”
  表现为**干净的无运动脱靶**，而不是推倒商品的退化运动。
- 干净脱靶时，在几毫米级底盘偏移（`(0,0),(0,0.005),(0,-0.005),(0.005,0),(-0.005,0),(0.003,0.003)`）
  上重采新鲜帧并重试，逐次记录 `grasp_attempts`；一旦 `independent_grasp_verified` 或已附着即停止。

**机制二：前向放置计划的有界干跑重试。**
- 前向放置探针是**仅规划**（`trajectory_execution: false`，随动手持载荷装在每次请求的 `start_state`，
  不应用场景、不执行），因此规划类拒绝可安全重试，最多 `4` 次，逐次记录 `place_planning_attempts`。
- 只重试前向 `preplace`/`place` 的计划类阻塞（`preplace_planning`、`place_planning`、
  `preplace_collision_audit`、`place_collision_audit`、`no_valid_base_and_ik_candidate`）；
  其余阻塞立即停止。

## 4. 结果与分母（全部执行批次）

探针源码哈希随迭代演进（见各 `result.json` 的 `probe_source_sha256` 前 12 位）；
**最终提交版本 = `440ea9422e23…`**，复现 §6 与该版一致。

### 4a. 执行分母

| 批次 | 探针哈希 | 结果 | 关键证据 |
| --- | --- | --- | --- |
| `20261203_exec_run1` | `3c8aa6cf…` | 失败：放置计划被拒 | `place_plan_rejected:preplace_planning` |
| `20261203_exec_run2` | `d7e315f2…` | 失败：抓取未成功 | `upstream_carry_not_successful`（退化回退推倒载荷） |
| `20261203_exec_run3` | `cc3c84c4…` | 失败：抓取未成功 | 同上 |
| `20261203_exec_run4` | `cc3c84c4…` | 失败：抓取未成功 | 同上 |
| `20261203_exec_run5` | `75d5bfb8…` | 失败：释放独立验证未过 | 载荷在桌上**倾倒**（静置中心 z=0.796，躺倒） |
| `20261203_exec_run6` | `75d5bfb8…` | 失败：释放独立验证未过 | 同上（z=0.796） |
| `20261203_exec_run7` | `a4926245…` | 失败：放置计划被拒 | `preplace_collision_audit`（窄重试，未覆盖审计类） |
| `20261203_exec_run8` | `a4926245…` | 失败：preplace 执行安全停 | `right_link4`×`thesis_delivery_top` 微擦（穿透 `-1.0e-5 m`） |
| `20261203_exec_run9` | `a4926245…` | 失败：撤臂逆序执行失败 | GIL 停顿 0.8 s 令 0.5 s 控制权心跳过期，MoveIt `-5` |
| `20261203_exec_run10` | `440ea942…` | 失败：preplace 执行安全停 | `right_link4`×`thesis_delivery_top` 微擦（穿透 `-4.3e-7 m`） |
| **`20261203_exec_run11`** | `440ea942…` | **成功** | 见 §4b |
| **`20261203_exec_run12`** | `440ea942…` | **成功** | 见 §4b |
| `20261203_exec_run13` | `440ea942…` | 失败：放置计划被拒 | 4 次干跑后 `preplace_planning`（重试已用尽） |
| `20261203_exec_run14` | `440ea942…` | 失败：preplace 执行安全停 | `right_link4`×`thesis_delivery_top` 微擦（穿透 `-3.3e-7 m`） |
| `20261203_exec_run15` | `440ea942…` | 失败：释放独立验证未过 | 载荷倾倒（静置中心 z=0.796） |

另有两次**仅规划**自检（不计执行分母）：`sweep_x0.30_y0.60`、`sweep_x0.28_y0.60`。

**执行分母 = 15，成功 = 2（2/15）**。全部 13 次失败均 `fail_closed=true`、具名阶段、守停/冻结，
**如实计入，不删除**。

### 4b. 成功样本逐项（`20261203_exec_run11` / `20261203_exec_run12`）

两例均：`end_to_end_success=true`、`fail_closed=false`、`failure_reasons=[]`、
`physical_verification=false`、`object_memory_used=false`、**零安全停**
（`mujoco.log` 中 `MUJOCO_SAFETY_STOP=0`、`MUJOCO_SAFETY_AUDIT violation=false`、无控制权心跳超期）。

- **接近**：`NAV2` 被接受；航点 `(0.25,2.70,0)`、`(0.25,0.60,0)` 全部 `SUCCEEDED`；
  到达 `[0.250005, 0.601967, -0.002414]`（run11）/`[0.250004, 0.601971, -0.002275]`（run12），
  误差 run11 `0.00197 m / 0.00241 rad`、run12 `0.00197 m / 0.00227 rad`（门 0.02 m / 0.03 rad）；零安全停。
- **感知（纯视觉，无身份）**：`outcome=authorized`、`reason=target_visible`、
  `selected_object_id=null`、`selected_perception_track_id=track_…_color[red]#1`、
  `depth_valid_fraction≈0.837`、`pose_source=image_depth_backprojection_map_frame`；
  `unique_candidate_authorized=true`。
- **抓取 + 独立附着**：run11 首次尝试（偏移 `(0,0)`）即选中 `geometric_grasp_0` /
  `side_closing_vertical` 且 `independent_grasp_verified=true`；
  run12 首次 `no_candidate_with_reachable_ik`（干净脱靶），经**机制一**在偏移 `(0, 0.005)` 重观测后
  选中同款夹爪并 `independent_grasp_verified=true`。
- **携物**：`carry_success=true`，到达误差 run11 `0.00199 m / 0.00220 rad`、
  run12 `0.00199 m / 0.00226 rad`。
- **放置计划**（仅规划，一次成功）：`release_center_map=(-1.8525, 3.5991, 0.860)`，
  `preplace`+`place` 两段均 `trajectory_samples_valid && mujoco_environment_samples_valid`；
  `place_planning_attempts=1`（`blocked_at=null`）。
- **阶段执行**：run11 `preplace`（78 点，7.70 s）、`place`（430 点，42.81 s）；
  run12 `preplace`（275 点，27.33 s）、`place`（554 点，55.25 s）；两路控制器均 `status=4, error_code=0`。
- **释放**：`PLACE(4)` 被接受；`PlaceStatus{target_reached, released, verified=true, failure_code=0}`，
  `detail="MuJoCo actual-pose release: open gripper, detached box, table contact and 0.5s settled"`。
- **撤臂**：`MOVEIT(5)` 被接受；`reverse:place`、`reverse:preplace` 两段均 `ok`。
- **独立释放验证**：静置质心 run11 `(-1.8690, 3.5960, 0.8460)`、run12 `(-1.8545, 3.5993, 0.8460)`，
  **竖直**（`tilt=0.0°`）、线/角速度 `~1e-14`；`delivery_support_contact=true`、
  `delivery_support_destination_id=sim_delivery_top_left`、`attached_arm=None`、`gripper_open=true`；
  `object_settled_on_surface(...)=true`（台面上表面中心 `(-2.4,3.6,0.745)`、半尺寸 `(0.6,0.4)`）。
- **控制权序列**：run11 `HOLD(0)→NAV2(1)→MOVEIT(5)→NAV2(1)→HOLD(0)→MOVEIT(5)→PLACE(4)→MOVEIT(5)→HOLD(0)`；
  run12 在抓取前多一次 `NAV2(1)`（机制一底盘微调）；全部经仲裁器、`inputs_healthy=true`，探针未直接发布
  `/thesis/control_mode`。

### 4c. 失败归因（全部计入）

| 归因 | 次数 | 批次 |
| --- | --- | --- |
| 抓取：退化回退推倒载荷（阶段 8 机制一引入前） | 3 | run2–4 |
| 放置计划被拒（规划随机性 / 审计拒绝；干跑重试耗尽后停止） | 3 | run1、run7、run13 |
| preplace 执行安全停：`right_link4`×`thesis_delivery_top` **微擦**（穿透 ≤1.0e-5 m，执行偏差） | 3 | run8、run10、run14 |
| 撤臂逆序执行失败：桥接进程 **GIL 停顿 ~0.8 s** 令 0.5 s 控制权心跳过期（主机时序，非物理） | 1 | run9 |
| 释放独立验证未过：载荷在交付台**倾倒**（静置中心 z 由 0.846 落到 0.796） | 3 | run5、run6、run15 |

- 抓取类失败集中在**机制一引入之前**；机制一引入后（run5 起）抓取在成功样本中稳定 `side_closing_vertical`
  且 `independent_grasp_verified=true`。
- preplace 微擦是**执行偏差**（规划自检通过，实测 `right_link4` 在 preplace 运动中以微米级穿透擦到台面）
  导致的**终端安全停**（仿真冻结至复位），属冻结交付几何的临界间隙，非随机工具缺陷。
- 撤臂类失败是桥接进程自身 GIL 停顿（`gil_heartbeat_steady_max=0.796 s`）令控制权心跳过期（主机时序），
  与物理/规划无关。
- 倾倒类失败：释放瞬间桥接 `PlaceStatus.verified=true` 且即时位姿竖直（run9 测得撤臂前 `tilt=0.0°`），
  载荷在撤臂过程后落到躺倒位姿；属交付台近台沿放置的临界静稳，需在失败注入矩阵中专项复现与归因。

## 5. 判据对照（阶段 8）

| # | 判据 | 状态 |
| --- | --- | --- |
| 1 | 定位质量门 + 多视点搜索/接近 | ✅ 冻结 E1 真值 `map` TF；确定性基线两段到达冻结观察位，误差 ≤0.002 m / 0.003 rad，零安全停 |
| 2 | 红色商品唯一确认（纯视觉、无身份） | ✅ `outcome=authorized`、`selected_object_id=null`、唯一候选 + 深度/位姿来自 live 帧 |
| 3 | 视觉抓取 + 独立附着验证 | ✅ `side_closing_vertical`，`independent_grasp_verified=true`（run12 经有界微调重观测） |
| 4 | 携物导航到已知交付台 | ✅ `carry_success=true`，到达误差 ~0.002 m / 0.002 rad（**确定性携物基线，非 Nav2**） |
| 5 | 放置 + 释放 + 稳定 + 撤臂 | ✅ 已审计 `preplace`+`place` → `PLACE` 实际位姿释放 → 稳定 0.5 s → 空夹爪逆序原路撤臂 |
| 6 | 独立观测验证已释放且交付台状态正确 | ✅ `PlaceStatus.verified` + 独立 `object_settled_on_surface`（接触/静置/无附着/夹爪张开） |
| 7 | 失败、超时、安全停全部停稳并计入分母 | ✅ 15 例执行全部记录；13 例失败 `fail_closed=true`、具名阶段（含安全停接触对与距离） |
| 8 | 不读商品真值坐标决定交付路径 | ✅ 携物/交付路径由已知地图目标与**冻结交付台几何**生成；身份只在分离 `evaluation` |

## 6. 复现

```bash
# 全部执行（对照提交版探针 440ea942…）；输出目录自定义
bash scripts/run_openflex_end_to_end.sh artifacts/stage8_end_to_end/<run> execute
# 仅规划自检
bash scripts/run_openflex_end_to_end.sh artifacts/stage8_end_to_end/<run> plan
```

隔离：`ROS_DOMAIN_ID=83`；`bash /tmp/opencode/e1_env.sh <cmd>`（source ROS + `install_v2`）。
运行目录保存 `result.json`、`bridge_params.yaml`、`mujoco.log`、`moveit.log`、`arbiter.log`、`nav.log`
（`*.npy` 忽略）。

## 7. 局限与下一步

- 携物/接近导航为**确定性比例基线（无避障）**，不是 Nav2；正式 Nav2 端到端属阶段 3/8 的后续范围。
- 释放与稳定由桥接节点的 **MuJoCo 实际位姿释放 + 接触稳定** 判定，**非物理验证**
  （`physical_verification=false`）。
- **每轮近乎确定性但整体随机**：由于基线停止点、在线点云拟合与 RRT 规划的亚毫米/随机抖动，
  同一冻结配置下逐轮结果不同；因此 happy-path 以**批次分母**呈现（2/15），单例成功不构成统计成功率。
- 当前主要失败源已具名归因：抓取退化回退（已由机制一消除）、放置计划随机性（已由机制二缓解）、
  preplace 台面微擦与释放后倾倒（冻结交付几何的临界间隙）、以及主机 GIL 时序抖动。
- **下一步**：按用户确认扩展**失败注入矩阵**（随机槽位、观察顺序、目标缺失、错类、遮挡、歧义、
  无效深度、不可达抓取、导航失败、放置失败），每类均计入分母并单独归因；再进入阶段 9 统计。
