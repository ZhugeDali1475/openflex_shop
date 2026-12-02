# 阶段 5 结果：在线视觉目标 → 只规划（plan-only）抓取请求

- 日期：2026-12-02
- 范围：**仅规划、仅仿真**。`trajectory_execution=false`、`robot_motion_executed=false`、
  `grasp_execution_authorized=false`、`physical_verification=false`。
- 验收目标（主计划 §9 阶段 5）：**红色视觉候选可以独立生成不含商品真值身份的 MoveIt 规划请求。**
- 结论：**通过**。在线红色候选在冻结 v9 单红场景上被授权，独立生成不含任何仿真身份
  （`object_id`/`mujoco_object_id`/`ground_truth`）的 MoveIt 规划请求，并成功装入真实 MoveIt
  规划场景（目标碰撞体 + 21 个货架障碍）与实测机器人状态，场景回读一致、实测状态有效。

## 1. 做了什么（数据流）

```
在线 head RGB-D + CameraInfo + map<-optical TF
  → analyze_frame / resolve_search_target(object_id=None)   [图像派生，失败即 fail-closed]
  → observation_from_candidate(..., arm_name=right)          [TargetObservation，视觉身份]
  → 目标色掩膜 ∩ 候选框 ∩ 有效深度 → 反投影 → 目标点云(相机系)
  → 视觉点云输入 VisualGraspPointCloudInput
  → 显式几何抓取后端 geometric_grasp_candidates             [3 个候选，无真值身份]
  → build_visual_grasp_plan_request                         [目标体积 + 静态货架，map 帧]
  → build_moveit_plan                                       [plan_only=true, 无 trajectory_execution]
  → /apply_planning_scene + /get_planning_scene 回读 + /check_state_validity
```

抓取候选来源是**显式几何后端**（`visual_grasp_geometric.py`：对分割后的目标点云做
反平行式拟合，逼近轴为相机视线、闭合轴为垂直平面内最小延展方向），**不是**学习模型；
环境中无已许可的 GraspNet/AnyGrasp 权重，故按主计划 §9「GraspNet 或明确的几何抓取后端」
选择后者，并如实标注。

## 2. 运行方式

`scripts/run_openflex_visual_grasp_online.sh`：

- 只启动阶段 5 所需的最小链路：
  - v9 MuJoCo 桥（`mujoco_core.launch.py`，冻结单红场景 + `runtime.yaml`）：
    **打开 RGB-D，打开 `map` 真值 TF**（`publish_ground_truth_tf:=true`、
    `publish_ground_truth_odom_tf:=true`），底盘直接生成在已知红色可见观察位
    `shelf_view_thesis_shelf_00`（`(-0.0525, 0.77, 0.0)`），**不启动 Nav2/FAST-LIO/ICP**；
  - 单个 **只规划** `move_group`（`sim_moveit.launch.py`；无控制器、无执行器）。
- 运行 `scripts/probe_openflex_visual_grasp_online.py`。若在线帧未授权唯一红目标，**立即
  fail-closed**，记录原因且**不生成任何抓取请求**。

## 3. 结果（两次独立运行，逐字段一致）

| 项 | 运行 1 | 运行 2 |
|---|---|---|
| 检测结果 | `authorized` / `color[red]#2` / 置信度 0.99 | 同 |
| 视觉跟踪 ID | `track_ff4c853417d0_color[red]#2` | 同 |
| 目标点云点数 | 673 | 673 |
| 几何候选数 | 3 | 3 |
| 场景对象数（1 目标 + 21 货架） | 22 | 22 |
| 场景回读一致 | 是 | 是 |
| 实测状态有效 `state_valid` | 是 | 是 |
| 目标 AABB（map） | `[1.0053, 0.4991, 0.9444]` | 同 |
| 观测目标位置（map） | `[0.9128, 0.5343, 0.9549]` | 同 |

- `planning_request` 载荷经检查**不含** `object_id` / `mujoco_object_id` / `ground_truth` /
  `thesis_item`；`object_memory_used=false`、`oracle_input=false`。
- 目标 AABB 中心 `≈ (1.005, 0.499, 0.944)`，与场景红盒标称 `(0.9475, 0.53, 0.943)` 及
  在线观测位置 `(0.913, 0.534, 0.955)` 一致。
- 感知/评估证据分离：`perception` 记录规划请求，`evaluation.mujoco_object_id=null`、
  `physical_verification=false`。

## 4. 必须随结果报告的限制

1. **动机与身份边界**：规划请求只由在线图像候选与几何拟合产生，全程不读 `ObjectMemory`、
   不使用仿真物体身份；Oracle 未参与。
2. **候选不是学习模型**：抓取候选来自显式几何后端，**不代表** GraspNet/AnyGrasp 能力；
   候选**未做 IK 可达性/连续路径/附着间隙检查**（记录在 `remaining_requirements`）。
3. **帧一致性 caveat**：本探针与冻结 E1 实验一样使用**真值 `map` TF**
   （实测 `map→odom = (0, 0, 0.17)`，`map→base_link = (-0.0525, 0.77, 0.17)`）。
   阶段 3 在线搜索使用 **LIO/ICP 定位** 的 `map`，两者在 z 上相差约 **0.17 m**
   （阶段 3 观测红盒 `map` z≈0.786，本探针 z≈0.955，差值≈0.17）。因此**真值 `map` 与定位
   `map` 不可混用**；本探针内部（目标观测、目标体积、货架障碍）**统一在真值 `map` 内**，自洽。
4. **全部为数字仿真**：不计物理验证，也不宣称抓取/搬运成功。

## 5. 版本与可复现性

| 资产 | sha256（前 16） |
|---|---|
| `scene.xml` | `6db3a9bfad3fa6f9` |
| `runtime.yaml` | `44f372b5f08bb9ba` |
| `shelf_scene.yaml` | `9c6083e952e5f040` |
| `probe_openflex_visual_grasp_online.py` | `ab62ddc914bca745` |
| `visual_grasp_geometric.py` | `c02dc5385334959d` |
| `sim_moveit.launch.py` | `932dc43c89c732d1` |
| 冻结 E1 manifest（交叉引用） | `291c2d8b66843726` |
| git 修订 | `9410e3d` |

## 6. 归档

- 原始结果：`artifacts/stage5_visual_grasp_online/<timestamp>/result.json`
  （`20261202_193156`、`20261202_193338_run2`）。
- 离线基础件与测试（`scripts/tests/test_visual_grasp_geometric.py`、
  `test_openflex_visual_grasp_v9_integration.py`、`test_openflex_v9_shelf_scene_generator.py`）
  全部通过；冻结几何 → 视觉抓取货架场景生成器见 `scripts/generate_openflex_v9_shelf_scene.py`。
- 运行日志（`mujoco.log`/`moveit.log`）被 `.gitignore` 的 `*.log` 排除，仅工作树保留。
