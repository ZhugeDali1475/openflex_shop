# 阶段 6 结果：在线视觉目标 → 执行抓取 → 独立附着验证

- 日期：2026-12-02
- 范围：**仅数字仿真**。`trajectory_execution=true`、`robot_motion_executed=true`、
  `physical_verification=false`；**不存在物理验证**。
- 验收目标（主计划 §9 阶段 6）：**从在线视觉红色目标出发，执行一次抓取，并用独立证据验证附着。**
- 结论：**通过（仅仿真）**。静止操作位下，在线红色候选（不读任何仿真身份）经 IK → 连续路径
  → `plan_only=False` 执行，四段运动 `预抓取/pregrasp、接近/grasp、抬升/liftoff、撤出/retreat`
  全部 `ok`；闭爪后由桥接节点独立发布的 `GraspStatus` + 诊断位姿证明附着（`independent_grasp_verified=true`）。
  修复两处执行期根因后，**连续 6 次独立重跑 6/6 全链路通过**（外加 1 次规范归档运行）。

## 1. 做了什么（在线数据流）

```
在线 head RGB-D + CameraInfo + map<-optical TF
  → analyze_frame / resolve_search_target(object_id=None)   [图像派生，失败即 fail-closed]
  → observation_from_candidate(..., arm_name=right)          [TargetObservation，纯视觉身份]
  → 目标色掩膜 ∩ 候选框 ∩ 有效深度 → 反投影 → 目标点云(相机系)
  → 显式几何抓取后端 geometric_grasp_candidates             [无真值身份]
  → build_visual_grasp_plan_request                         [目标体积 + 21 货架障碍，map 帧]
  → MoveIt /apply_planning_scene + 回读 + /check_state_validity + /compute_ik
  → /move_action(plan_only=False)  执行 pregrasp → grasp → liftoff → retreat
  → /right_gripper_controller/gripper_cmd  开→闭
  → 独立 GraspStatus(/thesis/grasp_status) + /thesis_sim/diagnostic_state 验证附着
```

抓取候选来自**显式几何后端**（`visual_grasp_geometric.py`：反平行式拟合，非学习模型），
环境中无已许可的 GraspNet/AnyGrasp 权重；按主计划 §9 选择"明确的几何抓取后端"并如实标注。

## 2. 执行契约（冻结，未改）

| 项 | 值 |
|---|---|
| 操作位（静止，底盘不动） | `base_link` 在 `map` 下 `(x=0.25, y=0.60, yaw=0)` |
| MoveIt 规划组 | `right_arm_with_lift` |
| IK / TCP link | `openarmx_right_hand_tcp` |
| 抓取朝向 | 水平夹爪（见 §4）；本次选中 `side_closing_vertical` |
| 夹爪 | 开 `0.044` → 闭 `0.0` |
| 规划器远端货架间隙 | `--obstacle-margin 0.006`（仅规划侧，冻结几何未改） |
| 感知帧 | 真值 `map` TF（`publish_ground_truth_tf:=true`，同冻结 E1） |

**附着门禁**（桥接节点，读 TCP 系位置）：预筛距离 ≤ `0.13 m`；进入夹爪后
`z ∈ [-0.069, 0.016]`、`|y| ≤ 0.0428`、`|x| ≤ 0.020`。`GraspStatus.verified` 要求
`contact_detected ∧ gripper_closed ∧ 在夹爪内 ∧ 无安全停`。

## 3. 抓取中心估计器 `support_top_mid`（默认）

单视点云中该 0.16 m 高盒几乎只可见顶面（实测 75 分位 z=1.0235，中心 z 偏高达 1.015–1.022），
故质心/体积中点都不能给出抓取高度。估计器取：

- 横向 = 目标点云质心 xy；
- 竖向 = 「感知顶面（z 的 75 分位）」与「支撑面」的中点；支撑面 = 包含该 xy 的**最高冻结
  货架 AABB** 且顶面低于感知顶面（本场景取 `shelf_group_2_shelf_level_2` 顶 `z=0.86`）。

**只用冻结场景几何 + 感知点云，从不读物体真值**。校验：估计中心
`(0.94952, 0.53120, 0.94175)` 对场景标称 `(0.9475, 0.53, 0.943)`，误差
**`(2.0, 1.2, 1.3) mm`**。

## 4. 执行期根因与修复（两处，均为探针侧，冻结几何未改）

### 4.1 张开手在预抓取途中扫走目标（已修）
目标体**故意不是规划障碍**（夹爪必须骑跨它），但这也让自由规划器把张开的手从目标中穿过，
把盒子从货架上撞落（实测位移约 0.12 m，闭爪落空）。修复：**仅预抓取阶段**在感知目标体积上
临时加一个膨胀 `0.02 m` 的排斥体积（`target_exclusion`），迫使接近路径绕开目标；进入对准后的
最后接近前移除，使夹爪仍可骑跨目标。修复后闭爪附着 **6/6**。

### 4.2 抬升时夹持物擦到支撑货架触发安全停（已修）
`oracle_side_up`/`side_closing_vertical` 都是**水平接近**，直接把刚夹起的盒子沿同高度撤向
`pregrasp` 会使其底面在货架面上拖行，`forbidden_payload_contact`（被夹物 vs 环境，`dist≤0`）
判为 `MUJOCO_SAFETY_STOP`，冻结仿真、撤出自 `-4`（CONTROL_FAILED）失败，`transport_safe`/
`verified` 随之转假（虽仍附着）。修复：闭爪后先**纯竖直抬升**（把 `lift_joint` 增加 `0.05 m`，
其余关节不变 → TCP 纯竖直上移）再横向撤出，且撤出目标用**抬高的 pregrasp**
（`pregrasp+(0,0,0.05)`）；两次重跑前分别 3/6、修复后 **6/6**，零安全停。

## 5. 结果

### 5.1 规范归档运行 `20261202_215218_exec`

| 项 | 值 |
|---|---|
| 检测 | `authorized` / `红色` / `color[red]#1` / `track_9b2a0368cbc0_color[red]#1` |
| `selected_object_id` | `null`（`mujoco_object_id_used=false`，`identity_source=visual_frame_candidate`） |
| 目标点数 | 381 |
| 估计抓取中心(map) | `(0.94952, 0.53120, 0.94175)` |
| 命令抓取位姿(map) | 位置 `(0.94952, 0.53120, 0.94175)`，四元数 `(0.70505, -0.05394, 0.70505, 0.05394)` |
| 实到位姿(map) | 位置 `(0.95164, 0.52557, 0.94664)` → 误差 `(2.1, -5.6, 4.9) mm`，`‖·‖=7.8 mm` |
| 抬升/撤出目标(map) | `pregrasp=(0.83092, 0.54946, 0.94175)`；`retreat=(0.83092, 0.54946, 0.99175)` |
| 场景回读 | 21 个货架障碍，回读一致 |
| 阶段 | pregrasp `ok`(507 点) → grasp `ok`(93) → liftoff `ok`(38) → retreat `ok`(93) |
| `arm_control_valid` | `true`（`mode=MOVEIT`，`actual_twist=(0,0,0)`） |
| 闭爪后 `GraspStatus` | `contact_detected/gripper_closed/object_retained/transport_safe/verified=true`，`failure_code=0` |
| 抬升后 / 撤出后 | 同上，均 `transport_safe=true`、`verified=true` |
| TCP 系物体位置 | `(-0.0056, -0.0038, -0.0049)`（`|x|=0.0056≤0.020`、`|y|=0.0038≤0.0428`、`z=-0.0049∈[-0.069,0.016]`） |

**独立附着证据（评测段，与感知分离）**：`evaluation.mujoco_object_id=thesis_item_01`、
`independent_grasp_verified=true`、`diagnostic_attached_arm=right`、证据 `source=
mujoco_diagnostic_only_NOT_PHYSICAL`；`object_pose=(0.82877, 0.55511, 0.98092)`（z>0.20）、
`hand_pose=(0.83306, 0.55075, 0.98657)`、`attachment_transform.translation_m=
(-0.00556, -0.00376, -0.00493)`、`independently_measured=true`。桥接日志：
`simulated grasp attached thesis_item_01 to right TCP ... (object in TCP frame (...))`。

**真值隔离审计**：`perception` 载荷与纯视觉结果**不含** `object_id` / `mujoco_object_id` /
`ground_truth` / `thesis_item` / `object_nominal`；`object_memory_used=false`、
`oracle_input=false`、`physical_verification=false`。仿真身份只出现在 `evaluation` 段。

### 5.2 可靠性重跑（修复后，6/6）

对同一操作位连续 6 次独立 `execute`：

| 运行 | 选中朝向 | 四段全 `ok` | 安全停 | `independent_grasp_verified` |
|---|---|---|---|---|
| `..._214010_exec_mr1` | `side_closing_vertical` | 是 | 无 | `true` |
| `..._214208_exec_mr2` | `side_closing_vertical` | 是 | 无 | `true` |
| `..._214407_exec_mr3` | `side_closing_vertical` | 是 | 无 | `true` |
| `..._214604_exec_mr4` | `side_closing_vertical` | 是 | 无 | `true` |
| `..._214803_exec_mr5` | `side_closing_vertical` | 是 | 无 | `true` |
| `..._215004_exec_mr6` | `side_closing_vertical` | 是 | 无 | `true` |

6/6 抬升后与撤出后均 `transport_safe=true`、`verified=true`；实到位姿与命令位姿误差
`2.4–9.6 mm`。**失败计入分母**：无失败，故记为 6/6（另有规范运行 1/1，合计 7/7）。

## 6. 必须随结果报告的限制

1. **全部为数字仿真**：`physical_verification=false`，不宣称物理抓取/搬运成功；附着证据
   明确标注 `mujoco_diagnostic_only_NOT_PHYSICAL`。
2. **帧一致性 caveat**：本探针与冻结 E1 一样使用**真值 `map` TF**
   （`map→odom=(0,0,0.17)`）；阶段 3 在线搜索用 **LIO/ICP 定位** 的 `map`，两者 z 上相差约
   `0.17 m`，**不可混用**。本探针内部（观测、目标体积、货架障碍、IK）**统一在真值 `map` 内**，自洽。
3. **候选不是学习模型**：显式几何后端，不代表 GraspNet/AnyGrasp 能力。
4. **站姿非导航结果**：阶段 3 已证明 Nav2 可达，本阶段刻意**静止**（底盘不动）以隔离执行与
   附着验证；操作位 `(0.25, 0.60)` 由可达性+可见性扫描选定，**不含 Nav2 到点**。
5. **朝向约定**：本次选中 `side_closing_vertical`，与 `oracle_side_up` **相差绕接近轴 180° 的
   滚转**，同为水平夹爪帧（桥接 `attach_geometry` 的开口轴在 TCP +y），二者物理等价；
   早期运行选中 `oracle_side_up`，均通过同一附着门禁。
6. **单场景单色**：冻结 v9 单红场景、单操作位；非正式批次。

## 7. 开发迭代与失败记录（如实保留）

| 运行 | 朝向 | 结果 | 归因 |
|---|---|---|---|
| `200756_exec1` | `side_closing_horizontal` | 未附着 | 夹爪轴错误（竖直夹爪无法骑跨 0.16 m 盒） |
| `201759_exec2` / `202102_exec3` | `side_closing_horizontal` | 未附着 + 安全停 | 同上 + 手擦货架 |
| `202820_exec4` | `side_closing_horizontal` | 未附着 | 同上 |
| `211327_exec` | `oracle_side_up` | **首次全通过** | 改水平夹爪后成功 |
| `211447_exec` | `oracle_side_up` | 未附着 | 张开手扫走目标（§4.1） |
| `211801/211906/212002/212059_exec_mr*` | `oracle_side_up` | 1/4 通过 | 同上 + 抬升擦货架（§4.2） |
| `212417/212610/212804_exec_mr*` | `side_closing_vertical` | 0/3 通过（6/6 附着） | 抬升擦货架安全停（§4.2） |
| `213001/213153/213346_exec_mr*` | `side_closing_vertical` | 3/3 通过 | 排除体积已使附着 6/6；撤出仍偶发 |
| `214010…215004_exec_mr*` | `side_closing_vertical` | **6/6 通过** | 竖直抬升修复后 |

另有大量 `_plan/_dryrun/_survey/_sweep/_reach/_fine/_ovl/_cloud` 目录为姿态/估计器/可达性
选型诊断，非执行批次，原样保留以避免删改证据。

## 8. 复现与版本

运行命令：

```bash
bash scripts/run_openflex_visual_grasp_execute.sh \
  artifacts/stage6_visual_grasp_execute/<timestamp>_exec execute
# 仅规划（安全预演）：把 execute 换成 plan；朝向/可达性调查：换成 survey
```

| 资产 | sha256（前 16） |
|---|---|
| `scene.xml` | `6db3a9bfad3fa6f9` |
| `runtime.yaml` | `44f372b5f08bb9ba` |
| `shelf_scene.yaml` | `9c6083e952e5f040` |
| `probe_openflex_visual_grasp_execute.py` | `5c8a506524df53be` |
| `run_openflex_visual_grasp_execute.sh` | `3c3d55b8796e23d9` |
| `contact_audit.py`（未改，安全语义） | `e66da559083b13b0` |
| `mujoco_moveit.launch.py`（canonical） | 见仓库 |
| git 修订 | `8e09b9d`（父提交） |

## 9. 归档

- 规范运行：`artifacts/stage6_visual_grasp_execute/20261202_215218_exec/result.json`。
- 可靠性重跑：`artifacts/stage6_visual_grasp_execute/20261202_214*_exec_mr*/`、
  `.../20261202_215004_exec_mr6/`。
- 每次运行含 `result.json`、`mujoco.log`、`moveit.log`（日志被 `.gitignore` 的 `*.log` 排除，
  仅工作树保留）；`*.npy`（目标/场景点云诊断）本地保留、不入库。
- 场景 XML 与冻结几何未修改；桥接 `contact_audit.py` 安全语义未修改。
