# OpenFleX 商超机器人毕业设计总任务计划书

版本：v2.0（2026-11-27）
文档性质：当前唯一执行顺序和验收门禁
适用场景：MuJoCo v9 双组货架、双交付台场景

本文件已将此前分散在以下文件中的执行计划、阶段审计结论、契约状态和验收门禁整理为一份任务计划书：

- `archive/docs/EXPLORATORY_SEARCH_PICK_DELIVERY_PLAN_CN.md`
- `archive/docs/EXPLORATORY_SEARCH_PICK_DELIVERY_PHASE_A_AUDIT_CN.md`
- `MUJOCO_MAPPING_FIRST_STEP_GUIDE_CN.md`

前两份文件是只读历史审计证据，建图操作手册是复现辅助文档；后续任务顺序、完成状态、实验分母和当前门禁以本文件为准。

## 1. 最终目标

机器人在运行前已经获得一张冻结的商超静态地图，随后在地图和定位约束下完成：

```text
加载冻结地图
    ↓
FAST-LIO2 + ICP 定位质量门
    ↓
Nav2 导航到货架观察位
    ↓
RGB-D 搜索红色商品
    ↓
视觉目标观测 TargetObservation
    ↓
MoveIt/视觉抓取规划与执行
    ↓
携物 Nav2 导航到交付台
    ↓
放置、释放和终态验证
```

论文核心研究内容是：

1. 任务条件化的机器人站位选择；
2. 分层释放自由度的全身求解；
3. 在相同场景、初态、预算和成功判据下的基线与消融比较。

商品的具体槽位和位姿不能进入任务规划输入。MuJoCo `object_id`、商品真值位姿和
Oracle 只允许出现在物理桥接或独立评测边界。

## 2. 完整系统框架

项目不是单个导航脚本，而是由大脑、协调层、技能适配层和 ROS/仿真执行层组成的分层系统：

```text
用户自然语言任务
        │
        ▼
RoboBrain2.5 大脑
  任务理解、技能选择、失败反馈后的重新决策
        │ OpenAI-compatible chat/tool calls
        ▼
RoboOS 协调层
  Master：任务分解与分配
  Worker：单机器人技能调度
  Redis：任务、状态和反馈共享
        │ MCP
        ▼
OpenFlex RoboOS 技能适配层
  get_robot_state
  observe_scene
  navigate_to_target
  search_and_pick
  grasp_object
  place_to_affordance
  cancel_current_task
        │ ROS 2 Action / Service / Topic
        ▼
OpenFlex 执行层
  v9 MuJoCo + RGB-D + MID-360 等价点云/IMU
  FAST-LIO2 + ICP 定位
  Nav2 导航与 velocity_arbiter
  RGB-D 红色目标搜索与 ActiveSearch
  TC-WAM 站位/可达性评估
  MoveIt 全身 IK、碰撞检查和轨迹规划
  机械臂、升降柱、夹爪、附着和放置验证
```

### 2.1 各层职责和边界

| 层 | 主要代码/目录 | 作用 | 不能做的事 |
|---|---|---|---|
| RoboBrain2.5 | `local_dependencies/RoboBrain2.5/`、`local_dependencies/models/RoboBrain2.5-4B-GGUF/`、`scripts/run_robobrain25_gguf.sh` | 理解中文任务、读取图像/状态、选择已注册技能、处理失败反馈 | 不能直接输出底盘速度、关节值或商品真值坐标 |
| RoboOS | `local_dependencies/RoboOS/`、`local_dependencies/roboos_runtime/` | Master/Worker 调度、Redis 状态、模型端点和 MCP 工具调用 | 不能绕过 OpenFlex 安全门直接控制 ROS |
| OpenFlex 技能层 | `openflex_ws/src/openflex_thesis/openflex_roboos_bridge/` | 将 MCP 工具转换为可审计 ROS 请求，管理请求 ID、取消、互斥和结果 | 不能把 Oracle 或 `object_id` 当视觉目标输入 |
| 控制仲裁层 | `openflex_ws/src/openflex_thesis/openflex_thesis_control/` | HOLD/NAV2/MOVEIT/PLACE 控制权交接、速度仲裁和停稳门 | 不能让多个执行器同时取得运动控制权 |
| 仿真和传感器层 | `openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/` | 加载 v9 MJCF、发布 RGB-D、PointCloud2、IMU、关节和里程计，接收控制命令 | 不代表真实硬件或真实 MID-360 标定 |
| 定位层 | `openflex_ws/src/openflex_chassis/mapping_localization_layer/fastlio2/`、`icp_registration/`、`pgo/` | 建图准备、FAST-LIO2、PGO、ICP 和定位质量发布 | 不能把真值 TF 混入正式定位结果 |
| 导航层 | v9 Nav2 launch/config，复用 `nav2_bringup` | 加载冻结地图、规划全局/局部路径、避障和到达观察位 | `sim_navigation_node` 只能是历史基线，不能冒充 Nav2 |
| 感知层 | `openflex_roboos_bridge/search_skill.py`、`active_search.py`、`target_search_contract.py` | RGB-D 红色候选、深度/TF 质量、观察位搜索和 TargetObservation | 不能读取商品槽位或 MuJoCo 商品位姿 |
| 抓取/操作层 | `openflex_tc_wam/`、MoveIt 配置、`openflex_thesis_control/` | 站位评估、IK、碰撞检查、抓取、附着、放置和释放验证 | Oracle 只允许独立对照，不能进入纯视觉成绩 |
| 实验层 | `openflex_thesis_experiments/`、`scripts/audit_openflex_l1_*`、`scripts/run_l1_e1_moveit_batch.py` | 冻结 manifest、E1/E2 协议、批次记录和失败归因 | 不能用一次 smoke 或合成数据替代正式重复 |

### 2.2 RoboBrain2.5 和 RoboOS 的当前证据边界

- 已验证 GGUF 路线的 RoboBrain2.5-4B CUDA 图文推理和单工具返回；当前应优先使用
  `local_dependencies/models/RoboBrain2.5-4B-GGUF/` 和 GGUF 启动脚本。
- RoboBrain2.5 官方 `inference.py` 是推理接口，不自动等于 RoboOS 所需的
  `/v1/chat/completions` 服务；模型服务、工具 Schema、文本/原生 tool call 兼容性必须单独验证。
- 已保存 RoboOS 模型客户端、Master/Worker、MCP 工具参数和失败反馈的接口证据；历史上也完成过
  单商品仿真取送联调。该证据证明上层框架能够调用 OpenFlex 技能，不等于当前 v9
  “纯视觉 + 正式 Nav2 + 视觉抓取”主线已经完成。
- RoboOS 当前只注册一个机器人 Worker；任务技能仍由 OpenFlex 小脑执行，模型不能绕过技能层发布自由位姿或速度。
- 教程中的 Transformers/bitsandbytes 示例是历史适配材料，不能作为当前部署命令；实际完成状态以本计划和运行证据为准。

## 3. 算法和方法总表

| 功能 | 当前采用方法 | 当前状态 |
|---|---|---|
| 静态地图准备 | MuJoCo `mj_multiRay` MID-360 等价点云/IMU、FAST-LIO2 mapping、PGO、`pcd_to_nav2_map` | v9 地图已完成并冻结 |
| 地图定位 | FAST-LIO2 `odom→base_link` + ICP/ScanContext `map→odom` +连续 `localization_quality` | v9 连续稳定门已接入启动链；漂移时 fail-closed |
| 正式导航 | Nav2 map_server、planner、controller、global/local costmap、BT navigator | v9 专用栈已启动；两个 thesis shelf 单目标已成功，12 点逐点验收未完成 |
| 观察位生成 | 由静态货架 AABB、相机水平视场、观察距离、横向步长和安全间隙生成 | 12 个 v9 观察位已生成并审计 |
| 主动搜索 | `ActiveSearch` 顺序状态机，停稳/过期帧/无效深度/歧义/超时均 fail-closed | 离线契约已完成，在线 Nav2 搜索尚待验证 |
| 红色目标检测 | RGB 色彩候选、几何/深度有效率过滤、唯一候选授权 | 单视点离线和历史只读在线案例已完成，v9 多视点在线批次尚待完成 |
| 站位和全身求解 | TC-WAM 站位评价、MoveIt 碰撞检查、分层 A/B/C、路由消融、11-DOF direct solver | C1 E1 frozen，首轮 4×36 已完成，10 次重复尚未完成 |
| 抓取 | TargetObservation → GraspNet/几何抓取候选 → MoveIt pregrasp/grasp | 视觉目标到正式抓取后端尚待接通 |
| 任务协调 | RoboBrain2.5 + RoboOS Master/Worker/Redis + MCP + OpenFlex skills | 接口和历史联调有证据，当前 v9 主线闭环尚未完成 |
| 安全 | 控制权仲裁、请求幂等、取消确认、停稳确认、独立附着/释放验证 | 底层契约已存在，需贯穿正式 Nav2/视觉抓取主线 |

## 4. 场景和资产清单

### 4.1 当前唯一正式运行场景：v9

正式场景文件：
`local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml`

配套运行配置：
`local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/runtime.yaml`

v9 场景中包括：

- 两组静态货架：`shelf_group_1`、`thesis_shelf`；
- 两个交付台：`thesis_delivery_table`、`counter_top_right`；
- 一个红色测试商品：`thesis_object`，运行时身份为 `thesis_item_01`，只在物理桥/评测边界使用；
- 地面、顶部/左右边界、墙体和中间分隔线；
- OpenFlex 整机、底盘、升降柱、双臂、双夹爪；
- 头部 RGB-D 相机、右腕相机、MID-360 等价传感器接口；
- 起始区域、货架观察几何和交付台碰撞几何。

当前 v9 是**单红商品、双货架、双交付台**场景，不是四货架/四交付台场景，也不是多商品比赛场景。
冻结地图只包含静态货架、通道、边界和交付台，不包含红色商品当前位姿。

### 4.2 其他场景的角色

| 场景类别 | 角色 | 当前处理 |
|---|---|---|
| `retail_fixture_single_red_runtime_20261116_left_v9` | 当前正式 v9 运行场景 | 保留，所有新入口必须显式指向它 |
| `retail_fixture_single_red_runtime_20261116_left_v8` | v9 前一版本/回退候选 | 在 v9 Nav2 验证前保留只读回退，之后归档 |
| `retail_fixture_single_red_runtime_20261113_v7` | 历史单红运行回归基线 | 保留历史证据，禁止默认启动 |
| `retail_fixture_single_red_20261113_v3` | 历史静态几何源 | 保留引用链完整后归档 |
| `retail_fixture_half_left_20261113_v5` | 两货架两台但含 52 商品的父场景 | 不作为当前运行场景，归档 |
| `retail_fixture_full_*`、`retail_fixture_20261112_*` | 四货架/四台或多商品历史场景 | 不属于当前毕业设计运行入口，待清理计划审核后归档/删除 |
| `supermarket_scene/` 与 `openarmx_supermarket_sim` | 独立比赛/数据库/真值仿真栈 | 不与 v9 主线混用；清理前必须保留其源码引用关系 |

## 5. 关键代码索引

| 内容 | 关键文件 |
|---|---|
| v9 场景 XML | `local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml` |
| v9 运行参数 | `local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/runtime.yaml` |
| v9 静态货架场景 | `openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_v9_scene.yaml` |
| known-map profile | `openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml` |
| E1 frozen manifest | `openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_frozen.yaml` |
| E1 协议 | `openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_core_experiment_protocol.yaml` |
| MuJoCo bridge | `openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/openflex_thesis_mujoco/bridge_node.py` |
| MuJoCo 启动 | `openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/launch/mujoco_core.launch.py` |
| 建图入口 | `scripts/run_openflex_mujoco_mapping.sh`、`scripts/drive_openflex_mujoco_mapping.py` |
| 定位质量审计 | `scripts/audit_openflex_exploration_live.py`、`icp_registration` |
| 观察位生成 | `openflex_roboos_bridge/shelf_viewpoints.py`、`known_map_contract.py` |
| 主动搜索 | `openflex_roboos_bridge/active_search.py`、`search_skill.py` |
| 红色候选/TargetObservation | `target_search_contract.py`、`target_observation.py` |
| 控制权仲裁 | `openflex_thesis_control/openflex_thesis_control/velocity_arbiter_node.py` |
| TC-WAM | `openflex_ws/src/openflex_thesis/openflex_tc_wam/` |
| MoveIt 全身求解器 | `openflex_ws/src/openflex_integrated/openarmx_integrated_moveit_config/` |
| RoboOS MCP 入口 | `scripts/openflex_mcp_entry.py`、`openflex_roboos_bridge/mcp_server.py` |
| RoboOS 单商品入口 | `scripts/run_openflex_roboos_delivery.py` |
| E1 首轮批次 | `scripts/run_l1_e1_moveit_batch.py` |

旧计划中已完成但不属于当前唯一入口的代码、场景、构建和运行数据，统一按照
`OPENFLEX_PROJECT_ORGANIZATION_PLAN_CN.md` 分类处理，不在没有引用审计和备份的情况下直接删除。

## 6. 范围边界

### 6.1 正式范围

- 运行前建立并冻结静态商超地图；
- 使用最终 v9 场景：两组货架、两个交付台；
- 加载冻结地图并由 FAST-LIO2 + ICP 完成定位；
- 使用正式 Nav2 进行已知地图导航；
- 根据货架静态几何生成观察位；
- RGB-D 搜索红色商品；
- 视觉抓取、携物导航和交付验证；
- E1 全身求解和 E2 站位选择实验。

### 6.2 明确不做

- 不把未知地图 frontier 探索作为毕业设计任务；
- 不把在线建图、PGO、回环或地图扩展写入正式成绩；
- 不使用商品槽位先验、MuJoCo 商品身份或 Oracle 产生视觉候选；
- 不把比例导航基线称为正式 Nav2 结果；
- 不在抓取、放置或定位门禁失败后继续运动；
- 不把一次成功样例当作正式统计结果。

### 6.3 实验分层

| 层级 | 已知信息 | 用途 | 可以宣称的结论 |
|---|---|---|---|
| L1 已知地图任务 | 静态地图、货架几何、合法观察位和交付台语义已知；商品槽位未知 | 论文核心实验、C1/E1/E2 和端到端任务 | 已知地图中的自主搜索取放，以及两项核心方法在同条件下的收益 |
| 建图准备 | 运行前建立静态地图并冻结版本；不携带商品身份 | 地图来源、版本、哈希和定位初始化 | 地图准备链可复现；不等于未知地图探索成绩 |
| Oracle 对照 | 可读取仿真真值 | 调试、误差分析和上限对照 | 只能作为独立对照，不能计入纯视觉、估计定位或 L1 正式成绩 |

## 7. 已完成且冻结的成果

### 7.1 v9 静态地图

- 默认场景：`local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml`；
- 场景拓扑：`shelf_group_1`、`thesis_shelf` 两组货架，以及
  `thesis_delivery_table`、`counter_top_right` 两个交付台；
- 地图目录：`local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/`；
- 3D 地图：41,635 点、57 个关键帧；
- 2D 地图：147×162 栅格、0.05 m 分辨率、origin `[-4.751140, -1.901792, 0.0]`；
- PGO 回环、地图转换和地图审计均已通过；
- 建图使用 `mid360_link` frame，并保留 MID-360 姿态需要的地面回波；
- 2026-11-30 重建原因与差异：修正 body cloud 自滤除区间后，旧测试地图与当前场景存在约 +0.3 m 的 y 向错位；重建版改用两组货架观察列（`x=-2.2525`、`x=-0.0525`，y 下探到 0.5）的完整覆盖路线，并在 `pcd_to_nav2_map` 中新增“机器人实际行进的无障碍矩形区块记作 free”的补洞步骤（`--pose-free-half-extents 0.53 0.52`），用于填补自滤除造成的轨迹走廊 unknown；
- 重建地图与场景对齐：两组货架占据 `y≈[0.22, 2.12]`（场景真值 `[0.25, 2.11]`），左墙与交付台位置一致。

建图是任务开始前的一次性准备，不是未知环境探索。复现入口：

```bash
cd /home/wgb/openflex_shop
./scripts/run_openflex_mujoco_mapping.sh
```

### 7.2 已知地图 profile

文件：
`openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml`

- profile：`retail_known_map_l1_v4_v9_mid360_floor`；
- `map_version=4`；
- 静态资产 3 项：2D 地图、3D 点云、静态货架场景；
- 两组货架分别生成 12 个观察位；
- 观察位边界约束：`navigable_bounds_m=[-2.95, 2.95, 0.30, 3.95]`、`footprint_half_extent_m=[0.46, 0.45]`、`footprint_padding_m=0.02`；边界感知生成器据此把每个观察位的 padded footprint 完整限制在已观测的地面内（房间 `y=0` 边界开口，`y_min=0.30` 同时是保证最低观察位相机仍覆盖货架底部 `y=0.25` 的最大内缩量）；
- 完整 footprint 启动门已通过：`free=12, unknown=0, occupied=0`；
- profile 不包含目标位姿、商品槽位或 MuJoCo 身份；
- profile 审计通过（`artifacts/known_map_profile_audit_v9_20261130_fullfree.json`；静态可达性审计 `artifacts/v9_viewpoint_reachability_20261130_fullfree.json`）。

### 7.3 定位质量门

v9 冻结地图上的静止定位批次已通过：

- FAST-LIO2 `/fastlio2/lio_odom` 收到 183 个样本；
- ICP 首次精配准分数 `0.000914 m`；
- `inlier_ratio=1.000`，`p50=0.016 m`；
- 连续质量门 4/5 帧通过；
- `localization_ok=true`；
- `/localization_quality` 发布 accepted；
- MuJoCo 真值 `map→odom` 已关闭；
- 没有底盘运动、Oracle 或抓取执行。

这证明定位前置链和正式 Nav2 启动门已经可用。2026-11-30 修正 FAST-LIO 导航 body cloud 外参方向后，正式 Nav2 已完成两个 thesis shelf 观察位和一个短距离回归目标；结果记录见 `artifacts/v9_nav2_phase2_localization_guard_20261128.md`。这些结果仍属于 MuJoCo 仿真，不计作物理验证。

### 7.4 E1 场景和初态

正式冻结文件：
`openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_frozen.yaml`

- 36 个条件：`low/middle/high × near/middle/far × left/right × none/adjacent`；
- 相邻障碍已沿货架深度方向前移，消除了与背板的重叠；
- 初态通过 `/thesis_sim/reset_nominal` 捕获；
- 包含 29 个物理关节和底盘平面状态；
- 初态哈希：`cf0861163d4530c69d2cde5caee9f526f6bd05721a12213587b62a1adb57fc08`；
- 几何哈希：`9d94f556c40546a632705818862da0bf4b430792d8105a62a7289180b27ab170`；
- 预算：5 s、1 次规划尝试、最多 1000 个路径点；
- 执行门：`forbidden`，E1 只允许 plan-only；
- 36/36 初始 PlanningScene 有效，0 接触。

### 7.5 C1 求解器入口和首轮批次

四种策略入口已经存在并通过能力审计：

- `direct_full_space`；
- `hierarchical_no_route`；
- `hierarchical_routed`；
- `hierarchical_no_analytic_correction`。

首轮 36 条条件结果：

| 方法 | IK 成功 | 规划成功 | harness failure |
|---|---:|---:|---:|
| `direct_full_space` | 0/36 | 0/36 | 0 |
| `hierarchical_no_route` | 2/36 | 1/36 | 0 |
| `hierarchical_routed` | 24/36 | 24/36 | 0 |
| `hierarchical_no_analytic_correction` | 0/36 | 0/36 | 0 |

这些是首轮观测，不是最终论文结论。E1 仍需完成 4×36×10=1440 条正式记录。

### 7.6 感知和主动搜索模块

以下部分已经完成代码契约和离线测试：

- 同步 RGB、深度、CameraInfo 和 TF；
- 红色候选、深度质量、遮挡、错类、空位和歧义判定；
- 唯一 `TargetObservation` 输出；
- 由货架几何生成观察位；
- 可取消、停稳检查、过期帧检查和无效深度 fail-closed 状态机；
- 已知地图 profile 下按观察位逐点导航并采集 RGB-D 的代码路径。

但以下在线证据尚未完成：

- v9 场景中由正式 Nav2 导航到观察位；
- 在线逐观察位搜索红色商品；
- 视觉目标到抓取后端的实际运行时传输。

## 8. 当前明确未完成项

- 12 个观察位的在线导航验证：静态占用底盘 go/no-go 门已在重建的冻结地图上通过（`free=12, unknown=0, occupied=0`），但按观察位逐点在线导航仍需在替换后的地图上重跑。旧地图上已完成 `thesis_shelf_01/02` 两个正式 Nav2 成功样本和 `shelf_group_1_00` 一个 planner `no valid path` 失败样本，这些结论属于旧地图，需重新采集；
- 静止 MuJoCo 中 FAST-LIO/轮式里程计漂移后的重新定位稳定性；
- 2026-11-30 mapping→PGO pose 链根因已定位并修正：短路线探针显示同一目标 `x=-1.0` 时 wheel odom≈`-0.97 m`、raw FAST-LIO odom≈`+1.00 m`；PGO 原先把 gravity-aligned LIO pose 当作地图平面关键帧。已将 PGO keyframe odom 改用 `/swerve_drive_controller/odom`，mapping 点云与 keyframe pose 统一为 `base_link`（机器可读证据见 `artifacts/v9_mapping_pose_consistency_20261130.json`）；
- 冻结地图/profile 已在 2026-11-30 成对替换为重建版：新地图通过完整 footprint 门，启动门因此不再拒绝观察位；替换记录见 `artifacts/v9_viewpoint_reachability_20261130_fullfree.json` 与 `artifacts/known_map_profile_audit_v9_20261130_fullfree.json`（均为仿真-only，不计作物理验证）；
- known-map 启动门保留完整 footprint coverage 检查：共用 Nav2 trinary 阈值和 PGM 行方向，任何 unknown/outside footprint 都拒绝任务启动；人工修改或重采样若破坏覆盖，启动门会再次 fail-closed。
- 在线红色商品搜索验证；
- E1 剩余 1296 条正式重复记录；
- `TargetObservation` 到视觉抓取后端的运行时适配；
- 预抓取、抓取、附着、携物导航、放置和释放验证；
- E2 站位选择实验和端到端正式统计。

## 9. 从现在开始的严格执行顺序

### 阶段 0：统一运行边界和清理环境

1. 只使用 v9 场景和冻结 profile；
2. 清理遗留的 `robot_state_publisher`、MuJoCo、MoveIt 和导航进程；
3. 固定 ROS domain、地图路径、场景 XML 和日志目录；
4. 明确任何实验都不得启动未知地图 frontier 流程；
5. 为每次运行保存 scene hash、map hash、profile hash 和运行配置。

验收：没有重复 TF 发布者、没有重复 `/navigate_to_pose` action server、没有残留控制器。

### 阶段 1：为 v9 接入正式 Nav2

已完成。交付物和冒烟证据见 `artifacts/v9_nav2_launch_smoke_20261127.md`。

1. 新增 v9 专用 Nav2 launch；
2. 启动 v9 MuJoCo，关闭真值 `map→odom`，开启仿真 MID-360 PointCloud2；
3. 启动 FAST-LIO2、ICP 和定位质量发布；
4. 启动 `nav2_map_server`，加载冻结的 `map_20261130_195114/2d/map.yaml`；
5. 启动 `planner_server`、`controller_server`、global/local costmap、BT navigator、行为服务器和 lifecycle manager；
6. 使用 v9 机器人 footprint 和已知货架地图配置静态层、障碍层和膨胀层；
7. 将 `/livox/lidar` PointCloud2 接入局部障碍层；如果 PointCloud2 配置无法稳定工作，再增加 LaserScan 转换节点；
8. 将 Nav2 的速度输出接入 `/thesis/nav_cmd_vel`，由 velocity arbiter 统一输出到 `/thesis/cmd_vel_selected`；
9. 禁止 `sim_navigation_node` 启动，确保只有正式 Nav2 拥有 `/navigate_to_pose`；
10. 不启动 AMCL，避免与 FAST-LIO2 + ICP 产生第二个 `map→odom`。

已交付物：

- `openflex_thesis_mujoco/launch/v9_nav2.launch.py`；
- `openflex_thesis_mujoco/config/nav2_v9.yaml`；
- v9 Nav2 运行审计脚本；
- Nav2 与定位、雷达、速度仲裁之间的接口测试。

### 阶段 2：验证正式 Nav2 和定位门

这是当前第一优先级，已通过定位和单点导航子门，但 12 点逐点验收尚未通过。2026-11-28
的启动回归发现显式初始位姿附近的 ICP 网格种子可能收敛到远处重复货架；随后完成了
先验约束、wheel 初始平面锚定、初始位姿 DDS discovery 等修正。2026-11-30 又修正了
FAST-LIO 导航 body cloud 的外参方向，消除了局部 costmap 的错误 lethal 投影。阶段记录见
`artifacts/v9_nav2_phase2_localization_guard_20261128.md`。

按以下顺序验证，不直接进入视觉搜索：

0. 核验 MuJoCo 场景、body cloud、冻结 PCD/2D map 的坐标系与原点一致，并确定能通过 footprint free-space 检查的 map 初始位姿；**已完成，根因确认为导航 body cloud 外参方向错误并已修正**；
1. 确认显式先验范围内存在稳定 ICP 候选，且 `localization_quality=accepted/healthy`；
2. 单目标导航到一个货架观察位；**已完成，两个 thesis shelf 观察位 status=4**；
3. 验证 `map→odom→base_link` 连续存在；
4. 验证全局规划、局部控制、停稳和到达误差；
5. 验证取消、超时、不可达目标和障碍阻塞时安全停止；
6. 验证 12 个观察位逐点导航；**进行中，静态完整 footprint 门已在重建冻结地图上达到 `free=12/unknown=0/occupied=0`；按观察位逐点在线导航仍需在新地图上重跑**；
7. 保存每个目标的规划结果、到达误差、定位质量、速度和失败原因。

验收：12 个观察位可以由正式 Nav2 逐点访问，且没有比例导航节点参与。当前尚未满足，不能进入阶段 3 的在线多视点搜索结论。

### 阶段 3：已知地图在线搜索红色商品

1. 检查 v9 场景中的红色商品确实位于货架可见区域；
2. 商品可以随机改变槽位，但商品位姿不得进入 known-map profile；
3. SearchSkill 在任务开始前检查冻结 profile 和定位质量；
4. 由 Nav2 逐点到达 12 个观察位；
5. 每个位点停稳后采集同步 RGB-D；
6. 使用图像、深度、CameraInfo 和 TF 判断红色候选；
7. 唯一候选生成 `TargetObservation`；
8. 目标缺失继续搜索，目标歧义、深度无效、TF 过期或定位失败时安全结束；
9. 本阶段禁止抓取执行，只验证“导航到观察位并找到红色商品”。

验收：至少完成可见、未发现、错类、歧义、无效深度和定位失败等在线案例，并保存逐观察位证据。

### 阶段 4：完成 C1/E1 正式重复实验

该阶段不需要真实抓取，允许与阶段 1–3 的工程验证分开运行。

1. 固定 frozen E1 manifest；
2. 每种方法执行 36 条条件；
3. 完成 10 次重复，共 1440 条；
4. 每条记录保存 IK 状态、路径状态、失败阶段、耗时、路径点数、碰撞状态和预算状态；
5. 绑定 method、repetition、scenario_id、seed、scene hash 和初态 hash；
6. 统计四策略成功率、耗时、失败归因和运动代价；
7. 不修改 frozen manifest 以提高结果。

验收：四种方法都有完整失败分母，结果可由 `openflex_l1_results.py` 校验。

### 阶段 5：视觉目标到抓取规划

1. 将 `TargetObservation` 转换为视觉抓取请求；
2. 选择已许可的 GraspNet 或明确的几何抓取后端；
3. 生成目标点云和候选抓姿；
4. 将目标碰撞体、货架障碍和实测机器人状态装入 MoveIt；
5. 只做 plan-only 验证；
6. 记录抓取候选来源、时间戳、TF、置信度和失败原因；
7. Oracle 只能单独作为上限对照，不能进入纯视觉结果。

验收：红色视觉候选可以独立生成不含商品真值身份的 MoveIt 规划请求。

### 阶段 6：执行抓取和独立附着验证

1. Nav2 到目标货架观察/操作位置；
2. 重新采集新鲜 RGB-D 和 TF；
3. 生成预抓取姿态；
4. MoveIt 规划并执行预抓取、接近、闭夹爪和撤出；
5. 用独立 `GraspStatus`/接触状态验证附着；
6. 附着失败、执行超时、碰撞或状态过期时停稳并记录失败；
7. 不根据请求返回值直接宣称抓取成功。

### 阶段 7：携物导航和交付

1. 验证持物状态和控制权限；
2. 由 Nav2 导航到已知交付台语义目标；
3. 执行预放置、释放、稳定等待和撤臂；
4. 用独立观测验证商品已释放且交付台状态正确；
5. 释放失败或携物导航失败时安全停止；
6. 不能读取商品真值坐标决定交付路径。

### 阶段 8：端到端已知地图闭环

完整任务为：

```text
定位质量门
→ Nav2 多视点搜索
→ 红色商品唯一确认
→ 视觉抓取
→ 附着验证
→ 携物 Nav2 导航
→ 交付台放置
→ 释放验证
→ 撤离和最终停稳
```

正式批次需要覆盖：随机槽位、观察顺序、目标缺失、错类、遮挡、歧义、无效深度、不可达抓取、导航失败和放置失败。

### 阶段 9：论文统计和证据整理

分开统计并报告：

- Nav2 导航成功率、到达误差和定位质量；
- 红色商品发现率和搜索耗时；
- 抓取率、附着率、放置率和端到端成功率；
- E1 四策略结果；
- E2 站位选择基线与消融；
- 感知、定位、导航、IK、抓取、放置和安全停机失败归因；
- 纯视觉/估计定位结果与 Oracle 对照结果；
- 建图准备证据与正式任务结果。

失败必须计入分母，不能删除失败记录或只报告成功案例。

## 10. 研究实验顺序

系统工程和论文实验分开管理：

1. 先完成阶段 1–3，证明正式 Nav2 能在 v9 已知地图中带机器人访问观察位并找到红色商品；
2. 阶段 4 完成 E1 四策略正式重复；
3. 阶段 5–7 接通抓取和交付；
4. E2 比较固定站位、可达性评分、条件保持和条件+路径验证四种站位策略；
5. 阶段 8–9 执行端到端批次并整理论文证据。

E1 不依赖真实机械臂抓取，因此可以单独运行，但不能用 E1 结果代替 Nav2 或端到端任务证据。

## 11. 当前唯一下一步

当前不扩展未知地图探索，也不更新冻结 profile。mapping→PGO pose 链已经修正并通过小路线验证；但临时候选地图完整 footprint 仍包含 unknown/occupied：

> **继续审计 base_link 点云中的残余自体/近地回波和点云射线 free-space 覆盖，生成临时地图并复跑 12 点完整 footprint 审计；只有 `free=12, unknown=0, occupied=0` 才允许更新 known-map profile。**

known-map 搜索启动门继续拒绝未通过覆盖门的 profile。在线视觉搜索不能先于候选地图通过审计。

## 12. 阶段完成判据

每个阶段必须同时具备：

- 代码或配置测试；
- 可复现启动命令；
- 运行日志和哈希；
- 成功样本和失败样本；
- 安全停机证据；
- 没有真值泄漏；
- 没有重复 TF、重复 action server 或残留进程；
- 对应计划条目才可以打勾。

## 13. 合并后的阶段任务矩阵

本节把原执行计划的阶段 A–F 映射到本文件的正式执行阶段，避免同一任务出现两套编号或两种完成状态。

| 原阶段 | 当前正式阶段 | 当前状态 | 已合并结论 | 下一门禁 |
|---|---|---|---|---|
| A：基线、契约与真值隔离 | 阶段 0、阶段 5 的前置 | 契约和只读证据已完成 | `TargetObservation`、视觉点云输入、感知/评测证据分离、只读运行时隔离均有回归或审计；执行器仍对未接通视觉后端 fail-closed | 把视觉目标链接到正式抓取后端，并保留运行时 TF/时间戳门禁 |
| B：单视点 RGB-D 红色搜索 | 阶段 3 | 单视点验证完成，多视点在线未完成 | 7 个在线只读用例覆盖可见、错类、歧义、缺失等结果；授权观测不读取槽位坐标 | 在 v9 + 正式 Nav2 上完成逐观察位在线搜索 |
| C：已知地图多视点主动搜索 | 阶段 3 | ROS-free 契约完成，在线 Nav2 待完成 | 观察位只来自货架几何；`ActiveSearch` 对停稳、过期帧、无效深度、歧义、超时和取消 fail-closed；13 个离线审计场景通过 | 12 个观察位正式导航、搜索证据和失败案例 |
| C1：L1 核心方法实验 | 阶段 4 | E1 已冻结，首轮完成，正式重复未完成 | 36 条条件、4 种方法、plan-only、统一初态/预算和首轮结果已冻结 | 每种方法 10 次重复，共 1440 条记录，并完成失败归因 |
| C2：未知地图/frontier | 不属于正式范围 | 移出 | mapping/frontier 契约和历史审计只作调试/追溯，不进入当前成绩或分母 | 不得重新接入当前主线，除非另立范围和协议 |
| D：视觉抓取候选与执行 | 阶段 5–6 | 适配契约和只规划桥已完成，运行时抓取未完成 | 视觉点云、目标碰撞体、货架障碍和实测状态可形成 plan-only 请求；不含 `object_id`，只读探针未执行运动 | 接通合法感知后端、候选 IK、连续路径和独立附着验证 |
| E：抓取—携物—交付闭环 | 阶段 7–8 | 未完成 | 只有控制仲裁和状态契约，尚无正式视觉抓取/携物/放置批次 | 完成抓取、附着、Nav2 携物、释放、撤臂和独立终态验证 |
| F：正式批次和论文证据 | 阶段 9 | 未开始 | 统计契约要求失败计入分母，并禁止合并 L1/L2 或纯视觉/Oracle 结果 | 完成正式批次、失败归因、统计和论文证据包 |

## 14. 已合并的契约和证据清单

| 契约/证据 | 位置 | 已确认内容 | 仍有限制 |
|---|---|---|---|
| 目标搜索与 `TargetObservation` | `openflex_roboos_bridge/target_search_contract.py`、`target_observation.py`、`scripts/audit_openflex_target_search.py` | 同步 RGB-D、深度有效率、唯一候选授权、错类/歧义/缺失/无效深度具名拒绝；只输出视觉 `perception_track_id` | 尚无跨帧持久 tracker，随机化主要是图像空间 |
| 多视点观察位 | `openflex_roboos_bridge/shelf_viewpoints.py`、`active_search.py` | 观察位由静态货架 AABB、FOV、standoff 和 clearance 生成；状态机只有合法视点、停稳且新鲜帧才能授权 | 尚未由正式 Nav2 在线访问全部观察位 |
| known-map profile | `openflex_roboos_bridge/known_map_contract.py`、`config/known_map_profile.yaml` | 3 个静态资产、12 个观察位、`map_version=4`；拒绝目标位姿、槽位坐标和 MuJoCo 身份字段 | 只证明 profile/静态资产审计，不代替在线搜索 |
| 视觉点云与 MoveIt plan-only | `openflex_roboos_bridge/visual_grasp_moveit.py`、`scripts/probe_openflex_visual_grasp_moveit.py` | 目标/货架碰撞体和实测状态可回读；7 个碰撞体、状态有效、0 接触；执行参数强制关闭 | 还没有真实分割/GraspNet → FitGrasp → IK → 连续路径执行 |
| 感知/评测证据分离 | `openflex_roboos_bridge/visual_grasp_evidence.py` 及相关 schema | `*_perception.json` 与 `*_evaluation.json` 分离；感知层拒绝仿真身份，物理验证默认 false | 执行后独立附着/释放证据尚待接入 |
| 建图/frontier 历史契约 | `mapping_contract.py`、`exploration_contract.py`、阶段 A 审计第 22–25 节 | 只读/ROS-free 的栅格、frontier、定位质量和分层统计契约可回归 | C2 已移出正式范围，不能写入当前 L1 成绩 |
| E1 冻结与统计 | `config/l1_core_experiment_protocol.yaml`、`l1_e1_scene_target_frozen.yaml`、`scripts/openflex_l1_results.py` | 36 条条件、4 种方法、10 次重复、失败分母和 plan-only 门禁固定；首轮 4×36 已有结果 | 仍缺 1296 条正式重复记录 |

阶段审计中的历史事实以原始文件为准，但不能覆盖本文件的最新范围决议。例如早期 C2
建图/探索实验可能记录了真值定位或预设路线；这些证据只能说明调试能力，不能被引用为
当前已知地图主线的未知地图成绩。

## 15. 统一验收门禁

任何阶段只有同时满足以下条件才可标记完成：

1. **范围门**：只使用 v9 场景、冻结地图和 known-map profile；C2 frontier/未知地图流程不参与正式任务。
2. **身份门**：任务层只接收目标语义和视觉 `perception_track_id`；不读取槽位、目标真值位姿或 MuJoCo `object_id`。
3. **传感器门**：RGB、深度、CameraInfo、TF、定位质量和时间戳满足新鲜度/有效率要求；否则 fail-closed。
4. **控制门**：Nav2、局部对位、MoveIt、抓取和恢复命令经过 velocity arbiter/控制权仲裁；同一时刻只能有一个导航 action owner。
5. **规划门**：E1 只允许 plan-only；正式抓取必须通过碰撞、IK、路径和状态验证，不能把请求返回值当作成功。
6. **终态门**：附着、释放、交付台状态和最终停稳必须由独立观测验证；失败必须停稳并记录。
7. **统计门**：每条试验保留成功或具名失败阶段；失败计入分母；L1/L2、纯视觉/Oracle 和建图准备分开统计。
8. **证据门**：保存源码/配置/场景/地图/初态哈希、启动命令、日志、成功样本、失败样本和清理后的残留进程检查。

## 16. 当前任务板

### 已完成

- v9 场景、冻结地图、known-map profile 和 E1 manifest 已冻结并通过审计；
- FAST-LIO2 + ICP 静止定位质量门已通过；
- v9 正式 Nav2 启动链已实现：MuJoCo/FAST-LIO2/ICP/map_server/PointCloud2 relay/速度安全链和定位 readiness gate 均有独立 launch/config；烟测已确认地图加载、LIO 点云和 ICP 候选链启动，定位未通过时 Nav2 不启动；
- 启动烟测记录在 `artifacts/v9_nav2_launch_smoke_20261127.md`；2026-11-28 新增显式先验最终候选约束，阻止 ICP 将远处货架匹配当作健康定位，详见阶段 2 定位回归记录；
- v9 ICP 手工先验门及 4 项新增 C++ 单测已通过；静止回归中轮式里程计未移动，FAST-LIO/轮式相对误差最大约 7.5 mm；
- 2026-11-29 回归补充：v9 人工先验收紧到 `0.10 m/0.10 rad`，`lio_odom_tf_bridge` 增加 v9 专用 wheel 初始平面锚定，初始位发布器等待 DDS 订阅者后单次发布，Nav2 relay 过滤地面回波；定位门和 Nav2 lifecycle 已通过，但 `(0.20,0.60,90°)` footprint 内仍有 13 个 lethal/320 个 inscribed costmap 单元，货架通道几何阻塞正式导航；详见 `artifacts/v9_nav2_phase2_localization_guard_20261128.md`；
- 同日坐标诊断（历史初判）：将起点移到 `(0.00,0.60,90°)` 后定位质量提升到 `inlier=0.864/RMSE=0.142 m`，但 footprint 仍有 10 个 lethal/283 个 inscribed；临时改用原始 `/livox/lidar` 后分布仍为 11/282。该矛盾已由后续同一时刻 body cloud/PCD 核验定位为导航点云外参方向错误，并在 2026-11-30 修正。
- 2026-11-30 坐标审计初判曾认为冻结地图与 runtime scene/初态不一致；随后用同一时刻正式 `/fastlio2/body_cloud` 与冻结 PCD/PGM 复核，确认主要根因是 `T_imu_base` 被错误当作 `T_base_imu` 用于导航点云。修正后 PCD 最近邻多数为 1--8 cm，footprint 错误 lethal 命中消失；旧判断保留为排查历史，不再作为当前阻塞结论。
- 2026-11-30 外参修正后回归：定位 `inlier≈0.918/RMSE≈0.040 m`，局部 footprint `lethal=0`；`thesis_shelf_01/02` 正式 Nav2 目标成功，远端 `group_1_00` 由 planner 明确报告 `no valid path` 并安全切回 HOLD。冻结地图静态审计为 `free=2/unknown=10/occupied=0`。随后 mapping→PGO 坐标修正后候选地图已覆盖 group-1 路线，但审计仍包含 unknown/occupied，未升级冻结资产。详见 `artifacts/v9_nav2_phase2_localization_guard_20261128.md`、`artifacts/v9_viewpoint_reachability_20261130.json` 和 `artifacts/v9_mapping_pose_consistency_20261130.json`。
- 2026-11-30 同日收尾：定位残余 unknown 的根因是 body cloud 自滤除抹掉了轨迹走廊、而射线 free 只在命中端点方向刻画。`pcd_to_nav2_map` 新增“机器人实际行进的无障碍矩形区块记 free”（`--pose-free-half-extents`），配合两组货架观察列的完整覆盖路线与边界感知观察位（`navigable y_min=0.30`），重建地图达到静态完整 footprint 门 `free=12/unknown=0/occupied=0`。已据此成对升级冻结地图（`map_20261130_195114`）、`known_map_profile.yaml` 和 `v9_nav2.launch.py`，并更新契约/边界测试与审计；全部仍为 MuJoCo 仿真-only。
- 阶段 A 基线/真值隔离、阶段 B 单视点搜索、阶段 C ROS-free 多视点契约已完成；
- 四种 E1 求解策略已完成首轮 36 条条件的 plan-only 批次；
- 归档、引用清理和当前任务计划合并完成。

### 当前第一优先级

- mapping→PGO 坐标链已修正：PGO poses 使用 wheel odom，body cloud/keyframe 同为 base_link；残余 unknown 已通过自滤除走廊的“行进 footprint 记 free”补洞解决，重建冻结地图静态完整 footprint 门达到 `free=12/unknown=0/occupied=0`；
- 保留已通过的显式先验、wheel-anchored odom TF、`/initialpose` discovery 等定位修正，并确认 `localization_ok=true`；
- 在定位门通过后验证冻结地图、PointCloud2 障碍层、速度仲裁和单观察位导航；**已完成**；
- 通过单观察位后扩展到 12 个观察位；**进行中，静态门已通过，待在新冻结地图上按观察位逐点重跑在线导航**；
- 在正式 Nav2 上完成已知地图红色商品搜索在线证据。

### 后续顺序

1. 完成 E1 每方法 10 次重复并汇总失败归因；
2. 接通视觉目标到抓取后端的实际链路；
3. 完成抓取/附着、携物导航、放置/释放和端到端闭环；
4. 执行 E2 站位选择对照、正式统计和论文证据整理。

## 17. 历史来源

原始执行计划和阶段审计已移至：

- `archive/docs/EXPLORATORY_SEARCH_PICK_DELIVERY_PLAN_CN.md`
- `archive/docs/EXPLORATORY_SEARCH_PICK_DELIVERY_PHASE_A_AUDIT_CN.md`

它们保留详细的逐次实验记录、失败尝试和历史环境事实。日常开发、任务排序和完成判据只维护本文件，避免三份文档再次出现相互矛盾的“当前状态”。
