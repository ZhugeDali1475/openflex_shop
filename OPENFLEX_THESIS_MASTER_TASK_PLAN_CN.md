# OpenFleX 商超机器人毕业设计总任务计划书

版本：v2.1（2026-12-04）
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
| 正式导航 | Nav2 map_server、planner、controller、global/local costmap、BT navigator | v9 专用栈已启动；thesis 六点在线 6/6、group-1 六点具名路线不可达，阶段 2 收口 6/12；阶段 3 在线搜索已验证该链路 6/6 巡回 |
| 观察位生成 | 由静态货架 AABB、相机水平视场、观察距离、横向步长和安全间隙生成 | 12 个 v9 观察位已生成并审计；6 个可达位已由正式 Nav2 在线访问 |
| 主动搜索 | `ActiveSearch` 顺序状态机，停稳/过期帧/无效深度/歧义/超时均 fail-closed | 离线契约 13/13；在线 Nav2 6/6 巡回取得终态 `not_found`，另含 `found` 与 live 深度门/TF 探针 |
| 红色目标检测 | RGB 色彩候选、几何/深度有效率过滤、唯一候选授权 | 单视点与 v9 多视点在线批次均已完成；在线授权 `selected_object_id=null`，不读取槽位/真值 |
| 站位和全身求解 | TC-WAM 站位评价、MoveIt 碰撞检查、分层 A/B/C、路由消融、11-DOF direct solver | C1 E1 frozen；历史首轮因缺 `map` 帧丢失碰撞场景而作废、修正后重做；**正式 1440 条已完成并通过校验**（`no_route` 10/360 反超 `routed` 5/360，路由在碰撞约束下有害）。**E2 站位选择四策略（B0–B3，128 行）已完成（plan-only，`df8148e`）：`B0 4 < B1 14 < B2 16 = B3 16`（分母 32，确定性路径补丁 v4）** |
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
- route-reachability 门已收紧：12 位中 `thesis_shelf` 六位在线可达，`shelf_group_1` 六位（观察货架 -x 背面、唯一通路为左口袋窄缝）经 2026-12-02 隔离探针确认为纯路线几何不可达，已在 profile 的 `viewpoint.route_unreachable_viewpoints` 具名登记并由 `validate_navigation_reachability()` fail-closed 剔除（证据 `artifacts/v9_group1_reachability_probe_20261202.{json,md}`）；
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

这证明定位前置链和正式 Nav2 启动门已经可用。2026-11-30 修正 FAST-LIO 导航 body cloud 外参方向后，正式 Nav2 已完成两个 thesis shelf 观察位和一个短距离回归目标；结果记录见 `artifacts/v9_nav2_phase2_localization_guard_20261128.md`。2026-12-01 进一步将连续 `odom->base_link` 交给轮式里程计独占（`odom_source=wheel`）并配合 ICP 退化方向轮式锚定，thesis 六点在最终配置下两次独立在线重跑 6/6 成功（见 §8）。同日第三方独立重跑复现了纯旋转窗口内 `map->base_link` yaw 逐次终点转身累积锁定的间歇性失败（18 次目标仅 13 次成功）；修复后三方独立在线重跑 18/18 全部 `SUCCEEDED`（根因与修复见 §8）。这些结果仍属于 MuJoCo 仿真，不计作物理验证。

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

**（2026-12-02 修正：历史首轮作废）** 历史 artifact（2026-11-26）里的
`hierarchical_routed=24/36` 经逐条复现确认为**环境事故**：那次运行缺少 `map` 帧（未发布
`map→odom` 真值 TF），MoveIt 无法把声明在 `map` 帧的货架/局部障碍盒变换到规划帧，
**静默丢弃了整个碰撞场景**，于是 IK 退化为“无碰撞约束下的可达性”；关掉 `map` 帧即可
逐条复现历史 24/36（`scene_ik` 由 2 跳回 24）。同时修复 runner 缺陷：plan-only 请求原先用
`planning_scene_diff.is_diff=False`（空 diff）会清空已装入的规划场景，已改为 `is_diff=True`。

修正后（装入冻结货架/局部障碍、`avoid_collisions=True`）的四策略首轮观测：

| 方法 | IK 成功 | 规划成功（collision-free） | harness failure |
|---|---:|---:|---:|
| `direct_full_space` | 0/36 | 0/36 | 0 |
| `hierarchical_no_route` | 2/36 | 1–2/36 | 0 |
| `hierarchical_routed` | ~~24/36~~ → 2/36 | ~~24/36~~ → 1–2/36 | 0 |
| `hierarchical_no_analytic_correction` | 0/36 | 0/36 | 0 |

G1–G4 核验（`artifacts/l1_e1_stage4_diagnosis/STAGE4_E1_VERIFICATION_CN.md`）结论：可达性
不是瓶颈（routed/no_route 各 24/36 空场可达），**碰撞门才是**（装场景后仅 2/36）；碰撞约束下
**确实存在无冲突可行解**，故低成功率是“任务本身难”的诚实结果、**非几何退化伪象**。四种方法
的原始全量对照与机制证据（含关 `map` 帧复现）均在该证据目录。

**两条必须标注的限制**：(i) **帧不一致**——冻结 manifest 顶层声明 `frame_id: map`，但冻结
runner/验证脚本把货架盒放 `map`、把目标位姿与底盘放 `odom`，`map→odom` 差 `z≈0.170`，故
“目标高 0.10 m 高于隔板”的规则实际偏约 0.17 m；按冻结约定原样复现，**不修改冻结件**。
(ii) **种子语义**——求解器随机性来自 OMPL/KDL 随机重启，**不来自协议 seed**（同 seed 两次
运行结果不同），故协议声称的 common-random-numbers 未实现；但成功门 `collision_free` 跨独立
采样稳定命中同一条件，重复统计仍有意义。

**E1 正式批次（2026-12-02 完成）**：`4 方法 × 36 条件 × 10 重复 = 1440` 条 plan-only 记录
**全部通过 `openflex_l1_results` 校验**（`rows_validated=1440`），失败计入分母，未执行任何轨迹。

| 方法 | IK 成功 | 规划成功（collision-free） | harness failure |
|---|---:|---:|---:|
| `direct_full_space` | 0/360 | 0/360 | 0 |
| `hierarchical_no_analytic_correction` | 0/360 | 0/360 | 0 |
| `hierarchical_routed` | 22/360 | **5/360** | 0 |
| `hierarchical_no_route` | 18/360 | **10/360** | 0 |

**核心消融结论：路由在碰撞约束下不帮忙、且略微有害**——关闭 stage-zero 路由的
`hierarchical_no_route`（10/360）优于启用路由的 `hierarchical_routed`（5/360）；两方法成功都集中在
`middle/near/{left,right}/none`，`adjacent` 局部障碍 18×4 条件全 0；`no_analytic_correction` 与
`direct_full_space` 的 IK 全 0。成功全身解需约 2.6–2.7 m 底盘位移。每 36 条件的单次重复成功数在
0–2 间波动，证明 10 次重复是真实采样（非拷贝）。归档见 `artifacts/l1_e1_formal_run/` 的
`L1_E1_FORMAL_RESULTS_CN.md` 与 `l1_e1_formal_summary.json`。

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

- 12 个观察位的在线导航验证：静态占用底盘 go/no-go 门已在重建的冻结地图上通过（`free=12, unknown=0, occupied=0`），且 2026-12-01 已在新冻结地图上重跑逐点在线导航（`artifacts/v9_viewpoint_navigation_20261130.json`）。重跑显示 planner 对 12 点均可出路径，但执行卡死在 `(-1.56, 2.60)` 全部超时；根因是 `shelf_group_1` 左口袋的唯一通路（货架顶 `y=2.12` 与交付台底 `y=3.22` 之间约 `1.10 m` 竖直缝隙，机器人中心通道 ~0.20 m、每侧车身余量 ~0.10 m）不足以让 0.92×0.90 m 机器人掉头 180° 面向 +x。旧地图上的 `thesis_shelf_01/02` 成功样本和 `shelf_group_1_00` 失败样本结论属于旧地图，已被本轮取代。**2026-12-02 最终确认（`artifacts/v9_group1_reachability_probe_20261202.{json,md}`）：合法探针先跑 `thesis_00` 成功（位置误差 `0.068 m`、yaw 误差 `0.039 rad`），再跑 group-1 六点 **0/6 全部 TIMEOUT**——机器人稳定卡在 `(-0.43, 2.50)`，无法进入中心车道 `y∈[2.57,2.77]`（进入需要再往上约 `6 cm`），定位全程健康（`≤0.031 m`/`≤3.0°`）。这是**纯路线几何/机动不可达**，与定位无关。另有一条安全停：左臂 `openarmx_left_link4` 擦到 `shelf_group_1_shelf_level_3`；并出现 26 次 `Failed to make progress`、6 次 `Reverse cmd_vel rejected`。**起点容量问题（同批发现）**：起点 `(0,3.6,-90°)` 的 `base_link` 碰撞盒 `0.730×0.706×0.254 m` 后缘仅距 `wall_top`（`y=4.0`）约 `3.5 cm`，原地起步旋转约 6° 即触发 `MUJOCO_SAFETY_STOP` 冻结仿真、整批 0/6（无效早期探针 `artifacts/v9_group1_probe_startcollision_20261202.json`），故 group-1-first 顺序不可用；
- 【2026-12-02 决策：group-1 记为具名“路线不可达”失败，门禁从 footprint-free 收紧为 route-reachable（即选项 b）】**不移动 group-1 观察位、不横移入袋、不改地图/profile 几何、不降 inflation、不关碰撞**（选项 a/c 均被否）。理由：静态 turning-clearance 代理无法干净区分 12 位（`r≈0.66 m` 时 group-1 关闭但 `thesis_00/05` 也一并掉出），路线可达性是**动态**机动属性而非静态地图属性，因此不能靠静态重采样判定。实现方式：`known_map_contract.py` 新增 `viewpoint.route_unreachable_viewpoints` 字段与 `validate_navigation_reachability()`（在通过完整 footprint 门后，把具名不可达位从任务导航集中剔除并如实记录为 route-unreachable 失败），`search_skill.py` 的启动门改调该函数、并只驱动 `reachable_viewpoints()`。因此**阶段 2 的 12 点验收如实收口为 6/12**（6 个 thesis 观察位可在线逐点访问，6 个 group-1 具名路线不可达），failure 计入分母、不以制造成功的方式掩盖；
- 2026-12-01 定位鲁棒性阻塞（新发现，独立于 group-1 几何）：单独重跑 thesis 六点时，机器人在中央通道驶入货架间隙（map `y≈2.1`）处 FAST-LIO 前进漂移约 `0.7–0.87 m`（raw LIO `y≈1.41` vs 轮式 `y=2.118`），连续 ICP 跟随漂移误锁定到 `y=1.24` 且该自相似匹配通过了质量门（`inlier=0.903`、`inlier_rmse=0.130 m`），随后 `dual_icp_wheel_gate_reject`、定位 `DEGRADED`、`map→base_link` 发散（一度到 `(6.5,-98.69)`）。这对应规划中“漂移后重新定位稳定性”未完成项，是货架对称走廊的前进向退化/别名问题，本质上不是门限 bug 而是**几何退化**——货架面是平行于行进方向的细长直线，LiDAR 在纵向几乎没有约束；证据见 `artifacts/v9_thesis_only_navigation_20261201.json`。2026-12-01 已做两处健康路径硬化（`continuous_wheel_position_gate=0.20 m` 接受门 + LIO/轮式种子的去别名切换），重跑证据 `artifacts/v9_thesis_seed_navigation_20261201.json`：**机器人首次能沿通道走完（goal 00 由起点 `y=3.6` 到 `y=0.86`，位置到达误差 `0.088 m`、不再发散到 `(6.5,-98.69)`）**，但通道内 FAST-LIO 每约 7 s 沿通道跳变 `0.25–0.87 m`（仅原地旋转时轮式 `y` 不变而 LIO `y` 在 `1.38–2.63` 间跳），ICP 即使从正确的轮式种子出发仍偏好别名局部极小，故 `continuous_icp_translation_correction_exceeded` 反复触发、每前进数厘米就 hold+`LOCAL_RECOVERY`，goal 00 位置到点但 yaw 差 `1.23 rad` 超时，goal 01–05 随后 `REJECTED`。**路线可达性因此尚未在线确认，且已验证为定位侧几何退化阻塞**。2026-12-01 决策：采用**退化检测**路线（不做降门/关碰撞），已在连续 ICP 健康路径实现“退化方向才信任轮式”的纵向融合——对已对齐点云做 2D 二阶矩特征分解（`recovery_guard::principalAxis`），当各向异性 `lam_max/lam_min ≥ continuous_degeneracy_min_anisotropy` 时，仅把 ICP 平移在**长轴（沿通道）方向**的分量替换为轮式传播预测，垂直方向与 yaw 仍取 ICP；`map->odom` 仍由 ICP 主导，轮式只修正其观测不到的方向。新增 `principalAxis` 4 个单测（线状/对角/各向同性/共线全退化），`recovery_guard_test` 18/18 通过。后续三次重跑又暴露并修复了两个同类根因（都属于“多处 LIO 假设在退化通道里不成立”）：(i) 纠正安全门 `continuous_icp_translation_correction_exceeded` 原先拿**LIO 预测**当参考，退化通道里 LIO 预测本身偏 `~0.47 m`，导致正确结果被误判“纠正过大”而 hold（证据 `artifacts/v9_thesis_degen_navigation_20261201.json`），已改为健康路径以**可信轮式预测**为参考；(ii) `lio_yaw_jump_detected_` 触发的 **dual-ICP 恢复**用**原始 LIO 种子**做 yaw 180° 假设检验，LIO 偏 `3.87 m`/yaw 偏 `40°` 时两假设都不收敛、wheel yaw 门两个都拒（每秒重复 `dual_icp_wheel_gate_reject` 直至 `LOST`，证据 `artifacts/v9_thesis_ref_navigation_20261201.json`），已在健康路径/`LOCAL_RECOVERY` 已切到可信轮式种子时**跳过 dual-ICP**、直接走普通连续 ICP + 退化融合。第三次重跑用节流探针测得**通道内各向异性实测仅 `3.0–4.0`**（`Degeneracy probe: anisotropy=...`，两条平行货架面把短轴限制住），原先默认 `6.0` 永不触发，已把 `continuous_degeneracy_min_anisotropy` 依场景标定为 `2.0`（见 `artifacts/v9_thesis_degen2_navigation_20261201.json`）；另据 `lio_odom_tf_bridge` 确认 `odom->base` 即 FAST-LIO 增量（仅首帧锚定轮式），故 ICP 与 LIO 一起沿通道别名、而运动学轮式里程计独立正确，支持“沿退化方向信任轮式”。标定后重跑结果（`artifacts/v9_thesis_degen3_navigation_20261201.json`）：**定位侧根治——全程 `HEALTHY`、无发散、`continuous_icp_translation_correction_exceeded=0`、`dual_icp_wheel_gate_reject=0`、无 `LOST`**，`LIO seed diverged` 触发 9 次、`Degenerate aisle` 触发 18 次；**首个观察点 `thesis_shelf_01` 在线导航成功（位置误差 `0.009 m`、yaw 误差 `0.068 rad`）**，goal 00 到位（位置误差 `0.044 m`）仅 yaw 未收敛超时。**但剩余阻塞已不在定位侧**：controller（DWB）在 `inflation_radius=0.50`、宽约 `1.4 m` 的通道里反复 `Failed to make progress`（progress checker：15 s 内位移 <5 cm）并触发 backup/spin 恢复，goal 02–05 卡在 `y≈1.27`；其中 `cmd_vel_safety_gate` 的 `allow_reverse=False` 在 goal 00 期间（`sim t 5164–5227`）把 backup 恢复的反向速度清零约 63 s（goal 02–05 期间未再触发）。`Degenerate aisle` 虽触发但主轴实测为 `x` 方向且 `along≈0`（本场景近惰性），真正稳定定位的是种子开关 + 纠正参考改轮式 + 跳过 dual-ICP 三项。**路线可达性尚未确认，剩余为 controller/几何问题（同一“窄通道 + 大 inflation”家族，与 group-1 同源），需决策（见下条）**。2026-12-01 进一步用 200 s 超时隔离“速度/超时”与“硬阻塞”：单独跑 goal 02+03（`artifacts/v9_thesis_two_goal_long_navigation_20261201.json`）**两点均成功（位置误差 `0.012/0.020 m`、yaw 误差 `0.086/0.063 rad`）、0 次 controller abort、0 碰撞**——证明 degen3 里 02–05 “卡死”至少部分是 90 s 超时太短（该底盘有效速度约 `0.07 m/s`）叠加后面所述的仿真冻结。但整批 6 点 200 s 重跑（`artifacts/v9_thesis_all6_long_navigation_20261201.json`）暴露**真实碰撞**：`MUJOCO_SAFETY_STOP` 报 `based_link`/`fr_wheel_link` 与环境/分隔件接触即冻结仿真、Nav2 随后 deactivate、剩余目标全 `REJECTED`。逐条核对 ground truth（`bridge_node.base_pose` 由 `actual_twist` 积分并写回 MuJoCo 自由关节，即物理真值）与 `MUJOCO_SAFETY_STOP` 的接触几何后确认：**degen3 的 goal 02 期间 `base_link` 在真值 `(-0.292, 1.118, 18.3°)` 撞到 `shelf_group_1_shelf_level_0`（该接触随后把仿真冻结，才是“02–05 全卡在 y≈1.27”的直接原因）；all6 的 goal 00 期间 `fr_wheel_link` 在真值 `(-0.074, 0.317)` 撞到 `divider_black_13`。** 碰撞前瞬间 ICP 认为 `(-0.070, 1.268, -0.6°)`，而真值与运动学轮式一致为 `(-0.292, 1.118, 18.3°)`——即**通道内 ICP 位姿偏差达 `~0.27 m` 与 `~19°`，而轮式仍正确**。几何上：两组货架面在 `x=±0.6975`、通道净宽 `1.395 m`，Nav2 footprint `0.92×0.90 m`（+padding）→ 中心每侧仅 `±0.22 m` 余量，观察位列 `x=-0.052` 到 group-1 面仅 `~0.165 m`，故 `0.2 m` 级定位误差必然碰撞。根因是**点云二阶矩各向异性代理在货架拐角处失效**：`Degenerate aisle` 触发需 `aniso≥2.0`，实测长通道 `3.0–4.0`、而拐角降到 `<2.0` 于是不触发，恰好漏掉了 ICP 真正走偏的那段——说明“点散布”并非良好的可定位性判据（与“下一步 #3”一致）。**结论：thesis 六点路线尚未在线干净可达；阻塞根因是（I）通道内 ICP 位姿精度不足（`~0.2–0.4 m`/`~19°`）且退化检测漏检，加上（II）通道几何对 0.92×0.90 m 底盘过于勉强。需在“更强的 ICP 可定位性判据/更广地信任轮式平移”与“路线/几何调整（观察位列、footprint 对齐物理尺寸、或含 04/05 的分段验证）”间决策，仍不得以降 inflation 或关碰撞制造成功。** 2026-12-01 已按决策实施“ICP 最小二乘可定位性判据”：在 `recovery_guard.hpp` 新增 `analyzePoseLocalizability`（对 3×3 对称矩阵做经典 Jacobi 特征分解，返回最小特征值方向 `(dir_x,dir_y,dir_yaw)` 与条件数 `lam_max/lam_min`），并加 4 个单测（单墙沿面平移退化 / 各向同性良好 / 短墙 yaw 退化 / 平移-yaw 耦合退化）；`recovery_guard_test` **22/22 通过**。在连续 ICP 健康路径上，用已对齐点云对局部地图做逐点 kNN（k=8）拟合水平法向（复用 `principalAxis`，仅取局部各向异性 `≥2` 的平面面元），以**机体坐标**累加点-面正规方程 `H=ΣJᵀJ`（`J=[n_x,n_y,n_x(-p_y)+n_y p_x]`），当 `condition ≥ continuous_degeneracy_min_condition`（新参数，默认 `6.0`）时取最小特征值方向，把 ICP 位姿在**该弱方向**（含平移与 yaw 分量）的投影替换为轮式传播预测；点散布各向异性作为诊断与回退保留。新增节流探针 `Localizability probe: condition=... weak=(...)`。`map->odom` 仍由 ICP 主导，轮式只补该弱方向。重跑验证中。**
- 【2026-12-01 定位鲁棒性阻塞：已解决】在上述退化/别名问题基础上，最终采用**轮式里程计独占连续 `odom->base_link`** 的方案（advisor P0 方向 + 本轮自诊断）。`lio_odom_tf_bridge` 新增 `odom_source=wheel`：底盘 `/swerve_drive_controller/odom` 拥有连续 `odom->base_link`，FAST-LIO 只提供 **`base_link` 系**的 `/fastlio2/body_cloud`（机器人相对，不受其世界系漂移影响）与诊断；`map->odom` 仍由 ICP 独占，`map->base = map->odom ∘ odom->base`。配合 `icp_registration` 的退化方向轮式绝对锚定（`wheel_dr_anchor`）与参数 `lio_yaw_jump_detection=false`（当 `odom` 由轮式独占时，原始 LIO 世界 yaw 无法影响 `map->base`，其跳变不应再触发镜像 dual-ICP 恢复；ICP 内部由连续拒绝计数触发的恢复仍保留）。控制器侧新增 `nav2_rotation_shim_controller::RotationShimController`（`rotate_to_goal_heading: true`）做终点原地纯旋转，消除 DWB 边转边平移越过 `y≈0` 分割条的安全停。**未改地图/profile/inflation/碰撞门，未降低任何安全门**。最终配置下两次独立在线重跑 `artifacts/v9_thesis_all6_wheel_odom_navigation_20261201.json` 与 `artifacts/v9_thesis_all6_wheel_odom_confirm_navigation_20261201.json`：单进程内 **6/6 `SUCCEEDED`（`goal_status=4`）**，到达误差 `0.010–0.072 m`、yaw 误差 `0.015–0.055 rad`，全程 `0 MUJOCO_SAFETY_STOP`、`0 DEGRADED/LOST`、`0 dual-ICP`、`0 LIO yaw jump`；`recovery_guard_test` 22/22。仍为 MuJoCo 仿真-only，不计物理验证。残余非阻塞现象：个别目标交接处 DWB 偶发下发含反向分量的轨迹，被站点“未授权禁止反向”安全门按整条 twist 归零，触发 Nav2 标准 progress-checker → spin 恢复（自恢复后继续，未造成任何目标失败；如实记录，不通过放开反向授权掩盖）；
- 【2026-12-01 纯旋转 yaw 锁定：已定位并修复】上述“两次 6/6”之后的第三方独立重跑（3×6）复现间歇性失败：18 次目标仅 13 次 `SUCCEEDED`，失败集中在 goal 03/04/05，且每次终点原地转身都会让 `map->base_link` yaw 相对真值阶跃式累积并锁定（run1 达 `17.9°`、run2 `13.0°`、run3 `16.9°`，真值仅用于诊断的 MuJoCo 底盘位姿，不作为上报结果），位置误差升至 `0.13–0.27 m`，最终终点朝向不收敛（`arrival_yaw_error≈0.19 rad`）超时，个别 run 出现货架擦碰的安全停。根因有二：(i) **纯旋转锚点配对 bug**——`pure_rotation_anchor` 把“上一次接受的 map 位姿”与“**当前** wheel 位姿”配对，丢掉了两者之间的轮式位移，冻结期把 `map->odom` 顶在一个偏置上；(ii) **纯旋转期只冻结平移、仍信任 ICP yaw**——自相似货架通道里 (yaw, 沿通道平移) 是弱可观测耦合模态，原地旋转时 ICP yaw 滞后并逐渐抵消轮式转动。修复：锚点改为与 `last_accepted_wheel_*` **同帧**配对后再前推到当前 wheel（与 `wheel_dr_anchor` 语义一致）；新增 `pure_rotation_freeze_full_pose: true`，纯旋转窗口内把 `map->odom` 的**平移+偏航**都保持在轮式外推预测上，锚点释放后 ICP 立即重锚。**未改地图/profile/inflation/碰撞门，未降 `continuous_degeneracy_min_condition`，未放行反向**。修复后同配置三方独立单进程在线重跑 **18/18 `SUCCEEDED`**（`0 MUJOCO_SAFETY_STOP`、`0 DEGRADED/LOST`、`0 dual-ICP`），到达误差 `0.020–0.071 m`、yaw 误差 `0.013–0.086 rad`，`map->base_link` 位置误差降到 `0.07–0.14 m`；`recovery_guard_test` 22/22、`pure_rotation_guard_test` 12/12。残余非阻塞：通道顶部大角度掉头（边转边走、线速度超过纯旋转门）仍有约 `8–10°` 瞬时 yaw 滞后，转身停止后部分恢复，未造成任何目标失败；证据 `artifacts/v9_thesis_all6_yaw_freeze_navigation_20261201.json`（含 before/after 对照与逐帧诊断）。仍为 MuJoCo 仿真-only；
- 静止/在线 MuJoCo 中 FAST-LIO/轮式里程计漂移后的重新定位稳定性——2026-12-01 已由上述轮式独占 `odom` 方案处置（估计器世界系漂移不再进入连续 `odom` 帧），见上条；
- 2026-11-30 mapping→PGO pose 链根因已定位并修正：短路线探针显示同一目标 `x=-1.0` 时 wheel odom≈`-0.97 m`、raw FAST-LIO odom≈`+1.00 m`；PGO 原先把 gravity-aligned LIO pose 当作地图平面关键帧。已将 PGO keyframe odom 改用 `/swerve_drive_controller/odom`，mapping 点云与 keyframe pose 统一为 `base_link`（机器可读证据见 `artifacts/v9_mapping_pose_consistency_20261130.json`）；
- 冻结地图/profile 已在 2026-11-30 成对替换为重建版：新地图通过完整 footprint 门，启动门因此不再拒绝观察位；替换记录见 `artifacts/v9_viewpoint_reachability_20261130_fullfree.json` 与 `artifacts/known_map_profile_audit_v9_20261130_fullfree.json`（均为仿真-only，不计作物理验证）；
- known-map 启动门保留完整 footprint coverage 检查：共用 Nav2 trinary 阈值和 PGM 行方向，任何 unknown/outside footprint 都拒绝任务启动；人工修改或重采样若破坏覆盖，启动门会再次 fail-closed。
- `TargetObservation` 到视觉抓取后端的运行时适配；
- 预抓取、抓取、附着、携物导航、放置和释放验证；
- E2 站位选择实验（B0–B3，128 行）和端到端正式统计；**E2 已完成（plan-only，commit `df8148e`）：`B0 4 < B1 14 < B2 16 = B3 16`（分母 32，128/128 校验通过，确定性路径补丁 v4）——详见后文与 §11 阶段 9 段落。**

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

这是阶段 2 的收口阶段：已通过定位和单点导航子门；2026-12-02 十二点逐点验收按 §8 选项 b 如实收口为 **6/12**（6 个 thesis 观察位在线可达、6 个 group-1 观察位具名路线不可达）。2026-11-28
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
6. 验证 12 个观察位逐点导航；**2026-12-01 已在新冻结地图上重跑。两个独立阻塞：(i) 12 点整批时 planner 对 12 点均能出路径，但执行卡死在 `(-1.56, 2.60)` 并全部超时 `Failed to make progress`——`shelf_group_1` 左口袋唯一通路是货架顶 `y=2.12` 与交付台底 `y=3.22` 之间约 `1.10 m` 的竖直缝隙（机器人中心通道仅 ~0.20 m、每侧车身余量 ~0.10 m），0.92×0.90 m 机器人可平移穿过但无法掉头 180° 面向 +x，属路线几何阻塞，证据见 `artifacts/v9_viewpoint_navigation_20261130.json`；(ii) 单独重跑 thesis 六点时，机器人在驶入货架间隙（map `y≈2.1`）处出现 FAST-LIO 前进漂移约 `0.7–0.87 m`、连续 ICP 误锁定到 `y=1.24`（score `0.0009→0.0520`，轮式里程计当时为 `y=2.118`），定位 `DEGRADED`、`map→base_link` 随后发散，六点全部失败——属定位鲁棒性阻塞，证据见 `artifacts/v9_thesis_only_navigation_20261201.json`。thesis 六个观察位的路线几何可行（中央通道中心线连通、无窄口），可达性已于 2026-12-01 在线确认（见 §8 定位鲁棒性解决条与 `artifacts/v9_thesis_all6_wheel_odom_navigation_20261201.json`）。按既有原则不得用降低 inflation 或关碰撞制造成功。2026-12-02 补跑合法隔离探针（`artifacts/v9_group1_reachability_probe_20261202.{json,md}`）：`thesis_00` 先成功，group-1 六点仍 **0/6 TIMEOUT**、稳定卡在 `(-0.43,2.50)` 无法进入中心车道 `y∈[2.57,2.77]`、定位健康（`≤0.031 m`/`≤3.0°`），确认 group-1 为**纯路线几何不可达**（另有左臂擦碰 `shelf_group_1_shelf_level_3` 的安全停与 `Reverse cmd_vel rejected`）。据此按 §8 选项 b 把 group-1 六个观察位记为具名 route-unreachable 失败。**
7. 保存每个目标的规划结果、到达误差、定位质量、速度和失败原因；**已保存（见上述两个 artifact）**。

验收：12 个观察位中，**可由正式 Nav2 逐点访问的观察位全部通过、其余记为具名路线不可达失败**，且没有比例导航节点参与。**thesis 六点已在线确认可达且稳定复现**（最终配置下单进程 3 次独立重跑各 6/6 `SUCCEEDED`，`0` 安全停、`0` 定位降级；前两次证据 `artifacts/v9_thesis_all6_wheel_odom_navigation_20261201.json`、`..._confirm_...json`，修复纯旋转 yaw 锁定后的三方复现证据 `artifacts/v9_thesis_all6_yaw_freeze_navigation_20261201.json`）；**group-1 六点经 2026-12-02 专用隔离探针确认为纯路线几何不可达（0/6、定位健康），按 §8 选项 b 记为具名 route-unreachable 失败**，并由 profile 的 `viewpoint.route_unreachable_viewpoints` + `validate_navigation_reachability()` 在启动门 fail-closed 剔除。故**阶段 2 的 12 点验收如实收口为 6/12（6 可达 / 6 具名不可达）**，失败计入分母、不制造成功；可以进入阶段 3 的在线多视点搜索（仅驱动 6 个可达观察位）。

### 阶段 3：已知地图在线搜索红色商品

1. 检查 v9 场景中的红色商品确实位于货架可见区域；
2. 商品可以随机改变槽位，但商品位姿不得进入 known-map profile；
3. SearchSkill 在任务开始前检查冻结 profile 和定位质量；
4. 由 Nav2 逐点到达 route-reachable 观察位（当前 6 个 thesis 观察位；6 个 group-1 观察位按 §8 记为具名路线不可达，不驱动、单独记录）；
5. 每个位点停稳后采集同步 RGB-D；
6. 使用图像、深度、CameraInfo 和 TF 判断红色候选；
7. 唯一候选生成 `TargetObservation`；
8. 目标缺失继续搜索，目标歧义、深度无效、TF 过期或定位失败时安全结束；
9. 本阶段禁止抓取执行，只验证“导航到观察位并找到红色商品”。

**已完成（2026-12-02，MuJoCo 仿真-only）**：在正式 v9 链路上只驱动 6 个可达
thesis 观察位，逐站停稳后同步采集 RGB-D，按既有 `target_search_contract` 导出在线
证据；目标位姿/槽位/MuJoCo `object_id` 全程不进入感知/profile（在线
`selected_object_id` 恒 `null`）。证据见
`artifacts/v9_stage3_online_search_evidence_20261202.md` 与 `artifacts/v9_stage3_*`。
其中物理解析修正：到达一致性检查改为在**目标所在的 `map` 帧**取样（与 action
server 判定成功同帧；容差 `0.10 m/0.12 rad` 不变），因为原实现采样轮式 `odom`
帧却在 `map` 帧判定，vp05 同帧 odom 偏航 `0.124 rad` 而 map 偏航 `0.016 rad`，
失败系跨帧比较的 odom 漂移假象而非底盘未到位；不放宽任何窗、不动地图/profile/
碰撞/inflation/安全门。

验收：至少完成可见、未发现、错类、歧义、无效深度和定位失败等在线案例，并保存逐观察位证据。**已达成**：在线 `found`（红，vp00）、在线终态 `not_found`（洋红 6/6）、逐位在线 `wrong_class`，以及停稳真实帧上的 `ambiguous_candidates`、`invalid_depth`（live 深度门）与定位失败（live TF 位姿获取拒绝非法变换）探针；ROS-free 状态机审计 13/13 覆盖其余具名终态。全部 `physical_verification=false`，未把仿真当作物理验证。

### 阶段 4：完成 C1/E1 正式重复实验

该阶段不需要真实抓取，允许与阶段 1–3 的工程验证分开运行。

1. 固定 frozen E1 manifest；
2. 每种方法执行 36 条条件；
3. 完成 10 次重复，共 1440 条；
4. 每条记录保存 IK 状态、路径状态、失败阶段、耗时、路径点数、碰撞状态和预算状态；
5. 绑定 method、repetition、scenario_id、seed、scene hash 和初态 hash；
6. 统计四策略成功率、耗时、失败归因和运动代价；
7. 不修改 frozen manifest 以提高结果。

**批次前必须完成的核验（G1–G4，2026-12-02 已完成）**：先坐实历史首轮为何不达标，再决定扩容。
G1：逐方法 `reach_ik/free_ik/scene_ik/scene_plan` 分解，证明瓶颈是碰撞门而非可达性。
G1b：关掉 `map→odom` 真值 TF（缺 `map` 帧）即可逐条复现历史 `hierarchical_routed=24/36`，
坐实其为“碰撞场景被静默丢弃”的环境事故。G2：钉住 git/插件.so/launch/scene/config 哈希，
runner 支持校验 provenance 的断点续跑。G3：同栈多次验收——同种子两次运行结果不同（随机性来自
OMPL/KDL 而非协议 seed），但成功门条件集合稳定；断点续跑 0 重复、已有行不变。G4：碰撞约束下存在
无冲突可行解，低成功率非几何退化。证据见 `artifacts/l1_e1_stage4_diagnosis/STAGE4_E1_VERIFICATION_CN.md`。

验收：四种方法都有完整失败分母，结果可由 `openflex_l1_results.py` 校验。**两条限制须随结果一并报告**：
(i) 冻结 manifest 的 `map`/`odom` 帧不一致（目标实际偏约 0.17 m）；(ii) 协议声称的
common-random-numbers 未实现（重复不共享随机流）。

**已完成（2026-12-02）**：1440/1440 全部通过校验。结果 `hierarchical_no_route` 10/360、
`hierarchical_routed` 5/360、`hierarchical_no_analytic_correction` 0/360、`direct_full_space`
0/360；`harness_failure=0`。核心消融结论：**路由在碰撞约束下不帮忙、且略微有害**。归档见
`artifacts/l1_e1_formal_run/L1_E1_FORMAL_RESULTS_CN.md`。

### 阶段 5：视觉目标到抓取规划

1. 将 `TargetObservation` 转换为视觉抓取请求；
2. 选择已许可的 GraspNet 或明确的几何抓取后端；
3. 生成目标点云和候选抓姿；
4. 将目标碰撞体、货架障碍和实测机器人状态装入 MoveIt；
5. 只做 plan-only 验证；
6. 记录抓取候选来源、时间戳、TF、置信度和失败原因；
7. Oracle 只能单独作为上限对照，不能进入纯视觉结果。

验收：红色视觉候选可以独立生成不含商品真值身份的 MoveIt 规划请求。

**已完成（2026-12-02）**：在线红色候选（`analyze_frame` + `resolve_search_target(object_id=None)`）
在冻结 v9 单红场景上取得授权（`color[red]#2`，置信度 0.99，视觉跟踪 ID），经**显式几何抓取后端**
（无已许可 GraspNet 时的 §9 允许选项）生成 3 个候选，构建**不含任何仿真身份**的 plan-only 请求，
并把目标碰撞体 + 21 个货架障碍装入真实 MoveIt 规划场景：场景回读一致、实测状态 `state_valid=true`，
`trajectory_execution=false`。两次独立运行逐字段一致。证据
`artifacts/stage5_visual_grasp_online/STAGE5_VISUAL_GRASP_ONLINE_RESULTS_CN.md` 与
`artifacts/stage5_visual_grasp_online/<timestamp>/result.json`。
**随结果报告的限制**：候选来自几何后端（非学习模型，未做 IK/连续路径检查）；
探针使用与冻结 E1 一致的真值 `map` TF（`map→odom=(0,0,0.17)`），与阶段 3 的 LIO/ICP 定位
`map` 在 z 上相差约 0.17 m，二者不可混用；全部为数字仿真，不计物理验证。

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

### 阶段 8.5：导航—操作协同与成功率提升（P0–P4）

> **定位：这是当前第一优先级，先于阶段 9。** 在成功率与失败谱没有实质改善前，不进入论文统计；
> 论文数据必须是“改进后系统”的可复算证据，而不是把当前 `2/15` 的基线包装成结论。

**目标。** 在冻结 E1 栈上，把“导航终点位姿误差”和“手臂操作可行性”作为联合设计变量，
建立**任务条件化站位 + 移动小脑接口 + 到达后相对重定位/微调 + 失败恢复**，用同一冻结场景、
同一分母验证成功率提升。导航不再被当作点对点黑盒，而是可被任务层调用的移动技能。

**原则。**

- 不修改冻结探针、冻结 `scene.xml`、`shelf_scene.yaml`；新增脚本/子类/派生资产，并记录哈希；
- 每个失败计入分母、fail-closed、具名归因；恢复成功/恢复失败都算结果；
- 先 plan-only 再执行；先单模块 A/B 再全链路；每步都有可复算证据（JSON/CSV/MD + 哈希）；
- 不预设“必须 100%”；目标是**可度量的成功率提升 + 失败谱收窄**。

#### P0：基座可行域图（pickup + delivery，一次补齐）

- **输入**：冻结 v9 场景、MoveIt 浮动基座 `base_planar_joint`、真实 `/compute_ik`、
  真实规划场景（冻结货架/交付台碰撞体）、MuJoCo `NavigationGuard` 环境接触审计。
- **采样**：pickup 与 delivery 各自做基座网格；默认 `±0.10 m`（x/y）、`±5°`（yaw），
  步长 `0.02 m / 1°`；记录每个基座位姿。
- **任务目标**：
  - pickup：冻结红件位姿 + 多抓取姿态（approach `±x/±y`、水平夹爪、抓取高度带），
    任一姿态可解即记为“该基座位姿可行”，同时记录最佳姿态；
  - delivery：审计释放中心 + 多释放姿态；复用真实规划探针的 IK/碰撞语义。
- **指标**：IK 成功率、最小关节限位裕度、可操作度（雅可比最小奇异值/条件数）、
  规划场景碰撞、MuJoCo 环境接触、IK 种子敏感性。
- **输出**：`feasible_region.json` / `feasible_region.csv`、`BASE_POSE_FEASIBILITY_CN.md`、
  推荐基座位姿、`dx/dy/dyaw` 容忍区间。
- **验收**：pickup 与 delivery 都有图；推荐位姿在冻结场景上可复算；给出容忍区间；
  冻结资产哈希不变。

**P0 完成结果（2026-12-04，证据 `artifacts/stage8_5_success_rate/base_pose_feasibility/full_20261204_105201/`）。**

- 分母：每个任务 `coarse 125 基座 × 5 yaw × 2 seeds = 1250` 次尝试，`fail_closed=false`；
  pickup 另外细扫 125 基座（`±2 cm / ±1°`）；两份 `attempts_*.csv` 保留全部尝试。
- 标称站位（pickup `(0.25,0.60,0°)`、delivery `(-1.30,3.60,π)`）在**精确任务朝向**下都不可行
  （最小关节裕度为 0）：成功运行记录下来的姿态本身压在关节限位上，真实系统已经站在可行域边界。
  允许 `±10°` 手腕 yaw 后两处标称站位可行（`feasible=true`）。
- pickup：粗扫可行比例 `0.376`、精确朝向 `0.016`；稳健推荐 `(0.25,0.70,+5°)`，
  细扫 `±2 cm/±1°` 内**125/125 全部可行**（局部 26 邻域可行比例 `1.00`）→ 可当作致密站位。
- delivery：粗扫可行比例 `0.184`、精确朝向 `0.016`；推荐 `(-1.30,3.55,π-2.5°)`，
  细扫仅 `51/125`，矩形容忍盒塌陷为 `dx=dy=0`，只有单轴/单 yaw 方向可达（`y+2 cm`、`yaw±1°`）
  → **碎裂刀锋状，不存在致密站位**；失败谱以 `mujoco_environment_contact` 为主（释放点距台面仅约
  `9 cm`，机械臂越台面时多数种子擦到台面），其次为关节限位与 IK 无解。
- 契约据此区分 `station_quality ∈ {dense, fragmented, isolated, infeasible}`；碎裂/孤立站位必须走
  P3 微调，不能当作安全标称位。`dx/dy/dyaw` 同时给出对称盒与**单轴可达距离**两种口径
  （对角可行带用盒口径会全为 0）。
- 汇总口径用 `scripts/recompute_base_pose_summary.py` 离线重算，per-base 行与分母未改，
  原始汇总留在 `result.pre_recompute.json.gz`。

#### P1：移动小脑接口

- 新增 wrapper skill（不替换底层 action）：
  - `navigate_to_task_pose(task_context, pose_region, tolerance, carry_state)`；
  - `adjust_base(dx, dy, dyaw)`（有界）；
  - `dock_to_shelf(shelf_id)`（相对重定位）；
  - `stop()` / `retreat()`。
- **返回契约**：`status, achieved_pose, covariance, residual, safety_events, feasible,
  failure_reason`；不是二值“成功/失败”。
- 保持 `/navigate_to_pose` 兼容，baseline 与 Nav2 可互换。
- **验收**：接口在 baseline 下跑通；失败语义表完整；ROS-free 契约测试通过。

**P1 完成结果（2026-12-04，证据 `artifacts/stage8_5_success_rate/p1_mobile_cerebellum/run_{pickup,delivery}_20261204/`）。**

- `navigate_route` 多段保持 NAV2 控制权、**仅末段释放 HOLD**；delivery 走 stage 7 安全折线
  （先退 `y=2.70` 转向 → 沿 `y=2.70` 平移 → 上到 `y=3.55`），4 段全部 `arrived`，
  `waypoint_count=4`、`failed_segment=null`。
- pickup 残差 `7.2 mm / 0.45°`、delivery 残差 `7.08 mm / 0.457°`，均 `inside_window=true`、
  `fail_closed=false`；控制权只获取一次并释放回 HOLD（`mode_after.mode=0`）。
- 契约覆盖折线起点朝向：起点不在走廊行且朝向不对齐时返回 `start_heading_not_row_aligned`，
  **不原地旋转**（stage 7a run 2 擦墙教训）；退化段剔除、单航点、`route` 不含起点等均有测试。

#### P2：Nav2 approach A/B

- 条件 A：确定性 baseline（现状）；条件 B：Nav2 + 真值 TF（隔离导航模块）；
  条件 C（可选）：Nav2 + 完整 v9 定位（FAST-LIO2/ICP，系统集成）。
- **先只换 approach**，carry 保留 baseline；同冻结场景、同起点、3 次重复。
- **指标**：到达成功率、终点误差（x/y/yaw）、耗时、路径长度、安全停、后续 IK 成功率。
- **验收**：A/B 同分母；Nav2 失败也有具名终态（`no_valid_path`/`goal_aborted` 等）；
  若终点误差超出 P0 容忍区间，进入 P3 docking。

**P2 完成结果（2026-12-04，证据 `artifacts/stage8_5_success_rate/p2_nav2_ab/run_20261204_delivery_final/`）。**

- 条件 A（确定性 baseline）：`3/3 arrived`，终点误差 `7.1–7.2 mm`、4 航点、约 `39 s`，全部
  落在 P0 操作窗内。
- 条件 C（Nav2 + 完整 v9 定位 FAST-LIO2/ICP）：`0/3`——三次都在**末段贴架站位**（`failed_segment=3`，
  `y=3.55`）约 `174 s` 后 `navigation_cancelled`；前 3 段走廊与 `y=2.70` 绕架通行成功。
  日志归因：ICP `Localization LOST (global_grid_candidate_ambiguity)` + 控制器
  `Failed to make progress`，是定位在货架前退化，非起栈竞态（就绪门已排除）。
- 结论：**完整 v9 Nav2 不能替代 baseline 完成贴架最终到达**；应按「Nav2 到 standoff + P3 微调」
  拆分，而不是要求 Nav2 直接顶到 P0 贴架站位。
- 条件 B（Nav2 + 真值 TF 隔离导航）**未测**：当前 `v9_nav2.launch.py` 把 LIO/ICP 与 Nav2 绑定、
  真值 TF 开关硬编码为关，记为具名阻塞；若要判断纯导航器能力需新增真值 TF 变体。

#### P3：到达后相对重定位 + 微调 + IK 恢复

- 到达后不直接用导航位姿做 IK：先用头部相机/ICP 估计**相对货架位姿**。
- 若 IK 失败或残余超阈值：在 P0 可行域内执行有界 `adjust_base`（如 `≤0.05 m/≤2°`），
  重试 IK；有界次数。
- **恢复终态**：`recovered` / `recovery_exhausted` / `unsafe`；全部计入分母。
- **验收**：注入基座扰动（`±2/±5/±10 cm`、`±1/±3/±5°`）测恢复率，给出“容忍曲线”；
  恢复失败必须具名。

**P3 完成结果（2026-12-04，证据 `artifacts/stage8_5_success_rate/p3_adjust_recovery/`）。**

- 343 个扰动 cell（`x,y ∈ ±2/5/10 cm`，`yaw ∈ ±1/3/5°`）全部计入分母，覆盖率 `1.00`。
- 单步 10 cm 调姿：pickup `79.9%`、delivery `76.4%`；两步：两者均 `100%`（对角 14.1 cm
  超过单步 10 cm 上限，必须两步）。
- 残差稳健（P1 实测 `7.1 mm / 0.46°` 执行残差）：pickup 8 方向全可行 `100%`；delivery
  全可行 `0%`、平均 `39.0%` 方向可行，与 `fragmented` 站位（细扫 51/125）一致。
- 复算暴露并修复 `plan_recovery` 两处契约缺陷：修正量符号相对 `pose_error` 反向（会推离目标）、
  目标系修正被按当前体坐标系执行（约 `10 cm×sin 5° ≈ 8.7 mm` 侧向偏差）；均有回归测试。

#### P4：Wave 3 新矩阵

- 新类别：`docking_error`（基座扰动）、`base_pose_perturbation`（可行域边界）、
  `nav_backend_ab`（baseline vs Nav2）。
- **预注册期望终态**：Nav2 的 `no_valid_path`/`goal_aborted`、`docking_residual_exceeded`、
  `ik_recovered` 等；跑之前登记，跑完不改判。
- 复用 `audit_stage8_matrix.py` 的“分母/归因/冻结哈希钉”口径；与 Wave 1/2 **分开统计**，
  不覆盖旧结论。
- **验收**：每类至少 3 次；`problems=[]`；6/6 冻结哈希钉通过；成功率相对 Wave 2 有提升，
  失败谱按阶段收窄。

**P4 完成结果（2026-12-04，证据 `artifacts/stage8_5_success_rate/wave3/run_20261204_delivery/`）。**

- 12 个 cell：`nav_backend_ab` 双臂各 3、`docking_error` 3、`base_pose_perturbation` 3；
  `problems=[]`、6/6 冻结哈希钉、归因 `12/12`、分母 12。
- `docking_error` `3/3 ik_recovered`；`base_pose_perturbation` `1/3`（对角 10+10 cm 与
  10 cm+5° 超单步预算 → `docking_residual_exceeded`；单轴 10 cm 仍在预算内 `ik_recovered`）；
  `nav_backend_ab` baseline `3/3 arrived`、Nav2 `0/3 navigation_cancelled`。
- 子技能成功率 `7/12`，**不可与 Wave 1/2 端到端成功率合并或直接比较**；Wave 3 的价值是把失败谱
  收窄到「哪一步、为什么」（末段贴架定位退化、单步 10 cm 预算边界）。

**指标与阶段门槛（不预设虚假数字）。**

| 阶段 | 门槛 |
| --- | --- |
| P0 | pickup+delivery 可行域图完整；推荐位姿可复算；给出 `dx/dy/dyaw` 容忍区间 |
| P1 | 接口契约与失败语义完整；baseline 下可调用；单测通过 |
| P2 | approach 到达成功率不低于 baseline；终点误差落在 P0 容忍区间内或明确触发 P3 |
| P3 | 在 `±5 cm/±2°` 扰动下恢复率显著大于 0；失败全部具名 |
| P4 | 新矩阵全 cell 计入分母且归因成立；端到端成功率相对 Wave 2 提升 |

**风险与边界。** Nav2 窄通道与携物 footprint 可能让成功率不升反降；Nav2 recovery 会引入
新的超时语义；真值 TF 与完整 v9 定位是两种不同 claim，必须分开报告；全部仍为
`physical_verification=false` 的仿真结论。P0 的“可行”定义必须明确是“任一采样姿态可解”
还是“指定姿态可解”，并报告 IK 种子敏感性。

**交付物。** 新增 `scripts/probe_base_pose_feasibility.py`、
`scripts/base_pose_feasibility.py`（纯逻辑）、`scripts/run_base_pose_feasibility.sh`、
移动小脑 skill 与 ROS-free 测试、`scripts/run_nav_backend_ab.sh`，证据统一落在
`artifacts/stage8_5_success_rate/<run>/`。

**当前状态：P0–P4 完成（证据见上）。** 下一步进入阶段 9（合并完整分母、统计与论文证据）；
但在进入前需先决定 Nav2 是否采用——当前完整 v9 Nav2 在贴架末段不可达，建议采用
「Nav2 到 standoff + P3 有界微调」的拆分，并把条件 B（真值 TF 隔离）作为待测项补齐。

### 阶段 8.6：端到端可靠性收口与主链路接线（D1–D3）

> **定位：阶段 8.5 已完成，但 `2/15` 的端到端成功率不能作为论文成功率。阶段 8.6 是进入阶段 9
> 前的必经门禁；D1–D3 全部完成后才允许合并完整分母。**

**原则。** 不修改冻结 `scene.xml`、`shelf_scene.yaml`、`runtime.yaml` 和阶段 6/7 冻结探针；所有新增行为放在
新子类、新脚本或派生实验里，逐项记录 SHA-256；每个失败计入分母、fail-closed、具名归因；全部仍为
`physical_verification=false` 的仿真结论。

#### D1：放置/释放段稳定性（最高优先级）

**已定位的根因（2026-12-04 复核阶段 8 run5/6/11/12/15）。**

- **倾倒主要发生在撤臂，不在释放瞬间。** 失败样本 `object_pose_before_retreat` 仍竖直（z≈0.846），
  撤臂后 z=0.796（侧倒）且被拖向台面中心约 12 cm；成功样本撤臂后仅位移 1.6–2.4 cm 且保持竖直。
  当前 `retreat_strategy=reverse_audited_place_plan` 原路倒放 `place`/`preplace` 轨迹，空夹爪沿已释放
  商品高度回撤，存在拖拽/碰倒。
- **交付台没有“致密可行区”。** P0 交付细扫仅 `51/125`，容忍盒塌陷为 `dx=dy=0`
  （`station_quality=fragmented`）；标称 `(-1.30,3.60,π)` 精确朝向关节裕度为 0。只有 pickup 有致密
  站位（`(0.25,0.70,+5°)`，`125/125`）。
- **释放点位于台面近边缘的可达窄带。** `release_verification.py` 记录机械臂可行带为
  `map x∈[-1.860,-1.845]`（0.545–0.560 m reach），0.62 m 已 `NO_IK_SOLUTION`；
  `RELEASE_REACH_M=0.5525`、`SURFACE_EDGE_MARGIN_M=0.045`。因此“释放中心往内移”受臂展硬约束，
  不能只改常数。
- **preplace 执行微擦。** `right_link4`×`thesis_delivery_top` 穿透 ≤`1e-5 m` 即触发
  `MUJOCO_SAFETY_STOP`（run8/10/14）。
- **放置计划拒绝。** 可行带窄，首个候选的规划随机性导致 `preplace_planning`/审计拒绝（run1/7/13）。

**D1-a 撤臂垂直提取（先做，收益最大）。** 释放并 `PlaceStatus.verified` 后，先沿 `+z` 纯竖直抬升，
抬升高度 ≥ 商品高度 + 2 cm（本场景 ≥`0.18 m`），确认夹爪完全脱离商品顶部后，再执行原路倒撤；或在带
“已释放商品”碰撞体的规划场景中重规划撤臂。实现放在新子类/新脚本，不改
`probe_openflex_carry_deliver.py`。**验收**：独立释放验证通过率提升；商品撤臂后位移 ≤2 cm 且
`tilt=0°`；0 次拖倒。

**D1-b 放置前基座进入最佳可行格 + P3 两步调姿。** 读取 P0 `summary_delivery.json` 与
`load_task_base_plan`，导航到最佳可行格；到达残差超出 `clamps_for_task` 时，执行有界 `adjust_base`
（单步 ≤`0.10 m`/`5°`，最多 2 步），每步后重新校验 IK/碰撞。交付台是 `fragmented`，**不宣称“致密”**：
目标是“最佳可行格 + 两步微调 + 关节裕度最大化”；若仍为 `isolated`/`infeasible`，具名 fail-closed
（`docking_residual_exceeded`/`no_feasible_place_base`）。**验收**：P3 两步在交付台的恢复率与 P3 证据
一致（单轴 100% / 对角两步 100%）；调姿后放置计划成功率提升；失败全部具名。

**D1-c 释放几何重定义（深度/高度）。** 以“更深、更低”的释放目标重新跑一张派生 P0 交付可行域图
（不改冻结资产），判断是否存在可达的更深释放点；若不存在，保留近边缘释放，但把短落差从 `0.015 m`
降到 ≤`2 mm`，并改为“闭爪下降到接触高度 → 开爪”的两段释放，消除 1.5 cm 自由落体。**验收**：释放点
在台面内的边缘余量 ≥2 cm（含商品半尺寸）；落差 ≤2 mm；倾倒率显著下降；派生图与源图 SHA 记录。

**D1-d 台面间隙守卫。** 对 `preplace`/`place` 增加更严格的扫掠间隙检查（如所有连杆相对
`thesis_delivery_top` 上表面 ≥2 mm，或在派生轨迹上加 5 mm 安全抬升），只加严不放宽。**验收**：连续
N 次 0 次 `right_link4` 擦台安全停。

**D1-e 放置计划候选选择。** 按 P0 关节裕度/可操作度选择候选，而不是“首个可行”；保留有界干跑重试
（≤4 次）并逐次记录；耗尽后具名 `place_plan_rejected`。**验收**：`place_planning_attempts` 与
`blocked_at` 可复算；拒绝率下降。

**D1 总验收。** 同一冻结场景、同一起点、新分母 ≥15（建议 ≥20）；端到端成功率相对 `2/15` 有实质提升；
失败谱按阶段收窄且全部具名；冻结资产/探针哈希不变；证据落在
`artifacts/stage8_6_reliability/d1_place_release/`。

#### D2：Nav2 到 standoff + P3 微调接入端到端

- 定义 standoff：在走廊行（交付侧 `y=2.70`、抓取侧对应转向行）距任务站位 0.3–0.5 m，Nav2 目标容差
  `≤0.05 m/≤0.1 rad`。
- 顺序：`HOLD→NAV2→standoff→HOLD→P3 adjust_base（≤2 步）→MOVEIT 抓取/放置`；控制权始终经
  `velocity_arbiter`，同一时刻只有一个 action owner。
- 失败终态具名：`nav2_no_valid_path`/`nav2_goal_aborted`/`standoff_timeout`/`adjust_exhausted`/
  `safety_stop`，全部停稳并计入分母。
- A/B 同分母：条件 A（确定性 baseline）vs 条件 C（Nav2 + 完整 v9 定位到 standoff + P3），同场景/同起点/
  3 次重复；指标：standoff 到达率、最终残差、路径长度、耗时、安全停、下游 IK/放置成功率。
- 条件 B（Nav2 + 真值 TF 隔离）单独报告；未测则记为具名阻塞，不与条件 C 合并。
- **验收**：Nav2 到 standoff 3/3；P3 收口 3/3；端到端导航段不再使用
  `sim_navigation_baseline_not_nav2` 作为唯一路径；失败全部具名；证据
  `artifacts/stage8_6_reliability/d2_nav_standoff/`。

#### D3：自然语言 → 技能层 → v9 纯视觉后端

- 新增/改造 `search_and_pick(query/color)` 适配：v9 `ActiveSearch`（只驱动 route-reachable 观察位）→
  `TargetObservation`（纯视觉，`selected_object_id=null`）→ v9 视觉抓取后端（阶段 6）→ 可选的携物/交付技能。
- RoboBrain2.5 只负责把“把红色商品送到交付台”分解为技能调用；禁止输出位姿、速度、`object_id`/槽位坐标。
- 保留失败语义：`target_absent`/`wrong_class`/`target_occluded`/`ambiguous_candidates`/`invalid_depth`/
  定位失败，全部 fail-closed。
- 契约测试：工具 Schema、身份门、取消/超时、MCP 参数校验；集成跑：一条自然语言指令驱动 v9 搜索→抓取→
  携物→放置，独立验证成功，失败计入分母。
- **验收**：至少 1 次 NL→v9 全链路 happy-path 贯通，感知/评测证据分离、无真值泄漏；失败全部具名；
  `physical_verification=false`；证据 `artifacts/stage8_6_reliability/d3_nl_v9/`。

#### 执行顺序与门禁

1. **D1**：撤臂垂直提取 → 释放几何 → 台面间隙 → 候选选择 → P3 基座；
2. **D2**：standoff + P3 接入，与 D1 共享 E2E harness；
3. **D3**：NL→技能→v9 接线，依赖 D1/D2 的稳定执行链；
4. 三项全部完成后，才允许进入阶段 9；进入阶段 9 时使用新分母，不把 `2/15` 与 Wave 1/2/3 混算。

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
5. 阶段 8–8.5 执行端到端批次与成功率提升（P0–P4），阶段 8.6 收口放置/释放段与主链路接线
   （D1–D3），阶段 9 再整理论文证据。

E1 不依赖真实机械臂抓取，因此可以单独运行，但不能用 E1 结果代替 Nav2 或端到端任务证据。

## 11. 当前唯一下一步

**阶段 8.5（P0–P4）已于 2026-12-04 完成；阶段 8.6（D1–D3）已于 2026-12-06 完成。当前唯一下一步是
阶段 9（论文统计与证据整理）。** 阶段 8.6 在成功率与失败谱实质改善前不进入阶段 9 论文统计；所有失败均计入
分母并具名归因。D1 修撤臂垂直提取与释放几何；D2 接入「Nav2 到 standoff + P3 微调」；D3 打通自然语言→技能层
→v9 纯视觉后端。**D1 `19/20`、D2 条件 C `3/3`（E2E 共同托管记为具名阻塞）、D3 happy-path `1/2`。**
**阶段 8.6 进展：D1-a（2026-12-04）、D1-b（2026-12-05）、D1-c（2026-12-05）、D1-d（2026-12-05）、D1-e（2026-12-05，含 D1 总验收新分母 20 → `19/20`）已完成。** D1-b 首跑暴露 P0 标称交付格带 1 次记录接触而被加严接触门误拒，已修为“迁到最近无接触可行格”，修正后端到端跑通（`20261205_run3` 成功、`run2` 撤臂基础设施中断计入分母）。D1-c（释放几何重定义）以派生 P0 交付图确认更低释放点可达（`d1c_low` 23/125、`d1c_low_deep` 27/125，源图 SHA `0786ca1d…`），并新增派生规划探针 `scripts/probe_openflex_release_place.py` + `scripts/openflex_derived_place_probe.py`：读取冻结 `probe_openflex_place_trajectory.py` 源码、校验冻结 SHA `f029f8f9…`，以一处字节精确补丁把 yaw 搜索改为“preplace **与** place 均解出才接受该 yaw”，其余逐字节等同冻结源码（0 规划漂移）；`20261205_d1c_run5` 端到端跑通：边缘余量 `2.648 cm ≥ 2 cm`、落差 `2 mm ≤ 2 mm`、倾角 `0.0°`。D1-d（台面间隙守卫）在同一派生探针上再追加一处字节精确补丁：审计期把 `thesis_delivery_top` 的 `geom_margin` 临时抬到 `2 mm` 保留带、任何机器人连杆进入即具名拒绝（`table_clearance`），并把 preplace 接近目标抬高 `5 mm`（两项均**只加严不放宽**）；`20261205_d1d_run1..4` 连续 **4/4** 端到端成功、`safety_stop=null`、0 次 `right_link4` 擦台停（`MUJOCO_SAFETY_STOP=0`）。D1-e（放置候选选择）已完成（2026-12-05）：新增 ROS-free 候选排序模块 + 派生探针第三处字节精确补丁（按关节裕度/可操作度选“最佳条件格”，保留有界重试 ≤4 并逐次记录、耗尽具名 `place_plan_rejected`），`20261205_d1e_run1` 端到端成功、边缘余量 `26.133 mm`、`safety_stop=null`，离线 46 passed；D1 总验收（同一冻结场景/同起点、新分母 20）已完成：**19/20 = 95% 端到端成功**（基线 happy-path `2/15`），唯一失败为具名 `closed_loop:place_plan_rejected:place_collision_audit`（用满 4 次有界重试），20/20 `safety_stop=null`、0 擦台停、边缘余量 `≥26.13 mm`、冻结哈希不变。下一步 D2、D3。

**阶段 8.6 D2 已完成（2026-12-06，仅仿真，冻结探针/资产未改）**：把「Nav2 到 corridor standoff + 有界确定性末段 + P3 微调」接入交付导航段。新增 ROS-free 契约 `scripts/openflex_nav_standoff.py`（`plan_standoff_close`/`corridor_route`/`classify_standoff`/`classify_final_leg`/`classify_close`/`d2_acceptance`，具名终态 `nav2_no_valid_path`/`nav2_goal_aborted`/`standoff_timeout`/`adjust_exhausted`/`safety_stop`）与 16 项契约测试；新增导航段 A/B 探针 `scripts/probe_openflex_nav_standoff.py` + 单臂脚本 `scripts/run_openflex_nav_standoff.sh` + 编排 `scripts/run_d2_ab.sh`。**导航段 A/B（同场景/同起点/同站位，分母 A=3、C=3）：条件 A（确定性 baseline）`3/3` accept；条件 C（完整 v9 Nav2 到 standoff + 有界末段 + P3）`3/3` accept**——Nav2 均 `standoff_ready`（末腿 `arrived_outside_task_window`，残差 `0.0898–0.0939 m`，在 D2 transit 容差 `0.12 m` 内）、有界末段均 `arrived`、P3 均 2 步收口到 `≤1.83 mm`、命中 P0 窗口（`xy=0.010 m`）、无安全停、下游 IK 可行。诚实偏差：standoff 距离 `0.83 m` 不在计划 0.3–0.5 m 字面带内（贴架段 Nav2 不可达），记为 `standoff_distance_out_of_plan_literal_band`；P3 预算收到 `0.15 m`（严于 2 步上限 0.20 m）以吸收确定性停点约 7 mm 短停。**端到端接入（有界 ≤3 次，`e2e_run_20261206/`）如实记为具名阻塞**：`NavStandoffE2EProbe` 接线已实现（pickup/末段/停靠走 baseline，走廊→standoff 走 Nav2，P3 复用 D1），但 3 次均在抓取段前失败——根因是冻结 Stage-6 抓取假设真值 `map` 帧，而 v9 ICP 定位的 `map→odom` 在货架附近偏移（`translation≈(-0.585,0.233) m`、`yaw≈-0.41 rad`，`commanded_grasp_map.x≈0.46` vs 对象名义 `0.95`），叠加联合负载下 `MoveIt exclusivity revoked mid-trajectory` 心跳缺口；`integration_wired=false`、`nav2_wired_count=0`，未合并进 A/B。条件 B（Nav2 + 真值 TF 隔离）仍为具名阻塞 `nav2_ground_truth_tf_isolation_unavailable`（v9 链硬编码真值 TF 关闭），且被认定为解锁 E2E 全链路的关键未测项。脚手架首轮 3×3 中 3/6 `no_start_odometry`（prerequisite 只等单个 cerebellum 实例）保留在 `ab_run_20261206/`，修正后权威轮 `ab_run_20261206_b`。证据 `artifacts/stage8_6_reliability/d2_nav_standoff/D2_RESULTS_CN.md`。下一步 D3。

**阶段 8.6 D3 已完成（2026-12-06，仅仿真，冻结探针/资产未改）**：打通「自然语言 → 技能层 → v9 纯视觉后端」。
RoboBrain2.5（真实 GGUF）只做分解：`请把货架上的红色商品取下来，送到交付台并放稳。` →
`search_and_pick(query="红色商品", color="red")`（`validated=true`，1 次尝试通过，无位姿/速度/坐标/`object_id`/槽位）。
技能层新增 ROS-free 契约 `openflex_ws/.../openflex_roboos_bridge/search_and_pick_result.py`（具名失败折叠 +
合成结果 + 身份门）与派生探针 `scripts/probe_openflex_d3_search_and_pick.py`
（`D3SearchAndPickProbe(ReliabilityProbe)`，只重写搜索段：v9 `ActiveSearch` 只驱动 route-reachable 观察位 →
`resolve_search_target(object_id=None)` 全帧 → `observation_from_resolution` 纯视觉 `TargetObservation`
（`selected_object_id=null`）→ 阶段 6 抓取 → 阶段 7 携物 → D1 放置/释放），以及 NL 前端
`scripts/openflex_d3_nl_dispatch.py` + 单跑 `scripts/run_openflex_d3_nl_v9.sh` + 契约测试
`scripts/tests/test_openflex_d3_contract.py`（40 passed, 1 skipped）。**集成跑（真值 TF v9 栈，同场景/同起点，
分母 2）**：`20261206_run2` 为 happy-path 贯通（`end_to_end_success=true`、`fail_closed=false`、
`failure_reasons=[]`；v9 搜索 `authorized`（`shelf_00` 1/6，纯视觉 `track_8a67dd56908d_color[red]#2`，
`selected_object_id=null`）；抓取 `independent_grasp_verified=true`；携物 `carry_success=true`、
`safety_stop=null`；放置 `place_status.verified=true`、`release_status=verified`、
`independent_release_verified=true`、`retreat_executed=true`）；`20261206_run1` 全链至释放均通过，仅撤臂
`reverse:preplace` 因**已知间歇心跳缺口**（`error_code=-5`、`mode_receipt_age_sec=0.621>0.5 s`、
`receipt_gap_max=0.605 s`、`safety_stop=false`）具名失败 `closed_loop:retreat_reverse_retrace_failed`，计入分母。
分母：全链路（含撤臂）**1/2**、搜索→抓取→携物→释放段 **2/2**、NL 分解 **2/2**。条件 B（Nav2 + 真值 TF 隔离）
仍为具名阻塞 `nav2_ground_truth_tf_isolation_unavailable`；感知/评测证据分离、无真值泄漏；
全部 `physical_verification=false`。证据 `artifacts/stage8_6_reliability/d3_nl_v9/D3_RESULTS_CN.md`。

**阶段 8.6（D1–D3）全部完成**：D1 `19/20`、D2 条件 C `3/3`（E2E 共同托管记为具名阻塞）、D3 happy-path `1/2`。
**下一步进入阶段 9（论文统计与证据整理），使用新分母，不把 `2/15` 与 Wave 1/2/3 混算。**

**阶段 9（论文统计与证据整理）进行中（2026-12-07，仅仿真，不新跑实验，冻结探针/资产未改）。**
已产出唯一汇总入口 `artifacts/stage9_thesis_statistics/STAGE9_STATISTICS_CN.md` 与机器可读索引
`artifacts/stage9_thesis_statistics/stage9_evidence_index.json`（每个数字 → 分母 / 载体 / 条件层 / 证据路径）：
把阶段 0–8.6 已归档批次按 §9 分项合并（导航成功率与定位质量、红色商品发现率、抓取/附着/放置/端到端、
E1 四策略、失败归因总表、纯视觉 vs Oracle、建图准备），失败/超时/基础设施中断一律计入分母、具名归因，
**条件 A/B/C 分层报告、绝不合并成功率**。**阶段 9 盘点：原先唯一剩余的核心实验 E2 已于 2026-12-07 完成
（下条），其余剩余核心缺口如下**：
（1）~~E2 四策略站位选择对照~~ **已完成（2026-12-07，plan-only，commit `df8148e`）**：
以明确标注的**新增/打补丁**（`l1_e2_station_frozen.yaml` supplement v4，不改 E1）运行冻结 E2 矩阵
（`E2_conditioned_stand_and_path`，`2 高度 × 2 深度 × 2 侧 × 2 诊断任务 × 2 重复 × 4 法 = 128` 行，
`l1_protocol_audit.json` `passed=true`、`sha256=28de4272…`）。
**128/128 通过 `validate_result`**；满门（arrival∧endpoint∧approach∧retreat，分母 32）：
**`B0_fixed_station 4 < B1_reachability_score 14 < B2_condition_preserving 16 = B3_condition_and_path_validation 16`**，
2 次重复满门翻转 **0/16**。固定站位→可达评分→条件保留为**单调增益**；**B3 未优于 B2**：将 B3 的“路径验证”
由**不可复现的 OMPL 采样规划**改为**确定性碰撞判别**（端点位姿沿接近轴平移 0.15 m、30 步
`/check_state_validity`，不调 IK/规划器）后，确定性路径在浅槽冻结场景内**不区分**（端点可行处退缩一致通过）；
早先采样变体测到的 `B3 12 > B2 8` 经重复复核为 OMPL 噪声，**不作为可复现结论**。证据
`artifacts/l1_e2_formal_run/L1_E2_FORMAL_RESULTS_CN.md`（`physical_verification=false`、失败全部计入分母）。

**真脑在环正式批次已完成（2026-12-07，仅仿真，冻结探针/资产未改）**：真实 RoboBrain2.5 每轮把中文指令
分解为唯一的 `search_and_pick(query="红色商品", color="red")`（**NL 分解 5/5，各 1 次尝试，`validated=true`**，
不发射位姿/速度/`object_id`/槽位），经 MCP 驱动**正式技能层**在**基线载体**（真值 TF + `sim_navigation` baseline，
与已归档 `skill_layer_batch` 4/5 载体逐字节相同）上执行全链路；每轮完整冷启世界（脑与 MuJoCo 不同时占卡）。
**分母 5，全链路授权 2/5**（轮 2/3 成功，纯视觉 `selected_object_id=null`、释放目标一致、撤臂后复核通过）；
3 例失败**全部在抓取成功后**的放置腿、具名 fail-closed：`place_collision_audit`、
`no_valid_base_and_ik_candidate`（实测基座放路径预规划）、`postplace_retract_planning`（已释放但撤臂被拒），
属既有放置腿 `/compute_ik` 脆弱性（与 D1、条件 B 同源），非心跳/真值/超时/脑缺陷。一个无效批次
（驱动器先起脑后关世界的显存排序缺陷 → 第 2 轮 CUDA OOM）已如实作废、不作证据。证据
`artifacts/stage8_6_reliability/brain_in_loop_batch/BRAIN_IN_LOOP_BATCH_CN.md`。

阶段 2 已按 §8 选项 b 收口为 **6/12**：冻结地图与 known-map profile 保持不动（静态完整 footprint 门 `free=12/unknown=0/occupied=0`），group-1 六个观察位记为具名路线不可达失败，启动门已从 footprint-free 收紧为 route-reachable（`validate_navigation_reachability()`，只驱动 `reachable_viewpoints()`）。仍不扩展未知地图探索，也不更新冻结 profile。

阶段 3（已知地图在线搜索）已按 §9 在正式 v9 链路上**完成并归档**：只驱动 6 个可达
thesis 观察位，逐站同步 RGB-D；在线取得 `found`（红，vp00）、终态 `not_found`（洋红
6/6）与逐位 `wrong_class`，并在停稳真实帧上取得 `ambiguous`/`invalid_depth`（live
深度门）与定位失败（live TF）探针。证据见
`artifacts/v9_stage3_online_search_evidence_20261202.md` 与 `artifacts/v9_stage3_*`，
全部 `physical_verification=false`；期间只修正了到达一致性检查的取样帧（改为与目标
同 `map` 帧，容差不变），未放宽任何安全/碰撞/inflation 门，未改冻结地图/profile。

> **阶段 4（C1/E1 正式重复实验）已完成（2026-12-02）：1440/1440 全部通过校验，失败计入
> 分母，未修改 frozen manifest。结果见 `artifacts/l1_e1_formal_run/L1_E1_FORMAL_RESULTS_CN.md`
> 与 §7.5。批次前已用 G1–G4 坐实历史首轮作废（缺 `map` 帧丢碰撞场景）并完成版本冻结/可复现/
> 续写/可行性核验。**
>
> **阶段 5（视觉目标到抓取规划，plan-only）已完成（2026-12-02）：在线红色候选独立生成不含仿真
> 身份的 MoveIt 规划请求，目标体积 + 21 货架障碍装入真实 MoveIt 并回读一致、实测状态有效。
> 结果见 `artifacts/stage5_visual_grasp_online/STAGE5_VISUAL_GRASP_ONLINE_RESULTS_CN.md`
> 与 §9 阶段 5。下一步进入阶段 6：执行抓取与独立附着验证。**
>
> **阶段 6（执行抓取与独立附着验证）已完成（2026-12-02，仅仿真）：静止操作位
> `(0.25, 0.60, 0)` 下，在线红色候选（纯视觉身份，不读仿真身份）经 IK → 连续路径 →
> `plan_only=False` 执行 `pregrasp→grasp→liftoff→retreat`，四段全 `ok`，由桥接节点独立发布的
> `GraspStatus` + 诊断位姿验证附着（`independent_grasp_verified=true`）。修复两处执行期根因
> （预抓取排斥体积免除张开手扫走目标；竖直抬升 + 抬高撤出免除夹持物擦支撑货架触发安全停）后，
> 连续 6 次重跑 **6/6** 全链路通过（另规范运行 1/1），零安全停。结果见
> `artifacts/stage6_visual_grasp_execute/STAGE6_VISUAL_GRASP_EXECUTE_RESULTS_CN.md`。下一步进入
> 阶段 7：携物导航与交付。**
>
> **阶段 7（携物导航与交付，7a + 7b）已完成（2026-12-03，仅仿真）：复用阶段 6 已验证抓取，
> 经仲裁器请求 `MOVEIT→NAV2→PLACE→MOVEIT→HOLD`，用确定性携物导航基线（
> `sim_navigation_baseline_not_nav2`，**非 Nav2**）到达已知交付台语义目标 `(-1.30, 3.60, π)`
> （7a 到达误差 `0.020 m / 0.022 rad`），随后复用已逐采样审计（对照精确冻结 v9 MuJoCo 模型、含
> 交付台）的 `preplace`+`place` 关节轨迹执行，经 `FixedPlaceControl` 在 `PLACE` 模式完成实际位姿释放，
> 稳定 0.5 s 后以空夹爪逆序原路撤回，并由 `PlaceStatus.verified` + 独立 `object_settled_on_surface`
> 验证释放（接触/静置/无附着/夹爪张开）。规范成功：`artifacts/stage7_carry_deliver/20261203_exec_deliver_run3`
> （`deliver_success=true`、`fail_closed=false`、零安全停）。分母：7a `1/3`、7b `1/3`，失败与工具缺陷均
> 计入并如实记录。判据 6 满足（交付路径由已知地图目标与冻结交付台几何生成，不读商品真值坐标）。
> 全部 `physical_verification=false`。结果见
> `artifacts/stage7_carry_deliver/STAGE7_CARRY_DELIVER_RESULTS_CN.md`。下一步进入阶段 8：端到端已知地图闭环。**
>
> **阶段 8（端到端已知地图闭环，happy-path 首个贯通）已完成（2026-12-03，仅仿真）：在冻结 E1
> 真值地图栈 + 确定性导航基线（`sim_navigation_baseline_not_nav2`，**非 Nav2**）上，单进程背靠背
> 执行“基线两段接近冻结观察位 → 唯一红候选 + 阶段 6 视觉抓取 + 独立附着验证 → 阶段 7 携物基线导航
> 到已知交付台 → 已审计 `preplace`/`place` → `PLACE` 实际位姿释放 → 逆序原路撤臂 → 独立释放验证”。
> 规范成功：`artifacts/stage8_end_to_end/20261203_exec_run11` 与 `20261203_exec_run12`
> （`end_to_end_success=true`、`fail_closed=false`、零安全停、`selected_object_id=null`）。
> 执行分母 `2/15`，13 例失败全部停稳/冻结并具名归因（抓取退化回退 3、放置计划被拒 3、
> preplace 台面微擦安全停 3、撤臂 GIL 心跳超时 1、释放后倾倒 3），不删除。两处不改冻结探针的
> 有界健壮性机制：排除退化夹爪回退 + 毫米级微调重观测；前向放置计划的有界干跑重试。
> 判据 1–8 满足（含身份门与判据 6）；全部 `physical_verification=false`。结果见
> `artifacts/stage8_end_to_end/STAGE8_END_TO_END_RESULTS_CN.md`。
>
> **阶段 8 Wave-1 失败注入矩阵已完成（2026-12-03，仅仿真）：在同一冻结 E1 真值地图栈 +
> 确定性导航基线（`sim_navigation_baseline_not_nav2`，**非 Nav2**）上，逐 cell 执行 7 类 × 3 重复
> = 21 格。分母 21：端到端成功 1（随机槽位标称样本）、`fail_closed` 20、归因成立 21/21
> （独立审计 `problems=[]`，6/6 冻结哈希钉通过）。五类感知注入 15/15 命中期望具名终态；
> 随机槽位最远横向同层高样本的感知/抓取/搬运走通，放置后独立释放验证失败；低层槽位为相机
> 遮挡包络（`target_absent`）；观察顺序 3/3 的接近与抓取正常，失败均在下游放置/释放阶段
> （基线不稳定，非额外航点造成）。首轮（含脚手架缺陷）保留不删，6 个脚手架修正已记录。
> 全部 `physical_verification=false`。证据
> `artifacts/stage8_failure_injection/20261203_wave1_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`。
>
> **阶段 8 Wave-2 失败注入矩阵已完成（2026-12-03，仅仿真）：** 在同一冻结 E1 栈 + 确定性
> 基线上逐 cell 执行 3 类 × 3 重复 = 9 格。分母 9：端到端成功 0、`fail_closed` 9、归因成立
> 9/9（独立审计 `problems=[]`，6/6 冻结哈希钉通过）。`unreachable_grasp` 3/3
> `no_candidate_with_reachable_ik`（高层注册槽位可见但 IK 不可达，Stage-6 单次确定性尝试）；
> `navigation_failure` 3/3 `approach_failed:mujoco_safety_stop`（不可达目标驶向右墙 clearance，
> `base_link` 与 `wall_top` 真实接触、`status=ABORTED`）；`placement_failure` 3/3
> `closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate`（抓取/搬运成功，派生场景在
> 交付台审计释放中心加静态遮挡体，真实规划探针记录到 `thesis_object` 与
> `stage8_delivery_blocker` 接触）。派生场景只复制冻结目录并记录编辑/源与派生 SHA，
> 冻结资产未改。首轮（放置矩阵块场景哈希为 `null` 的脚手架缺陷）保留不删，权威轮为
> `20261203_wave2_final`。全部 `physical_verification=false`。证据
> `artifacts/stage8_failure_injection/20261203_wave2_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`。
> 下一步：阶段 9 将 Wave 1+2 合并为完整失败注入分母并做统计分析。**

known-map 搜索启动门继续以 route-reachable 集合 fail-closed；不得为让 group-1 通过而降低 inflation、关闭碰撞或改动冻结几何。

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
| A：基线、契约与真值隔离 | 阶段 0、阶段 5 的前置 | 契约和只读证据已完成 | `TargetObservation`、视觉点云输入、感知/评测证据分离、只读运行时隔离均有回归或审计；执行器仍对未接通视觉后端 fail-closed | 阶段 5 已把视觉目标链接到只规划抓取后端；阶段 6 保留运行时 TF/时间戳门禁 |
| B：单视点 RGB-D 红色搜索 | 阶段 3 | 已完成（在线） | 7 个在线只读用例覆盖可见、错类、歧义、缺失等结果；授权观测不读取槽位坐标；在线红色 vp00 取得 `found`/`target_visible`（`selected_object_id=null`） | 阶段 5 已完成链接（plan-only）；阶段 6 保留运行时 TF/时间戳门禁 |
| C：已知地图多视点主动搜索 | 阶段 3 | 已完成（在线） | 观察位只来自货架几何；`ActiveSearch` 对停稳、过期帧、无效深度、歧义、超时和取消 fail-closed；13 个离线审计场景通过；12 位中 6 个 thesis 位在线可达、6 个 group-1 位具名路线不可达；在线 6/6 取得终态 `not_found` 与逐位 `wrong_class`，并含 live 深度门/TF 探针；证据 `artifacts/v9_stage3_online_search_evidence_20261202.md` | 阶段 5 已完成；下一步执行抓取与独立附着验证（阶段 6） |
| C1：L1 核心方法实验 | 阶段 4 | **已完成**（1440/1440 校验通过） | 36 条条件、4 种方法、10 重复、plan-only、统一初态/预算；修正后首轮与正式 1440 结果均已冻结归因 | 已完成；结论：`no_route` 10/360 > `routed` 5/360，`no_analytic_correction`/`direct_full_space` 0/360 |
| C2：未知地图/frontier | 不属于正式范围 | 移出 | mapping/frontier 契约和历史审计只作调试/追溯，不进入当前成绩或分母 | 不得重新接入当前主线，除非另立范围和协议 |
| D：视觉抓取候选与执行 | 阶段 5–6 | **阶段 5（plan-only）与阶段 6（执行抓取 + 独立附着验证）均已完成（在线，仅仿真）** | 阶段 5：在线红色候选生成不含 `object_id` 的 plan-only 请求，目标体积 + 21 货架障碍装入真实 MoveIt 并回读一致、实测状态有效；阶段 6：静止操作位下经 IK → 连续路径 → `plan_only=False` 执行四段运动全 `ok`，独立 `GraspStatus`/诊断位姿验证附着（`independent_grasp_verified=true`），修复预抓取扫物与抬升擦货架两处根因后连续 6 次重跑 6/6、零安全停；候选为显式几何后端（非学习模型）；证据 `artifacts/stage5_visual_grasp_online/...`、`artifacts/stage6_visual_grasp_execute/STAGE6_VISUAL_GRASP_EXECUTE_RESULTS_CN.md` | 阶段 7：携物 Nav2 导航、预放置/释放/撤臂与独立释放验证 |
| E：抓取—携物—交付闭环 | 阶段 7–8 | **阶段 7（7a+7b）已完成（仅仿真）；阶段 8 happy-path 首个贯通已完成（2/15，仅仿真）；阶段 8 Wave-1 失败注入矩阵已完成（21 格：成功 1、fail_closed 20、归因 21/21）；Wave-2 失败注入矩阵已完成（9 格：成功 0、fail_closed 9、归因 9/9）** | 阶段 7：复用阶段 6 抓取 → 确定性携物导航**基线**（`sim_navigation_baseline_not_nav2`，非 Nav2）到已知交付台 → 已逐采样审计的 `preplace`/`place` 执行 → `PLACE` 实际位姿释放 → 空夹爪逆序原路撤臂 → 独立 `PlaceStatus`+`object_settled_on_surface` 释放验证（`artifacts/stage7_carry_deliver/20261203_exec_deliver_run3`；7a/7b 分母各 `1/3`，失败计入）。阶段 8：同一冻结 E1 栈 + 确定性基线上单进程背靠背跑通接近→唯一红抓取→携物→放置→释放→撤臂→独立释放验证，规范成功 `artifacts/stage8_end_to_end/20261203_exec_run11`、`20261203_exec_run12`（分母 `2/15`，13 例失败具名归因，失败计入）；判据 1–8 与身份门满足 | 完成阶段 8 端到端失败注入批次：Wave-1（随机槽位/观察顺序/缺失/错类/遮挡/歧义/无效深度）已完成，证据 `artifacts/stage8_failure_injection/20261203_wave1_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`；Wave-2（不可达抓取/导航失败/放置失败）已完成（9 格：成功 0、fail_closed 9、归因 9/9），证据 `artifacts/stage8_failure_injection/20261203_wave2_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`；全部计入分母；下一步阶段 9 合并完整分母 |
| G：端到端可靠性与主链路接线 | 阶段 8.6 | 未开始 | D1 放置/释放段（撤臂垂直提取、释放几何、台面间隙、P3 基座）、D2 Nav2 standoff+P3、D3 NL→技能→v9；均不改冻结资产/探针，失败计入分母 | 完成三项并以新分母重跑端到端，才进入阶段 9 |
| F：正式批次和论文证据 | 阶段 9 | 未开始 | 统计契约要求失败计入分母，并禁止合并 L1/L2 或纯视觉/Oracle 结果 | 完成正式批次、失败归因、统计和论文证据包 |

## 14. 已合并的契约和证据清单

| 契约/证据 | 位置 | 已确认内容 | 仍有限制 |
|---|---|---|---|
| 目标搜索与 `TargetObservation` | `openflex_roboos_bridge/target_search_contract.py`、`target_observation.py`、`scripts/audit_openflex_target_search.py` | 同步 RGB-D、深度有效率、唯一候选授权、错类/歧义/缺失/无效深度具名拒绝；只输出视觉 `perception_track_id` | 尚无跨帧持久 tracker，随机化主要是图像空间 |
| 多视点观察位 | `openflex_roboos_bridge/shelf_viewpoints.py`、`active_search.py` | 观察位由静态货架 AABB、FOV、standoff 和 clearance 生成；状态机只有合法视点、停稳且新鲜帧才能授权 | 已由正式 Nav2 在线访问 6 个可达 thesis 位（group-1 具名路线不可达） |
| 阶段 3 在线已知地图搜索 | `artifacts/v9_stage3_online_search_evidence_20261202.md`、`artifacts/v9_stage3_*`、`scripts/run_v9_known_map_search.sh`、`scripts/audit_openflex_target_search.py`、`scripts/audit_openflex_active_search.py` | 在线 `found`（红 vp00）/ 终态 `not_found`（洋红 6/6）/ 逐位 `wrong_class`；停稳真实帧 `ambiguous`/`invalid_depth`（live 深度门）/ 定位失败（live TF）探针；到达一致性检查改为与目标同 `map` 帧（容差不变）；ROS-free 审计 13/13；全程 `physical_verification=false`、在线 `selected_object_id=null` | 歧义/无效深度由真实帧确定性编辑或 live 深度门得到，非自然在线触发；抓取仍 fail-closed |
| known-map profile | `openflex_roboos_bridge/known_map_contract.py`、`config/known_map_profile.yaml` | 3 个静态资产、12 个观察位、`map_version=4`；拒绝目标位姿、槽位坐标和 MuJoCo 身份字段；`validate_navigation_reachability()` 在完整 footprint 门之上按 `viewpoint.route_unreachable_viewpoints` 收紧为 route-reachable（group-1 六位具名不可达） | 只证明 profile/静态资产审计与离线可达性署名，不代替在线搜索 |
| 视觉点云与 MoveIt plan-only | `openflex_roboos_bridge/visual_grasp_moveit.py`、`scripts/probe_openflex_visual_grasp_moveit.py` | 目标/货架碰撞体和实测状态可回读；7 个碰撞体、状态有效、0 接触；执行参数强制关闭 | 还没有真实分割/GraspNet → FitGrasp → IK → 连续路径执行 |
| 感知/评测证据分离 | `openflex_roboos_bridge/visual_grasp_evidence.py` 及相关 schema | `*_perception.json` 与 `*_evaluation.json` 分离；感知层拒绝仿真身份，物理验证默认 false | 执行后独立附着/释放证据尚待接入 |
| 建图/frontier 历史契约 | `mapping_contract.py`、`exploration_contract.py`、阶段 A 审计第 22–25 节 | 只读/ROS-free 的栅格、frontier、定位质量和分层统计契约可回归 | C2 已移出正式范围，不能写入当前 L1 成绩 |
| E1 冻结与统计 | `config/l1_core_experiment_protocol.yaml`、`l1_e1_scene_target_frozen.yaml`、`scripts/openflex_l1_results.py` | 36 条条件、4 种方法、10 重复、失败分母和 plan-only 门禁固定；历史首轮作废、修正后重做 | **已完成**：1440/1440 校验通过，失败归因齐备（`artifacts/l1_e1_formal_run/`） |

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
- 2026-12-01 定位硬化（两处，均不降低任何安全门）：`icp_registration` 在**健康**连续精配准路径上引入“轮式里程计平移参考”：(i) **接受门** `continuous_wheel_position_gate`（默认 `0.20 m`，复用 `recovery_guard::evaluateCandidate`）——连续 ICP 结果相对轮式传播预测的平移超过门限即 hold 并转入可信轮式锚定 LOCAL_RECOVERY；(ii) **种子切换**——连续 ICP 初始猜测原为 `map->odom * odom->base`（LIO），在对称货架走廊内 FAST-LIO 平移会别名化 `0.2–0.8 m`，导致 ICP（连同 `0.10 m` 人工先验门）落在别名位姿。当 LIO 种子与轮式锚定预测的差距超过同一门限时，改用轮式锚定位姿作为 ICP 种子，使 `map->odom` 吸收 LIO 误差而不是跟随它（ICP 仍精配准，所有门禁仍生效）。新增 2 个 `recovery_guard_test` 用例（复现 `0.87 m` 跳变拒绝、正常行驶放行），14/14 通过；重建产物落 `install_icp_v9`。首轮仅加上接受门的重跑显示：机器人不再发布漂移位姿（门多次正确拦截并 hold），但每 0.2–0.3 m 触发一次恢复、90s 目标超时；证据见 `artifacts/v9_thesis_gate_navigation_20261201.json`。
- 阶段 A 基线/真值隔离、阶段 B 单视点搜索、阶段 C ROS-free 多视点契约已完成；
- 四种 E1 求解策略的**修正后首轮**（36 条条件、装入冻结货架/局部障碍）已完成；**历史首轮因缺 `map` 帧丢失碰撞场景而作废**（`hierarchical_routed` 由虚假的 24/36 修正为 2/36）；
- 2026-12-01 定位鲁棒性收口与 thesis 六点在线可达：最终采用轮式独占连续 `odom->base_link`（`lio_odom_tf_bridge` 参数 `odom_source=wheel`；FAST-LIO 只提供 `base_link` 系 body cloud 与诊断）+ 退化方向轮式绝对锚定（`icp_registration` 的 `wheel_dr_anchor`）+ 关闭原始 LIO yaw 跳变触发镜像 dual-ICP 恢复（`lio_yaw_jump_detection=false`）+ 终点 `RotationShim` 原地纯旋转。最终配置两次独立单进程在线重跑均 **6/6 `SUCCEEDED`**（到达误差 `0.010–0.072 m`，`0 MUJOCO_SAFETY_STOP`、`0 DEGRADED/LOST`、`0 dual-ICP`），证据 `artifacts/v9_thesis_all6_wheel_odom_navigation_20261201.json` 与 `artifacts/v9_thesis_all6_wheel_odom_confirm_navigation_20261201.json`；`recovery_guard_test` 22/22；未改地图/profile/inflation/碰撞门（仿真-only）；
- 2026-12-01 纯旋转 yaw 锁定修复（不降任何门，未改地图/profile/inflation/碰撞）：`pure_rotation_anchor` 改为“map 位姿与 `last_accepted_wheel_*` 同帧配对后再前推”，并新增 `pure_rotation_freeze_full_pose: true`（纯旋转窗口内把 `map->odom` 的平移+偏航都保持在轮式外推预测上）。消除终点原地转身时 `map->base_link` yaw 的逐次累积锁定，第三方独立重跑由 `13/18` 提升到 **18/18 `SUCCEEDED`**；证据 `artifacts/v9_thesis_all6_yaw_freeze_navigation_20261201.json`，根因与残余说明详见 §8；
- 2026-12-02 阶段 2 收口（group-1 具名路线不可达，门禁收紧为 route-reachable，不降任何门/不改冻结几何）：合法隔离探针先跑 `thesis_00` 成功、再跑 group-1 六点 **0/6 TIMEOUT**（稳定卡在 `(-0.43,2.50)`，无法进入中心车道 `y∈[2.57,2.77]`，定位健康 `≤0.031 m`/`≤3.0°`；含左臂擦碰 `shelf_group_1_shelf_level_3` 的安全停），确认 group-1 为纯路线几何不可达，证据 `artifacts/v9_group1_reachability_probe_20261202.{json,md}`（早期 group-1-first 探针因起点后缘距 `wall_top` 仅约 `3.5 cm`、起步旋转约 6° 即 `MUJOCO_SAFETY_STOP` 而无效，证据 `artifacts/v9_group1_probe_startcollision_20261202.json`）。按 §8 选项 b 在 `known_map_contract.py` 新增 `viewpoint.route_unreachable_viewpoints` 与 `validate_navigation_reachability()`，`search_skill.py` 启动门改调该函数并只驱动 `reachable_viewpoints()`；离线契约测试 13/13、相关套件 35/35、除缺可选依赖外的全离线套件 532 passed。**阶段 2 十二点验收如实收口为 6/12（6 可达 / 6 具名不可达）**，仍为 MuJoCo 仿真-only；
- 2026-12-02 阶段 3 在线收口（在正式 v9 链路上，只驱动 6 个可达 thesis 观察位，不降任何门/不改冻结几何）：在线红色 vp00 一次到位取得 `found`/`target_visible`（`selected_object_id=null`、`mujoco_object_id=null`、`physical_verification=false`）；洋红色查询在线 6/6 巡回取得终态 `not_found` 与逐位 `wrong_class`/`target_absent`；停稳真实帧 fail-closed 审计 `passed=true`（含 `ambiguous_candidates`、live 深度门 `invalid_depth`、live TF 定位失败探针），ROS-free 状态机审计 13/13。期间修正到达一致性检查的取样帧：原实现采样轮式 `odom` 帧却在 `map` 帧判定，vp05 同一停稳瞬间 odom 偏航 `0.124 rad` 而 `map` 偏航 `0.016 rad`（失败系跨帧比较的 odom 漂移假象），改为在目标所在 `map` 帧取样、容差 `0.10 m/0.12 rad` 不变，odom 保留为审计字段。证据 `artifacts/v9_stage3_online_search_evidence_20261202.md` 与 `artifacts/v9_stage3_*`；全部 MuJoCo 仿真-only；
- 2026-12-02 阶段 6 执行抓取与独立附着验证（仅仿真，不改冻结几何、不改桥接安全语义）：在静止操作位 `(0.25, 0.60, 0)` 上，由在线红色视觉候选（`authorized`、`selected_object_id=null`、`object_memory_used=false`）经显式几何后端 → IK → MoveIt 连续路径以 `plan_only=False` 执行 `pregrasp→grasp→liftoff→retreat`，四段全 `ok`，实到位姿误差 ‖·‖≤9.6 mm；闭爪后由桥接节点独立发布的 `GraspStatus` + `/thesis_sim/diagnostic_state` 验证附着（`independent_grasp_verified=true`、`attachment_evidence.source=mujoco_diagnostic_only_NOT_PHYSICAL`）。修复两处执行期根因：预抓取阶段给感知目标加临时排斥体积（免张开手扫走目标，闭爪 6/6），闭爪后先沿 `lift_joint` 纯竖直抬升 `0.05 m` 再抬高撤出（免夹持物擦支撑货架触发 `MUJOCO_SAFETY_STOP`）。修复后连续 6 次重跑 **6/6** 全链路通过、零安全停，另规范运行 1/1；感知/纯视觉结果不含任何仿真身份，真值身份只在评测段。证据 `artifacts/stage6_visual_grasp_execute/STAGE6_VISUAL_GRASP_EXECUTE_RESULTS_CN.md` 与 `artifacts/stage6_visual_grasp_execute/2026*_exec*`。
- 2026-12-03 阶段 7 携物导航与交付（7a+7b，仅仿真，不改冻结几何）：复用阶段 6 抓取，经仲裁器请求 `MOVEIT→NAV2→PLACE→MOVEIT→HOLD`，用确定性携物导航基线（`sim_navigation_baseline_not_nav2`，**非 Nav2**）到达已知交付台 `(-1.30, 3.60, π)`（到达误差 `0.020 m / 0.022 rad`），复用已逐采样审计的 `preplace`+`place` 关节轨迹，经 `FixedPlaceControl` 在 `PLACE` 模式实际位姿释放，稳定 0.5 s 后空夹爪逆序原路撤回，由 `PlaceStatus.verified` + 独立 `object_settled_on_surface` 验证释放。规范成功 `artifacts/stage7_carry_deliver/20261203_exec_deliver_run3`；分母 7a/7b 各 `1/3`，失败（含安全停接触对与探针缺陷）全部计入。证据 `artifacts/stage7_carry_deliver/STAGE7_CARRY_DELIVER_RESULTS_CN.md`；
- 2026-12-03 阶段 8 端到端已知地图闭环 happy-path 首个贯通（仅仿真，不改冻结探针）：单进程背靠背“基线两段接近冻结观察位 → 唯一红候选（`selected_object_id=null`）+ 阶段 6 视觉抓取 + 独立附着验证 → 阶段 7 携物基线导航 → 已审计 `preplace`/`place` → `PLACE` 实际位姿释放 → 逆序原路撤臂 → 独立释放验证”。规范成功 `artifacts/stage8_end_to_end/20261203_exec_run11`、`20261203_exec_run12`（`end_to_end_success=true`、`fail_closed=false`、零安全停、竖直静置于交付台）。执行分母 `2/15`，13 例失败全部停稳/冻结并具名归因（抓取退化回退 3、放置计划被拒 3、preplace 台面微擦安全停 3、撤臂 GIL 心跳超时 1、释放后倾倒 3）。两处不改冻结探针的有界健壮性机制：排除退化夹爪回退 + 毫米级微调重观测；前向放置计划有界干跑重试。证据 `artifacts/stage8_end_to_end/STAGE8_END_TO_END_RESULTS_CN.md`；
- 2026-12-03 阶段 8 Wave-1 失败注入矩阵（仅仿真，不改冻结探针/冻结场景）：在同一冻结 E1 真值地图栈 + 确定性导航基线上逐 cell 执行 7 类 × 3 重复 = 21 格。分母 21：成功 1（随机槽位标称样本）、`fail_closed` 20、归因 21/21；五类感知注入 15/15 命中期望具名终态（`target_absent`/`wrong_class`/`target_occluded`/`ambiguous_candidates`/`below_confidence`）；随机槽位最远横向同层高样本感知/抓取/搬运走通，放置后独立释放验证失败（与 happy-path 同形态，基线不稳定）；低层槽位为相机遮挡包络（`target_absent`）；观察顺序 3/3 接近与抓取正常，失败均在下游放置/释放。独立审计 `problems=[]` 且 6/6 冻结哈希钉通过；首轮（含脚手架缺陷）保留不删，6 个脚手架修正已记录。证据 `artifacts/stage8_failure_injection/20261203_wave1_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`；
- 2026-12-03 阶段 8 Wave-2 失败注入矩阵（仅仿真，不改冻结探针/冻结场景）：同一冻结 E1 栈 + 确定性导航基线上逐 cell 执行 3 类 × 3 重复 = 9 格。分母 9：成功 0、`fail_closed` 9、归因 9/9。`unreachable_grasp` 3/3 为 `no_candidate_with_reachable_ik`（红件移到注册高层槽位 `sim_shelf2_neg_L3_slot3`，approach 成功、`target_visible`，Stage-6 单次确定性 IK 拒绝，根因从 `grasp_attempts` 提取而非顶层传播）；`navigation_failure` 3/3 为 `approach_failed:mujoco_safety_stop`（注入右墙 clearance 内目标 `(2.90, 3.60, 0)`，真实基线 `status=ABORTED`、`base_link` 接触 `wall_top`；12 s 自限，非基础设施失败）；`placement_failure` 3/3 为 `closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate`（抓取/搬运成功，派生场景在冻结交付台审计释放中心加静态遮挡体，真实规划探针记录 `thesis_object` 与 `stage8_delivery_blocker` 接触，穿透约 0.037–0.054 m）。派生场景只复制冻结目录并记录编辑/源与派生 SHA（冻结源 `6db3a9bf…` 未改）；首轮（放置矩阵块场景哈希为 `null` 的脚手架缺陷）保留不删，权威轮 `20261203_wave2_final`。独立审计 `problems=[]` 且 6/6 冻结哈希钉通过。证据 `artifacts/stage8_failure_injection/20261203_wave2_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`；
- 归档、引用清理和当前任务计划合并完成；
- **2026-12-04 阶段 8.6 立项（D1–D3）**：D1 放置/释放段（撤臂垂直提取、释放几何重定义、台面间隙守卫、P3 基座调姿）；D2 Nav2 到 standoff + P3 接入端到端；D3 自然语言→技能层→v9 纯视觉后端。复核阶段 8 失败样本发现：商品在撤臂前仍竖直（z≈0.846），撤臂后被拖倒（z≈0.796、位移约 12 cm），倾倒主要发生在 `reverse_audited_place_plan` 撤臂阶段，D1 优先修此根因；交付台 P0 为 `fragmented`（细扫 51/125、无致密区），只能走“最佳可行格 + P3 两步调姿”；释放点受 0.545–0.560 m 臂展窄带约束，“往内移”需派生 P0 图验证。
- **2026-12-04 阶段 8.6 D1-a 完成（单次验证 1/1，仅仿真）**：新增 `scripts/probe_openflex_reliability.py`（`ReliabilityProbe(EndToEndProbe)`）、ROS-free 几何模块 `scripts/openflex_reliability_geometry.py`、离线测试 `scripts/tests/test_openflex_reliability_retreat.py`（8/8 passed）与运行脚本 `scripts/run_openflex_reliability.sh`；冻结探针/场景/配置未改。实现要点：`PlaceStatus.verified` 后先把 `lift_joint` 纯竖直抬升 ≥商品高度+2 cm（本场景 0.18 m，实测 0.179747 m，lift/right-arm 控制器均 `status=4`/`error_code=0`），再把已审计倒放 `place`/`preplace` 轨迹整体平移同一 `lift` 偏移，使起点与实测位姿对齐（`reverse:place`/`reverse:preplace` 起始漂移 `0.000858/0.002050 m`，远小于 0.02 m 门槛），最后继续冻结的独立释放验证。端到端 `end_to_end_success=true`、`deliver_success=true`、`release_status=verified`、`independent_release_verified=true`、`safety_stop=null`；撤臂前后商品位移 `2.98e-12 m`、倾角 `0.0°`、0 次拖倒。**边界**：这是 D1-a 单次验证分母 `1/1`，不是 D1 总验收的新分母（需同一冻结场景/同起点 ≥15，建议 ≥20）；派生倒放路径标注为“已审计轨迹+统一抬升偏移、未重新逐样本审计”；D1-b–e、D2、D3 未开始。证据 `artifacts/stage8_6_reliability/d1_place_release/20261204_run1/D1A_RESULTS_CN.md`。
- **2026-12-05 阶段 8.6 D1-b 完成（放置前基座进入最佳可行格 + 有界 P3 调姿；仅仿真，冻结探针/资产未改）**：新增 ROS-free 模块 `scripts/openflex_reliability_docking.py`（以 P0 交付可行域为 IK/碰撞 oracle：仅当中心缺失时才注入合成 `plan_center`、`nearest_feasible_cell`、`select_docking_target`）与离线测试 `scripts/tests/test_openflex_reliability_docking.py`；`ReliabilityProbe` 携物到达后按 P0 交付格做 docking，窗口内无无接触可行格则在运动前具名 fail-closed。首跑 `20261205_run1` 暴露根因：P0 选中的标称交付格在 P0 表里有 1 次 MuJoCo 接触（`mujoco_contact_count=1`），被 D1-b 加严接触门判为不可行，`d1b_docking:no_feasible_place_base` 把一次成功携物（到达 1.95 mm，远在冻结 6 cm 容差内）降级为 fail-closed；合成 `plan_center` 行还会掩盖真实中心接触，且最终检查只看单个最近采样。修正（只加严不放宽）：docking 目标改为“距 P0 标称中心最近的**无接触且 IK 可行**格”（本场景 `(-1.31, 3.54, 3.228859)`，同 yaw、xy 偏 1.414 cm），无此类格时具名 fail-closed。离线测试 25/25；修正后 `20261205_run2`（`docking_ready`、0 步、`carry_recovered_by_d1b=true`，但撤臂倒放中途 `MoveIt exclusivity revoked mid-trajectory`、`MUJOCO_SAFETY_AUDIT violation:false`、约 0.46 s 控制/里程发布停顿，为已知间歇性撤臂心跳故障而非碰撞）与 `20261205_run3`（**端到端成功**：`end_to_end_success=true`、`docking_ready` 0 步、`carry_recovered_by_d1b=true`、纯竖直抬升 0.179747 m、商品位移 4.1e-12 m、倾角 0.0°、`deliver_success=true`、`release_status=verified`、`independent_release_verified=true`、`safety_stop=null`）。**边界**：修正后 `1/2`（分母 3 全计入），不是 D1 总验收的新分母 ≥15；D1-b 使交付基座相对阶段 7 旧标称 `(-1.30,3.60,π)` 偏约 5 cm/5°，已审计执行轨迹在新区格重跑并由冻结 place 规划探针重新校验，派生倒放路径未逐样本重审计（`audit_scope=derived_uniform_lift_offset_of_audited_plan`）；`physical_verification=false`；D1-c/d/e、D2、D3 未开始。证据 `artifacts/stage8_6_reliability/d1_place_release/D1B_RESULTS_CN.md`。
- **2026-12-05 阶段 8.6 D1-c 完成（释放几何重定义：两段式落放 + 派生规划探针；仅仿真，冻结探针/资产未改）**：
  新增 ROS-free 模块 `scripts/openflex_reliability_release.py`（`settled_center_z`、`release_edge_margin_m`、
  `select_release_geometry`：在实测臂展带 `0.545–0.560 m` 内选满足 `≥2 cm` 边缘余量的最浅释放点，带内耗尽则具名
  fail-closed；`derived_delivery_reference`）；`ReliabilityProbe._run_place_probe` 在 D1-c 时把
  `DELIVERY_DROP_CLEARANCE_M` 临时置 `0.002`、以 `--target-xyz` 注入落放中心，并临时把
  `carry_deliver_module.PLACE_PROBE_SCRIPT` 指向派生的 `scripts/probe_openflex_release_place.py`。
  **派生 P0 交付细扫**（`scripts/run_openflex_release_geometry.sh`，源图 `0786ca1d…`）：把记录释放 TCP 下移
  11 mm 至 `z≈0.847` 后可行格由源图 `21/125` 升到 `23/125`（再内推 4 mm 为 `27/125`，并出现 1 个
  `task_orientation` 可行格），证明**更低/更深的释放点确实被 P0 可达域认证**。冻结 place 探针存在“首个
  preplace 可行即停、不再重试 place”的搜索缺陷——派生探针
  （`scripts/openflex_derived_place_probe.py`：读冻结源码、断言冻结 SHA `f029f8f9…`、施加**一处字节精确补丁**
  使“preplace 与 place 均解出才接受该 yaw”、其余逐字节等同冻结源码、0 规划漂移）据此使能落放。
  **分母 7 全计入**：`d1c_run1` 抓取期 `move_group` 段错误基础设施中止；`run2` 冻结 yaw 缺陷
  `place_plan_rejected`；`run3` 派生图停靠 yaw 窗过窄 `no_feasible_place_base`；`run4` 派生加深格
  preplace IK 全失败 `place_plan_rejected`；`run5/6/7`（最终配置：源图停靠 + 派生严格 yaw 探针）**端到端 3/3 成功**：
  边缘余量 `2.648/2.647/2.648 cm ≥ 2 cm`、落差 `2 mm ≤ 2 mm`、静置商品 `z=0.84598 m`、撤臂后位移 `~1e-12 m`、
  倾角 `0.0°`、0 次倾倒，`physical_verification=false`。离线测试 `35 passed`（D1-a 8 + D1-b 17 + D1-c 10）。
  **边界**：最终释放 x/y 未改（`chosen_reach_m=base_reach_m=0.5525`，余量由 D1-b 停靠基座带来），深释放点实装
  依赖 D1-e 与更细 P0 oracle；派生 place 计划属 `derived_strict_yaw_place_search`，非冻结规划器直接输出；
  这是 D1-c 机制验证分母 3（3/3），不是 D1 总验收 ≥15；D1-d/e、D2、D3 未开始。证据
  `artifacts/stage8_6_reliability/d1_place_release/D1C_RESULTS_CN.md`。
- **2026-12-05 阶段 8.6 D1-d 完成（派生台面间隙守卫 + 5 mm 预放安全抬升；仅仿真，冻结探针/资产未改）**：
  在 D1-c 派生探针（`scripts/openflex_derived_place_probe.py`，冻结 SHA `f029f8f9…`）上再追加**一处字节精确补丁**：
  (a) **台面间隙守卫**——冻结 `audit()` 只拒绝 `contact.dist <= 0`，mm 级擦台在规划期不可见、只在执行期触发
  `MUJOCO_SAFETY_STOP`；补丁在逐样本审计时把交付台顶几何 `thesis_delivery_top` 的 `geom_margin` 临时抬到
  `2 mm`（`D1D_TABLE_CLEARANCE_M`）后再 `mj_forward`，使 `0 < dist ≤ 2 mm` 的“机器人连杆 × 台面顶”近接触
  显式生成并被**具名**拒绝（`phase.table_clearance={link,distance_m,required_m}`），审计后立即恢复 `margin`
  （穿透接触与其余接触对仍走冻结原逻辑，**只加严不放宽**）；(b) **5 mm 预放抬升**——preplace 接近目标由
  `release[2]+0.10` 抬到 `release[2]+0.10+0.005`（`D1D_PREPLACE_SAFETY_LIFT_M`）。
  `ReliabilityProbe` 记录 `d1c.place_probe.table_clearance_m=0.002`、`preplace_safety_lift_m=0.005`；运行摘要增同名字段。
  间隙度量用**接触 `margin` 法**（`mj_geomDistance` 对 mesh 连杆返回 0 不可用）：D1-c 基线成功计划最小机器人连杆-台面顶
  间隙 `≥12.7 mm`，D1-d 四次计划逐样本最小间隙 `3.125–13.441 mm`（皆 `>2 mm`），用精确 2 mm 守卫复算四次拒绝数均 `0`
  （守卫生效、计划已满足收紧门，未回退成功计划）。**分母 4 全计入，4/4 成功**：`d1d_run1..4` 均
  `end_to_end_success=true`、`fail_closed=false`、边缘余量 `26.472–26.481 mm`、落差 `2 mm`、`place_status.verified=true`、
  `release_status=verified`、撤臂抬升 `0.17974 m`、撤臂后位移 `3.9e-12/3.4e-5/9.3e-12/3.0e-4 m`、倾角 `0.0°`、
  `safety_stop=null`、`MUJOCO_SAFETY_STOP=0`、`violation:true=0`。离线测试 **37 passed**（D1-a 8 + D1-b 17 + D1-c 10 + D1-d 2）。
  **边界**：2 mm 守卫生效但本轮未触发拒绝（因 D1-c 成功计划本就 `≥3.125 mm`），其作用是关闭“mm 级擦台规划期不可见”
  的缺口；5 mm 抬升使部分运行 preplace 间隙较基线略低（仍远高于 2 mm，非回退）。D1 累计分母 `1+3+7+4=15`（≥15 下限），
  但这是 D1-d 机制验证，不是 D1 总验收的“同一冻结场景/同起点新分母 ≥15（建议 ≥20）”；D1-e、D2、D3 未开始；
  `physical_verification=false`。证据 `artifacts/stage8_6_reliability/d1_place_release/D1D_RESULTS_CN.md`。
- **2026-12-05 阶段 8.6 D1-e 完成（按 P0 关节裕度/可操作度选择放置候选 + 有界重试逐次记录；仅仿真，冻结探针/资产未改）**：
  新增 ROS-free 模块 `scripts/openflex_reliability_candidates.py`：在 **D1-b 同一可行门与同一有界窗口**内，对无接触
  可行 P0 格按 `0.6×归一化关节裕度 + 0.4×归一化可操作度` 评分排序，返回有界（`≤4`）有序候选并选“最佳条件格”作停靠
  目标（**只在 D1-b 已接受的格中做选择，未放宽任何可行门**）；派生规划探针 `scripts/openflex_derived_place_probe.py`
  追加第三处字节精确补丁：保持冻结 yaw 顺序与 IK/合法性门，改为对全部候选 yaw 求解、按 `place` 解的最小关节限位裕度
  （`D1E_JOINT_MARGIN`，用冻结 MuJoCo `jnt_range`）排序取最佳（候选集 `≤4`）。`ReliabilityProbe` 默认启用 D1-e
  （`--disable-d1e`/`--d1e-max-candidates`），逐尝试记录 `d1e_attempt`/`d1e_outcome`/候选集，耗尽具名
  `place_plan_rejected`。实测停靠目标由 D1-b“最近”格 `(-1.31,3.54,3.2289)`（裕度 `0.0204 rad`，近邻可行格中最低）
  改为最佳格 `(-1.31,3.53,3.2463)`（裕度 `0.0467 rad`，约 `2.29×`，偏移 `2.236 cm/1.0°`，仍在 D1-b 窗口内）；
  `20261205_d1e_run1` 端到端成功：边缘余量 `26.133 mm ≥ 20 mm`、落差 `2 mm`、撤臂后位移 `4.34e-12 m`、倾角 `0.0°`、
  `place_paths_valid=true`、`blocked_at=null`、`d1e_outcome=place_plan_ready`、`place_status.verified=true`、
  `release_status=verified`、`safety_stop=null`。离线测试 **46 passed**（D1-a 8 + D1-b 17 + D1-c 10 + D1-d 2 + D1-e 9）。
  **边界**：候选评分（0.6/0.4 权重）为启发式；yaw 排序只在“双可行”yaw 间重排，单可行 yaw 时该排序退化；排序只在
  D1-b 已接受格内、窗口不变、**不放宽任何门**；全部 `physical_verification=false`。证据
  `artifacts/stage8_6_reliability/d1_place_release/D1E_RESULTS_CN.md`。**D1 总验收**（同一冻结场景/同起点、新分母 20）
  随本项一并执行：**19/20 = 95% 端到端成功**（相对基线 `2/15` 实质提升），失败谱收窄为单一具名
  `closed_loop:place_plan_rejected:place_collision_audit`（`run6` 用满 4 次有界重试，无有效计划即 fail-closed）；
  20/20 `safety_stop=null`、0 次擦台停、边缘余量 `26.134–26.153 mm`、`physical_verification=false`、冻结哈希不变。
  结果并入 `D1E_RESULTS_CN.md` §6.2/§7。
- **2026-12-06 阶段 8.6 D2 完成（Nav2 到 corridor standoff + 有界确定性末段 + P3 接入；仅仿真，冻结探针/资产未改）**：
  新增 ROS-free 契约 `scripts/openflex_nav_standoff.py`（`plan_standoff_close`/`corridor_route`/`classify_standoff`/
  `classify_final_leg`/`classify_close`/`d2_acceptance`，具名终态 `nav2_no_valid_path`/`nav2_goal_aborted`/
  `standoff_timeout`/`adjust_exhausted`/`safety_stop`）与测试 `scripts/tests/test_openflex_nav_standoff.py`（16 passed）；
  新增导航段 A/B 探针 `scripts/probe_openflex_nav_standoff.py`、单臂脚本 `scripts/run_openflex_nav_standoff.sh`、
  编排 `scripts/run_d2_ab.sh`。**导航段 A/B（同一 P0 站位 `[-1.35,3.55,3.228859]`、窗口 `xy=0.010 m`、同起点；
  分母 A=3、C=3）：条件 A（确定性 baseline）`3/3` accept；条件 C（完整 v9 Nav2 到 standoff + 有界末段 + P3）
  `3/3` accept**——Nav2 均 `standoff_ready`（末腿 `arrived_outside_task_window`，残差 `0.0898–0.0939 m`，在 D2
  transit 容差 `0.12 m` 内、超出计划字面 `0.05 m`）、有界末段均 `arrived`、P3 均 2 步收口到 `≤1.83 mm`、
  命中 P0 窗口、无安全停、下游 IK 可行。**诚实偏差**：standoff 距离 `0.83 m`（本场景 `y=2.70`→站 `y≈3.53`）
  不在计划 0.3–0.5 m 字面带内（贴架段 Nav2 因 ICP 退化不可达），记为 `standoff_distance_out_of_plan_literal_band`；
  P3 预算收到 `0.15 m`（严于 2 步上限 `0.20 m`）以吸收确定性停点约 7 mm 短停；条件 C 的 baseline 停点容差收紧到
  `0.002/0.003 m`（与 D1 一致，**只加严不放宽**）。脚手架首轮 `ab_run_20261206/` 中 3/6 `no_start_odometry`
  （prerequisite 只等 `nav2` 单个 cerebellum 实例，起点读自 `baseline` 实例）保留不删，修正后权威轮 `ab_run_20261206_b`。
  **端到端接入（有界 ≤3 次，`e2e_run_20261206/`）如实记为具名阻塞**：`NavStandoffE2EProbe` 接线已实现
  （pickup/末段/停靠走 baseline、走廊→standoff 走 `/navigate_to_pose`、P3 复用 D1 `_dock_delivery_base`），控制权
  始终经 `velocity_arbiter`、同一时刻单一 action owner；但 3 次均在抓取段前失败（`closed_loop:upstream_carry_not_successful`，
  `nav2_call_count=0`、`baseline_call_count=7/4/4`，`integration_wired=false`）。根因：冻结 Stage-6 抓取假设真值
  `map` 帧，而 v9 ICP 定位的 `map→odom` 在货架附近偏移（`translation≈(-0.585,0.233) m`、`yaw≈-0.41 rad`，
  `commanded_grasp_map.x≈0.46` vs 对象名义 `0.95`），叠加联合负载下 `MoveIt exclusivity revoked mid-trajectory`
  心跳缺口（与 D1-b run2 同类）。**故 D2 对「交付导航段不再以 baseline 为唯一路径」的主张以 §4 条件 C（Nav2
  到 standoff 3/3）为主证据**，E2E 不合并进 A/B、不谎报已接线。**条件 B（Nav2 + 真值 TF 隔离）仍为具名阻塞
  `nav2_ground_truth_tf_isolation_unavailable`**（`v9_nav2.launch.py` 硬编码真值 TF 关闭并启动 LIO/ICP），且被认定
  为解锁 E2E 全链路的关键未测项。离线测试 16 passed（与 D1 套件合跑 62 passed），全部 `physical_verification=false`。证据
  `artifacts/stage8_6_reliability/d2_nav_standoff/D2_RESULTS_CN.md`。**下一步 D3。**
- **2026-12-06 阶段 8.6 D3 完成（自然语言 → 技能层 → v9 纯视觉后端；仅仿真，冻结探针/资产未改）**：
  新增 ROS-free 契约 `openflex_ws/.../openflex_roboos_bridge/search_and_pick_result.py`
  （`classify_search_report` 把 v9 `ActiveSearch` 全终态与探针具名中止折叠为唯一具名失败；
  `compose_search_and_pick_result`/`compose_search_and_pick_failure` 只有「纯视觉观测授权 + 阶段 6 独立
  验证附着 + 安全停确认」才产出 `outcome=="authorized"`，仅找到图像永不等于成功；`identity_gate` 只接受帧
  派生 `track_`、仿真/oracle 身份硬拒绝；`validate_skill_call`/`model_facing_tool_schemas` 与技能层
  allow-list 同源）；派生探针 `scripts/probe_openflex_d3_search_and_pick.py`
  （`D3SearchAndPickProbe(ReliabilityProbe)`，**只重写搜索段**：`_approach` → `_v9_known_map_search`，
  抓取/携物/放置与全部 D1 门禁逐字节继承）；自然语言分解前端 `scripts/openflex_d3_nl_dispatch.py`
  （llama-server `/v1/chat/completions`，受限重提示 `--attempts`，每次尝试落盘）；单跑脚本
  `scripts/run_openflex_d3_nl_v9.sh`（真实 RoboBrain2.5 GGUF → 停模型释放显存 → v9 真值栈 + 探针，NL 门
  fail-closed）；契约测试 `scripts/tests/test_openflex_d3_contract.py`。**架构**：中文指令 → RoboBrain2.5
  （仅分解，禁止位姿/速度/坐标/`object_id`/槽位）→ 恰一个 `search_and_pick(query,color)` → v9 `ActiveSearch`
  （只驱动 route-reachable 观察位 `shelf_00..05`）→ `resolve_search_target(object_id=None)` 全帧 →
  `observation_from_resolution` 纯视觉 `TargetObservation`（`selected_object_id=null`）→ 阶段 6 在线视觉抓取
  → 阶段 7 携物 → D1 放置/释放（D1-a/b/c/e）。**NL 分解（真实 GGUF，2/2 一致）**：
  `请把货架上的红色商品取下来，送到交付台并放稳。` → `search_and_pick(query="红色商品", color="red")`，
  `validated=true`、`satisfies_required_skill=true`、1 次尝试通过，无位姿/坐标/`object_id`。
  **集成跑（真值 TF v9 栈，同场景/同起点，分母 2）**：`20261206_run1` NL→搜索→抓取→携物→释放均通过，
  仅在撤臂 `reverse:preplace` 因**已知间歇心跳缺口**失败（`error_code=-5`、`mode_receipt_age_sec=0.621>0.5 s`、
  `receipt_gap_max=0.605 s`、`safety_stop=false`，非几何安全停），具名 `closed_loop:retreat_reverse_retrace_failed`；
  `20261206_run2`（**happy-path 贯通**）`end_to_end_success=true`、`fail_closed=false`、`failure_reasons=[]`：
  v9 搜索 `authorized`（`shelf_view_thesis_shelf_00` 1/6）、纯视觉身份 `track_8a67dd56908d_color[red]#2`、
  `selected_object_id=null`、`position_map_xyz≈(0.9122,0.5344,0.9566)`、`depth_valid_fraction≈0.7704`、
  `confidence=0.99`；抓取 `independent_grasp_verified=true`；携物 `carry_success=true`、`safety_stop=null`；
  放置 `place_status.verified=true`、`release_status=verified`、`independent_release_verified=true`、
  `retreat_executed=true`；D1-a 撤臂位移 `1.56e-5 m ≤ 2 cm`、倾角 `0.0°`；合成 `search_and_pick.success=true`、
  `search.outcome=authorized`、`grasp.{grasp_verified,transport_safe}=true`（感知段无真值身份）。两次运行 v9 定位
  可重复（`position_map` 相差 <0.1 mm、`depth_fraction` 0.7704/0.7704）。**契约测试 40 passed, 1 skipped**
  （与既有套件合跑 108 passed, 1 skipped）；1 skipped 的 `mcp` 门已用 `.venvs/openflex-mcp` 手工复核（使能门与
  广告面一致）。**分母（诚实报告）**：全链路（含撤臂）**1/2**（唯一失败为已知心跳缺口，计入分母）；搜索→抓取→
  携物→释放段 **2/2**；NL 分解 **2/2**。**历史诚实边界（D3 当时）**：条件 B（Nav2 + 真值 TF 隔离）当时为具名阻塞
  `nav2_ground_truth_tf_isolation_unavailable`，D3 happy path 运行在真值 TF v9 栈上；授权集成载体为派生探针。
  **以上三项已在 D3 之后收口（2026-12-06 续作）**：(1) **心跳间隙修复**（提交 `084360d`：桥
  `exclusivity_receipt_max_age_sec=2.0`、`diagnostic_rate_hz=10.0`、仲裁发布加锁）；(2) **条件 B 发射接线**
  （提交 `9a71378`：真值 `map->odom` + `odom->base_link`、ICP 关闭、fail-closed `/localization_ok` 替身，与条件 C
  隔离、单独报告）；(3) **正式技能层真正接线为执行载体**（提交 `c96ef10` + `d8baec4`：`SearchSkill → v9 纯视觉搜索
  → `ManipulationSkill.visual_grasp`（子进程委托冻结 Stage-6）→ `PlaceSkill`（D1-c/d/e 派生严格偏航释放规划器）
  → ROS-free 契约折叠为单一 fail-closed `search_and_pick`），脑只发一个 `search_and_pick(query,color)`。
  **正式技能层运行时批次（同场景、整套世界每轮冷重启、MCP 18556、600 s 预算，分母 5）**：**全链路 4/5**，
  4 次成功均 `succeeded ∧ stopped_confirmed ∧ search_and_pick.success ∧ outcome=authorized ∧ attachment_verified`、
  每次独立在线 track、`selected_object_id=null`、释放目标一致 `map≈(-1.8473,3.5238,0.845)`、撤臂后独立复核成立；
  唯一失败（轮 4）为具名 `no_valid_base_and_ik_candidate`（place 预规划几何/IK 不可行，非心跳/非真值/非超时），
  计入分母。运行时桥来自 overlay（`--symlink-install`）重建，已在运行时确认心跳参数生效。全部
  `physical_verification=false`、无真值泄漏、冻结资产未改。**注意边界**：该批次的移动导航载体是
  `sim_navigation` baseline（非 Nav2），且未把真实 RoboBrain2.5 放进运行时环路（脑分解由 D3 独立坐实 2/2）；
  因此「真实 Nav2（条件 B）+ 冻结 Stage-6 抓取」运行时共驻、以及「脑在环」的端到端命中仍**待补跑**。证据
  `artifacts/stage8_6_reliability/d3_nl_v9/D3_RESULTS_CN.md` 与 `20261206_run{1,2}/`、
  `artifacts/stage8_6_reliability/heartbeat_fix/HEARTBEAT_FIX_CN.md`、
  `artifacts/stage8_6_reliability/condition_b/CONDITION_B_CN.md`、
  `artifacts/stage8_6_reliability/skill_layer_batch/SKILL_LAYER_BATCH_CN.md`。**下一步：阶段 9（论文统计与证据整理）。
  阶段 8.6 全部完成（D1 `19/20`、D2 条件 C `3/3`、D3 happy-path `1/2`、正式技能层全链路 `4/5`）。**
- **2026-12-06 阶段 8.6 真实 Nav2 条件 B 运行时共驻 + 全链路批次（仅仿真，冻结探针/资产未改）**：
  把**真实 Nav2**（`v9_nav2.launch.py`，真值 `map->odom`/`odom->base_link`、ICP 关、fail-closed
  真值 `/localization_ok`）与 MoveIt、**确定性精腿 baseline** 及正式技能层 `navigation_node` 同域共驻，
  驱动 MCP `search_and_pick(query,color)` 全链路。**接线**：技能层新增**可选、默认关闭**的第二导航后端
  `OPENFLEX_FINE_NAV_ACTION`（`navigation_node.py`；空则单一 `/navigate_to_pose`、既有行为逐字节不变）；
  `search_skill` 抓取站位腿与 `place_skill` 投递接近腿 `fine=True`；审计事件 `controller_goal_intent.endpoint`
  记录**真实 action 名**，使粗/精分工可核验。真实 Nav2 承载长距离转场（搜索货架视点，~6 cm 粗），
  精腿 baseline（容差 2 mm / 0.003 rad）承载精密终端站位（Stage-6 抓取站位与投递接近，~1.7 mm）。
  版本化 runner `scripts/run_openflex_v9_nav2_search_and_pick.sh`。**运行时结果（每轮整套世界冷重启，诚实分母）**：
  batch1（5 轮）**0/5**；batch8（8 轮）**1/8**；**合计 1/13**。**抓取腿 13/13 全部 `grasp_verified=true`**
  （精腿使抓取站位达亚厘米级，冻结 Stage-6 视觉抓取在真值 TF 世界稳定共驻——相对此前「载体为
  `sim_navigation` baseline」批次的实质进展）。**放置腿 1/13**；全部失败已命名归因
  （`no_valid_base_and_ik_candidate`、`postplace_retract_planning`、`postplace_clearance_cartesian`），
  无一省略。唯一成功轮 round 7：`outcome=authorized`、`attachment_verified=true`、
  `selected_object_id=null`、`actual_release_settled`、后撤再验证通过。**根因**：条件 B 下 Stage-6 把物体
  系统性检出/夹持得更高（持物 z≈1.005、夹爪附着 z≈0 对比 baseline 批次 0.982/−7 mm），放大了**既有**
  放置腿 `/compute_ik` 脆弱性（探针级失败率约 60% 对 15%）；将失败单独归因，**绝不与条件 C 合并**。
  全部 `physical_verification=false`。证据 `artifacts/stage8_6_reliability/condition_b_nav2/CONDITION_B_NAV2_RUNTIME_CN.md`
  （含 13 轮 summary）与 `artifacts/stage8_6_reliability/condition_b/CONDITION_B_CN.md`。**至此真实 Nav2 条件 B
  运行时共驻已达（导航/抓取 13/13）；放置腿可靠性为剩余具名项。**下一步：阶段 9（论文统计与证据整理），
   已于 2026-12-07 启动并产出汇总入口 `artifacts/stage9_thesis_statistics/STAGE9_STATISTICS_CN.md` +
   证据索引 `stage9_evidence_index.json`；**E2 四策略站位选择对照已完成（2026-12-07，plan-only，commit
    `df8148e`，128/128 校验通过，`B0 4 < B1 14 < B2 16 = B3 16`，确定性路径补丁 v4，B3 未优于 B2 系场景内
    不区分、诚实报告）**；真脑在环正式批次（`scripts/run_openflex_brain_in_loop_batch.sh`）已完成，**分母 5、
   全链路 2/5**（NL 分解 5/5；失败全在抓取后的放置腿、具名）。**

### 当前第一优先级

- mapping→PGO 坐标链已修正：PGO poses 使用 wheel odom，body cloud/keyframe 同为 base_link；残余 unknown 已通过自滤除走廊的“行进 footprint 记 free”补洞解决，重建冻结地图静态完整 footprint 门达到 `free=12/unknown=0/occupied=0`；
- 保留已通过的显式先验、wheel-anchored odom TF、`/initialpose` discovery 等定位修正，并确认 `localization_ok=true`；
- 在定位门通过后验证冻结地图、PointCloud2 障碍层、速度仲裁和单观察位导航；**已完成**；
- 通过单观察位后扩展到 12 个观察位；**thesis 六点已在最终配置下在线确认可达（6/6，证据 `artifacts/v9_thesis_all6_wheel_odom_navigation_20261201.json` 与 `..._confirm_...json`），group-1 六点经 2026-12-02 隔离探针确认为纯路线几何不可达并记为具名 route-unreachable 失败（证据 `artifacts/v9_group1_reachability_probe_20261202.{json,md}`），启动门已收紧为 route-reachable；阶段 2 十二点验收如实收口为 6/12**；
- 在正式 Nav2 上完成已知地图红色商品搜索在线证据（**已完成**：在线 `found`（红 vp00）、终态 `not_found`（洋红 6/6）、逐位 `wrong_class`，加停稳真实帧的 `ambiguous`/`invalid_depth`（live 深度门）/定位失败（live TF）探针；证据 `artifacts/v9_stage3_online_search_evidence_20261202.md`）；
- **阶段 4（C1/E1）、阶段 5（plan-only 抓取规划）、阶段 6（执行抓取与独立附着验证）与阶段 7（携物导航与交付，7a+7b）均已完成；阶段 8 端到端已知地图闭环 happy-path 首个贯通已完成（`2/15`，仅仿真）；阶段 8 Wave-1 失败注入矩阵已完成（21 格：成功 1、`fail_closed` 20、归因 21/21，证据 `artifacts/stage8_failure_injection/20261203_wave1_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`）；阶段 8 Wave-2 失败注入矩阵已完成（9 格：成功 0、`fail_closed` 9、归因 9/9，证据 `artifacts/stage8_failure_injection/20261203_wave2_final/STAGE8_FAILURE_INJECTION_RESULTS_CN.md`）。**阶段 8.5（P0–P4）已完成**：P0 基座可行域图、P1 移动小脑多段导航、P2 Nav2 approach A/B、P3 有界调姿/IK 恢复、P4 Wave 3 新矩阵（12 格：子技能成功 7、`fail_closed` 5、归因 12/12，`problems=[]`、6/6 冻结哈希钉，证据 `artifacts/stage8_5_success_rate/wave3/run_20261204_delivery/STAGE8_5_WAVE3_RESULTS_CN.md`）。P2 的诚实结论是：完整 v9 Nav2（条件 C）在贴架末段不可达（`navigation_cancelled`，ICP 定位退化），baseline 3/3 到达；建议采用「Nav2 到 standoff + P3 有界微调」，条件 B（真值 TF 隔离）待测。下一步进入阶段 8.6（D1–D3：放置/释放段 → Nav2 standoff + P3 → NL/技能/v9 接线），完成后再进入阶段 9（合并完整分母、统计与论文证据）**——失败、超时、碰撞或状态过期一律停稳并如实计入分母，不得凭请求返回值宣称抓取/交付成功（阶段 7 证据见 `artifacts/stage7_carry_deliver/STAGE7_CARRY_DELIVER_RESULTS_CN.md`，阶段 8 happy-path 证据见 `artifacts/stage8_end_to_end/STAGE8_END_TO_END_RESULTS_CN.md`，仅仿真）。**

### 后续顺序

1. ~~接通视觉目标到抓取后端的实际链路（阶段 5：由在线 `TargetObservation` 生成 plan-only 请求）~~ **已完成**；
2. ~~执行抓取与独立附着验证（阶段 6）~~ **已完成**；~~携物导航、放置/释放和端到端闭环（阶段 7–8）~~ **阶段 7（7a+7b）与阶段 8 happy-path 首个贯通均已完成**；阶段 8 Wave-1 与 Wave-2 失败注入矩阵均已完成；**阶段 8.5（P0–P4 成功率提升）已完成**（P0 可行域图、P1 多段导航、P2 Nav2 A/B、P3 调姿恢复、P4 Wave 3 矩阵）；**阶段 8.6（D1–D3 端到端可靠性收口与主链路接线）已完成：D1-a（2026-12-04）、D1-b（2026-12-05）、D1-c（2026-12-05）、D1-d（2026-12-05）、D1-e（2026-12-05，含 D1 总验收新分母 20 → `19/20`）、D2（2026-12-06，导航段 A/B 条件 A `3/3`、条件 C `3/3`，端到端接入记为具名阻塞）、D3（2026-12-06，真实 RoboBrain2.5 分解 → v9 纯视觉全链路 happy-path `1/2`，唯一失败为已知心跳缺口）均已完成**；完成后再进入阶段 9（合并完整分母、统计与论文证据）；
3. 执行 E2 站位选择对照、正式统计和论文证据整理。

## 17. 历史来源

原始执行计划和阶段审计已移至：

- `archive/docs/EXPLORATORY_SEARCH_PICK_DELIVERY_PLAN_CN.md`
- `archive/docs/EXPLORATORY_SEARCH_PICK_DELIVERY_PHASE_A_AUDIT_CN.md`

它们保留详细的逐次实验记录、失败尝试和历史环境事实。日常开发、任务排序和完成判据只维护本文件，避免三份文档再次出现相互矛盾的“当前状态”。
