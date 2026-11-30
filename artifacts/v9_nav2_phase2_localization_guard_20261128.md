# v9 Nav2 阶段 2 定位回归记录

日期：2026-11-28  
范围：MuJoCo v9 known-map 定位与 Nav2 readiness gate；无底盘导航目标、无真实硬件验证。

## 结论

阶段 2 的单目标导航尚未开始。此前在显式先验 `(0.13, 0.825, 0)` 下，ICP 网格种子虽限制在 0.30 m 内，精配准却跳到约 `(-0.54, 1.79, -10.3°)`，偏移 `1.167 m`，并曾通过连续质量门。该候选 footprint 仅有 4320/8463 个栅格采样为 free，另有 1343 个 occupied、2800 个 unknown/越界；点云残差通过并不能证明地图位姿正确。

初次回归的错误候选曾使 readiness gate 放行并启动 Nav2，但控制模式仍为 HOLD，没有切换 NAV2 控制权，也没有发送目标。随后在 ICP 中增加显式 `/initialpose` 的粗配准候选和最终精配准位姿约束。超出 `manual_pose_xy_search_radius=0.30 m` 或 `manual_pose_yaw_search_range=0.25 rad` 的候选会被拒绝，定位保持 HOLD；后续自动全局重定位也因重复货架候选不唯一而被拒绝，修复后的 readiness gate 没有放行。

## 回归数据

- 起点 `(0.13, 0.825, 0)`：手工候选最终偏移 `1.167 m / 0.196 rad`，被先验门拒绝；全局重定位最佳/次佳分数 `0.0729 / 0.0822`，差值 `0.0092` 小于要求的 `0.025`。
- known-map 观察位 `(-0.0525, 0.43, 0)`：完整 Nav2 footprint 在冻结地图均为 free；27/27 粗配准结果超出人工先验。最低分候选为 `(-0.19, 2.19, -19.7°)`，分数 `0.0747`，偏移 `1.761 m / 0.344 rad`；footprint 采样仅 929/8463 个为 free，其余主要为 unknown/越界。
- 12 秒静止基线：轮式里程计位置和 yaw 变化均为 0；FAST-LIO x/y/yaw 跨度分别约 `0.0129 m / 0.0033 m / 0.0059 rad`；同步轮式/LIO 相对位置误差最大 `0.0075 m`、RMSE `0.0037 m`。
- 修正 QoS 后，基线采集器收到 2 个 transient-local `/localization_ok=false` 样本；Nav2 未启动，未发送目标。MuJoCo 安全审计 `violation=false`。

## 验证

- `icp_registration` 构建成功。
- ICP C++ 单测 6/6 通过，其中新增人工先验门测试 4 项。
- v9 Nav2 launch wiring 测试 6/6 通过；Python 编译和 `git diff --check` 通过。
- 完整 `colcon test` 中 3 项 lint 未通过：`lint_cmake`/`uncrustify` 扫描到包内既有的生成 build 文件及历史格式差异，`xmllint` 超过 60 秒超时。C++ 单测均通过。

## 下一步门槛

先核验 runtime scene、`/fastlio2/body_cloud`、冻结 3D PCD 和 2D occupancy map 的坐标系、原点及传感器外参。只有明确的 map 初始位姿能通过 footprint free-space 检查，且 ICP 在显式先验范围内稳定提交并持续报告 healthy，才发送第一个 Nav2 观察位目标。该段是 2026-11-28 的历史门禁，后续修正与目标证据见本文末尾。

## 2026-11-29 运行回归补充

本次回归仍为 MuJoCo 仿真，不计入真实硬件或正式导航成功率。修正和证据如下：

- v9 人工先验收紧为 `manual_pose_xy_search_radius=0.10 m`、`manual_pose_yaw_search_range=0.10 rad`；6 项 launch wiring 测试通过。
- `lio_odom_tf_bridge` 增加 v9 专用的 wheel 初始平面锚定：第一帧 FAST-LIO 只对齐到同一时刻轮式里程计，后续保留 FAST-LIO 相对运动；普通 MuJoCo core 默认关闭此选项，v9 launch 显式开启。
- `/initialpose` 发布器改为等待 ICP 订阅者发现后只发布一次，避免 DDS discovery 竞态。最终回归中显式先验被接收，`(-0.0525,0.43,90°)` 初始质量为 `inlier=0.788, RMSE=0.183 m, p50=0.085 m`，`(0.20,0.60,90°)` 初始质量为 `inlier=0.859, RMSE=0.153 m, p50=0.058 m`；连续质量门通过，`localization_ok=true`，Nav2 lifecycle 全部 active。
- Nav2 relay 将地面回波过滤阈值设为 `filter_min_z=0.05 m`。原始点云统计显示 64 个点落在 `z∈[-0.15,-0.05)`，不应作为二维障碍；定位使用的 `/fastlio2/body_cloud` 不变。
- 在 `(0.20,0.60,90°)` 的真实 Nav2 published footprint 内，局部原始代价地图仍有 `13` 个 lethal (`254`) 和 `320` 个 inscribed (`253`) 单元，仅 `5` 个 free 单元；lethal 单元集中在约 `y=0.18` 与 `y=1.08` 的货架边界。较早的 `(0.73)` 起点也有 `2` 个 lethal、`155` 个 inscribed 单元。DWB 的 “No valid trajectories” 和 recovery 的 “Collision Ahead” 是安全拒绝，不是规划器采样不足。
- 本轮没有发送移动目标，也没有速度从 HOLD 切到 NAV2；MuJoCo safety audit 保持 `violation=false`。因此当时阶段 2 仍未完成，不能宣称单观察位到达；该结论已由本文末尾的 2026-11-30 回归更新。

当前历史阻塞是 **静态地图与动态局部 costmap 的坐标/障碍投影不一致**。后续同一时刻 body cloud 与冻结 PCD/PGM 核验确认主要根因是导航点云外参方向错误；外参修正后该阻塞解除。不得通过关闭碰撞或降低 inflation 制造成功。

- 将初始位移到静态 footprint sweep 的中部 `(0.00,0.60,90°)` 后，显式先验质量提升为 `inlier=0.864, RMSE=0.142 m, p50=0.047 m`，连续 4/5 稳定门通过并启动 Nav2；局部 footprint 仍有 `10` 个 lethal、`283` 个 inscribed 单元。
- 临时把 Nav2 障碍 relay 的输入从 `/fastlio2/body_cloud` 切换为原始 `/livox/lidar`（`mid360_link`），不做自过滤，仅用于诊断；局部代价分布仍为 `11` 个 lethal、`282` 个 inscribed，说明问题不能归因于 relay 过滤或 FAST-LIO body-cloud 话题单独的变换。
- 该诊断没有发送导航目标，随后已停止全部仿真、Nav2、relay 和辅助进程。下一轮必须对 runtime scene、冻结 PCD/PGM、`mid360_link→base_link` 外参、`odom→base_link` yaw 和 costmap footprint 做同一时刻坐标投影审计。

## 2026-11-30 坐标与地图版本审计补充

本轮使用同一时刻的 `/map`、`/local_costmap/costmap_raw`、`/local_costmap/published_footprint`、轮式里程计和 `/fastlio2/body_cloud` 做了反投影审计，未发送导航目标。

- 起点 `(0.00,0.60,90°)` 的 `odom→base_link` 与 published footprint 一致；显式先验质量为 `inlier=0.862`、`RMSE≈0.141 m`，Nav2 lifecycle active。
- 正式 `base_link` 点云在 `z>=0.05 m`、量程过滤后，footprint 内仍有 27 个投影点落在 cost `253/254` 单元；其中命中位置集中在 `x≈-0.45` 车体边缘和货架端部 `y≈0.11/1.09`，因此不是纯 inflation 传播。
- 同一批点反查冻结 PGM，相关 map 像素多为 `254`（free）；将实时点云近邻查询冻结二进制 PCD，代表点的最近距离约 `0.4–0.9 m`，没有几何重合。也就是说，实时 runtime 货架与冻结 PCD/PGM 不在同一几何版本或坐标变换下。
- PGM 原点/行方向、`mid360_link→base_link` 外参和点云坐标变换的单项计算均自洽；继续调 footprint、inflation 或 relay 过滤不能解决地图资产与 runtime scene 的版本/位姿不一致。
- 当前阶段 2 阻塞升级为 **冻结地图与正式 v9 runtime scene/采集初态不一致**。必须重新用当前正式 v9 scene 和相同初始位姿建立并冻结地图，或明确恢复地图对应的 scene/初态；完成资产哈希、点云近邻和 occupancy footprint 三项一致性审计后，才能继续 Nav2 目标测试。

具体证据：冻结地图 manifest 的 collection report 使用 odom 路线
`(0,2.8,-90°) → (-2,2.8,-90°) → (2,2.8,-90°) → (0,2.8,-90°) → (0,3.6,-90°)`，
而当前 v9 Nav2 回归使用的是 `(0,0.60,90°)` 等人工初始位姿；runtime.yaml 仍保留旧的
`initial_base_pose=(0,3.6,270°)`。因此当前不能把该冻结 PCD/PGM 直接当作新初态的 known-map 资产。
## 2026-11-30 后续回归：FAST-LIO 导航点云外参方向修正

前一轮“冻结地图与 runtime scene 不一致”的判断已被同一时刻点云核验推翻。复核 `fastlio2/lio_node.cpp` 后确认：`r_ib/t_ib` 表示 `T_imu_base`，适用于里程计组合，但导航 body cloud 错把它当成 `T_base_imu` 使用。导航点云因此发生镜像/平移，局部 costmap 把障碍投影到错误位置。

已修正导航点云变换：先求逆得到 `r_bi/t_bi`，再组合 IMU 到 lidar 的外参。`fastlio2` 已重新编译，v9 runtime 使用新 binary。修正后的正式 `/fastlio2/body_cloud` 与冻结 PCD 最近邻多数在 1--8 cm，局部 costmap 的错误 lethal 单元消失；这是当前阶段的实际根因，旧的“地图版本不一致”诊断仅保留为历史排查过程。

### 定位与点云一致性

- 初始先验质量：`inlier=0.918`、`RMSE=0.040 m`、`p50=0.024 m`；连续质量约 `inlier=0.918`、`RMSE=0.039 m`、`p50=0.022 m`；`/localization_ok=true`。
- 修正后局部 costmap footprint：`lethal(254)=0`、`inscribed(253)=76`、free=259；错误的 footprint lethal 命中不再出现。
- 同一时刻 body cloud 世界坐标与冻结 PCD 结构点最近邻约 `0.012--0.090 m`，PGM 对应占用像素一致。
- MuJoCo 独立安全审计持续输出 `violation=false`。

### 正式 Nav2 目标证据

- `shelf_view_thesis_shelf_02=(-0.0525,1.03,0)`：`NavigateToPose` status=4 (`SUCCEEDED`)；最大仲裁线速度约 `0.138 m/s`；完成后切回 HOLD。
- `shelf_view_thesis_shelf_01=(-0.0525,0.73,0)`：status=4 (`SUCCEEDED`)；最大仲裁线速度约 `0.20 m/s`；完成后切回 HOLD。
- 回归短目标 `(-0.045,0.90,0)`：status=4 (`SUCCEEDED`)；Nav2 `/thesis/nav_cmd_vel` 与 `/thesis/cmd_vel_selected` 一致，证明速度仲裁链路正常。
- `shelf_view_shelf_group_1_00=(-2.2525,0.43,0)`：Nav2 失败，planner 明确报告 `GridBased: failed to create plan, no valid path found`，status=6；无线速度输出，已切回 HOLD。该点作为正式不可达失败样本保留，不进行盲目重试。

运行记录：`/tmp/openflex_v9_bodycloud_extrinsic_fix.log`、`/tmp/openflex_v9_profile_viewpoint_batch_20261130_service.json`。本回归仍属于 MuJoCo 仿真，`physical_verification=false`，没有执行视觉搜索、抓取或携物任务。

补充可达性核验：`/map` 的实际 `OccupancyGrid` 中 `shelf_group_1_00=(-2.2525,0.43,0)` 中心栅格为 `unknown(-1)`，与 planner 的 `no valid path` 一致；因此该失败样本是冻结地图/profile 可达性问题，不能通过重试或放宽速度解释。`thesis_shelf` 对应中心栅格为 free，已成功的两个目标与地图语义一致。剩余观察位需要逐点记录成功或具名不可达，不得把 unknown 区域算入成功分母之外。

### 2026-11-30 冻结地图完整 footprint 静态审计

新增 `scripts/audit_openflex_v9_viewpoint_reachability.py`，使用 map YAML 的 `occupied_thresh=0.65`、`free_thresh=0.196`、PGM 行方向和 v9 footprint `[[-0.46,-0.45],[-0.46,0.45],[0.46,0.45],[0.46,-0.45]]` 加 `0.02 m` padding，对 12 个生成观察位检查完整 footprint。结果写入 `artifacts/v9_viewpoint_reachability_20261130.json`：

- `free=2`：`shelf_view_thesis_shelf_00/01`；
- `unknown=10`：group-1 六点，以及 thesis shelf 的 `02/03/04/05`；
- `occupied=0`。

因此 “Nav2 曾成功到达某个中心目标” 与 “完整 footprint 通过静态 free-space 门禁” 是两个不同证据层级。当前阶段 2 只能报告已验证成功样本和 unknown 限制，不能宣称 12 个观察位全部通过。

已将该限制接入 `KnownMapProfile.validate_navigation_coverage()` 和 `SearchSkill` 初始化：若任何生成观察位的完整 padded footprint 不是全 free，known-map 搜索在启动阶段直接拒绝，并列出被拒绝的 viewpoint id。当前 profile 的启动拒绝列表为 group-1 六点和 thesis shelf `02/03/04/05`，在线视觉搜索因此保持关闭。

### 临时补采地图结论

为判断 unknown 是否只是旧地图采集路线遗漏，曾在不覆盖冻结资产的 `/tmp` 目录执行多条传感器建图路线。两条早期试探路线分别触发左边界和停放机械臂接触安全停止；安全路线之后通过 wheel/LIO/PGO 对照发现 mapping PGO 把 gravity-aligned FAST-LIO odom 当作平面 keyframe pose。将 PGO odom 改为 wheel odom，并把 body cloud/keyframe 统一到 `base_link` 后，短探针确认 PGO keyframes 已按正确的负 x 方向移动。

坐标修正后的完整外侧扫描完成 `7/7` waypoint 且 MuJoCo safety stop 未触发。候选地图已覆盖 group-1 路线，但完整 footprint 审计仍有 unknown/occupied，没有候选达到 `free=12`，因此没有替换冻结 map/profile。完整记录和资产哈希见 `artifacts/v9_mapping_pose_consistency_20261130.json`。
