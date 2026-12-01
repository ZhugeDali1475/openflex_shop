# RTAB-Map 借鉴与 v9 定位导航改进建议书

**日期：** 2026-12-01  
**审查对象：**

- 当前项目 `/home/wgb/openflex_shop`
- 外部导航源码 `/home/wgb/openflex_rtabmap-1.0_basic`
- 当前工作区中 DeepSeek 未提交的 ICP 修复

## 1. 结论

当前 DeepSeek 修复的总体方向正确：它把问题从“不断放宽 ICP 门限”转成了“识别退化方向，并在该方向使用可信轮式传播”。在这个方向上，以下四个动作是相互闭合的：

1. 健康路径检测 LIO 种子与轮式预测的平移差异；
2. 差异超过 `continuous_wheel_position_gate` 时，用轮式预测选择 ICP 优化盆地；
3. 点云呈明显长轴时，只替换 ICP 平移在长轴方向的分量；
4. 已经换成可信轮式种子时，不再进入依赖原始 LIO 假设的 dual-ICP 分支。

当前源码审查和独立构建支持这些结论。随后又出现了新的仿真产物，但它们只证明部分目标和部分链路，不等于六点批跑通过。当前可审计的批跑文件包括：

- `artifacts/v9_thesis_only_navigation_20261201.json`：原始发散；
- `artifacts/v9_thesis_gate_navigation_20261201.json`：只加轮式接受门；
- `artifacts/v9_thesis_seed_navigation_20261201.json`：加轮式种子切换；
- `artifacts/v9_thesis_degen_navigation_20261201.json`：加退化融合，但还没有纠正参考修复。
- `artifacts/v9_thesis_degen3_navigation_20261201.json`：退化融合、轮式纠正参考和 trusted-wheel-seed 下跳过 dual-ICP 的组合版本；6 点中 1 点 `SUCCEEDED`，其余点主要是 timeout，未形成六点通过。
- `artifacts/v9_thesis_two_goal_long_navigation_20261201.json`：两个 thesis 目标均 `SUCCEEDED`，位置误差约 `0.012/0.020 m`，yaw 误差约 `0.086/0.063 rad`；这是当前最强的正向证据，但仍是两点样本。
- `artifacts/v9_thesis_all6_long_navigation_20261201.json`：同日另一组六点长跑出现 TF 发散并在后续拒绝目标，说明结果对启动时序、运行版本或状态残留仍敏感，不能只引用成功的两点。

DeepSeek 提到的 `degen2`、`ref` 结果文件目前不在 `artifacts/` 中；`degen3` 已出现，但没有保存事件计数或原始日志。因此仍需要重新生成一份带完整事件证据的批跑，才能把每个修复点写成独立实验结论。

## 2. 当前 DeepSeek 修改审查

### 2.1 已确认正确的部分

**双 ICP 分支跳过条件位置正确。**

`icp_registration.cpp` 在 `continuousRealignTimerCallback()` 中把 `map_to_base` 和 `trusted_wheel_seed_active` 提升到函数作用域，然后在 dual-ICP 判断前执行：

```text
if (lio_yaw_jump_detected_ && trusted_wheel_seed_active) {
    lio_yaw_jump_detected_ = false;
}
```

这样做解决了上一轮的具体故障：LIO yaw jump 已经被检测到，但连续路径实际已经用可信轮式预测作为种子，继续用原始 LIO `guess_A` 和 180 度翻转的 `guess_B` 会重复进入不可收敛分支。

**退化融合确实进入统一质量门。**

融合发生在 `initialPoseCallback(skip_sc=true)` 的连续 ICP 路径中。代码先修改 `continuous_result_transform`，重新变换 `aligned`，然后重新计算：

- `continuous_quality_`；
- `continuous_quality_ok_`；
- `success_`；
- 后续 translation correction gate；
- 最终 `map_to_odom` 发布。

因此它不是只输出诊断日志，融合后的结果会进入现有的安全链。

**纠正参考改成轮式预测的方向正确。**

在退化通道中，`previous_map_to_odom * odom_to_laser` 本身可能已经包含 LIO 的错误纵向位置。用它作为 correction reference，会把正确的轮式种子结果误判为过大的纠正。健康路径使用 `propagateFromWheel()` 产生的 map-frame 预测作为参考，符合当前项目“轮式只作可信运动预测，不独立发布 map->odom”的安全边界。

**`principalAxis()` 的基础实现和测试覆盖合理。**

当前测试覆盖了：x 轴线状、对角线状、各向同性、y 轴共线四种情况，独立构建后的 `recovery_guard_test` 共 18/18 通过。对 y 轴共线情况，当前实现不会错误退回 x 轴。

### 2.2 当前仍未证明的部分

**完整六点仿真闭环仍未证明。**

当前源码能编译，18 个纯函数/状态测试通过；但这不能证明：

- trusted wheel seed 在实际 ROS TF 时间戳下真的被置为 `true`；
- yaw jump 后实际跳过了 dual-ICP；
- 普通连续 ICP 的退化融合日志真实出现；
- correction reference 使用了轮式预测而不是旧 LIO 预测；
- 六个目标在同一进程中没有再次进入 `DEGRADED` 或 TF 发散。

新的 `degen3` 文件表明组合修复已经能完成至少一个目标；`two_goal_long` 表明连续两个 thesis 目标可以成功。但 `degen3` 中仍有多个 timeout，`all6_long` 又出现了大幅 TF 发散，所以当前结论应写成“局部成功，批量稳定性未通过”。

**配置口径有冲突。**

当前实际配置是：

```yaml
continuous_degeneracy_min_anisotropy: 2.0
```

DeepSeek 的说明和任务计划中同时出现过 `6.0`、实测 `3.0--4.0` 和最终改成 `2.0`。因此后续报告必须明确写出本次运行的实际阈值，不能写成“阈值 6.0 已验证”。当前 `2.0` 是场景标定值，暂时不能泛化到其他地图或真实 MID-360。

**退化融合可能掩盖 ICP 的其他错误。**

当前流程先根据点云二阶矩判定退化，再把 ICP 平移沿长轴的分量替换成轮式预测。这样可以解决已知的纵向不可观测问题，但如果 ICP 同时存在跨轴错误、yaw 错误或点云时间错位，单独的长轴替换不能证明整个位姿正确。建议额外保存“融合前”和“融合后”的质量与位姿，要求跨轴/yaw 的独立门仍通过。

**没有针对 dual-ICP 状态机的单元测试。**

现有 18 个测试覆盖 `principalAxis`、轮式传播、候选门和稳定窗口，但没有覆盖：

- `trusted_wheel_seed_active=true` 时 dual-ICP 不应执行；
- `trusted_wheel_seed_active=false` 且 yaw jump 时 dual-ICP 必须执行；
- dual-ICP 两个候选都失败时只允许保持 last-good TF，不得更新 candidate；
- wheel yaw baseline 过期时不得把候选当作可恢复结果。

这些状态目前只能通过在线日志间接验证。

### 2.3 已完成的独立验证

我用当前工作树源码和 `openflex_ws/install_lio` 中的 Livox 依赖重新构建了 `icp_registration`，构建成功。构建过程中只有已有的 ScanContext 非 void 返回警告，没有新增编译错误。生成的 `recovery_guard_test` 运行结果为：

```text
18 tests from 1 test suite
PASSED 18 tests
```

这证明当前头文件、C++ 源码和新增单测之间是可编译一致的，但不替代 ROS 仿真批跑。仿真侧目前的证据等级是：

- **正向局部证据：** `two_goal_long` 两个目标成功，`degen3` 一个目标成功；
- **负向批量证据：** `degen3` 其余目标 timeout，`all6_long` 出现 TF 发散；
- **缺失证据：** 尚无保存的 `trusted_wheel_seed`、`dual_icp_skipped`、`Degenerate aisle`、`correction_reference=wheel` 事件计数。

## 3. 外部 openflex_rtabmap 最值得借鉴的内容

外部项目不是单纯换成 RTAB-Map。它把以下边界一起设计：

```text
轮式/IMU局部里程计
        ↓
RTAB-Map 或 ICP 全局修正
        ↓
修正接受门、平滑器、定位状态机
        ↓
Nav2 全向控制器
        ↓
舵轮可执行性和预测碰撞安全门
```

对你的 v9，借鉴优先级如下。

### 3.1 P0：借鉴 wheel + IMU EKF 的局部里程计职责划分

外部项目的 [ekf_navigation.yaml](/home/wgb/openflex_rtabmap-1.0_basic/config/localization/ekf_navigation.yaml) 采用：

- 轮式里程计提供平面速度；
- IMU 只提供 yaw rate；
- `robot_localization` 发布连续 `odom->base_link`；
- RTAB-Map 只负责 `map->odom`。

这与当前 v9 的故障高度相关。当前记录已经证明 FAST-LIO 在平行货架通道内会沿前进方向跳变，而轮式里程计仍然正确。因此推荐把当前架构明确成：

```text
/swerve_drive_controller/odom + /livox/imu
        ↓
robot_localization EKF（建议输出 /odom_fused）
        ↓
Nav2、ICP 初始运动预测、速度安全链

FAST-LIO2
        ↓
用于点云/诊断/可选姿态观测，不再作为唯一平面平移依据

ICP 或 RTAB-Map
        ↓
仅发布经过候选门和稳定门的 map->odom
```

适配到 MuJoCo 时必须改动外部文件中的以下假设：

- 外部配置 `use_sim_time: false`，v9 必须改成 `true`；
- 外部默认话题是 `/rtabmap/wheel_odom_navigation` 和 `/rtabmap/imu_navigation`，v9 应用实际的 `/swerve_drive_controller/odom` 和 `/livox/imu`，或增加明确的 relay；
- MuJoCo 已发布 `/livox/imu`，因此不需要伪造第二个 IMU；
- EKF 必须成为唯一 `odom->base_link` TF 发布者，关闭底盘控制器、FAST-LIO bridge 或其他重复 TF 发布者；
- `map->odom` 仍由当前 `icp_registration` 单独拥有，不能同时让 RTAB-Map smoother 发布同一条 TF。

这一项比直接替换 RTAB-Map 更适合先做，因为它能直接服务当前退化检测和轮式预测代码。

### 3.2 P0：借鉴 RTAB-Map smoother 的候选、障碍和纠正状态机

外部 [map_odom_smoother.py](/home/wgb/openflex_rtabmap-1.0_basic/openflex_rtabmap/map_odom_smoother.py) 有几个可直接转化为当前 ICP 设计的思想：

- `Info` 中的候选不是立即发布的 TF；
- 只有明确 accepted 的全局约束才能改变目标；
- correction 超过平移/yaw barrier 时，先请求导航停稳；
- correction 以有限速度和加速度靠近目标；
- correction 期间全局障碍层暂停或等待新 TF；
- 定位状态显式分为 `global`、`tracking`、`odom_tracking`、`lost`。

你的 ICP 已有 candidate staging、TF smoothing、local recovery 和 localization state，因此不建议复制这个 Python 节点。建议把它转化为当前 C++ 的审计字段：

```text
candidate_source: continuous_icp | wheel_seed | dual_icp | global_sc | manual
seed_source: lio | trusted_wheel | recovery_candidate
correction_reference: lio_prediction | wheel_prediction | pure_rotation_anchor
correction_barrier: none | minor | full
correction_state: pending | active | settled | rejected
```

每一条 `/localization_quality` 都记录这些字段，之后才能判断“是 ICP 错、参考错、seed 错，还是安全门错”。

### 3.3 P1：借鉴 Visual + ICP，但作为 MuJoCo A/B 实验

外部 [rtabmap_localization.yaml](/home/wgb/openflex_rtabmap-1.0_basic/config/localization/rtabmap_localization.yaml) 使用 RGB-D 地点候选，再由 Livox ICP 做几何验证。它可能帮助解决“货架 LiDAR 纵向退化”，但不能保证成功：如果货架纹理重复，视觉地点识别也可能出现相似候选。

建议建立独立实验，不改变当前正式定位主线：

```text
实验 A：FAST-LIO2 + 当前 ICP + wheel degeneracy fusion
实验 B：MuJoCo RGB-D + RTAB-Map visual candidate + Livox/PointCloud ICP verification
实验 C：仅 MuJoCo RGB-D/视觉候选，禁止发布未经 ICP 验证的 map->odom
实验 D：仅轮式/IMU EKF，测量短时无全局修正漂移
```

MuJoCo 已提供相机话题，代码中可见：

- `/camera/d435/color/image_raw`；
- `/camera/d435/aligned_depth_to_color/image_raw`；
- `/camera/d435/color/camera_info`；
- `/livox/lidar`；
- `/livox/imu`。

但 RTAB-Map 路线需要单独生成和保存 `.db`，并适配 `use_sim_time`、frame id、odom QoS 和仿真 TF。不能把真实机的 `~/.openflex` 传感器配置或 `use_sim_time: false` 原样带入。

### 3.4 P1：借鉴全向控制器的终点处理，不先替换整套 MPPI

外部项目的 `RotationShimController`、`StoppedGoalChecker(stateful=false)` 和独立最终 yaw 阶段，正好对应当前 thesis 目标出现的：

- 位置已经接近目标；
- 最终 yaw 差仍很大；
- 低速命令无法稳定通过舵轮执行器；
- Nav2 一直认为目标未完成。

建议先做等价的小改动：

1. XY 到达阈值和 yaw 到达阈值分开记录；
2. XY 已到达后，进入明确的 `FINAL_YAW` 状态；
3. `FINAL_YAW` 只允许角速度命令，不再让 DWB 同时纠正 XY；
4. 最终 yaw 阶段使用独立的停止速度阈值；
5. 目标检查器设置为 `stateful: false`，避免旧的 XY 成功状态阻止 yaw 阶段继续；
6. 记录 `position_arrived_at`、`yaw_phase_started_at`、`yaw_phase_completed_at`。

不要在 group-1 左口袋中用 Rotation Shim 强行旋转。那里的几何条件不允许机器人完成 180 度转向，控制器应该报告不可执行，而不是降低 footprint 或碰撞门。

### 3.5 P1：借鉴 SwerveFeasibilityCritic 和低速方向滤波

外部 `SwerveFeasibilityCritic` 会在 MPPI rollout 中模拟实际舵轮：

- module steering angle；
- 前进/反向等价解；
- steering limit；
- wheel speed limit；
- wheel acceleration；
- module speed deadband。

外部 `policy.py` 的 `ModuleDeadbandGate` 和 `LowSpeedHeadingFilter` 解决低速时的方向抖动。

对你的项目，建议分两步：

- 第一阶段只把模块 deadband、低速方向滤波和最终 yaw 状态加入现有 DWB 后处理；
- 第二阶段再把外部 MPPI critic 迁移到仿真，要求它订阅 MuJoCo 的真实 `/joint_states` 和 `/swerve_drive_controller/odom`。

完整移植外部 MPPI 需要新增 pluginlib C++ 包、Nav2 参数、motion model、costmap plugin 和安全链，不能与当前 DWB 配置混合启动。

### 3.6 P2：借鉴 SE(2) planner 做姿态可达性预审计

外部 [se2_planner.cpp](/home/wgb/openflex_rtabmap-1.0_basic/src/openflex_se2_planner/se2_planner.cpp) 和 `se2_search.cpp` 会在搜索中同时考虑 x、y、yaw，并检查完整 footprint 的中间扫掠。

它适合用于：

- 目标 yaw 是否有合法姿态；
- 进入观察位时是否需要侧移；
- 旋转过程是否碰撞；
- 规划器输出是否包含局部控制器无法执行的姿态变化。

推荐先做离线 `SE(2) reachability audit`，输入当前冻结 PGM、当前真实 footprint 和 12 个观察位，输出：

```text
goal_pose_free
reachable_xy
reachable_yaw
continuous_swept_footprint_free
requires_in_place_turn
route_is_geometrically_executable
```

只有审计通过的观察位才进入正式批跑。SE(2) planner 不能解决 group-1 的 1.10 m 窄口和 0.92x0.90 m 车体之间的物理矛盾。

### 3.7 P2：借鉴点云过滤和障碍记忆，但不能把它当定位修复

外部项目的点云链包含：

- 车体自体过滤；
- z 高度过滤；
- radius/outlier filter；
- voxel support；
- 跨帧障碍记忆；
- 按光束穿越结果清除 stale obstacle。

当前 v9 已有 PointCloud2 relay、自体 box、z 过滤和 Nav2 costmap relay，因此应优先对齐过滤语义，而不是复制整套插件。需要特别记录：

- localization cloud 和 planning cloud 使用的过滤不能相同；
- ICP 需要保留足够结构，不能把所有细长货架回波滤掉；
- Nav2 障碍 cloud 可以更保守，但不能回馈修改定位 PCD；
- stale obstacle memory 只能处理 costmap，不得改变 map->odom。

## 4. 推荐的实现顺序

### 阶段 0：冻结当前修复并补证据

先不引入 RTAB-Map 和 MPPI。完成以下工作：

1. 用当前源码重新构建 `icp_registration`；
2. 运行 18 个 guard 单测；
3. 运行六点单独批跑；
4. 运行 12 点批跑中的 thesis 六点和 group-1 六点；
5. 保存 `degen2`、`degen3` 或统一命名的新结果文件；
6. 从每次运行的 ROS 日志提取事件计数，而不是只保存最终 pose。

当前必须同时保存这些计数：

```text
LIO yaw jump detected
trusted wheel seed activated
dual ICP entered
dual ICP skipped because trusted wheel seed
dual ICP wheel gate reject
Degeneracy probe count
Degenerate aisle fusion count
continuous correction reference = wheel
continuous correction reference = LIO
continuous translation correction exceeded
LOCAL_RECOVERY entered/exited
DEGRADED/LOST
```

### 阶段 1：把退化融合做成可审计的状态机

建议新增一个内部结构，而不是继续用多个 bool 隐式传递状态：

```text
ContinuousAlignmentContext {
  seed_source
  lio_yaw_jump
  wheel_prediction_valid
  degeneracy_detected
  principal_axis_map
  raw_icp_quality
  fused_icp_quality
  correction_reference_source
  dual_icp_decision
}
```

每次 continuous alignment 只生成一个 context，所有日志、quality message 和 failure reason 从这个 context 派生。这样可以避免“代码实际上跳过了 dual-ICP，但结果文件没有证据”的问题。

同时建议引入阈值滞回：

```text
enter_degeneracy: anisotropy >= 2.0 for N consecutive scans
leave_degeneracy: anisotropy <= 1.7 for M consecutive scans
```

`2.0` 只能作为 v9 当前仿真的实验参数；真实机器人或其他地图必须重新标定。

### 阶段 2：接入 wheel + IMU EKF

先不启用 RTAB-Map，单独测量：

- `/odom_fused` 与 `/swerve_drive_controller/odom` 的短时差异；
- 停止时 yaw 漂移；
- 原地旋转时 x/y 是否保持；
- 横移时 body-frame velocity 是否正确；
- EKF 是否成为唯一 `odom->base_link` TF owner。

通过后再让 ICP 的 wheel propagation 和 correction reference 使用 `/odom_fused`，并与当前 raw wheel 结果做 A/B。

### 阶段 3：修复终点控制

在当前 DWB 栈上先实现最终 yaw 分段和 deadband 诊断。通过标准是：

- thesis 观察位位置误差和 yaw 误差分别统计；
- 终点阶段没有持续小于模块 deadband 的命令；
- 没有因为 yaw 漂移被误判为位置 progress；
- 90 秒 timeout 不再被最终 yaw 单独触发。

### 阶段 4：RTAB-Map A/B

只有阶段 0--3 稳定后，才建立 RTAB-Map 仿真分支：

```text
openflex_thesis_mujoco + /livox/lidar + /livox/imu + /camera/d435/*
        ↓ adapters
openflex_rtabmap mapping.launch.py（use_sim_time=true）
        ↓ .db + exported map
openflex_rtabmap localization.launch.py（camera mode）
        ↓ map->odom candidate
existing thesis safety/quality gate
        ↓
existing Nav2 and task layer
```

RTAB-Map 分支不得和当前 ICP 同时发布 `map->odom`，也不得同时拥有 `/navigate_to_pose` 或底盘速度控制权。

## 5. 验证矩阵

| 场景 | 预期行为 | 通过条件 |
|---|---|---|
| 空旷区域正常前进 | LIO seed、wheel seed 一致 | 不触发 seed switch，continuous ICP 正常接受 |
| 货架通道 LIO 平移跳变 | 切到 wheel seed | 不发布错误 pose，不进入 dual-ICP reject 循环 |
| 货架通道各向异性 3--4 | 启用长轴融合 | `Degenerate aisle` 出现，跨轴/yaw 仍通过 |
| 点云各向同性 | 不启用退化融合 | ICP 结果独立通过质量门 |
| yaw jump + trusted wheel seed | 跳过 dual-ICP | 有明确 skip 事件，不能出现 `dual_icp_wheel_gate_reject` |
| yaw jump + 无可信 wheel seed | 进入 dual-ICP | 两候选有明确结果；失败时保持 last-good TF |
| wheel odom 过期 | 不使用 wheel seed/fusion | 进入 hold 或 LOST，不伪造 wheel 预测 |
| 原地旋转 | 冻结平移，允许 yaw | x/y 不产生非运动性跳变 |
| thesis 观察位 | 位置和 yaw 分阶段到达 | 两个误差和阶段时长分别记录 |
| group-1 左口袋 | 预审计不可执行 | 具名失败，不降低碰撞门制造成功 |
| RTAB-Map visual candidate | 视觉只产生候选 | 必须经过几何验证和 correction barrier |

## 6. 最终建议

当前正式主线应保持：

```text
MuJoCo
  → wheel + IMU local odom
  → FAST-LIO cloud / optional odom for diagnostics
  → ICP map correction with wheel-aware degeneracy handling
  → explicit localization quality and hold gate
  → Nav2
```

外部 `openflex_rtabmap` 的第一批借鉴内容应是：

1. wheel + IMU EKF 的局部里程计职责划分；
2. correction candidate、barrier、smoother 和 localization state 设计；
3. Rotation Shim、最终 yaw 分段和舵轮 deadband 处理；
4. SE(2) footprint/姿态可达性预审计；
5. Visual + ICP 作为独立 A/B 定位实验；
6. 点云质量和障碍记忆过滤。

不建议现在直接做的事情：

- 不直接把整个 `openflex_rtabmap` launch 接到 v9；
- 不同时启动 RTAB-Map 和当前 ICP 的 `map->odom`；
- 不在没有仿真适配的情况下使用外部 `use_sim_time: false` 参数；
- 不先移植完整 MPPI/SE(2) 插件来掩盖定位失败；
- 不用降低 inflation、缩小 footprint 或关闭 collision monitor 解决 group-1。

当前最重要的下一步不是继续加新的恢复分支，而是完成一次可审计的修复后批跑：确认 `trusted wheel seed -> skip dual-ICP -> degeneracy fusion -> wheel correction reference -> stable map->odom` 这条链在实际 ROS 时间和 TF 条件下完整走通，再进入 EKF 和 RTAB-Map A/B。
