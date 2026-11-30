# v9 Nav2 启动链烟测

日期：2026-11-27

## 启动链

入口：`openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/launch/v9_nav2.launch.py`

已确认启动：

- v9 MuJoCo 场景和仿真 MID-360 点云/IMU；
- FAST-LIO2 `config_path` 定位模式，输出 `/fastlio2/body_cloud` 和 `/fastlio2/lio_odom`；
- ICP PCD/ScanContext 加载，输出定位状态和质量；
- 冻结 2D 地图 `map_20261126_192955/2d/map.yaml`，map_server lifecycle 已激活；
- PointCloud2 relay `/fastlio2/body_cloud` → `/livox/body_cloud_nav2`；
- `cmd_vel_safety_gate` → `velocity_arbiter`，初始控制模式为 HOLD；
- 定位 readiness gate。
- v9 ICP quality overlay `icp_v9_nav2.yaml`，覆盖冻结 MuJoCo 点云实测的连续残差；内点比例、总分、轮式创新门和多帧稳定门保持启用。

## 结果

- 默认原点先验会触发 ScanContext 双峰歧义，ICP 保持 `/localization_ok=false`；
- 单次显式 `/initialpose` 先验进入 authoritative manual 分支，避免重复消息取消网格匹配；
- `smoke11` 已完成 4/4 连续候选验证，提交 `/localization_ok=true`，readiness gate 放行并启动 Nav2；该轮暴露局部代价地图 `width/height` 类型错误，controller_server 退出；
- `smoke12`/`smoke13` 已修复 `width/height` 为整数，但定位随后在 readiness 窗口内因 LIO 漂移降级，Nav2 被正确阻止启动；
- 独立 `navigation_launch.py` 参数检查确认修复后的 `controller_server`、两个 costmap 和其余 Nav2 服务均可创建，不再出现类型异常；
- `smoke14` 定位门放行后，controller/planner/costmap/behavior 已进入 Nav2 lifecycle；BT navigator 暴露 Humble 插件名错误 `libnav2_drive_on_heading_action_bt_node.so`，已改为系统实际的 `libnav2_drive_on_heading_bt_node.so`；
- `smoke15`/`smoke16` 使用修复后的 BT 配置时，定位在 readiness 的 1.5 s 窗口内再次因连续 ICP 位姿修正超过 0.20 m 而降级，Nav2 没有被放行，单目标未发送；
- 膨胀半径已调整为 `0.50 m`，不再小于 footprint 的约 `0.47 m` 内切半径；
- `single_goal_attempt_2` 已完成一次正式目标发送：控制权成功切换为 `NAV2`，目标 `shelf_view_thesis_shelf_02=(-0.0525,1.03,0)` 被 action server 接收；首次结果因 BT 默认树为空而 `ABORTED`，未形成有效运动证据；
- 随后发现恢复 BT 需要 `Spin/BackUp` 行为服务器，已补齐 `behavior_server` 插件配置；后续运行因定位门未稳定而未发送第二次目标；
- 独立 Humble Nav2 lifecycle 回归确认 `spin`、`backup`、`wait` 三个行为插件均成功创建，BT navigator 配置阶段不再出现恢复 action 缺失；
- `single_goal_run3` 在 BT 默认树修复前暴露了 `navigate_through_poses` 恢复树需要 `spin` action 的问题，已由上述行为插件配置覆盖；
- 独立 `navigation_launch.py` 参数检查确认 `controller_server`、两个 costmap 和其余 Nav2 服务可创建，不再出现 `height` 类型异常；
- 启动后若 ICP 发现 0.316 m 的连续位姿修正超过 0.20 m 轮式创新门，系统重新降级并锁车，未继续放行不可信控制；
- MuJoCo 安全审计持续 `violation=false`；
- map_server 正确读取 177×110、0.05 m 冻结地图；
- 运行结束后无残留 ROS/仿真进程。

## 当前结论

启动链、Nav2 参数和目标接口已完成；单观察位目标已被 action server 接收一次，但尚未获得成功到达结果。当前阻塞是静止 MuJoCo 中 FAST-LIO 与轮式里程计的启动稳定性，以及 BT 恢复树的完整 lifecycle 验证。必须先完成这两项，再统计到达误差。

原始日志：`/tmp/openflex_v9_nav2_smoke10.log`、`/tmp/openflex_v9_nav2_smoke11.log`、`/tmp/openflex_v9_nav2_smoke12.log`、`/tmp/openflex_v9_nav2_smoke13.log`、`/tmp/openflex_v9_nav2_smoke14.log`、`/tmp/openflex_v9_nav2_goal_smoke15.log`、`/tmp/openflex_v9_nav2_goal_smoke16.log`、`/tmp/openflex_v9_nav2_params_check.log`、`/tmp/openflex_v9_nav2_params_check2.log`、`/tmp/openflex_v9_single_goal_attempt_2_goal.log`、`/tmp/openflex_v9_single_goal_run3_goal.log`、`/tmp/openflex_v9_single_goal_run4.log`。
