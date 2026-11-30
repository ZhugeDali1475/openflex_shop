# OpenFleX Thesis MuJoCo

这是当前分层调度方案复用的 MuJoCo 执行底座，独立于比赛启动链，复用
`src/openflex_mujoco` 的整机 MJCF 和网格。当前只读接入见仓库根目录
`README.md` 和 `scripts/README_CN.md`；下列流程是保留的固定取送基线，不代表大模型闭环已完成：

```text
仿真导航/真实Nav2 -> COARSE AnyGrasp -> TC-WAM(b,h,g,ready region)
                     -> ACT底盘精对位 -> REFINED AnyGrasp
                     -> MoveIt(lift_joint + active arm) -> 抓取验证 -> 固定放置
```

## 已实现边界

- 从上游 MJCF 运行时生成论文场景，不复制大型 mesh。
- 移除上游仅用于 viewer 展示的整机 `-90 deg` 偏转，使 MuJoCo 与 URDF/MoveIt 坐标一致。
- 加入 `base_x/base_y/base_yaw`、货架、商品、遮挡板、交付台、头部/腕部相机和预留 weld。
- 底盘采用带一阶速度响应的全向运动学模型，接收 `/thesis/cmd_vel_selected`。
- 发布 `/clock`、`/joint_states`、里程计、`map->odom->base_link` TF 和商品观测。
- 提供与 MoveIt 配置一致的升降柱、左右臂 `FollowJointTrajectory` Action 和左右夹爪 Action。
- 夹爪靠近商品并闭合时建立确定性 TCP 附着，持续发布独立 `GraspStatus`。
- 支持商品固定放置、名义重置、随机位置/姿态、遮挡条件和试验元数据。
- MuJoCo Oracle 作为现有 AnyGrasp gateway 的后端，结果始终为 `physical_perception=false`。
- 提供比例式局部对位和导航基线，节点名与日志均明确标记为“不是 ACT / 不是 Nav2”。

bridge 已包含 RGB-D/PointCloud2 发布能力；是否发布取决于启动配置。
只读入口显式启用头部 RGB，但可用商品视野和语义映射仍需独立验收，不能把 Oracle
坐标当成视觉检测结果。真实 AnyGrasp、ACT 训练和实机不是当前仿真取送闭环的前置任务。

## 构建

```bash
cd /home/wgb/openflex_shop/openflex_ws
python3 -m pip install -r src/openflex_thesis/openflex_thesis_mujoco/requirements.txt
source /opt/ros/humble/setup.bash
colcon --log-base log_v2 build --build-base build_v2 --install-base install_v2 \
  --symlink-install --packages-up-to openflex_thesis_mujoco
source install_v2/setup.bash
```

## MuJoCo 建图准备

完整的逐终端命令、键盘控制、地图保存、Nav2 转换和故障排查见根目录
[MUJOCO_MAPPING_FIRST_STEP_GUIDE_CN.md](../../../../MUJOCO_MAPPING_FIRST_STEP_GUIDE_CN.md)。

建图是任务开始前的一次性准备，不属于未知地图探索。下面的入口启动 MuJoCo
仿真 MID-360 等价点云、IMU、FAST-LIO2 mapping mode 和 PGO；底盘沿安全矩形路线
采集传感器数据，随后保存 3D PCD/关键帧并转换为 Nav2 `map.yaml`。默认场景固定为
`retail_fixture_single_red_runtime_20261116_left_v9`，包含两组货架和两个交付台；建图
profile 会把测试商品移出扫描区域，因此地图只表达静态环境。

```bash
cd /home/wgb/openflex_shop
./scripts/run_openflex_mujoco_mapping.sh
```

脚本默认使用 ROS domain 83，输出到
`local_dependencies/openflex_thesis/mujoco_maps/map_<UTC时间>/`，包括：

- `3d/map.pcd`、`3d/poses.txt`、`3d/patches/` 和 `3d/sc_data/`；
- `2d/map.yaml` 与 `2d/map.pgm`，可作为 Nav2 静态地图；
- `3d/map_manifest.json`，记录点数、关键帧、文件哈希及真值/Oracle 禁止项。

这条链路使用模拟轮式里程计作为运动输入，但建图位姿由 FAST-LIO2/PGO 估计；它是
数字仿真链路验证，不替代 MID-360 实机标定和实机建图质量报告。已冻结的已知地图
任务随后加载地图并定位，不再执行 frontier 探索。

首次使用前需要在本机 GTSAM 前缀上构建 `interface` 和 `pgo` overlay：

```bash
cd /home/wgb/openflex_shop
mkdir -p "$HOME/.local/openflex_gtsam"
dpkg-deb -x openflex_drivers/GTSAM-4.3.0-Linux.deb "$HOME/.local/openflex_gtsam"
set +u
source /opt/ros/humble/setup.bash
set -u
colcon build \
  --base-paths openflex_ws/src/openflex_chassis/base_model_interface_layer/interface \
               openflex_ws/src/openflex_chassis/mapping_localization_layer/pgo \
  --build-base build_mapping --install-base install_mapping --merge-install \
  --packages-select interface pgo \
  --cmake-args -DCMAKE_PREFIX_PATH="$HOME/.local/openflex_gtsam/usr"
```

建图脚本会自动 source `install_mapping`；该 overlay 不需要安装到系统 ROS。

只检查派生模型：

```bash
ros2 run openflex_thesis_mujoco build_thesis_scene
python3 -m mujoco.viewer /tmp/openflex_thesis_mujoco_scene.xml
```

## 运行层级

1. 只启动 MuJoCo、ROS 控制接口和 TF：

```bash
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py enable_viewer:=true
```

2. 启动 TC-WAM 热力图闭环。默认使用 Oracle 抓姿、合成可达性评价和比例局部策略，只用于工程联调：

```bash
ros2 launch openflex_thesis_mujoco thesis_mujoco.launch.py enable_viewer:=true
```

`auto_compute` 会在获得商品记忆后生成 `/thesis/tc_wam/score_grid`、候选 Marker、最优底盘位姿和绑定抓姿的 ready 区域。

3. 用 MoveIt 做真实 IK/碰撞评价：

```bash
ros2 launch openflex_thesis_mujoco thesis_mujoco.launch.py \
  start_moveit:=true use_moveit_evaluator:=true enable_viewer:=true
```

4. 运行完整 pick-deliver 仿真任务：

```bash
ros2 launch openflex_thesis_mujoco thesis_mujoco.launch.py \
  start_moveit:=true run_mission:=true enable_viewer:=true
```

先用默认 mock evaluator 打通执行，再切换 `use_moveit_evaluator:=true`。完整抓取成功还取决于当前 MoveIt 碰撞模型、IK 解算器和 Oracle TCP 姿态是否与真机标定一致。

## 接入 ACT 与 Nav2

替换比例局部策略：

```bash
ros2 launch openflex_thesis_mujoco thesis_mujoco.launch.py start_scripted_policy:=false
```

ACT 进程订阅 `/thesis/act/policy_control`，只向 `/thesis/act_cmd_vel` 发布 `[vx, vy, wz]`。ACT 不得发布升降柱、机械臂或夹爪命令。

替换仿真导航基线：

```bash
ros2 launch openflex_thesis_mujoco thesis_mujoco.launch.py start_sim_navigation:=false
```

正式的 v9 已知地图 Nav2 链路使用 FAST-LIO2、ICP、静态地图和 PointCloud2 局部代价地图，入口为：

```bash
cd /home/wgb/openflex_shop
./scripts/run_openflex_v9_nav2.sh
```

启动脚本默认使用 ROS domain 83、v9 场景和冻结地图。它先启动 MuJoCo、FAST-LIO2、ICP、地图服务、点云 QoS 中继、安全门和速度仲裁器；速度仲裁器默认保持 `HOLD`，不会自动发送导航目标。只有 `/localization_ok` 连续稳定并通过就绪门后，才会拉起 Nav2。定位连续稳定校验尚未通过前，Nav2 不会被启动，这是故障闭锁行为。

可用环境变量覆盖已知地图、场景和初始定位先验：

```bash
OPENFLEX_KNOWN_MAP_YAML=/path/to/map.yaml \
OPENFLEX_KNOWN_MAP_PCD=/path/to/map.pcd \
OPENFLEX_V9_INITIAL_POSE_X=0.0 \
OPENFLEX_V9_INITIAL_POSE_Y=0.0 \
OPENFLEX_V9_INITIAL_POSE_YAW=0.0 \
./scripts/run_openflex_v9_nav2.sh
```

当前链路的启动冒烟记录见根目录
[`artifacts/v9_nav2_launch_smoke_20261127.md`](../../../../artifacts/v9_nav2_launch_smoke_20261127.md)。

## 场景控制

```bash
ros2 service call /thesis_sim/reset_nominal std_srvs/srv/Trigger '{}'
ros2 service call /thesis_sim/randomize std_srvs/srv/Trigger '{}'
ros2 service call /thesis_sim/drop_object std_srvs/srv/Trigger '{}'
```

随机范围、遮挡概率、观测噪声和种子在 `config/mujoco.yaml`。每次重置的条件发布到 `/thesis_sim/trial_metadata`，实验日志必须保存该字段。

## 推荐实验顺序

```text
S0 接口冒烟
  Oracle AnyGrasp + mock evaluator + scripted policy
      |
S1 几何闭环
  Oracle AnyGrasp + MoveIt IK/collision + scripted policy
      |
S2 ACT名义场景
  固定商品，比较 ACT 与 scripted baseline
      |
S3 位置转移
  固定随机种子矩阵，重算 TC-WAM，比较成功率与对位代价
      |
S4 遮挡感知
  渲染点云 + AnyGrasp，单独统计检测/抓姿失败
      |
S5 真机迁移
  重新标定货架、TCP、商品几何和导航交接区
```

实验矩阵模板见 `config/experiment_matrix.yaml`。Oracle、mock、MoveIt 数字评价、真实 AnyGrasp 和真机结果必须用不同 `evidence_class` 分组报告。
