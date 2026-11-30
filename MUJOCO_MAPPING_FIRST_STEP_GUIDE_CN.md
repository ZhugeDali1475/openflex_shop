# 毕业设计第一步：MuJoCo 双货架场景建图操作手册

本文档是本项目在 MuJoCo 中进行静态商超建图的固定命令手册。建图发生在所有
“已知地图搜索、抓取和交付”任务之前，生成的地图必须冻结并记录版本、文件哈希
和定位质量。本文档只描述已知地图任务的建图准备，不包含未知地图探索、frontier
探索或在线扩展地图。

## 1. 固定场景

建图和后续任务必须使用 v9 场景：

```text
/home/wgb/openflex_shop/local_dependencies/openflex_thesis/
retail_fixture_single_red_runtime_20261116_left_v9/scene.xml
```

该场景包含两组货架和两个交付台：

```text
货架：shelf_group_1、thesis_shelf
交付台：thesis_delivery_table、counter_top_right
```

不要使用早期单货架配置：

```text
openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/sim_shelf_scene.yaml
```

也不要使用包含四个交付台的 full fixture：

```text
local_dependencies/openflex_thesis/retail_fixture_full_20261112_v3/scene.xml
```

建图 profile 会把测试商品移动到扫描区域之外。商品当前位姿、商品身份和商品槽位
不会进入冻结静态地图。

## 2. 建图链路

```text
MuJoCo v9 场景
    ↓
模拟 MID-360 等价 PointCloud2 /livox/lidar
模拟 IMU /livox/imu
模拟轮式里程计 /swerve_drive_controller/odom
    ↓
FAST-LIO2 mapping mode → PGO 全局优化
    ↓
map.pcd + poses.txt + patches + ScanContext
    ↓
pcd_to_nav2_map
    ↓
Nav2 map.yaml + map.pgm
```

MuJoCo viewer 只负责显示场景。底盘运动必须通过 ROS 控制链路产生，这样里程计、
FAST-LIO2 和 PGO 才能看到一致的运动过程。不要在 viewer 中直接拖动模型或直接改
MuJoCo 位姿作为建图运动。

## 3. 一次性构建 PGO 依赖

如果已经存在 `/home/wgb/openflex_shop/install_mapping`，可以跳过本节。首次使用时：

```bash
cd /home/wgb/openflex_shop
mkdir -p "$HOME/.local/openflex_gtsam"
dpkg-deb -x openflex_drivers/GTSAM-4.3.0-Linux.deb \
  "$HOME/.local/openflex_gtsam"

set +u
source /opt/ros/humble/setup.bash
set -u

colcon build \
  --base-paths \
    openflex_ws/src/openflex_chassis/base_model_interface_layer/interface \
    openflex_ws/src/openflex_chassis/mapping_localization_layer/pgo \
  --build-base build_mapping \
  --install-base install_mapping \
  --merge-install \
  --packages-select interface pgo \
  --cmake-args \
    -DCMAKE_PREFIX_PATH="$HOME/.local/openflex_gtsam/usr"
```

本命令生成工作区根目录下的 `install_mapping`，不是 `openflex_ws/install_mapping`。

## 4. 每个终端加载环境

新终端执行：

```bash
cd /home/wgb/openflex_shop
source /opt/ros/humble/setup.bash
source openflex_ws/install_v2/setup.bash
source openflex_ws/install_lio/local_setup.bash
source install_mapping/local_setup.bash
export ROS_DOMAIN_ID=83
export LD_LIBRARY_PATH="$HOME/.local/openflex_gtsam/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
```

检查包和服务：

```bash
ros2 pkg prefix openflex_thesis_mujoco
ros2 pkg prefix fastlio2
ros2 pkg prefix pgo
ros2 interface show interface/srv/SaveMaps
```

如果出现 `Package 'openflex_thesis_mujoco' not found`，说明当前终端没有 source
`openflex_ws/install_v2/setup.bash`。

## 5. 方法 A：一键自动建图

这是推荐的可复现流程。脚本会启动 v9 场景、viewer、FAST-LIO2、PGO、控制仲裁器，
让机器人走固定安全路线，保存地图，转换 Nav2 地图并执行审计。

```bash
cd /home/wgb/openflex_shop
OPENFLEX_MUJOCO_MAPPING_VIEWER=true \
./scripts/run_openflex_mujoco_mapping.sh
```

无图形窗口时：

```bash
cd /home/wgb/openflex_shop
./scripts/run_openflex_mujoco_mapping.sh
```

脚本默认使用 v9 场景，也可以显式指定：

```bash
OPENFLEX_SIM_SCENE_MODEL=/home/wgb/openflex_shop/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml \
OPENFLEX_MUJOCO_MAPPING_VIEWER=true \
./scripts/run_openflex_mujoco_mapping.sh
```

当前自动路线位于 v9 场景上半区域，不穿过中央 `y=0` 分隔线：

```text
(0.0, 2.8) → (-2.0, 2.8) → (2.0, 2.8)
→ (0.0, 2.8) → (0.0, 3.6)
```

运行期间不要再启动第二个 `mujoco_mapping.launch.py`。否则会出现多个 action server、
MuJoCo bridge 或 velocity arbiter，建图结果会失效。

输出目录格式：

```text
local_dependencies/openflex_thesis/mujoco_maps/map_<YYYYMMDD_HHMMSS>/
```

## 6. 方法 B：手动启动并用键盘控制

### 6.1 终端 A：启动 MuJoCo 和建图节点

```bash
cd /home/wgb/openflex_shop
source /opt/ros/humble/setup.bash
source openflex_ws/install_v2/setup.bash
source openflex_ws/install_lio/local_setup.bash
source install_mapping/local_setup.bash
export ROS_DOMAIN_ID=83
export LD_LIBRARY_PATH="$HOME/.local/openflex_gtsam/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"

ros2 launch openflex_thesis_mujoco mujoco_mapping.launch.py \
  scene_model_path:=/home/wgb/openflex_shop/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml \
  enable_viewer:=true
```

### 6.2 终端 B：切换到底盘导航模式

```bash
cd /home/wgb/openflex_shop
source /opt/ros/humble/setup.bash
source openflex_ws/install_v2/setup.bash
export ROS_DOMAIN_ID=83

ros2 service call /thesis/set_control_mode \
  openflex_thesis_msgs/srv/SetControlMode \
  "{requested_mode: 1, requester: keyboard_mapping, reason: manual map collection}"
```

### 6.3 终端 B：启动键盘遥控

```bash
python3 openflex_ws/src/openflex_chassis/system_bringup_layer/swerve_bringup/scripts/swerve_teleop.py \
  --ros-args -r cmd_vel:=/thesis/nav_cmd_vel
```

键位：

```text
i       前进
,       后退
a       左移
d       右移
j       左转
l       右转
k       停止
z       降低速度
q       提高速度
Ctrl-C  退出键盘遥控
```

键盘终端必须获得焦点。建议开始时按几次 `z` 降低速度。当前 v9 场景的中央分隔线
`y=0` 是碰撞几何，手动扫描时不要穿过它。建议路线为：从 `(0, 3.6)` 到 `(0, 2.8)`，
横向扫描到 `x=-2.0`，再扫描到 `x=2.0`，回到 `x=0`，最后回到 `(0, 3.6)`。

运动过程中可以在第三个终端检查：

```bash
source /opt/ros/humble/setup.bash
source openflex_ws/install_v2/setup.bash
source openflex_ws/install_lio/local_setup.bash
source install_mapping/local_setup.bash
export ROS_DOMAIN_ID=83
ros2 topic hz /livox/lidar
ros2 topic hz /fastlio2/lio_odom
ros2 topic hz /pgo/global_cloud
ros2 topic echo --once /swerve_drive_controller/odom
```

### 6.4 结束运动并停车

先在键盘终端按 `Ctrl-C`，再执行：

```bash
ros2 service call /thesis/set_control_mode \
  openflex_thesis_msgs/srv/SetControlMode \
  "{requested_mode: 0, requester: keyboard_mapping, reason: mapping finished}"
```

`requested_mode: 0` 表示 HOLD。确认底盘停止后再保存地图。

## 7. 手动保存 3D 地图

```bash
cd /home/wgb/openflex_shop
MAP_DIR="$HOME/openflex_shop/local_dependencies/openflex_thesis/mujoco_maps/manual_v9_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAP_DIR/3d" "$MAP_DIR/2d"

ros2 service call /pgo/save_maps interface/srv/SaveMaps \
  "{file_path: '$MAP_DIR/3d', save_patches: true}"
```

成功响应应包含 `success: true` 和 `SAVE SUCCESS!`。检查文件：

```bash
ls -lh "$MAP_DIR/3d/map.pcd" "$MAP_DIR/3d/poses.txt" \
       "$MAP_DIR/3d/patches" "$MAP_DIR/3d/sc_data"
```

## 8. 转换为 Nav2 2D 地图

```bash
ros2 run pgo pcd_to_nav2_map \
  --pcd "$MAP_DIR/3d/map.pcd" \
  --out-dir "$MAP_DIR/2d" \
  --poses "$MAP_DIR/3d/poses.txt" \
  --resolution 0.05 \
  --z-min 0.05 --z-max 3.0 \
  --obstacle-z-min 0.05 --obstacle-z-max 2.5 \
  --inflation-radius 0.0 \
  --obstacle-min-hits 2 --free-min-hits 3 \
  --min-obstacle-cluster 3 \
  --crop-to-poses-margin 2.5 \
  --raycast-max-range 4.5
```

输出为：

```text
$MAP_DIR/2d/map.yaml
$MAP_DIR/2d/map.pgm
```

## 9. 地图审计

自动流程会执行审计；手动流程需要显式执行：

```bash
python3 scripts/audit_openflex_mujoco_map.py \
  --map-3d "$MAP_DIR/3d" \
  --map-2d "$MAP_DIR/2d" \
  --run-report "$MAP_DIR/collection_report.json"
```

如果手动流程没有 `collection_report.json`，省略最后一个参数：

```bash
python3 scripts/audit_openflex_mujoco_map.py \
  --map-3d "$MAP_DIR/3d" \
  --map-2d "$MAP_DIR/2d"
```

审计会检查 PCD 点数、关键帧、Nav2 图像、栅格尺寸、商品身份泄漏、Oracle 标记和
物理验证标记。`map_manifest.json` 已经存在时，审计会拒绝覆盖；每次建图必须使用
新的目录。

## 10. 当前有效结果

当前 v9 双货架/双交付台场景的一次有效结果为：

```text
目录：local_dependencies/openflex_thesis/mujoco_maps/map_20261126_164006/
waypoint：5/5
PGO 关键帧：32
3D 点数：8,913
2D 栅格：176 x 109
分辨率：0.05 m
环境接触违规：false
target_pose_used：false
sim_object_identity_used：false
oracle_used：false
physical_verification：false
```

这类结果可以作为数字仿真“建图准备完成”的证据，但不能替代实机 MID-360 标定、
实机 SLAM 地图和实机定位质量报告。

## 11. 常见问题

### 11.1 `Package 'openflex_thesis_mujoco' not found`

```bash
source /opt/ros/humble/setup.bash
source ~/openflex_shop/openflex_ws/install_v2/setup.bash
source ~/openflex_shop/openflex_ws/install_lio/local_setup.bash
source ~/openflex_shop/install_mapping/local_setup.bash
```

### 11.2 显示成单货架场景

显式指定 v9：

```bash
ros2 launch openflex_thesis_mujoco mujoco_mapping.launch.py \
  scene_model_path:=/home/wgb/openflex_shop/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml \
  enable_viewer:=true
```

也可以检查默认参数：

```bash
ros2 launch openflex_thesis_mujoco mujoco_mapping.launch.py --show-args
```

### 11.3 `more than one action server for /navigate_to_pose`

说明已有另一套建图或导航栈没有停止。关闭当前建图终端后检查：

```bash
ros2 node list
```

确认没有残留后再启动一套建图 launch。不要同时运行自动脚本和手动 launch。

### 11.4 `pgo` 找不到

```bash
source ~/openflex_shop/install_mapping/local_setup.bash
ros2 pkg prefix pgo
```

如果仍然找不到，回到第 3 节重新构建 overlay。

### 11.5 viewer 无法打开

无桌面或 SSH 环境关闭 viewer：

```bash
OPENFLEX_MUJOCO_MAPPING_VIEWER=false \
./scripts/run_openflex_mujoco_mapping.sh
```

建图仍会运行，只是不显示窗口。

### 11.6 地图审计提示栅格尺寸异常

这通常表示 FAST-LIO2 位姿发散。不要使用该地图；创建新目录后重新建图。建议缩短
路线、降低速度、保持在 v9 上半区域，并确认没有重复启动节点。

## 12. 停机顺序

```text
1. 键盘终端 Ctrl-C
2. SetControlMode 切换 HOLD
3. 保存 3D 地图
4. 转换并审计 2D 地图
5. 回到 launch 终端 Ctrl-C
```

自动脚本会在保存和审计完成后清理 launch 进程组。不要在地图保存完成前关闭
MuJoCo bridge 或 PGO。
