# OpenFlex 商超机器人毕业设计

本项目的最终目标是：在 MuJoCo v9 双组货架、双交付台场景中，使用冻结的静态地图和正式 Nav2 导航，由 RoboBrain2.5 理解任务、RoboOS 调度技能、OpenFlex ROS 技能层执行机器人动作，完成“寻找红色商品 → 视觉抓取 → 携物导航 → 交付台放置 → 独立验证”的闭环。

当前正式范围是**已知地图任务**。运行前建立并冻结静态地图；任务期间加载地图并定位，不做未知地图 frontier 探索。当前 v9 场景包含：两组货架、两个交付台、一个红色测试商品、OpenFlex 整机、RGB-D 相机、MID-360 等价传感器接口、地面、边界和墙体。场景文件位于：

```text
local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml
```

## 三份权威文档

项目只保留以下三份作为当前工作入口：

1. [README：项目入口和当前边界](README.md)
2. [总任务计划书：最终目标、系统框架、算法、场景、代码索引、完成状态和执行顺序](OPENFLEX_THESIS_MASTER_TASK_PLAN_CN.md)
3. [项目整理计划：场景、源码、构建、环境和历史记录的分类、保留、归档与删除方案](OPENFLEX_PROJECT_ORGANIZATION_PLAN_CN.md)

旧计划、阶段审计、RoboOS/RoboBrain 教程、建图操作手册和历史评测文件按 `archive/README_CN.md` 分类；冻结地图、实验结果、模型、源码和仍被引用的运行资产继续保留在原路径。

## 系统框架

```text
自然语言任务
    ↓
RoboBrain2.5：理解任务、选择技能、处理失败反馈
    ↓
RoboOS Master / Worker / Redis：任务调度和状态共享
    ↓ MCP
OpenFlex 技能适配层：观察、搜索、导航、抓取、放置、取消
    ↓ ROS 2
MuJoCo、FAST-LIO2、ICP、Nav2、TC-WAM、MoveIt、控制仲裁和夹爪验证
```

主要工程代码位于：

- `openflex_ws/src/openflex_thesis/openflex_roboos_bridge/`：MCP/ROS 技能适配、RGB-D 搜索和已知地图观察位；
- `openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/`：v9 MuJoCo 场景、传感器、状态和仿真控制；
- `openflex_ws/src/openflex_thesis/openflex_thesis_control/`：控制权仲裁、底盘速度、抓取和放置控制；
- `openflex_ws/src/openflex_thesis/openflex_tc_wam/`：站位和操作候选评价；
- `openflex_ws/src/openflex_thesis/openflex_thesis_experiments/`：地图 profile、E1/E2 协议、冻结 manifest 和实验审计；
- `openflex_ws/src/openflex_integrated/openarmx_integrated_moveit_config/`：MoveIt 全身求解和碰撞规划；
- `local_dependencies/RoboOS/`、`local_dependencies/RoboBrain2.5/`：上层协调框架和模型源码；
- `scripts/`：建图、定位、审计、批次和安全入口。

## 当前状态

- v9 静态地图已生成并冻结：3D 点云 21,252 点、32 个关键帧，2D 地图 177×110；
- known-map profile 已冻结，包含 3 个静态资产和 12 个货架观察位；
- v9 静止定位质量门已通过；
- E1 场景、初态、目标、障碍和预算已冻结；
- 四种全身求解策略首轮 plan-only 批次已完成；
- v9 专用正式 Nav2 启动链尚未完成；
- 正式 Nav2 多视点搜索、视觉目标到抓取后端、E1 十次重复、放置闭环和最终统计尚未完成。

建图准备入口：

```bash
cd /home/wgb/openflex_shop
./scripts/run_openflex_mujoco_mapping.sh
```

建图只负责运行前生成静态地图。当前下一项工作是实现 v9 正式 Nav2 栈，加载冻结地图、接入 PointCloud2 障碍层、接入 FAST-LIO2 + ICP 定位门，并完成一个观察位的正式导航验证。

RoboBrain2.5 当前使用已验证的 GGUF 路线；RoboOS 和 OpenFlex 的历史联调证据不能替代当前 v9 “正式 Nav2 + 纯视觉搜索 + 视觉抓取”的主线验收。所有 Oracle、比例导航和历史固定脚本必须按实际来源标注。

## 安全边界

- 不把商品槽位、商品真值位姿或 MuJoCo `object_id` 传入视觉搜索和正式规划；
- 不同时启动比例导航和 Nav2，`/navigate_to_pose` 只能有一个拥有者；
- 定位质量异常、RGB-D/TF 过期、抓取/放置未验证时 fail-closed 停止；
- 不删除或覆盖冻结地图、实验结果、模型和源码；项目整理必须先执行审计、备份和引用检查。
