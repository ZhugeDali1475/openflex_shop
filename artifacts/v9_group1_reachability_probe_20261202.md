# v9 group-1 在线可达性探针（2026-12-02，MuJoCo 仿真-only）

本记录是**诊断证据**，不是物理验证，也不是论文成功结论。它用于在 §8 的
(a)/(b)/(c) 之间做决策。

## 运行前提（未改动冻结资产）

- 冻结地图：`local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/2d/map.yaml`
- 冻结 profile：`openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml`
- 定位/控制栈：`odom_source=wheel`、`RotationShimController`、forward-only（`min_vel_x=0.0`）
- 起点：`(0, 3.6, yaw -90°)`；场景 `retail_fixture_single_red_runtime_20261116_left_v9/scene.xml`
- 未降低 inflation、未关闭碰撞、未放行反向、未改地图/profile。

## 探针 1（无效）：group-1 直接先跑

命令按 profile 默认顺序，**group-1 六个点排在最前**（`shelf_group_1` 是
`build_viewpoints` 遍历的第一个 group）。结果：`0/6`，机器人在起点
`(0, 3.6)` 原地未动 563 s。

根因：第一个目标要求机器人在起点**原地旋转**到路径朝向；但起点与
`wall_top`（前脸 `y=4.0`）距离过小。

- `base_link` 碰撞网格 bbox = `0.730 × 0.706 × 0.254 m` → 半长 `0.365`、半宽 `0.353`；
- 起点 `yaw=-90°` 时车身长轴沿 ±y，后缘在 `y≈3.965`，距 `wall_top` 仅 **~3.5 cm**；
- 原地旋转的角点扫掠半径 `r=√(0.365²+0.353²)≈0.508 m` → 角点可达 `y≈4.11`，
  仅旋转 **~6°** 就触到 `y=4.0`。

观测：`MUJOCO_SAFETY_STOP`（`contacts=[wall_top, base_link]`, `distance=-6.7e-5`），
`response=freeze_simulation_until_reset`；随后 6 个目标全部 `TIMEOUT`，机器人被冻结在起点。
证据：`artifacts/v9_group1_probe_startcollision_20261202.json`。

**结论**：官方 12 点验收（group-1 在前的默认顺序）会在第一步因起点容量不足而冻结仿真。
这是**起点几何 + 排序 + 终点原地纯旋转控制器**的组合阻塞，与 pinch 路线问题相互独立。
thesis 六点此前 18/18 通过，是因为 `thesis_shelf_00` 几乎在正前方、起点无需旋转。

## 探针 2（有效）：先跑 thesis_00 清出起点，再跑 group-1

为把“起点容量不足”这一混杂因素排除，先用 `--only` 让机器人直行到
`thesis_shelf_00`（正前方、无需起点旋转、17.2 s 到达，误差 `0.068 m`），
再依次尝试 group-1 六点。

- `shelf_view_thesis_shelf_00`：**SUCCEEDED**（`goal_status=4`，到达 `0.068 m`，
  yaw 误差 `0.039 rad`）。
- `shelf_view_shelf_group_1_00 … 05`：**0/6 全部 TIMEOUT**。
- 机器人只走到中央通道顶部 `(-0.43, 2.50, yaw≈2.73 rad)` 就停滞；最后两个目标
  位姿几乎不动。
- 全程**定位健康**：`map→base_link` 相对真值位置误差 ≤ `0.031 m`、yaw 误差 ≤ `3.0°`
  （真值仅用于诊断）。
- `MUJOCO_SAFETY_STOP` ×1：机器人**左臂** `openarmx_left_link4` 擦到
  `shelf_group_1_shelf_level_3`（`sim_time≈429.8 s`，`base≈(-0.45,2.50)`），
  仿真自此冻结，最后一个目标随即失败。
- 其他事件：`Failed to make progress` ×26、`Reverse cmd_vel rejected` ×6
  （控制器想反向但站点门禁按设计拒绝）。

证据：`artifacts/v9_group1_reachability_probe_20261202.json`（sha256
`5a35ec85e150ac2012af350962e005e0b25f44d04664ff27d388898e43e10f80`）。

## 结论（与 §8 一致）

在当前冻结地图 + 已修复定位 + forward-only 控制器下，`shelf_group_1` 左口袋
（观察货架 `-x` 背面）**仍不可达**：机器人到达通道顶部后无法进入
货架顶 `y=2.11` 与交付台底 `y=3.22` 之间约 `0.20 m` 的中心通道
（需要 `y∈[2.56,2.77]`，机器人停在 `y≈2.50`，低约 `6 cm`），且无法完成
进入口袋所需的转向。定位不是原因（≤3 cm / ≤3°）。

新增两点新事实（此前未记录）：

1. **起点容量不足**：官方默认顺序下第一步原地旋转即触 `wall_top` 冻结仿真；
2. **机械臂擦碰**：接近货架时左臂 `openarmx_left_link4` 可擦到货架层板，
   属于需单独处置的安全边界。

因此 12 点整体验收当前为 **6/12（thesis 六点可达，group-1 六点具名路线不可达）**。
