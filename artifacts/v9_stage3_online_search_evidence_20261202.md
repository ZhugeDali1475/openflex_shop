# v9 阶段 3 在线已知地图搜索证据（2026-12-02，MuJoCo 仿真-only）

本记录是**阶段 3（已知地图在线搜索红色商品）的验收证据**，全部来自正式 v9
链路：真实 Nav2（`bt_navigator`/`controller_server`/…）+ FAST-LIO2 + ICP + 冻结
地图 + 货架几何观察位，由 `openflex_roboos_bridge` 的 `navigation_node` 承载
`SearchSkill`。**它不是物理验证**；所有证据的 `physical_verification=false`，
也从不把仿真结果当作真机结论。

## 1. 运行前提（未改动任何冻结资产）

- 冻结地图：`local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/2d/map.yaml`
  与 `.../3d/map.pcd`；
- 冻结 profile：`openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml`
  （`map_version=4`；`target_pose_available=false`；`mujoco_object_id_available=false`；
  `viewpoint.source=static_shelf_geometry`）；
- 场景：`local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml`；
- 定位/控制栈：`odom_source=wheel`、`RotationShimController`、forward-only（`min_vel_x=0.0`）、
  `map->odom` 由 ICP 发布、`odom->base_link` 由轮式里程发布；
- 起点：`(0.0, 3.6, yaw -90°)`；导航后端以
  `OPENFLEX_NAV_POSE_BACKEND=nav2_navigate_to_pose_action_offline_geometry_preflight_NOT_PHYSICAL`
  标注；
- **未降低 inflation、未关闭碰撞、未放行反向、未改地图/profile/场景几何**；
- 目标位姿/槽位/MuJoCo `object_id` **不进入**感知与 profile 路径：在线感知只接收语义
  查询与颜色，`SelectedSearchResolution.selected_object_id` 在线恒为 `null`
  （见 §3 的 resolution 证据）。

### 冻结资产哈希（SHA-256）

| 资产 | 哈希 |
|---|---|
| `2d/map.yaml` | `b7f5e3c6adc656f05200869334398159b553f8175b0d8414cad47b532ba9cca9` |
| `3d/map.pcd` | `6eefc4c8b3075916e71a8a1d6a5a6c9c2d4d6a789d7499762cc6aeb173a468c9` |
| `known_map_profile.yaml` | `72cbd9c159aa188bd67a1b8b44df544078798d22b8bb9321d7a3ef885fca5ee3` |
| `scene.xml` | `6db3a9bfad3fa6f937856521ece259e06fe1efc578db858251cb630a82257995` |
| `runtime.yaml` | `44f372b5f08bb9ba584cfc96cab90b483e0fe2901816db0fbff8ab949fbe8e5d` |

## 2. 在线正式链路证据（真实导航 + 真实相机帧）

### 2.1 可见 / `found`（红色商品，vp00 一次到位）

- 证据：`artifacts/v9_stage3_online_search_red_firstsession.json`（首轮，
  `..._evidence/`）与 `artifacts/v9_stage3_online_search_red_auditsession_20261202_111506.json`
  （审计会话，`..._evidence/`）；两者都是**独立的一次到位**。
- 结果：`outcome=found`、`finished=true`、`viewpoints_observed=1/6`；
  vp00 停稳后 `resolution_reason=target_visible`、`selected_object_id=null`、
  `selected_perception_track_id=track_…_color[red]#2`；
  `depth_valid_fraction≈0.78–0.81`，`frame_age≈0.56–0.71 s`、`settled=true`。
- 到达（审计会话，vp00）：map 帧位置误差 `0.069 m`、偏航误差 `0.055 rad`
  （odom 帧 `0.071/0.053`），均在一致性窗内。
- 阶段 3 不执行抓取：`result.status=failed`，
  `detail="visual candidate found on known map, but visual-observation grasp input is not
  integrated; no motion issued"`。抓取后端未接通是**预期**，不属于本阶段失败。

### 2.2 未发现 / `not_found`（洋红色查询，6/6 全负 → 在线终态）

- 证据：`artifacts/v9_stage3_online_search_magenta_final.json`（
  `..._evidence/`，nav2 日志 `..._final_20261202.nav2.log`）。
- 结果：`outcome=not_found`、`finished=true`、`viewpoints_observed=6/6`，
  `detail="all viewpoints observed without a unique target"`。
- 场景中确有蓝色购物篮/绿色柜台/黄色分隔条但**没有洋红色**，故 6 个观察位全部
  给出具名拒绝，最终在线终态为 `not_found`。这是**真实在线终态**，不是离线模拟。

### 2.3 错类 / `wrong_class`（洋红色查询逐位判为错类）

同一次 6/6 巡回中，逐站感知在停稳帧上给出具名 `wrong_class` / `target_absent`：

| 观察位 | 分辨率结果 | 深度有效率 | 帧龄 (s) | 停稳 |
|---|---|---|---|---|
| `shelf_view_thesis_shelf_00` | `wrong_class` | 0.801 | 0.718 | true |
| `shelf_view_thesis_shelf_01` | `wrong_class` | 0.845 | 0.610 | true |
| `shelf_view_thesis_shelf_02` | `wrong_class` | 0.901 | 0.484 | true |
| `shelf_view_thesis_shelf_03` | `wrong_class` | 0.809 | 0.496 | true |
| `shelf_view_thesis_shelf_04` | `target_absent` | 0.627 | 0.514 | true |
| `shelf_view_thesis_shelf_05` | `target_absent` | 0.482 | 0.496 | true |

## 3. 到达一致性检查的取样帧修正（诊断 → 修复，未放宽任何窗）

阶段 2 收口时到达一致性检查采样的 `base_pose()` 是**轮式 `odom` 帧**，而目标与
Nav2 的成功判定都在**`map` 帧**（`map->base_link = ICP 的 map->odom ∘ 轮式
odom->base_link`）。在通道北端的退化旋转后，两者出现可观偏差：诊断运行
`artifacts/v9_stage3_online_search_magenta_diag.json`（门当时仍在 odom 帧）在 vp05
同一停稳瞬间记录：

- odom 帧：位置 `0.083 m`、偏航 **`0.124 rad`**（超过 `0.12` 偏航窗 → 判失败）；
- **map 帧**：位置 `0.047 m`、偏航 **`0.016 rad`**（窗内）。

逐站两帧对照（同一次停稳瞬间）：

| 站位 | odom 位置/偏航 | map 位置/偏航 |
|---|---|---|
| vp00 | 0.061 / 0.016 | 0.056 / 0.024 |
| vp01 | 0.028 / 0.039 | 0.012 / 0.059 |
| vp02 | 0.016 / 0.033 | 0.026 / 0.079 |
| vp03 | 0.035 / 0.028 | 0.047 / 0.084 |
| vp04 | 0.062 / 0.027 | 0.037 / 0.059 |
| **vp05（原判失败）** | **0.083 / 0.124** | **0.047 / 0.016** |

结论：失败是**跨帧比较**（采样 odom、却与 map 帧目标/成功判定比较）导致的
odom 漂移假象，不是底盘真实未到位。修复方式：到达一致性检查改为在**目标所在的
`map` 帧**取样（与 action server 判定成功所用 TF 同帧），容差 `0.10 m / 0.12 rad`
**保持不变**，odom 采样保留为审计字段（`odom_actual`/`odom_position_error_m`/
`odom_yaw_error_rad`）；若 map 变换暂不可用则回退 odom 并在
`gated_frame` 中标注。此修改不放宽任何窗、不动地图/profile/碰撞/inflation/安全门。
修复后 `magenta_final` 全部 6 站在 map 帧通过（最大 `0.068 m / 0.069 rad`），取得
在线终态 `not_found`。实现见
`openflex_ws/src/openflex_thesis/openflex_roboos_bridge/openflex_roboos_bridge/navigation_node.py`
的 `map_base_pose()` 与 `execute` 的到达检查（注释自述该检查为
"arrival-consistency window, not a safety gate"）。

## 4. 停稳帧上的 fail-closed 审计（live frame，单一真实帧 + 确定性变体）

证据：`artifacts/v9_stage3_target_search_audit_20261202_111506/`（`cases.json`、
`capture.json`、`case_*.png`）。审计在正式链路上**先在线完成红色搜索**把机器人停在
vp00，再抓取**一帧真实头部相机帧**，跑与在线 `search_and_pick` 相同的
`target_search_contract`，并对该帧做确定性编辑复现不可由单红场景自然产生的条件；
每个变体及其编辑都记录在案。`passed=true`。

| 用例 | 模式 | 输入来源 | 结果 |
|---|---|---|---|
| `full_visible` | 全帧授权 | 真实帧 | `authorized` / `target_visible` |
| `full_wrong_class` | 全帧授权 | 真实帧+改色 | `failed` / `wrong_class` |
| `full_ambiguous` | 全帧授权 | 真实帧+加第二个红色块 | `failed` / `ambiguous_candidates` |
| `full_absent` | 全帧授权 | 真实帧+清空目标色 | `failed` / `target_absent` |
| `anchored_visible` | 区域锚定（遗留槽位模式） | 真实帧 | `authorized` / `target_visible` |
| `anchored_occluded` | 区域锚定 | 真实帧+遮挡 | `failed` / `target_occluded` |
| `anchored_empty` | 区域锚定 | 真实帧+清空锚区 | `failed` / `empty_slot` |

- `region_anchor_source="image_derived_visible_candidate_never_registered_slot"`：
  锚点取自**图像中可见候选**，从不取自登记的槽位；授权不读取槽位坐标
  （`authorization_reads_slot_coordinates=false`）。
- **身份隔离**：`selection_basis="image_derived_candidates_not_oracle_object_id"`，
  全帧授权路径的 `SelectedSearchResolution.selected_object_id` 恒为 `null`。
  其中 `anchored_*` 是**遗留登记槽位诊断模式**（会带命令行名义 `object_id`），
  只作正/负对照，**不授权任何下游动作、不计入阶段 3 在线证据**（报告亦标注
  `anchored_mode=…never authorizes`）。

### 4.1 定位失败 / `localization_tf_fail_closed`（live TF 树）

搜索授权前必须从 `map->…` 取底盘/相机位姿。该探针在**真实 TF 树**上取样：当前
变换可解析（定位健康），而不可用的（外推）变换被拒绝：

```
{"case": "localization_tf_fail_closed", "mode": "pose_acquisition",
 "camera_frame": "thesis_head_color_optical_frame",
 "current_map_to_camera": "resolved",
 "unavailable_transform": "refused",
 "unavailable_detail": "ExtrapolationException", "passed": true}
```

### 4.2 无效深度 / `invalid_depth_fail_closed`（live 深度门）

把**真实帧**的深度有效率喂入真实的 `ActiveSearch` 门（通过），再把同帧的
深度清零变体喂入（以具名 `invalid_depth` 拒绝）：

```
{"case": "invalid_depth_fail_closed", "mode": "active_search_depth_gate",
 "live_depth_valid_fraction": 0.805716,
 "depth_invalid_variant_fraction": 0.0,
 "live_frame_decision": "found",
 "depth_invalid_variant_decision": "invalid_depth", "passed": true}
```

## 5. ROS-free 状态机审计（同一契约，覆盖其余具名终态）

证据：`scripts/audit_openflex_active_search.py`（`passed=true`，13/13 场景）。

覆盖：`found`、`not_found`、`ambiguous`、`stale_frame`、`invalid_depth`、
`not_settled`、`timeout`、`cancelled`，以及隐藏位置扫掠与越窗。

## 6. 阶段 3 验收对照表（§9 阶段 3）

| 验收项 | 在线证据 | 来源 |
|---|---|---|
| 可见 | ✅ `found` / `target_visible`（vp00） | §2.1 |
| 未发现 | ✅ `not_found` 在线终态（6/6） | §2.2 |
| 错类 | ✅ `wrong_class`（逐位在线） | §2.3 |
| 歧义 | ✅ `ambiguous_candidates` | §4 `full_ambiguous` |
| 无效深度 | ✅ `invalid_depth` | §4.2（live 深度门） |
| 定位失败 | ✅ 位姿获取拒绝不可用 TF | §4.1（live TF 探针） |

逐观察位证据：§2.3 表（magenta 6/6）+ 各 `..._evidence/`（`attemptNN_frame.png` /
`_depth.png` / `_resolution.json` / `_perception.json` / `_evaluation.json`）。

## 7. 限制（如实记录）

- 全部为 **MuJoCo 仿真-only**；`physical_verification=false`，不得当作物理验证。
- 单红场景**无法自然产生**歧义与无效深度：`full_ambiguous` / `invalid_depth` 由
  真实帧的**确定性编辑**或把真实帧的深度有效率喂入门得到，均逐条记录其编辑/来源，
  并标明不是自然在线触发；其余四项（可见/未发现/错类/定位失败）为**自然在线**证据。
- `RotationShimController` 在终点原地转身时日志出现
  `detected collision ahead!`（最终转身靠链自身逻辑完成）：`magenta_final` 中
  `0` 次 `MUJOCO_SAFETY_STOP`、`0` 次定位 `DEGRADED/LOST`、`0` 次反向命令拒绝；
  `..._final_20261202.nav2.log` 保留原始日志备查。
- 阶段 3 不执行抓取：`search_and_pick` 恒以 `result.status=failed` 结束（抓取后端未
  接通），阶段 3 的成功判据是 `search.outcome`，不是动作返回码。

## 8. 可复现命令

```bash
# 在线红色搜索（可见 / found）
OPENFLEX_SEARCH_QUERY='红色的快递盒' OPENFLEX_SEARCH_COLOR=red \
  bash scripts/run_v9_known_map_search.sh /tmp/red.json

# 在线洋红色搜索（未发现 / 错类）
OPENFLEX_SEARCH_QUERY='洋红色的快递盒' OPENFLEX_SEARCH_COLOR=magenta \
  bash scripts/run_v9_known_map_search.sh /tmp/magenta.json /tmp/magenta.nav2.log

# 停稳帧 fail-closed 审计（在至少跑过一次在线搜索、机器人停在 vp00 之后）
python3 scripts/audit_openflex_target_search.py --output /tmp/audit

# ROS-free 状态机审计
python3 scripts/audit_openflex_active_search.py --output /tmp/active_search_audit.json
```

## 9. 证据文件清单

| 文件 | 内容 |
|---|---|
| `v9_stage3_online_search_red_firstsession.json` + `..._evidence/` | 红色在线 `found`（首轮） |
| `v9_stage3_online_search_red_auditsession_20261202_111506.json` + `..._evidence/` | 红色在线 `found`（审计会话） |
| `v9_stage3_online_search_magenta_final.json` + `..._evidence/` | 洋红色在线 6/6 终态 `not_found` + 逐位错类 |
| `v9_stage3_online_search_magenta_final_20261202.{nav2,bridge}.log` | 上述运行的链日志 |
| `v9_stage3_online_search_magenta_diag.json` + `..._evidence/` + `..._diag_20261202.nav2.log` | 到达检查 odom-vs-map 诊断（修复前，门仍在 odom） |
| `v9_stage3_target_search_audit_20261202_111506/` | 停稳帧 fail-closed 审计 + live TF/深度探针 |
| `v9_stage3_audit_session_20261202_111506.nav2.log` | 审计会话的链日志 |

> 说明：原始 `*.log` 受仓库 `.gitignore`（`*.log`）约束，仅保留在工作树，
> 不随提交入库；**机器可读的权威证据是上述 `.json` 与各 `..._evidence/`
> 目录内的 `attemptNN_{resolution,perception,evaluation}.json` 及 `frame/depth`
> 图像（含 `frame_sha256`/`depth_sha256`）**。日志中与结论相关的行
> （`0` 次 `MUJOCO_SAFETY_STOP`、`0` 次定位 `DEGRADED/LOST`、`0` 次反向命令拒绝、
> `RotationShimController detected collision ahead!` 出现但最终转身完成）已在上文
> 如实摘录。
