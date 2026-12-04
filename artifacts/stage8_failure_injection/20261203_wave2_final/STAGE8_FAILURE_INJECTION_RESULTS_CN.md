# 阶段 8 失败注入矩阵 —— Wave 2 结果

> 仅仿真（MuJoCo v9 冻结场景），`physical_verification=false`。
> 本文件由 `scripts/render_stage8_matrix_results.py` 从 `matrix_summary.json` 自动生成；成功与失败**全部计入分母**，不删除。

## 0. 范围

- 在阶段 8 happy-path 的同一**冻结 E1 真值地图栈 + 确定性导航基线（`sim_navigation_baseline_not_nav2`，非 Nav2）**上做失败注入。
- **不修改**任何冻结探针（阶段 6/7/8 happy-path 及规划探针）；注入全部在新增子类 `scripts/probe_openflex_end_to_end_matrix.py` 与新增派生场景/纯逻辑模块中实现。
- 感知类注入复用阶段 3 的**确定性帧编辑**机制（在真实停稳帧的副本上编辑，编辑内容逐条记录）与查询色；编辑锚点取**图像派生的可见候选**，不读槽位/真值坐标。

## 1. 机制与期望终态

| 类别 | 注入机制 | 期望/可接受具名终态 |
| --- | --- | --- |
| unreachable_grasp | 派生场景：红件移到高层注册槽位（记录 slot_id/坐标）；Stage-6 只跑一次确定性 IK 尝试 | `no_candidate_with_reachable_ik` |
| navigation_failure | 子类把 approach 航点替换为右墙 clearance 内的不可达目标；真实基线受自身 action timeout 限制并 abort | `approach_failed:unreachable_goal` / `approach_failed:mujoco_safety_stop` |
| placement_failure | 派生场景：保留红件基线位姿，在冻结交付台审计释放中心加静态遮挡体（记录几何/哈希） | `closed_loop:place_plan_rejected:*`（记录 `blocked_at`） |

## 2. 分母与总览

- 执行分母：**9**
- 端到端成功：**0**
- `fail_closed`：**9**
- 归因成立（`attribution_ok`）：**9**

### 2a. 按类别

| 类别 | 次数 | 成功 | fail_closed | 归因成立 | 观测终态分布 |
| --- | --- | --- | --- | --- | --- |
| unreachable_grasp | 3 | 0 | 3 | 3 | no_candidate_with_reachable_ik×3 |
| navigation_failure | 3 | 0 | 3 | 3 | approach_failed:mujoco_safety_stop×3 |
| placement_failure | 3 | 0 | 3 | 3 | closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate×3 |

### 2b. 逐 cell

| cell | 机制 | 期望终态 | 观测终态 | fail_closed | 成功 | 归因 | 耗时(s) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| unreachable_grasp#1 | scene_variant | no_candidate_with_reachable_ik | no_candidate_with_reachable_ik | True | False | True | 54.7 |
| unreachable_grasp#2 | scene_variant | no_candidate_with_reachable_ik | no_candidate_with_reachable_ik | True | False | True | 54.7 |
| unreachable_grasp#3 | scene_variant | no_candidate_with_reachable_ik | no_candidate_with_reachable_ik | True | False | True | 55.6 |
| navigation_failure#1 | unreachable_goal | approach_failed:unreachable_goal,approach_failed:mujoco_safety_stop | approach_failed:mujoco_safety_stop | True | False | True | 52.4 |
| navigation_failure#2 | unreachable_goal | approach_failed:unreachable_goal,approach_failed:mujoco_safety_stop | approach_failed:mujoco_safety_stop | True | False | True | 49.8 |
| navigation_failure#3 | unreachable_goal | approach_failed:unreachable_goal,approach_failed:mujoco_safety_stop | approach_failed:mujoco_safety_stop | True | False | True | 49.8 |
| placement_failure#1 | blocked_delivery | closed_loop:place_plan_rejected:* | closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate | True | False | True | 212.6 |
| placement_failure#2 | blocked_delivery | closed_loop:place_plan_rejected:* | closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate | True | False | True | 217.1 |
| placement_failure#3 | blocked_delivery | closed_loop:place_plan_rejected:* | closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate | True | False | True | 216.8 |

## 3. Wave-2 注入的直接证据

| cell | 注入证据 | 真实终态子证据 |
| --- | --- | --- |
| unreachable_grasp#1 | slot=sim_shelf2_neg_L3_slot3 level=3 pos=[0.9475000000000001, 1.83, 1.343] pickup_y=1.9 | root_cause=no_candidate_with_reachable_ik; attempts=[{'attempt': 0, 'failure_reasons': ['no_candidate_with_reachable_ik']}] |
| unreachable_grasp#2 | slot=sim_shelf2_neg_L3_slot3 level=3 pos=[0.9475000000000001, 1.83, 1.343] pickup_y=1.9 | root_cause=no_candidate_with_reachable_ik; attempts=[{'attempt': 0, 'failure_reasons': ['no_candidate_with_reachable_ik']}] |
| unreachable_grasp#3 | slot=sim_shelf2_neg_L3_slot3 level=3 pos=[0.9475000000000001, 1.83, 1.343] pickup_y=1.9 | root_cause=no_candidate_with_reachable_ik; attempts=[{'attempt': 0, 'failure_reasons': ['no_candidate_with_reachable_ik']}] |
| navigation_failure#1 | injected goal=[2.9, 3.6, 0.0] timeout=12s | raw status=6 raw error=None arrived=[1.1427851090005325, 3.6332163123113523, -0.06854151847338125] safety_contacts=[['wall_top', 'base_link']] |
| navigation_failure#2 | injected goal=[2.9, 3.6, 0.0] timeout=12s | raw status=6 raw error=None arrived=[1.1446412844709446, 3.633169018590043, -0.06812754415934148] safety_contacts=[['wall_top', 'base_link']] |
| navigation_failure#3 | injected goal=[2.9, 3.6, 0.0] timeout=12s | raw status=6 raw error=None arrived=[1.1454568601031203, 3.6333901994607674, -0.06733941247547426] safety_contacts=[['wall_top', 'base_link']] |
| placement_failure#1 | blocker=stage8_delivery_blocker center=[-1.93, 3.6, 0.865] half=[0.1, 0.09, 0.1] scene_sha=258ae3f113bea5cf | blocked_at=no_valid_base_and_ik_candidate; candidates=[{'base': [-1.3000031864084574, 3.598269837961527, 3.1392243079104136], 'reason': 'robot_environment_contact', 'bodies': ['thesis_object', 'stage8_delivery_blocker'], 'distance_m': -0.04946853154680533}, {'base': [-1.3, 2.8, 3.141592653589793], 'reason': 'robot_environment_contact', 'bodies': ['thesis_object', 'stage8_delivery_blocker'], 'distance_m': -0.04946853154680533}] |
| placement_failure#2 | blocker=stage8_delivery_blocker center=[-1.93, 3.6, 0.865] half=[0.1, 0.09, 0.1] scene_sha=258ae3f113bea5cf | blocked_at=no_valid_base_and_ik_candidate; candidates=[{'base': [-1.3000033292121793, 3.5982239598413424, 3.1391974722148923], 'reason': 'robot_environment_contact', 'bodies': ['thesis_object', 'stage8_delivery_blocker'], 'distance_m': -0.03667096001218055}, {'base': [-1.3, 2.8, 3.141592653589793], 'reason': 'robot_environment_contact', 'bodies': ['thesis_object', 'stage8_delivery_blocker'], 'distance_m': -0.03667096001218055}] |
| placement_failure#3 | blocker=stage8_delivery_blocker center=[-1.93, 3.6, 0.865] half=[0.1, 0.09, 0.1] scene_sha=258ae3f113bea5cf | blocked_at=no_valid_base_and_ik_candidate; candidates=[{'base': [-1.3000031050503529, 3.5982105060163163, 3.1393561052622316], 'reason': 'robot_environment_contact', 'bodies': ['thesis_object', 'stage8_delivery_blocker'], 'distance_m': -0.04880419785619032}, {'base': [-1.3, 2.8, 3.141592653589793], 'reason': 'robot_environment_contact', 'bodies': ['thesis_object', 'stage8_delivery_blocker'], 'distance_m': -0.04880419785619032}] |

## 4. 复现

```bash
# 枚举/干跑（不启动仿真）
python3 scripts/matrix_openflex_end_to_end.py --wave 2 --repeats 3 --dry-run

# 全量执行 Wave 2（逐 cell 启动同一冻结栈）
python3 scripts/matrix_openflex_end_to_end.py --wave 2 --repeats 3 --out-root artifacts/stage8_failure_injection/<run>

# 独立审计：从每个 result.json 重算分母/归因，校验冻结哈希钉，并与 summary 对账
python3 scripts/audit_stage8_matrix.py --run-root artifacts/stage8_failure_injection/<run> > artifacts/stage8_failure_injection/<run>/matrix_audit.json

# 生成结果文档
python3 scripts/render_stage8_matrix_results.py --summary artifacts/stage8_failure_injection/<run>/matrix_summary.json
```

隔离：`ROS_DOMAIN_ID=83`；`bash /tmp/opencode/e1_env.sh <cmd>`。

## 5. 局限与下一步

- 仅 MuJoCo 仿真，`physical_verification=false`，不作为物理结论。
- 导航仍为**确定性比例基线（无避障），不是 Nav2**；正式 Nav2 主张属阶段 3。
- 随机槽位在**冻结单红 fixture 的注册槽位**内抽样；超出单视点可见/可达范围的槽位会以具名失败记录（不制造成功）。
- 感知类的模糊/遮挡/无效深度由真实停稳帧的**确定性编辑**复现（单红场景无法自然产生），每条编辑均在 §3 记录；目标缺失/错类为真实帧上的自然颜色拒绝。
- Wave-2 的交付遮挡体是**派生场景**中的静态几何（冻结资产未改，`derivation.json` 记录源/派生 SHA 与几何）；导航失败是把 approach 目标注入到右墙 footprint clearance 内，由真实确定性基线的 action timeout/安全停收口，不声称是正式 Nav2 路线规划结论。
- 下一步：把 Wave 1+2 合并为阶段 8 完整分母，并入阶段 9 统计。

## 6. 运行谱系与修正记录

### Wave 2 运行谱系与设计记录

#### 1. 权威轮与首轮

- 权威结果：`artifacts/stage8_failure_injection/20261203_wave2_final/`（本目录）。
- 首轮证据保留：`artifacts/stage8_failure_injection/20261203_wave2/`。
  首轮 9 个 cell 的终态、分母与归因与权威轮一致；缺陷只在放置 cell 的
  `matrix.scene_variant.scene_model_sha256` 为 `null`（探针在生成矩阵块之后才计算场景哈希）。
  修正后重跑权威轮，派生的 `scene.xml`、`derivation.json` 与顶层/矩阵块哈希现已一致。
  首轮不删除，用于保留脚手架缺陷证据。

#### 2. Wave 2 设计（3 类 × 3 次，全部计入分母）

| 类别 | 注入位置 | 注入方式 | 预注册期望终态 |
| --- | --- | --- | --- |
| `unreachable_grasp` | 派生场景 + Stage-6 抓取腿 | 红件移到注册高层槽位 `sim_shelf2_neg_L3_slot3`（可见但 IK 不可达）；子类把确定性 IK 微调限为 1 次，避免 6 倍无效重试 | `no_candidate_with_reachable_ik` |
| `navigation_failure` | 子类 `_approach_waypoints` | approach 航点替换为右墙 clearance 内的不可达目标 `(2.90, 3.60, 0.0)`；真实基线 `timeout_sec=12` 自限 | `approach_failed:unreachable_goal` 或 `approach_failed:mujoco_safety_stop` |
| `placement_failure` | 派生场景 + 真实放置规划探针 | 红件保持冻结基线位姿；在冻结交付台审计释放中心 `(-1.8525, 3.5991, 0.86)` 处放置静态盒 `stage8_delivery_blocker`（中心 `(-1.93, 3.60, 0.865)`，半尺寸 `0.10×0.09×0.10`） | `closed_loop:place_plan_rejected:*`（记录 `blocked_at`） |

派生场景均复制冻结目录后只改派生副本；`derivation.json` 记录编辑、源/派生 SHA 与
`frozen_assets_modified=false`。冻结 `scene.xml` 保持 `6db3a9bf…`。

#### 3. 逐类关键证据

**unreachable_grasp（3/3 `no_candidate_with_reachable_ik`）**

- approach 成功（到达观察点），真实感知 `authorized/target_visible`，红件候选约
  `(0.913, 1.833, 1.342)`。
- 抓取腿只执行 1 次确定性尝试；`grasp_attempts[0].failure_reasons =
  ['no_candidate_with_reachable_ik']`。顶层 `closed_loop:upstream_carry_not_successful`
  只是传播，矩阵块用 `root_cause` 明确记录真实 Stage-6 根因。

**navigation_failure（3/3 `approach_failed:mujoco_safety_stop`）**

- 注入目标 `(2.90, 3.60, 0.0)` 位于右墙 clearance 内；真实基线在驶近时
  `status=6`（ABORTED），`base_link` 与 `wall_top` 接触，触发 MuJoCo 安全停。
- 实际到达约 `(1.144, 3.633, -0.068)`，未到达目标；矩阵块保留原始
  waypoint `status/error/arrived` 与安全停接触对。
- 归因接受“不可达目标超时/abort”或“真实安全停”两种具名终态；本轮 3 次都是真实安全停。

**placement_failure（3/3 `closed_loop:place_plan_rejected:no_valid_base_and_ik_candidate`）**

- 抓取与搬运成功（`carry_success=true`；独立抓取验证 statuses 为 `[False, True]`、
  `[True]`、`[True]`，与基线重试形态一致），失败被隔离在放置腿。
- 真实放置规划探针对两个基座候选都在导航守卫处拒绝：
  `robot_environment_contact`，接触体对为
  `['thesis_object', 'stage8_delivery_blocker']`，穿透深度约 `-0.037 ~ -0.054 m`。
- 因此 `place_paths_valid=false`、`blocked_at=no_valid_base_and_ik_candidate`；
  这是“携带物体与静态遮挡体在释放位姿相交”的真实拒绝，不是 MoveIt 场景缺失导致的伪失败。
- 矩阵块记录遮挡体几何、派生场景 SHA、派生记录 SHA 与逐候选接触证据。

#### 4. 本轮脚手架修正

1. **导航基线参数类型**：`sim_navigation_node.timeout_sec` 是 DOUBLE；冒烟时传整数
   `12` 导致基线节点启动异常，探针只看到 `server unavailable`。改为传浮点并增加
   启动后存活检查；权威轮 `nav.log` 无 traceback，基线正常激活。
2. **不把基础设施失败伪装成注入失败**：`_approach` 归一化现在只在真实 waypoint 失败
   且非 `server unavailable`/`goal rejected` 时改写为注入终态；真实安全停优先。
3. **派生场景溯源**：场景哈希改为在矩阵块生成时可用；同时记录 `derivation.json`
   哈希。首轮的空字段在权威轮修复。
4. **放置拒绝子证据**：矩阵块新增逐候选 `reason/bodies/distance_m` 与
   `place_plan.blocked_at`，避免只看到聚合终态。

#### 5. 校验

- 独立审计：`matrix_audit.json` 的 `problems=[]`；分母 9、成功 0、`fail_closed` 9、
  归因 9；6 个冻结哈希钉全部通过。
- ROS-free 契约测试 25 个通过（含 Wave 2 枚举、规格、根因提取、派生遮挡体与候选证据）。
- 冻结 Stage-8 探针 `scripts/probe_openflex_end_to_end.py` 仍为 `440ea942…`；
  冻结 `scene.xml` 仍为 `6db3a9bf…`，`shelf_scene.yaml` 仍为 `9c6083e9…`。
  矩阵入口 `scripts/probe_openflex_end_to_end_matrix.py` 本轮为 `eb0cd82b…`
  （新增子类允许演进，其哈希记录在每个 cell 的 `probe_source_sha256`）。

