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