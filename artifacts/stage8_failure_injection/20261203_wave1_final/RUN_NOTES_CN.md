- **首轮（保留，不删除）**：`artifacts/stage8_failure_injection/20261203_wave1/`
  —— 21/21 `fail_closed`，18/21 归因成立。首轮的失败与缺失归因全部保留为证据；
  最终轮（本文件）是修复后**同一代码版本**的权威全量结果。

- 首轮与最终轮之间发现并修正了 6 个**测试脚手架**缺陷（不是放宽判据）：

| # | 现象 | 根因 | 修正 |
| --- | --- | --- | --- |
| 1 | `random_slot` 首轮 3 个样本的物体位姿都是基线 y=0.53 | 桥接节点启动时按配置 `object_nominal_pose` 复位物体，派生场景的 `scene.xml` 位移被覆盖；首轮名义位置不符只是晚一步在放置阶段暴露 | 运行脚本从 `derivation.json` 读取派生位置，覆盖派生配置的 `object_nominal_pose` |
| 2 | `ambiguous` 3/3 仍被授权（`target_visible`） | 第二个红块与货架红色饰条连通成细长连通域，被长宽比门过滤 | 先涂灰色隔离环再涂红块，使第二实例成为独立连通域 |
| 3 | `observation_order#2` 撞 `wall_top`（安全冻结） | 预置航点取 `turn_row+1.1=3.8`，越过 y≈4.0 的墙 | 改为 `turn_row-offset` 的单调安全航点（严格位于转向行与抓取点之间） |
| 4 | 派生槽位 y=1.18/1.83 在固定观察点 (0.25,0.60) 完全不可见 | 冻结相机视场无法覆盖偏离标称行 1.3 m 的槽位 | 每个随机槽位按 `derivation.json` 的槽位 y 派生观察点 `pickup_y`，并由运行脚本传给探针（条件变量的一部分，见下） |
| 5 | 派生配置使桥接节点死亡（`Will not support aliasing at line 69`） | `pickup_observation_pose` 与 `pickup_navigation_pose` 指向同一 list，`yaml.safe_dump` 输出 YAML 别名，rclpy 参数解析器拒绝 | 各存一份 list 副本；新增回归测试断言派生配置无 `&id`/`*id` |
| 6 | 基线槽位 `L2-slot1` 在随机槽位轮次中 6 次 IK 全失败 | 把观察点设成 `pickup_y = 槽位 y`（0.53），破坏了 happy-path 的标定横向偏置；正对目标时机械臂落在 IK 奇异位形 | 观察点改为 `pickup_y = 槽位 y + 0.07 m`（`OBSERVATION_LATERAL_OFFSET_M`），基线槽位精确复现 happy-path 的 (0.25, 0.60) |

- **随机槽位样本设计（可复现、预先登记）**：3 个重复按「横向近/中/远」与「层高包络」分离的
  覆盖调度选取注册槽位（`scripts/matrix_openflex_end_to_end.py: RANDOM_SLOT_STRATA`）：
  - `#1` `sim_shelf2_neg_L2_slot1`：y=0.53、z=0.943（标称槽位，基线对照）；
  - `#2` `sim_shelf2_neg_L2_slot3`：y=1.83、z=0.943（最远横向、**同标定层高**，检验横向泛化）；
  - `#3` `sim_shelf2_neg_L1_slot2`：y=1.18、z=0.543（中横向、**低层**，检验冻结相机的低层观测包络）。
  seed 只在同等槽位间洗牌，记录的是精确 `slot_id`，不是不可复现的随机。
  高层（L3）的 IK 可达上限**不并入本类别**，由 Wave 2 的 `unreachable_grasp` 正式覆盖；
  单槽位冒烟已确认 L3（z=1.343）可被相机看到但 6 次 IK 均不可达（`no_candidate_with_reachable_ik`）。

- **放置环节的基线不稳定（随机槽位归因的前提）**：同一最终 tuck 配置的 happy-path 批次
  `run10–run14` 中只有 `run11`/`run12` 端到端成功（2/5），其余为
  `place_plan_rejected:*` / `place_phase_failed:preplace` / `independent_release_verification_failed`。
  因此随机槽位 cell 若在**抓取与搬运成功后**于放置阶段失败，不能直接归因于槽位移动；
  结果文档按 `observed_reason` 如实记录，并在讨论中区分「槽位/感知/IK」与「放置基线不稳定」。
  `#2` 的单槽位冒烟即为此形态：感知 `target_visible`、抓取 `independent_grasp_verified=true`、
  搬运成功，最终 `closed_loop:place_phase_failed:place`（放置计划本身 `place_paths_valid=true`）。

- **观察点随槽位派生**：随机槽位 cell 的观察点取该槽位正前方并**保留 happy-path 的
  +0.07 m 横向偏置**（`pickup_y = 槽位 y + OBSERVATION_LATERAL_OFFSET_M`），
  这是**场景一致的条件变量设置**，不构成“未知槽位自主搜索”的主张；未知槽位搜索属阶段 3 的
  `ActiveSearch`，本矩阵未把它并入 Stage-8 闭环。`closed_loop` 中 `search_attempts=0` 即此意。

- **冻结资产未改动**：
  - `scripts/probe_openflex_end_to_end.py` 仍为钉扎 `440ea9422e230efffffe4011…`；
  - `scripts/probe_openflex_visual_grasp_execute.py` 仍为 `5c8a5065…`（阶段 6 钉扎）；
  - `scripts/probe_openflex_carry_deliver.py` 仍为 `d46148ec…`（阶段 7 钉扎）；
  - 冻结 v9 `scene.xml` 仍为 `6db3a9bf…`，`shelf_scene.yaml` 仍为 `9c6083e9…`；
  - 唯一被修改的已跟踪文件是辅助脚本 `scripts/stage7_bridge_params.py`（新增**可选**的
    `--object-nominal-pose` / `--pickup-pose`）；其默认输出与 happy-path `run11` 的
    `bridge_params.yaml` 逐字节相同，已核对。

- **首轮 `random_slot` 证据的效力**：由于缺陷 1，首轮三个样本实际都在基线位姿上运行，
  只能算“基线 + 名义位置不符”的失败；**不能**当作“物体已移动到随机槽位”的证据。
  最终轮的三个样本才真正改变了物体位姿（`derivation.json` 记录派生 SHA-256 与旧/新位姿）。

- **器具审计**：`scripts/audit_stage8_matrix.py` 从每个 `result.json` 重算分母、成功、
  `fail_closed`、归因，并与 `matrix_summary.json` 对账；同时校验 6 个冻结哈希钉
  （阶段 6/7/8 探针、规划探针、冻结 `scene.xml`、`shelf_scene.yaml`）。任何缺失 cell、
  汇总漂移或冻结字节变化都会非零退出。本次审计输出见同目录 `matrix_audit.json`
  （`problems=[]`，6/6 哈希钉通过）。

### 关键归因（最终轮，逐 cell 核对）

- **random_slot#1（L2-slot1，标称槽位）**：感知 `target_visible`、抓取独立验证通过（第 2 次毫米级
  微调后）、放置 `release_status=verified`、独立释放验证通过 → **端到端成功**。这是标称槽位的控制样本。
- **random_slot#2（L2-slot3，最远横向同层高）**：感知 `target_visible`（候选位姿
  `[0.949, 1.834, 1.021]`）、抓取独立验证通过、PLACE 执行、`release_status=verified`，
  但 `independent_release_verified=False` → `closed_loop:independent_release_verification_failed`。
  该终态与 happy-path `run5/6/15` 相同，属**放置/释放阶段的基线不稳定**；抓取/搬运链路本身已走通，
  **不能**归因于横向槽位移动。
- **random_slot#3（L1-slot2，低层）**：物体确实在派生场景的注册槽位（`derivation.json` 可查），
  但冻结胸部相机被上层货架板遮挡 → `target_absent`。这是**低层观测包络**的真实限制，不是物体缺失。
- **observation_order#1/#2/#3**：3/3 的 approach 均正常（航点单调、到达误差 ~2 mm、无安全停），
  抓取 3/3 独立验证通过；3/3 均失败于下游 `place_phase_failed:preplace`（2 例）或
  `independent_release_verification_failed`（1 例）。因此**额外观察航点没有造成接近/安全失败**，
  失败是已知的放置/释放基线不稳定。
- **五类感知注入**：15/15 命中期望具名终态（`target_absent`×3、`wrong_class`×3、
  `target_occluded`×3、`ambiguous_candidates`×3、`below_confidence`×3），15/15 归因成立。
- **总计**：分母 21；成功 1；`fail_closed` 20；归因成立 21/21；`problems=[]`（独立审计）。