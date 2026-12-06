# 阶段 8.6 D3：自然语言 → 技能层 → v9 纯视觉后端（仅仿真）

本文件汇总 D3 的核心交付：**RoboBrain2.5 只做自然语言分解**（把中文取送指令分解为**恰一个**
已登记技能调用 `search_and_pick(query, color)`，禁止输出位姿/速度/坐标/`object_id`/槽位编号），
**技能层驱动 v9 纯视觉链**：v9 `ActiveSearch`（只驱动 route-reachable 观察位）→
`TargetObservation`（纯视觉，`selected_object_id=null`）→ 阶段 6 在线视觉抓取 → 阶段 7 携物 →
D1 放置/释放。所有失败、超时与基础设施中断都计入分母并具名归因；全部
`physical_verification=false`，MuJoCo 仿真-only。

D3 复用 D1 的端到端 harness（`ReliabilityProbe`）与 D1-b/c/e，未编辑任何冻结探针/资产。

---

## 1. 本项改了什么（未编辑任何冻结探针/资产）

- 新增 ROS-free 契约模块
  `openflex_ws/src/openflex_thesis/openflex_roboos_bridge/openflex_roboos_bridge/search_and_pick_result.py`：
  * `classify_search_report`：把 v9 `ActiveSearch` 的全部终态（`not_found`/`ambiguous`/
    `invalid_depth`/`stale_frame`/`not_settled`/`cancelled`/`timeout`）与探针的具名中止
    （`navigation_failure`/`safety_stop`/`localization_failure`）折叠为**唯一**具名失败；已授权
    （`found`）本身不构成成功。
  * `compose_search_and_pick_result` / `compose_search_and_pick_failure`：只有「纯视觉观测经授权
    **且**阶段 6 独立验证附着**且**安全停确认」才产出 `outcome=="authorized"`；仅找到图像永不等于成功。
  * `identity_gate`：身份必须是帧派生 `track_...`，`selected_object_id`/`mujoco_object_id` 必须为
    null，仿真/oracle 观测来源为硬拒绝。
  * `validate_skill_call` / `model_facing_tool_schemas`：模型面 schema 与技能层 allow-list 同源。
- 新增派生探针 `scripts/probe_openflex_d3_search_and_pick.py`
  （`D3SearchAndPickProbe(ReliabilityProbe)`，**只重写搜索段** `_approach` → `_v9_known_map_search`）；
  抓取/携物/放置与全部 D1 门禁逐字节继承。
- 新增自然语言分解前端 `scripts/openflex_d3_nl_dispatch.py`（llama-server `/v1/chat/completions`，
  带受限重提示 `--attempts`，每次尝试均落盘）。
- 新增单跑脚本 `scripts/run_openflex_d3_nl_v9.sh`（真实 RoboBrain2.5 GGUF → 停模型释放显存 →
  v9 真值栈 + 探针；NL 门 fail-closed）。
- 新增契约测试 `scripts/tests/test_openflex_d3_contract.py`（40 passed, 1 skipped）。

冻结探针 `probe_openflex_carry_deliver.py`(`d46148ec…`)、`probe_openflex_end_to_end.py`(`440ea942…`)、
`probe_openflex_place_trajectory.py`(`f029f8f9…`)、`probe_openflex_visual_grasp_execute.py`(`5c8a5065…`)
与冻结资产 `scene.xml`(`6db3a9bf…`)、`runtime.yaml`(`44f372b5…`)、`shelf_scene.yaml`(`9c6083e9…`)
**哈希逐字节不变**（本次复核一致）。

---

## 2. 新增/变更文件与 SHA-256（源）

| 文件 | SHA-256（前 16） |
| --- | --- |
| `scripts/probe_openflex_d3_search_and_pick.py` | `b519221150cf5351…` |
| `scripts/openflex_d3_nl_dispatch.py` | `27518378f1ff5542…` |
| `scripts/run_openflex_d3_nl_v9.sh` | `f93bcbc5d847f181…` |
| `scripts/tests/test_openflex_d3_contract.py` | `2e9c5f8289d8efe4…` |
| `openflex_ws/.../openflex_roboos_bridge/search_and_pick_result.py` | `28ff5954016abb14…` |

每次运行目录内均落 `source_sha256.txt`（前 4 个运行时源；契约测试 SHA 另列，见本表）。

---

## 3. 架构与安全边界（从不隐藏）

```
中文指令
  └─ RoboBrain2.5 GGUF（仅分解，不执行）
       └─ 恰一个已登记技能调用 search_and_pick(query, color)   [无位姿/速度/坐标/object_id/槽位]
            └─ 技能层 v9 纯视觉链（真值 TF 栈）
                 ├─ ActiveSearch（只驱动 route-reachable 观察位 shelf_00..05）
                 ├─ resolve_search_target(..., object_id=None) → 全帧模式
                 ├─ observation_from_resolution(...) → TargetObservation（selected_object_id=null）
                 ├─ 阶段 6 在线视觉抓取（独立附着验证）
                 ├─ 阶段 7 携物（控制权经 velocity_arbiter）
                 └─ D1 放置/释放（D1-a/b/c/e）
```

- **模型面 schema 与技能层 allow-list 同源**（`model_facing_tool_schemas` ↔
  `tool_surface.project_schema`）：`search_and_pick` 只暴露 `query`(1–200 字)、`color`(登记颜色枚举)；
  `grasp_object` 只暴露 `perception_track_id`，**永不**暴露 `object_id`；`request_id`/`timeout_sec` 由宿主创建，
  根本不在模型 schema 里。
- **身份门**：技能层拿到的目标是帧派生 `track_<frame_sha12>_<candidate>`，`selected_object_id=null`，
  观测来源为 `rgbd_full_frame_color_search`；任何 `mujoco_*`/`oracle`/非 null 仿真 id 一律硬拒绝。
- **感知/评测证据分离**：合成 `search_and_pick.search` 只含感知（含 `mujoco_object_id_available=false`、
  `mujoco_object_id_used=false`），**不含**仿真对象身份；阶段 6 原始评测（含
  `mujoco_object_id=thesis_item_01`）留在探针**独立**的 `closed_loop.carry.grasp.evaluation` / 顶层
  `evaluation`，不进感知结果。
- **失败语义（计划 §D3 具名）**：`target_absent`/`wrong_class`/`target_occluded`/
  `ambiguous_candidates`/`invalid_depth` + `stale_frame`/`not_settled`/`cancelled`/`timeout`/
  `localization_failure`/`navigation_failure`/`safety_stop`/`no_route_reachable_viewpoint`，全部 fail-closed。

---

## 4. 自然语言分解（真实 RoboBrain2.5 GGUF）

模型 `robobrain2.5-4b-gguf`（llama-server :4567，Q4_K_M + mmproj）：

- 任务：`请把货架上的红色商品取下来，送到交付台并放稳。`
- 分解结果（两次运行一致，均 1 次尝试即通过）：
  `search_and_pick(query="红色商品", color="red")`，`validated=true`、`satisfies_required_skill=true`、
  `failure=null`；`response_sha256=63dc3a74…`。
- 模型**没有**输出任何位姿/速度/坐标/`object_id`/槽位编号；分解出的调用经
  `validate_skill_call` 校验后才进入执行。
- 证据：`20261206_run{1,2}/nl_result.json`（含请求、响应、每次尝试与 SHA）。

---

## 5. 集成跑：NL→v9 全链路（真值栈，分母 = 2）

栈：v9 真值 `map` TF（`publish_ground_truth_tf:=true`）+ 一个 `move_group` + `velocity_arbiter` +
`sim_navigation` 确定性基线；起点 `home=(0.0, 3.6, -1.5708)`；同场景、同起点。

| run | NL 分解 | v9 搜索 | 观察位 | 抓取(独立验证) | 携物 | 释放(verified) | 撤臂 | 端到端 | 具名终态 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `20261206_run1` | ✔ `search_and_pick(红色商品,red)` | `authorized` (found) | `shelf_00` (1/6) | ✔ `independent_grasp_verified=true` | ✔ `carry_success=true` | ✔ `release_status=verified` | ✗ | **失败** | `closed_loop:retreat_reverse_retrace_failed` |
| `20261206_run2` | ✔ `search_and_pick(红色商品,red)` | `authorized` (found) | `shelf_00` (1/6) | ✔ `independent_grasp_verified=true` | ✔ `carry_success=true` | ✔ `release_status=verified` | ✔ `retreat_executed=true` | **成功** | — |

**run2（happy-path 贯通）关键字段**：

- `end_to_end_success=true`、`fail_closed=false`、`failure_reasons=[]`。
- v9 搜索：`outcome=found`、`authorized=true`、`viewpoints_observed=1/6`（`shelf_view_thesis_shelf_00`）、
  纯视觉身份 `track_8a67dd56908d_color[red]#2`、`selected_object_id=null`、
  `position_map_xyz≈(0.9122, 0.5344, 0.9566)`、`depth_valid_fraction≈0.7704`、`confidence=0.99`。
- 抓取：`independent_grasp_verified=true`；携物：`carry_success=true`、`safety_stop=null`。
- 放置/释放：`place_status.verified=true`（`target_reached/released=true`、`failure_code=0`）、
  `release_status=verified`、`independent_release_verified=true`、`retreat_executed=true`。
- D1-a 验收：撤臂竖直提取位移 `1.56e-5 m ≤ 2 cm`、倾角 `0.0° ≤ 1°`；D1-c 释放几何 `ok`；
  释放前后 `object_pose` 稳定（`z≈0.846`，位移 <0.1 mm）。
- 合成 `search_and_pick`：`success=true`、`search.outcome=authorized`、`attachment_verified=true`、
  `grasp.{grasp_verified,transport_safe}=true`、`selected_object_id=null`（感知段无真值身份）。

**两次运行的 v9 定位可重复性**：`position_map_xyz` 两次相差 <0.1 mm、`depth_valid_fraction` 0.7704 vs
0.7704、`confidence` 均 0.99——搜索/定位阶段确定性稳定。

### 5.1 run1 具名失败（计入分母，不删除）

run1 的搜索→抓取→携物→释放均已成功（`release_status=verified`、`place_status.verified=true`），
**仅在撤臂** `reverse:preplace` 段失败：控制器 `status=6`、`error_code=-5`（`MuJoCo safety stop or fresh
exclusive MoveIt control revoked`），日志 `mujoco.log` 明确为**心跳缺口**而非几何安全停：

```
MoveIt exclusivity revoked mid-trajectory
{"mode": 5, "epoch": 9, "inputs_healthy": true, "mode_receipt_age_sec": 0.621,
 "receipt_gap_sec": 0.091, "receipt_gap_max_sec": 0.605, "lock_wait_sec": 0.0,
 "actual_twist": [-0, -0, 0], "safety_stop": false}
```

即 `mode_receipt_age_sec=0.621 > 0.5 s` 排他门，由一次 `receipt_gap_max=0.605 s` 的心跳延迟触发，
`safety_stop=false`（**非**台面/碰撞安全停）。这与 D1-b run2 及 D2 端到端记录在案的
**已知间歇心跳缺口**同类，属**基础设施级**抖动（`velocity_arbiter`/桥接 `0.5 s` 排他心跳），
**非** D3 搜索/抓取缺陷。

### 5.2 分母与验收对照

| 验收项（计划 §D3） | 结果 |
| --- | --- |
| 至少 1 次 NL→v9 全链路 happy-path 贯通 | **✔** `20261206_run2`（搜索→抓取→携物→放置/释放→撤臂全通过） |
| 独立验证成功 | **✔** `independent_grasp_verified=true`、`independent_release_verified=true` |
| 感知/评测证据分离、无真值泄漏 | **✔**（§3；感知段 `selected_object_id=null`，无 `thesis_item_01`） |
| 失败全部具名 | **✔**（run1 = `closed_loop:retreat_reverse_retrace_failed`，心跳缺口） |
| `physical_verification=false` | **✔** |
| 证据 `artifacts/stage8_6_reliability/d3_nl_v9/` | **✔** |

**分母（诚实报告）**：全链路（含撤臂）**1/2**；搜索→抓取→携物→释放段 **2/2**；NL 分解 **2/2**。
run1 的撤臂失败是已知心跳缺口，计入分母，不合并进成功。

---

## 6. 离线契约测试（ROS-free）

`scripts/tests/test_openflex_d3_contract.py`：**40 passed, 1 skipped**（`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`，
系统 python3）；与既有契约套件合跑 **108 passed, 1 skipped**。覆盖：

- **工具 Schema**：声明 schema 与 MCP server 面投影**逐字段相等**；`search_and_pick` 只含
  `query`/`color`，`grasp_object` 只含 `perception_track_id`，无 `request_id`/`timeout_sec`/坐标/`object_id`。
- **身份门**：帧派生 `track_` 通过；`mujoco_*`/`thesis_item_01`/`oracle`/`object_id`/`selected_object_id`
  非 null/`None`/`{}` 一律拒绝；`grasp_object` 带 `object_id` 拒绝。
- **取消/超时**：`ActiveSearch` 全终态（`found`/`not_found`/`ambiguous`/`invalid_depth`/`stale_frame`/
  `not_settled`/`cancelled`/`timeout`）经 `classify_search_report` 折到唯一具名失败；耗尽观察位为
  `not_found`（非静默成功）。
- **合成结果**：found 但无验证抓取 → `grasp_backend_failed`（fail-closed）；未确认安全停 →
  `stopped_not_confirmed`；仿真身份为硬契约违反。
- **MCP 参数校验**：FastMCP 广告 fixture 投影到登记参数；`grasp_object` 拒绝 `object_id`。
  1 skipped 为 `mcp` 包不在系统 python；**已用 `.venvs/openflex-mcp/bin/python` 手工复核**：
  `create_server(enable_manipulation=True)`/`(enable_placement=True)` 均按门禁抛错，全使能服务器广告
  9 个工具，其中 `navigate_to_target/grasp_object/place_to_affordance/search_and_pick` 的参数与登记面一致
  （`grasp_object→perception_track_id`，`search_and_pick→query,color`），无坐标/`object_id` 泄漏。

---

## 7. 诚实边界

- 本项全部为 MuJoCo 仿真，`physical_verification=false`；感知结果无真值身份/位姿泄漏。
- **条件 B（Nav2 + 真值 TF 隔离）仍为具名阻塞** `nav2_ground_truth_tf_isolation_unavailable`：
  D3 happy path 运行在**真值 TF v9 栈**上（冻结 Stage-6 抓取假设真值 `map` 帧）；v9 定位与 Nav2
  共托管仍是 D2/E2E 的关键未测项，**不合并**进任何成功指标。
- NL 解码用**在线真实 GGUF 模型**（模型策略）；两次运行分解一致，但不据此主张模型在所有中文措辞下
  的鲁棒性——那属于阶段 9 的统计范围。
- 全链路分母 **1/2**；唯一失败 run1 为**已知心跳缺口**（非 D3 搜索/抓取缺陷），如实计入分母。
- 真实的 `search_and_pick` 权威集成载体是本派生探针（真值栈上未启动技能世界 `navigation_node`），
  MCP/skill 契约由 ROS-free 契约测试独立坐实（§6）。

---

## 8. 证据位置

- happy-path 集成：`artifacts/stage8_6_reliability/d3_nl_v9/20261206_run2/`
  （`result.json`、`nl_result.json`、`source_sha256.txt`、`mujoco.log`、`moveit.log`、`arbiter.log`、`nav.log`）。
- 具名失败（计入分母）：`artifacts/stage8_6_reliability/d3_nl_v9/20261206_run1/`。
- 契约测试：`scripts/tests/test_openflex_d3_contract.py`（40 passed, 1 skipped）。
- 控制台摘要：`artifacts/stage8_6_reliability/d3_nl_v9/20261206_run{1,2}_console.log`。
