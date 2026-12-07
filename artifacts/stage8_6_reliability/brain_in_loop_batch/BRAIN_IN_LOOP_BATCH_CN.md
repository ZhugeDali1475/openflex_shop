# 阶段 8.6 脑在环批次：真 RoboBrain2.5 分解 NL → 正式技能层 MCP（基线载体，仅仿真）

- 范围：`stage8_6_brain_in_the_loop_NL_decomposition_drives_formal_skill_MCP_NOT_PHYSICAL`
- `physical_verification = false`（纯仿真，ROS domain 83，MuJoCo only，无真值身份泄漏）
- 载体：**与已归档 `skill_layer_batch`（4/5）相同的基线载体技能世界**——真值 `map≡world`
  （`publish_ground_truth_tf=true`、`publish_ground_truth_odom_tf=true`、`start_lio_odom_tf_bridge=false`）
  + 确定性 `sim_navigation` baseline（**非真实 Nav2**）+ 正式技能层
  （`openflex_roboos_bridge.navigation_node` 18553 + MCP 网关 18556）
- 脑：**RoboBrain2.5-4B GGUF**（`RoboBrain2.5-4B.Q4_K_M.gguf` + `mmproj-f16`，`llama-server` 端口 4567），
  只做自然语言分解，**从不**输出位姿/速度/`object_id`/槽位坐标
- 日期：2026-12-07；提交：本次提交（见 §9）
- 指令：`请把货架上的红色商品取下来，送到交付台并放稳。`

---

## 1. 目的与载体

把**真实脑**放进环：每轮由真实 RoboBrain2.5 把一条中文自然语言指令分解成**恰好一个**已注册技能调用，
再让该调用经 MCP 网关驱动**正式技能层**在 v9 世界上完成「搜索 → 识别 → 抓取 → 携物 → 放置 → 释放 → 撤臂」
全链路。载体与已归档的 `skill_layer_batch`（`artifacts/stage8_6_reliability/skill_layer_batch/`，
分母 5、**4/5**）**逐项相同**，因此两批可直接比较，差异只来自放置腿的随机几何脆弱性。

- 技能层只分解、不发坐标；模型发出的调用由与在线适配器相同的 ROS-free 契约校验。
- 目标按颜色从**图像派生候选**选择（`selected_object_id=null`、`pose_source=image_depth_backprojection_map_frame`）；
  仿真/oracle 身份硬拒绝。
- 遵守 fail-closed 命名（`target_absent`/`wrong_class`/`target_occluded`/`ambiguous_candidates`/
  `invalid_depth`/定位失败等）。

---

## 2. 运行协议（诚实分母）

`scripts/run_openflex_brain_in_loop_batch.sh`（版本化驱动器）+ `scripts/run_openflex_skill_world_baseline.sh`
（版本化基线载体世界）。**每轮**：

1. **先拆上一轮世界释放显存**（8 GB 卡无法与 GGUF 模型共驻）；
2. 拉起 RoboBrain2.5 GGUF，令其分解任务，**随即关闭模型**（保证模型与 MuJoCo 不同时占卡）；
3. **整套技能世界冷重启**（`mujoco_core` 真值 TF + `mujoco_moveit` + `velocity_arbiter`
   + `sim_navigation` baseline + 技能 `navigation_node`），每轮从完全一致的初态开始；
4. 经 MCP 网关 18556 用**脑输出的** `query`/`color` 提交一次
   `search_and_pick`（`--no-reset-first --only match --rounds 1 --timeout 600`）。

`authorized` 判定（`run_openflex_search_and_pick.py::judge`）**必须同时**满足：
终态 `status==succeeded ∧ success ∧ stopped_confirmed ∧ search_and_pick.success ∧
search.outcome==authorized ∧ attachment_verified`。

- **分母 = 5（计入全部轮）**；脑分解失败/世界起不来会在轮内 fail-closed 并计入分母（本轮未发生）。
- 失败一律计入分母、具名归因、不删除。

---

## 3. 结果表

| 轮 | request_id | 终态 | outcome | 纯视觉 track | `selected_object_id` | 失败具名（终态 `detail`） | 撤臂后复核 |
|---|---|---|---|---|---|---|---|
| 1 | `search_match_20261207_120512_711036` | failed | `grasp_backend_failed` | `track_e57d786fe415_color[red]#2` | `null` | 放置预规划 `place_collision_audit`（实测基座） | — |
| 2 | `search_match_20261207_120915_733103` | **succeeded** | `authorized` | `track_6e6705996707_color[red]#2` | `null` | — | **verified**（`actual_release_settled` + `post_retreat_placement_verified`） |
| 3 | `search_match_20261207_121456_083371` | **succeeded** | `authorized` | `track_93a91769eddf_color[red]#2` | `null` | — | **verified** |
| 4 | `search_match_20261207_122140_697387` | failed | `grasp_backend_failed` | `track_b20e26595608_color[red]#2` | `null` | 放置预规划 `no_valid_base_and_ik_candidate`（实测基座） | — |
| 5 | `search_match_20261207_122554_424637` | failed | `grasp_backend_failed` | `track_77146d65133f_color[red]#2` | `null` | 释放后撤臂 `postplace_retract_planning`（**已释放**但撤臂被拒） | — |

- **全链路成功率：2/5 = 40%**（`batch_summary.json`：`full_chain_authorized=2`）。
- 每轮均在**第 1 个观察位**（`viewpoints_observed=1/6`）由图像派生候选识别并授权；`selected_object_id` 全 `null`。
- 两次成功释放目标一致（map 帧）：轮 2 `(-1.8473193, 3.5238046, 0.845)`、轮 3 `(-1.8473155, 3.5237798, 0.845)`；
  轮 5 亦**已释放**（`actual_release_settled`，目标 `(-1.8473094, 3.5237334, 0.845)`）但撤臂失败。

---

## 4. 失败归因（计入分母，具名，全部在**放置腿**、均在抓取之后）

三例失败全部发生在**抓取成功之后**（`search_and_pick.search.grasp.grasp_verified=true`），
即搜索/识别/Stage-6 抓取/携物均已完成；失败点在**放置腿**。复合技能把 grasp+carry+place 整体
持久化在 `search_and_pick.search` 下，其粗粒度折叠字段
`failure_reasons=["grasp_backend:attachment_not_verified"]`、`search.outcome=grasp_backend_failed`
是复合门（整体未授权时 `attachment_verified=false`）**而非**抓取失败；**精确阶段在终态 `detail`**。

- **轮 1**：`Measured-base place path rejected: place_collision_audit`——基座已移到放置站位后，
  **实测基座**放置路径重规划被碰撞审计拒绝（预规划，未执行放置轨迹）。
- **轮 4**：`Measured-base place path rejected: no_valid_base_and_ik_candidate`——同一实测基座重规划，
  该站位组合下无可行的基座+IK 候选。
- **轮 5**：`Post-release robot retreat rejected: postplace_retract_planning`——**已释放**（`actual_release_settled`）
  且放置后净空通过，但**放置后撤臂运动规划**被拒，故整链不授权（`post_retreat_placement_verified=false`）。

**根因（具名，既有脆弱性，非新增缺陷）**：`no_valid_base_and_ik_candidate` / `place_collision_audit` /
`postplace_retract_planning` 全部属**既有放置腿 `/compute_ik` + 运动规划脆弱性**家族——与 D1 的
`closed_loop:place_plan_rejected:place_collision_audit`、条件 B 的放置腿失败（见
`../condition_b_nav2/CONDITION_B_NAV2_RUNTIME_CN.md` §6，探针级放置路径失败率约 60%）同源，
是**载荷/附着高度/站位几何**相关的随机脆弱性。本批**未观测到**心跳缺口、真值泄漏或超时导致的失败
（心跳修复 `084360d` 生效；同批从未出现 `mode_receipt_age_sec>0.5` 的 `error_code=-5`）。

---

## 5. NL 分解一致性（5/5）

| 轮 | 模型输出 | `validated` | 尝试次数 | 响应 SHA-256 前 12 |
|---|---|---|---|---|
| 1 | `search_and_pick(query="红色商品", color="red")` | true | 1 | `3c4098b3e1b5` |
| 2 | 同上 | true | 1 | `e49db52bdc79` |
| 3 | 同上 | true | 1 | `dfa36064b5de` |
| 4 | 同上 | true | 1 | `9e6ec5501f91` |
| 5 | 同上 | true | 1 | `039997e49a36` |

- **NL→技能分解 5/5 全部通过**（每次都分解为同一个合法 `search_and_pick` 调用，**各 1 次尝试即过**），
  无位姿/速度/`object_id`/槽位输出。分解是稳定的；**全链路的瓶颈不在脑，而在放置腿执行**。

---

## 6. 无效批次说明（诚实边界）

同驱动器另跑过一批 `brain_in_loop_20261207A`，**作废、不计入证据**：其轮 1 已正常（脑分解成功、全链路因
放置腿失败），但**驱动器先前版本先起脑、后关上一轮世界**，令第 2 轮 GGUF 载入时上一轮 MuJoCo/MoveIt
仍占显存，`cudaMalloc failed: out of memory` → `llama-server` 核心转储（轮 2 脑不可用）。此为**驱动器显存
排序缺陷**，非管线/技能层缺陷；已修为「每轮先拆世界再起脑」并对 NL 失败 fail-closed 后再跑权威批次 B。
A 批不删、如实记录其作废原因，但不作为 ② 证据（类比 `skill_layer_batch` §4 对「轻量轮间复位」批的处置）。

---

## 7. 与已归档批次的关系

| 载体 | 世界 | 移动后端 | 脑在环 | 分母 | 全链路 |
|---|---|---|---|---|---|
| `skill_layer_batch`（已归档） | 真值 TF | `sim_navigation` baseline | 仅 1 次脑分解（D3）作对照 | 5 | **4/5** |
| **本批（`brain_in_loop_batch`）** | 真值 TF（逐字节同） | `sim_navigation` baseline（同） | **每轮真实脑分解** | 5 | **2/5** |

两批载体逐项相同（同一冻结场景/同起点/同 overlay 修复桥/同容差 `0.002 m / 0.003 rad`），
差异（4/5 对 2/5）为**放置腿随机脆弱性**在同一几何下的正常波动，**不是**载体或脑的差异。

---

## 8. 冻结资产 SHA-256（未改动）

| 资产 | SHA-256 |
|---|---|
| `scripts/probe_openflex_visual_grasp_execute.py` | `5c8a506524df53bec93fd61b0480de8888e99df4a6f4ec327e6aadcda7419849` |
| `scripts/probe_openflex_place_trajectory.py` | `f029f8f9a2713916d99ba2b6edb6fccad612e0e3f7e12cf6e1f18d78c166c61b` |
| `scripts/probe_openflex_end_to_end.py` | `440ea9422e230efffffe4011b299352d8b729105f5521969d639d132d99e0f9b` |
| `scripts/probe_openflex_carry_deliver.py` | `d46148ec3c0ee8aae352f3c88dd7baacbc1b725c61262d56fd68d6749b6e9d18` |
| `retail_fixture_single_red_runtime_20261116_left_v9/scene.xml` | `6db3a9bfad3fa6f937856521ece259e06fe1efc578db858251cb630a82257995` |
| `.../shelf_scene.yaml` | `9c6083e952e5f040a637572fc34f353f0fe88f35af56c9590a34e74bb85f495c` |
| `.../runtime.yaml` | `44f372b5f08bb9ba584cfc96cab90b483e0fe2901816db0fbff8ab949fbe8e5d` |

新增（本批，非冻结）版本化脚本：

| 资产 | SHA-256 |
|---|---|
| `scripts/run_openflex_skill_world_baseline.sh` | `0e9887bc5f526c1a4fd2ce78cbc915e7848fc7c0ba6708338eaeab82749e124f` |
| `scripts/run_openflex_brain_in_loop_batch.sh` | `a0c06c5a0d8f68a3b9f23ae0a6b1b61db70fdb7b8efd061fa0efdd9c521a50c4` |

（`scripts/openflex_d3_nl_dispatch.py` = `27518378f1ff554255b2e8dee0969949d5a6f130faef1c87c2273329ca1f62f7`，复用自 D3。）

---

## 9. 证据文件

- 批次汇总：`batch_summary.json`（`nl_decomposition_accepted=5`、`world_up=5`、`full_chain_authorized=2`）。
- 每轮：`round_{1..5}/{summary.json, events.json, nl_result.json, round_meta.json}`。
- 原始证据目录（本机）：`/tmp/opencode/runs/brain_in_loop_20261207B/round_{1..5}/mcp/`；
  技能层运行证据：`local_dependencies/openflex_roboos/runs/search_search_match_20261207_*`。

---

## 10. 结论（诚实边界）

- **脑在环达成**：真实 RoboBrain2.5 每轮把中文指令**稳定分解**为唯一的 `search_and_pick(query,color)`
  （5/5、各 1 次尝试、`validated=true`），并**直接驱动**正式技能层 MCP 在 v9 世界上执行全链路；
  未输出任何位姿/速度/`object_id`/槽位坐标。
- **全链路成功率 2/5**（分母 5，失败计入、具名）；两次成功均纯视觉授权（`selected_object_id=null`）、
  独立在线 `track_`、释放目标一致、撤臂后复核通过。
- **瓶颈是放置腿执行**（3/5 失败全部在抓取之后：`place_collision_audit` /
  `no_valid_base_and_ik_candidate` / `postplace_retract_planning`），属既有放置腿脆弱性，
  非心跳/真值/超时/脑缺陷。
- 全部 `physical_verification=false`；纯仿真；条件 B 单独报告，**绝不与条件 C 合并**。
