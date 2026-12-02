# 阶段 4 · E1 正式批次前核验报告（G1–G4）

- 范围：验证 E1（C1）求解器实验在**冻结契约**下是否可信，然后才决定是否扩容到
  `4×36×10=1440` 条正式记录。
- 本文件全部是**核验证据**，不是 E1 结果；E1 仍是 plan-only（`execution: forbidden`），
  且为 MuJoCo 仿真-only，不计物理验证。
- 运行时版本（G2 清单，`git_revision=1f5c789`）：
  - 冻结 manifest `291c2d8b66843726…`
  - 协议 manifest `28de42722629159c…`
  - 初态 `cf0861163d4530c69…` / 几何 `9d94f556c40546a6…`
  - `sim_moveit.launch.py` `932dc43c89c732d1…`
  - `scene.xml` `6db3a9bfad3fa6f9…`
  - `mujoco_v9_nav2.yaml` `d6dfa6ce6bc1a2c2…`（见 `run_a.jsonl.run_manifest.json`）
  - 插件 `libopenflex_kinematics.so` `7e9d16d348dcca12…`

## G1 场景 / 可达 / 碰撞分解（36 条件 × 4 方法）

每种方法各起一个隔离的 plan-only 栈，对 36 条冻结条件依次做四个独立探针：

- `reach_ik`：`avoid_collisions=False` 且世界为空（纯运动学可达）；
- `free_ik`：`avoid_collisions=True` 但世界为空（碰撞门开、无世界障碍）；
- `scene_ik`：`avoid_collisions=True` 且装入冻结货架/局部障碍；
- `scene_plan`：冻结场景内的 plan-only 路径。

| 方法 | reach_ik | free_ik | scene_ik | scene_plan |
|---|---:|---:|---:|---:|
| `hierarchical_routed` | 24 | 24 | **2** | 2 |
| `hierarchical_no_route` | 24 | 24 | **2** | 1 |
| `hierarchical_no_analytic_correction` | 0 | 0 | 0 | 0 |
| `direct_full_space` | 10 | 10 | 0 | 1 |

结论：**可达性不是瓶颈，碰撞门才是**。`routed` / `no_route` 各有 24/36 目标运动学可达，
但装入冻结场景后只剩 2/36。局部障碍影响显著：`obstacle=none` 时 `scene_ik=2/18`，
`obstacle=adjacent` 时 `scene_ik=0/18`。

## G1b 历史 24/36 的机制归因（决定性）

历史 artifact（2026-11-26）里 `hierarchical_routed` 是 24/36，且**只有它**与“装场景”不一致。
逐条复现显示：routed 的 24/36 **只在完全不装碰撞场景时**成立、且逐条模式与历史完全一致。

机制探针：隔离栈启动时把 `map→odom` 真值 TF 关掉（`publish_ground_truth_tf:=false`，
保留 `odom→base_link`），于是 **`map` 帧缺失**。而 runner 的货架/局部障碍盒声明在 `map` 帧，
MoveIt 无法变换它们到规划帧 → **静默丢弃碰撞场景**。实测：

| 配置 | reach_ik | free_ik | scene_ik | scene_plan |
|---|---:|---:|---:|---:|
| 正常（有 `map` 帧） | 24 | 24 | 2 | 2 |
| 关 `map` 帧（G1b） | 24 | 24 | **24** | 31 |

关掉 `map` 帧后 `scene_ik` 从 2 跳回 **24**，与历史 artifact 逐条吻合。

**结论：历史 `hierarchical_routed=24/36` 是“缺 `map` 帧导致碰撞场景被静默丢弃”的环境事故，
不是算法能力。** 其余三个方法本就与“装场景”逐条吻合，无需修正。历史首轮据此作废。

## G2 版本冻结与可续写

- `run_l1_e1_formal.py` 每次运行输出 `<output>.run_manifest.json`，钉住 git revision、
  冻结/协议 manifest、初态与几何哈希、`sim_moveit.launch.py`、`scene.xml`、
  `mujoco_v9_nav2.yaml`、`libopenflex_kinematics.so` 的 SHA-256。
- 支持**断点续跑**：读取已有输出，先校验每行 provenance（`scene_hash` / `start_state_hash` /
  `code_revision`）与本次一致，才按 `trial_id` 跳过已完成、追加缺行；不一致则拒绝续跑。

## G3 可复现验收（单栈、五次调用）

| 检验 | 结果 |
|---|---|
| `run_a` vs `run_b`（**同种子**）逐字节一致 | 否 |
| `run_a` vs `run_b` 逐条结果一致 | 否（2/36 不同） |
| **成功门 `collision_free` 条件集合一致** | **是**（四次采样均为同一条件） |
| 断点续跑：72 行 / 0 重复 / 36 条已存行逐条不变 | 是 |
| 重复（rep1 vs rep2）是否产生差异 | 是 |

**关键发现（修正此前假设）：** 求解器是**随机的**，且随机性**不来自协议 seed**——
`run_a` 与 `run_b` 用**同一 seed** 仍产生不同结果。协议 `trial_seed=base+rep-1` 只是记账，
runner 未注入 MoveIt；随机性来自 OMPL/KDL 的随机重启（受进程/调用顺序影响）。

但**真正的成功门是稳定可复现的**：四次独立采样里，`collision_free` 都恰好命中
**同一个条件** `middle/near/left/none`（1/36）。IK 成功数会抖动（3–4/36），
但抖动只发生在“即使 IK 成功也会规划失败”的边界条件上，不影响成功门。

**含义：**

- E1 成功率（collision-free）是**稳定、可报告**的数字；
- 10 次重复**不是逐字节拷贝**（成功 plan 的连续指标会变、IK 边界会抖），因此 1440 条是
  真实重复采样，有统计意义；
- 但协议声称的 **common random numbers / 种子匹配并未实现**，各方法重复之间不共享随机流，
  故不能宣称“用同一随机数降低方差”。此点须在论文中如实记录。

## G4 可行性门：低成功率不是几何退化

在碰撞约束下**确实存在无冲突可行解**（不只 count>0，且有具体条件）：

| 方法 | 可达 | 碰撞下可解 | 碰撞场景阻塞 | 存在无冲突可行解 |
|---|---:|---:|---:|---|
| `hierarchical_routed` | 24 | 2 | 22 | 是（`middle/near/left/none`、`middle/near/right/none`） |
| `hierarchical_no_route` | 24 | 2 | 22 | 是 |
| `hierarchical_no_analytic_correction` | 0 | 0 | 0 | 否（该策略未产生 IK 解） |
| `direct_full_space` | 10 | 0 | 10 | 规划探针 1 例成功 |

结论：修正后的低成功率是**任务本身难**的诚实结果，**不是几何退化伪象**（目标在空场中
24/36 可达）。局部障碍 `adjacent` 全 0 是真实瓶颈。

## 修正后的首轮对照（旧批作废）

| 方法 | 历史 2026-11-26 | 修正后（装碰撞场景） |
|---|---:|---:|
| `direct_full_space` | 0/36 | 0/36 |
| `hierarchical_no_route` | 2/36 | 2/36 |
| `hierarchical_routed` | ~~24/36~~ | **2/36** |
| `hierarchical_no_analytic_correction` | 0/36 | 0/36 |

## 残留限制（如实记录，不擅改冻结件）

1. **帧不一致**：冻结 manifest 顶层声明 `frame_id: map`，但冻结 runner/验证脚本都把货架盒
   放 `map`、把目标位姿与底盘放 `odom`，而 `map→odom` 仅差 `z≈0.170`。按冻结约定原样复现，
   但“目标高 0.10 m 高于隔板”的规则在物理上会错位约 0.17 m。此限制须在论文中标注。
2. **种子语义**：见 G3，重复不是 CRN 匹配。
3. 全部为 MuJoCo 仿真-only。

## 待办

- 运行 1440（`E1_REPETITIONS=10 bash scripts/run_l1_e1_formal_batch.sh <outdir>`），
  校验归档，再进入视觉目标→抓取规划接通。
