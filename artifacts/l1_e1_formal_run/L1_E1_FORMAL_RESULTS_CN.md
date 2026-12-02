# E1（C1）四策略正式重复实验结果（1440 条）

- 范围：`4 方法 × 36 冻结条件 × 10 重复 = 1440` 条 **plan-only** 记录。
- **1440/1440 全部通过 `openflex_l1_results.validate_result` 校验**（`l1_e1_formal_summary.json`
  `rows_validated=1440`）。
- `physical_verification=false`、`trajectory_execution=false`；E1 只做规划，**未执行任何轨迹**，
  且全部为 MuJoCo 仿真-only，不计物理验证。
- 除 Doc 外全部失败计入分母，未修改冻结 manifest，未伪造成功，未读取任何仿真物体位姿 / Oracle。

## 总表

| 方法 | IK 成功 | 规划成功（collision-free） | harness failure | 预算耗尽 |
|---|---:|---:|---:|---:|
| `direct_full_space` | 0/360 | 0/360 | 0 | 0 |
| `hierarchical_no_analytic_correction` | 0/360 | 0/360 | 0 | 0 |
| `hierarchical_routed` | 22/360 | **5/360** | 0 | 4 |
| `hierarchical_no_route` | 18/360 | **10/360** | 0 | 0 |

成功率（collision-free，分母 360）：`hierarchical_no_route` 2.78%，`hierarchical_routed` 1.39%，
另两方法 0%。

## 核心消融结论

- **路由在碰撞约束下不帮忙、且略微有害**：`hierarchical_no_route`（关闭 stage-zero 路由）
  规划成功 **10/360**，高于启用路由的 `hierarchical_routed` **5/360**。
- 路由确实**扩大了 IK 可达集**（routed 的 IK 命中含 `high/near/*`、`middle/middle/left`，
  no_route 没有），但这些额外解**几乎全部规划失败**，反而把 `middle/near/*` 的 IK→plan
  转化率拉低（左：routed 10 IK→3 plan vs no_route 10→5；右：8→2 vs 8→5）。
- `hierarchical_no_analytic_correction` 与 `direct_full_space` **IK 全 0**（360/360 卡在 IK 阶段），
  在当前冻结场景下无有效解入口。

## 成功条件分布（成功集中在 `middle/near/{left,right}/none`）

| 方法 | 条件 → 成功次数 |
|---|---|
| `hierarchical_routed` | `middle/near/left/none`×3，`middle/near/right/none`×2 |
| `hierarchical_no_route` | `middle/near/left/none`×5，`middle/near/right/none`×5 |

局部障碍 `adjacent` 的全部 18×4 条件下 **0 成功**；`high`、`far` 也 0 成功。与 G1/G4 一致：
无冲突可行解只存在于 `middle/near`、无局部障碍的窄带。

## 失败阶段归因

| 方法 | IK 阶段失败 | plan 阶段失败 | 成功 |
|---|---:|---:|---:|
| `hierarchical_routed` | 338 | 17 | 5 |
| `hierarchical_no_route` | 342 | 8 | 10 |
| `hierarchical_no_analytic_correction` | 360 | 0 | 0 |
| `direct_full_space` | 360 | 0 | 0 |

## 重复方差（证明 10 次重复是真实采样）

每 36 条件的单次重复规划成功数：

- `hierarchical_routed`：`0,2,1,1,0,0,0,1,0,0`（合计 5）
- `hierarchical_no_route`：`1,2,2,1,2,0,0,1,0,1`（合计 10）

重复之间确有差异（见 `STAGE4_E1_VERIFICATION_CN.md` 的 G3：随机性来自 OMPL/KDL 随机重启，
不是协议 seed），故 1440 条不是拷贝；但协议声称的 common-random-numbers 未实现。

## 成功样本运动代价（plan-only 轨迹）

| 方法 | arm_joint_delta_l2 | lift Δ (m) | base 平移 (m) | base yaw Δ (rad) |
|---|---:|---:|---:|---:|
| `hierarchical_routed` | 3.087 | 0.274 | 2.734 | 0.941 |
| `hierarchical_no_route` | 3.109 | 0.244 | 2.610 | 0.770 |

成功解都需要约 2.6–2.7 m 的底盘位移，属全身解，不是手臂单手够取。

## 版本来源

行为相关哈希四方完全一致：冻结 manifest `291c2d8b…`、协议 `28de4272…`、初态 `cf086116…`、
几何 `9d94f556…`、`sim_moveit.launch.py` `932dc43c…`、`scene.xml` `6db3a9bf…`、
`mujoco_v9_nav2.yaml` `d6dfa6ce…`、`libopenflex_kinematics.so` `7e9d16d3…`。

**说明**：四个方法的 `git_revision` 分别为 `647f10a`（后三个）与 `691479a`（`hierarchical_routed`），
差异是批次运行期间我提交的一次**纯文档**改动（`git diff 691479a 647f10a` 仅动
`OPENFLEX_THESIS_MASTER_TASK_PLAN_CN.md`），不影响求解行为；决定行为的所有哈希（含插件 `.so`）
四方一致。

## 必须随结果报告的限制

1. **帧不一致**：冻结 manifest 顶层声明 `frame_id: map`，但 runner 把货架盒放 `map`、目标位姿与
   底盘放 `odom`，`map→odom` 差 `z≈0.170`，故“目标高 0.10 m 高于隔板”实际偏约 0.17 m。
   按冻结约定原样复现，未修改冻结件。
2. **种子语义**：重复不共享随机流，非 CRN 匹配。
3. 全部 MuJoCo 仿真-only，不计物理验证。
