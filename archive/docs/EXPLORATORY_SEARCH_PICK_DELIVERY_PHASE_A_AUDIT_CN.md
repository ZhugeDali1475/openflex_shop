# 阶段 A：基线和真值泄漏初审

审计日期：2026-11-19  
范围：只读静态审查 + 已保存的仿真运行证据；本次没有启动仿真、ROS 控制栈或任何运动。  
结论：**阶段 A 未通过，阶段 B 不得开始。** 当前搜索代码存在已登记槽位先验，抓取候选链路使用 MuJoCo Oracle；两者与纯视觉未知位置目标不相符。

## 1. 冻结基线

- 当前 Git `HEAD`：`2a0e9db8bcb6ee264ce6606fd52b33f349d1d777`（`Implement multi-shelf retail delivery contracts`）。
- 工作区不是干净状态：本任务计划书为新增文件；另有用户工作区中的 `openflex_ws/` 文档删除项。本轮未恢复、暂存或覆盖这些删除项。
- 场景：`local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/`。
- `scene.xml` SHA-256：`6db3a9bfad3fa6f937856521ece259e06fe1efc578db858251cb630a82257995`。
- `runtime.yaml` SHA-256：`44f372b5f08bb9ba584cfc96cab90b483e0fe2901816db0fbff8ab949fbe8e5d`。
- `shelf_scene.yaml` SHA-256：`9c6083e952e5f040a637572fc34f353f0fe88f35af56c9590a34e74bb85f495c`。
- Manifest 拓扑：两组货架、一个活动商品、左台 `sim_delivery_top_left` 是唯一范围内目的地；场景 `execution_enabled=false`。
- ROS 运行隔离：`scripts/openflex_runtime.py` 固定使用 `ROS_DOMAIN_ID=83`，且必须显式传入 `--enable-simulation-motion`；此开关只允许 MuJoCo 仿真链，不授权实机。
- 当前审计时没有发现 18552/18553/18556 监听服务或活动仿真进程；所以本轮没有实际读取在线相机帧、节点列表或运行时订阅关系。

## 2. 当前数据流（源码静态追踪）

```text
`/thesis_sim/head/color/image_raw`
`/thesis_sim/head/aligned_depth_to_color/image_raw`
`/thesis_sim/head/color/camera_info` + TF map<-camera
        │
        ▼
SearchSkill._fresh_frame / analyze_once
        │
        ├─ registry.objects[*].nominal_pose_xyzyaw → expected_slot（目标登记槽位先验）
        ├─ HSV 颜色连通域 + 像素/深度过滤 → image candidate
        └─ resolve_search_target(..., object_id=registry ID)
                    │
                    ▼
        ManipulationSkill.execute(object_id="thesis_item_01")
                    │
                    ▼
        /thesis/generate_grasps → AnyGrasp gateway
                    │
                    ▼
        oracle_anygrasp → /thesis/anygrasp/candidates
        （读取请求中由 object_memory/MuJoCo 真值产生的目标位姿）
                    │
                    ▼
        TC-WAM / IK / MoveIt → 抓取候选评估与轨迹
```

放置、附着、落稳等 MuJoCo 状态可作为仿真物理结果/评测证据；但这些状态不可再被用作图像识别或抓取候选的输入。

## 3. 已确认的边界问题

### A1. 搜索不是未知槽位搜索

`openflex_roboos_bridge/search_skill.py`：

- `_expected_slot()` 从 `node.registry["objects"][object_id]["nominal_pose_xyzyaw"]` 读取商品名义位置。
- `analyze_once()` 将该坐标投影到相机图像，并传入 `analyze_frame(expected_point_map=...)`。
- `target_search_contract.py` 以投影的 expected pixel、expected depth 和槽位半径筛选候选。
- 候选被授权时，`resolve_search_target()` 把候选绑定回传入的登记 `object_id`。

因此，已有 P4.3 `search_and_pick` 证明的是：在登记槽位附近用图像候选做颜色/可见性判定；它**没有证明**机器人不知道槽位位置，也没有主动搜索整个货架或未知地图。

### A2. 视觉实例 ID 与仿真对象 ID 尚未解耦

`search_skill.py` 的 `execute()` 从唯一 registry 商品中取出 `object_id`，最终把 `{"object_id": "thesis_item_01"}` 交给 `ManipulationSkill`。抓取接口和部分工具 schema 也强制单一注册 ID。当前不存在端到端的视觉 `perception_track_id` 身份链路。

### A3. 抓取候选不是实际 AnyGrasp 相机/点云推理

`scripts/openflex_manipulation_preflight.launch.py` 同时启动 `anygrasp_gateway` 与 `oracle_anygrasp`。`oracle_anygrasp_node.py` 的说明明确是 MuJoCo ground-truth grasp backend；它用请求中的物体真值位姿构造候选，并将 `physical_perception=false`、`source=mujoco_ground_truth_oracle_NOT_PHYSICAL` 写入结果。

因此当前保存的 AnyGrasp 命名/候选协议，不等于部署并运行了真实 AnyGrasp 模型。阶段 D 需要单独确认实际推理 SDK、模型/权重、数据输入和许可证；不能以 Oracle 的候选成功代替视觉抓取算法验收。

### A4. 旧任务语义依赖“固定目的地”和“预登记对象”

本计划第一验收层将 `sim_delivery_top_left` 固定为已知目的地是允许的，但这只能证明目标位置未知的自主搜索，不证明交付台位置也未知。任务解析目标（例如“红色商品”）、视觉实例身份、MuJoCo object ID、交付台语义 ID 必须保持不同字段。

## 4. 已有证据与本轮检查

- 已有搜索批次说明：`local_dependencies/openflex_thesis/multiskill_execution_20261114/p4_search_and_pick_20261117/notes.md`。记录的 `oracle_used_for_selection=false` 表示 oracle 不参与图像候选选择；它不表示抓取候选阶段不使用 Oracle。二者必须分别审计。
- 该批次保留相机帧、深度、候选和选择理由：`local_dependencies/openflex_roboos/runs/search_and_pick_p43_20261117_v2/`。
- 搜索/目标解析相关离线测试：`29 passed`（`test_openflex_target_search.py`、`test_openflex_target_resolution_contract.py`、`test_openflex_retail_search.py`、`test_openflex_mcp_target_compat.py`）。这证明当前契约测试通过，不证明未知槽位能力。
- 静态语法编译：运行时启动器、预检 launch、SearchSkill、目标搜索契约、ManipulationSkill、Oracle 节点均通过 `py_compile`。
- `git diff --check` 通过。

## 5. 阶段 A 条目状态

- (✓) 固定 v9 双货架/单红/左台场景并核对 `scene.xml` 哈希。
- (✓) 绘制当前搜索、抓取、Oracle、TC-WAM/MoveIt 的静态数据流图。
- (✓) 完成第一轮源码泄漏审计，明确找到登记槽位先验和 Oracle 抓取候选输入。
- (✓) 核对 ROS domain、仿真启动门、运行目录和安全停机代码入口。
- ( ) 完成身份解耦：视觉 `perception_track_id`、任务语义目标与 MuJoCo `object_id` 分离。
- ( ) 建立纯视觉抓取运行模式，保证该模式不启动/调用 Oracle；Oracle 对照使用独立开关和批次。
- ( ) 建立感知日志与评测真值分离的 schema，并为本阶段生成运行证据。
- (✓) 在线运行时复核节点、话题、输入来源及相机帧（隔离域 83，只读 MuJoCo 桥；见第 18 节）。纯视觉抓姿 Skill 链本身未启动，在线抓取输入仍 fail-closed。

## 6. 下一步（仍属于阶段 A）

1. 先设计并测试任务目标/视觉实例/仿真 ID 分层，不直接改写运行数据流。
2. 在抓取接口层增加“仅视觉观测输入”的显式契约；缺目标深度、点云、时间戳或 TF 时必须拒绝抓取。
3. 将 MuJoCo Oracle 变为显式的仅对照后端，纯视觉 profile 默认拒绝启动 Oracle 和读取真值定位话题。
4. 明确实际抓取模型可用性：检查仓库依赖清单、模型资产路径和许可证，不擅自下载/恢复被移除的资产。
5. 补齐上述静态检查与测试后，再进行隔离域 83 的只观察在线审计；不发运动指令。在线链路通过后才可将阶段 A 标为通过并开始阶段 B。

本报告是当前已知实现的审计记录，不是能力通过报告。任何修复后应追加新审计版本和新的代码/配置哈希，不覆盖本记录。

## 7. v2 执行进度追加（2026-11-19）

依据执行计划 v2，当前仅完成契约/启动边界的第一步，不代表阶段 A 通过：

- 新增 `openflex_roboos_bridge/target_observation.py`：定义 ROS-free `TargetObservation`，携带任务语义、视觉 track ID、RGB-D 坐标、有效深度比例、时间戳、TF、置信度和来源；拒绝无效 TF、零有效深度、非有限坐标及 Oracle/MuJoCo 来源。输出中明确 `mujoco_object_id=null`、`physical_verification=false`。
- 新增契约、搜索未知槽位用例、抓取输入校验用例和 MCP tool-surface 约束；阶段 A 相关回归最新为 `90 passed`。命令：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q scripts/tests/test_target_observation_contract.py scripts/tests/test_openflex_target_search.py scripts/tests/test_openflex_target_resolution_contract.py scripts/tests/test_openflex_retail_search.py scripts/tests/test_openflex_mcp_target_compat.py scripts/tests/test_openflex_tool_surface.py scripts/tests/test_openflex_delivery_contract.py scripts/tests/test_openflex_grasp_plan_contract.py`。禁用自动插件是因为系统 pytest 与用户目录 anyio 插件版本不兼容（插件导入报 `No module named '_pytest.scope'`）。
- `scripts/openflex_manipulation_preflight.launch.py` 现默认不启动 `object_memory` 和 `oracle_anygrasp`；仅显式 `OPENFLEX_ENABLE_ORACLE_GRASP=1` 才加入这两个对照组件。该启动文件已通过 `py_compile`，尚未启动 ROS 栈验证实际节点图。
- `git diff --check` 通过；新增契约文件和启动器语法编译通过。

进一步修复：`SearchSkill` 已不再读取 registry nominal slot；无 expected slot 的整帧解析会返回帧级视觉候选 token（当前字段名为 `perception_track_id`，尚不是跨帧 tracker）；并在当前阶段故意拒绝把候选交给仍要求仿真 ID 的抓取器，因此不会发运动命令。旧 slot-bound 解析仅保留给历史回归测试，不能作为未知槽位能力证据。

进一步修复：MCP/tool surface 和 `ManipulationSkill.submit` 已改为接收 `perception_track_id`；`grasp_plan_contract.validate_visual_grasp_input` 会拒绝字符串 `object_id`、无效 TF/深度和 Oracle 来源。SearchSkill 会把 RGB-D 候选保存为 `TargetObservation`，但当前执行器在视觉规划后端接入前明确返回失败且不发运动。

仍未完成且保持阻塞：`TargetObservation` 尚未接入真实抓取规划动作；启动器改动尚未做 ROS 运行时节点/订阅审计。故不进入阶段 B。原有 `openflex_ws/` 删除项保持原样。

## 8. 现有 RGB-D/GraspNet 组件可复用性复核（2026-11-19）

本次只读检查 `openflex_ws/src/openflex_grasp`，没有启动节点、下载模型或发出运动：

- `detect_object_server.py` 同步订阅左右腕部 RGB、深度、CameraInfo，调用 Qwen 定位和 SAM2 分割，再从同帧深度构造商品点云及场景点云。点云坐标属于相机帧，消息携带该帧与时间戳。
- `FitGrasp.action` 的输入是 `detection_id`、`arm_name`、策略及 `product_points`/`scene_points`；没有 MuJoCo `object_id` 字段。`graspnet_worker.py` 对这两份点云做 GraspNet 推理和抓姿拟合，再用 TF 变换抓取轴。
- 因此，GraspNet worker 的“抓姿候选拟合”边界可以消费视觉点云，是可复用算法候选；它不等同于当前毕业设计链已经调用了该 worker。
- 现有公共链仍有身份与执行耦合：`PickObject` 从 `GetDetectionSnapshot` 取快照后要求 `snapshot.object_id == goal.object_id`，其 Detect 入口也保留注册商品/站位语义；Pick 后续连接的是这套腕部相机、MoveIt 及控制器接口。毕业设计当前 `SearchSkill` 输出 `TargetObservation`，而 `ManipulationSkill` 的 MuJoCo 轨迹规划器仍依赖仿真物体记忆。因此不能直接把 `TargetObservation` 填成 `ObjectMemory`，也不能仅凭 FitGrasp 的点云接口就跳过身份、TF、规划场景、执行器和评测真值隔离的适配。
- 外部模型路径默认指向 `openflex_models` 下的 GraspNet checkpoint、Qwen、SAM2；静态代码/文档检查未验证这些资产在本机存在、许可证、CUDA 扩展或推理环境可用性。本阶段不下载或恢复资产。

结论：下一项应设计 `TargetObservation/RGB-D point cloud → FitGrasp` 的无 ROS 纯数据适配契约和仿真规划边界；FitGrasp 仅返回抓姿，不应负责执行。只有在视觉位姿能进入不读取 MuJoCo 目标真值的仿真 MoveIt 场景/规划链、且日志把感知输入和真值评测分开后，才可做在线只观察审计。阶段 A 仍未通过。

离线检查说明：本轮曾尝试把 `test_openflex_manipulation_submission.py` 加入 pytest 批次，但该环境虽有 `rclpy`，缺少构建生成的 `openflex_thesis_msgs` Python 模块，收集阶段报 `ModuleNotFoundError`；该测试未运行，不将其计入通过数。应使用前述 ROS-free 契约测试批次作本阶段有效回归。

## 9. ROS-free 点云适配契约（2026-11-19）

新增 `openflex_roboos_bridge/visual_grasp_input.py` 的 `VisualGraspPointCloudInput`，作为视觉观测进入未来 FitGrasp transport adapter 前的唯一数据边界：

- 只接受已经通过 `TargetObservation.validate_for_grasp()` 的视觉观测；保留 `perception_track_id`，没有 `object_id` 字段。
- 商品点云和场景点云必须是同一相机帧、同一时间戳，XYZ 有限且每份默认至少 100 点；带颜色的商品点云会在边界处裁成 XYZ，不改变来源。
- `to_fit_grasp_payload()` 只返回 ROS-free 字典和 NumPy XYZ 数组，明确 `oracle_input=false`、`physical_verification=false`；它不是 `FitGrasp.Goal`，不会发 action 或运动。
- 新增 `test_visual_grasp_input_contract.py`，覆盖身份隔离、帧/时间戳一致性、点数和非有限值拒绝。

这一步固定了“感知点云可以被抓姿后端消费”的接口，但仍没有解决相机/TF 配置、GraspNet 模型资产、仿真 MoveIt 场景碰撞、执行器身份和评测真值分离。因此阶段 A 继续保持未通过。

继续静态复核发现并修复一处数据契约断点：`SearchSkill` 使用头部相机观察，却没有给 `TargetObservation` 标出之后负责抓取的手臂，无法满足 FitGrasp 的左右臂参数。现在候选转观测 helper 接受可选 `arm_name`，当前任务显式填 `right`；新增端到端 ROS-free 测试确认搜索候选观测能通过点云抓姿输入契约。这里的 `right` 是任务执行配置，不是从视觉推断出的物体信息。

MuJoCo bridge 静态发布 `/thesis_sim/head/{color/image_raw,aligned_depth_to_color/image_raw,color/camera_info}`，三者采用 `thesis_head_color_optical_frame` 和同一仿真时间戳；并静态发布 `map→thesis_head_color_optical_frame`。`camera_spec.py` 明确相机位姿来源是 `simulation_mesh_estimated_not_physically_calibrated`。这说明静态接口形状可满足 RGB-D 回投影和坐标变换输入，但不构成 ROS 运行时新鲜度/TF 查询验证，也不等同于真实手眼标定。当前抓姿适配将继续限定为右臂和头部相机候选；在线规划前必须验证该 frame 到执行器规划坐标系的 TF、时间一致性和碰撞场景，不能把 MuJoCo 商品真值用于规划。

本轮回归：阶段 A ROS-free 相关测试 `97 passed`；新增搜索观测→点云抓姿契约贯通用例。Python 语法编译和 `git diff --check` 通过；没有运行 ROS 或仿真。

## 10. 感知证据/评测真值分层（2026-11-19）

新增 ROS-free `evidence_schema.py`，并接入 `SearchSkill.save_evidence()`：

- 每次尝试分别生成 `attemptNN_perception.json` 和 `attemptNN_evaluation.json`，两者由 `evidence_layer` 明确区分，并从原分辨率记录引用 RGB、深度和帧哈希。
- 感知记录明确 `physical_verification=false`，递归拒绝非空的 `mujoco_object_id`、`object_id`、`selected_object_id`、`truth_object_id`、Oracle/MuJoCo ID 字段；其中显式 null 可用于表达“无真值关联”。
- 评测记录默认 `mujoco_object_id=null`、`physical_verification=false`；只有评测侧显式给出仿真身份后才允许标为物理验证，感知记录本身永远不接受该身份。
- operation journal 中的 observation 仍可包含状态和证据引用；每条事件载荷含有可独立解析的感知记录，而两类原始 JSON 文件分别持久化。该 schema 尚未接入物理评测器的真值关联流程。

阶段 A 本地 ROS-free 回归现为 `100 passed`；Python 语法编译和 `git diff --check` 通过。本轮没有启动 ROS/仿真或发运动。此项完成日志契约，不代表已有在线运行批次或评测器隔离已经运行时验证。

## 11. TC-WAM、AnyGrasp 与 MoveIt 目标接口复核（2026-11-19）

本轮只读检查 Action 定义、gateway、Oracle、TC-WAM server/evaluator、MoveIt executor 和规划探针；没有启动 ROS/仿真，也没有发出运动。当前仓库 HEAD 为 `acc7d26`（`Separate perception and evaluation evidence`）；此前第 1 节中的 `2a0e9db` 是该次初审的历史基线，不是当前 HEAD。工作区仅保留原有 `openflex_ws/` 删除项。

### 11.1 现有接口为什么不能直接接视觉观测

- `GenerateGrasps.action` 的 `target` 类型是 `ObjectMemory`。它必须携带 `object_id`、带坐标的 pose、`map_version`、可见/授权状态；请求虽有 `require_physical_perception`，但该布尔值只作为生成策略提示/结果验收门，不能把视觉点云变成该 Action 的目标输入。
- `AnyGraspGatewayNode` 将完整 `goal.target` 原样复制到 `AnyGraspRequest`，再以 `object_id + map_version + stage` 关联响应。Gateway 本身没有 RGB-D、点云、检测 ID 或视觉位姿转换逻辑。
- 仓库中的 `OracleAnyGraspNode` 直接读取 `request.target.pose.pose` 构造规则化候选，并明确写 `physical_perception=false`、`source=mujoco_ground_truth_oracle_NOT_PHYSICAL`。所以当前 thesis Action 链上由 Oracle 回答时，候选是由目标真值位姿构造，而非视觉推理。
- `ComputeTcWam.action` 同样以 `ObjectMemory target` 加 `GraspCandidateArray` 为输入。TC-WAM server/evaluator 以 `object_id/map_version` 检查同一目标，并从该 memory 的 pose、可见性和抓取授权状态建立目标状态、进行稳健性扰动和基座/手臂候选评估。它是候选/可达性规划链，不是视觉目标适配器。
- `ExecuteMoveItGrasp.action` 及 `moveit_grasp_executor_node.py` 继续要求 target、粗规划和精化候选的 object ID/map version 一致；执行器还订阅 `/thesis/object_memory`，以该记忆身份/位姿做新鲜度确认、抓取验证和附着身份管理。货架碰撞物则可从独立 `shelf_scene_file` 静态载入并应用到 MoveIt PlanningScene。这意味着“静态货架几何”与“仿真目标身份/目标位姿”是两类依赖，前者有可复用入口，后者仍被现有执行器硬编码为 `ObjectMemory`。
- `scripts/probe_openflex_grasp_planning.py` 明确订阅 `/thesis/object_memory`，从最新 `thesis_item_01` memory 调 GenerateGrasps 和 ComputeTcWam，并设置 `require_physical_perception=False`。该探针只验证仿真真值候选规划/碰撞检查，不是视觉输入链路。

### 11.2 可复用部分与必须隔离/改造部分

可复用：现有 RGB-D 检测/分割产出的商品点云和场景点云；`FitGrasp.action` 的 `product_points + scene_points + arm_name` 输入形态；`graspnet_worker` 的点云抓姿候选拟合；MoveIt executor 中货架静态碰撞场景加载、当前机器人状态、IK/碰撞校验、轨迹执行及夹爪控制的实现思路。

不能直接复用为纯视觉链：以 `ObjectMemory` 为目标的 `GenerateGrasps → ComputeTcWam → ExecuteMoveItGrasp` 目标身份闭环；依赖 `object_id/map_version` 的响应关联；从 MuJoCo memory pose 创建候选、扰动目标或授权附着的路径。也不能把 `TargetObservation` 伪造为 `ObjectMemory`，或把 `FitGrasp` 的抓姿结果直接当作已通过全身碰撞检查的 MoveIt 轨迹。

下一步接口边界建议（设计建议，不是已实现能力）：

1. 纯视觉目标包以 `TargetObservation`/视觉 track ID、RGB-D 点云、时间戳、相机 frame 和已验证 TF 为唯一输入，调用 `FitGrasp` 或其明确标注的视觉抓姿 backend；返回候选抓姿及其 frame/stamp/track ID，不含仿真 object ID。
2. 视觉规划适配器把候选抓姿转换到 MoveIt planning frame，并使用独立目标碰撞几何（来自分割点云的保守包围体或经验证的目标模型）与静态货架场景联合检查；规划输入只含机器人实测状态、候选位姿和碰撞场景，不订阅 `/thesis/object_memory`。
3. 执行身份使用 perception track/request ID 与候选序号；仿真桥仅在执行后通过独立评测通道把接触、保留/附着、释放结果关联到仿真对象真值。评测 ID 不回流到候选生成、规划或在线目标选择。
4. 若现有 executor 无法在不读取 ObjectMemory 的条件下提供独立抓取验证/附着状态，则新建视觉授权的执行边界或先抽离运动/场景原语；不得通过伪造 memory 绕过 fail-closed 检查。

此接口仍需后续实现并补 ROS-free 伪造真值注入测试、场景碰撞集成测试和 ROS 运行时订阅图核验。阶段 A 的“视觉点云接入 MuJoCo 相机/MoveIt/评测”条目及阶段门槛均未完成；阶段 B 仍不得开始。

## 12. 视觉抓姿→MoveIt 规划请求的 ROS-free 契约（2026-11-19）

针对第 11 节给出的接口边界建议 1–2，本轮新增纯数据契约 `openflex_roboos_bridge/visual_grasp_planning.py`，把“视觉点云抓姿候选”与“仿真真值规划链”在数据层显式分开。本轮只读/离线实现与测试，没有启动 ROS/仿真，也没有发出运动。

- `FrameTransform`：以四元数/平移表示相机光学帧在规划帧中的位姿；拒绝非有限值和非单位四元数，提供点变换。
- `Aabb`：单一坐标系下的轴对齐包围盒；拒绝反向或退化（`max<=min`）盒。`aabb_from_pointcloud()` 从分割商品点云（相机帧）取保守包围盒并可加 padding，`transform_aabb()` 将 8 个角点变换后重取包围盒，得到规划帧下的独立目标碰撞体。
- `GraspCandidatePose`：拟合得到的抓姿，只有 `candidate_id`、相机帧位置/姿态、`score`、`required_width_m`；`candidate_id` 若形如 `mujoco*`/`thesis_item*` 或含 `object_id` 直接拒绝。
- `VisualGraspPlanRequest`：由 `VisualGraspPointCloudInput`、规划帧、相机→规划 `FrameTransform`、静态货架障碍 AABB 列表、候选抓姿列表和机器人实测关节状态构造。`to_planning_payload()` 输出仅含 `robot_state`、规划帧候选位姿、`collision_scene{target_aabb, static_obstacles}`，并显式写入 `oracle_input=false`、`object_memory_used=false`、`physical_verification=false`；序列化前有递归守卫，任何非空仿真身份键（`object_id`/`mujoco_object_id`/…）都会报错。

失败即关闭（fail-closed）覆盖：空静态障碍、空候选、`camera_frame` 与观测不一致、Oracle/MuJoCo 来源观测、非单位四元数、退化 AABB、关节名/位置长度不一致、候选 ID 携带仿真身份、传入字符串 `object_id` 而非视觉输入。新增 `scripts/tests/test_visual_grasp_planning.py`（13 例）验证相机→规划帧位姿变换、包围盒保守性、目标碰撞体的相对/旋转两种情形，以及上述拒绝路径和“工造真值注入”用例。

阶段 A ROS-free 相关回归最新为 `126 passed`；`py_compile` 与 `git diff --check` 通过。

仍未完成、因此阶段 A 与计划第 56 行条目保持未通过：

- 该契约尚未接到真实 MuJoCo 头部相机 TF/时间戳运行时查询，也未验证货架障碍 AABB 与实际 `shelf_scene` 的运行时一致性。
- 未实现 ROS action transport 到 MoveIt、未载入 GraspNet 模型资产，也未做节点/订阅图运行时审计；`ManipulationSkill.execute()` 仍对视觉后端 fail-closed，不发运动。
- 评测真值仅在执行后由独立通道关联这一环尚未实现；本契约只保证规划输入不含仿真身份，不代表闭环已接通。

## 13. 静态货架场景与头部相机 TF 的 ROS-free 绑定（2026-11-19）

第 12 节的 `VisualGraspPlanRequest` 只接受“已经给定的规划帧障碍与相机→规划变换”。本轮新增 `openflex_roboos_bridge/visual_grasp_scene.py`，用纯数据方式把仓库现有静态货架场景与 MuJoCo 头部相机 TF 接到该契约，仍不启动 ROS/仿真、不发运动。

- `load_shelf_scene()` 解析货架场景 YAML（路径或映射）：要求非空 `frame_id`、非空 `collision_objects`、每个对象 `shape=box`、尺寸为正、位置/姿态有限、`id` 唯一；把每个带姿态的盒子按 8 角点变换取保守 AABB，得到规划帧下的独立障碍列表。`calibrated` 仅作为来源信息记录（与预检启动器 `require_calibrated_scene=False` 的仿真规划口径一致），不表态为物理标定。
- `frame_transform_from_tf()` 从实测 TF 读数构造相机→规划 `FrameTransform`，并强制 `parent_frame==planning_frame`、`child_frame==观测相机帧`，对应 MuJoCo bridge 的 `map→thesis_head_color_optical_frame` 广播；非单位四元数/非有限值拒绝。
- `build_visual_grasp_plan_request()` 把视觉点云输入、实测 TF、货架场景和机器人关节状态组合成 `VisualGraspPlanRequest`，并强制 `场景 frame == 规划帧 == 观测 map_frame`（镜像 `moveit_evaluator_node.shelf_objects_in_candidate_base` 的“scene frame 必须等于目标帧”检查）。
- 新增 `scripts/tests/test_visual_grasp_scene.py`（8 例）：直接读取仓库跟踪的 `openflex_thesis_mujoco/config/sim_shelf_scene.yaml`，核对帧名/标定标志/6 个障碍与后挡板保守 AABB；验证旋转盒保守性、畸形场景拒绝、TF 帧角色与四元数拒绝、端到端构建请求、场景帧/规划帧/`object_id` 拒绝路径。

静态事实澄清：头部相机在 `map` 中的位姿由 `bridge_node._mujoco_body_pose` 在运行时逐帧发布（`camera_spec.HEAD_CAMERA` 只是相对 `head_yaw_link` 的挂载偏移），所以该变换确实是运行时读数，不能离线写死；本模块只定义“给定一次 TF 读数如何安全绑定”，不替代运行时新鲜度/TF 查询。

阶段 A ROS-free 相关回归最新为 `134 passed`；`py_compile` 与 `git diff --check` 通过。

仍未完成，阶段 A 与计划第 56 行条目继续未通过：未查询运行时 TF/时间戳新鲜度、未把请求接到 MoveIt action transport、未载入 GraspNet 资产、未做节点/订阅图运行时审计，评测真值仍只在执行后由独立通道关联。`ManipulationSkill.execute()` 保持对视觉后端 fail-closed。

## 14. 视觉点云↔FitGrasp 传输适配契约（2026-11-19）

第 12/13 节分别固定了“点云→规划请求”与“场景/TF 绑定”，中间的抓姿拟合环节仍无 ROS-free 契约。本轮新增 `openflex_roboos_bridge/visual_grasp_fit_adapter.py`，把“视觉点云→FitGrasp→抓姿候选”闭合为纯数据链路：`TargetObservation → VisualGraspPointCloudInput → FitGraspRequestPayload →（未来 FitGrasp server / GraspNet worker）→ FitGraspResult → GraspCandidatePose → VisualGraspPlanRequest`。不调用 ROS action、不载入模型、不发运动。

- `FitGraspRequestPayload.from_visual_input()`：从视觉输入生成 `FitGrasp.Goal` 的 ROS-free 类比（`detection_id=perception_track_id`、`arm_name`、`grasp_strategy`、相机帧/时间戳、商品与场景 XYZ、`timeout_sec`），并标 `oracle_input=false`；拒绝字符串 `object_id`、空策略或非法超时。
- `FitGraspResult`：`FitGrasp.action` 结果的 ROS-free 类比（成功标志、帧/时间戳、抓姿位置/四元数、`required_width_m`、`score`、候选计数、可选预抓姿、来源）。
- `grasp_candidates_from_result()`：结果必须成功、来源非 Oracle/MuJoCo、帧与时间戳与点云一致、候选数 ≥1、宽度/得分有限、四元数为单位四元数；通过后产出相机帧 `GraspCandidatePose`。

新增 `scripts/tests/test_visual_grasp_fit_adapter.py`（7 例）：请求载荷不含仿真身份、结果转候选、失败/空结果/帧/时间戳/Oracle/四元数/`object_id` 拒绝，以及“点云→FitGrasp 载荷→结果→候选→场景约束规划请求”的端到端 ROS-free 贯通。

阶段 A ROS-free 相关回归最新为 `141 passed`；`py_compile` 与 `git diff --check` 通过。

仍未完成，阶段 A 与计划第 56 行条目继续未通过：未接真实 GraspNet 模型资产与 `FitGrasp` ROS action、未做运行时 TF/时间戳新鲜度与订阅图审计、未接 MoveIt action transport、评测真值仍只在执行后由独立通道关联。`ManipulationSkill.execute()` 保持对视觉后端 fail-closed。

## 15. 抓取/感知模型资产与许可证静态核查（2026-11-19）

对应执行计划第 6 节"明确实际抓取模型可用性"。本轮只读核查依赖清单、资产路径与许可证，不下载/恢复任何资产，不启动 ROS/仿真，不导入 torch/transformers。新增只读脚本 `scripts/audit_openflex_model_assets.py` 与测试 `scripts/tests/test_openflex_model_assets.py`（6 例，含"资产缺失即跳过"的真实环境集成用例）。

资产事实（本机 `/home/wgb/openflex_shop/openflex_models`，`.gitignore` 第 21 行忽略 `/openflex_models/`，未纳入 git）：

- 四个必需文件全部在位：`Qwen3.5-4B/config.json`、`sam2.1-hiera-small/config.json`、`graspnet-baseline/checkpoint-rs.tar`、`SHA256SUMS`；与 `openflex_grasp/.../backend_health.REQUIRED_MODEL_FILES` 一致。
- `SHA256SUMS` 共 27 条，逐文件 sha256 校验 27/27 通过（0 不匹配、0 缺失）。即本机资产与清单完整一致；此前第 8 节"未验证本机存在"的表述现更新为"存在且哈希一致"。
- 清单路径不可移植：条目使用另一台机器的绝对前缀 `/home/openflex/old/openflex_models/`（`path_portable=false`）；`backend_health.validate_model_root` 仅查存在性、不校验哈希，故哈希校验目前只有本审计脚本执行。
- 无 AnyGrasp SDK/权重残留（`anygrasp_assets_present=[]`）；仓库仅存 AnyGrasp 的迁移记录文档和文献 html，与第 1.2 节"不恢复 AnyGrasp"一致。

许可证（脚本内 `LICENSE_TABLE` 记录，供论文引用核对）：

- `Qwen3.5-4B`：Apache-2.0（目录内含 LICENSE，README 元数据 license: apache-2.0）。
- `sam2.1-hiera-small`：README 元数据 license: apache-2.0，但目录内未随附独立 LICENSE 文件（来源为 Meta segment-anything-2，Apache-2.0）。
- `graspnet-baseline`（代码与 checklist 权重）：SJTU "Academic or Non-Profit Organization Noncommercial Research Use Only" —— 非商业研究用途；论文化使用与再分发需遵守。
- ROS 包：`openflex_grasp`/`openflex_grasp_interfaces`/`openflex_grasp_supermarket_scene_adapter` 为 Apache-2.0；`openflex_grasp_moveit` 为 CC-BY-NC-SA-4.0（非商业）。

推理环境事实（只读探测，未运行模型）：本机 Python 3.10.12，`torch 2.12.0+cu130` 且 `cuda_available=True`；`transformers` **不可导入**（感知 worker 依赖未装）；`graspnet-baseline` 下无编译好的 `pointnet2`/`knn` CUDA `.so`。依赖清单 `requirements-graspnet.lock.txt`/`requirements-perception.lock.txt` 固定 `torch==2.7.1+cu126` 与 nvcc 12.6，与本机 2.12.0+cu130 不一致。即：**资产在位且哈希可信，但感知/GraspNet 推理运行时在本环境尚未就绪**，本任务不安装/不下载。

结论：资产可用性的"存在性 + 完整性 + 许可证"已确认，但"CUDA 扩展/推理运行时可用"未满足，因此本阶段仍不能宣称视觉抓取后端可运行；阶段 A 与计划第 56 行条目继续不勾选。

> 更新（2026-11-19）：经用户明确授权后，本机已完成 GraspNet 推理依赖校验与 CUDA 扩展重建，"推理运行时可用"结论见第 17 节；本节记录的"未就绪/不安装"是当轮事实。

## 16. 视觉抓姿规划链的证据分层接入（2026-11-19）

第 12–14 节把纯视觉抓姿规划链打通为不含仿真身份的数据链路，但该链尚未把结果写进第 10 节的"感知/评测分离"证据层。本轮新增 `openflex_roboos_bridge/visual_grasp_evidence.py`，把 `VisualGraspPlanRequest` 接入该 schema，仍不启动 ROS/仿真、不发运动。

- `planning_perception_evidence()`：把规划请求载荷包进 `PerceptionEvidence.record`（`boundary=visual_grasp_planning`、`perception_track_id`、`task_target`、`planning_frame`、`candidate_count`、`visual_grasp_plan`），并即时调用 `to_dict()` 触发 schema 校验；构造即失败，不延迟到写出。
- `planning_evaluation_evidence()`：默认生成 `mujoco_object_id=null`、`physical_verification=false` 的评测占位；仅当评测侧显式给出仿真身份才允许标 `physical_verification=true`。
- `planning_evidence_pair()`：返回 `perception`/`evaluation` 两条记录；任一非法（如载荷被注入非空 `object_id`）立即抛 `VisualGraspEvidenceError`。

新增 `scripts/tests/test_visual_grasp_evidence.py`（4 例）：感知/评测层分离、载荷注入仿真身份被拒、评测层缺身份不得标物理验证、缺 `VisualGraspPlanRequest`/帧引用被拒；并确认证据可 JSON 序列化。

阶段 A ROS-free 相关回归最新为 `151 passed`；`py_compile` 与 `git diff --check` 通过。

仍未完成，阶段 A 与计划第 56 行条目继续未通过：这是 ROS-free 证据契约，不代表已有在线运行批次；运行时 TF/时间戳新鲜度、节点/订阅图审计、MoveIt transport、GraspNet 推理运行时（见第 15 节）与执行后真值关联均未完成。`ManipulationSkill.execute()` 保持对视觉后端 fail-closed。

## 17. GraspNet 推理依赖与 CUDA 扩展就绪核查（2026-11-19）

经用户明确授权后，本轮在本机完成迁移 venv 的抓取/感知推理依赖校验与 CUDA 扩展重建。改动只落在仓库外的环境目录（`/home/wgb/.cuda/`）与已被 gitignore 的 `.venvs/`，不触碰任何跟踪源码或资产，不启动 ROS/仿真、不发运动。

### 17.1 迁移 venv 修复与运行时事实

- 迁移 venv `.venvs/openflex_graspnet`、`.venvs/openflex_perception` 的 `bin/*` 脚本 shebang 仍指向旧部署根 `/home/openflex/openflex_shop/...`，在本机不可执行。已用脚本把 56 个脚本（graspnet 32、perception 24）的 shebang 改指 `/home/wgb/openflex_shop/...`，其余字节不变；`pip --version` 现可正常工作。
- `.venvs/` 已被 `.gitignore` 忽略，不进入提交；`pyvenv.cfg` 保持 `home=/usr/bin`、`version=3.10.12`。
- 运行时事实：graspnet venv `torch 2.7.1+cu126`（`cuda_available=True`，设备算力 `(8,9)`）、`numpy 1.26.4`、`scipy 1.15.3`、`open3d 0.19.0`；perception venv `torch 2.7.1+cu126`、`transformers 5.15.0`。

### 17.2 本机 CUDA 12.6 工具链与扩展重建

- 系统无 nvcc/CUDA；`nvidia-cuda-nvcc-cu12` pip wheel 不含 `nvcc`。本轮从 NVIDIA 官方 apt 仓库本地解包 `cuda-nvcc-12-6`/`cuda-nvvm-12-6`/`cuda-cudart-dev-12-6`/`cuda-cudart-12-6`/`cuda-cccl-12-6` 到仓库外 `/home/wgb/.cuda/cuda-12.6-local/usr/local/cuda-12.6`（`CUDA_HOME`），合并 pip 头文件并软链 `libcudart.so`；`nvcc --version` = 12.6.85，最小 CUDA 程序 `-arch=sm_86` 编译+运行通过。
- 按 `COMPATIBILITY_MATRIX_CN.md` 要求在目标环境重编译（禁止复制 `.so`）：`TORCH_CUDA_ARCH_LIST="8.6;8.9"`、`pip wheel . --no-build-isolation --no-deps` 重建 `pointnet2` 与 `knn_pytorch`，卸载旧 sm_86 egg（备份到 `/home/wgb/.cuda/backup_eggs/`）后装入新 wheel。新 `.so` 位于 venv `site-packages`，引用本机 `/home/wgb/.cuda/...`，确认是本机产物。

### 17.3 可复现校验脚本与结果

- 新增只读脚本 `scripts/audit_openflex_graspnet_runtime.py`（+ `scripts/tests/test_openflex_graspnet_runtime.py`，10 例）：用系统 Python 通过 subprocess 调用 venv 解释器做探针，绝不在系统解释器里 import torch；venv 缺失即 `skipped`，探针内强制 `import torch` 先于扩展。
- 检查覆盖：venv `bin` shebang 无残留外部根；`pointnet2._ext` + `knn_pytorch` 加载并在本机 GPU 上跑通 fps/gather/ball_query/group_points/cylinder_query/three_nn/three_interpolate/knn；`GraspNetBackend` 加载 `checkpoint-rs.tar` 并在仓库自带 `doc/example_data` 上推理；perception venv 导入 torch/transformers。
- 实跑结果：`cuda_ops` 全 PASS；`checkpoint_inference` 用 513,688 点得 `(326,17)` 全有限，score 0.0144..1.3318（与迁移记录 P4-09 一致）；`perception_import` PASS；`overall_ok=true`。脚本不写文件、不起 ROS/仿真、不发运动。

### 17.4 与阶段 A 门槛的关系

- 计划第 6 节"明确实际抓取模型可用性"的**推理运行时可用性**本轮已满足：资产哈希/许可（第 15 节）+ CUDA 扩展重建 + checkpoint 推理 PASS + 感知 venv 可导入。环境产物（`.venvs/`、`/home/wgb/.cuda/`、`openflex_models/`）均在仓库外或已 gitignore，本轮提交只含脚本、测试与本文档。
- 阶段 A **仍未通过**：计划书阶段 A 的另一条门槛仍是隔离域 83 下的只读运行时审计（节点/话题/TF 新鲜度/订阅图），本轮未启动 ROS/仿真、未做该审计、未发运动。视觉抓姿链的在线 transport（`FitGrasp` ROS action、MoveIt transport）与执行后真值关联也仍未接。

## 18. 隔离域 83 只读运行时审计（2026-11-19）

经用户授权，本轮首次实际启动 ROS 2（Humble，`ROS_DOMAIN_ID=83`）做只观察在线审计：只运行仓库既有 `scripts/run_openflex_readonly_sim.sh`（仅 MuJoCo 桥节点，无 mission/Nav2/MoveIt/Oracle/自动客户端），不发任何运动指令，审计后立即关停并确认图为空。环境使用仓库既有 `openflex_ws/install_v2`。

### 18.1 观测到的运行时图

- 节点（启动后）：`/openflex_thesis_mujoco_bridge`、`/mujoco_control_mode_receiver`。无 Oracle、AnyGrasp gateway、MoveIt、Nav2 或 mission 节点/进程（`ps` 复核一致）。
- 真值/运动入口被切断：`/thesis/object_memory` 话题在图中不存在；桥节点改为订阅 `/openflex_readonly_disabled/object_memory`，其发布者数为 0。`cmd_vel`、`place_control` 同样重映射到 `openflex_readonly_disabled/*`（发布者 0）；`reset_nominal`/`randomize`/`drop_object` 服务重映射为 `openflex_readonly_disabled/*`。
- 相机与 TF：`/thesis_sim/head/color/image_raw` 约 4 Hz；`/tf` 含 `map→odom→base_link` 及 `map→thesis_head_color_optical_frame`（平移 `[0.253, 0, 1.312]`，四元数 `[-0.5, 0.5, -0.5, 0.5]`），与第 13 节“头部相机在 `map` 的位姿是运行时读数”一致。
- 安全审计：桥节点在约 30 s（约 15005 次采样）内持续输出 `MUJOCO_SAFETY_AUDIT ... "violation": false`。
- 关停后复核：域 83 节点列表与话题列表（除 `parameter_events`/`rosout`）均为空，无残留仿真进程。

### 18.2 新发现并已修复：只读 profile 的运动 action 重映射在 Humble 下失效

- 首次捕获发现：`-r /right_joint_trajectory_controller/follow_joint_trajectory:=/openflex_readonly_disabled/right_arm` 等规则未生效——隐藏 `_action/*` 话题仍是 `/right_joint_trajectory_controller/follow_joint_trajectory/_action/status` 等规范名。用隔离最小 rclpy `ActionServer` 实验复现：`-r probe_action:=remapped_action` 后 `ros2 action list` 仍显示 `/probe_action`。原因是 ROS 2 中 action 的图名是隐藏的 `<action>/_action/{feedback,status,send_goal,cancel_goal,get_result}` 话题/服务，精确名重映射规则不匹配 action 名本身。
- 影响：只读 profile 下臂/升降/夹爪 action 仍以规范名对外暴露，"禁用"只由“不启动客户端”保证，而非由重映射强制。
- 修复（`scripts/run_openflex_readonly_sim.sh`）：把每个待禁用 action 展开为其 5 个 `_action/*` 隐藏名再重映射（enabled 路径为 identity 时跳过）。隔离实验确认重映射隐藏名可真正改名。修复后复跑只读仿真：5 个运动 action 变为 `/openflex_readonly_disabled/{lift,right_arm,right_gripper,left_arm,left_gripper}`，规范名 action 不存在；其余图事实不变。

### 18.3 结论与仍未覆盖的部分

- 已核对：纯只读桥 profile 可启动；Oracle 不在进程/订阅图中；真值/运动通道在图上无发布者；头部相机与 `map→head` TF 在线可用；运动 action 现已真正改名隔离。计划阶段 A"只读运行时审计（节点/话题/输入来源/相机帧）"条目录入证据。
- 仍未覆盖（阶段 A 不能因此标为通过）：本轮未启动视觉抓姿 Skill 链、`FitGrasp` ROS action、MoveIt transport 与评测真值关联，故"将现有视觉点云抓姿链适配到 MuJoCo 相机/场景坐标/TF/仿真 MoveIt/评测接口"条目仍未完成；桥节点发布的 `/thesis/object_observation` 是仿真真值派生观测（noise=0，confidence=0.99），只作为仿真观测口，不是物理感知证据。

## 19. 视觉抓姿链接入本任务 MuJoCo 相机与仿真 MoveIt 规划（只规划，2026-11-20）

第 11–16 节把视觉抓姿链闭合为 ROS-free 契约，第 18 节确认了只读运行时可启动。本轮把该链真正接到本任务的在线接口：MuJoCo 头部相机、`map`→头部光学的实测 TF、货架静态碰撞场景、仿真 MoveIt 规划服务与感知/评测证据层。全部只规划，不执行运动。

### 19.1 新增传输适配与只读探针

- 新增 ROS-free `openflex_roboos_bridge/visual_grasp_moveit.py`：把 `VisualGraspPlanRequest` 转成 MoveIt 规划接口所需的两类载荷——(1) 规划帧下的世界碰撞体（独立目标保守体积 + 货架障碍盒）；(2) 每个视觉候选一个“实测关节位置”机器人状态。模块把 `plan_only` 固定为真、`trajectory_execution` 固定为假，并拒绝 `allow_trajectory_execution`/`moveit_manage_controllers` 为真的 MoveIt 参数集；不读 `ObjectMemory`、不自调 MoveIt、不发运动。
- 新增只读探针 `scripts/probe_openflex_visual_grasp_moveit.py`（需 `ROS_DOMAIN_ID=83`）：读实时头部相机信息/深度、`/joint_states`、`/swerve_drive_controller/odom` 与 `map→thesis_head_color_optical_frame` TF；把深度反投影为目标点云并走第 12–16 节 ROS-free 链；再经 `/apply_planning_scene` 应用视觉碰撞场景、`/get_planning_scene` 回读、`/check_state_validity` 检查实测起始状态；最后写 `planning_evidence_pair()` 的感知/评测两份记录。探针不调用 `/execute_kinematic_path`、不发控制器目标、不授权抓取。
- 新增 `scripts/tests/test_visual_grasp_moveit.py`（9 例）：碰撞体中心/尺寸换算、目标与货架盒 ID、候选状态与实测关节一致、任意载荷不含 `object_id`/`mujoco`/`oracle`、plan-only 参数守卫（拒绝允许执行）、非单位四元数与跨帧拒绝。

### 19.2 在线只读运行证据（隔离域 83，两次复现）

- 组合栈：仓库既有 `scripts/run_openflex_readonly_sim.sh`（MuJoCo 桥，真值/运动通道重映射为 `openflex_readonly_disabled/*`）+ `scripts/run_openflex_manipulation_preflight.sh`（`move_group` 以 `allow_trajectory_execution:=false`、`moveit_manage_controllers:=false` 只规划；另含 `anygrasp_gateway`、`moveit_evaluator`、`tc_wam_server`、`robot_state_publisher`）。
- 进程/图事实：无 oracle 节点；`/thesis/object_memory` 话题不存在（仅有 `/openflex_readonly_disabled/object_memory`，发布者 0、订阅者 1）；`/thesis/anygrasp/request` 发布者 1（`anygrasp_gateway`）、订阅者 0。另观察到图中存在两个同名 `/move_group` 节点（MoveIt 自身），记录备查。
- 探针结果（两次一致）：对 320×240、`16UC1`(mm)、`fx≈171.4` 的实时头部深度反投影并按货架层窗口筛选得到 13687 个目标点，目标保守体积中心落在 `map` 约 `(1.169, 0.002, 0.891)`；经 `/apply_planning_scene` 应用 1 个目标体 + 6 个货架体共 7 个碰撞体，`/get_planning_scene` 回读 7 个 ID 全部匹配；`/check_state_validity` 对实测起始状态返回 `valid=true`、接触数 0；写出感知/评测证据对；`trajectory_execution=false`、`robot_motion_executed=false`、`object_memory_used=false`。
- 关停后域 83 图（除 `parameter_events`/`rosout`）为空，无残留仿真进程。

### 19.3 结论与仍未覆盖的部分

- 结论：计划阶段 A“将现有视觉点云抓姿链适配到 MuJoCo 相机、场景坐标/TF、仿真 MoveIt 规划和评测接口”条目已有在线只读证据；阶段 A 的门槛（在线输入无真值泄漏、纯视觉 profile 可启动、Oracle 不在进程/订阅图中）在在线运行层面得到支持。
- 仍未覆盖（属阶段 B/D，不在本轮范围）：尚未有分割/GraspNet 感知前端（本轮用深度窗口 + 由观测质心构造的夹具候选位姿代替，非训练模型输出）；候选末端状态尚未经 IK 校验；未做连续路径与附着物间隙规划；未执行任何轨迹。目标体积因窗口包含货架层板而偏保守（y 向约 1.35 m）。`ManipulationSkill.execute()` 仍对视觉后端 fail-closed，且未启动。

## 20. 阶段 B：单视点 RGB-D 红色商品搜索（2026-11-20）

阶段 B 的目标是把一帧实拍（仿真）头部 RGB-D 变成“可抓取或具名拒绝”的视觉目标，并证明五类条件都有可复现证据、搜索授权不读槽位坐标。图像派生候选与 fail-closed 解析原本已在 `target_search_contract.py`；本轮补齐整帧无槽位授权、`TargetObservation` 输出、深度有效率与随机位置回归，并在隔离域 83 跑通在线审计。

### 20.1 契约层新增

- `depth_valid_fraction(depth_mm)`：帧内可用深度返回占比，写入 `FrameAnalysis.model_output`，用于“深度有效率”判定。
- `observation_from_resolution(...)` + `TargetSearchError`：只有 `authorized`（唯一可见、有深度、有 `map` 位姿、具视觉 track id）的解析才能变成 `TargetObservation`；其余原因（`ambiguous_candidates`/`wrong_class`/`target_occluded`/`empty_slot`/`target_absent`/`below_confidence`）一律抛错。观测只带视觉 `perception_track_id`，不带仿真身份，并显式记录 `slot_coordinates_used`/`mujoco_object_id_used=false`。
- 收紧颜色门限：新增 `DEFAULT_MIN_SATURATION=0.5`。原先货架暗部（RGB 均值约 (85,106,144)、饱和比约 0.47）被误判为“蓝色物体”，整帧模式下会让移除目标后报 `wrong_class`；收紧后该面不再成为候选，与模块“中性/暗面不参与候选”的设计一致（真实红色物体饱和比约 0.83，安全通过）。
- 新增 `scripts/tests/test_openflex_search_observation.py`（11 例）：深度有效率、授权观测、五类拒绝都不产出观测、无效深度不授权、以及 24 次随机位置回归（图像内随机位置、随机深度，断言定位误差 < 3 px 且搜索不使用槽位先验）。

### 20.2 在线只读审计（隔离域 83）

- `scripts/audit_openflex_target_search.py` 改为双模式，并在真实头部帧上运行：
  - **整帧授权模式（`full_frame_search`）**：完全不提供注视先验，只按图像候选授权。覆盖 `full_visible`（授权）、`full_wrong_class`（`wrong_class`）、`full_ambiguous`（`ambiguous_candidates`）、`full_absent`（`target_absent`）。
  - **区域锚定诊断模式（`region_anchored_diagnostics`）**：遮挡与空位在单帧里必须有一个“注视点”才能与“本来就没有”区分开，故由调用方给出锚点；本轮锚点**取自图像本身**（可见候选的质心/深度，`diagnostic_anchor_source=image_derived_visible_candidate_not_registered_slot`），绝不读登记槽位，且该模式从不授权。覆盖 `anchored_visible`/`anchored_occluded`/`anchored_empty`。
- 采集记录（`capture.json`）：RGB/深度 SHA-256、深度有效率、宽高、内参 K、相机在 `map` 的位姿、锚点候选 id/像素/深度、`oracle_used_for_selection=false`，以及可选的 oracle 交叉核对（本轮快照端点不可用，记为 unavailable）。
- 本轮结果：7 个用例全部符合预期（`passed: true`）；授权用例产出 `TargetObservation`（`track_...`、`task_target`、`depth_valid_fraction=1.0`、`position_map_xyz≈(1.085, 0.003, 0.840)`，与仿真物体名义位姿一致但由图像反投影得到）。`authorization_reads_slot_coordinates=false` 写入报告。全程无运动。

### 20.3 结论与仍未覆盖

- 结论：计划阶段 B 条目与门槛（可见/遮挡/空位/错类/歧义五类可复现证据、授权不读槽位坐标）在本轮在线只读审计与 ROS-free 回归中得到支持。
- 仍未覆盖：没有跨帧持久 tracker（`perception_track_id` 是帧内 token）；`yaw` 仍是未观测默认值，不是物体朝向；遮挡/空位依赖调用方锚点，纯整帧模式只能给出 `target_absent`；“随机槽位”回归目前是图像内随机位置（只读 profile 下 `/thesis_sim/randomize` 被禁用，未做场景级随机化）；只有单一“单红”场景，未覆盖多货架/多实例。以上属阶段 C 及以后。

## 21. 阶段 C：已知地图多视点主动搜索（2026-11-20）

阶段 C 的目标是在已知货架地图上，仅由货架几何派生合法观察位，用可取消状态机把单视点搜索串成多视点搜索，并保证停稳、视野覆盖、过期帧与终止条件都 fail-closed。本轮全部为 ROS-free 离线实现与可复现审计；没有启动 ROS/仿真，也没有发出运动。

### 21.1 新增契约（ROS-free）

- `openflex_roboos_bridge/shelf_viewpoints.py`：`Viewpoint`、`shelf_front_geometry(obstacles)→(front_x,y_min,y_max)`、`visible_span_at(standoff,fov)`（含 `0<fov<π` 与正 standoff 校验）与 `generate_shelf_viewpoints(...)`。站位数量是覆盖 `[y_min,y_max]` 的最小值、步长上限为相机可见跨度；生成后断言覆盖连续、且站位不侵入货架 clearance 体积。输入只有静态 `Aabb` 障碍，**不接收任何目标槽位或 `ObjectMemory` 字段**。
- `openflex_roboos_bridge/active_search.py`：`ActiveSearch` 状态机 + `SearchDecision`。终态为 `found/not_found/ambiguous/stale_frame/invalid_depth/not_settled/cancelled/timeout`，只有 `found` 授权下游。`submit()` 的判定顺序为：视点匹配 → 记历史 → **停稳**（`settled=False`→`not_settled`）→ **过期帧**（age>阈值→`stale_frame`）→ **深度有效率**（低于阈值→`invalid_depth`）→ **截止时间**（→`timeout`）→ 授权（`authorized`→`found`）→ 歧义（`ambiguous_candidates`→`ambiguous`）→ 视点用尽（→`not_found`），否则推进下一视点。`__post_init__` 增加**视野覆盖不变量**：若给定视点窗口之间存在横向盲区则拒绝构造（`ActiveSearchError`）。
- 输入 `resolution` 是 `target_search_contract.SearchResolution` 同形对象（duck-typed：`outcome/reason/selection_reason/selected_perception_track_id`），因此状态机不耦合图像实现。

### 21.2 离线回归

- `scripts/tests/test_openflex_active_search.py`（16 例）：仅由几何生成视点、可见跨度与 FOV 一致、拒退化输入/货架内站位、唯一可见目标授权、逐视点扫描后安全 `not_found`、歧义立即停、过期帧/无效深度 fail-closed、取消与截止终态（过期帧优先于截止）、错误视点被拒、停稳失败 fail-closed、视点盲区被拒、决策可序列化、随机槽位 120 次重复（全部命中且**不改变视点计划**）。
- `scripts/tests/test_openflex_active_search_audit.py`（5 例）：审计脚本严格离线、四元数为单位、视点仅来自几何且窗口连续、合成帧经真实契约得到授权/歧义/错类、扫描确实跨多个视点。

### 21.3 离线可复现审计（`scripts/audit_openflex_active_search.py`）

- 仅从真实 `sim_shelf_scene.yaml` 障碍生成 4 个视点（standoff 0.75、步长 0.30、H_FOV≈86°、clearance 0.05），再为每个视点用真实头部内参（320×240、fx≈171.38）与"相机 +z 沿 map +x"位姿合成帧，帧经**真实** `analyze_frame`+`resolve_search_target` 得到授权/拒绝，再喂给状态机。
- 13 个场景全部符合预期（`passed: true`）：
  - 隐藏横向位置 ±0.6/±0.2/0/0.3/0.6 均在首个能覆盖的视点授权（`found`），其中 `+0.60` 在 `shelf_view_00` 判 `target_absent`、到 `shelf_view_01` 才授权——证明搜索确实逐视点推进。
  - 货架外（y=1.5）在 4 个视点全 `target_absent` → `not_found`；两个红目标 → `ambiguous`；只有错类 → `not_found`。
  - 过期帧 → `stale_frame`；无效深度 → `invalid_depth`；未停稳 → `not_settled`；截止超时 → `timeout`；取消 → `cancelled`。
- 报告显式写入 `robot_motion_executed=false`、`ros_started=false`、`viewpoint_source=static_shelf_geometry_only`、`authorization_reads_slot_coordinates=false`、`physical_verification=false`。

### 21.4 结论与仍未覆盖

- 结论：计划阶段 C 条目（几何派生观察位、可取消状态机、停稳/覆盖/过期帧/终止条件、随机槽位重复测试与安全失败）在本轮 ROS-free 回归与离线可复现审计中得到支持。离线套件本轮新增后为 `426 passed`（新增前为 `405 passed`）（另有 9 例因本机缺 `mcp` 等可选依赖在收集期报错，属既有环境缺口，与本任务无关）。
- 仍未覆盖（如实记录）：无跨帧持久 tracker，`perception_track_id` 仍是帧内 token；`yaw` 仍是未观测默认值；观察位只由货架几何派生，未接入实时 MoveIt 碰撞与导航；"随机槽位"目前是合成帧内隐藏位置，不是场景级随机化（只读 profile 下 `/thesis_sim/randomize` 被禁用）；只有单一货架、单一"单红"语义，未覆盖多货架/多实例/遮挡；未做隔离域 83 在线多视点运行批次。阶段 C2（未知地图建图与探索）不得开始。

## 22. 阶段 C2 前置能力盘点：建图/定位/导航（静态，2026-11-20）

阶段 C2 要求"用 RGB-D/激光建立地图并记录地图版本、定位质量"，再用 frontier/信息增益自主选点。开始写代码前先只读盘点仿真栈到底提供了什么。本轮纯静态源码/配置检查，**未启动 ROS/仿真**。

### 22.1 结论速览

- **没有激光、没有地图、没有点云话题**：全仓库（`openflex_thesis` 各级 `*.py/*.yaml/*.xml` 与 `scripts/`）无 `LaserScan`、`/map`、`OccupancyGrid` 发布者，也没有深度转点云的节点。在线几何只有头部（以及双手）RGB-D 相机话题。
- **定位是"构造真值"、不是估计器**：`bridge_node.py` 把 `map→odom` 作为近似静态变换广播（只带 `base_link_height≈0.17` 的 z），`odom→base_link` 直接取仿真里 `base_x/base_y/base_yaw` 的真值，`map→thesis_head_color_optical_frame` 也由真值直接广播；`/swerve_drive_controller/odom` 同样是真值里程计。⇒ 仿真里**没有漂移、没有协方差、没有定位估计**，"定位质量"无法作为真实估计器输出被测量。
- **导航是预设站点、不是探索**：`sim_navigation_node.py` 自述"collision-unaware navigation baseline; not Nav2"，只做比例控制；更高层 MCP 提供 `navigate_to_target(target_id=...)`，目标名是 `pickup_zone`/`delivery_zone` 这类**预设站点路线**——正是 C2 第 2 条"不得读取预设货架路线"要避免的东西。
- **中间件不启 Nav2/SLAM**：`thesis_system.launch.py` 明确注释"localization and Nav2 are intentionally external"；`run_openflex_readonly_sim.sh` 也声明"No Nav2"。不过系统侧 `/opt/ros/humble` **已安装** `nav2_*`、`slam_toolbox`、`amcl`、`octomap`、`pcl_*`、`tf2` 等，工具链可用但未接入本栈。
- **世界是一个开放地面**：上游 MJCF 只有一张 `floor` 平面（半边 2.4 m，约 4.8 m×4.8 m），加派生的货架（x≈1.24，y∈±0.65）与交付台（≈(-0.85,-0.80)）；**没有墙壁/房间**。底座是 3 自由度平面关节（`base_x/base_y/base_yaw`），由 `/thesis/cmd_vel_selected` 驱动。

### 22.2 对 C2 的含义（需要用户决策的点）

- 第 1 条"建图并记录地图版本/定位质量"：地图可以从头部深度（配合同步 TF）投影成占用栅格来建；但由于定位是真值，**"定位质量"只能是仿真真值衍生的量**，除非给里程计注入噪声/漂移并引入真正的定位估计器（AMCL/slam_toolbox 或小型 EKF）。这是一个必须先定的范围选择：
  - 方案 (a)：接受真值定位，L2 结论如实标注为"地图未知、但定位为仿真真值（无估计器）"；
  - 方案 (b)：给 `odom` 加噪并在本栈内跑定位估计器，使"定位质量"有真实含义（改动更大，需设计并复核 MoveIt/抓取链对 `odom` 的依赖）。
- 第 2 条"frontier/信息增益选点"：可实现且与仿真解耦，但**必须另起实现，不能复用 MCP 站点导航**。
- 第 3 条"定位丢失/地图不完整/未发现/超时"：可在契约与状态机里 fail-closed 实现；但"定位丢失"在真值定位下不会自然发生，需要方案 (b) 或仅在契约层模拟触发。
- 第 4 条"L1/L2 分开统计"：需要额外批次运行器，属在线阶段。

### 22.3 建议顺序

1. 先做与两方案解耦的 ROS-free 地基层：占用栅格/地图快照与定位质量契约 + frontier/信息增益选点 + fail-closed 探索状态机（合成都市栅格测试 + 离线可复现审计），不启动 ROS。
2. 方案 (a)/(b) 定下后，再做隔离域 83 的**只读**建图/探索审计（先从头部深度建占用栅格、验证 frontier 选点、不发运动）。
3. 通过后才考虑带运动的探索批次与 L1/L2 统计。

本轮未改变任何任务完成项状态；C2 条目继续不勾选。

## 23. 阶段 C2 地基层：占用建图 + frontier 探索契约（离线，2026-11-20）

按第 22 节的建议顺序，先做与定位方案解耦的 ROS-free 地基层。用户已确认采用**方案 (a)：接受仿真真值定位**，故 L2 结论须如实标注为"地图未知、定位为仿真真值（无估计器）"。本轮无 ROS/仿真、无运动。

### 23.1 新增契约（ROS-free）

- `openflex_roboos_bridge/mapping_contract.py`：
  - `LocalizationQuality`（`converged`/`source`/`position_rmse_m`/`yaw_rmse_rad`/`stamp_sec`/`covariance_trace`，构造即校验）与 `ground_truth_localization()`（`source=simulation_ground_truth_not_an_estimator`，误差 0）；`is_usable(max_position_rmse_m, max_yaw_rmse_rad)`。
  - `MapSnapshot`（帧、分辨率、原点、宽高、占用元组、`map_version`、定位质量、时间戳）与 `OccupancyGridBuilder`：`integrate_ray` 沿射线标空闲、命中标占用并单调递增版本；`integrate_points_2d`；`integrate_depth_frame` 用 `target_search_contract.camera_to_map` 把深度反投影为地图点后逐条射线积分。
- `openflex_roboos_bridge/exploration_contract.py`：
  - `find_frontier_clusters`（空闲↔未知的 frontier 聚类）+ `information_gain`（质心邻域未知格面积）+ `select_frontier`（按信息增益取最优、距离近者破平、可选 `max_reach_m`）。
  - `ExplorationSearch.plan(snapshot, robot_xy, now_sec, target_observed)` 状态机，终态 `target_found/target_not_found/map_incomplete/localization_lost/timeout/steps_exhausted/cancelled`，非终态 `next_position`。判定顺序：帧一致 → 定位质量（不可用→`localization_lost`）→ 目标观测（→`target_found`）→ 截止时间（→`timeout`）→ 步数预算（→`steps_exhausted`）→ 选 frontier：无 frontier 且覆盖率低于阈值→`map_incomplete`；无 frontier 且地图完整→`target_not_found`；否则给出 `next_position` 目标（含朝向、增益、`map_version`）。**下一位置只来自当前地图快照，不读任何预设站点/路线。**

### 23.2 离线回归与可复现审计

- `scripts/tests/test_openflex_mapping_contract.py`（8 例）与 `scripts/tests/test_openflex_exploration_contract.py`（9 例）：射线/深度积分、版本、覆盖、快照校验、frontier 聚类与信息增益、距离破平、reach 排除、定位质量门、`map_incomplete` 与 `target_not_found` 区分、超时/步数/取消终态、帧不匹配与复用拒绝、确定性。
- `scripts/audit_openflex_exploration.py`（+ `test_openflex_exploration_audit.py` 6 例）：合成真值栅格世界 + 带遮挡的射线传感器模型（经 `mapping_contract`），由 `ExplorationSearch` 逐视点驱动。7 个场景全部符合预期（`passed: true`）：
  - `room_target_absent`：4 步扫完房间（覆盖率 0.70→0.95→0.99→1.00）→ `target_not_found`；
  - `room_target_present`：3 步在 (7,3) 观测到目标格 → `target_found`（覆盖率 0.97）；
  - `sealed_pocket_map_incomplete` → `map_incomplete`；`localization_lost`、`deadline_timeout`、`steps_exhausted`、`cancelled` 各归其位。
  - 报告显式写入 `robot_motion_executed=false`、`ros_started=false`、`preset_route_used=false`、`next_position_source=current_map_frontier_information_gain_only`、`localization_source=simulation_ground_truth_not_an_estimator`。
- 全套离线回归本轮为 `449 passed`（新增 23 例；同一批 9 例因本机缺 `mcp` 等可选依赖在收集期报错，属既有环境缺口）。

### 23.3 结论与仍未覆盖

- 计划阶段 C2 第 2、3 条（frontier/信息增益自主选点、不读预设路线；定位丢失/地图不完整/未发现/超时 fail-closed）在本轮 ROS-free 回归与离线可复现审计中得到支持，条目勾选。
- 仍未覆盖（C2 不通过）：第 1 条"用 RGB-D/激光**建立**地图并记录地图版本/定位质量"尚未接真实传感器——目前建图只在合成栅格与深度反投影契约层验证，未在隔离域 83 从实时头部深度建占用栅格；第 4 条 L1/L2 分开统计需要在线批次运行器。定位真实性采方案 (a)：真值定位、无估计器，L2 结论必须如实标注。下一步是隔离域 83 的**只读**建图/探索审计（从实时头部深度积占用栅格、验证 frontier 选点，不发运动），通过后再考虑带运动的探索批次与 L1/L2 统计。

## 24. 阶段 C2 只读在线建图与选点审计（隔离域 83，2026-11-20）

在合成栅格审计（第 23 节）之后，做真正接实时传感器的只读验证：启动仓库既有 `scripts/run_openflex_readonly_sim.sh`（域 83，真值/运动通道重映射到 `openflex_readonly_disabled/*`），只订阅、只建图、只选点，**节点不发布任何话题、不发运动**。

### 24.1 做法

- 新脚本 `scripts/audit_openflex_exploration_live.py`：订阅头部 `/thesis_sim/head/color|aligned_depth_to_color|color/camera_info` 与 TF，取一帧头部深度，用 `mapping_contract.OccupancyGridBuilder.integrate_depth_frame` 反投影积分成 2-D 占用栅格（0.05 m、覆盖 4.8 m 见方的地面、`map_version` 记录积分射线数），再以仿真真值 TF 构造 `LocalizationQuality`（`simulation_ground_truth_not_an_estimator`）生成 `MapSnapshot`，交给 `exploration_contract.ExplorationSearch.plan` 选出下一观察位。并发落 `head_color.png`/`head_depth.png` 和 `exploration_live.json`。
- 采样帧确认是真实头部视图：货架三层横板 + 下层红色商品（见 `head_color.png`）。

### 24.2 结果

- `decision.outcome = next_position`，目标 `(0.62, 0.00)`，1 个 frontier 簇（137 格、增益 1.878，位于货架前沿的已知/未知边界）；栅格 269 个占用格、`coverage_fraction≈0.051`、`map_version=8129`（积分射线数）。
- **占用格包围盒与货架几何一致**：x∈[1.00,1.45]、y∈[-0.65,0.65]（第 13 节货架 front_x=0.99、back 1.49、y=±0.65）。
- 报告显式写入 `node_publishes=[]`、`robot_motion_executed=false`、`preset_route_used=false`、`next_position_source=current_map_frontier_information_gain_only`、`localization_source=simulation_ground_truth_not_an_estimator`。仿真运行期间 `MUJOCO_SAFETY_AUDIT` 无违规；审计后按 `pkill -INT` 关停。

### 24.3 在线暴露并修复的问题

- 首轮直接把整帧深度投影到 2-D 栅格时，**俯视相机把地面也标成障碍**：占用格包围盒一度扩到 x≤2.3、y=±1.95。修复：给 `integrate_depth_frame` 增加地图帧 z 高度裁剪（`min_height_m`/`max_height_m`，默认 `0.0`/不裁剪），在线取 `min_height_m=0.30` 后包围盒收敛到货架本体。该裁剪是 2-D 占用投影的标准地面过滤，已补单元测试（`test_depth_frame_height_clip_filters_floor_points`）。

### 24.4 结论与仍未覆盖

- 计划阶段 C2 第 1 条"用 RGB-D/激光建立地图并记录地图版本、定位质量"在本轮只读在线审计中得到支持（从实时头部深度建立占用地图、记录 `map_version` 与定位质量），条目勾选。
- 仍未覆盖：本轮只是**单帧快照**建图，没有多帧融合/SLAM 回路，也没有在移动中连续建图与避障；定位仍是仿真真值（方案 (a)，无估计器），L2 结论必须如此标注；第 4 条"L1/L2 分开统计"需要在线批次运行器，仍未做。故阶段 C2 整体不判通过。

## 25. 阶段 C2 第 4 条：L1/L2 分开统计契约（离线，2026-11-20）

计划要求"分别统计 L1 与 L2，禁止合并成功率"。本轮新增 ROS-free 统计契约与批次运行器，并强调：**任何合并 L1/L2（或合并纯视觉/Oracle）的请求都会被显式拒绝**。无 ROS、无运动。

### 25.1 新增契约（`openflex_roboos_bridge/trial_statistics.py`）

- `TrialRecord`（`trial_id`/`layer`∈{L1,L2}/`evidence_source`∈{pure_vision,oracle_control}/`condition`/`success`/`failure_stage`/`duration_sec`/`localization_error_m`/`safety_stop`）：构造即校验——**成功不得带失败阶段，失败必须具名归因阶段**（`perception/localization/mapping/exploration/grasp/navigation/placement/harness`）。
- `slice_metrics(records, layer=, evidence_source=)` → `Metrics`（`trials/successes/failures/success_rate/failure_rate/safety_stop_rate/mean_duration/mean_localization_error/attribution/conditions`），**失败计入分母**，归因计数和等于失败数。
- `layer_report(records)`：按 layer、再按 evidence_source 分栏输出，**只输出存在的分栏，从不跨层合并**。
- `combine_layers(...)`/`combine_evidence_sources(...)`：永远抛 `TrialStatisticsError`——这是"禁止合并"的可执行表达。
- `run_batch(specs, execute)`：按序运行；`execute` 抛异常或返回身份不符的记录时，保留该 spec 的身份并记为 `harness` 失败——**没有试验会被丢弃**。

### 25.2 离线回归与可复现审计

- `scripts/tests/test_openflex_trial_statistics.py`（6 例）：记录校验、失败入分母与归因、空分栏拒绝、L1/L2 与来源分栏且合并被拒、`run_batch` 计入 harness 错误并保身份、报告确定性。
- `scripts/audit_openflex_experiment_stats.py`（+4 例）：确定性合成批次（种子 20261120，8 条件×2 层×8 次 + 2 次注入 harness 异常）。
  - 结果：共 130 次试验；**L1 成功率 0.769**（65 次，归因 exploration 1/grasp 6/harness 1/perception 7），**L2 成功率 0.477**（65 次，exploration 3/grasp 8/harness 1/perception 22）；两层分栏、`combined_rate=null`，7 项检查全为真。
- 全套离线回归本轮为 `460 passed`（新增 10 例；同一批 9 例因本机缺 `mcp` 等可选依赖在收集期报错，属既有环境缺口）。

### 25.3 结论与仍未覆盖

- 计划阶段 C2 第 4 条的**统计能力**（L1/L2 分栏、禁止合并、失败入分母、按阶段归因、harness 计入）在本轮契约与合成批次审计中得到支持，条目勾选；支持 Oracle 对照分栏但尚无 oracle 试验。
- 仍未覆盖：本轮数字来自**合成批次**（种子驱动的确定性生成器），不是物理或在线结果；真实 L1/L2 数字需要在线批次（属阶段 F）。因此阶段 C2 作为**整阶段仍不判通过**：L2 尚未做带运动、多帧融合的调查批次，L2 结论未成立。

## 26. 补充核查：仓库内确有 MID-360 LiDAR + 完整 SLAM 栈（2026-11-20）

第 22 节的结论"无激光/无 SLAM"只针对 `openflex_thesis` 数字实验（仿真）工作区；经用户提示后复查发现，**同一个仓库**里带有实机底盘的完整建图/定位/导航栈。以下为静态核查（未启动任何节点、未接硬件）。

### 26.1 已有资产

- `openflex_ws/src/openflex_chassis/hardware_sensor_layer/livox_ros_driver2`：Livox MID-360 驱动（ROS1/ROS2 双版），发布 `/livox/lidar`（`livox_interfaces2/CustomMsg`）与 `/livox/imu`。
- `openflex_ws/src/openflex_chassis/mapping_localization_layer/`：
  - `fastlio2`（LiDAR-inertial odometry，`lio_node`，输入 `/livox/imu`+`/livox/lidar`，`body_frame=base_link`、`world_frame=odom`，发布 `odom→base_link` 及建图模式 `map→odom`）；
  - `pgo`（关键帧 + ScanContext + NDT/ICP + GTSAM iSAM2 回环优化）；
  - `hba`（分层光束法平差，离线/服务触发地图精修）；
  - `icp_registration`（PCD 地图 NDT/ICP/ScanContext 重定位，发布平滑 `map→odom` 校正）；
  - `fast_livo`（雷达-惯性-视觉，标注"暂时未使用"）。
- `openflex_ws/src/openflex_chassis/navigation_layer/`：`swerve_navigation`（Nav2 启动/行为树）、`nmpc_controller`（acados 舵轮 NMPC）、`pointcloud_to_laserscan`（3D→2D 供 costmap）。
- **真实定位质量信号**：`icp_registration/include/icp_registration/registration_quality.hpp` 的 `RegistrationQuality`（`inlier_ratio`、`inlier_rmse`、`all_mse`、`p50/p90_distance`）与 `low_support_guard.hpp` 的 `LowSupportInput`（`solver_converged`/`localization_healthy`/`wheel_recent`/`lio_recent`/`lio_yaw_jump_detected`/`lio_wheel_divergence_delta`/低支撑时长/`inlier_*`）。这正是计划"记录定位质量"想要的真实量。
- 入口：`mapping.launch.py`（robot_state_publisher + ros2_control + livox 驱动 + FAST-LIVO2 + PGO + 可选 D435/GPS）、`full_system.launch.py`；地图经 `/pgo/save_maps` 存到 `openflex_maps/3d/<map>`。
- 许可证：`mapping_localization_layer` 与 `navigation_layer` 均为 **CC BY-NC-SA 4.0（非商业）**，需按第 15 节口径记录。

### 26.2 为什么现在还不能直接用在数字实验里

- 该栈是**实机栈**，未编译进本任务使用的 `openflex_ws/install_v2`（无 `fastlio2`/`pgo`/`hba`/`icp_registration`/`swerve_navigation` 安装产物）。
- 输入依赖物理传感器：`/livox/lidar`(CustomMsg)+`/livox/imu`，来自以太网直连的 MID-360（`192.168.1.1xx`）。
- MuJoCo 模型**没有任何 `<sensor>`**（只有 `mid360_link`/`d435_link` 网格），仿真不发布雷达点云，也不发布底盘 IMU；因此仿真链路目前喂不出这套 SLAM。
- 全盘检索未发现可离线回放的 MID-360 rosbag（`*.db3`/`*.bag`）——若要离线回放需要用户提供 bag 路径。

### 26.3 可用性与推荐（研究结论）

- **实机**：可直接用（就是这套栈），能给出真实建图 + 真实定位质量（`RegistrationQuality`/低支撑守卫），正面满足 C2 第 1 条；但需要物理机器人+实机运行，超出当前计划 §1.2（不改造真实硬件/实机标定）与沙箱范围。
- **仿真**：不能直接用；需给 MuJoCo 加**仿真 3D 雷达 + IMU**，并按 `/livox/lidar`(CustomMsg 或 PointCloud2)+`/livox/imu` 重发布，再跑 `fastlio2`(经 PGO/ICP)。MID-360 为非重复扫描，忠实仿真工作量中等；这是一条能把 L2 做成"真雷达-惯性建图 + 真实定位质量"的路径。
- **离线回放**：若有实机 bag，用 `fastlio2`/`pgo` 回放即可得到真实地图与质量，成本最低——目前本机未见 bag。
- **立即可复用（无需硬件）**：把 `icp_registration` 的质量/守卫字段吸收进我们的 ROS-free `LocalizationQuality`（在当前真值字段旁扩展 `inlier_ratio`/`inlier_rmse`/`p50`/`p90`/`converged`/`health`/`yaw_jump`/`lio_wheel_divergence`），使 L2 层能承载真实信号，仿真侧仍如实标注为真值来源。

第 22 节结论据此修正为：**数字实验栈无激光/无 SLAM；但仓库自带实机 MID-360 + 完整 SLAM 栈可直接复用或桥接到仿真。** 此项不改变任何计划条目状态。

## 27. 阶段 C2 仿真 MID-360 桥接（MuJoCo 射线雷达 + IMU，2026-11-20）

用户选定"方案 2：在 MuJoCo 中仿真 3D 雷达 + IMU，按 `/livox/lidar`+`/livox/imu` 重发布，再跑 `fastlio2`"，并明确 **全部在仿真中完成、不涉及真机**。本节记录本轮落地与只读在线验证；全部在隔离域 83 的只读 profile 中进行，未发运动、未接真机。

### 27.1 新增/改动

- 新增 ROS-free `openflex_thesis_mujoco/lidar_sim.py`：`lidar_directions`（MID-360 纵向 -7°..+52° 的规则仰角/方位射线栅格）、`cast_points`（距离→传感器系点，含 min/max 距离与可选测距噪声）、`robot_geom_groups`（按 body 子树求几何分组）、`lidar_geomgroup_mask`（生成 `mj_multiRay` 几何分组掩码，机器人/环境分组重叠即 fail-loud 抛错）、`xyzw_from_wxyz`。
- 扩展 `camera_spec.py`：`Mid360LidarSpec`/`MID360_LIDAR`（`parent_body=mid360_link`、`frame=mid360_link`、`channels=8`、`azimuth_bins=240`、`min/max 0.5/20.0 m`、`provenance=simulation_raycast_not_physical`）。
- `bridge_node.py`：新增 `publish_lidar`（默认 False）等参数与 `_lidar_loop`/`_imu_loop`；用 `mujoco.mj_multiRay` 发 `sensor_msgs/PointCloud2` 到 `/livox/lidar`（frame `mid360_link`，字段 x/y/z/intensity，与 `lio_node` 的 `pc2ToPCL` 兼容），并广播 `map→mid360_link` TF；以相邻位姿差分发 `sensor_msgs/Imu` 到 `/livox/imu`（比力 + 角速度；`orientation_covariance[0]=-1` 声明姿态不可用）。
- `scripts/run_openflex_readonly_sim.sh`：新增可选 `OPENFLEX_ENABLE_SIM_LIDAR=1`（要求域 83），只透传雷达开关；运动端点仍重映射到 `/openflex_readonly_disabled/*`，与既有 opt-in 同口径。
- 新增 ROS-free 测试 `scripts/tests/test_openflex_sim_lidar.py`（14 例），含对真实生成模型的射线集成测试。全套离线回归 `474 passed`（9 例为既有 `mcp`/`jsonschema` 缺包环境缺口）。

### 27.2 发现并修复的两个缺陷（未提交版本从未真正跑过）

1. **自遮挡**：`mj_multiRay` 的 `bodyexclude` 只排除该 body **自身**的几何，不含其后代（已实测）。原实现按 `openflex_robot_yaw_root` 排除，结果全部 1920 条射线都在约 2 cm 处命中 mid360 自身网格（云整体自遮挡）。改用几何分组掩码：生成场景中机器人 69 个几何全在 group 1、环境（地面/货架/物体）11 个几何在 group 0；掩码 `[1,0,1,1,1,1]` 后 670 条射线得到真实环境回波、零机器人自命中。测试 `test_robot_bodyexclude_alone_would_self_occlude` 固化该对照。
2. **`np` 未定义**：新代码用了 `np.`，但 `bridge_node.py` 只在 `_depth_to_uint16_mm` 内局部 `import numpy as np`，模块级没有；首次运行即 `NameError` 使雷达/IMU 线程退出。已补模块级 `import numpy as np`。

### 27.3 只读在线验证（隔离域 83，`OPENFLEX_ENABLE_SIM_LIDAR=1`）

- `/livox/lidar`：`sensor_msgs/PointCloud2`，约 **10.0 Hz**，frame `mid360_link`，实测 width 647、测距 0.502–2.657 m（与离线射线探针 670 命中/0.48–2.66 m 一致）。
- `/livox/imu`：`sensor_msgs/Imu`，约 **88 Hz**（目标 100，受循环开销限制），静止时 `|angular_velocity|=0`、`|linear_acceleration|=9.81 m/s²`（重力比力，符号正确）。
- `map→mid360_link` TF 在线广播，RPY(-30°,0,-90°) 与生成模型一致。
- 只读 profile 下 `MUJOCO_SAFETY_AUDIT` 约 130 s 无违规；发布者 1/订阅者 0；无运动指令。

### 27.4 fastlio2 可消费路径与不一致项（供下一步）

- `lio_node` 有 `use_pointcloud2` 开关（点注释"subscribe PointCloud2 (Gazebo)"），走 `Utils::pc2ToPCL`（`pcl::fromROSMsg` → 需要 x/y/z/intensity，正是本桥字段）；并有 `body_cloud_self_filter_*` 盒式自滤。故**仿真点云无需转 CustomMsg**，新写一份仿真 `fastlio2` 配置（`use_pointcloud2: true`）即可。
- **IMU 尺度**：`lio_node` 对 `linear_acceleration` 乘 `imu_accel_scale`（默认 10.0，注释称实机 MID-360 加速度单位为 `g`）。本桥发布的是 **m/s²**，故仿真配置必须显式设 `imu_accel_scale: 1.0`，否则加速度被放大 10 倍导致发散。
- **外参不一致**：生成模型/URDF 给出 `base_link→mid360_link` = xyz(0.30,0,0.12)、rpy(-30°,0,-90°)（并有同名 `livox_frame`），而仓库 `fastlio2/config/lio.yaml` 注释写 xyz(0.28,0,0.12)、rpy(0,+30°,0)。二者的**转动差 -90° yaw 与 60° pitch 不符**。仿真 `fastlio2` 配置的外参必须由 URDF/模型推导，**不得直接照抄 `lio.yaml`**。
- **编译前置排查（本机静态）**：`Sophus` 由 ROS Humble 提供（`/opt/ros/humble/share/sophus/cmake/SophusConfig.cmake`），PCL/Eigen/Ceres/yaml-cpp 均在位，故 `find_package(Sophus)` 在 source ROS 后可用。但 `livox_ros_driver2` 编译有两个硬阻塞：(1) 其 CMake 以 `REQUIRED` 查找 `liblivox_lidar_sdk_shared.so` 与 `livox_lidar_api.h`（Livox-SDK2），本机与仓库 `3rdparty`（仅 rapidjson）都没有，需联网装 Livox-SDK2 到 `/usr/local`（需 sudo）或自定义前缀；(2) 该包用 `rosidl_generate_interfaces(livox_interfaces2 ...)` 把消息生成到 `livox_interfaces2`，而 `fastlio2`/`fast_livo` 一律 `#include <livox_ros_driver2/msg/custom_msg.hpp>`——命名空间不一致，即便装上 SDK 也不能直接编译。`pgo` 另需 `GTSAM`（本机缺）。据此判断：本工作区的 LIO 栈此前**从未在此编译过**，仿真上跑通 LIO 需要先解决 SDK 安装与消息命名两处，再逐包编译并记录真实定位质量。

此项不改变阶段 A/B/C 状态，也未勾选任何新计划条目：C2 仍缺"带运动、多帧融合的在线 L2 批次 + 真实定位质量来源"，故整阶段继续不判通过。

## 28. 阶段 C2：仿真 MID-360 上跑通 FAST-LIO2（隔离域 83 只读，2026-11-20）

接第 27 节。用户同意按"本地前缀装 Livox-SDK2 + 编译 fastlio2，先只跑 LIO"推进；全部在仿真中进行，未接真机、未发运动。

### 28.1 构建

- Livox-SDK2 装到**仓库外**本地前缀 `/home/wgb/livox_sdk2`（`cmake -DCMAKE_INSTALL_PREFIX`，不需 sudo），产物 `lib/liblivox_lidar_sdk_shared.so` + `include/livox_lidar_api.h`。
- `colcon build --packages-select livox_ros_driver2 fastlio2 --build-base build_lio --install-base install_lio --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/home/wgb/livox_sdk2` 一次通过；`install_lio/fastlio2/lib/fastlio2/lio_node` 生成。`Sophus` 由 ROS Humble 提供，PCL/Eigen/yaml-cpp 均在位。
- **更正第 27.4 节的一处误判**：消息命名空间**不是**阻塞。实测 `rosidl_generate_interfaces` 按 `PROJECT_NAME` 生成，头文件落在 `include/livox_ros_driver2/livox_ros_driver2/msg/custom_msg.hpp`，与 `fastlio2` 的 `#include <livox_ros_driver2/msg/custom_msg.hpp>` 一致。我曾把接口目标名改为 `${PROJECT_NAME}` 并与库目标撞名（CMake 报错），已**回退，未改动任何上游文件**。

### 28.2 新增仿真配置与可复现脚本

- `openflex_thesis_mujoco/config/lio_sim_mujoco.yaml`：`use_pointcloud2: true`（仿真发 PointCloud2）、`imu_accel_scale: 1.0`（仿真发 m/s² 而非实机 `g`）、`publish_tf: false`（真值 TF 树 `map→odom→base_link` 由桥独占，避免双父）、`r_il/t_il` 取单位（仿真雷达与 IMU 同在 `mid360_link`）、`r_ib/t_ib` 由**模型/URDF** 推导（`base_link→mid360_link` rpy(-30°,0,-90°)、xyz(0.30,0,0.12) 的逆），并写注释说明**不可照抄** `fastlio2/config/lio.yaml`。
- `scripts/run_openflex_lio_sim.sh`：先起只读桥（`OPENFLEX_ENABLE_SIM_LIDAR=1`），等桥日志确认模型加载、再等 `/livox/lidar`，随后直接启动 `lio_node`（可执行文件，便于精确 kill），探针跑完即 INT 两个进程。日志落 `local_dependencies/openflex_roboos/runs/`。
- `scripts/probe_openflex_lio_sim.py`：只读订阅 `/lio_odom`、`/world_cloud`，报告速率、静止位姿跨度、点云点数，跨度超阈值或点云为空即 FAIL。

### 28.3 只读在线结果

- `/livox/lidar` 10 Hz（≈647 点，`mid360_link`）→ lio_node → `/lio_odom` **10.1 Hz**、`/world_cloud` 647 点（`odom`）。
- 静止 12 s：位置跨度 x/y ≈ 0.004–0.013 m、z ≈ 0.08–0.11 m（起步重力对齐瞬态）；末位姿 `|(-0.001,-0.31,-0.12)|≈0.34 m`，与几何 |base→mid| = |(0.3,0,0.12)| = 0.323 m 相符，说明 IMU→base 外参方向正确。
- 探针 `RESULT: PASS`；脚本一次退出、两进程干净关停；`MUJOCO_SAFETY_AUDIT` 无违规，全程无运动。

### 28.4 限制与下一步

- 仅**静止**验证；带运动跟踪（LIO 位姿 vs 真值误差）未做，需要导航版仿真 + `scripts/run_openflex_exploration_motion.py`。
- 输入是普通 `PointCloud2`，`pc2ToPCL` 把逐点时间 `curvature` 置 0，**去畸变退化为 0 时长**；低速可接受，高速需带逐点时间的 `CustomMsg` 或等效。
- 未做 `pgo`/`hba`（需 GTSAM）与 `map→odom` 回环；真实定位质量信号（`RegistrationQuality`）尚未接入 `LocalizationQuality`。
- 结论：C2 的"定位来源"从真值向**估计器**推进了一大步（仿真 LIO 已在跑），但 C2 整阶段仍**不判通过**——缺带运动、多帧融合的在线 L2 批次与定位质量记录。

## 29. 阶段 C2：仿真 LIO 带运动验证（底盘只动，隔离域 83，2026-11-20）

接第 28 节。本节把"仿真 LIO 静止验证"推进到**带运动**：在仿真导航 profile 下驱动底盘，比较 `fastlio2` 的 `/lio_odom` 与 MuJoCo 真值里程计。全程只动底盘（经审计的速度仲裁器 NAV2 模式），不动机械臂/升降/夹爪，未接真机。

### 29.1 新增资产

- `scripts/audit_openflex_lio_motion.py`：只读订阅 `/lio_odom` 与 `/swerve_drive_controller/odom`（真值），经 `/thesis/nav_cmd_vel`（NAV2 模式）发一段短的低速脚本轨迹，按 10 Hz 同步采样；对齐**运动起始时刻**的位姿后比较平面位置与偏航；任何退出路径都发零 `Twist` 并把仲裁器打回 HOLD；结果写 `local_dependencies/openflex_roboos/runs/lio_motion_*/lio_motion.json`。
- `scripts/run_openflex_lio_motion_sim.sh`：起仿真导航 profile（`OPENFLEX_ENABLE_SIM_NAV=1`+`OPENFLEX_ENABLE_SIM_LIDAR=1`）→ 等模型/`/livox/lidar`/仲裁器 → 起 `lio_node` → 跑上面的审计 → 关停；若导航日志出现 `MUJOCO_SAFETY_STOP` 则判该批次失败。

### 29.2 轨迹为何是"先退—再转—再进"

第一次尝试用"前进—转—前进"，底盘在 `base_xy_yaw=(0.689,0.199,0.606)` 处由 `MUJOCO_SAFETY_STOP` 判定 `openarmx_right_link4` 与 `thesis_shelf_board_0` 接触（货架板前缘约 x=0.99，机械臂在 base_link 前方约 0.30 m）而冻结仿真——**安全机制按预期生效**。据此把默认轨迹改为先**后退**离架、再原地转向、再沿新朝向小幅前进，`base_link` 始终远离该接触边界；运行器同时把"出现安全停止"作为失败条件。

### 29.3 结果（两次独立运行）

| 指标 | 运行 1 | 运行 2 |
| --- | --- | --- |
| 比较样本数 | 86 | 84 |
| 位置 RMSE | 0.046 m | 0.037 m |
| 位置最大误差 | 0.061 m | 0.049 m |
| 位置末值误差 | 0.056 m | 0.043 m |
| 偏航最大误差 | 0.042 rad | 0.059 rad |
| 真值位移 | 0.254 m | 0.256 m |
| 估计位移 | 0.293 m | 0.286 m |

两次 `result: PASS`（阈值 RMSE ≤ 0.10 m、最大 ≤ 0.20 m、偏航 ≤ 0.15 rad），`EXIT=0`、无 `MUJOCO_SAFETY_STOP`、无残留进程。**已知偏差**：估计位移比真值大 ~12–15%，主要来自起始段的定姿/重力对齐瞬态；本轮只做低速小位移验证。

### 29.4 关停 bug（已修）

`run_openflex_lio_sim.sh`/`run_openflex_lio_motion_sim.sh` 用 `kill -INT` 结束后台的启动器脚本无效：**非交互 shell 用 `&` 起的 bash 会把 SIGINT 置为忽略**，`INT` 永远到不了其 trap（表现为脚本卡在 `wait`，子进程残留）。改为 `INT` 后**升级到 `SIGTERM`**（导航启动器的 TERM trap 会干净关停其子进程），复验后无残留进程。

### 29.5 结论与下一步

- C2 的定位来源在仿真中已从"真值"前进到"**真实 LIO 估计器**"，并完成带运动验证（低速、小位移、底盘-only）。
- 仍未做：低速→中速/长距离与更大转向的跟踪压力测试；`pgo`/`hba` 与 `map→odom` 回环（需 GTSAM）；把 `RegistrationQuality` 吸收进 `LocalizationQuality`；逐点时间去畸变（当前 `pc2ToPCL` 的 `curvature=0`）。故 C2 整阶段仍**不判通过**。

## 30. 阶段 C2：定位质量契约承载真实估计器信号（ROS-free，2026-11-20）

接第 28–29 节。第 26.3 节建议的"把 `icp_registration` 的质量/守卫字段吸收进 `LocalizationQuality`"本轮落地。

### 30.1 改动

- `openflex_roboos_bridge/mapping_contract.py` 的 `LocalizationQuality` 新增可选字段：`inlier_ratio`、`inlier_rmse_m`、`all_mse`、`p50_distance_m`、`p90_distance_m`（对应 `RegistrationQuality`）、`localization_healthy`、`yaw_jump_detected`、`lio_wheel_divergence`、`low_support_seconds`（对应低支撑守卫）。全部 `None` 表示"没有估计器信号"，与真值来源区分开。
- 校验：`inlier_ratio ∈ [0,1]`；`inlier_rmse_m`/`all_mse`/`p50`/`p90`/`lio_wheel_divergence`/`low_support_seconds ≥ 0`；`p50 ≤ p90`；违反即 `MappingError`。
- 新增 `with_registration_quality(**updates)`（经 `dataclasses.replace`，附带重校验）与 `localization_from_odometry_covariance(covariance, source=..., ...)`：把 6×6 位姿协方差转成 `position_rmse = sqrt(mean(var_x,var_y,var_z))`、`yaw_rmse = sqrt(var_yaw)`、`covariance_trace = trace`，并强制调用方给出**估计器名**作 `source`。
- `to_dict()` 追加上述键（数字转 float、布尔/`None` 原样），对既有消费方是纯增量。

### 30.2 验证

- 新增 `scripts/tests/test_openflex_localization_quality.py`（7 例）：真值来源的估计器字段为空、协方差→RMSE/trace 数值正确、形状/负方差/超范围/`p50>p90` 均被拒、`with_registration_quality` 不改原对象、`to_dict` 类型保持、`MapSnapshot` 接受估算器来源的定位。全套离线 `481 passed`（9 例为既有 `mcp`/`jsonschema` 缺包环境缺口）。
- 在线（隔离域 83，静止）：`scripts/probe_openflex_lio_sim.py` 现在把 `/lio_odom` 的 `pose.covariance` 实时转成质量记录并打印——`position_rmse=0.1000 m`、`yaw_rmse=0.1000 rad`、`covariance_trace=0.04200`，`RESULT: PASS`、无残留进程。

### 30.3 观察与边界

- **FAST-LIO2 发布的协方差看起来是固定默认值**（每次都是 0.1/0.1），不是数据驱动的、随特征退化变化的量；因此"定位质量"更强的信号仍是 `icp_registration` 的 `RegistrationQuality`（`inlier_ratio`/`inlier_rmse`/`all_mse`/`p50`/`p90`）与低支撑守卫——它们需要先编译/运行 `icp_registration` 才能产出，本任务尚未接。
- 本轮只做**契约与适配器**，没有把 LIO/ICP 的估计实际喂进 C2 建图/探索链（后者仍用 `ground_truth_localization`）；C2 整阶段继续**不判通过**。

## 31. 阶段 C2：`icp_registration` 编译与真实配准质量冒烟（隔离域 83，只读，2026-11-20）

接第 30 节。本轮按“先拿到真实 `RegistrationQuality`，再接入 C2 链”的顺序推进，没有运行未跟踪的探索运动脚本。

### 31.1 编译与离线测试

- 在隔离临时前缀 `/tmp/openflex-icp-registration.hf958S` 编译 `icp_registration`，使用 ROS 2 Humble、系统 PCL/Eigen 与已存在的 `install_lio` overlay；没有覆盖 `install_v2`、`install_lio`，也没有修改上游源码。
- 包内 5 组 GTest 全部通过：`recovery_guard_test`、`registration_quality_test`、`pure_rotation_guard_test`、`low_support_guard_test`、`fine_alignment_guard_test`，CTest 功能测试通过率 100%。完整 `colcon test` 的两个失败来自既有源码树被 `lint_cmake` 扫到的生成文件和既有 `uncrustify` 格式差异，不是功能或编译失败。

### 31.2 只读仿真冒烟

- 隔离域 83 启动 MuJoCo 只读桥、仿真 MID-360、FAST-LIO2，取 `/body_cloud` 生成 640 点的临时静态 PCD，再启动 `icp_registration_node` 对同一坐标系地图做初始和连续配准；全程无运动、无 `MUJOCO_SAFETY_STOP`、退出后无残留进程。
- 仿真节点必须显式使用 `use_sim_time:=true`。若沿用实机配置的 `false`，云时间戳（仿真约 10 s）会被系统时钟判为过期，连续配准会进入 `continuous_cloud_stale`；这不是 ICP 算法失败，而是时钟配置不匹配。
- 修正时钟后日志实际产出真实质量值：
  `solver=1 accepted=1 all_mse=0.0000 inliers=280/280 (1.000/0.680) inlier_rmse=0.003m/0.150m p50=0.000m/0.100m p90=0.000m`。
  这些数值来自 PCL 对应关系统计，不是 MuJoCo 真值或协方差常数，说明 `RegistrationQuality` 的计算路径已在仿真中跑通。

### 31.3 结论与边界

- 本轮把 C2 从“`icp_registration` 未编译/未运行”推进到“已编译、单元测试通过、静态只读仿真能产出真实配准质量”。
- 该冒烟使用同一静态帧构造 PCD，不能证明移动扫描、退化场景、长距离漂移或回环；当前质量仍只写 ROS 日志，没有独立质量话题，也没有喂入 `LocalizationQuality`、建图或探索链。
- 因此 C2 整阶段继续**不判通过**。下一步是让 ICP 质量/低支撑守卫进入在线质量适配器，并在带运动的多帧链路中用估计位姿建图；PGO/`map→odom`（需 GTSAM）和逐点时间去畸变仍是后续门槛。

## 32. 阶段 C2：ICP 质量话题与 fail-closed 适配器（2026-11-20）

接第 31 节。本轮把“日志中的质量值”推进为可被其他节点读取的 ROS 诊断话题，并在 ROS-free 契约层完成解析适配；没有改变现有定位安全门 `/localization_ok` 的判定逻辑。

### 32.1 接口改动

- `icp_registration` 新增 `/localization_quality`（`diagnostic_msgs/msg/DiagnosticArray`），每次连续 ICP 质量评估发布 `solver_converged`、`accepted`、`localization_healthy`、`low_support_accepted`、`inlier_ratio`、`inlier_rmse_m`、`all_mse`、`p50_distance_m`、`p90_distance_m`，并保留 `source=icp_registration`。原有 `/localization_ok`、`/localization_hold` 与 `map→odom` 发布路径不变。
- `mapping_contract.py` 新增 `localization_from_registration_diagnostic(base, diagnostic)`：要求调用方先提供 LIO/其他估计器的基础质量（通常含协方差），再叠加 ICP 指标；不会用 ICP 残差伪造位置/偏航 RMSE。`accepted`、求解收敛或健康状态任一为假时，返回 `converged=False`，供探索状态机 fail-closed。
- 新增 3 个契约测试：健康 ICP 样本继承基础估计器误差、拒绝/未健康样本转为不收敛、缺失或非法字段拒绝。该文件测试共 10 例通过。

### 32.2 在线只读验证

- 使用新编译的临时前缀启动隔离域 83 的 MuJoCo 仿真、FAST-LIO2 与 `icp_registration`（`use_sim_time:=true`），`ros2 topic echo /localization_quality` 成功读到：`accepted=true`、`solver_converged=true`、`inlier_ratio=1.000000`、`inlier_rmse_m=0.000128`、`p50≈0.000005`、`p90≈0.000006`。
- 同一消息中的 `localization_healthy=false` 也被原样保留；适配器因此不会把“单帧配准接受但定位稳定窗口尚未建立”误报为可用定位。这验证了质量传输与安全语义，而非只验证字段存在。

### 32.3 边界与下一步

- 当前话题是诊断数据，不是标准化自定义消息；C2 在线建图脚本尚未订阅它，地图快照仍使用真值 TF，故不能宣称估计定位已经驱动建图。
- 下一步是让 C2 建图节点同时订阅 LIO 里程计和该质量话题，以估计位姿/质量生成 `MapSnapshot`；随后做带运动、多帧融合批次。PGO、真实 `map→odom` 回环和逐点去畸变仍未完成，C2 整阶段继续**不判通过**。

## 33. C2 估计 TF 链路门禁（2026-11-21）

本轮先处理“估计器是否真的驱动建图”的结构性风险，没有运行探索运动脚本。源码检查确认：MuJoCo 桥此前无条件发布真值 `map→odom→base_link`，并在 RGB-D 发布时直接发布 `map→thesis_head_color_optical_frame`；FAST-LIO2 配置为 `publish_tf: false`。因此仅把实时审计脚本的 TF 查询替换成 `/lio_odom` 会形成真值泄漏或坐标链断裂，不能作为 C2 通过证据。

已完成的隔离基础设施：

- 桥新增 `publish_ground_truth_tf` 参数（默认保持兼容为 `true`），关闭时同时停止真值底盘 TF 与真值头相机 TF；launch 可用同名参数显式关闭。
- 新增 `scripts/lio_odom_tf_bridge.py`，严格校验 `odom→base_link` frame 后只转发 FAST-LIO `/fastlio2/lio_odom`，不发布 `map→odom`，供 ICP 作为唯一全局定位输出的上游估计链使用。
- 头相机回归新增“关闭真值 TF 时不发布 TF”测试；现有 ROS-free 质量契约 10 例通过（系统 pytest 自动插件缺口已隔离）。

当前仍未宣称 C2 通过：尚未在关闭真值 TF 的 profile 中完成 `map→odom` ICP + LIO `odom→base_link` + 传感器静态外参的在线多帧建图；`audit_openflex_exploration_live.py` 仍明确标注真值定位，不能计入 L2 成绩。下一步应先做点云/雷达估计位姿建图审计与 TF authority 检查，再做低速带运动批次。

## 34. C2 估计审计门控补强（2026-11-21）

本轮没有启动探索运动脚本，也没有把 C2 判为通过。完成的是估计链审计器和启动入口的安全补强：

- `thesis_mujoco.launch.py` 现在把 `start_lio_odom_tf_bridge` 完整转发到 core launch；core launch 条件启动包内 `lio_odom_tf_bridge`，安装入口已由 `setup.py` 注册。
- `scripts/lio_odom_tf_bridge.py` 保留为兼容入口，实际实现唯一位于包内；桥严格接受 `odom→base_link` frame，只转发 FAST-LIO `/fastlio2/lio_odom`，不产生 `map→odom`。
- `run_openflex_readonly_sim.sh` 增加 `OPENFLEX_PUBLISH_GROUND_TRUTH_TF` 显式开关（默认 `true` 保持原有只读基线）；设为 `false` 才允许后续估计器 profile 启动，避免通过环境隐式改变基线行为。
- `audit_openflex_exploration_live.py --estimator` 先经参数服务确认 MuJoCo `publish_ground_truth_tf` 确实为 `false`，再要求 FAST-LIO 与 `/localization_quality` 的 `icp_registration` 样本同时存在；对深度帧、里程计和诊断时间做新鲜度门控，并按深度帧时间查询 `map→camera/base` TF。定位质量不满足阈值时 fail-closed。

验证：受影响的 `openflex_thesis_mujoco` 包已在 `openflex_ws/install_v2` 成功构建，确认 `lio_odom_tf_bridge` console entrypoint 与 launch 文件安装；Python 编译和 `git diff --check` 通过；定位质量契约测试 10/10 通过（使用 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`，系统外部 pytest 插件与当前 pytest 版本不兼容）。

尚未完成：在 `publish_ground_truth_tf:=false` profile 中同时启动 LIO `odom→base_link`、ICP `map→odom`、传感器静态外参与真实质量话题，并实际运行估计 TF 下的多帧建图审计。估计审计器现在会在真值 TF 参数未关闭或不可核实时拒绝运行；但这仍不能替代 L2 带运动证据。

## 35. C2 估计 TF 实测：单帧建图审计首次通过（隔离域 98，只读，2026-11-21）

接第 33–34 节。本轮把"估计器驱动建图/选点"的整条链在 `publish_ground_truth_tf:=false` 的 profile 中真正跑通，并暴露、修复了三个此前被遮蔽的结构性缺陷。**C2 整阶段继续不判通过**：批次仍是静止单帧、地图是临时自扫描件、无带运动多帧融合。

### 35.1 已定位并修复的缺陷

- **真值 `map→mid360_link` 泄漏（第 33 节遗留，本轮实测复现）**：桥在雷达发布回调 `_publish_lidar` 中无条件广播真值传感器位姿，使 `mid360_link` 有两个父节点，与 `robot_state_publisher` 的静态 `base_link→mid360_link` 形成断树（`Cannot transform ... not part of the same tree. Tf has two or more unconnected trees`）；关闭真值 TF 后仍会泄漏真值，并与参数门禁冲突。已删除该广播，并新增回归测试 `test_simulated_lidar_does_not_publish_ground_truth_sensor_pose`（断言 `_publish_lidar` 不再向 `/tf` 发送）。实测修复后 `base_link→mid360_link` 稳定解析为 `[0.300, 0, 0.120]`（rpy `-30°, 0, -90°`），`/clock` 只有 1 个发布者。
- **节点重名（本轮新发现，是第 34 节审计门始终失败的直接原因）**：`ros2 launch` 注入的 `-r __node:=openflex_thesis_mujoco_bridge` 是**全局**参数重映射，rclpy 会把它应用到进程内**所有**节点，于是辅助节点 `ControlModeReceiver` 也被改名 → 图中出现两个同名 `/openflex_thesis_mujoco_bridge` → 其参数/`get_parameters` 服务二义，`publish_ground_truth_tf` 读不出（`ros2 param get` 报 `Parameter not set`），`audit_openflex_exploration_live.py --estimator` 因此在 `require_ground_truth_tf_disabled` 处 fail-closed。最小复现：`rclpy.init(args=['--ros-args','-r','__node:=primary'])` 后 `Node('control_mode_receiver').get_name()` 会返回 `primary`。已改为 `ControlModeReceiver(..., use_global_arguments=False)`；修复后 `ros2 param get /openflex_thesis_mujoco_bridge publish_ground_truth_tf` 返回 `False`，节点列表恢复为 4 个不同名节点（`/openflex_thesis_mujoco_bridge`、`/mujoco_control_mode_receiver`、`/thesis_mujoco_robot_state_publisher`、`/lio_odom_tf_bridge`）。
- **轮式里程计话题不一致（本轮新发现，是定位永远无法 HEALTHY 的直接原因）**：MuJoCo 桥发布 `/swerve_drive_controller/odom`，而 `icp_registration` 配置 `wheel_odom_topic: /odom`，ICP 从未收到轮式里程计 → `wheel_odom_valid_=false` → recovery wheel gate 恒为 `valid=0 pos_delta=inf` → 每个候选都被 `recovery_candidate_gate_reject` 否决 → 连续 ICP 即使完美匹配（`inliers=279/279`、`inlier_rmse=0.000m`、`all_mse=0.0000`）也无法提交，永远停在 `Localization LOST`。仿真运行时传 ICP `-p wheel_odom_topic:=/swerve_drive_controller/odom` 后立即达到 `Localization HEALTHY: continuous_icp_staged_candidate_committed`（wheel gate `valid=1 pos_delta≈0.001m/0.200`、`yaw_delta≈0.00deg/17.19deg`）。这也解释了第 31–32 节为何长期只有单帧 `accepted=true` 而 `localization_healthy` 恒为 `false`。
- **审计脚本时效性竞态（本轮新发现）**：`estimated_localization` 先把某一帧深度时间戳取好后不再刷新，却与**持续推进**的最新 LIO/ICP 时间戳比较；一旦中间的真值 TF 参数服务调用把延迟推过 0.15 s 窗口，就再也取不到"新鲜"样本而必然超时。已改为每轮迭代重读最新深度帧时间戳，并返回实际使用的时间戳；`run()` 改为先过估计器门、再抓取深度帧，避免参考时间戳过期。
- **探索门限不一致（本轮新发现）**：审计已按 `0.25 m / 0.25 rad` 判定定位可用，却用 `ExplorationSearch` 默认的 `0.05 m / 0.05 rad` 构建规划器，导致估计定位（FAST-LIO2 协方差恒为 0.1 m）被误判 `localization_lost`。已让两处使用同一预算常量 `MAX_POSITION_RMSE_M = 0.25` / `MAX_YAW_RMSE_RAD = 0.25`。

### 35.2 在线实测（隔离域 98，只读、无运动）

- 组合：`ros2 launch openflex_thesis_mujoco mujoco_core.launch.py publish_ground_truth_tf:=false publish_lidar:=true enable_viewer:=false start_lio_odom_tf_bridge:=true` + `lio_node`（`-r __ns:=/fastlio2`，故话题为 `/fastlio2/lio_odom`、`/fastlio2/body_cloud`）+ `icp_registration`（`use_sim_time:=true`、`pointcloud_topic:=/fastlio2/body_cloud`、`wheel_odom_topic:=/swerve_drive_controller/odom`、`pcd_path=<临时地图>`），随后向 `/initialpose` 发一次 `map` 单位位姿种子。
- 结果：`/clock` 仅 1 个发布者；`map→odom`（ICP）与 `odom→base_link`（LIO 桥，静止漂移 mm 级）成立；`map→thesis_head_color_optical_frame` 由 RSP 静态外参（URDF 新增固定光学帧）提供；`/localization_quality` 实测 `accepted=true`、`solver_converged=true`、`localization_healthy=true`、`inlier_ratio=1.000`、`inlier_rmse≈0.00013 m`。
- `scripts/audit_openflex_exploration_live.py --estimator` 端到端返回 `outcome=next_position`、`occupied_cells=272`、`frontier_clusters=1`、`goal_xy≈[0.599, 0]`，退出码 0。这是"估计 TF 驱动的单帧建图 + frontier 选点"首次在真值 TF 关闭的 profile 下通过。

### 35.3 结论与仍未完成

- 结论：估计链（LIO `odom→base_link` + ICP `map→odom` + 传感器静态外参 + 真实质量话题）已能共同驱动一次建图审计通过；上述五个缺陷均为结构性，且修复后 fail-closed 语义仍然正确。
- **C2 整阶段继续不判通过**，下一步（按优先级）：
  1. 本批次是**静止单帧**，地图是 `/tmp` 下的**临时自扫描 PCD**（不可复现），并非正常先验地图；需固化"生成/加载地图 → 定位 → 多帧建图"的可复现入口。
  2. 尚无**带运动、多帧融合**批次与**长距离/大转向**压力批次。
  3. 未做 PGO/回环（`map→odom` 回环修正）与逐点时间去畸变。
  4. "节点重名"缺陷尚无回归测试；整套编排尚未固化为仓库脚本（拟增 `scripts/run_openflex_estimator_mapping_sim.sh`）。
  5. 既有 `scripts/run_openflex_lio_sim.sh` / `scripts/run_openflex_lio_motion_sim.sh` 以**无命名空间**方式运行 `lio_node`（话题 `/lio_odom`），与生产及本轮采用的 `/fastlio2/lio_odom` 不一致，需统一（或让桥/审计按参数适配）。
- 本轮全部改动仍在**未提交工作区**，未 `git commit`。

### 35.4 未提交改动清单（供接手）

- 本轮（第 35 节）新增/修改：
  - `openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/openflex_thesis_mujoco/bridge_node.py`：删除 `_publish_lidar` 中真值 `map→mid360_link` 广播；`_publish_tf`/`_publish_cameras` 受 `publish_ground_truth_tf` 门控；`ControlModeReceiver` 改 `use_global_arguments=False`。
  - `scripts/audit_openflex_exploration_live.py`：`--estimator` 门控、时效性竞态修复、探索门限常量对齐。
- 第 33–34 节遗留、同样未提交：`config/mujoco.yaml`（新增 `publish_ground_truth_tf`）、`launch/mujoco_core.launch.py` 与 `launch/thesis_mujoco.launch.py`（透传参数、条件启动 TF 桥）、`setup.py`、`openflex_thesis_mujoco/lio_odom_tf_bridge.py`（新文件，未跟踪）、`scripts/lio_odom_tf_bridge.py`（新文件，未跟踪）、`test/test_head_camera.py`（真值 TF 关闭回归测试）、`openarmx_integrated_description/urdf/openarmx_integrated_robot.urdf.xacro`（头部光学帧）、`scripts/run_openflex_readonly_sim.sh`、`OPENFLEX_PUBLISH_GROUND_TRUTH_TF` 开关、`mapping_contract.py`（定位质量字段）、`icp_registration`（`/localization_quality` 发布：`.hpp`/`.cpp`/`package.xml`）、`scripts/tests/test_openflex_localization_quality.py`。
- 说明：`openflex_ws/` 下若干 `.md`/`QUICK_REFERENCE.txt`/`frames_2026-08-12_*` 的删除、以及仓库根 `frames_2026-11-21_*.gv/pdf`（`view_frames` 调试转储）为既有杂项，非本任务产物。

## 36. C2 FAST-LIO 话题命名统一与可复现只读冒烟（2026-11-23）

接第 35 节。本轮只做隔离域 83 的只读雷达/LIO 冒烟，没有启动 ICP、发布初始位姿、启动导航或发出运动命令。

- 将 `run_openflex_lio_sim.sh` 与 `run_openflex_lio_motion_sim.sh` 的 `lio_node` 统一放入 `/fastlio2` namespace；同步更新只读探针 `probe_openflex_lio_sim.py` 和运动审计 `audit_openflex_lio_motion.py`，分别订阅 `/fastlio2/lio_odom`、`/fastlio2/world_cloud`。这与 FAST-LIO 节点配置、`audit_openflex_exploration_live.py --estimator` 及第 35 节实际估计 TF 链一致，消除了原有入口的 `/lio_odom` 命名分叉。
- 为第 35 节发现的全局 `__node` 重映射缺陷新增 `test_control_mode_receiver_is_not_renamed_by_global_remap`：在 `rclpy.init` 注入 `__node:=launch_alias` 后，辅助节点仍须保持唯一名 `mujoco_control_mode_receiver`。
- 验证：`test_head_camera.py` **7 passed**；相关 Python `py_compile` 与 `git diff --check` 通过。`LIO_SIM_SECONDS=5 LIO_SIM_WARMUP_SECONDS=3 bash scripts/run_openflex_lio_sim.sh` 实际收到 50 个 odometry 与 50 个 world-cloud 样本，约 10 Hz，cloud width=647，估计协方差转换为 position/yaw RMSE=0.1；`RESULT: PASS`。停机后未发现 MuJoCo/LIO/ICP/启动器残留进程。
- 本轮**没有**运行带运动审计；运动入口的 namespace 修复尚无新批次证据。也没有固化 ICP 初始地图生成/加载编排；C2 仍缺估计 TF 下的可复现多帧建图、带运动/压力批次、PGO/回环与逐点去畸变，故整阶段继续不判通过。阶段 C1 核心方法实验依然是计划中的优先项。

## 37. C1/L1 实验协议与结果契约推进（2026-11-23）

本轮继续 C1/L1，不启动 ROS、MoveIt、MuJoCo，也不产生机器人运动或求解结果。

- 静态核查确认 `openflex_kinematics_plugin` 已有“固定升降的 7-DOF KDL → 含升降的 8-DOF KDL”分层 IK 实现，`generate_pose_dataset` 可基于 FK 与 PlanningScene 生成无自碰撞目标；但仓库没有将 E1/E2 冻结 manifest 接入真实后端、统一预算执行、碰撞/路径验证并记录每行结果的批处理 runner。现有数据生成器仅生成 FK 目标，不等同于 E1 求解实验。
- 新增 `scripts/openflex_l1_results.py`：可从冻结 manifest 初始化 JSONL，但仅写 `status=not_run`、空 observation/provenance；文件以独占创建模式拒绝覆盖。结果校验要求行身份与 manifest 完全一致；真实 `observed` 行须具备 E1/E2 全指标及 backend、代码修订、场景哈希、初态哈希、随机种子来源；拒绝仿真商品 ID/Oracle 字段，不接受未运行行夹带观测值。
- 明确 common-random-numbers 配对：manifest 为每个不含 method 的场景条件生成稳定 `scenario_id`；每个重复号的 seed = 冻结 base seed + repetition − 1，因此不同方法对同一场景使用同一 seed。manifest 仍为 E1 1440 + E2 128 = 1568 行；新 SHA-256 为 `28de42722629159c4eab74331fec3eca444acaba7c7597ec2a13bcb1102b6cb5`。
- 验证：L1 protocol/result ROS-free 测试 `7 passed`；结果初始化命令产出 1568 行，报告明确为 `NOT_RUN_INITIALIZATION_NOT_RESULTS`（observed=0）；Python 编译与 `git diff --check` 通过。

边界：这只是冻结 manifest 的运行记录契约，不是实验 runner，也没有任何真实 E1/E2 结果。下一步必须提供隔离、只规划的 MoveIt 后端适配，并逐项实现相同场景/初态/seed/碰撞回调/计算预算；在该入口完成和校验前，不得运行或汇报方法性能。阶段 C1 未通过；阶段 C2 状态不变，仍未通过。

## 38. C1/L1 只规划后端编排契约（2026-11-23）

在不启动 ROS 的前提下，新增 `scripts/openflex_l1_runner.py`，把冻结 manifest 与未来 MoveIt 适配器之间的边界固定下来：

- `L1Budget` 固定每行墙钟预算、规划尝试次数和返回轨迹点上限；后端不能自行改变同批预算。
- 后端只能返回 `observation` 与 `provenance`。结果行会再次校验试次身份、`scenario_id`、seed、E1/E2 必需字段、场景/初态哈希和禁止身份字段。
- 后端抛异常、返回非 mapping、缺指标或 provenance 不完整时，runner 保留一行 `status=harness_failure`、`failure_stage=harness`，并写入错误文本；不会生成 `ik_status=success`、碰撞通过或其他补全值。
- 批次按 manifest 顺序执行并拒绝重复 `trial_id`；输出文件采用独占创建，避免覆盖已有证据。

新增 4 个测试，和协议/结果契约合计 `11 passed`。当前 runner 是 ROS-free 编排层，尚未实现 `MoveItPlanOnlyBackend`、场景目标生成、真实 `/compute_ik`/`/plan_kinematic_path`/`/check_state_validity` 调用；因此仍没有任何 E1/E2 性能结果，阶段 C1 不判通过。

## 39. C1/E1 路由消融开关与方法能力审计（2026-11-23）

- `OpenflexKinematicsPlugin` 新增 `stage_zero_routing_enabled` 参数，左右全身组配置默认 `true` 以保持现有运行语义。关闭时入口直接设为 `SEQUENTIAL`，仍按 Stage A → B → C 尝试；开启时保持 Stage 0 路由及失败回退。该改动仅提供“分层路由 vs 不路由”这一项可控比较，不改变算法默认值。
- 新增静态能力审计 `scripts/audit_openflex_l1_solver_capabilities.py`，严格按协议方法名逐个检查，不把名称不同的算法映射成实验条件。当前判定：`hierarchical_routed` 与 `hierarchical_no_route` 可选；`direct_full_space`（缺少直接 11-DOF 数值 IK 策略）和 `hierarchical_no_analytic_correction`（Stage C XY/升降解析补偿无独立关闭开关）仍不支持。故 E1 四方法方案暂不能执行，不能以两方法部分结果替代预注册完整对照。
- 验证：新增能力审计测试后，L1 protocol/result/runner/capability 相关离线测试 `13 passed`，能力报告明确 `all_protocol_methods_supported=false`；`py_compile` 与 `git diff --check` 通过。尝试用 `install_v2` overlay 构建 `openarmx_integrated_moveit_config`，但该 overlay 缺少 10 个既有依赖包的 `package.sh`（如 `openarmx_gravity_comp`、`swerve_controller`、`lift_slide_driver`），colcon 在编译前停止。因此新 C++ 参数尚未获得编译验证。

下一步不应启动 E1 批次：仍需提供可审计的 direct 11-DOF 求解基线，并用行为测试验证四个策略；然后才接入只规划 MoveIt 适配器。阶段 C1 继续未通过，C2 不变。

## 40. C1/E1 解析补偿消融开关（2026-11-23）

- `OpenflexKinematicsPlugin` 新增 `stage_c_analytic_correction_enabled`，左右配置默认 `true`。关闭时只跳过 Stage C PickIK 后基于 FK 残差对 base XY/lift 的解析闭合；不改 Stage 0 路由、候选种子、Stage A/B、接受门限或碰撞回调。未闭合候选仍进入相同 `acceptCandidate()` 的正运动学误差、边界、一致性及 callback 检查，因此不会把近似/无效解记作成功。
- 能力审计随之确认 `hierarchical_no_analytic_correction` 可通过显式参数选择；目前 E1 仅 `direct_full_space` 仍不支持。全身组默认配置保持解析补偿开启，不改变既有行为。
- 验证：L1 四组 ROS-free 测试 `13 passed`，Python 编译及 `git diff --check` 通过。利用现有 CMake build tree 对 `openflex_kinematics` 目标编译成功（此前 colcon 仍因 `install_v2` 缺失依赖 package.sh 未能配置）；这只证明 C++ 编译，不是 MoveIt 运行时或消融行为验证。
- 仍不得运行正式 E1：缺少协议定义的直接 11-DOF 数值 IK 基线；也尚未有运行时确认两项消融参数被 MoveIt 加载并按预算产生结果。后续先实现/验证 direct strategy，随后补参数加载行为测试及只规划后端。C1 不判通过，未生成实验结果。

## 41. C1/E1 直接全身数值 IK 实现（2026-11-23）

- `OpenflexKinematicsPlugin` 新增 `whole_body_solver_strategy`。设置为 `direct_full_space` 时，完整 11-DOF 组直接使用 RobotState Jacobian 的阻尼最小二乘迭代；该路径不调用 Stage 0/A/B/C 子求解器，也不使用 Stage C 解析补偿。默认 `hierarchical` 保持原有行为。
- 直接路径使用与分层路径相同的目标 FK 误差容差、关节边界、一致性限制、前向工作空间和 MoveIt callback 接受门；超时/不收敛返回失败，不合成结果。配置文件保留 `hierarchical` 默认值，E1 direct profile 需显式设为 `direct_full_space`。
- 验证：`openflex_kinematics` CMake 目标成功编译，能力审计现在识别四种协议方法均有显式策略入口，相关测试通过；这仍只是静态/编译验证，尚未完成 MoveIt 运行时求解行为、超时公平性和只规划批处理验证。
- 因此本项实现任务完成（✓），但 C1/E1 仍不判通过；下一步必须在完整 MoveIt 依赖 overlay 中启动只规划服务，用固定目标/初态做四策略行为烟测，再接冻结 manifest。
- 已尝试使用现有 `install_v2` 启动 `sim_moveit.launch.py`（关闭 RViz、命令桥、导航桥和任务执行器）。MoveIt 入口本身可加载，但 `wait_for_robot_state.py` 因当前没有运行 MuJoCo `/joint_states` 与 `odom→base_link` 而持续等待，25 秒超时后退出；这不是 direct IK 通过证据。下一步需先启动隔离 MuJoCo 状态源，再在 `plan_only` 配置下做四策略服务烟测。

## 42. direct_full_space MoveIt 运行时 smoke（2026-11-23）

- (✓) 清理并确认只保留一个隔离域 83 的 MuJoCo 状态源；以 `whole_body_solver_strategy:=direct_full_space` 启动单一只规划 `move_group`，回读 `left_whole_body` 与 `right_whole_body` 参数均为 `direct_full_space`。
- (✓) 新增 `scripts/test_moveit_whole_body_ik.py`，从实时 `/joint_states` 与 `base_link→openarmx_right_hand` TF 构造当前姿态目标，调用 `/compute_ik`（`right_whole_body`，不执行运动）。结果 `success=True`、MoveIt 错误码 1、约 39 ms；组模型为 11 DOF，服务返回的 `RobotState` 含 8 个物理变量，3 个 planar virtual joint 变量不序列化，故不将 8 误报为缺失。
- 该项仅证明 direct 策略已被 MoveIt 加载并能完成一次只读求解，不是 E1 结果；四策略相同目标/初态、超时预算、碰撞与规划后端仍未完成，C1 继续不判通过。
- `sim_moveit.launch.py` 增加左右 whole-body 组的 `stage_zero_routing_enabled` 与 `stage_c_analytic_correction_enabled` launch 覆盖入口，默认 `true`。hierarchical 默认配置运行时回读两项均为 `true`，同一 whole-body IK smoke 成功（约 2.4 ms）。尝试 colcon 重建完整配置包时，`install_v2` 缺少既有依赖 `openflex_can` 而中止；该次 smoke 使用旧 overlay，因此新增 launch 参数还需完整依赖构建后做参数覆盖验证。禁止将两次不同运行/策略的单次耗时作性能比较。

## 43. 四策略更新 overlay 运行时入口烟测（2026-11-23）

- (✓) `install_v2` 通过既有 CMake build tree 对 `openflex_kinematics` 目标增量 build/install，且安装后的 `sim_moveit.launch.py` 含两个消融 launch 参数。未执行系统 deb 安装，因为当前用户无 root 权限；不影响本次只规划验证。
- (✓) 在隔离域 83、单一 MuJoCo 状态源、单一 MoveIt 实例下依次验证四个协议入口：`hierarchical_routed`（route=true、analytic=true）、`hierarchical_no_route`（false、true）、`hierarchical_no_analytic_correction`（true、false）、`direct_full_space`（strategy=direct_full_space）。每次均回读到预期参数，并以相同当前 hand pose 调用 `right_whole_body` `/compute_ik`，均 `success=True`；返回 8 个物理关节变量（planar virtual joint 的 x/y/theta 不序列化）。
- 这只是入口/服务 smoke，不是 E1 批次：没有冻结 manifest 逐行目标、没有统一超时预算统计、没有碰撞/路径指标、没有结果 JSONL 写入，也没有性能或成功率比较。C1 仍不判通过；下一步才是实现只规划批处理后端并做四策略同条件小批量试跑。

## 44. E1 批处理后端前置数据缺口（2026-11-23）

- 静态复核冻结协议与 MoveIt 服务接口：manifest 仅携带 `target_height/target_depth/target_side/local_obstacle/method` 标签、重复号和 seed，没有每行目标笛卡尔位姿/四元数、完整初始 RobotState、场景障碍几何与放置参数，也没有把类别映射到这些数值的冻结文件。
- 因此当前不能诚实实现可运行的 E1 `MoveItPlanOnlyBackend`：若从 MuJoCo 商品 body、Oracle 观测或临时经验坐标生成目标，会违反 L1 输入边界或改变预注册条件；若假造目标则结果不具实验意义。现有 `/compute_ik` smoke 只使用实时 hand 当前姿态，不是 E1 目标。
- (✓) 已将该缺口回写计划书并保持 C1 未通过。下一项必须先新增经审计的、与场景哈希绑定的目标/初态/障碍 manifest（不含仿真 object ID 或 Oracle 字段），再实现只规划后端与小批量试跑；在此之前不得写入 observed E1 结果。

## 45. E1 数值场景/目标补充草案及 fail-closed 校验（2026-11-23）

本轮仅补充协议缺失的数字场景目标映射草案并验证结构；未启动 ROS、MoveIt 或 MuJoCo，未读取商品 body/仿真 ID/Oracle，未执行 IK、路径规划或机器人运动，未写入任何 `observed` 结果。

- 新增 `openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_supplement.yaml`，明确标为 `draft_not_frozen` 且 `formal_execution_allowed=false`。36 个唯一基础几何条件（3 高度 × 3 深度 × 2 侧向 × 2 障碍）分别给出 `map` 中合成手端目标点；固定单位四元数、位置/朝向容差、货架/交付台数字几何、相邻局部盒障碍、四方法统一预算，以及“IK + FK 容差 + 碰撞检查只规划路径”的成功门。目标由类别映射规则生成，不是商品位姿或抓取姿态。
- 货架/交付台几何摘要 SHA-256 为 `42f47cfb84177d6dc50aaba379bfcae112faf6fd390bc199eb8ae34d400e0321`；补充文件规范化 SHA-256 为 `385c5c0940e29320462a9742f3f3ca948e4b7206c94d35238630f683338f78f2`。新增 `scripts/audit_openflex_l1_scene_target_supplement.py`，校验草案门禁、稳定几何哈希、36 条条件唯一且齐全、目标有限并处安全边界内、四方法齐备、禁用身份字段不存在，并要求初始状态仍显式 unresolved；脚本输出是草案审计，不会冻结或供正式 runner 自动消费。
- 初态缺口没有被伪造填充：`initial_state.status=unresolved`，来源/完整 RobotState/hash 均为空，并要求未来明确批准的确定性 reset profile 提供完整 MoveIt RobotState（含 planar virtual joint 和物理关节）后才可计算哈希。目标坐标插值、邻障碍偏置、成功容差及障碍尺寸也尚未获得方法学审阅，因此仍需人工审定后才能冻结。
- 验证：场景补充校验通过（36 条；`formal_execution_allowed=false`）；该校验器与 L1 protocol/results/runner/capability 回归合计 `15 passed`；`py_compile` 和 `git diff --check` 通过。

状态结论：本项“创建可审计的数值场景/目标草案”完成（✓），但 E1 场景协议尚未冻结，C1/E1 不判通过。接下来须审定坐标/障碍/容差规则，定义并冻结完整初始 RobotState 与 hash，将补充条件绑定到每个 method/repetition/seed，并确认正式 runner 只能读取已批准的冻结版本；之后再实现/验证 MoveIt 只规划后端。当前严禁启动 E1 正式批次或将 smoke 记为实验结果。

## 46. E1 候选 reset profile 来源审计（2026-11-23）

接第 45 节。本轮只读配置/源码，没有启动 ROS/MuJoCo、调用 reset 或规划服务，也没有读取实时状态或执行运动。

- `mujoco.yaml` 声明 `initial_base_pose=[0,0,0]`、左臂停放角 `[-2.8,-1.2,0.4,1.2,0,0,0]`、非活动夹爪开度 `0.04`；MoveIt `initial_positions.yaml` 将升降、左右臂及夹爪默认值设为 0。基于这些明示值构造了候选 `digital_nominal_reset_candidate_v1`：底盘 planar `[x,y,yaw]=[0,0,0]`，左臂用 launch 配置停放角，升降/右臂置零，双夹爪 0.04，头部 pitch/yaw 暂按零候选，速度暂按零候选；不含场景实体/商品/TF/Oracle 数据。规范化候选状态 SHA-256：`641e1d4a658390cc70d2d1f2a74bbd9fb20a12ef75d2afd36f424179a30f7dd8`。
- 发现来源未形成单一完整契约：`bridge_node.py` 的声明默认左臂 park 值为 `[-0.7,-1.2,0.4,1.2,0,0,0]`，但 `mujoco.yaml` launch 参数覆盖为 `[-2.8,-1.2,0.4,1.2,0,0,0]`；若启动入口/参数层次变化，初态会不同。MoveIt `initial_positions.yaml` 未列出头部 pitch/yaw，且没有声明 base planar virtual joint；头部零值、全零速度和物理模拟 reset 到 qpos0 尚未被统一 ROS `RobotState` 捕获证明。故这些值仅为带注释的候选，不得当作实测/已验证状态。
- 补充 manifest 记录相关源文件 SHA-256，并由场景校验器逐个核对源文件与规范化候选状态哈希，阻止配置变化后继续把旧候选误认为当前值。总草案 SHA-256 更新为 `56a3f35eb43c5925218db48e7144bd39ae53804aaff7fdc8c29dd3a758d2b037`。审计仍明确报告 `initial_state_resolved=false`。
- 验证：草案校验通过（含来源哈希、36 条条件和候选状态 hash）；L1 相关离线回归 `15 passed`；`py_compile` 与 `git diff --check` 通过。

结论与下一步：来源核查子任务完成（✓），但无法仅靠现有静态文件安全地冻结初态。正式冻结前要解决 park 参数唯一性、补全并核验头部/base/物理关节，生成确定性 reset 下的完整 MoveIt `RobotState`，再在货架及障碍 PlanningScene 上用 `/check_state_validity` 验证。目标/障碍规则也需方法学审阅；在此之前 E1 门禁保持关闭。

## 47. reset park 回退值统一与来源回归（2026-11-23）

- 将 `openflex_thesis_mujoco/bridge_node.py` 的 `inactive_arm_park_positions` 代码回退值从旧的 `[-0.7,-1.2,0.4,1.2,0,0,0]` 改为与当前 `config/mujoco.yaml` 一致的 `[-2.8,-1.2,0.4,1.2,0,0,0]`。这样即使 launch 参数缺失，也不会静默恢复已记录会接触货架的旧姿态；正式实验仍须显式加载 profile。
- 新增 `scripts/tests/test_openflex_l1_reset_sources.py`，静态检查桥接回退值、YAML 参数值和补充 manifest 中的 bridge SHA-256 一致。补充 manifest 总 SHA-256 更新为 `ebd9a45cc62f03a1076a4faa91f71adeefda0a02fe8eab9fe63bbde78ab9202a`；候选状态 hash 不变（`641e1d4a658390cc70d2d1f2a74bbd9fb20a12ef75d2afd36f424179a30f7dd8`）。
- 验证：L1 相关离线回归（含新增来源回归）`17 passed`，`py_compile` 和 `git diff --check` 通过；场景补充审计仍报告 `initial_state_resolved=false`、`formal_execution_allowed=false`。

结论：park 回退配置统一子任务完成（✓），但它只消除了一个来源分叉，并未完成完整初态冻结。下一步仍需用明确 reset profile 捕获/覆盖所有 MoveIt 需要的关节和 planar virtual joint，在完整货架+局部障碍 PlanningScene 上做只读状态有效性检查；在此之前不得启动 E1 正式批次。

## 48. 候选 reset profile 的可动关节字段覆盖（2026-11-23）

- 隔离域 83 的只读模型话题显示 MoveIt/仿真状态还包含 8 个轮组关节、双指第二关节和头部 pitch/yaw；本轮只使用这些**字段名称**核对模型覆盖，没有把运行时位置/速度写入 manifest，也没有调用 reset、规划或运动接口。
- `candidate_reset_profile` 现在显式覆盖 29 个可动关节字段：8 个轮组、升降、左右各 7 个臂关节、左右各 2 个手指关节、头部 pitch/yaw；轮组和头部为候选零位，夹爪为候选开位 `0.04`，左右臂/升降保持前述配置值，底盘 planar 候选为 `[0,0,0]`。规范化候选状态 SHA-256 更新为 `b31ec46e67ea2eeefa5ca875d5a8da459ac8a73f49431d541f4996f6baf318b0`。
- `audit_openflex_l1_scene_target_supplement.py` 新增“关节集合完全相等且值有限”检查；源文件哈希和候选 hash 均通过。补充文件规范化 SHA-256 更新为 `eaf3c928f5638f8d5d39e8e85efaf23238c648a929e2ba01807b8a1ea34f34d5`。
- 验证：L1 相关回归（含 reset 来源一致性）`17 passed`，`py_compile`、`git diff --check` 通过；审计仍报告 `initial_state_resolved=false` 和 `formal_execution_allowed=false`。

结论：候选字段覆盖子任务完成（✓），但零位/开位仍是未验证候选，不是冻结 RobotState。下一步必须以确定性 reset profile 生成完整 `moveit_msgs/RobotState`（含 planar virtual joint transform），调用 `/check_state_validity` 覆盖无障碍及两类局部障碍后，才能审定初态；任何失败都保留为门禁证据，不得写 E1 observed 结果。

## 49. 候选 reset 状态的完整 PlanningScene 有效性审计（2026-11-23）

接第 48 节。本轮在隔离 ROS domain 83 启动只读 MuJoCo 状态源和不启执行器的单一 MoveIt `move_group`；没有发 reset、规划、控制器目标或运动命令。状态校验请求提交 manifest 中的 29 个物理关节候选值、全零速度及 `base_planar_joint` 变换，`group_name` 留空以请求 MoveIt 检查完整 RobotState；对 36 个条件逐个应用数字货架和对应局部障碍，再调用 `/check_state_validity`。

- 新增 `artifacts/l1_e1_candidate_initial_state_validity_20261123.json`，逐条件保存目标类别/数值、有效性和接触数，并记录 UTC 时间、ROS domain、manifest 原始文件 SHA-256、规范化补充 SHA-256、数字场景几何 SHA-256、候选状态 SHA-256。写入采用独占创建，拒绝覆盖既有审计文件。
- 实测 36/36 `valid=true`、总接触数 0；审计文件 SHA-256：`75d82cbdd67dd1b24c0359cfc6990706e62b2bc7518103d5e4284efabf752a0a`。结果只证明当前 MoveIt 模型对**手工构造的候选状态**在声明的合成货架/障碍 PlanningScene 中有效；它不是确定性 reset 后捕获的状态，也不证明场景几何经过标定、目标规则已审阅或任何 E1 求解成功。因此 `initial_state.status=unresolved`、`formal_execution_allowed=false` 保持不变。
- 验证脚本 `scripts/validate_l1_initial_state_moveit.py` 已支持审计文件写出；Python 编译、`git diff --check` 通过。结束时已发送 SIGINT 清理本轮 MoveIt 和 MuJoCo；MoveIt 在插件卸载阶段打印 class-loader 警告并以 SIGSEGV 退出，但查询已完成、ROS 进程检查无残留。该停机异常不影响已完成的有效性响应，但后续应单独调查干净停机问题。

结论：候选状态对所列 36 场景的有效性检查完成（✓），不能据此冻结初态。正式冻结前仍需审阅目标/障碍/容差规则，并通过获批的确定性 reset 实际捕获、哈希完整 RobotState；之后复核上述校验结果，再实现 E1 后端和正式批次。

## 50. E1 目标/障碍/成功门规则静态审阅（2026-11-23）

接第 49 节。本轮不启动 ROS/MuJoCo、不运行 IK/路径规划、不修改补充 manifest，新增 `scripts/audit_openflex_l1_rule_review.py` 对目标、货架源几何、相邻障碍和成功门做 fail-closed 算术核查。

- 通过项：目标四元数为单位四元数；low/middle/high 目标高度分别比对应数字货架板顶高 0.10 m；36 条目标均处于前后/侧向安全边界；补充文件中的 6 个货架碰撞体与 `sim_shelf_scene.yaml` 尺寸/位置完全一致；成功门明确要求碰撞检查的只规划路径并禁止 execution。
- 阻塞项：`far + adjacent` 的 6 条条件（3 个高度 × 2 个侧向）中，相邻盒中心 x=1.40、尺寸 x=0.08，范围为 `[1.36, 1.44]`；货架背板范围为 `[1.435, 1.485]`，因此存在 0.005 m x 向重叠。当前 `/check_state_validity` 的候选初态结果不能证明这个规则合理，因为它只检查初态而不检查障碍物之间的 PlanningScene 几何关系。
- 审计输出写入 `artifacts/l1_e1_rule_review_20261123.json`（SHA-256：`41fe8bd91a22b789f84d3394c4b5231438301286d56e9d541b771b3d84b90f06`），状态为 `blocked_pending_methodological_review`、`can_freeze=false`、`formal_execution_allowed=false`。新增规则审阅测试 2 例；与场景/来源相关回归共 **6 passed**，Python 编译及 `git diff --check` 通过。

结论：静态规则一致性核查子任务完成（✓），但发现的背板重叠必须由实验设计决定“允许障碍与货架相交”还是修改相邻障碍偏置/尺寸；本轮不擅自选择。E1 场景仍未冻结，初态仍为 unresolved，正式批次继续禁止。

## 51. 范围变更：收敛为已知地图任务（2026-11-26）

依据用户对毕业设计范围的最新决定，本项目不再验收未知地图建图、frontier 探索、PGO/回环或在线地图扩展。正式任务流程固定为：

```text
运行前建立并冻结静态商超地图
        ↓
加载地图并完成定位
        ↓
由货架静态几何生成合法观察位
        ↓
逐观察位导航 + RGB-D 搜索
        ↓
TargetObservation → 视觉抓取 → 已知交付台取送
```

本次范围变更不把 MuJoCo 的场景真值暴露给任务层。地图只允许包含货架、通道、墙体、交付台和静态碰撞几何，不得包含商品当前位姿、槽位坐标或 MuJoCo `object_id`。商品识别仍只来自 RGB-D、CameraInfo、定位 TF 和机器人自身状态。

已新增 `openflex_roboos_bridge/known_map_contract.py` 与
`openflex_thesis_experiments/config/known_map_profile.yaml`：

- profile 必须声明冻结的 `map` frame、地图版本、静态导航/点云/货架场景来源和交付台语义；
- profile 明确拒绝 `target_pose`、`nominal_pose`、`slot_coordinates`、`mujoco_object_id` 等先验字段；
- `SearchSkill` 在 `OPENFLEX_KNOWN_MAP_PROFILE` 启用时按冻结货架几何生成观察位，逐点调用已审计导航入口，再采集 RGB-D 并驱动 `ActiveSearch`；导航、观察和终止决策写入同一操作证据；
- 视觉候选找到后仍需通过独立视觉抓取后端，当前未接通的后端继续 fail-closed，不会因为已知地图模式而发出抓取运动。

相关 ROS-free 契约、搜索、工具面和运行时回归最终为 `112 passed`；另已通过 Python 语法编译和 `git diff --check`。本次没有启动 ROS、MuJoCo 或发送运动命令。历史 C2 未知地图审计记录保留用于追溯，但不再是当前任务的完成条件或实验分母。

## 52. MuJoCo 静态地图准备链实测通过（2026-11-26）

接第 51 节。本轮实现并实测了“先建图、后执行已知地图任务”的 MuJoCo 准备入口，
没有启动 frontier 探索。新增 `mujoco_mapping.launch.py`、mapping 专用 LIO 配置、
`drive_openflex_mujoco_mapping.py`、`run_openflex_mujoco_mapping.sh` 和
`audit_openflex_mujoco_map.py`；mapping launch 关闭 MuJoCo `map→odom` 真值 TF，只
保留模拟轮式里程计边，`map→odom` 由 FAST-LIO2 mapping mode/PGO 负责。默认场景明确
固定为 `retail_fixture_single_red_runtime_20261116_left_v9/scene.xml`，其静态拓扑是
两组货架（`shelf_group_1`、`thesis_shelf`）和两个交付台（`thesis_delivery_table`、
`counter_top_right`）；没有使用四交付台的 full fixture。

实测命令为 `./scripts/run_openflex_mujoco_mapping.sh`（ROS domain 83）。采集 profile
把测试商品移到扫描区域外，避免把商品当前位姿写进静态地图；底盘按 v9 上半场安全路线完成
5/5 个 waypoint，MuJoCo 环境接触审计全程无违规，PGO 收到 32 个关键帧并完成回环闭合。
`/pgo/save_maps` 返回成功，输出 `map.pcd`、`poses.txt`、patch、ScanContext 数据，
`pgo pcd_to_nav2_map` 生成 0.05 m 分辨率的 `map.yaml/map.pgm`，最终地图审计通过：
3D 点数 8,913，关键帧 32，2D 栅格为 176×109（0.05 m），manifest 中 `target_pose_used=false`、
`sim_object_identity_used=false`、`oracle_used=false`、`physical_verification=false`。

证据目录为
`local_dependencies/openflex_thesis/mujoco_maps/map_20261126_164006/`，其中
`3d/map_manifest.json` 记录各地图文件 SHA-256。该结论只证明数字仿真传感器链和
静态地图文件生成可复现；轮式里程计在 MuJoCo 中无噪声，不能替代实机 MID-360/SLAM
标定与实机定位质量报告。后续已知地图任务应加载冻结地图并做定位质量门禁，不再做
未知地图探索或在线地图扩展。

## 53. v9 known-map profile 冻结，C1 准备门开启（2026-11-26）

本轮将 v9 双货架/双交付台地图正式接入
`openflex_thesis_experiments/config/known_map_profile.yaml`：profile_id 为
`retail_known_map_l1_v2_v9`，map_version 为 2，引用 `map_20261126_164006` 的
`2d/map.yaml`、`3d/map.pcd` 和新的 `known_map_v9_scene.yaml`。静态场景按
`shelf_group_1` 与 `thesis_shelf` 分组，known-map contract 分别生成观察位，避免
把两组货架合并成一个观察面。

profile 审计结果：3 个静态资产均存在并已记录 SHA-256，生成 12 个观察位；target
pose、MuJoCo object identity 和 Oracle 均为 false。相关 known-map/active-search
回归 25 passed，Python 编译与 `git diff --check` 通过。

这标志着 C1 准备门开启，不代表正式 E1 批次已经开始。下一门禁是在 v9 冻结地图上
启动真实定位链，验证 `map→odom→base_link`、新鲜定位质量和 fail-closed 运动条件。
当前 `icp_registration` 尚未安装到 `install_v2`，所以不能把 profile 审计或 mapping
过程当作在线定位质量证据。之后仍需审定 E1 的 `far + adjacent` 障碍重叠，并把
`initial_state.status=unresolved` 的候选初态替换为确定性 reset 捕获的完整 RobotState；
在这些事项完成前不得写入正式 E1 observed 结果。

## 55. v9 mid360_link 地图重建，修正定位坐标系前置条件（2026-11-26）

接第 54 节。本轮确认旧 v9 地图使用 `body_frame=base_link` 的临时 mapping 配置，而
ICP/ScanContext 的正式地图约定是 `body_frame=mid360_link`；两者会使实时 MID-360 点云
与 PCD 地图坐标不一致，导致网格 ICP 不收敛。现已将 MuJoCo mapping 配置改为
`body_frame=mid360_link`，关闭 mapping 阶段的 base-link self-filter，并重新完成 v9
双货架/双交付台采集。

新地图证据目录为 `local_dependencies/openflex_thesis/mujoco_maps/map_20261126_185401/`：
5/5 waypoint、32 个 PGO 关键帧、回环闭合、3D 点数 8,902、2D 栅格 177×110、0.05 m
分辨率；地图审计通过且没有残留运行进程。已将 known-map profile 升级为
`retail_known_map_l1_v3_v9_mid360`、`map_version=3` 并指向该目录。

下一步重新运行定位质量门禁；只有 `/localization_quality` accepted/healthy 且
`map→odom→base_link` 由估计链成立后，才可继续 E1 初态/规则冻结和正式 C1 批次。

## 56. v9 mid360_link 定位复验仍未通过（2026-11-26）

接第 55 节。本轮使用新生成的 `map_20261126_185401`、PointCloud2 LIO 定位配置、
`laser_frame_id=mid360_link` 和 ICP 独立 overlay 进行静止定位复验；同时尝试了
地图首帧约 `-30°` 及等价的 `150°` 显式初始航向先验。

结果仍未通过：ICP 的 ScanContext 最优候选与独立候选距离间隔不足，进入 guarded grid
ICP 后 `best_rough` 未进入接受门，未发布 accepted `localization_quality` 或
`localization_ok`。LIO 节点已确认使用 PointCloud2，但短静止批次仍未形成稳定有效
odometry。全程没有底盘运动、Oracle 或抓取执行。

结论：地图 frame 修正已经完成，定位门禁仍保持 fail-closed。下一步必须做实时点云
与 PGO PCD 的外参/高度/裁剪一致性诊断，必要时重新生成与 localization/ICP 完全同源
的地图；不得通过放宽 ICP 阈值或跳过质量门伪造定位通过。C1 正式 E1 批次继续禁止。

## 54. v9 定位质量门禁首次实测未通过（2026-11-26）

接第 53 节。本轮将 `icp_registration` 在独立 `install_icp_v9` overlay 中成功编译，
加载 v9 `map.pcd`、32 个关键帧和 ScanContext 数据；MuJoCo bridge 关闭真值
`map→odom`，只保留模拟轮式里程计边，ICP 使用 `mid360_link` 点云和
`/swerve_drive_controller/odom`。

静止 v9 定位批次未通过质量门：FAST-LIO2 已切换到 PointCloud2 输入，但该短静止批次
没有形成可用的 `/fastlio2/lio_odom` 质量链；ICP 反复报告 ScanContext 最优候选与
空间独立候选的距离间隔不足，进入 guarded global grid ICP 后仍未收敛，没有发布
`localization_quality` accepted/healthy，也没有放行 `localization_ok`。全程未发送底盘
运动命令，未启动 Oracle，未执行抓取。

该结果说明“v9 profile 静态资产冻结”已经完成，但“加载地图并完成定位质量验证”仍是
C1 正式批次前的阻塞项。下一步需要固定地图坐标与初始位姿对齐、确认 LIO 在静止/运动
条件下持续输出有效 odometry，并让 ICP 的初始位姿、点云 frame 和 v9 PCD 坐标一致；
在定位质量门通过前不得启动 E1 正式批次或写入 observed 结果。

## 57. v9 冻结地图定位质量门禁通过（2026-11-26）

接第 56 节。本轮先诊断实时点云与 PGO PCD：实时首帧与保存的首个 patch 逐点一致，
但旧 `map.pcd` 在保存时用 `map_z_min=0.05` 裁掉了 MID-360 固定俯仰姿态产生的地面
回波。恢复该回波并保留 `mid360_link` frame 后，重新生成冻结资产
`local_dependencies/openflex_thesis/mujoco_maps/map_20261126_192955/`：3D 点数
21,252、32 个关键帧、2D 栅格 177×110、地图审计通过。PGO 配置已固定为
`map_z_min=-0.5`，后续重新建图不会重复该裁剪错误。

同时修复 `icp_registration` 连续质量门的坐标变换：ICP 输出是 `map→mid360_link`，
稳定性和安全门此前误当作 `map→base_link`，在静止时制造约 0.3 m/90° 的伪差异；
现在通过固定 TF 显式乘以 `mid360_link→base_link` 后再计算 base pose，`map→odom` 仍由
传感器结果发布。FAST-LIO2 正式使用 `/fastlio2` namespace 和 PointCloud2 定位配置。

最终静止质量批次使用 v9 场景、关闭 MuJoCo 真值 `map→odom`、无底盘运动、无 Oracle、无
抓取：FAST-LIO2 收到并输出 183 个 `/fastlio2/lio_odom` 样本；ICP 首次精配准分数为
`0.000914 m`，连续质量为 `inlier_ratio=1.000`、`p50=0.016 m`，连续验证 4/5 样本
通过，日志出现 `Localization HEALTHY: continuous_icp_staged_candidate_committed`；
探针收到 14 条 `localization_quality` 的 `accepted`，`localization_ok=true` 已放行。

结论：v9 known-map profile 已升级为
`retail_known_map_l1_v4_v9_mid360_floor`、`map_version=4`，地图加载和定位质量门禁完成。
这只完成 C1 的定位前置门，不等于 E1 场景/初态/预算已经冻结，也不产生正式任务成绩；
下一步按计划书冻结 E1 规则和确定性 RobotState，再运行四种全身求解对照实验。

## 58. E1 v9 场景、初态和预算冻结完成（2026-11-26）

接第 57 节。本轮将先前仍使用旧单货架坐标的 E1 草案迁移到最终 v9
`thesis_shelf` 几何，并把相邻障碍改为目标深度方向前向偏移 `[0.0, 0.04, 0.0] m`。
规则审计重新运行后，36 条条件全部满足目标方向、高度偏移、货架安全边界、源几何一致性和
plan-only/碰撞检查成功门；原先 `far + adjacent` 条件与背板的 0.005 m 重叠不再存在。

随后在 `mujoco_l1_e1.yaml` 确定性 profile 中调用 `/thesis_sim/reset_nominal`，等待关节速度
连续稳定在 `0.005` 容差内，捕获 29 个物理关节、底盘平面位姿和零速度状态。两次 reset 的
原始浮点差异小于 `4.64e-5`，按冻结精度舍入后状态一致；状态哈希为
`cf0861163d4530c69d2cde5caee9f526f6bd05721a12213587b62a1adb57fc08`。

正式文件为
`openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_frozen.yaml`，
其中 `status=frozen`、`formal_execution_allowed=true`，预算固定为 5 s、1 次规划尝试、最多
1000 个路径点，且执行门明确为 `forbidden`。冻结 manifest 审计通过；随后对 36 条条件逐项
装载 v9 PlanningScene 做初始状态检查，结果 `36/36 valid=true`、0 接触，证据为
`artifacts/l1_e1_frozen_initial_state_validity_20261126.json`。这一步完成了 C1 的 E1 冻结门，
但尚未完成协议要求的重复统计。

## 59. E1 四策略首轮 plan-only 批次（2026-11-26）

四种策略均在独立 ROS 域启动同一 v9 MuJoCo 场景和 MoveIt，显式绑定冻结 manifest 的
目标、初态、货架/局部障碍 PlanningScene、5 s/1 attempt 预算，并设置
`plan_only=true`，未启动控制器、底盘桥、抓取执行器或 Oracle。每个方法完成 36 条条件，
批处理没有 harness failure：

| 方法 | IK 成功 | 规划成功 | 结果文件 |
|---|---:|---:|---|
| `direct_full_space` | 0/36 | 0/36 | `artifacts/l1_e1_direct_full_space_20261126.json` |
| `hierarchical_no_route` | 2/36 | 1/36 | `artifacts/l1_e1_hierarchical_no_route_20261126.json` |
| `hierarchical_routed` | 24/36 | 24/36 | `artifacts/l1_e1_hierarchical_routed_20261126.json` |
| `hierarchical_no_analytic_correction` | 0/36 | 0/36 | `artifacts/l1_e1_hierarchical_no_analytic_correction_20261126.json` |

这些是冻结条件下的首轮实测观测，不是把失败改写成成功，也不是最终论文统计。按照
`l1_core_experiment_protocol.yaml`，E1 仍需每种方法完成 10 次重复（共 1440 条）并保留
逐条件失败阶段、耗时、路径点数和方法/场景/初态哈希后，才能判定 C1 核心实验完成。
