# 阶段与按需读取

已定义机器人模型和场景的人形短仿真直接用 `bash harness.sh humanoid new "$SW_OUT/my-task" --task-id my-task`，或在 `new` 中选 `--profile humanoid_short`。按[人形任务说明](HUMANOID.md#新建人形短任务)准备输入，然后通过共享有限实验执行器运行。其证据覆盖命名驱动和物理复核，不能替代原有的人手迁移、物体拟合或实机验收。下面的采集与迁移流程适用于相应的研究任务。

默认同一 RGB/左右 IR 采集平台、双手 MANO、双臂 YAM box＋Sharpa。任务指定允许输入、目标片段、拟合事件和资源；素材不等于所有片段都要处理。输入审计同时确定开发/留出用途和用户验收范围。

## 默认完整流程

按下表顺序推进；到达当前阶段才加载对应方法。资料检索、依赖准备可以提前，正式阶段依赖不能跳过。

| 阶段 | 核心交付与边界 | 当前阶段读取 |
| --- | --- | --- |
| 标定 | 核验当前外参、时间、尺度和 RGB/IR 对齐；匹配且有效的内参可复用 | [CAPTURE](CAPTURE.md) |
| 参考物体与联合几何 4D | 从无遮挡静止时刻的多视角点云/图像建立或核验可用的 surface mesh，可与 MANO 和物体动态联合重建交替改进；交付关闭动力学、碰撞检测和响应的完整 mesh 回放 | `multiview-reconstruction`；[OBJECT_GEOMETRY](OBJECT_GEOMETRY.md) 定义资产与回放，[JOINT_4D](JOINT_4D.md) 定义联合方法与用途质量；需要选型时按需调用 `hand-model-selection` |
| 物理初值 | 接收同一参考几何，结合材料调查与观测确定初值、未知量和求解离散；不要求另拍fit视频 | `object-physical-identification`；[FIT_GATE](FIT_GATE.md)、[OBJECT_RESEARCH](OBJECT_RESEARCH.md) |
| 机器人动作与参数优化 | 核验装配与世界注册，以明确的物理候选进行机器人探索；动作按任务结果优化，参数按真实观测优化 | `interaction-transfer`；[YAM_BOX_SETUP](YAM_BOX_SETUP.md)、[PHYSICAL_IDENTIFICATION](PHYSICAL_IDENTIFICATION.md) |
| 选定与完整验证 | 采用一个经观测评价的物体版本，固定模型、参数和数值设置，从一致初态完整验证选定控制及释放 | [FIT_GATE](FIT_GATE.md)、[TRANSFER_GATE](TRANSFER_GATE.md) |

手物关系和拟合事件观测属于同一个 `target_4d`，不另设关系阶段；观测验收不需要未知物理参数。所有 fit 的启动、采用、冻结均需它。旧回执不能自动放行；恢复时保留有效证据，仅复核受影响依赖，不无故重搜参数。回执字段、哈希和入口集合只在 [TRANSFER_GATE](TRANSFER_GATE.md) 定义。

## Profile

| profile | 范围与依赖 |
| --- | --- |
| reconstruction | 标定与重建，不授权 fit 或操控 |
| physical_identification | 标定、物体/真实边界联合观测、fit 与冻结验证；不虚构 MANO |
| robot_manipulation | 非人手机器人任务，按配置使用固定模型或联合探索，需setup |
| human_object_transfer（默认） | 完整人手几何4D到机器人；新任务默认joint_robot，旧配置保留原含义 |

新建 human_object_transfer 任务显式设置 `physics_workflow=joint_robot`、`require_mano_physics=false`，`fit_datasets=[]` 时允许目标视频提供辨识证据；完整人手联合4D检查保留。现有任务缺省仍为 `fit_then_freeze`、`require_mano_physics=true`，不静默迁移。可显式选择先fit或MANO物理验证；MANO工具和原验收完整保留。任务配置变更走既有steer/版本复核，不改历史回执。非人手profile按实际参与者审核联合观测。

## 意图转录与机器人自由度

素材审查时在已有TASK.md/objective/constraints中简短区分：视频中发生了什么、用户要求机器人实现什么、哪些解释尚不确定，并引用相应视频窗口。默认只保留目标、必要折叠/拓扑关系与最终形态；只有用户明确要求或任务含义确实依赖时才保留先后关系。人类双手分工、抓点、材料节点、手型、路径、速度及准备动作不自动成为机器人限制。

例如“按示教折叠关系完成两次折叠并形成对应末态”，不等于复刻每次抬手或同一条轨迹。Main可换手、换抓点、先整理或回退；不能只数两次动作就宣称折叠关系成立。开始机器人阶段和主要策略变化时核对当前意图，使用已有计划/结果说明预期物体变化与实际效果；正常局部搜索不逐rollout重读整段视频、检索历史或调用额外LLM。短段先检验当前修复，有效后延长，最终保留完整验证。不新增管理账本或通用数值门槛。

## 跨阶段问题

| 当前问题 | 入口与唯一详细定义 |
| --- | --- |
| 科学记录、冻结与验收接口 | `agentic4d-harness`；[STATE_CONTRACT](STATE_CONTRACT.md)，不规定项目管理或历史计划继承流程 |
| 够用标准、停止条件与自主验收 | [QUALITY_TARGETS](QUALITY_TARGETS.md)；轨迹/播放/动力学颤振的检查方法在 [TEMPORAL_QUALITY](TEMPORAL_QUALITY.md) |
| 接触、材料状态、截面或局部响应 | `interaction-evidence`；[SIMULATOR](SIMULATOR.md) 与 `registry/capabilities.json` |
| 物理尝试结束后的过程记录与经验 | `propose-physical-events` → `induce-physical-schema` → `use-physical-schema`；[EVENTS](EVENTS.md) |
| 首个失败或任务停滞 | `diagnose-failure`；按问题补相关查询 |
| 当前候选的具体 claim 验收 | `verify-stage`；只读该模式的契约和实际证据 |
| 新接口或观察器 | `agent-tool-interface-adaptation`；不将物理模型改变混入日志改造 |
| 按给定手部动作调用独立软体求解器 | [OFFLINE_BACKEND](OFFLINE_BACKEND.md)；冻结后端与物体，离线证据不代替有限驱动执行 |
| 高成本代码、实验变慢或产物膨胀 | [EFFICIENCY](EFFICIENCY.md)；编码成本、测量口径、性能对照和清理依赖 |
| 已启用的只读效率审计 | [DELEGATION](DELEGATION.md)；Main 保持研究与采用职责 |

这些入口供选择，不要求每次全部读一遍。已读且未变化的文档无需反复加载；证据不足时补相关窗口，而非倾倒历史日志。
