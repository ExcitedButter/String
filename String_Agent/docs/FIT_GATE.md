# 可用物理拟合与唯一离散物体模型

阶段入口按任务配置定义，见 [PIPELINE](PIPELINE.md) 和 [TRANSFER_GATE](TRANSFER_GATE.md)。保留独立辨识及MANO验证能力；新任务默认将物理初值和参数探索融入机器人研究，完整联合几何4D仍为入口。

## 机器人联合探索

`physics_workflow=joint_robot`、`require_mano_physics=false` 允许使用未最终冻结的物理候选进行 manipulation、interaction_transfer 或离线软体评价。每轮参数固定，动作与参数可在候选之间交替或联合搜索；不允许一段执行中偷偷更改材料。动作按任务效果优化，参数按真实视频的物体响应优化；模拟器内部力与任务成功不是材料实测证据。观测不足的量保留有来源的工程假设。

使用既有 `mode=physics_fit` Candidate 保存初值或参数候选，不需要先注册fit policy或单独执行fit。候选包含校准/target_4d的 `prerequisites`、实际 `artifacts`，并提供 `physics_model={parameters: file_record, discretization: file_record, model_files: [file_record]}`；网格也必须属于artifacts。它是探索定义，不自动宣称FIT_ACCEPTABLE。run spec 指定 `physics_candidate_id`、`physics_version=candidate:<id>` 和相应 `discretization_digest`，同时绑定机器人入口所需回执。

Runner复用 `H4D_PHYSICS_LOCK` 和初/末实际usage检查，锁文件status明确为 `EXPLORATORY_NOT_FIT_ACCEPTED`。探索机器人候选可采用为working；accepted/final仍要求选定冻结版本并以该版本完整验证，不能复用另一个参数版本的PASS。最终利用下面已有fit-policy/freeze-physics接口评价同一组数值并冻结，不需要另拍视频或增加独立执行阶段。`fit_datasets=[]` 时辨识source_datasets可引用目标视频；明确声明fit_datasets时仍严格限制来源。

旧任务缺省保留fit_then_freeze，已有冻结记录保持有效；更改任务配置需原有steer与依赖复核。冻结后再次探索参数仍需显式reopen，保留历史。

工程可用性、误差预算、自主审查与停止条件统一按 [QUALITY_TARGETS](QUALITY_TARGETS.md)。本页定义拟合特有的边界、冻结内容和可执行接口；“一套参数”指完整参数集合。

模型一致性约束：进入后续 MuJoCo 交互的只有一个选定的参考网格，节点数、单元数、连接关系和离散方式也必须固定。不同节点数的比较只能在冻结前做；不得在同一参数版本下重采样或更换网格。冻结不限制节点的动态位置，物体仍正常变形。

拟合入口应接收 [4D 的参考物体表面](OBJECT_GEOMETRY.md)及其观测证据，绑定必要的求解离散和映射，并固定该轮参数搜索使用的几何。物理候选 artifacts 与 model_files 要包括实际使用的参考表面、映射和求解网格；核对它们与 target_4d 交付是同一物体。不能用无关联的新模型替代原几何，也不能只复制旧哈希而不检查编译后形状。

## 何时允许前进

先声明可用性指标、上限、单位及依据，再比较拟合结果。依据来自观测精度、物体尺度、所选简单动作的关键形变和数值误差；没有跨任务通用的 loss 常数。应覆盖自由物体区域的形状误差、关键动态响应，以及数值变化相对该误差预算的影响。查看真实/模拟同视角视频，避免均值掩盖局部失败。一个已经达标的候选无需为了追求更低 loss 反复搜索。

硬底线是：动力学有限且稳定，物体尺寸/拓扑有效，抓持和释放边界传力正确。明显失真、持续穿透、错误边界或只靠驱动整个物体追踪观测，不能通过放宽 loss 达标。材料唯一性、极严格网格收敛、独立验证可仍有限制；逐项保留实际状态。`FIT_ACCEPTABLE` 仅允许继续工程交互，不等于这些科学结论全部 PASS。

`finite_stable_dynamics` 包含 [时间质量](TEMPORAL_QUALITY.md) 对非真实颤振的检查，`valid_geometry` 包含实际初始表面/尺寸核对，`valid_boundary` 包含输入与夹持相对运动、激活/释放检查；不新增只有名字的检查替代证据。刚度变化改善某个宽度不能证明原几何正确。

拟合期将人手简化为视频支持的局部完美夹爪：在声明的抓持区域和时段施加已知运动边界，物体其余部分仍由动力学演化；释放时解除该边界。抓持位置、时序、旋转约束和滑移假设明确记录，不要求此阶段重现真实手指如何产生夹持力。允许比较多组物体参数；桌面—物体摩擦等本阶段实际参与的接触量，可根据材料先验和拟合事件推断，有足够激励和辨识依据时纳入拟合。理想夹爪不提供手—物摩擦或真实抓持能力的辨识证据；后续操控按 [MANO 接触模型](MANO_OPTIMIZATION.md#接触模型与阶段切换) 建立实际手物作用。

## 冻结什么

冻结同时记录 observation_prerequisites 和对应原始证据哈希；改变上游观测版本后须重新审核绑定，不能直接沿用原冻结结论。

唯一参数 JSON 包含对象的完整有效定义：单位、质量/密度、尺寸/截面/静止度量、材料刚度和阻尼、摩擦/接触材料对及其先验。不可辨识的量注明固定假设。实现这些定义的模型构造器、静态资产及数值设置同时绑定文件哈希；初态、夹爪轨迹和机器人控制单独存放。不同事件允许有不同初态，禁止以初态名义改变参考尺寸、质量或材料。

接触参数注明双方材料和适用范围。冻结桌面—物体或物体自接触，不授权将相同参数用于后续人手或机器人指垫；禁止以维护参数一致性为由强制所有接触对象共享同一材料设置。引入新接触对象时完成对应工程设定与审核，并将实际配置纳入执行版本；不能因上游 fit 通过就声称该接触已经验证。

另有唯一 `discretization_path` JSON：`representation`、`node_count`、`element_count`、`mesh_path`、`collision_representation`、`numerics`。mesh_path 是一个非空参考网格文件，包含参考位置与连接关系（可为NPZ或明确的模型资产）；numerics 包含实际步长、积分器、求解器及相关设置。辅助碰撞资产与完整 include 依赖列入 model_files。节点数和单元数的语义分别说明，不能把段数误报为节点数。参考网格和离散清单都单独哈希绑定。

冻结后可以改变机器人动作、时序、控制增益和抓取候选，但不能改变物体参数，也不能把手物摩擦或求解器软度当作未记录的抓取旋钮。需要改变物理模型或数值实现时，明确重新打开拟合/审核，重新验证并发布新版本。旧实验保留原版本，不能和新版本混称同一模型的成功率。

## CLI 与文件约定

1. `harness.sh fit-policy research policy.json`：在正式以physics_fit执行观测评价前注册策略；不阻塞joint_robot初值与动作探索。JSON 包含当前 `task_revision`、`rationale`、`metrics`。每个指标是 `{maximum: 数值, unit: 单位, rationale: 依据}`。策略一旦注册不可原地改写。
2. 启动 fit、采用其候选、冻结时都需要当前 calibration 与 target_4d 回执。候选的 prerequisites 绑定这两个回执哈希，source_datasets 声明允许的拟合素材；拟合验收文件也须带相同 prerequisites。按现有接口注册 `mode=physics_fit` 的候选。它的 artifacts 必须包含参数 JSON、离散清单、选定参考网格、模型依赖和拟合验收证据。
3. `harness.sh freeze-physics research freeze.json`：包含 `task_revision`、唯一 `version`、`candidate_id`、`parameters_path`、`discretization_path`、`model_files`（path/role 列表）及 `evidence_path`。

证据 JSON 包含 `candidate_id`、已注册的 `policy_sha256`、参数文件的原始 `parameters_sha256`、离散清单的 `discretization_sha256`、参考网格的 `mesh_sha256`、`metrics`（与策略同名同单位）、`coverage`、`limitations`，以及 `checks` 中三个实际检查结果：`finite_stable_dynamics`、`valid_geometry`、`valid_boundary`。这些结果需要具体观测和实验支撑；布尔字段不替代科学检查。指标越界或硬检查失败会拒绝冻结。可用性评价必须对应这一个选定网格，不能用另一分辨率的低loss证明它合格。

所有 run spec 必须声明 `phase`；支持集合及需要冻结的阶段以 [h4d.physics_gate](../h4d/physics_gate.py) 的 `PHASES`、`FROZEN_PHASES` 为准。常规物理任务必须有 `workspace`，并匹配其当前 `task_revision`。physics_fit 要求已注册策略且尚未冻结。未显式绑定joint_robot探索候选的 `FROZEN_PHASES` 要求 `FIT_ACCEPTABLE` 及匹配的 `physics_version`、`discretization_digest`（读取冻结结果中的值）；已有离线评估的声明与结论范围见 [OFFLINE_BACKEND](OFFLINE_BACKEND.md#接入与阶段)。旧的仅参数冻结记录不够，必须重新审核网格后冻结。

[求解器迭代](SOLVER_EVOLUTION.md) 使用独立的 `solver_regression`，只接受固定的弦振动问题、指定执行器和两次拨弦轨迹。该结果只评价积分误差，不能用来通过物体拟合或机器人任务的门槛。

纯环境探测使用 infrastructure；它不能用于真实任务的抓取、模型调参或规避阶段检查。只读原始数据处理用 observation；执行接触动力学属于对应的物理阶段。所有这些物理实验均经 runner 启动，禁止改标签或直接执行来绕过条件。

注册后续 mano_replay/manipulation/interaction_transfer 候选时也填写 `physics_version` 与 `discretization_digest`；采用候选时再次检查活动版本与网格，旧版本不能冒充当前版本的成功。

后续 worker 使用以下接口，完整参数必须实际进入对象构造和模拟：

```python
from h4d.physics_gate import load_frozen_parameters, load_frozen_discretization, record_physics_usage
physics = load_frozen_parameters()
mesh = load_frozen_discretization()
# 从 mesh['mesh_path'] 加载唯一参考网格，不再重采样。
# 用 physics 构造模型，并从编译后的物体回读节点/单元数及实际numerics，更新mesh中对应字段。
# 核对实际连接关系和参考位置与冻结资产一致；全场景nbody不等于物体节点数。
record_physics_usage(physics, "initial", mesh)
# 执行动力学；节点可变形，物理参数、拓扑与离散方式不得改变。
record_physics_usage(physics, "final", mesh)
```

有有效覆盖项时，传入完整生效定义而不是抄原始输入。runner 检查参数/网格/依赖文件前后哈希、运行中任务与冻结版本状态，以及初末参数和离散声明。它不可能自动理解任意 Python 的全部内部状态；模型 adapter 仍须回读并验证编译后的物体，不能一边重网格一边报告旧清单。此接口是合作式科研约束，不是防恶意代码的安全沙箱。

`harness.sh reopen-physics research --reason '具体模型问题及证据'` 归档旧版本、清除活动冻结与策略、递增 revision，并使旧 final 失效。完成受影响的审核和必要拟合后只激活一个新版本。仅新增上游未使用的手物接触、且物体本体与原拟合条件未变时，可复用经核对仍有效的拟合证据，不要求重新搜索物体参数；仍须按当前 revision 和冻结接口重新绑定证据。任何 steering 导致 revision 变化，也必须重新审核冻结版本；不得沿用过期实验 spec。
