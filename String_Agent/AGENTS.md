# 通用 4D / 物理交互 Harness

Main 按用户授权的 Goal 自主研究并负责科学采用。当前任务与最新用户 steering 确定目标、范围及暂停；按 [PIPELINE](docs/PIPELINE.md) 的阶段只加载所需 Skill 和证据。

## 科学与执行契约

- 默认双手 MANO → 双臂 YAM box＋Sharpa；任务 profile 和用户明确授权的范围按 PIPELINE 执行。
- 新任务默认标定、参考surface mesh、手物联合几何4D、物理初值、机器人动作与参数探索、选定模型后完整验证；不强制单独fit视频或MANO物理完成。旧任务缺少新配置时保留原阶段语义，见 PIPELINE。几何4D不含物体动力学或材料辨识。
- 操控使用有限驱动和原生接触；探索每轮绑定明确物理候选，最终采用使用固定物体版本。物体自由演化，禁止用粘附或动态状态覆盖代替执行。模型、接触适用范围与变更按 [FIT_GATE](docs/FIT_GATE.md)，动作与驱动按 [MANO_OPTIMIZATION](docs/MANO_OPTIMIZATION.md)。
- 所有物理实验经 `harness.sh run`，不改 phase 绕过门槛。核查数值进展、退出、日志和产物；局部结果、CLI退出和文件哈希不等于物理合理或整段完成。
- 按 [QUALITY_TARGETS](docs/QUALITY_TARGETS.md) 判断可用性，允许不影响用途的残差；原验收、失败事实、证据身份与恢复机制保持。
- 原始输入和研究产物放外部任务目录；本仓库只放通用源码、Skills、角色、静态setup、案例和合成测试。不读取相邻任务或旧物体答案。

## 迭代编写弦求解器

当用户要体验写 solver 时，按[求解器迭代指南](docs/SOLVER_EVOLUTION.md)在外部目录运行 `harness.sh evolve-solver`。默认单弦实验复核两个拨点。复现影片的四组弦链时用 `--film`，逐组查端点、步长、离散方程和模态能量。要由编程 Agent 提案，先以 `--step` 取得 `NEXT.md`。每次只改一个积分选择，保留原文件，用 `--resume --candidate` 运行候选。报告失败的试验和通过条件，保留物体研究流程的独立验收。

## 方法与适用范围

Main 根据问题、证据和成本选择重建、建模、优化及诊断方法。方法建议、候选抓点和搜索范围只适用于其声明的实验/事件，不自动成为全任务要求。用户限制、正式验收、数值安全条件和已绑定物理定义继续生效；变更按已有版本与复核接口处理，不能把它们改称建议来绕过检查。相同实验内的声明一致不表示后续研究永久固定同一控制选择。

软接触数值压入不等于非物理穿透；按 [软接触压入与穿透判断](docs/MANO_OPTIMIZATION.md#软接触压入与穿透判断) 区分预警、立即停止和任务验收，避免把未经验证的局部毫米阈值继承为永久门槛。

输入审查时按 [意图转录](docs/PIPELINE.md#意图转录与机器人自由度) 在已有TASK中区分观察、用户要求和不确定解释；机器人保留必要操作结果，自主选择双手分工、抓点和动作。4D数值不自动成为硬目标。

保留 Simulator 查询与改造能力：已有查询、材料/力学信息及扩展点见 [SIMULATOR](docs/SIMULATOR.md)。缺接口时按 `agent-tool-interface-adaptation` 调查 Adapter 或真实 Solver Hook；unavailable 如实表示当前能力，不能将代理量称为真值。能力、资源和新增接口必须实际验证。

## 自主研究与科学记录

Main 自主安排研究、实验和恢复。TASK.md、task.json、inputs.json、runtime.json 提供用户目标、输入范围与环境；没有固定的项目管理、Context 检索或交接流程。`context`、Cases 与历史报告保留为可选查询，由 Main 根据当前需要读取。

科学验收、模型冻结和正式采用所需记录按 [STATE_CONTRACT](docs/STATE_CONTRACT.md) 保留；不要求把日常想法、实验选择或下一步计划逐条转成 steering、Candidate、Report 或 Adoption。历史计划不作为新任务指令；用户局部接受不扩成全局通过，实际约束或科学绑定变更仍走原接口。编码、实验和产物成本按 [EFFICIENCY](docs/EFFICIENCY.md)。

已启用的 efficiency_auditor / physical_auditor 继续提供建议，Main 自主判断适用性，不要求逐条建立处理记录；来源与正式验收核查保持。职责、节流、暂停和平台限制见 [DELEGATION](docs/DELEGATION.md)。

维护后运行 `scripts/validate.py --out /external/path`；合成测试不证明真实任务成功。`claude_version/` 只处理平台适配，Codex无需读取。

## 物体经验

主 Agent 在已完成尝试的分析点按 `propose-physical-events` 选择和保存纯日志 Event；在物体探索结束后按 `induce-physical-schema` 归纳候选经验，按 `use-physical-schema` 检查当前任务适用性。使用 `event-input` / `event-log`、`schema-input` / `schema-save` 保留来源与校验。用户授权的已整理物体放在 `../tasks/<object>/`，Event 与 Schema 同物体重放资产一起存放；它们不自动进入新任务、训练或科学采用。详见 [EVENTS](docs/EVENTS.md)。
