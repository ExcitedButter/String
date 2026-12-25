# Event 提案与纯日志

本入口接在主 Agent 对物理尝试输出的检查之后。它不调用模拟器、不调度模型，也不改原 runner/验收门槛。主 Agent 使用 [propose-physical-events](../.agents/skills/propose-physical-events/SKILL.md) 决定值得保留的窗口；完整输入/输出及命令契约见该 skill 的 [contract](../.agents/skills/propose-physical-events/references/contract.md)。

一次尝试允许零到多条 Event。接触、承载、形变、对干预的响应或有意义的持续关系都可成为提案，不要求固定事件类型和数量。原始采样持续保留，不因某段没有入选而删除。Schema 不由此入口生成，应在当前物体探索结束后结合失败、成功及设置差异归纳。

`event-input observation.json analysis_directory` 冻结一个显式物体的观测包，并生成无损序列去重的模型输入。观测包由现有后端或外部适配器提供；记录实际可得量，不假定固定物体几何。模型只选窗口和引用，不手抄物理数组。

`event-log analysis_directory proposal.json --workspace research --task-revision N` 验证提案及原始来源，保存纯日志，通过 `Workspace.register_events` 原子登记。没有 workspace 参数时仅生成文件；缺一个登记参数时拒绝。输入目录和所选提案固定后，不允许静默覆盖为另一轮答案。重新运行同样的登记只接受完全相同的记录；修改提案应创建新的分析目录。`receipt.json` 明示零条、仅落盘或已登记。错误返回非零，不伪装为零条成功。

纯日志沿用 `id/run_id/time_window_s/relative_time_window_s/participants/action/physics/provenance/missing_data/coverage`，增加格式标记和 `object_id`。`physics.channels` 为所选时间窗内全部已提供通道，不按提案引用裁掉其他量；单位、坐标系、力/状态时钟、null 和完整来源保留。提案 observation/why 等文字不进入日志。源文件完整性证明来源记录一致，不证明数据本身正确；意义与表述仍需主 Agent 复核。

在新候选注册时，用已有 `event_ids` 显式关联 Event，并保留实际 `run_directory`。候选不可变，不覆盖旧候选去补造历史。每个尝试的报告保留原有 PASS/FAIL/INCOMPLETE 范围；Event 登记不改变它们。终止尝试可分析其有效前缀，但必须标清时间覆盖和缺失。

本实现测试覆盖合成物体、未知物理量、重叠窗口、空提案、来源损坏、旧格式兼容、对象/版本错误、原子登记与恢复。合成测试不代表新物体迁移已验证。一般实验的数据和回执保存在外部任务目录；用户显式授权的七项物体资产与经验记录位于 `../../Objects/`，不作为新任务默认证据。

## 从 Event 归纳到物体资产

物体探索结束后，主 Agent 运行 `schema-input analysis_dir event1.json event2.json --facts facts.json` 冻结已有 Event 和实验事实；可用 `--prior` 提供本物体已有经验。读取冻结输入并按 `induce-physical-schema` 生成候选 `response.json`，再运行 `schema-save analysis_dir response.json asset_directory`。结果写入该物体的 `experience/`，包括 `events/`、`event-index.json`、`schemas/<schema_id>.json`、`schema-notes.json` 说明、`facts.json` 和引用校验回执。没有模型密钥、隐藏模型调用或自动物理重算。

`schema-save` 检查结构、冻结输入、Event 身份、样本范围、空值、数值统计和实验事实引用。结构或引用错误拒绝写入；重复保存相同内容允许，覆盖不同经验必须新建资产版本。主 Agent 仍需审查含义、因果强度、独立性和适用边界。只有候选经验落盘，不自动采用为真实世界结论。

`event-log` 和 `schema-save` 同时生成自包含的 `index.html`：可直接查看 Event 的观测窗口、完整通道曲线、选择理由、候选 Schema 及其证据链接。JSON 仍是不可变的数据记录；可读页面是从记录生成的展示，不把解释写回物理日志。已有目录可运行 `experience-report path/to/experience` 重建页面。曲线为显示使用保留极值的分箱，源 JSON 不降采样；缺失值和单位保留。Schema 数量由独立的、有证据支持的用途决定，没有一物一条或固定数量要求。

仓库中的七套物体目录为 `../../Objects/<case>/`，各自的 `asset.json` 描述最终重放资产及当前验证状态，`experience/` 与模型/轨迹属于同一物体身份。大体积轨迹在独立重放包中按同一目录合并；仓库中的路径描述不是“已验证可以重放”的证明。使用 `use-physical-schema` 按当前任务检查适用性，不从名称或展示标签推断已验证迁移。


每条 Schema 单独保存在 `experience/schemas/<id>.json`，不生成总的
`schemas.json`。集合层面的 method note、updates、unassigned_events 保留在
`experience/schema-notes.json`，里面没有 Schema 正文或索引。网页中每条 Schema
都链接到自己的 JSON。`schema-input --prior` 接受 `schemas/` 目录、单条 Schema
文件或历史批次输入；目录内所有文件及共享说明都会被冻结和校验。模型的
`response.json` 仍可作为批次输入，`schema-save` 自动拆分为单独文件。
