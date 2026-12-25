# 状态、证据与有限实验契约

本页定义科学验收、冻结、正式采用和实验执行的接口，不规定 Main 的项目管理流程。日常研究安排、方法选择和恢复由 Main 自主完成；不要求逐轮登记想法、调用 Context 或维护下一步计划。需要这些科学接口时，以下身份、证据和失败语义仍完整适用。

所有 JSON 拒绝 NaN/Infinity。状态写入使用同目录临时文件、fsync、原子替换和 advisory flock；代码使用同一 canonical state 文件完成一次事务，不拆成容易半写入的 task/decision/pointer 多文件事务。锁可防同时使用此 API 的写入，不是访问控制；手工绕过 API 仍能破坏约定。网络文件系统的锁/耐久性仍受服务器实现约束。

## 范围与 revision

`scope = {object_id, mode, aspect, time_window_s}`；mode 为 `reconstruction_4d|physics_fit|mano_replay|manipulation|interaction_transfer`。窗口为 `[start,end]`，非时间 claim 用 null。scope 当前使用精确匹配，不自动将多个部分片段拼成完整通过，也不推断不同 aspect 的包含关系。

task 至少有 objective、object_id、mode、deliverable_claims。初始化时允许 claim 空列表用于尚待明确的交付，但不能把空列表采用成 final。一次任务的 final 绑定当前模式的一项候选，可包含多个产物和多个方面；跨模式研究保留父候选 lineage，在后续模式注册实际执行结果，不能把几何候选原封不动认证成动力学候选。

调用 `steer` 时保存原话、解释、scope、kind、supersedes，并递增 revision。实际已登记目标/约束和科学绑定的变更使用该接口；日常方法或搜索选择不要求逐条 steering。目标修改需要 `goal_change`；`local_acceptance` 要明确窗口；`branch_stop` 要 branch_id。task_patch 只显式更新 objective/mode/object_id/deliverable_claims/constraints/pipeline；它是字段替换，更新 constraints 或 pipeline 时应保留仍有效的条目。ledger 不根据自然语言自动推断授权。

示例 `examples/steering.json` 表达局部接受，既不改变主目标，也不隐式允许 attachment。验收历史保留；新 revision 清空旧 final 指针，采用前重新核对。

## 候选与报告

```json
{
  "id": "candidate_003",
  "parent": "candidate_002",
  "task_revision": 4,
  "mode": "interaction_transfer",
  "question": "改变指腹朝向是否保留材料交接？",
  "identity": {"model": "sha256或不可变版本", "inputs": "manifest身份", "code": "源码身份", "config": "配置身份"},
  "artifacts": [{"path": "/actual/path/final_trajectory.npz", "role": "final_trajectory"}]
}
```

注册时对实际文件记录绝对路径、大小和 SHA256，不复制大文件。physics_fit 的任何采用都先核验联合 4D；MANO 正式采用还需完整物理执行结果，接口见 MANO_OPTIMIZATION.md。候选 ID 不可覆盖，修改后的产物注册新候选；采用前重新验证文件。identity 的覆盖范围由主线程定义，API 不会发现漏掉的纹理、include 文件或控制器代码。

```json
{
  "id": "verification_003_geometry",
  "candidate_id": "candidate_003",
  "task_revision": 4,
  "artifact_digest": "从已注册候选读取",
  "claim": {"object_id": "specimen", "mode": "interaction_transfer", "aspect": "passage_geometry", "time_window_s": [12, 13]},
  "status": "PASS",
  "checked": ["实际检查的相机、时间、材料、测量和判据"],
  "evidence": [{"path": "/actual/path/independent_check.json", "role": "raw_check"}],
  "unknown": ["未验证原生动力学"]
}
```

报告状态为 PASS、FAIL、INCOMPLETE、NOT_APPLICABLE。旧 revision 报告可以登记作历史，采用必须是当前 revision、同一候选/产物、同模式的 PASS。`working` 不要求 PASS；`accepted` 仅代表报告 claims；`final` 需要 task.deliverable_claims 全部精确覆盖。主线程负责科学真实性和非退化判断；ledger 只检查明确可机械核对的范围与身份。

事件记录 id/time_window_s/participants/material_regions/relations/source/epistemic，允许事件重叠。epistemic 为 observed、user_confirmed、inferred 或 model_predicted；没有隐含状态切换次数计算器。

新 `pure_physical_event/v1` 使用 `event-input` / `event-log` 生成和登记。原始物理通道完整保留，提案理由单独保存；跨运行不通过相同时间戳关联，使用显式 `candidate.event_ids`。Schema 通过 `schema-input` / `schema-save` 核对证据后存入物体资产的 `experience/`，见 [EVENTS](EVENTS.md)。

`data-role` 保存事件训练/开发/留出历史；训练或开发数据不能重新标成独立留出。它不能自动发现不同 event ID 实际是同一采集，也不能检测人已看过但没有登记的数据；主线程按完整采集/事件维持来源关系。

## 按需证据

`bash harness.sh context research --purpose resume|diagnose|plan|verify --candidate <id>` 是可选的只读检索，不是启动、诊断或昂贵实验的前置步骤。它读取 canonical State，不新增账本或长期缓存。默认每类最多 5 条、返回 JSON 至多 16384 UTF-8 字节；`--limit`、`--max-bytes` 可调。原始文件和 State JSON Pointer 留作后续读取，`omitted` 明示裁剪；被省略的验收证据不能按已通过处理。历史计划、控制设置与诊断假设不因被返回就成为当前指令。

- resume：任务、工作/最终指针、相关候选、报告、采用范围及显式关联的运行与进度。
- diagnose：指定候选及有界 parent 链、其报告，并在原报告数量上限内补最多两份相关 FAIL：明确 model/mode 与冻结绑定一致，共享父候选或明确 inputs，且同对象/模式的 claim 时间窗重叠。这只是诊断关系，不证明物理实验可比。按 claim 时间窗或 `event_ids` 定位事件；`--terms slip geometry` 等显式症状按关键词命中数检索原 Cases，带引号的英文短语也分词，不要求全部词命中同一案例。applicability 仍需 Agent 对证据核对，匹配仅产生竞争假设；实际接口由 `queries.resolve_query` 检查，所需数据和模型支持未知时不宣称可执行。
- plan：上述历史及 `--spec proposed.json` 的物理身份对照、成本。不同 code/model/参数/初态/控制/种子等不能共享结果；缺身份返回 Unknown。Identical Experiment 是完整**声明身份**一致，仍需当前文件、运行环境和正式门槛核验；Comparable Experiment 列明共同量与差异，Related Failure 只提供失败线索。任何分类均不阻止 replication、对照或重新验证。
- verify：所选候选的当前 PASS、未被已返回证据覆盖的 deliverable claims；仍须运行原 adopt/freeze/runner 的完整验收。

`current_valid` 仅表示选中证据文件及声明的候选/报告/当前冻结版本绑定核对通过，不代表科学真实性或完整 Stage Gate 已通过；`historical_only` 不授权当前结果复用；`unverified` 含身份或验证预算未知；损坏／失配为 `unavailable`。历史 FAIL 可作诊断，旧 PASS 不当当前通过。旧几何候选可以得到当前重验报告；fit、冻结版本和 mesh 保持原验收语义。事件 source 没有通用文件身份保证，observed/inferred 等 epistemic 原样保留，不因时间重叠变成已验证关系。既有 physics_policy 是否仍被 gate 执行按现有代码展示，不新增 revision 规则。

默认只核验所选文件，累计 `--verify-bytes` 上限为 64 MiB；单次请求内相同文件身份不重复哈希，超预算为 unverified。不遍历任务目录寻找 run：可在现有 Candidate 上选填 `run_directory`（当前任务内的绝对目录）和 `event_ids`，它们不是采用授权。run.json/spec.json 给出已有状态、计时和输出成本；未关联的运行/干预/物理结果为 unknown，进程存活不代表数值推进。若完整物理身份需要比较，可在已有 identity 中明确 initial_state/controller/seed/parameters/numerics/backend/environment，files 保留真实 SHA256 与 bytes；不补写或推断旧记录。材料区域来自已登记事件，不生成新材料映射。

检索先检查整批文件是否能在哈希预算内完成，超预算不做无效的部分校验。plan 对照使用一致的显式输入、冻结模型/网格/参数和实际前置依赖；本次运行生成的 lock 文件由其完整 gate 定义代表，未知附加文件不忽略。默认裁剪优先保留所选报告及相关 FAIL、一个相关 Case；长 checked/unknown 的节选标记 `summary_only` 并保留原报告引用，节选 PASS 不计入完整 claim 覆盖。大小限制极小时仍可能省略这些内容，以 `omitted` 和原引用为准。

`evidence_key` 包含本次相关内容和验证结果；同 revision 新增相关 Report 会改变结果。选择复用摘要时，应核对其问题、候选和相关证据是否仍适用；它不是跨请求有效性缓存，正式采用始终重新验证。不要求因每个报告新增或每次 rollout 自动检索或启动 LLM。

`scripts/start_codex.sh TASK --prompt TEXT -- <codex exec flags>` 直接把用户目标交给单一 Main Agent，不调用 Context、不读取 Workspace，也不附加历史摘要或下一步计划；保留传入的模型、权限、环境与 CLI 退出码。缺失或损坏的历史 State 不阻止启动，正式实验仍需通过原科学门槛。脚本不接管已有会话、外部 writer、TUI、调度器或任务自定义恢复循环；已有隔离任务不会自动切换。Context 查询本身不申请 GPU、执行物理查询、启动实验、修改状态或自动采用 checkpoint。

## Runner

实验启动还必须通过 [物理阶段入口](FIT_GATE.md)：所有 spec 声明 phase，科研实验绑定 workspace/revision；joint_robot机器人探索绑定显式物理候选，旧路径和最终采用绑定唯一的FIT_ACCEPTABLE版本；每轮仍核对实际参数、网格、代码与观测身份。

用 `scripts/native_spec.py --out /external/path/spec.json` 生成合成原生算例的完整 spec。必要字段 question、argv、cwd、phase、task_revision、identity、files、expected_outputs；研究实验另需 workspace 与任务 profile 的依赖，见 TRANSFER_GATE.md。`files` 列出本次相关代码/输入/配置，由 runner 在前后核对。预期输出路径必须位于新 run 目录下，不能通过 symlink 指向旧文件，文件不能为空；JSON 可要求字段及 `required_values`；NPY/NPZ 禁止 pickle、空数组和非有限数值。完成后 `inspect-run` 再核对已记录产物哈希，损坏/丢失时返回 artifact_integrity_failed，同时保留原 recorded_status。

worker 使用 `H4D_RUN_DIR`，如需进度，原子写 `progress.json`，至少含单调推进的 `step`，可附 sim_time_s/iteration/objective 等。stdout 活跃不充当进度。设置 stall_timeout_s 必须同时指定 progress_file；超时由实验明确选择，没有通用隐含截止时间。wall_timeout_s 和 min_progress_step 可选。

runner 保存完整 stdout/stderr、启动和结束时间、真正退出码、输入/输出哈希、host/boot/PID/start_ticks。正常退出仍可能因输出丢失/损坏或输入被改动判 invalid。失败产物可留下，但不当成功结果。终止时仅处理自己创建的 process group，不按进程名杀其他任务。

监督进程被 SIGKILL/掉线后无法凭空补获退出码。`inspect-run` 返回 running、orphan_running、interrupted_unknown_exit 或 remote_state_unknown；只读，不自动重跑、不接管别人的进程。恢复需查原节点/调度器/输出并创建新 attempt。远程后台任务、MPI/Slurm 脱离进程组、跨节点控制器应另加相应 job adapter。

CLI 退出：0 成功返回；1 实验失败或比较 FAIL；2 输入/调用错误；3 查询 unavailable。内部字段可 unavailable 而整体摘要仍成功，例如载荷矩可算但压力缺面积。

机器人joint_robot探索复用已有physics_fit Candidate及其physics_model，不另建物理账本；每轮参数身份、working与最终采用边界见 [FIT_GATE](FIT_GATE.md#机器人联合探索)。
