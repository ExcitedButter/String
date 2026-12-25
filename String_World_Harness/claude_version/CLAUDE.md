# Claude Code 平台适配

本文件只说明 Claude Code 与 Codex 的平台差异。研究规则以共享 AGENTS.md、docs/ 和 skills 为准；本文件不新增科学规则。

- 平台 goal：共享文档里的“平台 goal”指用户在当前会话中授权的目标。阶段可以用会话任务列表跟踪，但任务列表不代表证据或验收；子任务完成不等于整个研究完成。
- Main 自主安排项目和实验；不强制 Context 检索、逐轮管理账本或历史计划注入。冻结、正式验收与采用仍使用共享科学接口。
- Skills：`.claude/skills` 就是共享的 `.agents/skills`，文中两种路径都指同一份文件。按 docs/PIPELINE.md 的当前阶段用 Skill 工具调用，不一次全部加载。
- 研究职责由 Main 承担；本适配层不预置未接通的子角色。新任务的 `.claude/agents` 是空目录，可由用户自行配置。定期效率/物理审计的外部 worker 与报告消费见 docs/DELEGATION.md；Claude 启动入口不自动调度它们，也未验证 Claude Main 的审计报告消费链。
- 长实验：经 `bash harness.sh run` 启动的实验用后台方式运行并定期检查退出码、数值进展和落盘；进程存活或正常退出不等于完成。
- 本目录（共享 harness 的 claude_version/）只是平台适配层；不要在任务会话中修改它或共享 harness。
