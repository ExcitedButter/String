---
name: agentic4d-harness
description: 查阅通用4D与物理交互研究的阶段入口、工具和科学验收接口；不规定项目管理或历史计划继承流程。
---

# 研究入口与科学契约

Main 根据当前用户目标自主安排研究。阶段与工具入口见 [PIPELINE](../../../docs/PIPELINE.md)，科学边界见 [AGENTS](../../../AGENTS.md)；不强制调用 Context、填写研究账本或继承历史下一步计划。

需要正式验收、物理冻结、采用或核对证据身份时，使用 [STATE_CONTRACT](../../../docs/STATE_CONTRACT.md) 的现有接口。实验执行保留原 runner、失败证据和恢复所需状态。可按需查询历史记录与 Cases；旧实验选择不自动成为当前约束。

物理尝试有可读输出后，按 `propose-physical-events` 在主 Agent 分析点选择零到多条有意义的完整过程；用 `event-input` / `event-log` 保留纯日志和来源。物体探索结束后按 `induce-physical-schema` 归纳候选经验，用 `schema-input` / `schema-save` 校验，按 `use-physical-schema` 应用。生成物写到该物体资产的 `experience/`；不逐积分步调用模型，不把日志登记或数值检查当科学采用。
