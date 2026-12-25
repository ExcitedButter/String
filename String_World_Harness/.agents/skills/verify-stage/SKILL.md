---
name: verify-stage
description: 对指定候选和具体科学或交互claim核查最终证据与覆盖，生成有范围的PASS、FAIL、INCOMPLETE或NOT_APPLICABLE报告。
---

# 有范围的验证

绑定 task_revision、candidate_id、artifact_digest、claim scope 和最终产物身份，接口见 [STATE_CONTRACT](../../../docs/STATE_CONTRACT.md)。亲查证据，不能只接受实现者摘要。最后的投影、拼接或重采样改变结果时须检查最终版本。

只读当前 claim 所需契约：

| claim | 核对依据 |
| --- | --- |
| 联合 4D | [OBJECT_GEOMETRY](../../../docs/OBJECT_GEOMETRY.md) 的参考表面与完整纯几何回放；[JOINT_4D](../../../docs/JOINT_4D.md) 的共同状态、几何边界、用途质量与拟合观测 |
| 物理 fit | [FIT_GATE](../../../docs/FIT_GATE.md) 的同一几何/离散、实际边界和冻结条件；[PHYSICAL_IDENTIFICATION](../../../docs/PHYSICAL_IDENTIFICATION.md) 中数值、辨识性与独立验证分别报告 |
| MANO 交互 | [MANO_OPTIMIZATION](../../../docs/MANO_OPTIMIZATION.md) 的实际驱动、按阶段的任务事件、完整执行与释放；局部稳抓或模拟时间增长不等于任务完成 |
| 机器人迁移 | [TRANSFER_GATE](../../../docs/TRANSFER_GATE.md) 的依赖、真实装配与执行；IK 可达和动力学成功分开 |

接受/停止依据 [QUALITY_TARGETS](../../../docs/QUALITY_TARGETS.md)，时间审查依据 [TEMPORAL_QUALITY](../../../docs/TEMPORAL_QUALITY.md)。核查原始多视角、真实时钟、最终回放及覆盖；记录实际观看方法与盲区。哈希和布尔回执只验证声明的身份/结构，不自动证明几何、物理或交互正确。

明确反例报 FAIL，关键证据不足报 INCOMPLETE，不适用需解释。保留旧诊断和失败；用途变化在新 claim 下重评，不倒改阈值，不把局部用户接受扩成整段科学结论。

输出 task_revision、candidate_id、artifact_digest、claim、status、checked、evidence、unknown；每项结论限于实查对象、模式、方面和时间。平台 goal 完成及候选采用由主线程决定。
