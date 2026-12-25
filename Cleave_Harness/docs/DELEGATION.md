# 定期效率与物理审计

研究、诊断、实现、科学验收和采用由 Main 使用现有 Skills 与工具完成。仓库预置 `efficiency_auditor` 与 `physical_auditor`；它们提供有证据的建议，不承担另一条研究或续跑路径，不创建 goal、不继续委派。

## 实际入口与调度

用户启用相应审计且当前任务的已有监控循环已接入时，每30分钟最多调用每个启用角色一次，顺序调用两个入口，不另建调度层：

```bash
python -B scripts/efficiency_audit.py --task /absolute/task --once
python -B scripts/efficiency_audit.py --task /absolute/task --once --kind physical
```

同一脚本按 `--kind` 加载角色配置；省略时保持原效率入口和输出不变。固定使用 GPT-6.1 Sol、xhigh reasoning、ultrafast 启动独立 Codex worker，不是原生 collaboration 子线程。新任务的 `start_codex.sh` 不自动安装或启动定期监控，只有角色文件或 CLI 测试不代表定时审计已启用或 Main 已消费报告。

每个角色有独立锁和30分钟节流，单次执行有超时；失败记录后等下一周期，不积压补跑。两种审计的锁不会互相阻塞，跨角色顺序执行由已有监控循环负责。任务明确暂停、完成或到达硬预算时不启动审计；Main 的用量限制不改变其 goal，也不必阻止独立 Sol 审计。启动指针没变不证明日志、视频或控制代码没变，不能仅按指针跳过审查；reviewer复用仍适用的已有结论。

## 分工

`efficiency_auditor` 检查重复计算、I/O、初始化、诊断与等待成本。`physical_auditor` 检查当前事件与原视频/4D reference的动作意图、额外动作是否解决实际限制，以及下一实验是否回应接触、载荷、滑移、驱动或上游状态证据。物理审计不要求逐帧复制或完美重建，不新增力阈值、硬件限制或阶段门槛；遵守 [MANO动作与驱动契约](MANO_OPTIMIZATION.md) 和 [机器人约束](YAM_BOX_SETUP.md)。引用核查只能确认来源文字存在，不能证明视觉判断或因果结论正确。

## 审查与消费边界

启动快照只提供当前运行入口和简要状态。审计可自主使用工具追查当前任务、明确引用的 scratch 输出和通用源码，物理审计还可查看 inputs.json.datasets 中明确登记的原始视频和元数据文件，不放开原始文件父目录；不设日志读取量或发现条数的硬上限。不读取其他物体或对照答案、凭据。不得运行实验、停启进程、清理产物、修改源码、候选、控制、物理参数、求解器、冻结或验收。

当前 Slurm 入口沿用已授权的执行权限，只读职责由角色指令约束，不提供操作系统只读隔离。不能把角色配置中的 `sandbox_mode` 当作运行时已强制的权限保证。

报告分别写入任务的 `runtime/efficiency_audit/latest.json` 与 `runtime/physical_audit/latest.json`，复用相同格式；调度与失败状态保留在各自目录的 `state.json`，不增加候选或实验账本。报告是 Main 可自主取用的建议，不要求在每轮注入、逐条答复或维护采纳表。使用时核对 state 是否 completed、latest 的时间/指纹、来源、窗口及当前事件/输入/控制身份；失败周期保留的旧报告不能当新结论。审计不自动阻断或采用实验，不提供强制消费机制。引用必须来自实际读取，未测成本或物理原因标 unknown，不能编造加速或将审计当成科学通过。必要数值检查、证据完整性、恢复机制和研究能力仍按原有契约保留。
