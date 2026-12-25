# Claude Code 版本

同一套 harness 的 Claude Code 入口。Python 工具、docs、skills、setups、registry 全部与 Codex 版共用；本目录只放 Claude Code 入口和平台说明。Codex 版不读取本目录。

| Codex | Claude Code |
| --- | --- |
| `AGENTS.md` 自动加载 | 任务目录的 `CLAUDE.md` 用 `@` 导入任务 AGENTS.md、共享 AGENTS.md 和 [平台适配](CLAUDE.md) |
| `.agents/skills/` | `.claude/skills/` → 同一份 `.agents/skills/` |
| 效率审计的外部 worker | 不预置原生 Claude 子角色；任务 `.claude/agents/` 留空供用户配置 |
| `harness.sh new` | `claude_version/harness_claude.sh new` |

## 新任务

核心需要 Python ≥3.10 和 NumPy。

```bash
export H4D_PYTHON=/path/to/existing/environment/bin/python
bash /path/to/harness/claude_version/harness_claude.sh new /path/outside/harness/my_object_task --object-id my_object
cd /path/outside/harness/my_object_task
claude
```

`new` 先调用共享脚手架（生成 task.json、inputs.json、runtime.json、TASK.md、AGENTS.md、docs 和 harness.sh），再加 `CLAUDE.md`、`.claude/settings.json` 与 `.claude/{skills,agents}`。Codex 用的 `.codex/` 与 `AGENTS.md` 也会保留，同一任务目录两边都能启动。其余命令（`init`、`run`、`steer`、`query` 等）与 Codex 版相同，在任务目录里用 `bash harness.sh ...`。

每个新任务目录第一次要交互启动 `claude`，接受工作区信任对话框和项目外导入的批准。`CLAUDE.md` 用绝对路径 `@` 导入共享 AGENTS.md 和本目录 CLAUDE.md，批准后每次启动自动加载；`.claude/settings.json` 把 harness 目录加入 `additionalDirectories`，读取共享 docs/skills 不再逐个弹权限（未信任的工作区会忽略这项设置）。未批准或 `claude -p` 模式下导入不加载，`CLAUDE.md` 中的文字会要求先 Read 这两个文件，已实测有效。可用 `/memory` 查看实际加载了哪些文件。

启动后的指令与 Codex 版相同：

> 从 TASK.md 开始，根据我提供的原始素材和目标补齐任务配置。使用默认双手 MANO、YAM box＋Sharpa setup，按阶段完成多视角 4D、物理拟合、MANO 物理交互优化及整段复现和机器人迁移。不要读取其他物体或旧运行的结果；通用技能、公开资产和独立有效标定可复用。

## 委派

Main 承担交互检查、诊断、验证和实现，继续使用共享 Skills 和 CLI。效率/物理审计复用外部 worker 入口，见 [DELEGATION](../docs/DELEGATION.md)；Claude 启动入口没有自动调度或经过实测的报告消费链。

## 验证

```bash
"$H4D_PYTHON" -B claude_version/validate_claude.py --out /path/outside/harness/validation_claude
```

在 `--out` 下实际生成一个任务目录，核对全部共享 Skill 链接、空的用户角色目录及 Main 的 `@` 导入。共享代码仍用 `scripts/validate.py` 验证；这不代表已启动 Claude Code 或执行研究任务。

## 维护

修改共享规则只改 `AGENTS.md`、`docs/`、`.agents/skills/`，两个版本同时生效。效率审计的外部 worker 不要求两个平台拥有相同的原生角色配置。
