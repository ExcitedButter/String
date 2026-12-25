# Claude Code

This adapter uses the same Python tools, documentation, skills and
configuration as the [main harness](../../README.md).

| Shared workspace | Claude Code |
| --- | --- |
| `AGENTS.md` | `CLAUDE.md` imports the task instructions, shared instructions and [adapter conventions](CLAUDE.md) |
| `.agents/skills/` | `.claude/skills/` points to the same skill files |
| External efficiency and physics reviewers | The user owns the initially empty `.claude/agents/` |
| `harness.sh new` | `claude/harness_claude.sh new` |

Run from the repository root with Python 3.10+ and NumPy.

```sh
export SW_OUT="$HOME/string-runs"
bash String_Agent/harness/claude/harness_claude.sh new "$SW_OUT/cloth-study" --object-id cloth
cd "$SW_OUT/cloth-study"
claude
```

Claude Code may ask about workspace trust and imported files on the first
interactive launch. The generated `CLAUDE.md` uses absolute imports.
If a file was omitted from context, read it directly using the listed path.
The generated settings include the shared code directory for access to
the linked skills and documentation.

Start with `TASK.md`. Use the supplied material and goal to fill the task
configuration, then follow the [pipeline](../docs/PIPELINE.md).
The lead handles experiments, diagnosis and verification. This launcher
has no automatic reviewer scheduling or verified report consumption.
See [delegation](../subagents/README.md) for the optional external workers.

From the repository root, verify scaffolding in a new external directory.

```sh
python -B String_Agent/harness/claude/validate_claude.py --out "$SW_OUT/claude-check"
```

This checks skill links, imports and the user-owned role directory without
starting Claude Code. Run `String_Agent/harness/validate.py` separately
for shared behavior. Maintain shared rules once in `AGENTS.md`, `docs/`
and `.agents/skills/`.
