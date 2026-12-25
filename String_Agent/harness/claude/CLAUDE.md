# Claude Code conventions

Use the user's current session goal. The task list can track stages. Only
the shared evidence and acceptance checks establish completion.

The lead plans the experiments. Context and history queries are optional.
Keep the shared freeze, verification and adoption interfaces. Use the
relevant skills for the current [stage](../docs/PIPELINE.md) through
`.claude/skills`, which points to the shared `.agents/skills`.

The workspace starts with an empty user-owned `.claude/agents`. The adapter
does not schedule external reviewers. Automatic consumption of their reports
by Claude Code has not been validated. See [review roles](../subagents/README.md).

Monitor long `bash harness.sh run` experiments in the background. Check
numerical progress, outputs and final status. Work in the task directory
and leave the shared adapter and harness unchanged.
