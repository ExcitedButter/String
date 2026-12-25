# Shared runner and records

Start from [STRING Agent](../README.md). The shared parser lives in
[__main__.py](__main__.py). Run `bash String_Agent/harness.sh --help`
from the repository root.

| Need | Implementation |
| --- | --- |
| Create or inspect a workspace | [scaffold.py](scaffold.py), [workspace.py](workspace.py), [context.py](context.py) |
| Run one experiment and verify its files | [runner.py](runner.py), [io.py](io.py) |
| Check physical and transfer requirements | [physics_gate.py](physics_gate.py), [transfer_gate.py](transfer_gate.py) |
| Run a measurement with declared provenance | [queries.py](queries.py) |
| Preserve observations and derived experience | [event_commands.py](event_commands.py), [schema_commands.py](schema_commands.py), [optional report](../../Rendering/harness/experience/report.py) |

The runner checks the submitted phase and bound files. The task defines what
counts as success. See the [state contract](docs/STATE_CONTRACT.md).
