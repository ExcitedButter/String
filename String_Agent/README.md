# STRING Agent

Use this area to plan robot actions, run a bounded experiment and record the
evidence. [harness/](harness/README.md) is the single implementation root.
The top-level shell and Python launchers expose the same command line.

| Robot workflow | Responsibilities | Example |
| --- | --- | --- |
| [humanoid](harness/humanoid/) | Floating-base joint targets, balance, support and feedback | `cases basketball` |
| [robot_arm](harness/robot_arm/) | UTRA 6-550 arm trajectory and timing review | `cases UTRA550` |
| [manipulation](harness/manipulation/) | Hand and cord IK, grasp release, shoelace and garment reasoning | `cases shoelace` |
| [subagents](harness/subagents/) | Independent review roles and efficiency checks | [Review instructions](harness/subagents/README.md) |

Shared workspace, experiment, validation and evidence code also lives in
`harness/`. [Configuration](harness/config/), [example inputs](harness/examples/),
[workflow guides](harness/docs/), [Claude integration](harness/claude/README.md)
and [tests](harness/tests/) support those workflows. The platform discovers
[skills](.agents/skills/) and [reviewer definitions](.codex/agents/) in their
standard hidden directories.

For soft materials, keep the robot's choice of grasp or action here.
[Measurements](../String_World/harness/measurements/), [solver adapters](../String_World/harness/adapters/README.md)
and [solver self-evolution](../String_World/harness/self_evolution/README.md)
belong to STRING World. [Rendering](../Rendering/README.md) owns visual reports.
The [tasks](../tasks/README.md) own goals, policies, fixtures and outcomes.

## Run from the repository root

Core commands use Python 3.10+ and NumPy. Set `H4D_PYTHON` to choose an interpreter.
Use `--out FILE` before a subcommand to save its response.

```sh
export SW_OUT="$HOME/string-runs"
bash String_Agent/harness.sh cases shoelace
bash String_Agent/harness.sh query lace_threading String_Agent/harness/examples/lace_threading.json
bash String_Agent/harness.sh query lace_tail_lengths String_Agent/harness/examples/lace_tail_lengths.json
bash String_Agent/harness.sh --help
```

Run `python -m harness` from this directory or use `h4d` after installing the
[repository package](../pyproject.toml). [h4d.py](h4d.py) keeps older imports working.

## Start a new study

```sh
bash String_Agent/harness.sh new "$SW_OUT/my-task" --object-id my_object
cd "$SW_OUT/my-task"
```

Open `TASK.md`, register observations in `inputs.json`, state the goal and
time window in `task.json` and record the environment in `runtime.json`.
The default profile uses two MANO hands for reconstruction and a YAM box
with two Sharpa hands for robot interaction. Select `--profile humanoid_short`
for a free-base humanoid draft. See the [pipeline](harness/docs/PIPELINE.md),
[humanoid guide](harness/humanoid/GUIDE.md) and [Claude launcher](harness/claude/README.md).

The [simulator guide](harness/docs/SIMULATOR.md) covers supported measurements,
[offline contact](../String_World/harness/adapters/README.md) covers prescribed motion and
[Events and Schemas](harness/docs/EVENTS.md) explains how to retain evidence.
An agent must check that a prior finding applies to the current experiment.

## Validate a checkout

Install the `validation` extras alongside the dependencies for your backend.
The native observer has been exercised on MuJoCo 3.3.7 and the humanoid
workflow on 3.7.0. Use separate environments for the two pinned extras.

```sh
python -B String_Agent/harness/validate.py --out "$SW_OUT/agent-validation"
```

The validator requires a new directory. It records tests, source identities
and package checks. Synthetic tests cannot establish real-world task success.
