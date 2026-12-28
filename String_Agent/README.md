# STRING Agent

Use this area to plan robot actions, run a bounded experiment and record the
evidence. [harness/](harness/README.md) is the single implementation root.
The top-level shell and Python launchers expose the same command line.

| Robot workflow | Responsibilities | Example |
| --- | --- | --- |
| [humanoid](harness/humanoid/) | Floating-base joint targets, balance, support and feedback | `cases basketball` |
| [robot_arm](harness/robot_arm/) | UTRA 6-550 arm trajectory and timing review | `cases UTRA550` |
| [W2 sim-to-real](W2_sim2real/) | Run synthetic checks for the W2 workcell | See the offline example |
| [sim2real](harness/sim2real/README.md) | Review W2 or UTRA references and compare registered tool feedback offline | `sim2real --help` |
| [Calibration review](harness/sim2real/README.md#offline-calibration-review) | Check tool measurements and camera observations offline | `sim2real-calibrate --help` |
| [Workstation photo](harness/sim2real/README.md#review-a-workstation-photo) | Check orange regions and photo-specific notes offline | `sim2real-photo --help` |
| [Arm diagnostics](harness/sim2real/README.md#monitor-fast-feedback) | Monitor UFACTORY feedback or query the two controllers without motion | `sim2real-read --monitor-seconds 15`, `sim2real-check --help` |
| [W2 phase openings](harness/sim2real/README.md#w2-phase-openings) | Inspect independent first flange changes and query controller kinematics | `harness.sim2real.segments`, `harness.sim2real.solve_segments` |
| [manipulation](harness/manipulation/) | Hand and cord IK, grasp release, shoelace and garment reasoning | `cases shoelace` |
| [subagents](harness/subagents/) | Independent review roles and efficiency checks | [Review instructions](harness/subagents/README.md) |

Shared workspace, experiment, validation and evidence code also lives in
`harness/`. [Configuration](harness/config/), [example inputs](harness/examples/),
[workflow guides](harness/docs/), [Claude integration](harness/claude/README.md)
support those workflows. The platform discovers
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

## Check the environment

Run `bash String_Agent/harness.sh --help` from the repository root. The native
observer was exercised on MuJoCo 3.3.7 and the humanoid workflow on 3.7.0.
Use separate environments for the two pinned extras.
