# Humanoid short tasks

Use `String_Agent/harness.sh humanoid` to simulate a known free-base rig.
The default `new` profile remains `human_object_transfer` with a YAM box
and Sharpa hands. Both use [the runner](../runner.py) to manage
timeouts, process state, source binding and output checks.

## New humanoid task

From the repository or standalone package root, set `SW_OUT` outside the
checkout. Choose either command. Both use [the G1 and W02 rig](../config/unitree_g1_w02.json).
Pass `--rig "$RIG"` to use a different robot. An empty draft reads no
scene or motion from another task.

```bash
bash String_Agent/harness.sh new "$SW_OUT/my-task" --object-id my-task --profile humanoid_short
# Equivalent shorter form
bash String_Agent/harness.sh humanoid new "$SW_OUT/my-task" --task-id my-task
```

With an existing scene, follow [Environment](#environment) and set `SCENE`
to a self-contained MJCF with a single `home` key. The basketball scripts
initialize their own static `O01-B.xml` before use.

```bash
export SW_SOLVER="$PWD/String_World"
bash String_Agent/harness.sh humanoid new "$SW_OUT/new-g1" --task-id new-g1 --scene "$SCENE"
cd "$SW_OUT/new-g1"
bash harness.sh humanoid prepare . rev01
bash harness.sh humanoid inspect rev01/program/task.json
bash harness.sh humanoid run rev01/program/task.json trial01
bash harness.sh humanoid verify trial01
bash harness.sh humanoid trace trial01 left_ankle_pitch_joint 9
```

The initial hold template repeats home targets for 100 control periods.
Each period contains an integer number of physics steps close to 2 ms.
This checks the interface. Balance requires a separate test. Pass
`--keys "$KEYS"` to supply motion. For an empty draft add `scene.xml`
before `prepare`.

Put the goal and criteria in the draft `task.json` and edit `keys.json`.
Each revision keeps the rig, scene and expanded keys in `inputs/` and writes
`program/actions.npz` plus the executable `program/task.json`. Use `rev02`
and `trial02` after changes. Use `compile` for immutable external inputs.
Changed files invalidate strict verification. The shell launcher, installed
`h4d` and `python -m h4d` share the same commands. Preserve the original
code and paths for historical verification.

## From model to joint targets

The default rig defines a free pelvis, joint groups, probes and foot
contacts. The G1 has 29 body axes and 21 axes per hand. The executor
reorders all 71 by joint name. Alternate rigs need two legs and two
arms, with finger groups if present. Tests include a four-axis model.

The target file accepts only `joints`, `targets_rad` and `dt_s`. Extra root,
ball or force channels are rejected. Starting from `home`, each bounded
actuator computes clipped PD torque from position error and velocity.
The solver integrates the root, joints and other free bodies.

Use `humanoid.from_keyframes` for quintic interpolation at rest endpoints.
For offline planning see `planning.inverse_dynamics`, `pressure_correction`,
`position_targets` and `rate_project`. Pressure preview assumes flat ground
and a nonrotating reference pelvis. The simulated pelvis remains free.
Basketball uses procedural plans and fitted parameters without neural
weights. Its footfalls, palm IK, contact impulses and grading live in the
task. For closed-loop synthesis, generate commands in one synchronized
session and verify them independently.

### Basketball example

`bash tasks/Olympics/basketball/basketball.sh drive` compiles 4,450 target rows.
Preparation establishes initial position and velocity. One continuous run
integrates 35,600 steps through dribbling, gathering, takeoff, release and
landing. Append `hold` to rerun with a six-second final hold. This variant
uses timed targets and joint PD. The [drill](../../../tasks/Olympics/basketball/drills/README.md)
owns the controller and score.

Inspect `generation.json`, `verification.json` and `score.json` separately.
Command 3353 covers 6.706–6.708 s and the final right-hand release.

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace \
  "$SW_OUT/O01/drive/trial" right_elbow_joint 3353
```

Run `bash tasks/Olympics/basketball/basketball.sh gather stable` for a moving
dribble and gather. The [task](../../../tasks/Olympics/basketball/CONTROLS.md) compiles
the bounce, waist adjustment, catch and finger closure into joint targets.

## Whole-body feedback

In `drive-coupled`, a ball observation can update both legs, waist and
arms. For the sixth bounce the newest sample is at 2.694 s and the update
starts at 2.704 s. Trace both the shoulder and ankle.

```bash
bash tasks/Olympics/basketball/basketball.sh drive-coupled 42
export PYTHONPATH="$PWD/String_Agent"
d="$SW_OUT/O01/drive-coupled-42/trial"
"$H4D_PYTHON" -B -m harness.humanoid.actions trace "$d" left_shoulder_yaw_joint 1379
"$H4D_PYTHON" -B -m harness.humanoid.actions trace "$d" left_ankle_roll_joint 1422
```

The protocol requests five joint groups in order. Each of the first nine
windows sees a 4 × 7 pose history and returns 29 columns. An ankle can
receive `object_feedback` because the sensor and controlled group are
independent. The `body` sensor is used during landing.

Run `bash tasks/Olympics/basketball/basketball.sh drive-control 7` for the full
movement. Compare `drive-control-arm 7` for right-arm changes only and
`drive-control-fixed 7` for unchanged targets. All use the same PD,
sampling clock, initial ball position and net.

The [protocol](feedback/whole_body.py) accepts
`generate(folder, rig=..., scene=..., plan=..., object_name=..., policy=...)`.
A policy defines `windows` and implements `policy(at, observation)`.
Each window has six fields.

| Field | Meaning |
| --- | --- |
| `request` | Tick requesting an update. Requests increase in time. |
| `at`, `end` | Start strictly after the request and exclusive end. Windows cannot overlap. |
| `frames` | Increasing sample indices, none later than `request`. |
| `groups` | Registered disjoint groups in output column order. |
| `sensor` | Free-object joint name or `body`. |

An object pose has seven values, position followed by a wxyz quaternion.
A `body` sample has `13 + 2n` columns for root pose, selected angles, root
linear and angular velocities and selected joint velocities. The root is
read-only. Each call gets the start index and observations. The output
must have shape `(end - at, n)` with finite, in-range values. Preserve all
other commands. The object-only interface remains separate.

Synthesize on the physics clock. Bind the commands, replay independently
and recompute the observations and policy outputs. `offline_position_targets`
describes execution of the generated sequence. Check `policy-receipt.json`
for synthesis and distinguish host time from simulated time.

```bash
export PYTHONPATH="$PWD/String_Agent"
d="$SW_OUT/O01/drive-control-7/trial"
"$H4D_PYTHON" -B -m harness.humanoid.actions trace "$d" right_wrist_pitch_joint 3356
"$H4D_PYTHON" -B -m harness.humanoid.actions trace "$d" right_ankle_pitch_joint 3443
"$H4D_PYTHON" -B -m harness.humanoid.actions trace "$d" left_knee_joint 3966
```

The example ankle command at 6.886 s uses the lower-body observation at
6.846 s. The nominal value, adjustment and issued target are approximately
−0.252111, −0.010925 and −0.263035 rad. See `body_feedback` or
`object_feedback` for the source and the eight substeps for angles and
torque. These observations exclude camera error and hardware latency.

## Object feedback

Run `bash tasks/Olympics/basketball/basketball.sh drive-feedback 7` to compare a
nominal and an observation-adjusted plan. The task predicts motion. The
harness restricts history, writable axes and timing. `drive-fixed 7` uses
the same initial offset. Failed verification returns a nonzero status.
`synth/capture.json` records host solve times.

The [generator](feedback/__init__.py) takes a reference plan
and writable windows. This example uses a `right_arm` group, an independent
`ball` free joint and zero-based 2 ms control ticks.

```python
from harness.humanoid import bind_task, feedback

windows = [dict(request=97, at=100, end=140,
                frames=list(range(16, 96)), group="right_arm")]
targets, receipts = feedback.generate(
    work / "synth", rig=rig, scene=scene, plan=nominal_npz, sensor="ball",
    windows=windows, policy=make_policy(),
)
bind_task(work / "task.json", task_id="practice02", rig=rig,
          scene=scene, targets=targets, controller="object pose feedback",
          sources=[nominal_npz, policy_source, settings, *receipts])
```

`policy(at, measurements)` receives a starting index and a read-only N × 7
array of world positions and wxyz unit quaternions. Return a matrix of
shape `(end - at, group_width)` in rig order. Write one group per window.
Keep all other targets unchanged. Bind the configuration and callback
source. The newest sample here is 95, the request is at 97 and control
starts at 100. The simulator waits for the callback. Six milliseconds
describes a simulated delay. Check `synth/capture.json` for host round trips.

After `run` and `verify` call
`feedback.validate(work / "synth", work / "trial-01", make_policy())` with a
fresh instance of the same policy. It checks state bytes, observation times,
command permissions and recomputed commands. Use trusted callbacks.
`result.json` identifies the execution as `offline_position_targets`.
`policy-receipt.json` records feedback verification. The
[basketball examples](../../../tasks/Olympics/basketball/CONTROLS.md) include matched
controls for moving dribbles, gathers, hand exchanges and shots.

## Environment

Use NumPy, SciPy and `mujoco==3.7.0` in a separate environment. Put Node.js
on PATH and point `MJ_WASM` to the matching `@mujoco/mujoco` directory.
Set `SW_SOLVER` or use the adjacent `String_World/solvers/mujoco/session.mjs`.

```bash
export SW_SOLVER="$PWD/String_World"
export H4D_PYTHON="$(command -v python)"
export PYTHONPATH="$PWD/String_Agent${PYTHONPATH:+:$PYTHONPATH}"
bash String_Agent/harness.sh humanoid --help
```

Write named targets with `write_targets(path, joints, targets_rad, dt_s)`.
Use `bind_task` or point `D` at a directory with the model, targets and
control sources.

```bash
bash String_Agent/harness.sh humanoid bind "$D/task.json" \
  --task-id practice01 --controller "scripted joint position controller" \
  --rig String_Agent/harness/config/unitree_g1_w02.json \
  --scene "$D/scene.xml" --targets "$D/actions.npz" --source "$D/policy.py"
bash String_Agent/harness.sh humanoid inspect "$D/task.json"
bash String_Agent/harness.sh humanoid run "$D/task.json" "$D/trial-01"
bash String_Agent/harness.sh humanoid verify "$D/trial-01"
```

Use a fresh directory for every run. Relative paths, byte counts and SHA-256
hashes bind the inputs. Verification requires the same files, stack and
environment. `inspect-run` checks recorded outputs. Viewing a completed run
requires no command regeneration.

## Author a short action

The [actions interface](actions/__init__.py) supports
compilation and tracing. Specify a subset of joints from your rig. This
four-axis example uses seconds and radians.

```json
{
  "task_id": "four_axis_test",
  "joints": ["right_arm", "left_leg"],
  "time_s": [0.0, 0.08, 0.16, 0.20],
  "angles_rad": [[0.0, 0.0], [0.2, -0.1], [0.0, 0.0], [0.0, 0.0]],
  "dt_s": 0.002
}
```

Set `D` to the external directory with the model, rig and `motion.json`.
Keep `H4D_PYTHON`, `MJ_WASM` and `SW_SOLVER` as used for this run.

```bash
bash String_Agent/harness.sh humanoid compile \
  "$D/rig.json" "$D/scene.xml" "$D/motion.json" "$D/task"
bash String_Agent/harness.sh humanoid inspect "$D/task/task.json"
bash String_Agent/harness.sh humanoid run "$D/task/task.json" "$D/trial"
bash String_Agent/harness.sh humanoid verify "$D/trial"
bash String_Agent/harness.sh humanoid trace "$D/trial" right_arm 21
```

Quintic interpolation has zero velocity and acceleration at the keys.
Segments include the left endpoint and exclude the terminal time. This
example emits 100 commands with a final 40 ms hold. Unspecified joints
keep their home targets. Compilation checks names, timing and bounds.
Evaluate balance and contact by executing and scoring the trial.

## Trace a command

Use the original directory, interpreter and code version. This example reads
a completed run. In a standalone package run `bash run.sh advance-feedback`
first. Command 2787 corresponds to 5.574 s.

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace \
  "$SW_OUT/O01/advance-feedback/trial" right_shoulder_pitch_joint 2787
```

`trace` verifies the job and sources before locating the actuator by name
and joint address. The low-level controller computes
`clip(kp × (target − q) − kd × dq, low, high)`.

| Field | Interpretation |
| --- | --- |
| `wasm_before_update` | WebAssembly state and torque before the update, using home at tick zero or the preceding command afterward |
| `wasm_recomputed_after_update` | First torque recomputed on that state with the new command and unchanged gains |
| `native_steps` | Independently integrated position, velocity, proportional term, damping, torque before and after clipping and recorded values at each substep |
| `object_feedback` | Reference, change, observation interval and host timing. The reference may differ from the preceding command. |
| `wasm_next_angle_rad` | Simulated angle at the next control boundary |

Compare both commands on the same state to understand the PD response.
Check torque with independent integration. Use `feedback.validate` to
audit observation access.

## Evidence and limits

- `model.json` specifies axes, groups, gains, limits, step and samples.
  `targets.bin` stores little-endian float64 commands in model order.
- `trajectory.npz` records states and torques at control boundaries.
  N commands yield N+1 states including the initial one.
- `support.npz` reports native substep positions, velocities, clipped
  torques, centre of mass and foot loads against fixed surfaces.
  `contacts.json` stores other positive normal loads. All values are simulated.
- `result.json` compares clocks, boundary states and PD closure. Tolerances
  are 1e-8 s for time, 0.002 and 0.1 for mixed translation and rotation
  position and velocity arrays, 1 N·m for boundary torque and 1e-6 N·m
  for PD closure.
- `humanoid_short` accepts self-contained rigid MJCF and named targets
  with their sources. Actuators are bounded direct hinge position drives
  with unit gearing. Custom commands, plugins, mocap and equality
  constraints are excluded. Task scoring, object fitting, research
  adoption, hardware testing and safety certification require separate evidence.
