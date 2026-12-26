# O01.shot · Whole-body shooting

This task starts with a held ball and generates the release and follow-through. It shares the [humanoid entry point](../../../../String_Agent/harness/humanoid/GUIDE.md), G1 and dual W02 joint definitions, kinematics and actuator checks with the [walking and jogging drills](../drills/README.md). The records distinguish design poses, transmitted targets, joint response and ball motion.

## How the commands are generated

1. [build.py](build.py) reads the static O01-B model and fitted parameters in [shot.json](shot.json). [set_shot.py](set_shot.py) uses leg and arm inverse kinematics to produce 169 design poses at 20 ms intervals. The inputs describe stance, palm directions, ball clearance and the timing of the dip and extension.
2. [Shared planning functions](../../../../String_Agent/harness/humanoid/planning.py) solve inverse dynamics, correct the center of pressure, distribute foot support and interpolate joint targets at 2 ms intervals. The preview assumes a level floor and a fixed reference pelvis orientation. The pelvis moves freely during integration.
3. [corrections.py](corrections.py) and the task controller apply a fitted release. It uses 44 interpolation knots across 29 body axes, hand flexion and preload parameters, then 44 correction groups. These include 36 spline groups, seven rate-limited smoothing groups and one pointwise group. Group 37 writes 2,044 targets at 470 sample times across 29 joints. The full table is checked before and after the change. The fit already used simulation feedback for this condition. Reproduction requires no search or pretrained policy.
4. The controller sends 1,680 commands of 71 joint angles in radians. `direct` uses double precision. `scheduled` splits the body and two hands into three float32 streams and queues commands two ticks ahead. This test simulates delays of zero to two ticks without packet loss. All commands meet their scheduled times. These modes specify delivery only.
5. [String World Robotics](../../../../String_World/solvers/mujoco/session.mjs) integrates at 4 kHz with `ArmSession` and MuJoCo WebAssembly 3.7.0. The upper layer follows the schedule without online vision corrections. Each integration step computes `clip(Kp × (q_ref − q) − Kd × qdot, τmin, τmax)` from joint position and velocity. After initialization the controller leaves the pelvis pose, ball trajectory and external forces to the simulation. [basket.py](basket.py) adds the passive net.
6. In the right-handed frame, X points toward the basket, Y to the robot’s left and Z up. Units are m, s, kg, rad and N·m. The body and finger joints come first in the model. Only those joints receive commands. Ball and net state are separate.

## Reproduce the shot

Run from the repository root with an external `SW_OUT`. The reference environment uses Python 3.11, NumPy 2.4.6, SciPy 1.17.1, MuJoCo 3.7.0, PyYAML, Node.js 22 and `@mujoco/mujoco` 3.7.0. Point `MJ_WASM` at the directory containing `mujoco.js` and `mujoco.wasm`. To override the default model for a manual build, set `O01_MODEL` to `O01-B.xml` with SHA-256 `c53dc65e16f6013a1f25ec2039a496724e8e1da1fc542185c7cf7a1d2cbeaf5f`. See [model_inputs.json](model_inputs.json) for the mapping to bundled assets.

```bash
export H4D_PYTHON="${H4D_PYTHON:-$(command -v python3)}"
export SW_SOLVER="$PWD/String_World"
if [[ -z "${O01_MODEL:-}" ]]; then
  if [[ -f "$PWD/inputs/O01-B.xml" ]]; then
    O01_MODEL="$PWD/inputs/O01-B.xml"
  else
    O01_MODEL="$("$H4D_PYTHON" -B tasks/Olympics/basketball/court.py)"
  fi
fi
module=tasks/Olympics/basketball/shot
h=String_Agent/harness.sh
d="$SW_OUT/O01-shot/scheduled"
"$H4D_PYTHON" -B "$module/build.py" "$O01_MODEL" "$d" --delivery scheduled
bash "$h" humanoid inspect "$d/task.json"
bash "$h" humanoid run "$d/task.json" "$d/run"
bash "$h" humanoid verify "$d/run"
```

The [basketball launcher](../CONTROLS.md) also supports `bash tasks/Olympics/basketball/basketball.sh shot`. It builds, simulates and scores new states without historical results.

Use a fresh output directory and `--delivery direct` to reproduce direct delivery. For other tasks the [humanoid API](../../../../String_Agent/harness/humanoid/program.py) binds a rig, controller, scene and named joint targets. These parameters were fitted for one model, height, inertia and ball position.

`actions.npz` contains three fields. `joints` holds joint names, `targets_rad` is the transmitted 1680 × 71 array and `dt_s` is 0.002. `design.npz` preserves design poses and angles before and after offline corrections. `generation.json` records changes and digests across 47 stages. `task.json` binds the source, static inputs, control table and scene. `run/` contains receipts, states, commands and joint feedback for each integration step.

## Acceptance and limits

`humanoid verify` checks the bound inputs, output integrity and numerical replay. The optional historical comparison below is the only step that reads previous scenes, states and commands. Point `O01_REFERENCE` at `O01_command_timing/results/queued/shot/0` for scheduled delivery or `drills/runs/rLpd0` for direct. For the scheduled shot, `O01_VIDEO` can point to the corresponding 168-frame, 50 fps explanatory film. This check needs ffprobe. Omit `--video` for direct delivery.

```bash
"$H4D_PYTHON" -B "$module/check.py" "$d/run" --reference "$O01_REFERENCE" \
  --out "$d/evidence" --video "$O01_VIDEO"
```

[check.py](check.py) requires a byte-for-byte match with the historical scene, position commands and binary states for the same condition. It independently recomputes 954,240 torques from measured positions and velocities over 13,440 steps. Maximum absolute error must be below 10⁻⁷ N·m. Inspect `evidence/check.json`, `servo.csv` and the optional `O01_actions.html`. For the browser check run `node tasks/Olympics/basketball/shot/browser.cjs "$d/evidence/O01_actions.html" "$d/browser"` with Playwright and Chromium. Set `CHROME` and `PLAYWRIGHT_MODULE` to override their locations.

Contact integration determines the shot outcome for a single initial state. This reproduction establishes neither generalization to other starts nor physical robot performance. `generate.py` retains an adapter for independent comparisons with the older `O01_command_timing/src` inputs. Use `build.py` for normal generation.

## Sources

Task-specific computations and [shot.json](shot.json) come from the rLpd0 trials in O01_command_timing and O01_basketball. The task reuses palm and foot kinematics and the harness planning and verification modules. Joint speed limits come from the G1 URDF and W02 metadata. The ankle transmission follows the existing project implementation with its [notice](references/ankle/NOTICE), [Apache 2.0 license](references/ankle/LICENSE) and [Unitree license](references/ankle/LICENSE-UNITREE).
