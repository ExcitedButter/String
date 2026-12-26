# Robot arm lab

[Demo 37 · Simulation](video.mp4) · [Run review](../../README.md#task-directory)

`robot_arm_lab` lets you replay a rigid-body simulation and change the commands at any saved frame. Start with a configurable six-axis arm or compare it with a seven-axis Franka Emika Panda and a six-axis UFACTORY Lite 6. The browser runs the official single-threaded MuJoCo 3.7.0 WebAssembly build. Native Python tests check the same models.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py robot_arm_lab --setup
python3 -B tasks/run.py robot_arm_lab --check
python3 -B tasks/run.py robot_arm_lab
```

The `robot` profile uses MuJoCo 3.7.0 and the [upstream model lock](upstream.json).
Inspect `report.json` for joint ranges, rest poses, TCP offset, load response
and synthetic calibration. The arm checks do not measure a physical robot.
Each model's `native_timing` repeats the same 90 controls ten times after
warmup and checks that the final joint positions agree to 1e-9 radians.
The timer covers `mj_step` and `mj_forward`. It excludes loading, command
selection, rendering and sleep. RTF divides simulated time by those measured
intervals. The deadline here is the actual simulated interval after rounding
to whole steps. These native measurements do not predict browser latency.
The optional browser interface below has a separate presentation workflow.

Read `receipt.json` and `logs/` in the printed run directory.

## Optional browser interface

Run these commands from the repository root. Packaging uses the Python standard library. The first build downloads model files and browser dependencies. It checks the Menagerie commit and Git blobs and verifies npm packages against their pinned SHA-512 digests. Subsequent runs can reuse the cached assets.

```bash
OUT="${SW_OUT:-../sw_out}/robot_arm_lab"
python -B Rendering/harness/robot_arm/build.py --assets "$OUT/assets" --output "$OUT/robot_arm_lab.html"
```

Open `robot_arm_lab.html` in desktop Chromium. The file includes the engine, Three.js viewer, meshes and licenses, so you can use it offline. The build gives each model a ground plane and disables multithreaded mesh preprocessing. The [Panda](https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/526cc497b73413ecd990200b926be9357c6e6b26/franka_emika_panda/README.md) has no gripper. The [Lite 6](https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/526cc497b73413ecd990200b926be9357c6e6b26/ufactory_lite6/README.md) uses the upstream inertia estimates.

## Try the controls

- **Play or step.** Select a model to load a short, integrated example. Change a joint target and use **Play** or **Step** to see the response. The panel reports joint angles. The viewport reports the tool center point (TCP) in world coordinates.
- **Branch.** Scrub back to a saved frame and change a target. The old trace stays available in the timeline menu. Playback continues solving past the last recorded frame. A trace holds up to 9,000 frames. A model with a 2 ms time step records every 17 steps, or 34 ms.
- **Design.** Select **Custom six-axis arm** and change the upper arm, forearm or payload. **Rebuild** recompiles geometry, mass and inertia using the assumed density. **Save MJCF** exports the model. For a hollow link or one with a motor or gearbox, substitute measured or CAD-derived mass properties.
- **Save and reload.** **Save trace** stores the current branch, integration states, model fingerprint, parameters and engine version. **Load trace** resumes a compatible branch. **Export video** encodes WebM using the simulation timestamp of each saved frame.
- **Compare video.** Open footage locally and set its time offset. Seeking aligns the footage with the simulated state. Joint reconstruction and identification of friction and inertia require separate measurements.

## How the pieces fit

| Directory | Responsibility |
| --- | --- |
| [String_World/solvers/mujoco](../../../String_World/solvers/mujoco/) | Model loading, actuator mapping, fixed time steps, full state restoration, URDF import and TCP checks |
| [tasks/daily_life/robot_arm_lab](.) | Catalog, configurable arm, browser controls, upstream asset lock and regressions. Other task props stay with their scenes. |
| [Rendering/viewers](../../../Rendering/viewers/) | Link transforms from `geom_xpos` and `geom_xmat`, plus the TCP marker. The viewer reads the current state without integrating it again. |
| [String_Agent](../../../String_Agent/) | Optional framework for batch studies of controllers, payloads, friction and grasp conditions. The lab runs independently. |

MuJoCo uses MJCF. A URDF supplies the link and joint tree. Add actuators, the tool frame, collision surfaces and sensors as needed. Compilation produces `mjModel`. Each experiment owns an `mjData`, sets `ctrl` and calls `mj_step`. Pausing, branching and replay use the same clock. The lab restores a saved integration state before applying a new command. Other viewers can consume the trace through a suitable adapter. See [MuJoCo modeling](https://mujoco.readthedocs.io/en/stable/modeling.html) and [simulation state](https://mujoco.readthedocs.io/en/stable/programming/simulation.html).

## Use an arm of your own

1. **Describe the assembly.** Export a visual mesh, simplified collision shapes, mass, center of mass, inertia tensor and tensor frame for each rigid link. Record joint parents, children, axes, signs, units, zero positions, travel and the flange-to-TCP transform. Keep the mapping back to the CAD assembly.
2. **Specify the drives.** Record motors, gear ratios, output torque and speed limits, damping, reflected rotor inertia and control period. The initial model uses a position servo with torque saturation. Label each measured, vendor-supplied or assumed value. Use measurements to add filtering, delay, friction, backlash and compliance.
3. **Align frames and clocks.** Synchronize joint encoders, commands, timestamped currents or torques, independent TCP poses and calibrated cameras. Use known configurations to align world, base, tool and joint zeros. A single video can check silhouettes. Absolute scale, friction and mass need independent evidence. See [Franka robot state fields](https://frankarobotics.github.io/libfranka/latest/structfranka_1_1RobotState.html).
4. **Reserve test data.** Compare static gravity torques unloaded and with known payloads. Fit friction and servo lag across speeds and directions. Evaluate TCP pose, tracking, peak torque and phase lag on held-out poses, motions and loads. For contact tasks, also compare measured force and slip. Choose limits from the application tolerances.
5. **Check the assembly.** Include the end effector, payload and fixtures. Check travel, collisions and swept volume offline. Associate any independent bench measurements with the exact CAD revision, serial number, parameters, raw logs and held-out errors before treating the model as a quantitative twin.

The UTRA 6-550 URDF available to this project includes masses of `1e-05` kg, zero inertia tensors and zero effort limits. Its geometry and joint axes help with layout. Quantitative load and torque checks need valid mass and drive data. The custom prototype also uses assumed density, servo gains, payload and torque limits.

### Import URDF

Provide an expanded fixed-base URDF, OBJ/STL/MSH meshes and a drive entry for each revolute joint. Specify finite travel, home angle and PD gains. The example shows one joint. The TCP translation uses meters and the quaternion order is `w, x, y, z`. The importer retains source velocity limits as metadata and creates torque-limited position servos.

```json
{
  "label": "Lab arm A",
  "flange": "tool_flange",
  "tcp_xyz_m": [0, 0, 0.082],
  "tcp_wxyz": [1, 0, 0, 0],
  "drives": {
    "joint1": {"home_rad": 0, "kp_Nm_per_rad": 120, "kd_Nms_per_rad": 9, "effort_Nm": 35}
  }
}
```

Install `mujoco==3.7.0` and NumPy in a separate Python environment. Choose a fresh import directory. To use your own MJCF directory with `--robot`, provide a `robot.json` with `label`, `kind`, `tcp`, empty `parameters`, the relative XML path and a complete asset list. The model needs a tool site and directly driven single-axis position servos with unit transmission ratios.

```bash
python -B String_World/solvers/mujoco/import_urdf.py arm.urdf drives.json "$OUT/my_arm" --package my_arm_description=/path/to/package
python -B Rendering/harness/robot_arm/build.py --assets "$OUT/assets" --robot "$OUT/my_arm" --output "$OUT/my_arm_lab.html"
python -B String_World/solvers/mujoco/check_tcp.py "$OUT/my_arm/scene.xml" held_out.csv --site lab_tool_point
```

Include `time_s`, one `<joint_name>_rad` per joint and `tcp_x_m,tcp_y_m,tcp_z_m` in the CSV. Supply independent TCP measurements in the model world frame. The tool reports RMS, 95th percentile, maximum position error and axis bias. Orientation, torque and latency require separate checks.

## Validation

```bash
python -B tasks/daily_life/robot_arm_lab/verify.py --assets "$OUT/assets" --output "$OUT/verification.json"
# The optional browser comparison requires Playwright and Chromium.
node tasks/daily_life/robot_arm_lab/verify_browser.cjs "$OUT/robot_arm_lab.html" "$OUT/browser_traces"
python -B tasks/daily_life/robot_arm_lab/verify.py --assets "$OUT/assets" --browser-traces "$OUT/browser_traces" --output "$OUT/verification.json"
```

The regressions check deterministic resumption, divergence after a command change, frame-by-frame browser and native joint traces, analytic payload gravity torque, a known 1 mm TCP offset, URDF compilation and rejection of invalid inertia. The lab has no hardware connection.

| Further validation | Evidence to collect | Acceptance check |
| --- | --- | --- |
| Physical arm | Revision, link properties, drives and measured TCP | Traceable parameters and held-out pose errors within application tolerances |
| Closed-loop calibration | Synchronized drive, encoder and independent measurements under multiple loads | Documented lag and static and dynamic errors on unseen loads |
| Tool contact | Tool model, pad materials, object dimensions and measured force curves | Errors at successful and failed contact conditions |
| Batch evaluation | Fixed tasks, versioned inputs, disturbances and criteria | Reproducible failures with aligned states, video and sensors |

For a flexible printed member, estimate the force–displacement curve separately with FEM and fit an equivalent spring or contact law. Two-way coupling, live telemetry and hardware-in-the-loop tests require additional implementation and validation.
