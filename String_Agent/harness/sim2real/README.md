# Sim-to-real motion review

Use the [shared runner](../README.md) to prepare a time-indexed robot reference, register the workstation and compare measured tool poses. The `sim2real` command runs offline. It has no controller driver, makes no network requests and cannot enable motors. It records an infrastructure check with `deployment_approved=false`. A completed run means the data was processed. Read the limits and numerical results separately.

## Receive live arm reports from a Mac

The separate `sim2real-read` command uses the report parser from xarm-python-sdk 1.18.18, with the Python environment selected by `H4D_PYTHON`. Set `DEVICES` to an external JSON file with exactly four keys, `host`, `camera`, `left` and `right`. Each value has an `ip` string and a lowercase six-octet `mac` string.

```sh
"$H4D_PYTHON" -m pip install xarm-python-sdk==1.18.18
bash String_Agent/harness.sh sim2real-read "$DEVICES" "$SW_OUT/receive-01" --samples 20
```

Only the two arm addresses are contacted. The adapter checks the local macOS neighbor table, then reads TCP rich reports on port 30002. It sends no application payload to the arms. It accepts six-axis type 9 physical devices with the required report fields. It never enables, clears errors, changes modes or claims control. The computer and camera are inventory entries only.

Read `arms.json` for the two independent time series. Joint angles and RPY use radians. TCP translation uses metres. Controller offset vectors retain millimetres and radians. Self-collision detection and the separate collision sensitivity appear as distinct fields. Review asymmetric values before any hardware experiment. Host receive times include network delay and each controller can use a different frame. Supply an independent spatial and temporal registration before using these data for comparison. Do not substitute them directly for a synchronized feedback file.

Each sample includes a `diagnostics` map of the complete optional fields in that packet. It may include six servo status pairs, controller GPIO status and alarms, and reduced and fence mode flags. When present, it records six joint temperatures, voltages, currents and target angular speeds in J1 through J6 order. Voltage is converted from the 30002 report units to volts. See the [report field definitions](https://docs.supportarticle.ufactory.cc/support_articles/developer/firmware/data-description-of-tcp-port.html). Target speed is a setpoint. No estimate of fixture mass, gripping force or clearance is made. Missing fields remain absent. A zero GPIO module error does not identify the source of an emergency input. Do not infer the physical pose from zero-filled telemetry when motor feedback is unavailable.

## Monitor fast feedback

For a bounded passive run, replace `--samples` with `--monitor-seconds N` (1 to 120).

```sh
bash String_Agent/harness.sh sim2real-read "$DEVICES" "$SW_OUT/monitor-01" --monitor-seconds 15
```

The Mac checks each arm's identity and reads a rich report on 30002 before
receiving 135-byte reports on 30003. No command socket is opened. Each arm
has an independent time window. The runner updates `live.json` about ten
times per second. It shows the latest six joint angles in radians, mode,
state, queue and time since local receipt. A gap over 100 ms is displayed
as `stale`. This display threshold has no safety function. Check the file
timestamp and `running` flag before interpreting a snapshot. A stopped
process can leave an old snapshot behind.

`monitor.json` gives the packet count per second over the whole receive window,
including startup. It also counts individual socket reads with complete reports,
the largest batch and gaps between such reads. Feedback can arrive in bursts.
These times cannot establish camera alignment, control rate or motion safety.
The initial rich report is a single observation. The fast stream does not
continuously update all error and tool fields. Each arm's `live.json` entry
keeps these fields under `startup`, with the original receive time. The
reported payload is a configured mass in kg, not a scale reading.
`tcp_center_of_mass_raw` preserves the three SDK values without rescaling.
Their unit depends on firmware. On the observed v2.7.1 it is millimetres.
Tool offsets are in mm and radians. A missing calibration cannot be
reconstructed from zeros or the shape of an image.

## Query kinematics without motion

Use the same SDK and inventory. `sim2real-check` reads ten reports from each arm, sends a fixed sequence of SDK queries on TCP 502, closes the session, then reads ten more reports on success. It uses no motion, enable, mode, fault reset, I/O or gripper commands. A failed identity or report format check prevents that arm's SDK queries. During a fault, only state, error and queue queries run. Kinematics require consistent state 2, a stable mode, all six enable bits, an empty queue and no error or warning. The program never establishes those conditions itself.

```sh
bash String_Agent/harness.sh sim2real-check "$DEVICES" "$SW_OUT/arm-check-01"
```

Read `check.json` even if only one arm replied. Each side records its last stage, any failure and successful queries. Two hypothetical endpoints change joint 6 by +0.5 degrees or add 1 mm along the forward kinematics Z axis. They are independent calculations from the measured joints. Inspect joint and TCP limit flags, raw joint branch changes, forward/inverse round-trip errors, offsets and the discrepancy between reported and computed poses. Distances use mm and rotation errors use degrees. The Z direction need not be vertical in the workcell. A true limit flag indicates a reported violation.

The runner can finish collecting diagnostic replies even if the CLI returns `blocked` and exits with a nonzero status. Read `command_channel` for controller error codes and `queries` for the distinct SDK response codes. `queries_completed` only describes the full query sequence. The command does not verify control ownership, continuous path feasibility, tooling, obstacles or actuator response. A change outside the two short receive windows can go undetected. Do not use these calculations as deployment targets.

The separate helper `probe.static_math` repeats the same numerical checks for a stationary arm in position mode. It accepts consistent states 2 and 5 for mathematics only. It checks reported speeds and servo codes, compares joint readings within 0.1 degrees and requires agreement with the command channel at the beginning and end. This tolerance only diagnoses a data discrepancy. The result records the actual controller state and keeps `execution_tested` and `deployment_approved` false. The standard `sim2real-check` readiness condition remains unchanged.

## W2 phase openings

Use Python 3.11 with the numeric environment below. Set `PYTHONPATH="$PWD/String_Agent:$PWD"` in the checkout root. Create a local JSON object whose `harp`, `paper_plane` and `snowball` values are absolute paths to completed trajectory runs. Set `world` to the local production world directory containing cards/data/cards_scene.npz, bread/data/v6/poses.npz, robotfit/bread_links_order.npz, harp/data/harp_scene.npz and snow/NOTES_v7.md. Optional `water` points to the public pour native_sources directory with scene.json and scene.npz. Their hashes must match the replay manifest. Missing water input omits that task. No production files belong in Git.

```sh
export PYTHONPATH="$PWD/String_Agent:$PWD"
"$H4D_PYTHON" -B -m harness.sim2real.segments "$INPUTS" "$SW_OUT/segments-01"
```

Each row in `segments.json` uses the original numerical sample indices, inclusive. Harp covers the full native performance with shared phase boundaries. Paper plane uses the rig phase markers and preserves release as an instant. Snow uses three documented display intervals clipped to W2. Cards and bread select the first and last native samples inside the cut. Water evaluates the two flange meshes at integration times. Duplicate camera passes are excluded. The bread link order follows the production renderer. Local production inputs are hashed for reproducibility, without claiming full archive verification.

For each side, use the first sample exceeding 0.05 mm or 0.02 degrees relative to the phase start. Scale that individual local change by a common factor to at most 0.5 mm and 0.2 degrees. These are numerical diagnostic choices. A long gap is retained, with no interpolated motion implied. A still wrist may coexist with moving fingers.

The following separate Mac command contacts both registered controllers for **queries only**. It requires the SDK and inventory described above.

```sh
"$H4D_PYTHON" -B -m harness.sim2real.solve_segments "$DEVICES" "$SW_OUT/segments-01/segments.json" "$SW_OUT/queries-01"
```

It applies each hypothetical delta separately in the local orientation of one measured FK anchor. An identical local frame is an uncalibrated assumption. It sends only joint, state, error, queue, FK, IK and limit queries. In position mode it accepts stable states 2 and 5 for mathematics only. State 5 remains unready for motion. No state changes or movement requests are implemented. Each side stops querying on a fault or inconsistent observations. `complete` means that calls returned. `within_diagnostic_bounds` additionally requires both limit flags clear, a maximum 2-degree raw IK branch change and FK round-trip errors up to 0.01 mm and 0.01 degrees. These thresholds only diagnose the calculation. They establish no clearance, physical accuracy, grasp, payload, synchronized execution or safe transfer.

## First review

Use a source checkout and Python 3.11. Run from the checkout root. The standard [task launcher](../../../tasks/README.md#run-a-task) uses uv for setup. You can also select an existing Python environment with NumPy 2.4.6 and SciPy 1.17.1 using `SW_PY` and `H4D_PYTHON`.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py snowball --variant trajectory --setup
python3 -B tasks/run.py snowball --variant trajectory --out "$SW_OUT/w2/snowball"
export H4D_PYTHON="$SW_OUT/envs/numeric/bin/python"
bash String_Agent/harness.sh sim2real "$SW_OUT/w2/snowball" "$SW_OUT/check-01" --frames 0 20
bash String_Agent/harness.sh sim2real "$SW_OUT/w2/snowball" "$SW_OUT/check-02"
bash String_Agent/harness.sh inspect-run "$SW_OUT/check-02"
```

An existing run is the directory containing `receipt.json` and its trajectory outputs. The input must be complete. The adapter compares file sizes and SHA-256 digests with that receipt. Every output directory must be new and outside the checkout. Frame windows include the first index and exclude the stop index. Original source times and indices stay unchanged. Review at least two samples.

| Input | Selected time and pose fields | Review scope |
| --- | --- | --- |
| W2 snowball | `shot_time_s`, `link_world` | 341 samples, 72 fitted transforms. The MPM hold gesture is a separate take. |
| W2 harp | `time_s`, `link_matrices`, `joint_q` | Validate names, joints and clock against the bound FEM motion. Normalize the original float32 quaternions and report the maximum change. |
| W2 water_pour | `integration_time_s`, `body_poses` | Named bodies on the integration clock. Select a verified robot link explicitly. |
| W2 shuffle | `release_step * 0.002`, `release_links` | Indexed release geometry only. The camera edit repeats time. |
| W2 bread | `time_s`, `link_world` in `knife.npz` | Indexed geometry only. Tool registration is disabled for unnamed meshes. |
| W2 paper_plane | AERO right throw arm clock and static left dryer arm | 76 right flange poses at 50 Hz. Both rig hashes are bound to the receipt. Object flight and edited repeats are excluded. |
| Private UTRA 6-550 | [Motion JSON](../examples/utra550_motion.json) | One continuous take with explicit provenance, joint windings, mounting and base. |

For an existing private project, keep its files outside Git. Export one take matching the [arm convention](../robot_arm/README.md#mounting) and supply that JSON path instead of the W2 directory. The bundled example is synthetic. Its offsets do not describe a physical workstation.

## Same-material registration

Each attempt binds the actual source, material record and calibration files by SHA-256. Preserve failures and use a new record after any change. An identical ID only states what the operator declared. Independently review the specimen, contact surfaces, preparation, geometry and material response. Use the [transfer checks](../docs/TRANSFER_GATE.md) for scientific acceptance.

Supply an external UTF-8 JSON file with `--station PATH`. All transforms are proper rigid 4×4 matrices acting on column vectors, with translation in metres. Times are seconds and joint angles are radians.

| Field | Content |
| --- | --- |
| `source_sha256` | Copy `source.sha256` from the initial review. |
| `station_id`, `sim_material`, `real_material` | Nonempty identifiers. The two material IDs must match. |
| `registration_evidence`, `material_evidence` | Paths relative to the station JSON, or absolute paths to local evidence. |
| `registration_evidence_sha256`, `material_evidence_sha256` | SHA-256 of each nonempty file. |
| `world_from_sim` | One surveyed transform for the complete rig. |
| `tools` | Ordered list of objects with `name`, `source_link` and `link_from_tcp`. The UTRA input exposes `gripper`. Each tool can include `utra550` with `world_from_base` and `flange_from_tcp` for branch screening. |
| `max_feedback_gap_s`, `position_tolerance_mm`, `angle_tolerance_deg` | Positive, independently chosen measurement criteria required for comparison. |

The registered target is `world_from_sim @ sim_from_link @ link_from_tcp`. Verify tool identity, axes and datum with independent measurements. Keep controller-specific joint ordering, directions and offsets in the station adapter. Never infer them from an address or a rendering model.

## Iterate with observations

Use `--feedback PATH` with a synchronized JSON log containing `kind` (measured or synthetic), `source_sha256`, `station_sha256` (digest of the entire station JSON), ordered `tool_names`, strictly increasing `time_s` on the selected source clock and `world_from_tcp` shaped [samples, tools, 4, 4]. Convert controller timestamps using the measured clock alignment before export. A missing endpoint or excessive gap fails the run. Translation is interpolated linearly and rotation by spherical interpolation.

```sh
bash String_Agent/harness.sh sim2real "$SW_OUT/w2/snowball" "$SW_OUT/check-03" \
  --frames 0 20 --station "$SW_OUT/station.json" --feedback "$SW_OUT/feedback.json"
```

Inspect `review.json` for the first affected source frame, tool errors and model warnings. A tracking exceedance remains in the report even when processing succeeded. Fix one cause, rerun the same interval, then recheck the entire take. `reference.npz` contains geometry, native joints where available and any aligned feedback. `spec.json`, `run.json` and logs record provenance and failures.

YAM angles are estimated by projecting adjacent-link rotations onto each URDF axis and propagating them to the flange. The renderer's limits provide model diagnostics only. These estimates never form a command stream. Reachability, tracking or a matching material ID alone cannot establish collision clearance, actuator response, grasp, contact force or hardware readiness.

## Review a workstation photo

Use the numeric environment with NumPy, SciPy and libjpeg-turbo's `djpeg`
on PATH. Only upright baseline or progressive JPEGs without EXIF are
accepted. Run from the checkout root with a new external directory.

```sh
bash String_Agent/harness.sh sim2real-photo "$JPEG" "$SW_OUT/photo-01"
bash String_Agent/harness.sh sim2real-photo "$JPEG" "$SW_OUT/photo-02" --review "$NOTES"
```

The first run writes `photo.json` with the image SHA-256 and up to ten
orange components per threshold. RGB tests use three red floors (135,
155, 175), R−G > 65, G−B > 20, B < 115 and G > 30. Two iterations of
binary closing precede connected component measurement. Counts include
filled gaps. The minimum area is the larger of 64 pixels and the image
pixel count divided by 10,000, rounded down.

Optional notes are external JSON containing `image_sha256` and a `regions`
list. Each entry contains `label`, `note` and a half-open `box` in
[x0, y0, x1, y1] pixel order from the upper left. The worker rejects
hash mismatches and out-of-frame notes. It preserves manual observations
separately. Bright objects can share a color and transparent objects can
disappear. No component is selected as a target. This inspection has no
camera connection, controller access or pixel-to-robot conversion.

## W2 action data inventory

```sh
bash String_Agent/harness.sh sim2real-inventory "$LOCAL_ACTION_FOLDER" "$SW_OUT/inventory/run-01"
```

This reads the top-level NPZ files in one local directory. The run records
file hashes and a structural inventory. It never loads pickled data or
extracts archives. It checks finite, increasing `time_s` and matching
finite `joints_rad` with six columns when both fields are present. A
candidate still requires independent confirmation of the robot, joint
order, clock, units, frames, tooling and action meaning. Other arrays are
listed by header only. An unclassified archive can still contain useful
motion in a project-specific format. No trajectory is selected or sent.

## Offline calibration review

Use the same Python environment as the offline review for the runner. The
vision interpreter must have NumPy and OpenCV with CharucoDetector (tested
with 4.8.1). It may be a separate local installation. This command does
not open any camera, network connection or controller.

```sh
bash String_Agent/harness.sh sim2real-calibrate "$INPUTS" "$SW_OUT/calibration/run-01" \
  --vision-python "$OPENCV_PYTHON"
```

The external input directory contains these three JSON files and frame folders.

- `arms.json` is the unmodified output of a bounded `sim2real-read --samples`
  run. Configuration must stay stable within each arm's samples. The
  configured payload is not a mass measurement.
  The report includes a separate `frame_review`. It rotates the configured
  gravity direction of each base into that controller's user frame and
  checks the angle under a hypothetical common orientation. If two
  board surveys are available, it also compares gravity in board coordinates.
  A mismatch does not identify which input to correct. Matching directions
  cannot establish translation or rotation about gravity. Missing or
  unstable directions leave the angle unset. The end I/O status words
  do not identify a gripper, force or opening. Missing monitor fields
  stay absent and contradictory reduced or fence flags are marked unknown.
- An optional `arm_models/` directory holds `arm_capture.json` and the
  per-arm `lite6_kinematics_left.yaml` and `lite6_kinematics_right.yaml`
  from [UFACTORY](https://github.com/xArm-Developer/xarm_ros2/blob/humble/xarm_description/config/kinematics/gen_kinematics_params.py).
  The review compares each arm's forward kinematics with the recorded
  controller flange pose using that arm's world offset. This comparison
  requires zero configured TCP offsets and matching acquisition records.
  It does not estimate tool parameters, register the two bases, or certify
  physical accuracy.
- `tools.json` contains `left` and `right`. Each has an `assembly_id`,
  `frame` equal to `flange`, and `parts`. Each part supplies a distinct
  `name`, positive `mass_kg`, `com_mm` as XYZ in the same flange frame
  and a `source_sha256`. Include the complete mounted assembly. A full
  assembly mass property report can be a single part. Use
  `weighed_mass_kg` and `weighing_sha256` for an independent mass check.
  TCP uses `tcp_xyz_mm`, fixed-axis XYZ `tcp_rpy_rad` and `tcp_sha256`.
  Missing measurements stay null. Evidence hashes are references and
  need separate verification against the source files.
- `camera.json` contains `camera_id`, `stream`, `native_size` [width,height],
  `mount`, `model` and `scale_verified`. Only use `fixed` for a fixed
  optical frame and `opencv_radtan5` for a confirmed compatible stream.
  Do not convert a KB4, double-sphere or unknown lens by renaming it.
  For a compatible camera, provide native, consistently oriented images
  of a planar 9 by 6 ChArUco board, DICT_4X4_50, 28 mm squares and
  20 mm markers, non-legacy layout. Record both print scale checks
  before setting `scale_verified`.
- Optionally add the original `camera_calibration.txt` from
  [Vilota's exporter](https://github.com/vilota-dev/ecal-common/blob/main/python/images_postprocessing.py)
  next to `camera.json`. The input is tracked with the run. Inspect
  `camera.vilota_export` in `review.json` for per-topic candidates and
  rectification flags. Match the exact topic, physical sensor, resolution,
  crop, calibration date and rectification against the source before use.
  Exported intrinsics are never used to fill missing measurements or
  overwrite a fit. Sensor body and IMU frames cannot stand in for arm bases.
- A matching optional `vkl.json` from the local four-sensor audit binds that
  text file to the recorded sensor IDs, native JPEG sizes and lens parameters.
  The report is for 1280 × 800 unrectified VKL channels S0/cama through S0/camd.
  Inspect `camera.vkl.channels` for DS and KB4 projection differences on an
  angular grid. These measure internal agreement, without observed features
  or a surveyed robot base. No channel or model is selected by this check.
  Bind an offline review view in `camera.json` with its topic in `stream`,
  numeric `sensor_idx`, `native_size` and the source `recording_sha256`.
  Use at least three distinct native board views of that channel in `check/`.
  For the central forward region up to 80 degrees, `board_model_checks`
  evaluates both models against ChArUco corners with planar IPPE hypotheses.
  Residuals use the same corners as the pose fit. A physical survey and
  independent model validation are still required.
  Keep private MCAP recordings outside the repository.
- Put unique, same-stream views in `fit/`, separate validation views in
  `check/`, and one stationary board view in `reference/`. PNG, JPEG
  and BMP are supported. The local quality screen requests at least 10
  fit and 3 held-out views with 8 or more corners in each, plus viewpoint
  variation. These choices do not certify any real-world accuracy.
  The program compares decoded sizes and hashes. Independently verify
  camera identity, lens state and capture history.
- Optional `survey_mm` in camera.json has one entry per arm, each with
  `reference_sha256`, `fit` and `check`. These lists require at least 4
  and 3 independently surveyed, noncollinear corners respectively.
  Each row specifies `corner_id` (ChArUco corner, not marker) and
  `base_xyz_mm` in that robot's base. Use disjoint IDs and the board pose
  from the stationary view. A camera-to-IMU transform alone is insufficient.

Inspect `review.json` separately from runner completion. Reported errors
include fit and check image residuals in pixels and survey residuals in
mm where available. The two tests do not validate a combined robot path.
A planar view can have multiple pose solutions. All candidates remain
unselected, with no deployment approval, no controller writes and no
motion targets. Any mount, resolution, crop, zoom, frame, end-effector
or board change requires reviewing the relevant measurements again.
