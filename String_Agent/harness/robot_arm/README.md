# UTRA 6-550 motion review

Use the existing harness for two separate questions. Does the six-joint motion
produce the intended tool pose? Does the rendered action preserve what the
camera observed? These checks measure sampled geometry. Physical interaction
still needs the [simulator](../docs/SIMULATOR.md) and its own evidence.

From the repository root with Python 3.10+ and NumPy, run

```sh
bash String_Agent/harness.sh cases UTRA550
bash String_Agent/harness.sh query utra550_motion String_Agent/harness/examples/utra550_motion.json
bash String_Agent/harness.sh query utra550_reach String_Agent/harness/examples/utra550_reach.json
bash String_Agent/harness.sh query project_landmarks String_Agent/harness/examples/project_landmarks.json
bash String_Agent/harness.sh query reference_alignment String_Agent/harness/examples/reference_alignment.json
```

The fixtures are synthetic. Replace the provenance and observations for every
task. Store videos, meshes, calibration, controller outputs, editable scenes
and run receipts in the external task workspace. The CLI accepts
`--out PATH` before the command.

## Mounting

1. Identify the arm, wrist, accessory and tool configuration. The geometry here
   follows the [UTRA 6-550 URDF](https://github.com/UmbraTek/ut_arm_ros/blob/f81de89f7613a3ed472ecb80a89e93af25b51f51/arm_description/ikfast/utra6_550_robot.urdf).
   Retain the vendor license with meshes. The world and tool transforms are
   explicit because a different adapter, camera or assembly changes the datum.
2. Supply a fixed `world_from_base` and `flange_from_gripper` as right-handed
   4 × 4 homogeneous matrices. Multiply column vectors. Use metres, seconds
   and radians. Compose base, six joint origins and rotations, then the mount.
   The sixth joint includes a quarter turn about local X before rotation about Z.
   Keep the gripper base separate from its moving pad centres.
3. Record `joints_rad` in physical order A1–A6 at each `time_s`. If solving
   inverse kinematics, compare feasible shoulder, elbow and wrist branches with
   the actual joint windings. Rank continuous paths within each take. An
   unreachable interval stays visible. Never use modulo arithmetic to hide a
   joint stop. Check sampling gaps and reversals at the original rate.
4. Model the [UMBRATEK linkage](https://github.com/UmbraTek/ut_arm_ros/blob/f81de89f7613a3ed472ecb80a89e93af25b51f51/utra_gripper/urdf/gripper.urdf.xacro)
   through each joint's origin, axis and mimic sign. If provided, `jaw_rad`
   is the left knuckle angle. Do a mesh sweep over the actual opening range.
   Measure clearance at the same pad surfaces on both fingers. The driver's
   numeric limits alone permit poses with interpenetrating pads. Verify
   attachment, contact offset, neighbouring hardware and free motion after
   release separately. An offset tool needs its own fixed transform.
5. Compare `reference_gripper` with the recomputed gripper base. Provide an
   independent world pose or `null` for each sample. For an editable scene,
   evaluate its world matrices after constraints. A match to the original rig
   establishes reconstruction consistency only. For a human reference,
   compare a common object or tool landmark instead of a human wrist.

`utra550_motion` uses the [robot data sheet, page 3](https://umbratek.com/downloads/utra/UTRA_Robots_Technical_Data_EN-v0.1.1.pdf#page=3)
for travel and speed. The optional driver limits come from the gripper model.
It reports absolute peaks, counts and first exceedances per axis, including A3's
narrower travel. Speed refers to interval averages and is indexed by the
interval's end sample. The first sample has no incoming speed. The gripper
pose difference uses Euclidean displacement in mm and the shortest rotation
angle in degrees. Empty comparisons have null errors.

## Reachability

Use `utra550_reach` on a single continuous interval. Supply a world transform
in `target_gripper` for every time. The base and the tool mount stay fixed.
This check removes the mount and the base, then tests eight combinations of
the radial shoulder direction, wrist bend and elbow sign. For each regular
solution, recompute the flange and check the joint stops. The report records
the first uncovered sample for each branch and every frame for which no
regular branch was recovered.

The next check unwraps the shortest angular increments and asks whether a
single integer turn per axis keeps every sample within travel. A branch must
also meet the sampled speed limits to count as eligible. Joint numbers start
at one, frame numbers at zero. No commands are emitted. Recheck the actual
motion with `utra550_motion` after choosing a mechanism and environment.
A constant branch screen can fail near a singularity, across a missing
observation or when a branch transition would be necessary. A zero count
does not prove physical impossibility. No clearance, force or tracking claim
follows from an eligible branch.

## Camera

Use `project_landmarks` for pinhole views with known calibration. Each
`world_m` row has one XYZ position in metres or `null` for each named
point. Whole missing frames can also be `null`. `camera_from_world` is a
right-handed 4 × 4 transform. Camera X points right, Y down and Z forward.
For Blender, invert the camera's world matrix, then negate camera Y and Z.
The intrinsic matrix in pixels has focal lengths on the diagonal, optional
skew at [0, 1], principal point in the last column and final row [0, 0, 1].
Supply the camera transform, intrinsic matrix and optional distortion once
or once per source frame. The distortion vector contains k1, k2, p1, p2, k3.
Use zero distortion for previously rectified frames.

Keep the supplied width and height, pixel origin, crop and rotation consistent.
This interface treats the image as the half-open area from (0, 0) to
(width, height). If the point is missing, occluded by an explicit
`visible=false` flag, behind the camera or outside the image, the result
contains `null` and a reason. A positive Z value alone does not establish
visibility. Use the actual segmentation or inspected footage to supply
occlusion. The output `projected_px` feeds `reference_alignment` alongside
independent measurements on the same clock. A `computed` CLI status records
only successful calculation.

## Timing

Record every presentation timestamp, camera calibration, crop, object and
landmark identity. Use the original sample order for variable frame rate
footage. Track separate observations of approach, contact, reversal, dwell,
release and withdrawal only when visible. Give repeated events unique IDs.
Distinguish camera edits, introductory frames and work intervals. An actual
discontinuity can be marked by its first frame in `cut_before` for
`utra550_motion`. It suppresses only the preceding velocity interval. A detail
camera switch during continuous motion is not a discontinuity.

For `reference_alignment`, compare a single continuous take in the same camera,
size and crop. Use one row per source timestamp. In each row supply a pixel
pair or `null` per named landmark in `landmarks` order. A whole row may be
`null`. Project the candidate at those times using the documented camera model.
The caller owns the clock mapping and the calibration. Keep the independent
source and candidate observations. A copied input cannot measure fidelity.

- Check paired and missing counts before reading errors. Pixel velocity uses
  consecutive observed pairs and skips gaps. Read the worst frame alongside
  the median and 95th percentile. Depth may be ambiguous even at zero error.
- Supply `motion_threshold_px_s` to compare pauses and direction. A sample
  interval counts as motion when speed strictly exceeds this threshold.
  Select a threshold using image scale, timing and annotation uncertainty.
  No threshold is assumed. Missed motion, extra motion during a pause and
  angles above 90 degrees are counted by interval and by elapsed time.
  Direction errors require both tracks to be moving. Unobserved intervals
  never count as pauses. A moving camera can contribute to this image motion.
- Use both event lists or neither. Each occurrence has an `id` and zero-based
  `frame`. Positive `delta_s` means the candidate was late. A pair with
  strictly ordered source times that becomes tied or reversed is flagged.
  Missing and extra occurrences remain separate.
- Compare a short changed interval, then recheck the complete take. Save
  [temporal diagnostics](../docs/TEMPORAL_QUALITY.md), source and render frame maps,
  overview and close-up views and a decoded full-length movie. Use
  `compare_prefix` on an unchanged prefix when identities and times agree.
  Report actions that a single arm cannot reproduce without assistance.

## Review cycle

Keep observed features, camera estimates and hypothetical changes separate.
Match the table and instrument silhouettes before editing timing. Identify
the earliest mismatch. For each revision record the observation, proposed
change, same-view comparison and regressions. Keep rejected attempts outside
the repository. Native contact checks use a free object and bounded drives.
A prescribed pose replay can diagnose rendering and cannot show that the
fingers carried a free payload. The [pipeline](../docs/PIPELINE.md) describes the
additional evidence for a transfer or physical model claim.
