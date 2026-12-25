# Hand model integration and optional comparison

Use an existing method if it suits the task. In `hand_model_selection_review`, review the actual method, coordinate adapter and quality evidence. The comparison sections apply only to tests you run. Leave relative performance unknown when there is no comparison.

## Fix the comparison inputs

Bind the inputs, calibration, coordinate systems, native time, windows, visibility, candidate settings, metrics, rationale for tolerances and budget in existing records. Keep tuning and review windows separate.

Start with a small set of synchronized instants, for example 12–24, to check geometry and interfaces. Use contiguous short windows for temporal evaluation. Include difficult events as well as clear open hands. Use the same denominator for every candidate. Supply the extra context a temporal method needs and record its cost. Score only the central window common to all candidates. Mark unavailable camera–hand pairs. Exclude complete occlusions from detection failures and retain missed visible hands in the denominator.

Reserve a short window for the final check, untouched by selection or tuning. It provides within-capture validation. Independent captures and 3D truth would require additional data. For a view holdout, fit two cameras and score the third when visible. Exclude that view from fitting in that fold. Report all-view fit residuals separately.

## Standard outputs and adapter checks

Record `method_id`, code, weights, detector, MANO and adapter hashes, precision, cropping settings and the following information for each candidate.

- Native times, camera and source frame indices, physical hand ID, visibility, detection status and failure reason.
- MANO `global_orient`, `hand_pose`, `betas`, translation, handedness and parameter conventions.
- Camera and world joints and vertices with model version, order and units. Keep local initialization and world fits separate.
- Original image and crop mappings, mirror reversal, scaled intrinsics, distortion handling and confidence or uncertainty source.
- Download, setup, inference and optimization time, actual batch size, peak GPU memory and throughput including failures.

To isolate a detector's effect, compare the native pipeline with one using a shared detector and crop. Check projection and backprojection on a known 3D point, the left-hand flip, original-to-crop coordinates and each world-to-camera transform. Weak-perspective monocular camera parameters and root-relative MANO coordinates require conversion before use as metric world translation. Preserve global drift in the reported error. Per-frame Procrustes or scale alignment can obscure it. Report PA-MPJPE only as an additional local shape diagnostic.

## Metrics and selection

Prefer independently reviewed keypoints, valid stereo or depth and views held out of fitting. Self-projections, network confidence and unreliable object geometry cannot supply independent 3D truth. Confidence scores may use different scales across networks.

| Metric | Report | Interpretation |
| --- | --- | --- |
| Visible hand coverage | Visible hand instants with usable output divided by all predefined visible hand instants. Include the longest gap in ms. | Keep a common denominator and break down by hand, camera and event. |
| Reprojection | Median and P95 L2 error in original pixels at independently verified visible points. Include error normalized by hand box size. | Fix box scale from independent observations. Separate fitted views from holdouts. |
| Metric depth | Median and P95 camera-depth discrepancy in mm on reliable visible surfaces | Restrict to valid sensor or stereo support. Mark missing depth as NA. |
| Identity and timing | Hand swaps, track breaks, long gaps, velocities and jumps where motion is observable | Check regrasp and rapid motion. Excessive smoothing can erase both. |
| Hand–object geometry | Penetration depth and fraction on reliable geometry. Measure pad and palm gap in supported contact intervals. | Separate hidden and uncertain surfaces. Fingers may legitimately move out of contact. |
| Cost | Inference and optimization time per frame or window, setup, downloads, peak GPU memory and failure rate | Compare like cache states and separate cold startup. |

Exclude critical coordinate, scale and identity failures. Use declared primary metrics and event risks. For post-optimization comparison, match multiview objectives, budgets and stop criteria. Keep as many candidates as the evidence warrants. Report the error vector and difficult segments. A global mean can hide threading or handoff failures. Avoid retrospective weighted scores. Derive thresholds from observation uncertainty and task scale. A fixed two-pixel or one-centimeter rule will not generalize.

If differences fall within measurement noise, choose a faster or more stable qualifying method without claiming a significant advantage. For interval estimates, pair contiguous blocks in time to account for frame correlation. State when the sample is too small to distinguish methods. Keep `UNAVAILABLE`, `INVALID_ADAPTER`, `FAILED_QUALITY` and `QUALIFIED` distinct. Judge a single candidate on intended use. No comparison means there is no ranking.

## Shared variables and objectives

Report local numerical qualification separately from downstream reference use. Retain a local `FAILED_QUALITY` result. If coordinates, scale and identity are credible, record a provisional use and the residuals, generate the full hand–object candidate and assess the whole interaction. The original threshold remains unmet. Prioritize errors affecting the contact region, relative depth, threading order and action continuity. An isolated noncritical fingertip error need not trigger repeated short-window tuning. See [joint 4D quality requirements](../../../../harness/docs/JOINT_4D.md#quality-requirements). Review fitting observations separately for identification.

For each physical hand `h`, optimize one shape `beta_h` across time and a world root pose `T_world_hand[h,t]` and local joint state `theta[h,t]` at each instant. Every camera observes these variables through calibrated extrinsics and its projection model. Associate left and right identities jointly across views and time. Keep alternative hypotheses for unresolved matches.

Objectives may include visible keypoint reprojection, reliable depth, silhouette, anatomical and pose priors, timing and supported contact or nonpenetration. Normalize residuals by uncertainty, use robust losses and report physical or image-unit errors per term and event. Fix valid calibration. Resolve calibration failures separately and open a new geometry version. Keep cameras and per-frame scale from absorbing hand errors.

Use contact and nonpenetration as geometric evidence only. The [joint state guide](../../../../harness/docs/JOINT_4D.md#shared-state) covers evidence, occlusions, approximate human arm priors and the boundary with dynamics and material fitting.

Work with rotations on SO(3) or the appropriate manifold. Direct averages of axis angles, Euler angles or still-mirrored vertices can be invalid. The lead agent chooses the optimizer and order. Declare the configuration for a comparison. Keep hidden contact as a low-confidence hypothesis. Reject solutions that reduce loss by distorting the hand or binding the entire object to unreliable geometry.

Alternating hand and object updates must preserve calibration, the reference mesh and parameters, reliable observations and material correspondence. Keep frozen material, reference mesh and numerical settings fixed during hand selection. To change them, explicitly [reopen the fit](../../../../harness/docs/FIT_GATE.md#what-to-freeze).

Long sequences can use overlapping windows. Preserve hand shape and identity and check seam continuity in pose, velocity and contact. Save selected results, loss components, termination reason, important failures and recovery checkpoints. NaNs, total occlusion, nonconvergence and missing output preclude a pass. Export MANO, joints, surfaces and uncertainty on the full original timeline for the required hands. Produce complete multiview hand–object overlays for review.

## Deliver evidence

Bind the actual method and its scope to code, weights, input identity, calibration, loss configuration, MANO tracks and quality evidence. For a comparison, include its scope, rationale, failures, untested quantities and budget. Reference the actual records and files through the existing acceptance interface.

Use these records as evidence for `target_4d`. Model selection, full 4D acceptance and MANO contact dynamics have separate checks. The [MANO interaction skill](../../mano-interaction/SKILL.md) handles physical action optimization and full execution under a frozen model with native contact.
