# Whole-body basketball drills

One floating-base humanoid walks and dribbles, jogs, gathers with both hands, changes hands in place and takes a moving jump shot. Walking alternates support. The jog includes intervals with zero normal load on both feet. The change of pace moves from a walk to a jog with a continuous right-hand dribble. Each action starts from one initial state. Gravity, aerodynamics and native collisions govern the free ball.

## Model and controller

The model uses the 29-joint [Unitree G1 EDU](https://www.unitree.com/g1/), two [Sharpa W02](https://www.sharpa.com/pages/w02) hands with 21 joints each and custom B wrist adapters. The right-handed frame points X toward the rim, Y to the robot’s left and Z up. Units are m, kg, s and rad. An equivalent sphere of radius 0.120 m and mass 0.600 kg models the ball. The visible gym shell is separate from the foot and ball collision geometry.

[build.py](build.py) regenerates commands from the static model and fits in [walk.json](walk.json) and [run.json](run.json). Offline planning and position servos run without stored state trajectories, a human motion generator or a learned policy.

1. [gait.py](gait.py) produces foot placements, support weights, swing paths and trunk timing. The jog integrates vertical acceleration to plan flight.
2. [kinematics.py](kinematics.py) solves leg and arm inverse kinematics. [policy.py](policy.py) coordinates palm position, normal, dribble speed, guarding hand and fingers in the moving torso frame.
3. [Shared planning](../../../../String_Agent/harness/humanoid/planning.py) solves whole-body inverse dynamics, corrects the center of pressure and computes position targets from desired pose, speed and torque. Sparse pulses fitted in contact simulations adjust the right arm. The jog also corrects the final wrist movement and tap.
4. The [humanoid interface](../../../../String_Agent/harness/humanoid/GUIDE.md) sends 500 Hz commands to String World Robotics. Node.js with MuJoCo WebAssembly 3.7.0 and the matching native Python library integrate independently at 0.25 ms. Baseline runs combine joint PD feedback and timed high-level commands. The variants below add ball observations.

<a id="coupled"></a>
### O01.drive-coupled · 29-joint dribble feedback

After [setup](#reproduce), run `bash tasks/Olympics/basketball/basketball.sh drive-coupled 42`. Ball seed 42 is the default. Find results in `$SW_OUT/O01/drive-coupled-42`. Each run generates 1.32 s of preparation and an 8.90 s moving shot from the static model without SONIC, Metaphor, recorded human motion or a learned policy. Simulation waits for prediction. Hardware remains untested.

[drive_coupled.py](drive_coupled.py) shares the reference, lift, release and lower-body recovery controller described below. Its main changes cover the first nine bounces. For each bounce, four recent ball poses provide speed and spin estimates for a contact preview in the controller’s own model. Inputs are the nominal initial state, observation history and transmitted targets. The controller receives neither the ball seed nor the perturbed scene. Each upper-layer update requests five joint groups in column order. There are six left leg, six right leg, three waist, seven left arm and seven right arm axes. Both 21-joint hands follow the contact plan.

[dribble_body.py](dribble_body.py) combines the right-arm response with the response of 22 more joints at three times. The right arm uses five or six times in [drive_response.json](drive_response.json). [dribble_body.json](dribble_body.json) holds the extra responses. Residuals cover ball position, velocity and spin, pelvis and body joint states and corresponding velocities. [Configured weights](drive_coupled.json) define a regularized least-squares fit. Each candidate is projected into joint and rate limits. Each bounce compares the original plan with up to five corrections using measured preview cost. A simplified prediction of the next return is diagnostic only, with `receive` set to zero. The updated prediction state carries across bounces.

| Phase | From observations to commands |
| --- | --- |
| Dribble | All 29 body axes can change in each of nine windows. The latest observation precedes command onset by 10 ms. |
| Lift and shoot | Two windows adjust right-arm clearance and release. A free-flight preview selects the shot. |
| Landing and recovery | Select ankle cushioning once. Use pelvis and joint history for 60 finite-horizon adjustments to the 15 waist and leg axes. |
| Every integration step | Limited PD drives all 71 axes. The solver evolves the ball, net and pelvis. |

Inspect `plan.npz`, `synth/actions.npz`, `synth/observations.json`, `decisions.json` and `policy-receipt.json`. The first two hold 4,450 × 71 target arrays in radians. Their difference gives the feedback corrections. All variants share independent integration, numerical verification and task checks. Development seeds 42 and 50 passed all 21 checks. Seed 7 failed numerical verification and received no task score. These three development examples cannot estimate a population success rate. Read `group_peaks_rad` for the peak correction per group and bounce.

Run the following at the repository root to recompute the nine additional 80 × 66 response matrices and trace the left shoulder on bounce six. Use the regenerated nominal scene and commands with the same MuJoCo version and single-threaded BLAS.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD/String_Agent${PYTHONPATH:+:$PYTHONPATH}"
task=tasks/Olympics/basketball/drills
d="$SW_OUT/O01/drive-coupled-42"
"$H4D_PYTHON" -B "$task/calibrate_dribble_body.py" "$d/nominal" "$task/drive_response.json" --compare "$task/dribble_body.json"
"$H4D_PYTHON" -B -m harness.humanoid.actions trace "$d/trial" left_shoulder_yaw_joint 1379
```

<a id="control"></a>
### O01.drive-control · Whole-body feedback

See [setup](#reproduce) for the model and environment. Use a fresh `SW_OUT` and run the individual lines as needed. At seed 7 the last line completes only three bounces and should exit with a nonzero code.

```bash
bash tasks/Olympics/basketball/basketball.sh drive-control 7
bash tasks/Olympics/basketball/basketball.sh drive-control-arm 7
bash tasks/Olympics/basketball/basketball.sh drive-control-fixed 7
```

[drive_control.py](drive_control.py) runs the baseline planner below and offsets each coordinate of the initial ball center by a seeded value within ±0.5 mm. The three groups share the lift, follow-through and landing references in [drive_control.json](drive_control.json) and `solimp="0 0.88 0.0024"` for initial contact on the 36 net segments. The [net sensitivity study](#net) explains the difference from `drive`. A direct comparison against the original net changes more than one factor.

The nominal plan sets the relative timing of gait, center of mass and hands. The torso provides a common reference for the limbs. [drive_coach.py](drive_coach.py) receives observation history at 72 scheduled times. Actuators recompute limited PD torque every 0.25 ms. The command record has 4,450 rows of 71 joint targets. Dynamics determine the ball and pelvis trajectories.

| Time | Observations and computation | Editable targets |
| --- | --- | --- |
| Nine dribble windows | Infer velocity, spin and position error from ball centers and wxyz quaternions. [drive_predictor.py](drive_predictor.py) previews contact. | Seven right-arm axes |
| 6.500 s | [lift_control.py](lift_control.py) predicts ball clearance to the head and wrists. Keep a valid lift or compare up to 13 candidates. | Seven right-arm axes |
| 6.634 s | Preview 14 release plans and independent ball flights. Compare rim position, clearance and joint speed. | Seven right-arm axes |
| 6.856 s | [contact_choice.py](contact_choice.py) uses delayed pelvis, waist and leg readings to compare ankle load and recovery pose for 20 landings. | Four ankle axes. The other 11 keep their references. |
| 7.020–8.820 s at 30 ms intervals | [body_control.py](body_control.py) feeds pose and velocity errors and the previous correction to a finite-horizon linear quadratic regulator. After 60 updates it returns to the reference. | Twelve leg and three waist axes |

Right-arm observations include four ball poses. The lower body receives a 43-component sample. The latest observation precedes the window by 10 ms and the request precedes it by 6 ms. The simulation waits for host computation. The slowest request on seed 7 took about 9.92 s. Observations can correct the internal predictor. After initialization the scored trial receives target angles only. During walking and jogging, the waist and legs use the reference and joint PD. High-level lower-body corrections start after release. The sensors are simulated. This controller has no hardware or real-time verification.

Seed 7 is a development example. The whole-body variant advances 2.351 m with 12 alternating steps and nine bounces before the gather. Release occurs at 6.70725 s. The ball crosses the rim plane downward at about 7.50962 s with an offset of 18.3 mm. The right-arm-only variant also scores. Lower-body corrections reduce final pelvis speed from 3.88 to 3.43 mm/s and increase peak single-step landing force from 2,301 to 2,416 N. This example cannot establish an impact reduction. The whole-body variant at seed 11 failed cross-backend numerical verification. The records remain available without a task score.

Check the seed and ball in `condition.json`, observations and predictions in `synth/observations.json` and `decisions.json`. The arrays in `synth/plan.bin` and `trial/targets.bin` are row-major little-endian float64. After a complete run, `policy-receipt.json` verifies commands and states. `score.json` reports task outcomes. Follow the [whole-body feedback guide](../../../../String_Agent/harness/humanoid/GUIDE.md#whole-body-feedback) to trace one target. Regenerate the baseline `drive` scene and commands to recompute the landing recovery table and 60 gains.

```bash
bash tasks/Olympics/basketball/basketball.sh drive
"$H4D_PYTHON" -B tasks/Olympics/basketball/drills/calibrate_stance.py "$SW_OUT/O01/drive/trial" --workers 5
(cd tasks/Olympics/basketball/drills && "$H4D_PYTHON" -B -m unittest discover -p 'test*.py')
```

<a id="drive"></a>
### O01.drive · Moving jump shot

Run `bash tasks/Olympics/basketball/basketball.sh drive`. [drive.py](drive.py) and [drive_motion.py](drive_motion.py) generate a change of pace with dribbling, a two-hand gather, a jump shot and a recovery from the static G1 and dual W02 model. The upper layer follows the schedule. All 71 joints retain limited PD control.

1. Recompile the change of pace and gather. In `setup`, simulate 660 commands from rest to reach double support at 1.32 s. Translate robot and ball together by approximately (+0.414, −0.016) m, preserving their relative positions and velocities. This is the only initial state of the main run. The preparation stays outside the main shot.
2. Recompile the cushioned shot in `jump`. Join 2,790 dribble and gather targets to 1,660 targets starting at control index 20 of the shot. Four palm correction points relative to the ball center align the hands after the gather. Separate leg IK splines for support and takeoff combine with 23 groups of arm poses, velocity compensation, shoulder load adjustments and a 0.23 s center-of-mass transition.
3. The `release` block in [drive.json](drive.json) adds 4,786 per-sample increments across 35 axes. Offline contact trials fitted the push direction, finger release order and spin. The underlying shot has additional corrections. After release, eight sets of leg parameters and hip, knee and ankle pulses shape landing and recovery. Generation reads no historical states. Changes to the model, time step or contact parameters require refitting.
4. [score_drive.py](score_drive.py) verifies both preparation and the main run before scoring 4 kHz contact and joint data and 500 Hz ball and free-pelvis states. Require at least 12 alternating steps, nine returns including the final catch and 2 m of progress. First contacts must be less than 25 ms apart and both hands must carry load for over 70% of the hold. Release must occur in a flight exceeding 100 ms with over 20 mm clearance under both feet. Check final right-hand contact, backspin, rim passage and net exit without board or rim contact.
5. [drive_checks.py](drive_checks.py) recomputes contact-free ball aerodynamics and checks ankle torques with the linkage Jacobian. The inertia correction estimates model sensitivity. The jog uses short steps with brief flight. Testing excludes real-hardware timing, perception noise and success rates over arbitrary initial states.

Use `drive hold` for six additional seconds of balance in `drive-hold`. The first ball–floor contact after the gather ends the shot scoring window. A ball that bounces before passing the rim fails. Later rebound contacts with the hand are listed separately. Run `python -B -m unittest test_drive` in this directory to exercise these boundaries.

<a id="response"></a>
### O01.drive-response · Calibration and controls

From the repository root, run `bash tasks/Olympics/basketball/basketball.sh drive-feedback 7`. Inspect `$SW_OUT/O01/drive-feedback-7`. In a separate run, `drive-fixed 7` disables observation corrections with the same seed and ball-center offset, bounded by ±0.5 mm per axis. Only scene generation and verification receive the seed. The controller receives the nominal model, nominal targets, response parameters and observations. Both variants keep joint PD.

1. [calibrate_response.py](calibrate_response.py) integrates the unperturbed scene under the original plan. Central differences with spline perturbations of ±0.000012 rad per window estimate local responses of ball, pelvis and body poses and velocities to arm targets. The first eight windows have 35 parameters each and the ninth has 42. A total of 653 short predictions provide nine stored 80-component targets and their response matrices.
2. [drive_predictor.py](drive_predictor.py) advances its own model with previously sent targets. It receives four consecutive ball centers and quaternions, 2 ms apart. The latest frame precedes execution by 10 ms and the request by 4 ms. Position and linear and angular velocity errors update the internal prediction only. Torques and contacts advance the scored trial.
3. Preview the original plan, then try up to three rounds of regularized least squares. Select the right-arm candidate with the lowest weighted error. Only columns 43–49, indexed from zero, may change. Preserve boundary targets and rate limits. High-level ball feedback ends before the gather and shot.
4. [drive_response.py](drive_response.py) and the common harness verify observation timing, controller reconstruction, transmitted commands, simulation states and untouched axes. A numerical failure precludes scoring. Verified runs face the same 21 checks as `drive`. Inspect `condition.json` for offsets, `decisions.json` for prediction errors, `synth/capture.json` for host time and `policy-receipt.json` for replay agreement.

In the seed 7 feedback run, 894 command periods changed. The largest right-elbow change was about −0.128° at 3.300 s. This trial completed nine returns and the jump shot. The fixed control at the same starting state exceeded the cross-backend torque error limit and received no score. The experiment uses precise, noiseless simulated observations. The interval from request to execution is 6 ms of simulated time. Computation and communication take seconds of wall time.

After [setup](#reproduce) and `drive-feedback 7`, recompute the calibration below. The default reports errors. Supply `--output` to write a new JSON file.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  "$H4D_PYTHON" -B tasks/Olympics/basketball/drills/calibrate_response.py \
  "$SW_OUT/O01/drive-feedback-7/nominal" --workers 5
```

<a id="extended-trials"></a>
#### Extended trials and scoring boundaries

The original net was tested with 20 additional pairs of initial states, seeds 301–320. The prototype passed 80 recent ball poses to the predictor, which used the last four. This entry point sends only those four poses. The fixed group passed numerical verification 17 times. All 17 failed after two to four returns. The predictor passed numerical verification four times. All four reached nine returns before failing on speed, body contact, ankle load or landing recovery. **Both groups passed 0/20 full trials.** Unverified trials received no action score. Development seed 7 is outside this set.

The original scores remain in the review record. On predictor seed 301 the original scorer used two adjacent floating-point values for release and foot load at the same physics step. This dropped one load sample. Integer physics steps now select 2,400 consecutive landing samples. The gather starts at the first hand contact, retaining the 25 ms limit between hands. That change affected the dribble sequence and two-hand scoring for seeds 314 and 317. Neither group changed its overall outcome on any trial.

<a id="net"></a>
#### Net contact sensitivity

`drive-net-feedback 5` and `drive-net-fixed 5` form a separate material comparison. Following [MuJoCo’s definition of contact impedance](https://mujoco.readthedocs.io/en/stable/modeling.html#impedance), [drive_net.py](drive_net.py) changes `solimp` for 36 net segments from `0.65 0.88 0.008` to `0 0.88 0.0024`. This lets the constraint build up from lower impedance at first contact. Segment geometry, mass, friction, joints, braid tendons, time step, ball, robot and controller stay fixed. This comparison studies contact discretization sensitivity. It has no physical net calibration. Keep the original experiment separately.

Feedback seed 5 generated identical commands with both nets. The states first diverged at 7.536 s. The modified net passed numerical verification but failed the action check because final pelvis speed still exceeded 0.025 m/s. The original net failed the numerical threshold. Run `python -B -m unittest test_drive test_drive_response` to check the scope of the net edit, observation windows, catch ordering and landing boundaries.

<a id="gather"></a>
### Two-hand gather after a moving dribble

[gather.py](gather.py) uses the same change-of-pace generator and alters the last bounce with [gather.json](gather.json). Two seven-axis points adjust the right palm. Waist pitch and hand closure transition smoothly. The arms use 14 joint angles at 97 fitted times. Cubic splines undergo angle and target-rate checks. Foot support follows the change-of-pace sequence. The action has 3,705 timed command periods at 2 ms and no high-level ball feedback. The passive basket and net are present from frame one. Both hands hold the ball at the end.

[score_gather.py](score_gather.py) distinguishes dribbles from the catch using contact records. Initial effective catches must be less than 60 ms apart. The run continues for over 1 s after the catch. During the final 0.8 s both hands must exceed 0.2 N normal load in over 70% of samples. Each hand must accumulate more than 1.5 N·s normal impulse. Checks include flight, step order, steps under dribble, sole drift during support, ball height, terminal speed and speed limits on all 29 body axes. Multiple finger contacts contribute to the sum of normal loads. Vertical support requires their directions as well.

[sustain.py](sustain.py) derives `stable` and `hold` from the same targets. Starting at 6.90 s, seven groups of arm increments in [sustain.json](sustain.json) rotate both palms over 0.44 s. The offline fit used palm targets rotating around the ball center and arm IK. Joint dynamics govern the actual wrists and palms. One development pose brought the left upper arm into the trunk. Changing the redundant shoulder solution removed this contact while keeping self-collision checks active. `stable` uses 4,105 commands. `hold` appends 6,000 copies of the final command.

[score_hold.py](score_hold.py) retains all short-run checks and requires every target to stay fixed for the final 12 s. Both hand loads must exceed 0.2 N on over 98% of substeps. Extra ball collisions and robot self-collisions fail the test. During the extension the ball center must remain within 30 mm of its start with speed below 0.10 m/s and height above 0.95 m. Each foot must stay above 5 N with less than 4 mm horizontal drift at the sole landmarks. Ball position and speed are checked at 500 Hz, contact and foot data at 4 kHz.

### Change of pace

[advance.py](advance.py) compiles O01.advance from [advance.json](advance.json) and the static model. The first four steps last 0.466 s each. The next two take 0.402 and 0.344 s, then the cadence reaches 0.300 s per step. Lift height, support duration, torso lean, pressure distribution and guarding arm change together. The right palm follows the next reception point on a separate 0.498 s dribble period. Offline contact previews predict the return point and fit right-arm pulses. The configuration stores two seven-axis offsets per pulse and three ankle trims. It needs no old command table. All steps and rebounds evolve in one continuous simulation.

## Crossovers and changes between the legs

[exchange.py](exchange.py) reads stance width, fore–aft foot offsets, pelvis shift, waist turn, palm and finger settings and impulse corrections from [crossover.json](crossover.json) or [between.json](between.json). It reuses the shot module’s support, inverse dynamics, limits and linkage calculations. Some offline fits apply at single command samples. No prior state files are loaded. The hands alternate. Each change consists of a push, floor bounce and catch by the other hand.

[score_exchange.py](score_exchange.py) examines direction, the whole ball path and both feet. Each change requires over 0.36 m lateral travel, ball center above 0.40 m at reception and receiving impulse above 0.22 N·s. During a crossover the ball center must clear the knees by more than one radius as it crosses the midline. Between the legs, the ball center must cross the vertical ankle plane between 22% and 78% of the ankle line, with the ball top at least 0.10 m below the pelvis. Both tasks need at least five valid alternating changes. Any positive ball contact load on a foot, leg, adapter or trunk fails the trial.

## Delayed ball-pose feedback

[respond.py](respond.py) computes a nominal plan and uses [pose_control.py](pose_control.py) and the [harness feedback interface](../../../../String_Agent/harness/humanoid/feedback/__init__.py) to generate the trial. Let `k` be the first command index of an update.

- The latest pose is from `k−5`. The request goes out at `k−3`, leaving 10 ms from observation and 6 ms from request to command on the simulation clock. The simulator waits for the host. See `synth/capture.json` for host time.
- Observations contain only the ball center and wxyz quaternion. Past frames estimate center, linear velocity under gravity and angular velocity. A release from rest uses the known initial velocity. The callback has no access to future positions, loads, seeds or offsets.
- Multiply the reference error by an offline inverse local contact response to obtain seven-axis piecewise cubic corrections. The change-of-pace variant uses [advance_feedback.json](advance_feedback.json). Enforce position and rate limits in predefined windows and preserve the other 64 targets. Quantize commands to single precision before handing them to the drives.
- `humanoid run` replays received commands from the same initial state and the native library recomputes independently. `respond.py check` extracts past observations from the verified trace, reconstructs decisions and compares commands and the full state record byte for byte. Ball poses are simulation signals. The experiment includes no physical camera or image tracking.

<a id="reproduce"></a>
## Reproduce from the repository root

Use `O01-B.xml` with SHA-256 `c53dc65e16f6013a1f25ec2039a496724e8e1da1fc542185c7cf7a1d2cbeaf5f`. The source pack places it under `inputs/`. Set `O01_MODEL` to select an identical copy. The verified environment uses Python 3.11, NumPy 2.4.6, SciPy 1.17.1, MuJoCo 3.7.0, Node.js and `@mujoco/mujoco` 3.7.0. Set `SW_OUT` to a fresh external results directory and `MJ_WASM` to the package directory with `mujoco.js` and `mujoco.wasm`.

```bash
export H4D_PYTHON="${H4D_PYTHON:-$(command -v python3)}"
export SW_SOLVER="$PWD/String_World"
task=tasks/Olympics/basketball/drills
model="${O01_MODEL:-$PWD/inputs/O01-B.xml}"
if [[ -z "${O01_MODEL:-}" && ! -f "$model" ]]; then
  model="$("$H4D_PYTHON" -B tasks/Olympics/basketball/court.py)"
fi
bash tasks/Olympics/basketball/basketball.sh drive
bash tasks/Olympics/basketball/basketball.sh drive hold
bash tasks/Olympics/basketball/basketball.sh advance
bash tasks/Olympics/basketball/basketball.sh gather
bash tasks/Olympics/basketball/basketball.sh gather stable
bash tasks/Olympics/basketball/basketball.sh gather hold
bash tasks/Olympics/basketball/basketball.sh crossover
bash tasks/Olympics/basketball/basketball.sh between
bash tasks/Olympics/basketball/basketball.sh advance-feedback
for action in walk run; do
  D="$SW_OUT/O01/$action"
  "$H4D_PYTHON" -B "$task/build.py" "$model" "$action" "$D"
  bash String_Agent/harness.sh humanoid inspect "$D/task.json"
  bash String_Agent/harness.sh humanoid run "$D/task.json" "$D/trial"
  bash String_Agent/harness.sh humanoid verify "$D/trial"
  "$H4D_PYTHON" -B "$task/score.py" "$D/trial" > "$D/score.json"
done
```

Use a new output directory. Each task generates a scene with the initial state, named joint targets and a task manifest with file hashes. The trial directory preserves states, normal loads, torques and independent integration errors. Refit and retest after changing robot, mass, friction, time step or controls. Motion is sensitive to contact numerics, so byte-for-byte replay can vary by platform.

## Scoring scope

[score.py](score.py) verifies the record before checking feet, ball and robot independently. Require at least five alternating steps, at least five steps under dribble and over 0.90 m of progress. Effective contact impulse must exceed 0.08 N·s. Merge same-side contacts within 35 ms. Hand and floor contacts must alternate with at least five returns. The flight tests distinguish walking and jogging using 10 ms and 1 mm thresholds. Jogging needs at least three flight intervals. Measure the maximum horizontal drift of each sole contact while its sustained load exceeds 5 N. All three actions require less than 10 mm drift, upright posture and a stable finish. Also check motion across seven joint groups and an additional 10 rad/s body joint limit. See the script for full thresholds. Stationary changes have the geometry and contact tests above. Shooting and hardware suitability need separate verification.

O01.advance adds four or more steps without a qualifying flight by 2.30 s and at least three flight intervals between 3.00 and 5.40 s. Mean forward pelvis speed must exceed 0.20 m/s over 0.60–2.20 s and increase by over 0.12 m/s over 3.50–4.90 s. Require at least four bounces per phase, 12 steps under dribble, ten returns and 2 m of progress. These brief flight intervals use both sole geometry and contact force.

See [controls](../CONTROLS.md) for paired offsets and expected failure codes. In a fresh directory use `respond.py generate "$model" advance "$D" --offset-mm X Y Z` for a custom shift. Add `--fixed` to disable corrections. After the inspect, run and verify commands, execute `respond.py check "$D"` and `score.py "$D/trial"`. Both Python scripts are under `$task`. Each action begins from its own start state. Stationary changes run separately from the moving dribble.
