# Whole-body basketball controls

The [humanoid module](../../../String_Agent/harness/humanoid/GUIDE.md) is the harness entry point for a floating base. These tasks share a Unitree G1 EDU with 29 body joints, a pair of Sharpa W02 hands with 21 joints each and one static `O01-B.xml`. The bimanual and hand workbenches retain their own interfaces.

| Task | Generator | Main checks |
| --- | --- | --- |
| O01.olympics.run | [Jog and dribble](olympics/README.md#run) | Alternating support, flight and seven returns to the hand |
| O01.olympics.change | [Two changes of hand](olympics/README.md#change) | Right-to-left crossover and left-to-right between the legs, both while moving forward |
| O01.olympics.pullup | [Pull-up](olympics/README.md#pullup) | Deceleration, two-hand gather, airborne release, basket and landing |
| O01.olympics.chain | [Continuous sequence](olympics/README.md#chain) | One initial state, 12 dribbles, 14 steps, two hand changes and a jump shot |
| O01.olympics.duel | [One-on-one](olympics/README.md#duel) | Original defender 37 slides, recovers and raises a hand in a shared 142-axis simulation |
| O01.drive-coupled | [29-joint dribble feedback](drills/README.md#coupled) | Update legs, waist and arms together while walking and running, then gather, lift, shoot, land and recover |
| O01.drive-control | [Whole-body feedback](drills/README.md#control) | Use ball, pelvis, waist and leg observations throughout the action. Retain arm-only and fixed controls |
| O01.drive | [Moving jump shot](drills/drive.py) | Walk, jog, gather and jump. Check hand contact, takeoff, passage through the net, landing and balance |
| O01.drive-response | [Response experiment](drills/drive_response.py) | Offset only the initial ball position. Compare timed targets with right-arm corrections from delayed poses |
| O01.gather | [Two-hand gather](drills/gather.py) | Step, accelerate, slow down and hold in the same net scene. Check load on both hands |
| O01.advance | [Change of pace](drills/advance.py) | Steps, acceleration, flight and ball returns in one run |
| O01.walk | [Walking dribble](drills/build.py) | Gait, ball contact, bounce, sole loads and joint states |
| O01.run | [Jogging dribble](drills/build.py) | Brief flight, contact, rebounds and full-body state |
| O01.crossover | [Crossover](drills/exchange.py) | Both directions, ball in front of the knees and receiving impulse |
| O01.between | [Between the legs](drills/exchange.py) | Cross the vertical plane between the ankles below the pelvis without hitting a leg |
| O01.shot | [Set shot](shot/README.md) | Hold, release, basket and all 71 servos. Compare scheduled, direct and cushioned variants |

## Run a task

Use `bash tasks/Olympics/basketball/olympics.sh all` for all five [Olympics sequences](olympics/README.md). Select `run`, `change`, `pullup`, `chain` or `duel` for one. The sequences use precompiled joint plans and actuator PD feedback.

Run [basketball.sh](basketball.sh) from the repository root. Set `H4D_PYTHON`, `MJ_WASM` and an external output directory `SW_OUT`. See the [drill guide](drills/README.md) for versions and model hashes. In a checkout, `tasks/Olympics/basketball/court.py` derives the control model from the bundled scene and verifies its hash. The controller pack supplies `inputs/O01-B.xml` directly. Set `O01_MODEL` to select another identical copy.

```bash
bash tasks/Olympics/basketball/basketball.sh drive-coupled 42
bash tasks/Olympics/basketball/basketball.sh drive-control 7
bash tasks/Olympics/basketball/basketball.sh drive
bash tasks/Olympics/basketball/basketball.sh drive hold
bash tasks/Olympics/basketball/basketball.sh drive-feedback 7
bash tasks/Olympics/basketball/basketball.sh advance
bash tasks/Olympics/basketball/basketball.sh gather
bash tasks/Olympics/basketball/basketball.sh gather stable
bash tasks/Olympics/basketball/basketball.sh gather hold
bash tasks/Olympics/basketball/basketball.sh walk
bash tasks/Olympics/basketball/basketball.sh run
bash tasks/Olympics/basketball/basketball.sh crossover
bash tasks/Olympics/basketball/basketball.sh between
bash tasks/Olympics/basketball/basketball.sh shot
bash tasks/Olympics/basketball/basketball.sh shot direct
bash tasks/Olympics/basketball/basketball.sh shot cushioned
```

Each task starts from its own initial state. The common entry point `bash String_Agent/harness.sh humanoid` checks the model, executes the action and verifies its receipts. Find results in `$SW_OUT/O01/<action>`. Shot directories are `shot-scheduled`, `shot-direct` and `shot-cushioned`. Choose a fresh `SW_OUT` for repeat runs. Inspect the action bound in `task.json`, states in `trial/trajectory.npz` and numerical checks in `verification.json`. Shots use `evidence/check.json` for scoring. Drills use `score.json`.

## Moving jump shot

Start with `drive`. In `setup/trial`, a separate simulation moves the robot from rest to double support. The main run inherits the pose and velocities and shifts robot and ball together horizontally on the court. A single 8.90 s integration covers 12 steps and nine returns to the hand. The two-hand gather, hip and knee dip, jump, right-hand release, landing and net motion share one continuous state. The high-level plan is timed. See the [drive generator and scoring](drills/README.md#drive).

`drive hold` uses the same start and commands, repeating the final target 3,000 more times. The ball can still hit the floor and robot. See `post_bounce_hand_contacts` in `score.json` for rebound contacts after the shot. The extension checks standing balance over six additional seconds.

Inspect the right elbow at release. Command 3353 spans simulation time 6.706–6.708 s. Final fingertip contact ends at 6.7075 s.

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace \
  "$SW_OUT/O01/drive/trial" right_elbow_joint 3353
```

## Dribble feedback

`drive-feedback 7` first generates the nominal `drive` scene and plan. It shifts the initial ball center by approximately (+0.125, +0.397, +0.276) mm. During each of nine dribbles the controller reads four simulated ball poses at scheduled times, predicts contact with a separate dynamics model and changes seven right-arm targets within an allowed window. The other 64 axes, gather and jump shot keep the original plan. Every joint retains local position and velocity feedback. Each prediction takes seconds of host time while the simulation clock waits. The experiment is offline and has no hardware timing validation.

Feedback seed 7 passed cross-backend verification and 21 action checks. Trace the elbow correction and eight consecutive torques at 3.300 s below. See [calibration and controls](drills/README.md#response) for the local model.

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace \
  "$SW_OUT/O01/drive-feedback-7/trial" right_elbow_joint 1650
```

`drive-fixed 7` uses the same offset and observation windows with the original commands. This control exceeds the cross-backend error limit. Expect a nonzero exit and no valid task score. One example cannot estimate success rate.

None of 20 additional pairs passed full acceptance with the original net. See [extended trials and scoring](drills/README.md#extended-trials) for the scoring revisions. Compare `drive-net-feedback 5` and `drive-net-fixed 5` to inspect the sensitivity to initial net contact. Keep the separate output directories and failed checks.

## From a plan to torque

Code and offline fits generate the commands. These tasks use no pretrained control policy such as SONIC or Metaphor. The movement plan specifies foot placements, center-of-mass shifts, palm directions and contact times. Inverse kinematics, inverse dynamics and contact search produce 71 joint targets every 2 ms. Some fitted hand changes and shots have parameters at individual samples. The parameters are specific to the robot.

Each target lasts eight substeps. Every 0.25 ms the simulated actuator recomputes `clip(kp × (target − angle) − kd × angular_velocity, lower, upper)`. Torques, gravity, foot contact and ball contact determine the motion. The command interface excludes pelvis and ball trajectories. Sole loads support scoring and offline refinement.

After running the `advance-feedback` trial below, inspect a command from the root of the checkout or standalone package.

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace \
  "$SW_OUT/O01/advance-feedback/trial" right_shoulder_pitch_joint 2787
```

Command indices start at zero. At command 2787 (5.574 s), ball feedback changes planned right shoulder pitch from −5.029° to −3.844°. The previous command remains active until the update. With angle and angular velocity held constant at that instant, torque changes from +0.156 to −2.064 N·m. The report includes eight substeps from the independent backend and observation times for the correction. New humanoid tasks can supply sparse joint keyframes through the [shared compiler](../../../String_Agent/harness/humanoid/GUIDE.md).

## Two-hand gather and extended hold

Run `gather stable` for a change of pace, stop, last bounce, catch with both hands and wrist turn in one 8.21 s simulation. Output goes to `$SW_OUT/O01/gather-stable`. Inspect the left shoulder command, angle and torque at 7 s.

```bash
PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace \
  "$SW_OUT/O01/gather-stable/trial" left_shoulder_roll_joint 3500
```

`gather hold` keeps the final target after the wrist turn and integrates another 12 s. Inspect `extension` and `extension_checks` in `$SW_OUT/O01/gather-hold/score.json`. The same 71 limited actuators remain active. Without high-level ball feedback, success can depend on the initial state.

`gather` retains the original 7.41 s control. It passed the short catch check but lost the ball about 1.72 s after the target was held constant. See the [gather notes](drills/README.md#gather) for parameters, contact checks and test coverage.

## Landing cushion

`shot cushioned` compiles the scheduled shot from the static model and changes ten hip, knee and ankle targets at [eight times](drills/soft_shot.json). Edits cover simulation time 1.212–1.606 s, after release. Upper-body commands, PD gains, court and ball parameters stay fixed. Inspect the [generator and measurements](drills/soft_shot.py), `generation.json` and `evidence/landing.json`.

In the nominal simulation the ball center passes about 9.54 mm from the rim center. Both runs have identical ball traces. The combined normal load on both feet is measured from 1.21 to 1.85 s. After the first load above 80 N, time below 4 N measures how long support is nearly lost after contact.

| Variant | Instantaneous peak | Peak 20 ms moving average | Near-zero load after contact |
| --- | ---: | ---: | ---: |
| Scheduled | 5534 N | 1899 N | 61.25 ms |
| Cushioned | 2436 N | 880 N | 0 ms |

These contact loads describe a single simulated condition. Physical impact loads remain unverified.

## Joint and ball feedback

Each generator compiles joint targets using fits for the model. Actuators close the loop on joint angle and velocity. Walking, jogging, the baseline change of pace and shooting use timed high-level plans. The hand-change generators also read delayed simulated ball poses and correct the active arm in predefined windows. Standard runs replay each generated command and verify the observations, corrections and full state history.

The paired `O01.advance` experiment uses the same task and scoring with an initial ball-center offset of about 0.44 mm from nominal. Run feedback before the fixed control.

```bash
bash tasks/Olympics/basketball/basketball.sh advance-feedback
bash tasks/Olympics/basketball/basketball.sh advance-fixed
```

In the tested environment the fixed control lost the ball mid-drill and its scorer exited with code 1. Keep this failure for diagnosis. Both `policy-receipt.json` files should verify, with an empty `changed_axes` for the fixed control. The comparison applies to the recorded simulation conditions. The ball poses come from delayed simulator samples. Hardware sensing and wall-clock deadlines remain unverified for this feedback experiment.
