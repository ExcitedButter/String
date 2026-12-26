# O01 Basketball Olympics

[Basketball controls](../CONTROLS.md) · [Humanoid interface](../../../../String_Agent/harness/humanoid/GUIDE.md) · [Joint inputs and model](../drills/README.md)

The suite has three individual drills, a continuous attack and a one-on-one sequence. One drill combines the crossover and between-the-legs change and scores them separately. Code and offline fits generate the motion from a static G1 EDU model without a pretrained policy. Results apply to the tested simulation conditions.

| ID | Action | Duration | Advance | Steps | Complete bounces |
| --- | --- | ---: | ---: | ---: | ---: |
| [O01.olympics.run](#run) | Jog and dribble | 3.86 s | 1.705 m | 9 | 7 |
| [O01.olympics.change](#change) | Moving right-to-left crossover and left-to-right between the legs | 3.28 s | 1.535 m | 7 | 6 |
| [O01.olympics.pullup](#pullup) | Slow down, gather and shoot in the air | 5.56 s | 0.885 m | 6 | 4 |
| [O01.olympics.chain](#chain) | All four actions in sequence | 9.52 s | 2.773 m | 14 | 12 |
| [O01.olympics.duel](#duel) | Get past defender 37 and take a pull-up | 9.52 s | 2.773 m | 14 | 12 |

## Run and verify

Use the checkout or source pack root. The reference environment uses Python 3.11, NumPy 2.4.6, SciPy 1.17.1, PyYAML, MuJoCo 3.7.0, Node.js 18.19.1, `@mujoco/mujoco` 3.7.0 and single-threaded BLAS. The solver defaults to `String_World` in this tree. Set `SW_SOLVER` to override it. Use absolute paths for `H4D_PYTHON` (interpreter), `MJ_WASM` (JavaScript package directory), `SW_OUT` (fresh external output directory) and optionally `O01_MODEL` (O01-B.xml before adding an initial state). The source pack supplies `inputs/O01-B.xml` by default. A checkout derives the same file from the bundled scene. Set `O01_MODEL` only to override this choice.

The model SHA-256 is `c53dc65e16f6013a1f25ec2039a496724e8e1da1fc542185c7cf7a1d2cbeaf5f`. This variant has B wrist adapters and two Sharpa W02 hands. Check actuators, joint order and contact parameters again when calibrating another robot. The launcher refuses to overwrite an existing run.

```bash
bash tasks/Olympics/basketball/olympics.sh all
suite="$SW_OUT/O01/olympics/all"
bash tasks/Olympics/basketball/olympics.sh verify "$suite"
bash tasks/Olympics/basketball/olympics.sh verify "$suite" --replay-court "$SW_OUT/paired-check"
bash String_Agent/harness.sh humanoid trace "$suite/chain/trial" right_shoulder_pitch_joint 1635
bash String_Agent/harness.sh humanoid trace "$suite/duel/guard/trial" left_shoulder_pitch_joint 3659
"$H4D_PYTHON" -B tasks/Olympics/basketball/olympics/test_olympics.py
```

Alternatively, run `bash tasks/Olympics/basketball/basketball.sh olympics all`. Replace `all` with any short name below for a single task. Results go to `$SW_OUT/O01/olympics/<name>/<name>`. Verify from the parent directory. The task manifest binds input identities and paths. Regenerate from source after moving the code or run directory.

## Controls and records

[play.py](play.py) starts from the model without its initial state. It combines the [G1 drive and shot compiler](../drills/drive.py), [movement and contact plan](olympic_motion.py) and [fitted parameters](olympic_design.json). Each robot receives 71 joint angles in radians every 2 ms. The same clock drives 12 leg joints, three waist joints, 14 arm joints and 21 joints per hand. Actuators update limited PD torques from joint positions and velocities every 0.25 ms, eight steps per command.

Step timing and a center-of-pressure preview generate references for the pelvis, knees, waist, shoulders, elbows and palms. Inverse kinematics solves angles and inverse dynamics estimates torques. Contact simulation informs offline corrections, some as fine as one sample. After initialization the solver advances the ball, pelvis and net without per-frame pose edits, adhesion or video pose targets. All five sequences use timed plans with feedback at the joint PD level. The earlier `drive-coupled` experiment also uses ball observations. The defender follows a fixed plan.

The [humanoid module](../../../../String_Agent/harness/humanoid) manages inputs, named joints, execution and numerical verification. The task code owns basketball motion and scoring. Each run produces `scene.xml` with one home state, `actions.npz`, `generation.json`, `task.json`, `execution.json` and `verification.json`. In `trial/`, `trajectory.npz` stores poses, velocities, commands and command-boundary torques at 500 Hz. `support.npz` records feet, joints and torques at 4 kHz. `contacts.json` records collisions. `score.json` covers movement, ball path, flight, ankle mechanism and checks. `suite.json` summarizes the selected tasks.

[olympic_checks.py](olympic_checks.py) scores independently verified trajectories. A complete bounce goes from hand to floor to hand, with 0.20–0.70 s between successive bounces. Checks cover foot support relative to dribble times, joint motion, contact outside the hands, airborne speed and spin, trunk orientation, support drift, speed limits, ankle linkage workspace and estimated motor torque. The ankle results are numerical estimates for a fitted mechanism. The study provides no physical load or joint safety certification. Recheck after changes to compiler environment, initial state, ball pressure or motion parameters.

<a id="run"></a>
## O01.olympics.run

Run `bash tasks/Olympics/basketball/olympics.sh run`. The generator compiles jogging and a right-hand dribble from [run.json](../drills/run.json) using this route’s start state. Require at least nine alternating steps, over 1.60 m of advance, at least five intervals with both feet airborne for over 25 ms, seven returns and deceleration. The simulated jog has limited speed and flight height.

<a id="change"></a>
## O01.olympics.change

Run `bash tasks/Olympics/basketball/olympics.sh change`. Integrate and verify 730 approach commands from rest. Use the resulting positions and velocities as frame zero. Follow with six bounces and at least seven steps. Complete a right-to-left crossover, then a left-to-right change between the legs. Each window needs more than 0.15 m of advance. Check the ball relative to the ankle line, crossing height, receiving impulse and leg clearance with [score_exchange.py](../drills/score_exchange.py). Add 1.46 s to the drill clock to find the corresponding time in the chain.

<a id="pullup"></a>
## O01.olympics.pullup

Run `bash tasks/Olympics/basketball/olympics.sh pullup`. Start from the verified dynamic state after 1,980 approach commands from rest. Continue for four bounces and at least five steps. Forward pelvis speed must exceed 0.30 m/s at 0.59 s before the gather and fall below 0.12 m/s in absolute value at the gather. The two hands start taking load less than 25 ms apart and share it for over 70% of the lift. Both feet must be clear at release, with over 100 ms in flight and over 20 mm peak sole clearance. The descending ball center must pass within 50 mm of the rim center without rim or board contact. The robot must stabilize after landing. Add 3.96 s to the drill clock for the corresponding chain time.

<a id="chain"></a>
## O01.olympics.chain

Run `bash tasks/Olympics/basketball/olympics.sh chain`. From one initial state, 4,760 commands span 38,080 continuous physics steps. The checks require at least 14 alternating steps, over 2.55 m of progress, at least three running flight intervals longer than 25 ms, 12 bounces, both changes of hand, a stop, takeoff, airborne release, passage through the net and balance. The crossover and between-the-legs windows advance about 244 mm and 239 mm. Ball center height at the ankle plane is about 303 mm for the latter. The 500 Hz samples show a minimum leg clearance near 6.1 mm. The 4 kHz contacts record no leg–ball impact.

<a id="duel"></a>
## O01.olympics.duel

Run `bash tasks/Olympics/basketball/olympics.sh duel`. Offense uses the chain commands. [defense_motion.py](defense_motion.py) generates the retreat, wrong-way slide, turn and reach of an original humanoid defender, number 37. Offense and defense each run through the humanoid WASM backend and independent native verification. The defense run is `guard/trial` with ID `O01.olympics.duel.guard`.

[match_court.py](match_court.py) also integrates both floating robots, one ball and 36 flexible net segments in one native MuJoCo scene. It copies joints, actuators, colliders and all 14 fixed tendon constraints, enables robot–robot and ball–defender collisions and integrates the 142-column control array. This joint scene runs on the native backend only. Verification compares its states against the two individual runs. No body contact is expected in this design.

[guard_checks.py](guard_checks.py) checks the retreat, alternating foot placement, slide, drive, turn and raised-hand timing. The defender must remain in range at closest approach and release. Every 0.25 ms step checks collision and clearance. Distances are capped at 250 mm. Degenerate convex queries use a conservative lower bound from bounding volumes. Inspect `match.json`, `guard/score.json` and the `paired/` scene, trajectory and report files. Acceptance requires no collision, a minimum gap over 35 mm and a second basket check using the actual ball state in the paired scene. The defender is choreographed. This experiment does not evaluate autonomous competition or tactical generalization.

## Technique references

- [Crossover into a pull-up](https://www.nba.com/watch/video/allen-iverson-crossover-and-pull-up-jumper-vs-bulls-in-1997) and [between-the-legs dribble](https://www.nba.com/watch/video/2017/10/11/0011700060-bos-cha-play-3)
- Jr. NBA [moving changes of hand](https://jr.nba.com/basketball-practice-plans/rookie/page/10/) and [jump footwork](https://jr.nba.com/basketball-practice-plans/mvp/page/7/)

These links informed general technique and footwork. The package contains no player footage, face data or human motion-capture trajectories.
