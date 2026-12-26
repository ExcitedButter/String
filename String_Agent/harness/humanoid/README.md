# Humanoid control

Use this package for free-base models with named, position-controlled joints.
The default [rig](../config/unitree_g1_w02.json) describes the Unitree G1
and two Sharpa W02 hands. The same interface can bind other declared rigs.

## Basketball

Run a small contact analysis from the repository root.

```sh
bash String_Agent/harness.sh cases basketball
bash String_Agent/harness.sh query contact_timing String_Agent/harness/examples/basketball.json
```

The example follows a right-hand impact, a floor bounce and a left-hand catch.
[Contact timing](contact_timing.py) adds loads from all pads in the same
group at each solver tick, splits separate impacts and integrates normal
impulse. The [dribble scorer](../../../tasks/Olympics/basketball/drills/score.py) decides
which bodies belong to each group and which impulses count.

For a missed catch, check these relationships before retuning the drive.

1. Line up the floor impact, takeoff, receiving palm and support foot on the
   **solver clock**. A display replay can repeat an earlier interval.
2. Compare the commanded joint position, measured position, velocity and
   actuator limits around the missed event. An early hand and a saturated
   shoulder require different edits.
3. Check torso drift, foot loading and ball motion together. Compare fixed
   commands with delayed feedback under the same initial displacement.
4. For shots, check last hand contact, free flight and rim passage separately.
   Keep the original approach and compare the changed release on a fresh run.

[Basketball](../../../tasks/Olympics/basketball/README.md) contains the scene and
recordings. [Drills](../../../tasks/Olympics/basketball/drills/README.md),
[shots](../../../tasks/Olympics/basketball/shot/README.md) and
[one-on-one play](../../../tasks/Olympics/basketball/olympics/README.md) share this package.

## Reuse the controller

| Stage | Entry |
| --- | --- |
| Prepare a draft and freeze inputs | [authoring](authoring/) |
| Compile keys, inspect joints and bind the scene | [actions](actions/), [model.py](model.py), [program.py](program.py) |
| Plan commands and support corrections | [planning.py](planning.py) |
| Run a finite trial and verify its inputs and outputs | [job.py](job.py), [execute.py](execute.py) |
| Compare hand and whole-body feedback | [feedback](feedback/) |

See the [humanoid guide](GUIDE.md) for dependencies, the joint
clock and the two backend checks. A numerical match still needs a separate
task score.
