# Audio-signal scenes: prompts and examples

These scenes test decisions a robot can make by listening. The prompts below are English translations of the original requests.
The scenes use the FEM solver in `String_World/solvers/FEM` (`cs_run`). Each scene's `*_sound.py` derives contact impulses from saved
positions and synthesises audio after the solve.

Every scene folder has the generator and sound scripts, `configs/` (the exact solver configs of the shipped examples) and
`out/` (the examples: video, audio, labels).

## 1. Shake the box (`shakebox/`)

Prompt:

> I'd like to test a few challenging audio tasks with string_world_audio. Let's start by shaking a box.

Scene: a closed opaque box is shaken. `loose` holds three free steel parts; `fixed` holds the same parts glued down (equal
mass). The two opaque videos are the same frames; only the sound differs.

| File | What it is |
|---|---|
| `out/shake_loose_opaque.mp4`, `out/shake_fixed_opaque.mp4` | the test pair (identical video, different audio) |
| `out/shake_loose_cut.mp4`, `out/shake_fixed_cut.mp4` | front wall removed, to see inside |
| `out/shake_*_sound.json` | impact list and levels |

## 2. Basketball behind you (`basketball/`)

Prompt:

> Put someone dribbling a basketball behind me. I should be able to tell which direction the ball is in by listening. Use at least binaural audio.

Scene: a ball is dribbled on the spot 3 m from a listener, at seven bearings from right (90°) through directly behind
(180°) to left (270°). Audio is binaural (rigid spherical head).

| File | What it is |
|---|---|
| `out/bb_az090.wav` … `out/bb_az270.wav` | the binaural clips, one per bearing |
| `out/bb_labels.json` | bearing, distance, interaural time and level difference per clip |
| `out/bb_az120_view.mp4`, `bb_az180_view.mp4`, `bb_az240_view.mp4` | view from above and behind the listener, to check the bearing |

## 3. Dropped object in the blind spot (`tabledrop/`)

Prompts (the scene was revised twice):

> I'm handling something on a table and I drop it. I'd like to hear which way to reach to pick it up.

> It's hard to tell what audio contributes here. The object should fall into a blind spot while I work, so I can't see which way it went.

> Why is everything white? Give me a side view so I can check where the object landed. In the front view it drops out of sight and you hear it land.

Scene: the gripper carries a rubber ball past the far edge of a table; the ball slips and disappears behind the table. Out
of view it lands on a ramp that sends it bouncing left, right, or back under the table. Three seeds per direction.

| File | What it is |
|---|---|
| `out/drop_*_front.mp4` | head-camera view with binaural audio; the nine videos are the same frames |
| `out/drop_*_verify.mp4` | raised view from behind the robot: where the ball really went |
| `out/drop_*.wav`, `out/labels.json` | binaural audio; every bounce's position, bearing and time |

## 4. Latest accident on a cluttered table (`clutter/`)

Prompt:

> Put a lot of objects on the table and ask where the most recent accident happened.

Scene: a table full of boxes. Three identical blocks sit on tall boxes (left, right, far) and fall off one after another
while the head camera is on the tray at the centre. Before and after, the camera shows the whole table; the end state is
the same for every order. The file name gives the order: `acc_LFR` = left first, far second, right last.

| File | What it is |
|---|---|
| `out/acc_*_front.mp4` | head-camera view with binaural audio; the six videos are the same frames |
| `out/acc_*_verify.mp4` | whole table all the time, with the order and time printed |
| `out/acc_*.wav`, `out/labels.json` | binaural audio; order, times, bearings, `answer_latest` |

## 5. Physically based sound and a room (`physaudio/`)

Prompt (after reading how a published sound simulator builds its audio):

> Could you add this to my simulator?

`physaudio/physaudio.py` replaces the assumed mode values: finite-element modes of the object's mesh with the real
material's stiffness, Rayleigh damping per material, Hertz contact time from the simulated impact speed, floors, tables and
box walls as thin plates, and a shoebox room (image sources and ray tracing). Every scene's sound script takes `--phys` and
writes to `<scene>/out_phys/`; the videos there are the `out/` videos with the new audio (video stream copied). See
`physaudio/README.md` for how to run it and what is still assumed.

| File | What it is |
|---|---|
| `physaudio/physaudio.py` | the sound model |
| Archived physical validation | checks against closed-form results (sphere mode +0.7%, plate fundamental, room decay and level) |
| `physaudio/compare.py` | first version against the new audio: spectrum, measured arrival-time difference per impact |
| `<scene>/out_phys/` | the new audio, labels and videos |
| `make_ablations.sh`, `ablations.json` | muted, mono and left-right-swapped copies of the test clips, and the answer expected for each (`SRC=out_phys` for the new audio) |

Install `pyroomacoustics` and `scikit-fem` in the [acoustics environment](../../../String_World/sensors/audio/README.md#check-physics-and-cost).

## 6. The robot body (`robot/`, every scene's `out_robot/`)

Prompt:

> Include the robot in these videos, either its whole body or an arm.

Every scene is rendered again with the robot in it: two I2RT YAM arms with Sharpa Wave hands, the robot model in
`String_World/solvers/FEM/asset/robot/yam_sharpa`. `robot/robotviz.py` builds it with the solver's own loader and solves its
joints with the solver's IK (`tool/ik/yam_kin.py`) so that the palm follows the motion each scene already scripts (the carrier
block, the box pose, the hand pad). The renderers take `--robot`; `robot/render_all.sh` writes `<scene>/out_robot/` with the
`out_phys/` audio, and `robot/ik_report.txt` gives the worst palm tracking error per clip (at most 0.25 cm).

The robot is drawn, not simulated: it is not a collision body in the solver, so the objects move and sound exactly as before,
and the fingers do not hold anything by contact. Test clips that must be identical are still rendered once and shared.

## 7. The ball slips toward the robot (`selfdrop/`)

Prompt:

> The box drop looks deliberate. Have the robot working on an experiment when something accidentally falls towards it.

This replaces scene 3 on the demo page (`tabledrop/` is kept). The robot cups a ball from its far side and draws it back
toward itself at 0.5 m/s; the ball slips out of the hand (the hand does not open), clears the near edge of the table and drops
to the floor at the robot's feet, below the head camera's picture. A low sloping board there, never in view, sends it to the
robot's left, its right, or forward under the table. A 12 cm panel under the table's near edge keeps the floor under the table
hidden. Three seeds per direction; the nine head-camera videos are the same frames, and the ball is out of the picture from
before its first landing on in every run.

| File | What it is |
|---|---|
| `selfdrop/gen_drop.py`, `run_set.sh` | scene generator and solver runs |
| `selfdrop/drop_sound.py` | sound (`--phys` for the physically based model) and labels, including whether the ball is ever in view |
| `selfdrop/render_scene.py`, `render_set.sh`, `render_norobot.sh` | renders with and without the robot |
| `selfdrop/out_robot/` | with the robot and the physically based audio |
| `selfdrop/out_phys/`, `selfdrop/out/` | without the robot, with the physically based and the first version's audio |

## Limits

- Nobody has listened to these clips yet; the levels and timbres are unchecked by ear.
- In `out/`, mode frequencies, dampings and mix weights of the floor, table, box walls and objects are assumed values (only
  the basketball's cavity modes follow from its radius). `out_phys/` derives them; what it still assumes is listed in
  `physaudio/README.md`. Nobody has listened to either set.
- Binaural rendering uses a rigid spherical head without a pinna. In `out/` (no room) a source in front and its mirror
  image behind sound identical. In `out_phys/` they differ through the room's reflections only; whether a listener can use
  that is untested.
- Solver behaviour that shaped the scenes: a stiff body sliding on a triangle collider is braked even with friction off,
  and triangle colliders return almost no bounce, while analytic planes do. Hence the hold-then-release drops and the
  planar ramp in scene 3.
- Integrated scripts resolve paths from this checkout. Source `String_World/env.sh`
  from the repository root and set `SW_OUT` and any solver/environment overrides before running.
  Imported result records retain the original machine paths as provenance.
- Intermediate assets (meshes, keyframes) and solver logs are not included; the generator scripts recreate them.
