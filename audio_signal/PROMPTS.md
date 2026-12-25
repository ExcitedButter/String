# Audio-signal scenes: prompts and examples

Four scenes where sound, not vision, carries the answer. Each was built from a short request (quoted below as written) and
simulated with the FEM solver in `String_World_Solver/FEM` (`cs_run`). The sound is not part of the solver: each scene's
`*_sound.py` derives contact impulses from the saved positions and synthesises the audio.

Every scene folder has the generator and sound scripts, `configs/` (the exact solver configs of the shipped examples) and
`out/` (the examples: video, audio, labels).

## 1. Shake the box (`shakebox/`)

Prompt:

> 我想用 string_world_audio 测试这几个比较难的 audio 有关的 task … 可以，先从摇盒开始

Scene: a closed opaque box is shaken. `loose` holds three free steel parts; `fixed` holds the same parts glued down (equal
mass). The two opaque videos are the same frames; only the sound differs.

| File | What it is |
|---|---|
| `out/shake_loose_opaque.mp4`, `out/shake_fixed_opaque.mp4` | the test pair (identical video, different audio) |
| `out/shake_loose_cut.mp4`, `out/shake_fixed_cut.mp4` | front wall removed, to see inside |
| `out/shake_*_sound.json` | impact list and levels |

## 2. Basketball behind you (`basketball/`)

Prompt:

> 还有我需要打篮球的 就是打球的人在你后面 你需要根据声音判断这个球在你的那个方位 至少是binaural的

Scene: a ball is dribbled on the spot 3 m from a listener, at seven bearings from right (90°) through directly behind
(180°) to left (270°). Audio is binaural (rigid spherical head).

| File | What it is |
|---|---|
| `out/bb_az090.wav` … `out/bb_az270.wav` | the binaural clips, one per bearing |
| `out/bb_labels.json` | bearing, distance, interaural time and level difference per clip |
| `out/bb_az120_view.mp4`, `bb_az180_view.mp4`, `bb_az240_view.mp4` | view from above and behind the listener, to check the bearing |

## 3. Dropped object in the blind spot (`tabledrop/`)

Prompts (the scene was revised twice):

> 还有一个场景是 我在桌子上操作物体 物体掉落了 然后我可以根据声音知道我应该往哪个方向捡

> 这个好像看不出audio得作用 应该是我操作的时候 物体掉落了 但是掉到哪个方向是我的视野盲区

> 为什么全白色的 你可以拍一个侧面的视角让我verify这个东西掉到了哪里 正面视角是东西掉了然后发出声音

Scene: the gripper carries a rubber ball past the far edge of a table; the ball slips and disappears behind the table. Out
of view it lands on a ramp that sends it bouncing left, right, or back under the table. Three seeds per direction.

| File | What it is |
|---|---|
| `out/drop_*_front.mp4` | head-camera view with binaural audio; the nine videos are the same frames |
| `out/drop_*_verify.mp4` | raised view from behind the robot: where the ball really went |
| `out/drop_*.wav`, `out/labels.json` | binaural audio; every bounce's position, bearing and time |

## 4. Latest accident on a cluttered table (`clutter/`)

Prompt:

> 我觉得还有一种是桌面有很多物体 但是你需要知道最新的accident发生在哪个地方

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

> 我觉得你可以考虑给我的simultaor加上这个

`physaudio/physaudio.py` replaces the assumed mode values: finite-element modes of the object's mesh with the real
material's stiffness, Rayleigh damping per material, Hertz contact time from the simulated impact speed, floors, tables and
box walls as thin plates, and a shoebox room (image sources and ray tracing). Every scene's sound script takes `--phys` and
writes to `<scene>/out_phys/`; the videos there are the `out/` videos with the new audio (video stream copied). See
`physaudio/README.md` for how to run it and what is still assumed.

| File | What it is |
|---|---|
| `physaudio/physaudio.py` | the sound model |
| `physaudio/validate.py` | checks against closed-form results (sphere mode +0.7%, plate fundamental, room decay and level) |
| `physaudio/compare.py` | first version against the new audio: spectrum, measured arrival-time difference per impact |
| `<scene>/out_phys/` | the new audio, labels and videos |
| `make_ablations.sh`, `ablations.json` | muted, mono and left-right-swapped copies of the test clips, and the answer expected for each (`SRC=out_phys` for the new audio) |

Needs `pyroomacoustics` and `scikit-fem` (the scripts look for them in `string_world_audio/pydeps`).

## 6. The robot body (`robot/`, every scene's `out_robot/`)

Prompt:

> 我觉得需要给这些video task加上机器人本体 either whole body or 机械臂

Every scene is rendered again with the robot in it: two I2RT YAM arms with Sharpa Wave hands, the robot model in
`String_World_Solver/FEM/asset/robot/yam_sharpa`. `robot/robotviz.py` builds it with the solver's own loader and solves its
joints with the solver's IK (`tool/ik/yam_kin.py`) so that the palm follows the motion each scene already scripts (the carrier
block, the box pose, the hand pad). The renderers take `--robot`; `robot/render_all.sh` writes `<scene>/out_robot/` with the
`out_phys/` audio, and `robot/ik_report.txt` gives the worst palm tracking error per clip (at most 0.25 cm).

The robot is drawn, not simulated: it is not a collision body in the solver, so the objects move and sound exactly as before,
and the fingers do not hold anything by contact. Test clips that must be identical are still rendered once and shared.

## 7. The ball slips toward the robot (`selfdrop/`)

Prompt:

> 我觉得这个丢box有点故意了 你应该是机器人在做实验 不小心往自己这一测掉了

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

## 8. G1 body, Sharpa hands, dice, footsteps upstairs (`diceshake/`, `footsteps/`, `dicedrop/`, `diceclutter/`)

Prompt:

> I want to change the embodiedment for all audio segements in this page, use G1 作为本体 用sharpa的手 而且这应该用string world里面自己的sharpa手
> 应该握住整个物体 然后把object换成骰子 第二个场景有没有办法把听声辨位变成csgo的一个场景 比如说你在一楼 你听到楼上的脚步声

The four scenes of the demo page, made again. The older folders are kept unchanged.

**Robot.** A Unitree G1 (29 joints) with this repository's Sharpa Wave hands (`String_World_Solver/FEM/asset/robot/yam_sharpa`)
in place of its own hands: `robot/build_g1_sharpa.py` writes `robot/g1_sharpa/g1_sharpa.urdf` (sources and licences in the
README there). `robot/g1viz.py` poses it with the solver's IK (`tool/ik/yam_kin.py`, extended to the whole body: 7 arm joints
and the waist pitch). The hand wraps the object: the palm is laid on one face and each finger closes joint by joint until its
links touch the object, so all five fingers and the palm are on it (`G1.plan_grasp`); the hand then moves rigidly with the
object. The head camera is the G1's own d435 and the ears are at its head, both taken from the posed robot (`stance.json`).

| Scene | Folder | What changed | Clips |
|---|---|---|---|
| 1 Shake the box | `diceshake/` | three 16 mm dice loose in a 10 x 7 x 5 cm box, or the same mass fixed; the right hand holds the box round its end | `shake_{loose,fixed}_{opaque,cut}.mp4`; the two opaque videos are the same frames |
| 2 Footsteps upstairs | `footsteps/` | replaces the basketball: the robot stands on the ground floor; somebody walks eight steps on the timber floor above, to its left, to its right, or straight ahead | 3 paths x 3 seeds, `steps_DIR_sSEED_{front,verify}.mp4`; the front video is one still picture of the room |
| 3 The die slips toward the robot | `dicedrop/` | a 6 cm die held in the right hand is drawn back over the table's near edge and let go; it lands at the robot's feet, out of the picture, and tumbles left, right, or under the table | 3 directions x 3 seeds, `drop_DIR_sSEED_{front,verify}.mp4` |
| 4 Latest accident | `diceclutter/` | three 4 cm dice fall off perches at the table's left, right and far side while the right hand holds a fourth die over the tray; the narrow head-camera picture shows only the tray | 6 orders, `acc_ORDER_{front,verify}.mp4` |

Each folder has `gen_*.py` (scene), `run_set.sh` or `../sim.sh` (solver), a sound script (physically based: FEM modes of the
die, Hertz contact, plates, room), a renderer, and `make_clips.sh`, which writes `out/` (clips, wav, `labels.json`) and
`out_ablation/` (mute / mono / swap of the test clips). Paths are relative to the repository; Python is
`String_World_Solver/env/bin/python`.

`page_g1/` is the demo page for this set (`index.html` and the clips it shows, in the layout of the earlier page).

Footsteps: each footfall is a simulated boot (3 kg effective mass, landing at 0.7 m/s, heel first) on the solver's floor. The
force it puts on the floor drives a plate model of one bay of a 22 mm timber floor; the sound radiates from the ceiling point
under the foot into the ground-floor room (10 x 8 x 2.6 m, RT60 0.7 s) and to the two ears. Azimuths move from one side of the
robot to the other (left / right paths) or stay near the middle (ahead); elevation falls from about 40-60 to 20 degrees.

Results of this set (from `labels.json`): dice box 475 impacts loose, 0 fixed. Dice drop: the die is last in the head camera's
picture 0.26 s before its first landing in all nine runs; it ends at 233-259 degrees (left), 111-142 (right), 333-3 (under),
1.0-1.7 m away. Cluttered table: no falling die enters the narrow picture in any of the six orders and all three stay on the
table; ITD about -0.25 ms (left), +0.28 (right), +0.10 (far). Footsteps: ITD goes from +0.2..0.3 to -0.5 ms (left), -0.3 to +0.5 ms (right), stays within 0.1 ms (ahead).

Limits of this set, in addition to the ones below:

- The robot is still drawn, not simulated. The die leaves the hand because the solver releases it, not because fingers open;
  the drawn grip loosens at that time. In `dicedrop/` the sloping plane that sends the die sideways also passes under where
  the robot's feet are drawn; the board is drawn only in front of the toes.
- The Sharpa hands are fixed to the G1's wrists by a mount we chose (no published adapter). The fingers are checked against
  the object only, not against each other or the table.
- Footsteps: the walker upstairs is a drawing over simulated boots, and every footfall is the same boot dropped the same way,
  so the eight steps of a clip differ only by place. The floor is one plate with assumed size and damping; sound through
  the stairwell or walls is not modelled. With a spherical head and no pinna, "ahead" and "behind" above the robot differ
  only through the room's reflections, and elevation is not encoded at all.
- Cluttered table: the head-camera video is rendered once, cut at 3.3 s (the end of the narrow view) and shared by the six
  orders, with the sound cut at the same time; after 3.3 s the wide picture would show dice that may still be moving.
- Dice drop: the head-camera video is rendered once and shared by the nine runs. The run `drop_right_s0` was simulated with
  the table's apron panel missing from its mesh (the file was being rewritten when the solver read it); the die never comes
  within 4 cm of where the panel is, and the renders draw the table from the mesh file.
  The table is 0.8 m deep so that the far die cannot roll off its far edge (with 0.6 m it did in two of six runs).
- In eight of the nine dice-drop clips the die is still rolling when the clip ends (3.2 s).

## 9. Listen to the die, a gunfight, and the robot acting on what it heard (`diceroll/`, `gunfight/`, `footsteps/`)

Prompts:

> 我觉得这个掷骰子应该是通过你声音可以判断骰子的点数

> 我觉得那个csgo需要是知道脚步来自哪里 然后指导这个机器人去找她 然后还需要有个枪战的 根据声音判断枪声来自哪里

**Listen to the die (`diceroll/`).** A uniform die sounds the same on all six faces, so the number cannot be heard. Here the
die's faces carry caps of six materials (1 steel, 2 wood, 3 hard plastic, 4 soft plastic, 5 rubber, 6 foam). The robot shakes a
closed tin with the die in it, holds it still and gives it two short upward jolts; the die hops and lands flat on the face it
rests on. A cap sounds only in a flat landing (face normal within 12 degrees of the wall's): its Hertz contact time on the
steel wall sets how bright the tap is (0.04 ms for steel to 2.8 ms for foam at 0.3 m/s). The number shown is seven minus the
face that is down. `gen_roll.py`, `run_set.sh` (28 seeds were run to get all six numbers), `roll_sound.py` (also the reference
taps, `--refs`), `render_roll.py`, `make_clips.sh`. The six clips in `out/` show 1 to 6; in each, all 18 to 21 flat landings
after the first jolt are on the face that is down. Assumed: the caps change only the sound (the solver moves a uniform die),
the caps' dome radius (5 cm), the two cap materials added in `roll_sound.py`, the hand's damping of the tin, and a soft limiter
on the loudest hits.

**Gunfight (`gunfight/`).** In the footsteps room, shooters stand to the robot's sides and behind it, outside the head
camera's picture: five single shooters (three shots each) and two duels (`scene.py`). A shot is a Friedlander muzzle blast and a
spent case; the cases are simulated bodies (`gen_casings.py`, six cases in one run) whose floor landings ring assumed case
modes. `shot_sound.py`, `render_fight.py`, `make_clips.sh`. Bearings of the muzzles: 77 (right), 121, 180, 239, 283 (left)
degrees, 1.6 to 3.0 m away. Assumed: the blast is the same in every direction, no bullet, the case level (raised from about
100 dB to 30 dB below the blast) and its ring frequencies.

**The robot acts.** In the check views the robot now uses the answer: after the footsteps it turns and walks to the place under
the last footfall (`render_walk.py --act`, `G1.place`, `G1.gait` in `robot/g1viz.py`); after a gunfight it turns to face the
last shot. Both use the true place from the labels, not a model's estimate, and the walk is a drawn gait, not a simulated one.
Three crates of the room were moved out of the robot's way.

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
- The scripts use absolute paths from the machine they were written on (`/home/ubuntu/av_eval/string_world_audio/...`
  for outputs, `/home/ubuntu/String_World/...` for the solver). Change them before running elsewhere.
- Intermediate assets (meshes, keyframes) and solver logs are not included; the generator scripts recreate them.
