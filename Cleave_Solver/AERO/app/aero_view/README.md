# aero_view: the offline viewer of a run

`aero_view` (S3 §3.7, P14) shows a finished run of `aero_run` (or of `cs_run`). It draws the shell from `surface_<n>.bgeo`, the
air from `fluid<NNNN>.airdump` (a slice of speed, pressure or vorticity, or the dye as a point cloud), meshes moved by keyframes
(the robot arm of the teaser) and static primitives (the dryer, the pedestal, the floor). `--record DIR` writes one PNG per frame
and exits. `tool/aero_video.py` turns the PNGs into an H.264 MP4 and a frame strip. The viewer is polyscope (v2.3) behind
`CS_ENABLE_GUI`. It is host code only: it links `cs_host` (the scene description and builder, the mesh loaders with bgeo through
HouGeoIO, cnpy) and reads the dumps through `src/air/air_dump_reader.h`, which includes no Cirrus header. The air library is not
linked.

The code: `main.cpp` (the viewer: what is drawn at a frame, the panel, the recording loop), `options.{h,cpp}` (the command line
and the frame selection), `render.{h,cpp}` (the primitives' meshes, the cameras, the PNG), `run_data.{h,cpp}` (the run loader)
and `air_field.{h,cpp}` (a dump, its slice and its dye cloud).

## Build

```
cmake --preset win-release-gui-double                         # build/win-release-gui, CS_ENABLE_GUI=ON (inherits win-release-double)
cmake --build --preset win-release-gui-double --target aero_view -- -m:8
```

The first configure fetches polyscope and its dependencies (glfw, glad, glm, imgui, stb, ...). The default preset
`win-release-double` has `CS_ENABLE_GUI=OFF` and builds no viewer. `app/CMakeLists.txt`'s GUI block named duo's `cs_view` until
this task. Its source was never in this tree, so a GUI configure failed; the block now builds `aero_view` alone.

## Usage

```
aero_view <run_dir> [--record DIR] [--camera side|three_quarter|<file.json>] [--frames a:b[:step]]
          [--field speed|pressure|dye|vor] [--slice x=<v>|y=<v>|z=<v>] [--extra-mesh <obj>:<keys.npy>:<fps>]...
          [--cylinder cx,cy,cz,ax,ay,az,r,len]... [--box xmin,ymin,zmin,xmax,ymax,zmax]... [--plane x|y|z=<v>]...
          [--view-box xmin,ymin,zmin,xmax,ymax,zmax] [--follow plane] [--size WxH] [--range lo:hi] [--dye-min d]
```

| Option | Meaning |
| --- | --- |
| `<run_dir>` | A run's output directory: `resolved_config.json` and `surface_<n>.bgeo`, and for a coupled run `fluid<NNNN>.airdump` and the ledger CSV. |
| `--record DIR` | Writes `DIR/frame_<n>.png` (n the run's frame, 5 digits) for each selected frame and exits, without interaction (see Recording). Without it the window opens (see The window). |
| `--camera` | `side` (default) or `three_quarter` (see Cameras), or a JSON file. The file is read and checked with the other arguments, before the run is read and the window opens: a file that cannot be read or is neither of the two forms of Cameras exits with status 2 and the reason. |
| `--frames a:b[:step]` | The run's frames n with a ≤ n < b, n = a + k·step. `a` alone is that frame; `a:` and `:b` are open ends. Default: all. |
| `--field` | `speed` (default; m/s), `pressure` (Pa), `vor` (the dump's vorticity magnitude, 1/s): drawn on the slice. `dye`: the point cloud, or the slice when `--slice` is given. |
| `--slice` | The slice plane, normal to x, y or z. Default: the plane y = the dryer's y (the air's first cylinder solid with an outlet), else the first `--cylinder`'s, else the middle of the view box. |
| `--extra-mesh obj:keys:fps` | A mesh moved by keyframes: the triangles of `obj` and the positions from `keys` (`.npy`, `[keys, n, 3]`, float32 or float64, n the OBJ's point count), key k at t = k / fps. Repeatable. A path that does not exist as given is looked up below `asset/`. A drive letter (`E:\...`) is not taken for a separator. |
| `--cylinder` | A closed cylinder from c − a·len/2 to c + a·len/2 (the air's cylinder solid: its intake and outlet discs), radius r. Repeatable. |
| `--box` | An axis-aligned box. Repeatable. |
| `--plane x\|y\|z=<v>` | A plane. The first `z=` plane is polyscope's tiled ground plane at that height. The others are half-transparent quads over the view box. Repeatable. |
| `--view-box` | The box the camera presets frame instead of the air's domain (see Cameras). It also bounds the `--plane` quads and the panel's slice slider. The last one given counts. |
| `--follow plane` | The camera follows the shell (see Cameras): at each frame it moves by the displacement of the shell's centroid since the frame last shown, so that its orientation and its offset from the plane stay what the preset or the camera file gave at the first selected frame (a `--view-box` frames that frame). The shell is the bodies' surface triangles (the paper plane of the teaser), and its centroid the mean of their points: the colliders, the keyframed meshes and the primitives are not part of it. `plane` is the only value; without `--follow` the camera is fixed. A run whose surface has no body (an air-only run) is refused, and so is a run whose scene cannot be rebuilt from its `resolved_config.json` (the assets it names have moved): the plane could not be told from the colliders, and the whole surface would be the shell. |
| `--size WxH` | The window and the PNGs, 1920x1080 by default. |
| `--range lo:hi` | The colour map's range (and the opacity's scale). Default: fixed over the dumps of the selected frames, each read once before the first frame is drawn (the log prints the range): speed and vor from 0 to their largest value, the pressure ± its largest magnitude, over the dumps' INTERIOR cells; the dye 0 to 1. A video may still want a round range, e.g. `--range 0:12` for the teaser's 12 m/s jet. |
| `--dye-min d` | The dye cloud's cells: dye ≥ d, d > 0 (default 0.05). |

`--range` and `--dye-min` are additions to the ruled command line. So is `x=` for `--slice` and `--plane`, `--view-box` (S4 Task 6) and `--follow` (S5 Task 5).

## What is drawn

- **The shell.** `surface_<n>.bgeo` holds the scene's surface after frame n: the bodies' boundary triangles and the colliders'
  triangles, over one point numbering (`src/couple/coupled_run.cu`, `src/solver/run.cu`). It is read through
  `cs::load_tri_mesh` (HouGeoIO). The viewer rebuilds the scene from `resolved_config.json` on the host (`cs::parse_scene_desc`,
  `cs::build_scene`). Surface triangle i is the scene's `surf_tris[i]`, of body `surf_tri_body[i]`. The bodies' triangles are
  drawn as the shell (paper), the colliders' as `colliders` (dark grey). The teaser's hand is a collider, so it comes from the
  bgeo exactly where the run had it. When the scene cannot be rebuilt (a moved asset) or does not match the first bgeo, the whole
  surface is drawn as the shell, and the log says why.
- **The air.** The dump shown at frame n is the last one at or before n, held between dumps (`dump_stride` > 1). Only INTERIOR
  cells (type bits 0 to 3 = 2) are drawn. The solids' (NEUMANN) and the open sides' (DIRICHLET) cells are left out.
  - The slice: every leaf cell whose interval [lo, lo + dx) along the normal holds the plane's coordinate, as a quad of its own
    size (the leaf tiles of all levels cover the domain once, so the quads do not overlap). The colour map is white at 0 (`reds`
    for speed and vorticity, `coolwarm` for the pressure, `blues` for the dye). Each cell's opacity runs from 0.15 at 0 to 1 at
    the range's largest magnitude. The still air fades out, and what lies behind the plane stays visible.
  - speed: |u| with each component averaged over the cell's lower and upper face (u, v, w are stored on the lower faces). The
    upper face is the next cell's lower face, in the same tile or in the neighbouring leaf tile of the same level. Next to a leaf
    of another level, or at the domain's edge, the lower face alone is used.
  - pressure: p = −ρ·pc/h. `pc` is AIRDUMP2's per-cell pressure impulse of the commit (S2 §4.3 v0.4). h is the step that ended
    the dump's frame: the last ledger row whose midpoint t + h/2 is before the frame's time (the ledger's `t` is the step's
    start). ρ is the box scene's `rho`. `xc` (the flow map's gauge) is not shown. At frame 0 (no step yet), or without a ledger,
    h is unknown and pc (0 then) is drawn as 0. An AIRDUMP1 dump has no `pc`, and the pressure is not drawn.
  - dye: the leaf cells with dye ≥ `--dye-min`, as spheres at their centres of half their size. The colour is `blues` over 0 to 1,
    and the opacity runs from 0.2 at no dye to 1 from dye 0.5.
- **Keyframed meshes** (`--extra-mesh`): at the frame's time t, linear between the two keys around t, the last key held. This is
  the scene's own keyframe motion (`src/scene/scene.cpp`), so a collider driven by the same keys moves identically. The teaser's
  arm (`asset/aero/arm_right.obj` and `arm_right_kf.npy`, 50 keys/s, viewer only) goes here.
- **Primitives**: grey, static. The log prints the `--cylinder` and `--box` arguments that draw the box scene's solids. The
  viewer does not draw them by itself, nor the scene's contact planes: pass them, as the teaser's command lines below do.

**Time.** Frame n is at t = n·`simulation.dt` (`resolved_config.json`), the time of `surface_<n>.bgeo` and of
`fluid<n>.airdump` (both written after frame n). The frames shown are those with a surface, or those with a dump when the run wrote
no surface.

## Cameras

The view box is the `--view-box` when one is given. Otherwise it is the air's domain [0, nx] × [0, ny] × [0, nz] (a level-0
tile is 1 m) when the run has air, else everything drawn at the first and the last selected frames, with the keyframed meshes
over all their keys. The jet is the air's dryer, else the first `--cylinder`, else the view box's centre. Both presets look at
(the view box's x centre, the jet's y, the jet's z), or at the centre of a `--view-box` (a region of the scene, which need not
hold the jet's height in its middle), with z up and polyscope's 45° vertical field of view. Each takes the least distance at
which every framed corner lies inside the image with a 5 % margin.

| Preset | Camera |
| --- | --- |
| `side` | On the +y side, looking along −y; it frames the view box's x–z rectangle in the plane through the point it looks at (y = the jet's, or the `--view-box`'s centre). |
| `three_quarter` | Behind (−x), to the left (+y, left when looking toward +x) and above: looking along (cos 25° cos 40°, −cos 25° sin 40°, −sin 25°), toward +x and down; it frames the whole view box, all eight corners. A box around a diagonal path (the teaser's flight runs down and away from this camera) leaves its empty corners in the frame, so a smaller box can frame the path more closely (The teaser). |

With z up, a camera on the +y side looking along −y sees +x on the **left** of the image. The controller's definition of `side`
(the +y side, and +x to the right) cannot hold both ways; the preset keeps the +y side. For the teaser that side puts the hand
and the plane in front of the arm, whose base is at y = 0.55. For +x on the right, use a camera file on the −y side, e.g. for
the teaser's domain (the mirror of `side`'s eye (2, 3.852, 1)):

```json
{"position": [2.0, -1.852, 1.0], "target": [2.0, 1.0, 1.0]}
```

A camera file is either polyscope's view JSON (ctrl-c in the window copies it; the panel's "save camera" writes it to
`aero_view_camera.json` in the working directory: `viewMat`, `fov`, the clip ratios), or `{"position": [x, y, z], "target": [x, y,
z], "up": [0, 0, 1], "fov": 45}` (up and fov optional). The window size in polyscope's JSON is ignored (`--size` sets it). The view
is set directly, because polyscope's `setViewFromJson` resizes the window and waits for a window event.

**Following.** With `--follow plane` the camera of the first selected frame is the preset's (or the file's), and from then on it
moves: at each frame the view matrix is multiplied by the translation of the shell's centroid's displacement since the frame last
shown. Its rotation block is never touched, so a long follow does not drift in orientation, and the plane stays where the first
frame put it in the image while the rest of the scene moves past. A `--view-box` centred on the plane's first position puts it in
the middle of the image, at the distance the box asks for. The `side` camera keeps its distance to the plane, so when the plane
drifts toward +y the speed slice (y = the jet's) moves away from the camera with it. In the window, an orbit or a zoom made with
the mouse stays, and a frame shown twice (the field changed) moves nothing.

## Recording

`--record DIR` opens no visible window. The size is set before `polyscope::init` (polyscope's `setWindowSize` waits for a window
event, which a hidden window may never get), no `.polyscope.ini` is read or written, and anti-aliasing is 2× (`ssaaFactor`). The
window has no frame (S5 Task 5: `GLFW_DECORATED` false): Windows limits a window to the system's maximum tracking size (1940 × 1100
on a 1920 × 1080 display), and a window with a frame asked for a client area of 1920 × 1080, which is the framebuffer of the PNGs, got
1920 × 1061 (`CreateWindowEx`, tried directly), a window without one 1920 × 1080; the log warns when the framebuffer is not the size
asked for. Each frame is drawn without the panel through polyscope's
screenshot path (`screenshotToBuffer`) and written as an RGB PNG at zlib level 6 with polyscope's stb (`polyscope::screenshot`
writes uncompressed RGBA, 8 MB a frame at 1920 × 1080). The teaser's frames average 0.52 MB (the side view's speed slice) and
1.44 MB (the three-quarter view's dye). A frame takes about 0.1 s (the bgeo read, a dump read when it changes, the draw). The log
line of each frame names its surface, its dump (and whether held), h, and the field's cell count and range. Polyscope sizes its
tiled ground to what is drawn when the window opens, at the first selected frame: a recording of a subset of frames can tile the
floor differently from the full recording's same frames (everything above the floor matches), while within one recording the
floor does not change.

## The window

Without `--record`, the window shows a panel: the frame slider and play, the status line (frame, t, the dump, h, the field's
range), the field, the slice's normal and position, the dye threshold (`dye as points`), and "save camera". The structures
(`shell`, `colliders`, the keyframed meshes, `air slice`, `dye`, the primitives) can be toggled and restyled in polyscope's own
panel.

## tool/aero_video.py

```
uv run --project tool/plane python tool/aero_video.py FRAMES_DIR [-o OUT.mp4] [--fps 50] [--every K] [--size WxH]
                                                      [--strip N | --strip-frames n1,n2,...] [--strip-cols C] [--strip-out PATH]
                                                      [--no-video] [--crf 18] [--glob 'frame_*.png']
```

The tool encodes the PNGs (in the order of the number in their names) with libx264 (yuv420p, crf 18, +faststart), through the
ffmpeg binary that `imageio-ffmpeg` ships. It reads the file back with ffmpeg to report its frame count. `--fps` defaults to 50:
every 4th frame of a 200 fps run plays in real time. `--every K` takes every K-th PNG. `--size` scales the frames (even numbers,
which 4:2:0 H.264 needs). Without it, the first PNG's size is used, cropped to even numbers. The output defaults to FRAMES_DIR's
name with `.mp4`, beside the directory. `--strip N` also writes N frames evenly spaced over the selection (the first and the last
among them) side by side in one PNG (`<out>_strip.png`). `--strip-frames n1,n2,...` takes the strip's frames by their number
instead (the n of `frame_<n>.png`, in the order given, each among the selected PNGs), and `--strip-cols C` lays the strip out in
rows of C frames (the last row filled with white). `--no-video` writes the strip alone, each frame at `--size`. A PNG that cannot be read, a
failure of ffmpeg (writing, or reading the file back) or a missing package exits with status 1 and the reason (a refused
argument: status 2). `imageio`, `imageio-ffmpeg` and `pillow` are main dependencies of tool/plane's environment (`uv sync
--project tool/plane`, with `--group robot` to keep that group). Elsewhere, `pip install imageio imageio-ffmpeg pillow`.
`tool/plane/test_aero_video.py` tests the argument handling, the frame order and selection, the strip indices and the default
paths (none of which needs ffmpeg), the strip on tiny PNGs (evenly spaced, and by frame number in rows), a tiny MP4 round trip,
and the failures (an unreadable PNG, ffmpeg unable to write its file, imageio-ffmpeg missing). `tool/plane/test_aero_view_cli.py` runs the GUI build's `aero_view` (skipped
without it; `AERO_VIEW_EXE` names another binary) on arguments its parser refuses, `--view-box`, `--follow` and camera files among
them, which exit with status 2 before the run is read, and on accepted ones; and on two scratch run directories, one without a surface and one
whose `resolved_config.json` names a mesh that is not there (so the scene cannot be rebuilt), which `--follow plane` refuses (status 1, before any
window); the first, run without `--follow`, goes on to the next check (only `--follow` asks for a shell; the camera arithmetic needs a window and has
no automated test).

## The smoke (S3 Task 11, 2026-10-06)

Recorded from this worktree's GUI build (OpenGL 3.3, NVIDIA 596.21, RTX 4090 shared with two simulations). The outputs are in
`output/s3/task11/` (not committed). PowerShell, from the worktree's root, with `$v = "build\win-release-gui\Release\aero_view.exe"`:

```
# S3's coupled smoke run (sheet_in_box: a 10 cm sheet falling in still air; 3 frames, dumps every frame)
& $v E:\Github\aero_solver\.worktrees\s3-shell\output\aero\sheet_in_box --record output\s3\task11\sheet_in_box_side --frames 0:5
& $v E:\Github\aero_solver\.worktrees\s3-shell\output\aero\sheet_in_box --record output\s3\task11\sheet_in_box_three_quarter_pressure --camera three_quarter --field pressure --frames 0:5
# S4's shell-only throw (no air; 801 frames at dt 2.5 ms) with the teaser's arm, pedestal, dryer and floor
$x = @("--extra-mesh", "aero/arm_right.obj:aero/arm_right_kf.npy:50", "--box", "0.9,0.515,0.0625,1.1,0.585,0.4063", "--cylinder", "0.6,1.0,1.0,1,0,0,0.02,0.15", "--plane", "z=0.0625")
& $v output\s4\teaser_shell_only --record output\s3\task11\throw_side --frames 0:801:200 @x
& $v output\s4\teaser_shell_only --record output\s3\task11\throw_three_quarter --camera three_quarter --frames 0:801:200 @x
& $v output\s4\teaser_shell_only --record output\s3\task11\throw_side_every8 --frames 0:801:8 @x
# the MP4s (and a strip)
uv run --project tool/plane python tool/aero_video.py output/s3/task11/throw_side --strip 5    # likewise for the other four
```

| Recording | PNGs | What they show | MP4 (read back by ffmpeg) |
| --- | --- | --- | --- |
| `sheet_in_box_side` | 3 (frames 0 to 2: the run has 3; `--frames 0:5` asked for 5) | The speed slice y = 0.5 through the sheet, edge-on: 196 cells at frame 0 (the coarse initial grid, 0 m/s), 3,088 cells at frames 1 and 2, up to 0.057 and 0.111 m/s at the sheet's edges | 3 frames, 0.06 s |
| `sheet_in_box_three_quarter_pressure` | 3 | The pressure on y = 0.5: ±0.23 Pa (frame 1) and ±0.25 Pa (frame 2), high below the falling sheet and low above it. h = 2.55e-5 s at both frames, the ledger's steps 102 and 205, which end exactly at 5 and 10 ms. Frame 0: h unknown, 0 | 3 frames, 0.06 s |
| `throw_side` | 5 (frames 0, 200, 400, 600, 800) | The reach, the hold, the plane just released above the hand, the plane landed and slid on the floor. The hand comes from the bgeo (4,526 collider triangles of 10,244), the arm from its keys (it meets the hand at the wrist in every frame), the pedestal, the dryer, the tiled floor | 5 frames, 0.10 s |
| `throw_three_quarter` | 5 | The same from behind, above and to the left | 5 frames, 0.10 s |
| `throw_side_every8` | 101 (every 8th frame, 10.1 s to record) | The whole throw. Through the thrust and the release (t = 0.88 to 1.04 s) the arm's interpolated keys stay on the hand of the bgeo | 101 frames, 2.02 s (real time at 50 fps) |

Every MP4 decodes as H.264 1920 × 1080 at 50 fps with all its frames: each was decoded with ffmpeg (`imageio_ffmpeg.read_frames`)
and compared frame by frame with its PNGs, at 46 to 74 dB PSNR. The dye and a jet were checked on S2's dryer dumps
(`output/s2/task8/dryer_100_frames`, an air-only run, through a scratch run directory with a hand-written `resolved_config.json`).
The speed slice shows the jet out of the outlet and the intake's inflow at the back. The dye cloud (10,615 cells ≥ 0.05 at
0.5 s) sits in front of the outlet, best seen with a close camera file.

## The teaser (S4 Task 6)

The coupled teaser (`app/config/aero/teaser.json`, round 3 of [doc/aero-s4-teaser.md](../../doc/aero-s4-teaser.md) §3.4), run with
`--output s4/teaser_r3` (the repository README's regeneration sequence; the scene's own `output_dir` is `s4/teaser`), writes
`output/s4/teaser_r3/`: 400 frames of 5 ms, dumps every 4 frames, the hand a collider (so it comes from the bgeo). The arm is
drawn from its keys, the pedestal from `hand_meta.json`'s `pedestal`, the dryer from the box scene's cylinder and the floor at
the air's floor. Every 4th frame (the dump frames) at 50 fps is real time. The video of the write-up's §4, in Git Bash from the
worktree's root:

```
V=build/win-release-gui/Release/aero_view.exe
T="--frames 0:401:4 --extra-mesh aero/arm_right.obj:aero/arm_right_kf.npy:50 --box 0.9,0.515,0.0625,1.1,0.585,0.4063 --cylinder 0.6,1.0,1.0,1,0,0,0.02,0.15 --plane z=0.0625"
$V output/s4/teaser_r3 --record output/s4/video/side --camera side --field speed --range 0:12 --view-box 0.45,0.6,0.05,2.15,1.4,1.15 $T
$V output/s4/teaser_r3 --record output/s4/video/three_quarter --camera three_quarter --field dye --range 0:0.3 --view-box 0.8,0.65,0.31,1.72,0.97,0.81 $T
A="uv run --project tool/plane python tool/aero_video.py"
$A output/s4/video/side -o output/demo/teaser_side.mp4
$A output/s4/video/three_quarter -o output/demo/teaser_3q.mp4
$A output/s4/video/side -o output/demo/teaser_side_slow2x.mp4 --fps 25
$A output/s4/video/side --no-video --strip-frames 40,120,172,192,208,232,260,292 --strip-cols 4 --size 960x540 --strip-out doc/media/teaser_frames.png
```

- **The view boxes.** The whole 4 × 2 × 2 m domain leaves the plane 100 to 200 px wide. The side's box is the flight in x and
  z, centred on the jet's plane y = 1.0. The three-quarter's box is the flight's core: that preset frames all eight corners of
  its box, and a box around the whole flight leaves the floor below the dryer and the air above the landing in the frame (the
  camera 2.52 m from its target, the level plane's longest side 146 to 172 px; with this box 1.37 m and 294 to 408 px). Each is
  the smallest box at which the plane over the run, the hand, the arm, the dryer and the pedestal stay at least 60 px inside the
  image (`output/s4/video/framing.py` and its `framing.log`, kept beside the frames, not committed; the write-up's §4).
- **The side.** The +y side keeps the arm behind the hand and the plane; the −y camera file (Cameras) puts +x on the right but
  the arm in front of them.
- **The fields.** The speed slice is the default y = 1.0, the jet's plane, which holds the plane until it rolls (about 1.15 s);
  then the plane drifts to −y and is seen through the slice. The slice did not flicker against the keel. The dye's
  `--range 0:0.3`: the plume past the outlet is mostly below 0.3, which 0 to 1 draws almost white. In the dumps after the jet's
  start-up the dye ≥ 0.05 ends 0.22 to 0.28 m past the outlet while the jet runs on (10.4 m/s at x = 1.0 m on its axis at frame
  192), so the speed slice, not the dye, shows the jet (the write-up's §4).

## The glide round (S5 Task 5)

The third staged run (`app/config/aero/teaser_glide3.json`, `output/s5/t4c/glide3`: 480 frames of 5 ms, a dump every 4 frames) drawn for the write-up's §6.7 in
`doc/aero-s4-teaser.md`: the stage's arguments are those of `gen_teaser_scene.py --glide3 --check` (both arms from their keys, the table's four legs and the floor; the
hands, the dryer's mesh, the table's top and the block come from the run's colliders). In Git Bash from the worktree's root:

```
V=build/win-release-gui/Release/aero_view.exe
R=output/s5/t4c/glide3
S="--extra-mesh aero/arm_right_glide3.obj:aero/arm_right_glide3_kf.npy:50 --extra-mesh aero/arm_left.obj:aero/arm_left_kf.npy:50 --box 0.33,0.33,0.0625,0.37,0.37,0.3863 --box 0.33,1.63,0.0625,0.37,1.67,0.3863 --box 1.63,0.33,0.0625,1.67,0.37,0.3863 --box 1.63,1.63,0.0625,1.67,1.67,0.3863 --plane z=0.0625"
mkdir -p output/s5/video output/demo
echo '{"position": [1.0, 2.756, 1.437], "target": [1.0, 1.5, 1.1], "up": [0, 0, 1], "fov": 45}' > output/s5/video/follow_camera.json
$V $R --record output/s5/video/side_wide --frames 0:481:4 --camera side --field speed --range 0:12 --view-box 0.1,0.5,0.05,6.5,2.5,1.45 $S
$V $R --record output/s5/video/side_follow --frames 0:481:4 --camera output/s5/video/follow_camera.json --follow plane --field speed --range 0:12 $S
$V $R --record output/s5/video/three_quarter --frames 0:481:4 --camera three_quarter --field dye --range 0:0.3 --view-box 0.55,0.95,0.85,2.9,1.7,1.35 $S
A="uv run --project tool/plane python tool/aero_video.py"
$A output/s5/video/side_wide -o output/demo/glide_side_wide_slow2x.mp4 --fps 25
$A output/s5/video/side_follow -o output/demo/glide_side_follow.mp4
$A output/s5/video/three_quarter -o output/demo/glide_3q.mp4
$A output/s5/video/side_follow --no-video --strip-frames 40,120,172,212,252,332,412,472 --strip-cols 4 --size 960x540 --strip-out doc/media/glide_frames.png
```

- **The wide view's box** is wider than the flight: the plane flies toward the camera (y 1.5 to 2.35 m), and the `side` preset frames the box's x–z rectangle in the plane
  through its centre, so a box that ends at the landing's x puts the landing outside the picture (the write-up's §6.7 has the numbers).
- **The following camera is a camera file.** `--follow` keeps the camera's offset from the plane, and the plane falls 1.2 m: a camera level with it ends at the floor's
  height, or below it (polyscope's tiled ground is not drawn from below). The file here puts the camera 1.3 m from the point (1.0, 1.5, 1.1) m, 15° above the horizontal, looking
  along −y: the position is the target plus 1.3 (0, cos 15°, sin 15°). The plane's centroid at the first frame, (0.843, 1.500, 1.066) m, is then at pixel (1117, 572) and stays there.
- **The three-quarter box** is the release region, as the preset frames all eight corners of its box: the plane stays in the picture to the touchdown, small (68 to 192 px wide).
