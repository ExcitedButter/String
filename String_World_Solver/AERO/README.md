# aero_solver

Very light thin shells, such as paper, two-way coupled to incompressible air.

- The shell is solved by a GPU augmented-Lagrangian contact solver with friction and
  CCD-certified steps ([Z25], inherited from contact_solver).
- The air lives on a GPU adaptive octree (Cirrus [W25]).
- The two are coupled by a strongly coupled consensus-ADMM step that keeps contact inside the
  shell solve.
- Teaser: a robot arm releases a folded paper plane into a hair dryer's jet.

## Layout

```
src/{core,libculbvh,ccd,geometry,scene,gpu,fem,contact,linsys,solver,io}   contact solver (C++20, CUDA)
src/cirrus/                                                               Cirrus @ 4f5331e plus the deltas in IMPORT.md
src/air/                                                                  the air library: Cirrus as a C++17 CMake target, AIRDUMP1 frame dump
app/air_run/  app/config/air/                                             air runner and its scenes
app/aero_run/  app/config/aero/                                           coupled runner (cs_run dispatches to it for a scene with "air") and its scenes
tool/air_*.py                                                             dump reader, dump comparison, cost table
tool/gen_aero_scenes.py  tool/aero_v4.py  tool/aero_v6.py                 S3's coupled scenes (V4–V6; V5's and V6's meshes in asset/aero/s3/) and V4's, V5's and V6's runs and tables
tool/aero_v7.py  tool/plane/test_aero_v7.py                               V7's timed runs on the idle GPU (the exclusivity protocol), the cost tables, the ledger over all of S3's runs, and its tests
test/test_air_*                                                           air tests (C++17, link `air` only)
src/couple/                                                               the coupled step (S3): the driver (wall operators, beta rules, sweep loop, the redo, ledger), the mock air, the facade's adapter FacadeAir, the coupled runner
test/test_couple_*                                                        coupled-step tests (C++20, link `aero_couple`; the mock air, and the real air in test_couple_facade_smoke and test_couple_redo's last case)
app/aero_view/  tool/aero_video.py                                        the offline polyscope viewer of a run with PNG recording, and PNGs to an MP4 (S3 P14; app/aero_view/README.md)
tool/plane/  tool/robot/  asset/aero/                                     S4: the paper plane, the IK throw and the hand bake (uv: tool/plane/pyproject.toml), their assets; S5 Task 1: the left arm holding the dryer, the downloaded dryer mesh, the table (asset/aero/README.md)
app/config/aero/teaser*.json  doc/media/                                  S4: the teaser's scenes; its video and frame strip; S5: the glide scenes (teaser_glide*.json), their videos and strip
app/ test/ asset/ tool/ doc/ cmake/ ext/                                  as in contact_solver
```

The viewer of a run, `app/aero_view` (S3 P14), is built with `CS_ENABLE_GUI` (see Build).

## Build

The Windows preset `win-release-double` is the tested one: Windows 11, RTX 4090. Until 2026-10-21 it was built with VS 2022 17.11,
CUDA 12.6 and CMake 3.30 (a Ryzen 9 9950X3D); since the machine change of 2026-10-22 ([MIGRATION.md](MIGRATION.md)) with
**Visual Studio 2026** (18.10; the presets' generator is `Visual Studio 18 2026`), **CUDA 13.4** (nvcc 13.4.92, CCCL 3.4) and the
CMake 4.3 that VS bundles, on an i7-12700F. What CUDA 13 needed, all build or dependency changes with no effect on the arithmetic:
MSVC's conforming preprocessor (`/Zc:preprocessor`, which CCCL 3 requires) for every host compile; CUPTI from its CUDA 13 location
(`extras/CUPTI/lib/x64`, `app/CMakeLists.txt`); fmt 10.2.1's one `char32_t` literal that nvcc 13 rejects, patched into an array at
FetchContent's patch step (`ext/patch_fmt.cmake`); cuda-api-wrappers removed (its namespace `cuda::event` collides with libcu++'s
class; the tree used only its device span: `src/core/device_span.cuh`); `thrust::identity` replaced and `thrust/tuple.h` included
explicitly (CCCL 3 dropped the one and the transitive include of the other); the CUDA 13 signatures of three graph calls in
`src/air/air_graph.cu`. `cmake` is not on PATH on that machine: the bundled one is
`C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe`.

```
cmake --preset win-release-double
cmake --build --preset win-release-double -- -m:8
ctest --test-dir build/win-release-double -C Release --output-on-failure -j 1
```

- The first configure fetches the dependencies with FetchContent (Eigen, nlohmann_json, fmt 10.2.1,
  spdlog, cuda-api-wrappers, zlib), so it needs network. The tree uses one fmt, which spdlog shares.
- `-j 1`: the GPU tests run one at a time.
- The Windows presets set `VCPkgLocalAppDataDisabled=1` for the configure and the build, which
  keeps a user-wide vcpkg MSBuild integration (`vcpkg integrate install`) out of this tree. On this
  machine that integration added vcpkg's libraries (`installed/x64-windows/lib/*.lib`) to every link
  line and, after most targets, printed `'pwsh.exe' is not recognized as an internal or external
  command` from its step that copies DLLs next to each executable. A build from Visual Studio, or
  with `cmake --build` without the preset, does not set the variable and gets both back (harmless:
  the build completes with exit code 0).
- Our targets (contact_solver, the runners, the tests) compile with `/utf-8` on MSVC, since their
  sources are UTF-8 and the system code page here is 936; the air library does not, because a
  Cirrus header has GBK-encoded comments.
- `test_scene_build` builds every config of `app/config/` whose meshes and keyframe files are on
  disk, and skips the others with their names printed. Six keyframe files are git-ignored, so a
  fresh checkout skips `paper_ramen`, `twisting_cloth_easy` and `twisting_cloth_hard`;
  `python tool/gen_twisting_cloth.py` and `python tool/gen_paper_scenes.py ramen` (the latter needs
  numpy) generate them.
- The coupled runner: `aero_run <scene.json> [--frames N] [--output DIR] [--tets] [--quiet] [--stop-speed V] [--check] [--profile s7|legacy]
  [--set section.key=value ...] [--api-counts]`, or `cs_run`
  on a scene with an `air` section (`doc/al-ipc-implementation-spec.md` §5.8–§5.9: the `coupling` and `air` keys); its outputs are
  listed in `src/couple/coupled_run.h`. `--stop-speed V` ends the run (exit 4) after a step whose sheet has a vertex faster than V m/s,
  and a sheet state that is not finite ends it whatever V is; `--check` builds the scene and the air and counts the walls of the first
  step, without stepping or writing. `app/config/aero/sheet_in_box.json` is the smoke scene.
- S7's instruments are built with the apps: `aero_canary` is the GPU canary of the measurement protocol (the host's launch round trip, the PCG
  iteration and the air step; `aero_run --canary` prints the same JSON), which `tool/aero_s7.py` runs before and after every timed run. `aero_run
  --api-counts` counts a step's CUDA API calls through CUPTI, whose DLL the app's CMake copies next to the executable, since the toolkit's
  `extras/CUPTI/lib/x64` is not on the path.
- The viewer `aero_view` (polyscope, fetched at configure): `cmake --preset win-release-gui-double` (build directory
  `build/win-release-gui`, `CS_ENABLE_GUI=ON`), then `cmake --build --preset win-release-gui-double --target aero_view -- -m:8`;
  `tool/aero_video.py` makes an MP4 of its recorded PNGs ([app/aero_view/README.md](app/aero_view/README.md)).
- The air runner alone: `cmake --build --preset win-release-double --target air_run`
  ([src/air/README.md](src/air/README.md)).
- The Linux presets (gcc or clang host, Ninja) and contact_solver's CUDA 13 target are inherited and
  untested here.

## Reproducing the h100 scene (S8)

The S8 demo, `rig_h100`: two arms stand side by side on one edge of the table, 0.5334 m apart (the hand demo bench's spacing). The
left hand holds a hair dryer at 1.6 times its S5 size, blowing 12 m/s along +x from its mouth at x = 0.875 m. The right hand throws the
paper plane, held at 1.00 m, at 2.8 m/s and 20° across the jet. Two scenes are committed:

| file | what it runs |
| --- | --- |
| `app/config/aero/teaser_rig_h100.json` | the coupled scene: 480 frames of 5 ms (2.4 s), the air box 7 × 4 × 2 m; writes `output/s8/rig/h100` |
| `app/config/aero/teaser_rig_h100_shell_only.json` | the same set without air, 2000 frames of 1 ms: the contact check of the throw; writes `output/s8/rig/h100_shell_only` |

Their assets are under `asset/aero/`; the `rig` rows of `asset/aero/README.md` give the command that writes each one.

**A rerun is a new sample.** The coupled solver is not deterministic from run to run: identical runs drift apart by a few
centimetres. At this hold the plane is close to the boundary between diving and passing through the jet. The recorded run passed: it
crossed 7.7 cm above the jet's axis, was pushed 8.5° off its heading and landed 0.90 s after the release (glide ratio 2.79). A rerun
follows a slightly different path and may dive.

Setup, from the repository root in Git Bash: the `win-release-double` build for `cs_run` and `aero_run` and the
`win-release-gui-double` build for the viewer (see Build), and the Python tools' environment, `uv sync --project tool/plane`. The
generators that rebuild the throw and the bake also need its `robot` group (warp, newton). The runs' console logs are kept with `tee`,
because `check_throw.py` reads the solver's penetration sweep from them; `set -o pipefail` keeps a crashed run's exit status visible.
The times are for an RTX 4090.

```
set -o pipefail
# 1. the committed scenes against the generator (they must be its bytes); also prints the viewer's arguments for the set
uv run --project tool/plane python tool/plane/gen_teaser_scene.py --rig-stage --cross-tag h100 --check

# 2. the throw without air, about 15 min, and its check
mkdir -p output/s8/rig
build/win-release-double/Release/cs_run.exe app/config/aero/teaser_rig_h100_shell_only.json --output s8/rig/h100_shell_only --quiet 2>&1 | tee output/s8/rig/h100_shell.log
uv run --project tool/plane python tool/plane/check_throw.py output/s8/rig/h100_shell_only --log output/s8/rig/h100_shell.log --meta asset/aero/hand_meta_rig_h100.json --json output/s8/rig/h100_shell_only/check_throw.json

# 3. the coupled run, about 70 min to the scene's 2.4 s, and the glide and throw checks
build/win-release-double/Release/aero_run.exe app/config/aero/teaser_rig_h100.json --output s8/rig/h100 --quiet 2>&1 | tee output/s8/rig/h100_run.log
uv run --project tool/plane python tool/plane/check_glide.py output/s8/rig/h100 --from-t 1.05 --json output/s8/rig/h100/check_glide.json
uv run --project tool/plane python tool/plane/check_throw.py output/s8/rig/h100 --log output/s8/rig/h100_run.log --meta asset/aero/hand_meta_rig_h100.json --json output/s8/rig/h100/check_throw.json

# 4. the videos (the viewer: app/aero_view/README.md), every 4th frame: the side view with the jet blowing to the left, and the side
#    and three-quarter views that follow the plane; the air's speed on the jet's mid-plane y = 1 m (z = 1 m for the three-quarter view)
V=build/win-release-gui/Release/aero_view.exe
R=output/s8/rig/h100
O=output/s8/video_rig/h100
S="--extra-mesh aero/arm_right_rig_h100.obj:aero/arm_right_rig_h100_kf.npy:50 --extra-mesh aero/arm_left_rig.obj:aero/arm_left_rig_kf.npy:50 --box 1.71568,0.165535,0.0625,1.75568,0.205535,0.3863 --box 2.18378,0.633639,0.0625,2.22378,0.673639,0.3863 --box 0.888364,0.992849,0.0625,0.928364,1.03285,0.3863 --box 1.35647,1.46095,0.0625,1.39647,1.50095,0.3863 --plane z=0.0625"
mkdir -p $O
echo '{"position": [0.598, 1.84, 1.251], "target": [1.028, 0.66, 0.914], "up": [0, 0, 1], "fov": 45}' > $O/follow_camera.json
echo '{"position": [0.126, 1.418, 1.464], "target": [1.028, 0.66, 0.914], "up": [0, 0, 1], "fov": 45}' > $O/tq_camera.json
$V $R --record $O/side_wide --frames 0:481:4 --camera side --field speed --slice y=1.0 --range 0:4 --view-box 0.45,0.5,0.0,4.6,2.1,1.4 $S
$V $R --record $O/side_follow --frames 0:481:4 --camera $O/follow_camera.json --follow plane --field speed --slice y=1.0 --range 0:4 $S
$V $R --record $O/tq_follow --frames 0:481:4 --camera $O/tq_camera.json --follow plane --field speed --slice z=1.0 --range 0:4 $S
A="uv run --project tool/plane python tool/aero_video.py"
for v in side_wide side_follow tq_follow; do
  $A $O/$v -o output/s8/video_rig/h100_$v.mp4                       # real time: 50 fps of 20 ms frames
  $A $O/$v -o output/s8/video_rig/h100_${v}_slow2x.mp4 --fps 25     # half speed
done
```

The committed videos of the recorded run are `doc/media/s8_rig_h100_side_wide_slow2x.mp4`, `s8_rig_h100_side_follow_slow2x.mp4` and
`s8_rig_h100_tq_follow_slow2x.mp4`. To rebuild the set's assets from scratch (the dryer, the left arm's pose, the throw, the bake),
run the commands of the `rig` rows of `asset/aero/README.md` in their order, then
`uv run --project tool/plane python tool/plane/gen_teaser_scene.py --rig-stage --cross-tag h100` writes the two scenes. The tools
rewrite their committed files; on another machine the last bits of their floating point may differ.

## Regenerating the glide round (S5)

The glide round's stage, throws, scenes and runs are written by these tools (the rows of `asset/aero/README.md` give each command): the dryer, the left arm's pose, the left hand and arm and the table
(`gen_dryer.py`, `pose_dryer_arm.py`, `bake_hand.py`), the three throws (`glide`, `glide2`, `glide3`: each `gen_throw_motion.py` and `bake_hand.py`), their scenes
(`gen_teaser_scene.py --glide* --all`) and the three staged runs. The deliverable is the last, `teaser_glide3.json` run to `output/s5/t4c/glide3` (2.4 s, 5.2 h on the
RTX 4090 shared with other jobs, 4.7 GB of dumps). After it come its checks and
its video, here (Git Bash, the repository root; after the builds and the `uv sync` of the h100 section; the checks exit non-zero on a criterion they judge failed, and
`check_throw.py` reads the run's console log, which the guarded run keeps, for the penetration sweep; it exits 1 on this run for its landing clause alone):

```
# the stage's arguments for the viewer, from the scene (prints them; writes nothing)
uv run --project tool/plane python tool/plane/gen_teaser_scene.py --glide3 --check
# the checks of the third staged run
mkdir -p output/s5/t4c/flight_air
uv run --project tool/plane python tool/plane/check_throw.py output/s5/t4c/glide3 --log output/s5/t4c/glide3/aero_run.log --json output/s5/t4c/check_throw.json
uv run --project tool/plane python tool/plane/check_glide.py output/s5/t4c/glide3 --from-release --json output/s5/t4c/check_glide.json    # the glide: ratio, pitch band, flight
uv run --project tool/plane python tool/plane/check_creases.py output/s5/t4c/glide3 --json output/s5/t4c/check_creases.json
uv run --project tool/plane python tool/plane/check_teaser.py output/s5/t4c/glide3 --no-geometry --json output/s5/t4c/check_teaser.json
uv run --project tool/plane python tool/plane/air_relwind.py output/s5/t4c/glide3 212 232 252 272 292 312 332 352 372 392 412 432 452 468 --json output/s5/t4c/flight_air/relwind.json
# the video (the viewer: app/aero_view/README.md): the wide side view, the following view, the three-quarter view with the dye, the MP4s and the strip
mkdir -p output/s5/video output/demo
V=build/win-release-gui/Release/aero_view.exe
R=output/s5/t4c/glide3
S="--extra-mesh aero/arm_right_glide3.obj:aero/arm_right_glide3_kf.npy:50 --extra-mesh aero/arm_left.obj:aero/arm_left_kf.npy:50 --box 0.33,0.33,0.0625,0.37,0.37,0.3863 --box 0.33,1.63,0.0625,0.37,1.67,0.3863 --box 1.63,0.33,0.0625,1.67,0.37,0.3863 --box 1.63,1.63,0.0625,1.67,1.67,0.3863 --plane z=0.0625"
echo '{"position": [1.0, 2.756, 1.437], "target": [1.0, 1.5, 1.1], "up": [0, 0, 1], "fov": 45}' > output/s5/video/follow_camera.json    # 1.3 m from the plane's start, 15 degrees above the horizontal
$V $R --record output/s5/video/side_wide --frames 0:481:4 --camera side --field speed --range 0:12 --view-box 0.1,0.5,0.05,6.5,2.5,1.45 $S
$V $R --record output/s5/video/side_follow --frames 0:481:4 --camera output/s5/video/follow_camera.json --follow plane --field speed --range 0:12 $S
$V $R --record output/s5/video/three_quarter --frames 0:481:4 --camera three_quarter --field dye --range 0:0.3 --view-box 0.55,0.95,0.85,2.9,1.7,1.35 $S
A="uv run --project tool/plane python tool/aero_video.py"
$A output/s5/video/side_wide -o output/demo/glide_side_wide.mp4 --fps 25
$A output/s5/video/side_follow -o output/demo/glide_side_follow.mp4
$A output/s5/video/three_quarter -o output/demo/glide_3q.mp4
$A output/s5/video/side_follow --no-video --strip-frames 40,120,172,212,252,332,412,472 --strip-cols 4 --size 960x540 --strip-out doc/media/glide_frames.png
cp output/demo/glide_side_wide.mp4 output/demo/glide_side_follow.mp4 output/demo/glide_3q.mp4 doc/media/
```

The recordings take 16 to 20 s each and the three MP4s are 0.2 to 1.3 MB.

## Branches and remotes

- `dev` is the working branch.
- `master` only receives tested milestones; it starts at contact_solver's 26e2ab5.
- Remote `upstream` is contact_solver (github.com/ZiXuanVickyLu/contact_solver).

## References

- [Z25] Zheng, Luo, Li. Robust and efficient penetration-free elastodynamics without barriers.
  arXiv 2512.12151, 2025.
- [W25] Wang, Feng, Li, Zhu. Cirrus: adaptive hybrid particle-grid flow maps on GPU. ACM TOG
  44(4), 2025. github.com/wang-mengdi/Cirrus.
