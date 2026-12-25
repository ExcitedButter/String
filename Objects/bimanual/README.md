# Bimanual robot tasks

These are the code folders for the 15 tasks on the "Bimanual Tactile Tasks" page. Each task was built from scratch on the String World FEM contact solver. Two YAM arms with Sharpa hands do the work, and the fingertips have no pads.

**Physical-contact rule.** Objects move only through contact with the hands:
- hand links are colliders;
- fingertip links are force-controlled bodies (`String_World_Solver/FEM/extensions/bimanual/compliant_hand.py`);
- no object point is pinned to a scripted path.

**What is in the folders.** Each folder holds the code that reproduces the run shown on the page. Where a task has one, it also holds the open-loop control and the ground-truth check. Every folder also contains:
- a `run.sh` with the exact commands;
- a `README.md` with the result, the caveats and a file list.

**What is not in the folders.** Simulation outputs, captures and solver binaries are not committed. Outputs are written outside the repository (see *Paths*). The finished page videos are kept in `videos/` (see *Videos*).

## Tasks

**Closed loop** means the policy decides from fingertip force. **Open loop** means a fixed motion with no tactile decisions.

| Task | Folder | Loop | Run on the page | Open-loop control | Solver build |
|---|---|---|---|---|---|
| Pull Jenga blocks by feel | [jenga](jenga/README.md) | closed | `c9r` | `o9r` (fixed pushes) | spring |
| Fasten a button by feel | [button](button/README.md) | closed | `v51p3` | `ol_shift2` | spring |
| Turn one page by feel | [pageturn](pageturn/README.md) | closed | `pt-fD` | `pt-oD` | spring |
| Pick up exactly one sheet | [onesheet](onesheet/README.md) | closed | `f1` | `o1` | spring |
| Open a child-safety cap | [childcap](childcap/README.md) | closed | `f5` | `rr5` (replay of `c2`) | spring |
| Pick a pin-tumbler lock | [lockpick](lockpick/README.md) | closed | `f5` | `r15` (replay of `k1`) | spring |
| Release a backpack buckle by feel | [buckle](buckle/README.md) | closed | `r7_L135` | `r7_open_L135` (replay of `r6_L13g`) | spring + `buckle_patched` |
| Put a battery into a hand-held box by feel | [battery](battery/README.md) | closed | `v14s4` | `o14s4` | spring + `buckle_patched` |
| Stand two cards into an A-frame on the table | [cardtable](cardtable/README.md) | closed | `f0_c7u_hg45` | `f0_o5u_hg45` | spring + `ckpt` |
| Open a lock with a key | [keylock](keylock/README.md) | open | `f000` | — | stock |
| Screw a nut down a bolt | [nut](nut/README.md) | open | `screw8_i3` | — | stock |
| Put a letter into an envelope | [envelope](envelope/README.md) | open | `f2` | — | spring |
| Fasten a necklace | [necklace](necklace/README.md) | open | `f8` (restart chain f5 → f7 → f8) | — | spring |
| Sew a running stitch | [sewing](sewing/README.md) | open | `c4` | — | spring |
| Cat's cradle with an elastic band | [cats_cradle](cats_cradle/README.md) | open | `s2c` (stage 2, from stage-1 `fd1r`) | — | spring |

Caveats the page states, which are repeated in each task README:
- **Cat's cradle:** the loop is a soft elastic band, stretched about 2.5×. It is not a string success.
- **Card table:** only the first A-frame of the pyramid is built.
- **Button:** on a 5-start re-test the open loop did as well.
- **Buckle:** only the hands are simulated.

## Videos

All 33 videos of the "Bimanual Tactile Tasks" page are in [`videos/`](videos/) (Lab render, 1280×720, 31 MB in all), with a still for each in `videos/posters/`. Click a still or a link to open the video. The speed column gives the playback speed of the file, as on the page; the duration is the file's length.

| Task | Loop | Speed | Close-up | Whole robot | Cut-away |
|---|---|---|---|---|---|
| [Pull Jenga blocks by feel](jenga/README.md) | Closed loop | 6× speed | <a href="videos/jenga_closed_close_6x.mp4"><img src="videos/posters/jenga_closed_close_6x.jpg" width="240" alt="Pull Jenga blocks by feel: close-up"></a><br><a href="videos/jenga_closed_close_6x.mp4">Close-up</a>, 12 s | <a href="videos/jenga_closed_wide_6x.mp4"><img src="videos/posters/jenga_closed_wide_6x.jpg" width="240" alt="Pull Jenga blocks by feel: whole robot"></a><br><a href="videos/jenga_closed_wide_6x.mp4">Whole robot</a>, 12 s | — |
| [Fasten a button by feel](button/README.md) | Closed loop | 2× speed | <a href="videos/button_closed_close_2x.mp4"><img src="videos/posters/button_closed_close_2x.jpg" width="240" alt="Fasten a button by feel: close-up"></a><br><a href="videos/button_closed_close_2x.mp4">Close-up</a>, 10 s | <a href="videos/button_closed_wide_2x.mp4"><img src="videos/posters/button_closed_wide_2x.jpg" width="240" alt="Fasten a button by feel: whole robot"></a><br><a href="videos/button_closed_wide_2x.mp4">Whole robot</a>, 10 s | — |
| [Turn one page by feel](pageturn/README.md) | Closed loop | 2× speed | <a href="videos/pageturn_closed_close_2x.mp4"><img src="videos/posters/pageturn_closed_close_2x.jpg" width="240" alt="Turn one page by feel: close-up"></a><br><a href="videos/pageturn_closed_close_2x.mp4">Close-up</a>, 15 s | <a href="videos/pageturn_closed_wide_2x.mp4"><img src="videos/posters/pageturn_closed_wide_2x.jpg" width="240" alt="Turn one page by feel: whole robot"></a><br><a href="videos/pageturn_closed_wide_2x.mp4">Whole robot</a>, 15 s | — |
| [Pick up exactly one sheet](onesheet/README.md) | Closed loop | real time | <a href="videos/onesheet_closed_close_1x.mp4"><img src="videos/posters/onesheet_closed_close_1x.jpg" width="240" alt="Pick up exactly one sheet: close-up"></a><br><a href="videos/onesheet_closed_close_1x.mp4">Close-up</a>, 10 s | <a href="videos/onesheet_closed_wide_1x.mp4"><img src="videos/posters/onesheet_closed_wide_1x.jpg" width="240" alt="Pick up exactly one sheet: whole robot"></a><br><a href="videos/onesheet_closed_wide_1x.mp4">Whole robot</a>, 10 s | — |
| [Open a child-safety cap](childcap/README.md) | Closed loop | 3× speed | <a href="videos/childcap_closed_close_3x.mp4"><img src="videos/posters/childcap_closed_close_3x.jpg" width="240" alt="Open a child-safety cap: close-up"></a><br><a href="videos/childcap_closed_close_3x.mp4">Close-up</a>, 15 s | <a href="videos/childcap_closed_wide_3x.mp4"><img src="videos/posters/childcap_closed_wide_3x.jpg" width="240" alt="Open a child-safety cap: whole robot"></a><br><a href="videos/childcap_closed_wide_3x.mp4">Whole robot</a>, 15 s | <a href="videos/childcap_closed_cut_3x.mp4"><img src="videos/posters/childcap_closed_cut_3x.jpg" width="240" alt="Open a child-safety cap: cut-away"></a><br><a href="videos/childcap_closed_cut_3x.mp4">Cut-away</a>, 15 s |
| [Pick a pin-tumbler lock](lockpick/README.md) | Closed loop | 2× speed | <a href="videos/lockpick_closed_close_2x.mp4"><img src="videos/posters/lockpick_closed_close_2x.jpg" width="240" alt="Pick a pin-tumbler lock: close-up"></a><br><a href="videos/lockpick_closed_close_2x.mp4">Close-up</a>, 15 s | <a href="videos/lockpick_closed_wide_2x.mp4"><img src="videos/posters/lockpick_closed_wide_2x.jpg" width="240" alt="Pick a pin-tumbler lock: whole robot"></a><br><a href="videos/lockpick_closed_wide_2x.mp4">Whole robot</a>, 15 s | <a href="videos/lockpick_closed_cut_2x.mp4"><img src="videos/posters/lockpick_closed_cut_2x.jpg" width="240" alt="Pick a pin-tumbler lock: cut-away"></a><br><a href="videos/lockpick_closed_cut_2x.mp4">Cut-away</a>, 15 s |
| [Release a backpack buckle by feel](buckle/README.md) | Closed loop | real time | <a href="videos/buckle_closed_close_1x.mp4"><img src="videos/posters/buckle_closed_close_1x.jpg" width="240" alt="Release a backpack buckle by feel: close-up"></a><br><a href="videos/buckle_closed_close_1x.mp4">Close-up</a>, 14 s | — | <a href="videos/buckle_closed_cut_1x.mp4"><img src="videos/posters/buckle_closed_cut_1x.jpg" width="240" alt="Release a backpack buckle by feel: cut-away"></a><br><a href="videos/buckle_closed_cut_1x.mp4">Cut-away</a>, 14 s |
| [Put a battery into a hand-held box by feel](battery/README.md) | Closed loop | real time | <a href="videos/battery_closed_close_1x.mp4"><img src="videos/posters/battery_closed_close_1x.jpg" width="240" alt="Put a battery into a hand-held box by feel: close-up"></a><br><a href="videos/battery_closed_close_1x.mp4">Close-up</a>, 14 s | <a href="videos/battery_closed_wide_1x.mp4"><img src="videos/posters/battery_closed_wide_1x.jpg" width="240" alt="Put a battery into a hand-held box by feel: whole robot"></a><br><a href="videos/battery_closed_wide_1x.mp4">Whole robot</a>, 14 s | <a href="videos/battery_closed_cut_1x.mp4"><img src="videos/posters/battery_closed_cut_1x.jpg" width="240" alt="Put a battery into a hand-held box by feel: cut-away"></a><br><a href="videos/battery_closed_cut_1x.mp4">Cut-away</a>, 14 s |
| [Stand two cards into an A-frame on the table](cardtable/README.md) | Closed loop | real time | <a href="videos/cardtable_closed_close_1x.mp4"><img src="videos/posters/cardtable_closed_close_1x.jpg" width="240" alt="Stand two cards into an A-frame on the table: close-up"></a><br><a href="videos/cardtable_closed_close_1x.mp4">Close-up</a>, 14 s | <a href="videos/cardtable_closed_wide_1x.mp4"><img src="videos/posters/cardtable_closed_wide_1x.jpg" width="240" alt="Stand two cards into an A-frame on the table: whole robot"></a><br><a href="videos/cardtable_closed_wide_1x.mp4">Whole robot</a>, 14 s | — |
| [Open a lock with a key](keylock/README.md) | Open loop | real time | <a href="videos/keylock_scripted_close_1x.mp4"><img src="videos/posters/keylock_scripted_close_1x.jpg" width="240" alt="Open a lock with a key: close-up"></a><br><a href="videos/keylock_scripted_close_1x.mp4">Close-up</a>, 8 s | <a href="videos/keylock_scripted_wide_1x.mp4"><img src="videos/posters/keylock_scripted_wide_1x.jpg" width="240" alt="Open a lock with a key: whole robot"></a><br><a href="videos/keylock_scripted_wide_1x.mp4">Whole robot</a>, 8 s | — |
| [Screw a nut down a bolt](nut/README.md) | Open loop | real time | <a href="videos/nut_scripted_close_1x.mp4"><img src="videos/posters/nut_scripted_close_1x.jpg" width="240" alt="Screw a nut down a bolt: close-up"></a><br><a href="videos/nut_scripted_close_1x.mp4">Close-up</a>, 16 s | <a href="videos/nut_scripted_wide_1x.mp4"><img src="videos/posters/nut_scripted_wide_1x.jpg" width="240" alt="Screw a nut down a bolt: whole robot"></a><br><a href="videos/nut_scripted_wide_1x.mp4">Whole robot</a>, 16 s | — |
| [Put a letter into an envelope](envelope/README.md) | Open loop | real time | <a href="videos/envelope_scripted_close_1x.mp4"><img src="videos/posters/envelope_scripted_close_1x.jpg" width="240" alt="Put a letter into an envelope: close-up"></a><br><a href="videos/envelope_scripted_close_1x.mp4">Close-up</a>, 11 s | <a href="videos/envelope_scripted_wide_1x.mp4"><img src="videos/posters/envelope_scripted_wide_1x.jpg" width="240" alt="Put a letter into an envelope: whole robot"></a><br><a href="videos/envelope_scripted_wide_1x.mp4">Whole robot</a>, 11 s | — |
| [Fasten a necklace](necklace/README.md) | Open loop | 2× speed | <a href="videos/necklace_scripted_close_2x.mp4"><img src="videos/posters/necklace_scripted_close_2x.jpg" width="240" alt="Fasten a necklace: close-up"></a><br><a href="videos/necklace_scripted_close_2x.mp4">Close-up</a>, 9 s | <a href="videos/necklace_scripted_wide_2x.mp4"><img src="videos/posters/necklace_scripted_wide_2x.jpg" width="240" alt="Fasten a necklace: whole robot"></a><br><a href="videos/necklace_scripted_wide_2x.mp4">Whole robot</a>, 9 s | — |
| [Sew a running stitch](sewing/README.md) | Open loop | 3× speed | <a href="videos/sewing_scripted_close_3x.mp4"><img src="videos/posters/sewing_scripted_close_3x.jpg" width="240" alt="Sew a running stitch: close-up"></a><br><a href="videos/sewing_scripted_close_3x.mp4">Close-up</a>, 16 s | <a href="videos/sewing_scripted_wide_3x.mp4"><img src="videos/posters/sewing_scripted_wide_3x.jpg" width="240" alt="Sew a running stitch: whole robot"></a><br><a href="videos/sewing_scripted_wide_3x.mp4">Whole robot</a>, 16 s | — |
| [Cat's cradle with an elastic band](cats_cradle/README.md) | Open loop | real time | <a href="videos/cradle_scripted_close_1x.mp4"><img src="videos/posters/cradle_scripted_close_1x.jpg" width="240" alt="Cat's cradle with an elastic band: close-up"></a><br><a href="videos/cradle_scripted_close_1x.mp4">Close-up</a>, 24 s | <a href="videos/cradle_scripted_wide_1x.mp4"><img src="videos/posters/cradle_scripted_wide_1x.jpg" width="240" alt="Cat's cradle with an elastic band: whole robot"></a><br><a href="videos/cradle_scripted_wide_1x.mp4">Whole robot</a>, 24 s | — |


## Shared folders

- **`common/`**
  - `swpaths.py` and `env.sh` hold all paths.
  - The interpenetration and drawing helpers are `fcdraw.py`, `fixdraw.py`, `pen.py`, `pencheck.py`, `audit_core.py` and `fc_util.py`.
- **`String_World_Solver/FEM/extensions/bimanual/`** contains `compliant_hand.py`
  and `COMPLIANT_HAND.md`, the reusable force-controlled fingertip implementation.
- **Code shared between tasks** is kept in the task that owns it and imported through `swpaths.task_dir()`:
  - `onesheet/tactile_loop.py` is the segmented closed-loop runner;
  - `childcap/` holds the cap and robot helpers;
  - `buckle/tools/` holds the interpenetration-audit driver and `fixcommon.py`.
- **`String_World_Solver/FEM/extensions/bimanual/patches/`**
  - `springs.diff`: capped springs that tie fingertip bodies to their commanded poses. Every task except keylock and nut needs it.
  - `buckle_patched.diff`: re-takes the friction snapshot on the first step after a restart. Used by buckle and battery.
  - `ckpt.diff`: saves and restores the contact state at checkpoints. Used by cardtable.
  - Both extra diffs stack on `springs.diff`. Each one was checked to reproduce the source tree of the binary that the page runs used.
- **`Rendering/bimanual/`:** the Blender/Cycles "Lab look" pipeline that made every page video.
  - `capture.py` records a task renderer's geometry; `lab_render.py` renders it.
  - `Objects/bimanual/render_presets/` holds the task-owned camera and material files for every page view.
  - The lighting rig comes from `Objects/bread/replay` (`python Objects/fetch_assets.py bread`).

## Building the solver

The stock solver is built as described in [String_World_Solver/FEM/README.md](../../String_World_Solver/FEM/README.md). For the spring build, copy `String_World_Solver/FEM` to a separate tree, apply the patches there and build:

```sh
cp -r String_World_Solver/FEM /path/to/fem_spring/src     # this tree is SW_SPRING_SRC
cd /path/to/fem_spring/src
patch -p1 < <repo>/String_World_Solver/FEM/extensions/bimanual/patches/springs.diff
# build as in the FEM README -> build/release/cs_run  (SW_CS_RUN_SPRING)
# for buckle/battery or cardtable, build a second tree with buckle_patched.diff or ckpt.diff applied on top of springs.diff
```

## Paths

Every script reads its locations from `common/swpaths.py` (Python) or `common/env.sh` (shell). Every location can be overridden by an environment variable:

| Variable | Meaning | Default |
|---|---|---|
| `SW_SOLVER` | String_World_Solver checkout with its built env | `<repo>/String_World_Solver` |
| `STRING_WORLD_FEM` | FEM source/build override | `$SW_SOLVER/FEM` |
| `SW_PY` | Python for the task environment | `$SW_SOLVER/env/bin/python` when present, otherwise active `python3` |
| `SW_CS_RUN` | stock FEM solver binary | `$SW_FEM/build/release/cs_run` |
| `SW_SPRING_SRC` | spring-build source tree (the solver's working directory) | `$SW_OUT/fem_spring/src` |
| `SW_CS_RUN_SPRING` | spring-build binary | `$SW_SPRING_SRC/build/release/cs_run` |
| `SW_CS_RUN_PATCHED` | spring + `buckle_patched` binary (buckle, battery) | `$SW_OUT/<task>/cs_run_patched` |
| `SW_CS_RUN_CKPT` | spring + `ckpt` binary (cardtable) | `$SW_OUT/cardpyr_table/cs_run_ckpt` |
| `SW_OUT` | root of all outputs; a task writes under `$SW_OUT/<its original folder>` | `<repo>/../String_World_runs` |

Some tasks also take a variable for their output sub-folder. The defaults are where the page runs were made:

| Variable | Default |
|---|---|
| `SW_ONESHEET_DIR` | `sweep/onesheet` |
| `SW_PAGETURN_DIR` | `pageturn` |
| `SW_BUTTON_DIR` | `button` |
| `SW_JENGA_DIR` | `render_audit/jenga/resim` |

With the defaults, outputs land in the same folders as the original runs.

## How this code was checked

No GPU was available while organizing, so the closed-loop and open-loop simulations and the Blender renders were **not** re-run. Every step that runs on CPU was re-run from these folders and compared with the original runs:

- **Generated inputs** (scene configs, meshes, hand motion and IK, command files, fingertip assets): equal to the originals, apart from path strings and a few metadata keys added to a script after the run. Each task README lists those keys.
- **Ground truth:** re-running every task's analysis on the original saved states reproduced the page's numbers and output files exactly.
- **Renderers:** short CPU Lab captures matched the original captures frame for frame, for the 11 tasks other than onesheet, pageturn, button and jenga. Those four renderers were checked only for import and `--help`.
- **Basic checks:** every `.py` compiles and imports on CPU, and every `run.sh` passes `bash -n`.

Each task README says what could not be regenerated. For example, button commits `hand/ik_p7/motion.npz`, because its generator changed after that run.
