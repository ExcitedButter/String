# lab_render: the Blender/Cycles "Lab look" re-render of the task videos

Every video on the page was made the same way. A task's own GL renderer (newton ViewerGL tri-views) is captured as
geometry, rendered in Blender/Cycles in the look of the String World Lab renders, and encoded.

## Pipeline

1. **Capture (CPU)** with `capture.py` (`capture.sh` wraps it).
   - It runs the task's renderer unchanged, with `newton.viewer.ViewerGL` replaced by a recorder.
   - Every frame, it stores:
     - the robot's shape instances (world transforms + body labels);
     - every `log_mesh` (points, triangles, colour), `log_lines` and `log_points`;
     - the cameras of all render passes.
   - Static arrays are stored once, by content hash. GL read-back returns black.
   - Writes outside the capture directory (videos, PNGs, `makedirs`, ffmpeg) are swallowed or redirected into
     `<cap>/_redirect`, so a renderer cannot touch its task's files.
   - Pick the renderer's `--every` / `--stride` so captured frames are 40 ms of simulated time apart (`--fps 25`):
     25 fps real time.
   ```bash
   capture.sh <capture name> <task renderer.py> [renderer args]     # -> $LR/cap/<name>; LR default $SW_OUT/lab_render
   ```
2. **Render (GPU)** with `lab_render.py`, in Blender's Python (bpy; `$SW_BLENDER_PY`, default
   `$SW_OUT/venv-blender/bin/python`). `render_job.sh` renders one frame range on one GPU.
   - It builds the scene from the bread Lab package rig: lights, world, exposure, worktop photo and curtains (see
     below).
   - It moves the capture (rig centimetres) into the Lab frame: `p_lab = 0.01 * p_cm + shift`.
   - It applies the task json (`Objects/bimanual/render_presets/`) and renders 1280x720, 64 samples, denoised.
3. **Encode** with `encode_from1.sh <png_dir> <video>`: 25 fps H.264, CRF 18.
   - **Frame 0 of every capture holds the renderer's warm-up pose** (home pose, fingertips floating). Encoding, and
     the render chunks, start from frame 1.
   - `encode_all.sh` is the first-batch encoder, which still includes frame 0.

`render_all.sh <capture> <task> [close wide cut]` runs steps 2-3 for one capture without a queue: 130-frame chunks
from frame 1, then the encode.

**Measured cost:** about 2.5 s per frame per H200 at 1280x720 and 64 samples; cut-away views about 1.1 s per frame.
A test frame on CPU at 640 px and 8 samples takes about 9 s.

## Where the Lab look comes from: the bread Lab package

`lab_render.py --lab` defaults to `<repo>/Objects/bread/replay`, the final asset of the bread object in this
repository. It reads:

- `rendering/rig-0000.blend`: the original Lab rig. It provides the two area lights, the "Lab ambient" world and the
  materials, including "Black robot housing" (YAM base and links) and "Silver Sharpa hands".
- `rendering/settings-0000.json`: exposure, view transform / look, gamma, Cycles settings.
- `objects.json`, `materials.json`, `geometry/o0001-00.npz` ... `o0005-00.npz`, `animation/o0001-poses.npy` ...
  `o0005-poses.npy`: the "Unified" environment, posed at frame 0. That is the back, left and right curtains, the room
  floor, and the straight worktop with its projected clean-plate photo.

Only `objects.json` and `materials.json` (with `frames.json`, `manifest.json`, `timeline.json`) are tracked in git.
`rendering/`, `geometry/`, `animation/` and `materials/` are release payloads. Install them with:

```bash
python Objects/fetch_assets.py bread          # SHA-checked; nothing is copied into Bimanual_Tasks
```

## Task json (`Objects/bimanual/render_presets/<task>.json`, `<task>_wide.json`, `<task>_cut.json`)

Each file sets the camera, which drawn meshes to hide, and materials by mesh-name regex. Keys:

- **Camera.**
  - `camera`: either `{"pass": k}` (camera of the renderer's k-th view; with `n_passes`, optional `fov_scale` and
    `pos_add`) or `{"pos", "target", "fov"}` in rig cm (optional `follow` a mesh).
  - `shift`: Lab offset in metres. `[0.033, 0.22, z]` puts the robot bases on the worktop.
- **Hide and materials.**
  - `hide`: regexes of meshes not to draw.
  - `materials`: `[[regex, {name, rgba, rough, metal, coat, transmission, ...}], ...]`. `by_color` matches a drawn
    colour; `"wood": true` gives a wood grain anchored to the rest positions.
  - `silver_rx`: meshes drawn with the robot's silver hand material. The cat's cradle hands arrive as collider meshes.
- **Shading and lighting.** `smooth` / `sharp_angle` (smoothing per mesh), `exposure_add`, `light_scale`.
- **Sheets and cut-away.**
  - `sheet_fix`: zero-thickness double-sided sheets (buckle straps) get one face per triangle and a 0.1 cm solidify.
  - `cutaway`: `{"dz": -160}`. The lockpick, childcap, buckle and battery renderers draw `/cut_*` copies 160 cm above
    the scene. The cut view moves them back down and draws no robot.
- **Simulated fingertips.** `/fc_*` envelopes are welded, fully smooth and subdivided once (`fc_subdiv`). The
  robot's own copies of those links are hidden.

**Views.** `close` = `<task>.json`, `wide` = `<task>_wide.json` (the renderer's whole-robot view), `cut` =
`<task>_cut.json` (lockpick, childcap, buckle, battery only). Included: the 34 files of the 15 page tasks.

## Captures of the page tasks

The renderer paths below are the original ones under `$SW_OUT`. In this repository each renderer lives in the task's
folder `Objects/bimanual/<task>/` (see that README). `$LR` is the work dir.

| capture | renderer | renderer args | frames |
|---|---|---|---|
| lockpick_f5 | render_audit/lockpick/render_lock_fix.py | `--name f5 --every 4 --ss 1 --flex --out $LR/cap/lockpick_f5/_null.mp4` | 737 |
| lockpick_r15 | render_audit/lockpick/render_lock_fix.py | `--name r15 --every 4 --ss 1 --flex --t1 22.7 --out $LR/cap/lockpick_r15/_null.mp4` | 568 |
| childcap_f5 | render_audit/childcap/render_cap_fix.py | `--name f5 --every 4 --ss 1 --flex --qfix left_ring_MCP_AA+0.2,left_pinky_MCP_AA+0.2 --out $LR/cap/childcap_f5/_null.mp4` | 1109 |
| childcap_rr5 | render_audit/childcap/render_cap_fix.py | `--name rr5 --every 4 --ss 1 --flex --qfix left_ring_MCP_AA+0.2,left_pinky_MCP_AA+0.2 --out $LR/cap/childcap_rr5/_null.mp4` | 938 |
| onesheet_f1 | render_audit/onesheet/render_one_fix.py | `--name f1 --every 4 --ss 1 --out $LR/cap/onesheet_f1/_null.mp4` | 261 |
| onesheet_o1 | render_audit/onesheet/render_one_fix.py | `--name o1 --every 4 --ss 1 --out $LR/cap/onesheet_o1/_null.mp4` | 123 |
| jenga_c9r | render_audit/jenga/render_loop_fix.py | `--runs $SW_OUT/render_audit/jenga/resim --name c9r --every 4 --ss 1 --flex --out $LR/cap/jenga_c9r/_null.mp4` | 1717 |
| jenga_o9r | render_audit/jenga/render_loop_fix.py | `--runs $SW_OUT/render_audit/jenga/resim --name o9r --skip 26.4:28.2 --every 4 --ss 1 --flex --out $LR/cap/jenga_o9r/_null.mp4` | 1070 |
| battery_v14s4f | render_audit/battery/render_bat_fix.py | `--name v14s4 --every 2 --ss 1` | 340 |
| battery_o14s4f | render_audit/battery/render_bat_fix.py | `--name o14s4 --every 2 --ss 1` | 289 |
| buckle_r7L135 | render_audit/buckle/render_bk_fix.py | `--name r7_L135 --hide-arms --every 2 --ss 1` | 342 |
| buckle_r7oL135 | render_audit/buckle/render_bk_fix.py | `--name r7_open_L135 --hide-arms --every 2 --ss 1` | 332 |
| keylock_f000 | render_audit/keylock/render_keylock_fix.py | `--name f000 --asset $SW_OUT/keylock/hand/asset_f000 --every 2 --ss 1 --out $LR/cap/keylock_f000/_null.mp4` | 201 |
| nut_s8i3 | nut/render_nut.py | `--run $SW_OUT/nut/screw8_i3 --config $SW_OUT/nut/screw8_i3.json --every 2 --ss 1 --out $LR/cap/nut_s8i3/_null.mp4` | 411 |
| envelope_f2 | render_audit/envelope/render_envelope_fix.py | `--name f2 --every 2 --ss 1` | 288 |
| necklace_f8 | render_audit/necklace/render_nk_fix.py | `--name f8 --tmax 18.6 --every 2 --ss 1 --out $LR/cap/necklace_f8/_null.mp4` | 466 |
| sewing_c4 | render_audit/sewing/render_sew_fix.py | `--name c4 --every 2 --ss 1 --out $LR/cap/sewing_c4/_null.mp4` | 1221 |
| button_v51p3x | render_audit/button/render_button5_fix.py | `--name v51p3 --out $LR/cap/button_v51p3x/_null.mp4 --every 2 --ss 1 --flex` | 512 |
| button_ol_shift2 | render_audit/button/render_button5_fix.py | `--name ol_shift2 --out $LR/cap/button_ol_shift2/_null.mp4 --every 2 --ss 1 --flex` | 346 |
| pageturn_fDx | render_audit/pageturn/render_pt_fix.py | `--name pt-fD --every 4 --ss 1 --flex --out $LR/cap/pageturn_fDx/_null.mp4` | 747 |
| pageturn_oDx | render_audit/pageturn/render_pt_fix.py | `--name pt-oD --every 4 --ss 1 --flex --out $LR/cap/pageturn_oDx/_null.mp4` | 276 |
| cardtable_f0_c7u_hg45 | render_audit/cardpyr_table/render_cp_fix.py (`cardtable/render_cp_fix.py`) | `--name f0_c7u_hg45 --runs-root $SW_OUT/render_audit/cardpyr_table/sim --every 4 --ss 1 --out $LR/cap/cardtable_f0_c7u_hg45/_null.mp4` | 340 |
| cardtable_f0_o5u_hg45 | same | `--name f0_o5u_hg45 --runs-root $SW_OUT/render_audit/cardpyr_table/sim --every 4 --ss 1 --out $LR/cap/cardtable_f0_o5u_hg45/_null.mp4` | 320 |
| cradle_s2c | cradle_open/tools/render_cradle_open.py (`cats_cradle/render_cradle_open.py`) | `openA_cap $SW_OUT/render_audit/cats_cradle/sim:fd1r $SW_OUT/cradle_open:s2c --stride 2 --out-dir $LR/cap/cradle_s2c/_out` | 600 |

Rows with an `o` / `rr` / `ol` run name are the open-loop controls. Example, end to end:

```bash
source Objects/bimanual/common/env.sh
Rendering/bimanual/capture.sh cardtable_f0_c7u_hg45 $SW_BT/cardtable/render_cp_fix.py --name f0_c7u_hg45 \
    --runs-root $SW_OUT/render_audit/cardpyr_table/sim --every 4 --ss 1 --out $SW_OUT/lab_render/cap/cardtable_f0_c7u_hg45/_null.mp4
Rendering/bimanual/render_all.sh cardtable_f0_c7u_hg45 cardtable close wide
#  -> $SW_OUT/lab_render/videos/cardtable_f0_c7u_hg45_{close,wide}.mp4
```

## Not included

- Renders, captures, PNGs, videos, the web pages and their builders.
- The Blender venv and Blender itself.
- The task jsons of tasks not on the page, and probe / test variants.
- The cluster-queue scripts (`submit_all.sh`, `submit_batch*.sh`, the host guard `render_job2.sh`,
  `render_worker*.sh`). `render_all.sh` does the same chunking and encoding without a queue.
- The original work dir was a separate `lab_render/` folder. Here it is `$LR` (default `$SW_OUT/lab_render`).

## Files

| file | purpose |
|---|---|
| `capture.py` | records a task renderer's geometry per frame (ViewerGL swapped for a recorder, write guards, `--cpu`) |
| `capture.sh` | runs `capture.py` on the CPU at 25 fps for one capture (cwd `String_World_Solver/FEM`) |
| `lab_render.py` | Blender/Cycles render of a capture in the Lab look (bread Lab rig, task json) |
| `render_job.sh` | renders one frame range of one capture / view on one GPU |
| `render_all.sh` | all 130-frame chunks of the given views of one capture, then the encode (replaces the queue scripts) |
| `encode_from1.sh` | PNG sequence -> 25 fps H.264 from frame 1 (used for the page videos) |
| `encode_all.sh` | first-batch encoder of every `png/*_close`, `png/*_wide` (from frame 0) |
| `Objects/bimanual/render_presets/*.json` | 34 task files: close, wide (and cut) views of lockpick, childcap, onesheet, jenga, battery, buckle, keylock, nut, envelope, necklace, sewing, button, pageturn, cardtable, cradle |
