# necklace: fasten a necklace

The necklace lies in a tray as an open loop. It is one FEM tet body:
- a 3 mm cord;
- a grip tab at each end;
- a ring on the left end and an open hook on the right end.

The two hands hang from above, index fingers pointing down. Each hand pinches one tab between its thumb tip and its
index middle phalanx, and the robot then:
1. lifts the necklace and takes it over the neck of a static mannequin bust (seen from behind);
2. brings the ends round the neck;
3. hooks the clasp behind the neck;
4. lets go and moves away.

Both thumb distal links are force-controlled FEM bodies: they are tied to their IK pose by force-capped springs
(`common/compliant_hand.py`, K = 8000 N/m, F_max = 12 N). The index fingers are rigid. The hands are moving triangle
colliders baked from the joint trajectory.

## The run on the page: f8 (video cut at 18.6 s)

- Open loop: one fixed joint trajectory, no tactile decisions. There is no closed-loop policy and no separate
  open-loop control for this task.
- The tab nodes are held still in the tray until step 900 (t = 1.8 s, five frames before the grasp frame). After
  that, only the pinch holds them. The hands open at step 7450 (t = 14.9 s). The run continues to 21.6 s.
- Result (from `analyze_nk.py f8` and `analyze_fc.py f8`):
  - The clasp is hooked behind the neck and holds after the release. From 14.9 s to 21.6 s the hook stays through the
    ring once, with a captive length of at least 20.1 mm, and the cord loop encircles the neck (winding number 1).
  - In the last second the ring moves 0.23 mm.
  - No necklace node is inside the bust or the tray.
  - The tabs turn in the pinch: by release, 27.8 deg (right) and 25.7 deg (left).

### f8 is a restart chain

f8 continues earlier runs. Each restart keeps the same meshes and re-plans only the motion after the restart step;
`gen_nk_scene.py --restart` links the earlier frames into the new run directory.

| run | hand motion | starts from | part used by f8 |
|---|---|---|---|
| f5 | `ik_f3` | step 0 | steps 0 to 6000 |
| f7 | `ik_f7` (adds `zin_extra=0.45`) | f5 checkpoint, step 6000 | steps 6000 to 7000 |
| f8 | `ik_f8` (adds `ease=1.2`: the pinch force runs down slowly before the hands open) | f7 checkpoint, step 7000 | steps 7000 to 10800 |

The original f5 and f7 ran to step 10200. The checkpoints come every 1000 steps, so f5 only has to reach step 6000 and
f7 only step 7000.

## Commands

Paths come from `../common/env.sh`. Outputs go to `$SW_OUT/necklace`.

```sh
bash run.sh                      # all stages, in order (the whole chain)
bash run.sh motion bake scene_f5 # CPU stages only
```

| stage | command | output |
|---|---|---|
| motion | `gen_nk_motion.py --out ik_f3 --set gap=0.64 xw=10 zcar=27.5 rail=0.1 --thumb-gap 0.28`; the same with `--out ik_f7 --set ... zin_extra=0.45`; and with `--out ik_f8 --set ... zin_extra=0.45 ease=1.2` | `ik_f*/motion.npz` |
| bake | `$SW_FEM/tool/bake_hand_motion.py --motion ik_fX/motion.npz --out asset_ik_fX` for f3, f7, f8 | hand colliders + keyframes |
| scene_f5 | `gen_nk_scene.py f5 --asset asset_ik_f3 --fc --inner 20 --fmax 12 --K 8000 --mu-fc 1.0 --mu-hand 1.0` | `f5.json`, `f5_meta.json`, `f5_v0.npy`, `asset_ik_f3/{f5_*,fc_f5/}` |
| sim_f5 | `$SW_CS_RUN_SPRING f5.json` (cwd `$SW_SPRING_SRC`; GPU, about 64 min for the full 10200 steps) | `f5/`, incl. `ckpt_x_6000.npy` |
| scene_f7 | the same as scene_f5 with `f7 --asset asset_ik_f7 ... --restart f5:6000` | `f7.json`, ... |
| sim_f7 | `$SW_CS_RUN_SPRING f7.json` (about 15 min) | `f7/`, incl. `ckpt_x_7000.npy` |
| scene_f8 | the same as scene_f5 with `f8 --asset asset_ik_f8 ... --restart f7:7000` | `f8.json`, ... |
| sim_f8 | `$SW_CS_RUN_SPRING f8.json` (about 10 min) | `f8/` |
| analyze | `analyze_nk.py f8`; `analyze_fc.py f8` | `logs/f8_analysis.txt`, `f8_trace.npy`, `f8_fc.npz` |
| check | `check_nk.py f8 4 fixed` | `$SW_OUT/render_audit/necklace/pen_f8_fixed.json` |
| render | `render_nk_fix.py --name f8 --every 2 --tmax 18.6 --out ...` (EGL GPU) | tri-view mp4 |

`NK_GATE` must stay unset. It selects a different clasp variant (spring gate), which these runs do not use.

## Solver build

This task uses the spring build: `String_World_Solver/FEM` patched with `../solver_patches/springs.diff`, run as
`$SW_CS_RUN_SPRING` with cwd `$SW_SPRING_SRC`. The original jobs ran `necklace/cs_run_spring`, which is byte-identical to
that build (same md5).

## Ground truth

`analyze_nk.py` computes the following for each saved step:
- signed crossings of the hook's centre line through the ring's hole (1 = hooked through);
- the captive length (how far the ring must slide along the hook to come off);
- the ring-to-hook-apex distance and the hook-to-ring clearance;
- the winding number of the cord loop about the neck axis;
- necklace nodes inside the bust or tray.

After the release it summarises the hold and the drift.

`analyze_fc.py` gives the thumb force and tracking error (`compliant_hand.read_run`). It also gives each tab's slip
and rotation relative to the rigid index middle phalanx; this is the source of the page's "about 27 deg".

`check_nk.py` checks the drawn picture: drawn robot vs necklace, tray and bust. The worst link-object overlap was
0.35 mm, at 2.4 s (left index MP vs necklace). Some sampled frames (every 4th frame) reach 0.3 mm or more: 12 for
the left index MP and 16 for the right index MP, starting at 1.8 s, just after the grasp. None goes above 0.35 mm.
The only larger overlap is the arm-arm one from 18.7 s (see Caveats).

## Video

The Lab video was made with the shared pipeline in `../lab_render/` (see its README):
1. `capture.py` recorded the draw calls of `render_nk_fix.py`, cut at `--tmax 18.6`, on the CPU at 25 fps
   (466 frames).
2. `lab_render.py` (Blender/Cycles) rendered them with `../lab_render/tasks/necklace.json` (close view) and
   `../lab_render/tasks/necklace_wide.json` (wide view).
   These are identical to `../lab_render/tasks/necklace.json` and `necklace_wide.json`.
3. The frames were encoded at 25 fps from frame 1, because frame 0 holds the renderer's warm-up pose.

```sh
source ../common/env.sh
../lab_render/capture.sh necklace_f8 $SW_BT/necklace/render_nk_fix.py --name f8 --tmax 18.6 --every 2 --ss 1 --out $SW_OUT/lab_render/cap/necklace_f8/_null.mp4
../lab_render/render_all.sh necklace_f8 necklace close wide     # GPU; -> $SW_OUT/lab_render/videos/necklace_f8_{close,wide}.mp4
```

## Caveats (as stated on the page)

- The tab turns about 27 deg in the pinch.
- The video stops at 18.6 s. After the release the two arms return, and from 18.7 s their link4 meshes overlap by up
  to 2.55 mm. This is a flaw of the arm trajectory, not of the clasp.
- The clasp is about 4x a real one (ring hole 20 mm). The neck is 0.7x (84 mm across). See `nk_scene.py`.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands of the f5 -> f7 -> f8 chain, stage by stage |
| `nk_scene.py` | geometry (necklace with ring, hook and tabs; tray; bust), layout `P`, the tab path, the solver block |
| `nk_ik.py` | shared IK pieces (pinch frame on the index middle phalanx); a verbatim copy of the needle task's `ndl_ik.py` |
| `gen_nk_motion.py` | IK of both arms along the tab path (`--set` layout overrides, `--thumb-gap`) |
| `gen_nk_scene.py` | the scene and solver config; force-controlled thumbs (`--fc`); restarts (`--restart run:step`) |
| `analyze_nk.py` | ground truth: hooked-through, captive length, winding about the neck, penetration, hold after release |
| `analyze_fc.py` | thumb force, tracking error; tab slip and rotation in the pinch |
| `check_nk.py` | overlap check of the drawn robot vs necklace, tray and bust (render audit) |
| `render_nk_fix.py` | fixed tri-view renderer used for the Lab capture (`--tmax`) |
| `../lab_render/tasks/necklace.json`, `../lab_render/tasks/necklace_wide.json` | Lab render task files: close and wide cameras, materials (kept in the shared `../lab_render/tasks/`) |
