# cats_cradle: cat's cradle with an elastic band (open loop)

This is an elastic-band cat's cradle, not a string one. The loop starts on both thumbs and little fingers.

1. A first pick makes the opening figure: the right index picks the left palmar string.
2. A second pick turns it into Opening A: the left index hooks the right palmar string through the right index loop.

The loop moves only through contact with the hands: no point of it is fixed or scripted. The two hands never overlap
(at most 0.06 mm).

- **The loop.** A soft elastic band: a cloth_stvk ribbon, E 1.5e5 Pa, 1.5 mm wide and thick, 430 vertices.
  - Its rest length is 45 cm. It starts on the hands stretched to 86 cm and is stretched to 107-113 cm during the
    picks: about 2.5x, locally 3.5x.
  - Friction is 0.5 against the hands and 0.3 against itself.
- **Hands.** Every hand link is a kinematic collider. On each hand, six finger links are force-controlled bodies
  capped at 8 N (`common/fc_util.py`): thumb PP + tip, index MP + tip, little finger MP + tip.
- **Control.** Both picks are fixed, planned motions (open loop, no tactile decisions).
  - Every commanded keyframe is checked for exact hand-hand clearance before the scene is written. The minimum
    commanded clearance in s2c is 2.36 mm.

## The run on the page

The run has two stages; stage 2 starts from the end state of stage 1.

| stage | run | what | output dir |
|---|---|---|---|
| 1 | `fd1` | First pick (13 s), as originally generated. Its commanded hands overlapped by up to 7.7 mm. | `$SW_OUT/cats_cradle` (originally a separate `cats_cradle/` workspace folder) |
| 1 | `fd1r` | `fd1` re-simulated with only the middle / ring fingers re-posed where the hands overlapped. These fingers never touch the loop. String, solver settings and every other joint are unchanged. | `$SW_OUT/render_audit/cats_cradle/sim` |
| 2 | `s2c` | Second pick (11 s) from `fd1r`'s last state, then a still hold. | `$SW_OUT/cradle_open` |

**Result: Opening A forms and holds for 4 s**, judged by the ground truth OA1-OA4, which was declared before the run.

- `truth.py`: every saved frame of the last 4 s (t 7.0-11.0 s, 201 frames) passes.
- Contact sequence: Lindex Rpinky Lpinky Rindex Lthumb Rthumb.
- 6 strands cross between the hands, and the index loops cross on the same side.
- Largest cross-strand sag 0.06-0.33 cm over the window (limit 1 cm).

Measured with `stretch.py` and `audit.py`:

| | loop length | median / max edge stretch | other |
|---|---|---|---|
| `fd1r` | 49-107 cm | 2.40 / 3.66 | hand-hand penetration at most 0.058 mm |
| `s2c` | 53-113 cm | 2.47 / 3.48 | closest left-right link gap 3.35 mm; the string never enters a link |

## Commands (`run.sh <step>`, in order)

```bash
# stage 1: fd1 (CPU generate, GPU ~18 min), then fd1r (CPU re-pose + build, GPU ~18 min)
run.sh s1gen     # copies ref/e1 into the stage-1 root, then:
                 # gen_pick.py --name fd1 --ref e1 --ref-t 4.6 --a1 6.58 --tp 4.8 6.2 7.0 8.0 12.0 --t-end 13.0 --pull 0
                 #   --set pinky_PIP=1.5 pinky_DIP=1.3 index_MCP_FE=-0.15 middle_MCP_FE=-0.15 ring_MCP_FE=-0.15 pinky_MCP_FE=0.8
                 #   thumb_CMC_AA=-0.33 thumb_CMC_FE=0.5 --rest-len 45 --hold 1.0 --fold index_PIP=0.6 index_DIP=0.4
                 #   index_MCP_FE=0.8 --curl index_PIP=1.6 index_DIP=1.2 --E 1.5e5 --fc 8
run.sh s1sim     # run_sim.sh fd1 $SW_OUT/cats_cradle
run.sh s1fix     # ns_opt.py --src fd1 --name fd1r ; cradle_resim.py --src fd1 --name fd1r --q <sim>/assets/fd1r_nsq.npy
run.sh s1resim   # run_sim.sh fd1r $SW_OUT/render_audit/cats_cradle/sim
# stage 2: s2c (CPU generate, GPU ~29 min)
run.sh s2gen     # cd cats_cradle && CUDA_VISIBLE_DEVICES= $SW_PY gen_s2.py --name s2c --De 18 -1 -4 --lead 4.5 --back 7 0 -4 --t-back 6.6
run.sh s2sim     # run_sim.sh s2c
run.sh truth     # truth.py $SW_OUT/cradle_open s2c --hold 4.0 --every 1 ; stretch.py ; audit.py ; selfcheck.py ; tubecheck.py
run.sh video     # GL tri-view check video fd1r -> s2c
run.sh capture   # Lab capture (see Video)
```

- `gen_pick.py --ref e1 --ref-t 4.6` locates the left palmar strand from an earlier pick run, `e1`, at t = 4.6 s.
  - That state (`ref/e1/x_2300.npy`, 169 KB) and the two fields it reads from `e1`'s meta (`ref/e1/meta.json`) are
    committed, so `fd1` regenerates without the older runs that led to it.
- `CC_ROOT0` overrides the stage-1 root.

## Solver

The spring build of the solver (`solver_patches/springs.diff`, `$SW_CS_RUN_SPRING`, run in `$SW_SPRING_SRC`) for all
three simulations: dt 2 ms, PCG 1e-4, Newton 4 inner iterations, IPC contact with `mu_max` 0.03.

## Ground truth

`truth.py <root> <run> --hold T` reads only the simulated string and link geometry, never the script. The criteria were
written on 2026-12-01 before the runs (full text in the file header):

- **OA1 anchors.** Walking once round the loop, the fingers it lies on are exactly Lthumb, Rthumb, Lindex, Rpinky,
  Lpinky, Rindex (within 1.5 mm of a link surface).
- **OA2.** Six strands cross between the hands.
- **OA3.** The left index loop went through the right index loop. Both X crossings of the index loops have the left
  strand on the same side in depth.
- **OA4 held.** OA1-OA3 hold at every saved frame of the hold window, and no cross strand sags more than 1 cm.

Other checks:

- `stretch.py`: loop length and stretch per frame against the rest mesh.
- `audit.py`: hand-hand and arm-hand penetration in solver geometry, and the string inside links.
- `selfcheck.py`: same-hand finger-finger penetration.
- `tubecheck.py`: how far the drawn 1.2 mm tube sinks into links.

## Video

1. `render_cradle_open.py` draws what the solver simulated:
   - rigid links as their collider meshes (`/hand/*`);
   - the 12 force-controlled links as simulated envelopes (`/fc/*`);
   - the band as a 1.2 mm tube pushed out of the links;
   - the arms from the IK joints.
2. `lab_render/capture.py` records `fd1r` followed by `s2c` at 25 fps (`--stride 2`): 600 frames, 24 s.
3. `lab_render.py` renders the capture:
   - `../lab_render/tasks/cradle.json` (close) uses a custom front camera (pos [0, 70, 50] cm), because the renderer's own front pass
     sits behind the Lab curtains;
   - `../lab_render/tasks/cradle_wide.json` uses renderer pass 1 at 1.25x field of view;
   - the hands are shaded silver (`silver_rx`) and the band red.
4. The frames are encoded from frame 1. See `../lab_render/README.md`.

## Caveats

- **This is not a real string cat's cradle.** The band stretches like rubber: 45 cm at rest, 107-113 cm in use, about
  2.5x and locally 3.5x.
  - With a nearly inextensible string (E 8e7) the same motion fails, because the loop goes slack and slips off.
  - Those stiff-string attempts are not included.
- Open loop: both picks are scripted, with no tactile feedback.
- `fd1r` differs from the original `fd1` only in the re-posed middle / ring fingers; `fd1` itself is kept as stage 1's
  base.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands, one stage per argument |
| `run_sim.sh` | runs the spring-build solver on `<root>/configs/<name>.json` (root default `$SW_OUT/cradle_open`) |
| `gen_pick.py` | stage 1 generator (`fd1`): loop on thumbs + little fingers, hands draw apart, right index picks the left palmar string; bake, scene config |
| `ref/e1/meta.json`, `ref/e1/x_2300.npy` | reference state of the earlier pick run `e1` read by `gen_pick.py --ref e1` |
| `ns_opt.py` | re-poses the middle / ring fingers per keyframe to remove hand-hand overlap -> `fd1r_nsq.npy` |
| `cradle_resim.py` | builds `fd1r` (motion re-bake, scene config, start state) from `fd1` with the re-posed joints (`--q`) |
| `gen_s2.py` | stage 2 generator (`s2c`): left-index hook path, clearance check, bake, config continuing from `fd1r` |
| `common.py` | stage 2 constants (output roots) and helpers (previous state, joint setting, min-jerk) |
| `geo.py` | exact link-mesh geometry of both arms for planning (FK, signed distances, hand-hand clearance) |
| `ccio.py` | run I/O: string centre line and per-link vertices as the solver had them |
| `anchors.py` | contact sequence of the loop on the fingers (used by `truth.py`) |
| `truth.py` | ground truth OA1-OA4 |
| `stretch.py` | loop length and stretch per frame |
| `audit.py`, `selfcheck.py`, `tubecheck.py` | interpenetration audits (hand-hand, same hand, drawn tube) |
| `render_cradle_open.py` | GL tri-view of `fd1r` -> `s2c` as simulated (input of the Lab capture) |
| `../lab_render/tasks/cradle.json`, `../lab_render/tasks/cradle_wide.json` | Lab-render task files (close, wide) (kept in the shared `../lab_render/tasks/`) |
