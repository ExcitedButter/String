# Extract a block by touch

[Demo 24 · Reference video](video.mp4) · [Run review](../../../README.md#task-directory)

The tower has 16 layers of three 135 × 45 × 27 mm blocks (FEM solids) on a table. In each candidate layer (8, 6, 10, 4, 12),
one of the three blocks is 1 mm thinner and carries no load. Which one is drawn from `--seed`. The policy never reads the
seed, the block thicknesses or any block pose.

The policy knows four things:
- the nominal tower geometry;
- a library of open-loop IK plans for the centre block of each candidate layer (`lib/L<layer>/motion.npz`: one index
  finger pokes, the other hand pinches, pulls, carries down and releases);
- its own commands;
- the tie forces of the force-controlled fingertip links (`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`, no pads, tare removed).

It runs on [`SegmentRunner`](../../../../String_World/harness/fem/segments.py). Decisions only shorten, reverse or re-scale
the plans:

1. **Probe.** The poking index tip has a 1 N force cap and is driven 7 mm into the block's end face.
   - Push force ≥ 0.75 N: the block is load-bearing. The plan is played backwards and the policy moves to the next candidate.
   - Otherwise the block gave way: it is loose.
2. **Poke.** The rest of the push follows. Reaching the force limit on the way means jammed, and the hand backs off.
3. **Pull.** The pull runs in 0.5 s segments. The thumb force setting adapts to the slip ratio T/N. If the resisting force
   exceeds the abort level, the pull is reversed and the hand lets go.
4. **Set down.** After the carry the hand descends until the supporting fingers feel the table, then rolls the block off.

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py jenga --setup
python3 -B tasks/run.py jenga --check
python3 -B tasks/run.py jenga
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `render_audit/jenga/resim/lib/L*/motion.npz`.
The full run executes `lib closed open` in order. Inspect
`render_audit/jenga/resim/runs/c9r/episode.json` and `render_audit/jenga/resim/runs/o9r/episode.json` relative to the run directory.
Compare closed and fixed pushes using the two episode records and evaluation logs.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run: `jenga/c9r`

`c9r` uses seed 9. The hidden loose blocks are the centres of layers 8 and 4. The run is a re-simulation in which the hand
lifts 6 cm before each park move (`gen_jenga_motion3_lift.py --park-lift 6`). It covers 68.7 s of simulation in 70 segments
and took 98 min on one GPU.

- **Policy:** probe forces 0.29 / 1.06 / 1.07 / 0.27 / 1.09 N on layers 8 / 6 / 10 / 4 / 12. The verdicts were loose /
  tight / tight / loose / tight, so it extracted layers 8 and 4.
- **Ground truth** (`eval_loop.py c9r`):
  - The blocks that left the tower are `b08_1` and `b04_1`, both really out.
  - No tight block was extracted or displaced by more than 3 mm.
  - The rest of the tower drifts at most 9.15 mm and no block fell, so the tower is STANDING.
- **Open-loop control `o9r`:** the same seed and candidate order, with fixed full-depth pokes, a fixed 2.5 N thumb and no
  abort (`--n-extract 2 --max-cands 2`).
  - Layer 8's block comes out.
  - Layer 6's load-bearing block is shoved 5.2 mm, and the controller counts it as extracted.
  - The tower stands (5.2 mm drift).

Page summary:
- **Result:** both loose blocks are out, all 5 probes were judged right, and the tower stands (9 mm drift).

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py jenga --plan` before a long run. The CPU stages
are `lib`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/jenga/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Scene data

- `data/block.msh`: the block tet mesh, from `jenga/asset_jenga_static/block.msh`.
- `data/settled_loose10.json`: settled z range of each layer, a planner input.
- `data/fourc_template.json`: the scene template.
  - It is a reduced copy of `$SW_OUT/fem_spring/jenga_fc4/fourc.json`, which `fem_spring/jenga_fc4/gen_jenga_fc.py` makes
    from a baked hand motion.
  - It keeps only what `run_jenga_loop.py` reads: the materials, planes, contact, newton, linear solver and logging blocks,
    and the 48 tower blocks.
  - The block mesh path is stored relative to `data/`.
  - `make_template.py` rewrites it from that source. It is a helper added for this repository; the original runner read
    `fourc.json` directly.

## Solver

The spring build of the FEM solver (`String_World/solvers/FEM/extensions/bimanual/patches/springs.diff`): `$SW_CS_RUN_SPRING` (originally
`fem_spring/src/build/release/cs_run`), run with cwd `$SW_SPRING_SRC`.

## Ground truth

`eval_loop.py <name>` reads the simulated block poses after the episode (the policy never sees them). It reports:
- the hidden loose slots;
- per candidate: the probe force, the policy's verdict, how far the block really moved, and the pull and set-down data;
- which blocks left the tower;
- the drift of the rest of the tower and any fallen blocks;
- the check: extracted blocks really out, tight blocks extracted, tight blocks displaced by more than 3 mm.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/jenga.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#jenga).

## Caveats (as on the page)

- The run was re-simulated with the hand lifted 6 cm before each move.
- While a block tumbles, the left hand's edge still dips up to 1.5 mm below the table. This is in the IK plan: the
  library's lowest table clearance is −1.4 mm for L4/L6.
- Extracted blocks can come to rest on their edge, and the set-down did not feel the table (`eval_loop.py`: "no touch
  felt").

## Files

| File | Purpose |
|---|---|
| `run_jenga_loop.py` | Episode runner: closed-loop policy (probe / poke / pull / set down) and the open-loop control |
| `eval_loop.py` | Ground truth of an episode from the simulated block poses |
| `gen_jenga_motion3_lift.py` | Open-loop IK planner for one candidate layer (poke, pinch, pull, carry, release; `--park-lift`) → `lib/L<layer>/motion.npz` |
| `check_lib_table.py` | Deepest point of any drawn hand/arm link below the tabletop over each library plan |
| `audit_jenga.py` | CPU interpenetration audit of a rendered run |
| `make_template.py` | Rewrites `data/fourc_template.json` from `fem_spring/jenga_fc4/fourc.json` (added for this repository) |
| `data/fourc_template.json` | Scene template: materials, contact and solver settings, 48 tower blocks |
| `data/block.msh` | Block tet mesh |
| `data/settled_loose10.json` | Settled z range of each layer (planner input) |
| `run.sh` | Exact commands: library, closed/open episodes, capture/render, audit |
