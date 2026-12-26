# Insert a letter into an envelope

[Demo 23 · Archived simulation](video.mp4) · [Run review](../../../README.md#task-directory)

The envelope stands in a holder with its mouth up. Its bottom seam is clamped (a prescribed region); the stand itself
is drawn only. The left index finger reaches into the mouth and pulls the front sheet open. The right hand holds the
letter from above, between a force-controlled thumb and the rigid index and middle fingers, and lowers it into the gap.
Then the thumb opens, and the letter's last half drops in by gravity.

The objects have real sizes:
- envelope: 220 x 112 mm, 0.2 mm paper, with a flap and side gussets;
- letter: 200 x 96 mm, 0.3 mm paper.

Both are simulated cloth (membrane + bending). The hands are moving triangle colliders baked from the joint trajectory.
The right thumb's distal link is a separate force-controlled FEM body: it is tied to its IK pose by force-capped springs
(`String_World/solvers/FEM/extensions/bimanual/compliant_hand.py`, K = 1333 N/m, F_max = 2 N).

## Reproduce

Use Python 3.11 and `uv` from the repository root. See [dependencies and run options](../../../../REPRODUCIBILITY.md#reproduce-one-task).

```sh
export SW_OUT="$HOME/string-runs"
export CUDA_VISIBLE_DEVICES=0  # choose an available GPU first
python3 -B tasks/run.py envelope --setup
python3 -B tasks/run.py envelope --check
python3 -B tasks/run.py envelope
```

Use the [`spring` FEM build](../../../BIMANUAL.md#building-the-solver) with the
supplied task geometry, parameters and reference inputs. For a CPU check, add
`--prepare` to all three commands. Expect `envelope/f2.json`.
The full run executes `motion bake scene sim analyze check` in order. Inspect
`render_audit/envelope/pen_f2_fixed.json` relative to the run directory.
Read `envelope/f2_summary.json` for insertion depth and the final fraction inside.

Read `receipt.json` and `logs/` in the printed run directory.

## Reference run: f2 (11.5 s)

- Open loop: one fixed joint trajectory, no tactile decisions. There is no closed-loop policy and no separate
  open-loop control for this task. The thumb's force limit is part of the physics, not a feedback controller.
- The letter's grip patch is prescribed only until step 250 (0.5 s). After that, the pinch holds the letter by friction.
  The thumb opens at 6.44 s.
- Result (from `analyze_envelope.py f2`):
  - The letter ends 100% inside the envelope, 109.6 mm deep, its top edge 11.2 mm below the lip.
  - At the release it was 56% inside, 59.8 mm deep.
  - The mouth opened to a 29 mm gape during insertion.
  - The solver reported no penetration.

## Stages

[run.sh](run.sh) contains the exact stage arguments. Inspect
`python3 -B tasks/run.py envelope --plan` before a long run. The CPU stages
are `motion bake scene`. The launcher provides a fresh `SW_OUT` for each
invocation and uses the same workspace across dependent stages.
For manual reproduction use `bash tasks/daily_life/tactile/envelope/run.sh STAGE` from the checkout root
after [setting the paths](../../../BIMANUAL.md#paths).

## Solver build

This task uses the spring build: `String_World/solvers/FEM` patched with `../String_World/solvers/FEM/extensions/bimanual/patches/springs.diff`, run as
`$SW_CS_RUN_SPRING` with cwd `$SW_SPRING_SRC`. The force-controlled thumb needs its force-capped springs. The original
job ran `envelope/bin/cs_run_spring`, which is byte-identical to that build (same md5).

## Ground truth

`analyze_envelope.py` computes the following for each sampled frame:
- the mouth gape;
- the letter's depth below the lip;
- the fraction of the letter's area inside the pocket (between the two sheets and below the lip);
- the letter's top edge relative to the lip, its largest fold angle and edge strain;
- the envelope's displacement.

It then gives a summary at the key times; `final_inside_pct` is the reference "100% inside".

`analyze_fc.py` reports the thumb tie force and tracking error per phase (about 2.4 N while it holds the letter) and the
letter's creep in the grip.

`check_envelope.py` checks the drawn picture: drawn robot vs envelope and letter, with the force-controlled thumb
drawn as in the fixed renderer. The worst overlap was 0.22 mm, and no frame reached 0.3 mm.

## Display and audit

[Camera and material presets](render_presets/) stay with this task.
The [scene renderer](../../../../Rendering/harness/bimanual/scenes/envelope.py)
and [display stages](../../../../Rendering/harness/bimanual/run.sh) consume saved runs.
Display adjustments do not change the solver geometry or the ground truth.
See [historical presentation notes](../../../../Rendering/harness/bimanual/REFERENCE.md#envelope).

## Caveats (as stated on the page)

- The objects have real sizes.
- The thumb lowers the letter only part of the way: the last half drops in by gravity, after the thumb opens.

## Files

| file | purpose |
|---|---|
| `run.sh` | exact commands of run f2, stage by stage |
| `env_common.py` | layout and meshes (envelope with flap and gussets, letter), shared by all scripts |
| `gen_env_motion.py` | IK of both arms: the left index opens the mouth, the right hand pinches and lowers the letter, then opens and leaves |
| `gen_envelope.py` | the cloth scene, the force-controlled thumb (`--fc`), and the solver config |
| `analyze_envelope.py` | ground truth: depth, inside fraction, gape, folds, strain |
| `analyze_fc.py` | thumb force and tracking error; letter creep in the grip |
| `check_envelope.py` | overlap check of the drawn robot vs envelope and letter (render audit) |
