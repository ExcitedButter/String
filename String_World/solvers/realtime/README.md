# Real-time requirements

[Results for all six tasks](../../../README.md#real-time-requirements) · [Run the reduced cases](../../harness/realtime/README.md) · [Reference timings](TIMING.md)

The six cases run the original MPM task scripts, FEM `cs_run` or AERO
`aero_run`. The measurements use the supplied motion and the complete
trajectory on one H100 80 GB per run. They exclude recorded playback
and experimental execution backends. **Bread and harp met 30 Hz at the
listed resolutions.** The inputs below change discretization and, in some
cases, the integration step. These timings apply only to those settings.

## Timing

Each complete 30 Hz interval has 33.333… ms. A pass requires all intervals,
the proportional final remainder and the task checks to pass. We exclude
startup, rendering, sound synthesis and the first MPM interval. The clocks
measure different parts of the original programs.

- Bread and snow use successive particle outputs. They include motion,
  collision updates, simulation, readback, in-loop diagnostics and saving.
  Bread uses a monotonic timestamp at each PLY open. Snow uses filesystem
  modification times, so its times are estimates rounded to milliseconds.
- Water uses the synchronized batches in `log.csv`. Each interval cost is
  the recorded mean milliseconds per step times the number of steps.
  The recorded mean has four decimal places. Saving particles is separate.
- FEM uses `stats.csv`. AERO uses the coupled `total_ms` in `ledger.csv`,
  with the shell time counted once. A step crossing a 30 Hz boundary is
  charged in full to the first boundary it crosses. Partial tails are
  checked separately and excluded from full-interval means and maxima.

For the reference recipes, run `python3 -B tasks/run.py --realtime --list`
and `python3 -B tasks/run.py TASK --realtime`. The reference grid and
step clock are retained there. Only water and snow support `--per-cell`.
The [reduced recipes](../../harness/realtime/README.md) are separate so
the published tasks keep their original defaults and acceptance checks.

## Bread tear

The [tear recipe](../../../tasks/daily_life/bread/tear.json) runs
[`run_tear.py`](../MPM/run_tear.py) with `--n-grid 40` and
`--dt 0.0004761904761904762`. Each motion frame takes 70 steps.
There are 1,018 particles in a 40³ grid with 25 mm cells. Grid-dependent
sampling and damage length follow the original code. The longer step
overrides the default CFL-based choice. Each 40³ run passed all five tear
checks, produced two major fragments and saved 335 states. The full
128³ task uses 33,552 particles.

| Grid | Particles | Steps/frame | Mean (ms) | Worst (ms) | Late |
| --- | ---: | ---: | ---: | ---: | ---: |
| 40³ | 1,018 | 70 | 24.22 | 28.03 | 0/334 |
| 40³ repeat | 1,018 | 70 | 24.14 | 28.35 | 0/334 |
| 40³ repeat | 1,018 | 70 | 25.03 | 29.08 | 0/334 |
| 52³ | 2,241 | 80 | 28.63 | 33.30 | 0/334 |
| 52³ repeat | 2,241 | 80 | 28.37 | 37.44 | 3/334 |

At 52³ the repeat missed three deadlines. Increasing the step to 1/2,280 s
(76 steps/frame) also broke the fragment attachment check. We kept the
40³ setting for the headline result. It is a tested configuration, without
a claim that it is the largest possible one.

## Water pour

The [robot pour](../../../tasks/daily_life/cell_culture/pour/run_pipette.py)
keeps the original cup colliders, surface tension, prescribed motion and
APIC-to-FLIP switch. The settings are `--dx 0.0075 --per-cell 2 --substeps 1`.
The initial 54 × 37 × 48 domain becomes a **54³ grid** in
[`set_parameters_dict`](../MPM/mpm_solver_warp.py) when the material is
loaded. Spacing between seeded particles is 3.75 mm. At one substep per
native tick, the solver takes 352,000 steps of 62.5 µs in 22 seconds.

All 659 measured batches were late. The fastest took 307.17 ms. All 736
particles stayed active, with 732 in the beaker and four outside both
containers at the end. The [cup check](../../harness/measurements/cup.py)
found no below-rim escapes in 661 saved states. Initially 23 particle
centres overlapped tube material. The coarse grid sets both walls to
15 mm. The checks use the saved poses. They cannot establish continuous
containment or equivalence to the full-density run.

## Snowball

The [hold motion](../../../tasks/daily_life/snowball/scene.json) runs
[`run_snowball.py`](../MPM/run_snowball.py) with an 84³ grid, two samples
per cell axis, 14,134 particles and 2,168 hand boundary spheres. The
explicit step is 1/5,520 s (184 substeps per motion frame). The original
hand clearance calculation runs every third frame.

The full run saved 1,977 states and passed all 15 motion and material
checks. The median height of the 3,147 picked particles rose
89.65 mm from frame 1,664 to 1,694. Their median y position changed
by −99.96 mm from frame 1,694 to 1,754. This measures the actual
lift and carry separately from the final placement test.

All 1,976 intervals were late. The median interval ending on a hand
clearance update was about 1,184 ms. Even the fastest interval without
that update took about 95 ms. These are output-to-output measurements,
including diagnostics and file writes.

## Harp

Stock FEM uses the [harp performance](../FEM/app/config/harp_play.json)
with all 47 strings. Each original group of ten segments becomes one,
rounding up and keeping at least four nodes. This gives 4–27 nodes per
string and 807 in total. Audio capture is off. The 11,270 steps of 2 ms
span 22.54 s, with contact on 1,147 steps. All 94 endpoints stayed fixed
in the 11 snapshots. There were no iteration caps, prescribed hits or
inversion-limited steps.

| Run | Mean (ms) | Worst (ms) | Late | Tail (6.67 ms budget) |
| --- | ---: | ---: | ---: | ---: |
| Measured | 18.05 | 28.15 | 0/676 | 2.53 ms |
| Repeat | 17.87 | 27.91 | 0/676 | 2.50 ms |
| Repeat | 17.84 | 27.81 | 0/676 | 2.50 ms |

## Card shuffle

The original [FEM deck](../FEM/app/config/hand_shuffle_phys.json) is
reduced to 54 deformable cards × 10 vertices, 540 vertices and 432
triangles in total. Both grips and all four hand colliders remain active.
The two held columns release at 0.90 and 1.10 s. We used the stock
executable with a 4 ms step, 1,815 steps and 364 saved states. The measured
card and plane inputs use one inner Newton iteration per active-set update
and enable penetration checks. The preparation command records the
settings in `scene.json`.

The [clearance test](../../harness/realtime/deck.py) checked 520,884 card
pairs across the saves. The closest gap was 0.100132 mm and the final
stack had all 54 layers with ten changes of side. All 217 full intervals
missed 30 Hz. The last 26.67 ms of motion took 132.61 ms.

## Paper plane

The original [AERO rig](../AERO/app/config/aero/teaser_rig_h100.json)
drives a 168-vertex, 286-triangle folded dart with the original grip
poses. The adaptive air grid uses levels 1–3, one particle per seeded cell
and a finest spacing of 15.625 mm. The measured range is 333,312–487,424
leaf cells and 20–27,167 air particles. Four outlet cells sample the jet.

The stock CFL policy selected 0.5 ms steps for the requested 5 ms
output interval. The run completed 4,800 coupled steps in 2.4 s of
simulated time. The strict coupling, throw and glide checks passed.
Flight lasted 1.085 s with a glide ratio of 3.407. Every one of the 72
full intervals missed 30 Hz. Both the card and plane timings come from
the saved stock runs, rechecked against the generated reduced inputs and
the complete original step records.
