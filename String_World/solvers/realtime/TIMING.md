# Interpreting native solver timings

The real-time factor (RTF) is simulated seconds divided by measured wall
seconds. An RTF of 0.01 means 100 seconds of work per simulated second.
`meets_average_rate` requires RTF ≥ 1. Individual steps can still be late.
Rendering, a paced display, control latency and device startup are outside
this metric. `elapsed_seconds` in the receipt covers the entire task command
sequence, including setup inside those commands, saves and checks.

| Scene | Source of `receipt.json` timing | Interpretation |
| --- | --- | --- |
| Water | `comparison.json` from the synchronized MPM log | 660 source intervals. Each cost is a mean over a batch of steps. |
| Snow, bread | The stock runner's complete loop in `logs/01.log` | Includes frame saves. Uses the nominal 30 Hz motion clock because the solver rounds the substeps per frame. |
| Shuffle, harp | `timing.json` from FEM step statistics | Per-step budget checks. Harp audio is synthesized offline. |
| Paper plane | `timing.json` from the coupled AERO run | Counts the shell and air solve together. |

A completed timing and a passed physical experiment are separate outcomes.
Read `status`, `error` if present and the stage logs. Only a finished solve
can produce a complete native timing. A failed physical gate still fails the
task. Preparation, video playback and recorded states never qualify.

## Single RTX 5090 measurements

The [STRING paper](https://arxiv.org/abs/2611.39251) reports mean step
costs over the first five minutes of each experiment in its *Cost per step*
table. The last column below divides that cost by the simulated step length.
The time steps in the paper are rounded. These measurements apply to the
paper scenes, which can differ from the current task variants.

| Paper experiment | Simulated step (ms) | Measured cost (ms) | Wall seconds per simulated second, approximately |
| --- | ---: | ---: | ---: |
| Harp strings | 2 | 38.5 | 19.3 |
| Snowball | 0.049 | 1.53 | 31.2 |
| Water | 0.021 | 1.25 | 59.5 |
| Card shuffle | 2 | 355 | 177.5 |
| Bread tear | 0.035 | 7.61 | 217.4 |
| Paper plane, coupled | 0.128 | 102.7 | 802.3 |

The [water task configuration](../../../tasks/daily_life/cell_culture/pour/configs/pour.json)
identifies a separate RTX 5090 run with surface tension. Its
[saved summary](../../../tasks/daily_life/cell_culture/pour/out/run/run.json)
records 2,317.29 s of synchronized compute for 22 s at 160,344 particles,
or **105.33 wall seconds per simulated second**. All 660
[logged intervals](../../../tasks/daily_life/cell_culture/pour/out/run/log.csv)
missed their compute budget. Even the fastest interval averaged 1.4374 ms
per step against a 0.02083 ms budget. The two water experiments do not
isolate the cost of surface tension. The paper's bread scene has
about 903,000 particles. The [managed tear task](../../../tasks/daily_life/bread/tear.json)
uses a 128³ grid with 33,552 particles.

## Why particle count alone is a poor speed predictor

There is no reduced-density RTX 5090 timing in these records. The
[MPM step](../MPM/mpm_solver_warp.py) launches
[`zero_grid`](../MPM/mpm_utils.py) over the whole grid, regardless of particle
count. Clearing one mass and two three-component vectors writes seven
32-bit values per node. The following workload stays fixed even at the
lowest particle count.

| Task | Grid nodes | Steps per simulated second | Logical writes for grid clearing alone |
| --- | ---: | ---: | ---: |
| Water | 244³ | 48,000 | 19.52 TB |
| Snow | 192³ | 682 × 30 | 4.05 TB |

The [water task](../../../tasks/daily_life/cell_culture/pour/run_pipette.py)
reports a 244 × 134 × 213 box before loading the material. The pinned
[`set_parameters_dict`](../MPM/mpm_solver_warp.py) then resets all three
dimensions to `n_grid` and allocates cubic grid arrays. The table counts
the nodes reached by `zero_grid` after this reset.

For scale, [NVIDIA lists 1.792 TB/s of memory bandwidth for the RTX 5090](https://www.nvidia.com/en-us/geforce/news/rtx-50-series-graphics-cards-gpu-laptop-announcements/).
Caching and compression can change actual traffic. These logical byte counts
illustrate the fixed work and cannot establish a hardware speed limit.
Grid updates, contact and particle transfers also take time. Use the
[same benchmark](README.md) at both densities on the target device.

## H100 particle-count comparison

These measurements used the native tasks on a shared NVIDIA H100 80GB
host with Warp 1.16.0. They are separate from the RTX 5090 experiments.
The reference range uses three existing full-density water runs on the
same host. Results include stalls during the measured loop and can vary
with device load.

### Water with surface tension

Each run advanced 22 s in 1,056,000 steps. The median is taken over 660
intervals, using the mean step cost in each interval.

| Per axis | Particles | Compute (s) | Wall s per simulated s | Median interval mean (ms/step) | Water in beaker at the end |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 160,344 | 1,879.99–1,898.10 | 85.45–86.28 | 1.773–1.792 | 99.928–99.938% |
| 1 | 20,020 | 1,326.85 | 60.31 | 1.198 | 99.890% |

Reducing the particle count to one eighth gave a **1.42–1.43×** speedup. All 660
intervals still exceeded their budgets in each run. The first interval
at the lower density took 64.50 s. Even the fastest interval averaged
1.1644 ms per step, against a budget of 0.02083 ms.

The lower-density run had 39.059 mL in the beaker from an initial 39.102 mL.
No below-rim exit was detected in either density at the saved times. Comparing
the fraction inside the moving beaker at the same 920 observation times gives
more detail. With fewer particles the beaker reached 50% of the initial
volume about 58 ms later. The maximum gap in the fraction inside the beaker
was 18.9–19.0 percentage points against each full-density run. For comparison,
the three full-density runs differed from one another by at most 0.48
percentage points. Nearly identical final fractions can hide substantial
differences during the pour.

### Snowball

These runs all used 1,977 motion frames, 682 substeps per frame, a 192³
grid and 2,168 hand collision spheres. Loop times include frame writes.
The reference pair comes from the [previous task checks](../../../SAFETY_CHECK.md).
The second reference saved additional checkpoints. The particle sampler
rounded the initial mound to about 2.98–3.00 L across the three settings.

| Per axis | Particles | Loop (s) | Wall s per nominal s | Native checks | Net lift (mm) | Carry along y (mm) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 570,518 | 5,444.6 | 82.62 | 14/15 | 0.89 | 0.00 |
| 3, checkpoints | 570,518 | 5,428.0 | 82.37 | 15/15 | 99.29 | −101.74 |
| 2 | 168,868 | 3,057.2 | 46.39 | 15/15 | 98.07 | −101.24 |
| 1 | 21,199 | 2,242.3 | 34.03 | 15/15 | 0.55 | 0.00 |

The motion comparison follows each run's
own picked particles through frames 1,664–1,754. It measures the change
in their median height during the final lift and median y during the carry.
The median coordinates of the hand collision spheres rose 92.82 mm and
then moved −100 mm along y in every run.

With two particles per axis the final lift and carry closely matched the
successful reference. The loop was **1.78×** as fast as the full-density
run without extra checkpoints. With one particle per axis it was **2.43×**
as fast. Both were far below real time.

At one particle per axis the selected snow rose at most 12.50 mm and
settled back before the carry. Its median y stayed still during the carry.
The original S3c check compares the largest fragment's final displacement
with the target. Its 72.0 mm error passed the 100 mm tolerance. That
endpoint check alone cannot establish that the hands carried the snow.
The two reference outcomes also show that equal sampling does not guarantee
the same grasp. There is one trial at each reduced density, so these
results describe individual motions and do not estimate a success rate.
