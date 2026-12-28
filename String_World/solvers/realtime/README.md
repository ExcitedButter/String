# Real-time requirements

See [the six measured configurations](../../../README.md#real-time-requirements).
Each row describes a measured run on one NVIDIA H100 80 GB. The results apply
to the listed resolutions and time steps. They set no upper bound on particle
count and make no claim of full-resolution fidelity. The last two runs use
specialized CUDA extensions built against the pinned FEM and AERO libraries.
[Build, run and check them](../../harness/realtime/README.md) separately from
the regular task variants.

## Timing

Each complete 30 Hz frame has a budget of 1/30 second. A frame is late if
it exceeds that budget. The mean, maximum and late count cover the same frames.
Timing excludes setup, file output, rendering and audio.

- **MPM** uses synchronized wall time on the 30 Hz motion clock. The first
  frame advances the simulation and warms up the GPU. Timing covers the
  rest of each trajectory.
- **FEM and AERO** use recorded solver step times. Each frame includes the
  steps through the next 1/30-second boundary. The harp run covers 22.54 s,
  with a partial final frame timed separately. The [timing checks](../../harness/realtime/README.md)
  cover all 7.26 s of card shuffling and all 2.40 s of paper flight and
  landing. The shuffle has 217 complete frames. Its last partial frame is
  checked separately and excluded from the mean and count.

## Settings

The experimental MPM drivers use Warp 1.16, CUDA graphs and active grid
tiles. They sample twice along each cell axis. The transfer, grid velocity,
capillarity, contact and tile recycling kernels use 64 threads per block
where applicable. Other launches retain their original block sizes.
The reduced MPM and harp runs used separate experimental drivers.
`tasks/run.py --realtime` uses the [native settings](TIMING.md).

- **Bread tear** uses a 52³ grid, 2,241 particles and 214 substeps per frame.
  The damage model uses the reference softening length. The knife-cutting
  clip in the overview is a separate scene.
- **Water pour** uses a 54³ grid, 736 particles and 7.5 mm cells. The
  source motion clock maps to a repeating sequence of 268, 266 and 267
  substeps at 8,010 steps per second. The 660 frames span 22 s exactly.
- **Snowball** uses an 84³ grid, 14,134 particles and 184 substeps per
  frame (181.16 µs each). The driver skips hand spheres outside each
  grid node’s reach over the next frame.
- **Harp** uses the stock FEM executable with all 47 strings and 807 nodes.
  Each string uses one segment for every 10 original segments, rounded
  up, with at least four nodes per string. The outer step is 2 ms.
  Audio capture is off.
- **Card shuffle** uses 54 deformable cards, each with a 2 × 5 mesh, two
  held columns and a 4 ms step. The deck has 540 vertices and 432 triangles.
  Both hands and both thumbs follow the supplied motion. The two grip
  columns release at 0.90 and 1.10 s.
- **Paper plane** uses a 168-vertex folded dart and a moving, graded
  176 × 112 × 80 air grid (1,576,960 cells). The two-way solve advances up
  to 5 ms at a time. The flight took 480 coupled steps with no split
  intervals. Air particle counts ranged from 4,748 to 16,815.

## MPM and harp runs

| Run | Mean ms/frame | Worst ms/frame | Late frames |
| --- | ---: | ---: | ---: |
| Bread tear | 25.72 | 31.43 | 0/334 |
| Bread tear repeat | 25.91 | 31.29 | 0/334 |
| Water pour | 27.33 | 31.77 | 0/659 |
| Water pour repeat | 26.91 | 30.97 | 0/659 |
| Snowball 84³ | 27.57 | 32.79 | 0/1,976 |
| Snowball 84³ repeat | 27.55 | 32.51 | 0/1,976 |
| Snowball 80³ | 25.99 | 31.50 | 0/1,976 |
| Snowball 80³ repeat | 26.07 | 31.15 | 0/1,976 |
| Harp | 17.87 | 27.91 | 0/676 |
| Harp repeat | 17.84 | 27.81 | 0/676 |

Both bread runs passed all five tear checks and produced two major
fragments. On the same 52³ grid the default 256-thread launches missed
5 of 334 deadlines. At 54³ with 64 threads, one frame took 35.45 ms.

Both water runs used a 54³ solver grid after material initialization.
The 54 × 37 × 48 box in the startup log precedes the grid allocation
in `set_parameters_dict`. The [cup check](../../harness/measurements/cup.py)
counts particle centers below the moving rim. All 736 ended in the beaker.
Across 661 sampled states per run we detected no exits below either rim.
At initialization 23 particle centers overlapped the tube wall or floor.
Compared with the three [full-density runs](TIMING.md#water-with-surface-tension), the
beaker first reached half the water five motion frames later. The largest
difference in the fraction inside at matching frame indices ranged from
29.8 to 30.2 percentage points across the six comparisons.

Both harp runs completed 11,270 steps with contact on 1,147 steps.
All 94 string ends stayed fixed at the 11 saved states. The partial
tail took 2.50 ms in each run against a 6.67 ms budget.

### Snowball motion

The snow driver accumulates particle mass and momentum on the grid in
double precision, then casts the sums back to single precision before
normalization. While the GPU advances a frame, the CPU prepares the next
prescribed hand pose and collision bounds. Each boundary update still
precedes its own frame.

The snow timing includes hand kinematics, boundary updates, grid and
particle steps, synchronization and particle readback. Offline diagnostics
use hand clearance values from the same prescribed joint trajectory.
Two native reference runs gave identical clearance arrays. The driver
recomputes the snow motion from the initial mound.

The [native motion comparison](TIMING.md#snowball) follows the median
position of the picked particles. Lift is the change in height from
frame 1,664 to 1,694. Carry is the change along y from 1,694 to 1,754.

| Measurement | Lift (mm) | Carry along y (mm) |
| --- | ---: | ---: |
| Hand collision spheres | 92.82 | −100.00 |
| Snowball 84³ | 89.84 | −100.06 |
| Snowball 84³ repeat | 89.92 | −100.01 |
| Snowball 80³ | 105.54 | −100.19 |
| Snowball 80³ repeat | 105.54 | −100.19 |

All four runs passed the 15 native checks. Each repeat used a different
H100. At 84³ the final particle states differed slightly. The final
aspect ratios were 1.81 and 1.80 against a limit of 2.0. The final
displacement errors were 93.96 and 93.92 mm against a 100 mm limit.
That check compares the largest fragment at the end with the initial
pickup, over a longer interval than the carry in the table.

At 80³ with 12,180 particles and 180 substeps per frame, final particle
positions and velocities were byte-identical across the two runs.
The aspect ratio was 1.23 and the displacement error was 62.18 mm.

We also tested single-precision accumulation. The 81³ grid at 193
substeps missed roundness on repeat. At 84³ and 200 substeps, both
runs met every deadline but the repeat missed the displacement and
roundness limits. At 56³ a run passed all 15 checks while the picked
snow moved less than 1 mm vertically and along y between frames 1,664
and 1,754. We therefore report the pickup and carry motion separately.

## Complete extension runs

| Run | Steps | Mean ms/frame | Worst ms/frame | Late frames | Partial tail |
| --- | ---: | ---: | ---: | ---: | ---: |
| FEM shuffle | 1,815 | 13.13 | 28.45 | 0/217 | 8.81 ms |
| FEM shuffle repeat | 1,815 | 13.20 | 28.66 | 0/217 | 8.84 ms |
| FEM shuffle rebuild | 1,815 | 13.21 | 28.53 | 0/217 | 8.85 ms |
| AERO plane | 480 | 23.94 | 29.26 | 0/72 | — |
| AERO plane repeat | 480 | 23.89 | 28.90 | 0/72 | — |
| AERO plane rebuild | 480 | 24.02 | 26.70 | 0/72 | — |

The overview uses the first run for each task. The shuffle tail had a
26.67 ms budget. Timing includes the first step, graph creation during
stepping, target updates, contact, air, coupling, convergence checks
and the synchronized readback. All three runs per scene produced
byte-identical card position arrays, plane surfaces and plane mass-center
traces on this system.
Roundoff during contact can change the trajectory on a different build.
Check the geometry and flight on every new build.

### Card shuffle

The [shared shell step](shell/step.cuh) uses the solver's scene builder,
mass, materials, targets, hinge data, StVK derivatives and continuous
collision routines. It assembles the double precision system directly into
GPU tiles. Each Newton direction is followed by a line search, continuous
collision detection, an active set update and a multiplier update.
CUDA conditional graphs keep the iterations on the device. Both extensions
reject unconverged linear solves, iteration caps and penetration.

The [card driver](shell/shuffle.cu) uses one block per card in the
block-Jacobi PCG preconditioner. The [friction Hessian](shell/forces.cuh)
retains three quarters of the IPC radial correction to the tangential upper
bound. The friction energy and gradient still use the original law.
The solver starts each step from the previous positions. The largest
recomputed squared preconditioned residual ratio was 9.999 × 10⁻⁵
against a 10⁻⁴ limit. There was contact on 988 steps.

The [independent mesh check](../../harness/realtime/deck.py) tested all
520,884 card pairs across 364 saves. The minimum mid-surface gap was
0.10016 mm against a 0.10 mm requirement. The smallest distances to
the hand meshes and support plane were 0.05059 and 0.05040 mm against
a 0.05 mm requirement. The largest principal stretch change from the first
save was 0.028%. Hand and grip positions agreed with the prescribed motion
to within 8 nm. A vertical line through the median card center
crossed all 54 cards at the last save, with six changes of side from
bottom to top. The largest card-center displacement over the last 100 ms
was 0.81 mm.

### Paper plane

The [coupled driver](air/main.cu) keeps the nose weight, 199 air-facing
triangles, self-contact, both hands, dryer and table. Eight held vertices
follow the throwing grip until 1.05 s. The shell starts with a velocity
prediction, anticipates near contact and uses the tangential friction
bound. A [blocked factorization](air/block.cuh) preconditions the 504
coordinates in a single PCG iteration. The largest independently
recomputed relative residual was 6.22 × 10⁻¹⁰ against a 10⁻⁴ limit.

The extension replaces the stock Cirrus flow-map update and partitioned
iteration with a staggered marker-and-cell (MAC) grid and an implicit
wall solve. The grid covers the rig's air box above the 62.5 mm floor.
Cell widths range from 15.625 mm at the jet and paper to 62.5 mm away
from them. [Transport](air/flow.cu) uses single precision velocities,
midpoint tracing with a CFL limit of 0.5 per substep, affine particles
with a 25% FLIP contribution, and semi-Lagrangian advection elsewhere.
There were at most 16,815 particles. Four outlet samples reached 12 m/s
after the 0.1 s ramp. The probe 125 mm downstream measured at least
12.32 m/s and a dye fraction of 0.595 after the ramp. The 0.5 CFL
limit applies to tracing substeps. The `cfl` column in `ledger.csv`
covers the whole coupled interval, which can span several substeps.

The [coupling code](air/air.cu) builds the added inertia from a wall
Schur complement. A lattice Green function with a floor reflection
preconditions wall corrections for the [double precision pressure solve](air/spectral.cuh).
Each sweep takes two full-box Robin projections at the implicit shell
velocity. The first uses the predicted impulse and the second uses the
first projection's impulse. The primal residual compares shell and fluid
normal velocities. The dual residual compares the two fluid solves.
A separate projection imposes the final shell velocity and checks the
actual impulse against the one felt by the shell.

All 480 steps exchanged impulse. The [strict checks](../../harness/aero/verify.py)
found no cap, flag, residual or momentum violation. Peak primal and dual
residuals reached 1.40% and 3.47% of their respective limits. The largest
single-step displacement along any axis was 0.991 cell. The original throw and glide tests passed. Flight lasted
1.075 s with a glide ratio of 3.123, above the required 0.9 s and 3.0.
The pitch stayed within 30° of the release attitude through landing.

## Stock comparisons

The same reduced input files were also run through the stock executables.
The last two rows preserve the earlier measurements at other step sizes
and grid spacings.

| Stock run | Actual step | Steps | Mean ms/frame | Worst ms/frame | Late frames |
| --- | ---: | ---: | ---: | ---: | ---: |
| FEM `cs_run`, same deck | 4 ms | 1,815 | 207.41 | 979.40 | 217/217 |
| AERO `aero_run`, same dart and 15.625 mm band | 0.5 ms | 4,800 | 4,903.97 | 12,040.85 | 72/72 |
| Earlier FEM deck | 20 ms | 363 | 1,105.32 | 8,753.84 | 211/217 |
| Earlier AERO dart, 31.25 mm band | 1 ms | 2,400 | 3,541.74 | 19,515.04 | 72/72 |

The 4 ms stock shuffle also passed clearance and stacked 54 cards, with
ten changes of side. Comparing the same card at the same time across all
saves, the four-corner centers differed by 11.60 mm on average and
63.68 mm at most. The final card order differed. In the earlier sweep,
all six combinations of 6, 9 or 10 vertices and 10 or 20 ms steps missed
deadlines in the first 0.4 s. Both smaller 20 ms cases stopped at the
iteration limit after 44 steps.

The stock AERO solver selected 0.5 ms from its CFL policy. It used 20 to
27,167 air particles and passed the flight tests with 1.085 s in flight and
a glide ratio of 3.407. The two solutions use different air discretizations,
step policies and coupling algorithms. At 481 matching sample times their
mass centers differed by 0.143 m on average. The difference was 0.013 mm
at release and 0.934 m at the last sample after landing. These measurements
compare end-to-end physics costs for the two methods.

The earlier 31.25 mm grid had 12,642 particles at peak. Its nearest cell
centers were 22.1 mm from the dryer axis, beyond the 20 mm outlet radius.
It missed the jet and glide checks despite active coupling. The still
coarser 62.5 mm grid lost coupling for 18 steps after landing.

The [native benchmark](benchmark.py) keeps the original grids and clocks.
Use the separate [timing harness](../../harness/realtime/README.md) for the reduced FEM shuffle and AERO plane.
See [native timings](TIMING.md) for the standard task measurements.
