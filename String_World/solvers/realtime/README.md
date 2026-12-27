# Real-time requirements

See [the six measured configurations](../../../README.md#real-time-requirements).
Each row describes one run on an NVIDIA H100 80 GB. These measurements test
physics throughput at reduced resolution. They do not establish maximum
particle counts, task success or fidelity to the full-resolution scenes.

## Timing

Each complete 30 Hz frame has a budget of 1/30 second. Mean time and late
frame count cover the same frames. A frame is late if it exceeds that budget.
Timing excludes setup, file output, rendering and audio.

- **MPM** uses synchronized wall time on the 30 Hz motion clock. The first
  frame advances the simulation and warms up the GPU. Timing covers the
  rest of each trajectory.
- **FEM and AERO** use recorded solver step times. Each frame includes the
  steps through the next 1/30-second boundary. The harp run covers 22.54 s,
  with a partial final frame omitted. The [native checks](../../harness/realtime/README.md)
  cover all 7.26 s of card shuffling and all 2.40 s of paper flight and
  landing. The shuffle has 217 complete frames. Its last partial frame is
  checked separately and excluded from the mean and count.

## Settings

The experimental MPM runs use Warp 1.16, CUDA graphs, active grid tiles and
time steps adjusted for the grid. Sample counts below are per cell axis.
The mesh runs use the stock FEM and AERO executables with coarser inputs.

- **Bread tear** uses two samples and 198 substeps per frame in the two-hand
  tear task. The damage model uses the reference softening length.
  The knife-cutting clip in the overview is a separate scene.
- **Water pour** uses two samples, 8.5 mm cells and about 236 substeps per frame.
- **Snowball** uses two samples and 114 substeps per frame. The driver
  skips hand spheres outside each grid node’s reach over the next frame.
  The substep lasts 292.4 µs, compared with 195.4 µs at the default
  time step for the same 48³ grid.
- **Harp** retains all 47 strings. Each string uses one segment for every
  12 original segments, rounded up, with at least four nodes per string.
  The outer step is 2 ms. Audio capture is off.
- **Card shuffle** uses FEM with 54 deformable cards, both held columns
  and four hand colliders. The reported run used a 2 × 5 mesh per card
  and a 20 ms step. The first 0.4 s of every tested combination of 6, 9
  or 10 vertices with 10 or 20 ms steps contained late frames. At 20 ms,
  both smaller meshes stopped after 44 steps at the iteration limit.
- **Paper plane** uses coupled AERO with a 168-vertex dart, a 31.25 mm
  finest air grid and one particle per seeded cell. The 2,400 solver
  steps each advanced 1 ms. All had an active interface. The 62.5 mm
  grid lost coupling on 18 steps after landing and was excluded.

The [native benchmark](benchmark.py) keeps the original grids and clocks.
Use the separate [timing harness](../../harness/realtime/README.md) for the reduced FEM shuffle and AERO plane.
See [native timings](TIMING.md) for the standard task measurements.
