# Reduced CPU example

This standalone example uses its own numerical models. Its throughput does
not measure the research solvers. For native task timings and particle
counts use the [native benchmark](../realtime/README.md).

Start with [balanced.json](presets/balanced.json). On one CPU thread the
[benchmark](TIMING.md) sustained 60 Hz for 30 seconds with **0 of 1,800
deadlines missed**. Each step advances a 3D air field, a free-surface
liquid, a spinning rigid sphere, cloth and a separate elastic solid. Contact
impulses drive 800 samples of mono sound per step at 48 kHz. Inputs can
change after every step. No motion files, audio recordings or rendered
frames enter the calculation.

These reduced models trade detail for speed. They do not model phase changes.
The [research demos](../../README.md) use their own solvers, resolutions
and rendering pipelines. Benchmark the intended scene before deploying it.

## Run from the repository root

Use Linux, Python 3.10 or later and a C++17 compiler such as GCC 13. No Python
packages, GPU, OpenGL context, assets or network access are required.
`CXX` selects the compiler. The first run places the library in
`$SW_OUT/Realtime/build`. Keep that directory private and outside the checkout.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B String_World/solvers/reduced_cpu/benchmark.py --mode matrix --seconds 10 --repeat 3 \
  --out "$SW_OUT/Realtime/matrix.json"
python3 -B String_World/solvers/reduced_cpu/benchmark.py --pace --seconds 30 --repeat 1 --strict
python3 -B String_World/solvers/reduced_cpu/benchmark.py --tune --out "$SW_OUT/Realtime/tune.json"
python3 -B -m unittest discover -s String_World/solvers/reduced_cpu/tests -v
```

- `--mode all` runs all six components by default. `matrix` also times the
  individual components (audio includes its rigid source) and `four`, the
  original air, liquid, sphere and cloth combination.
- `--geometry rope` or `--geometry solid` replaces the cloth. The independent
  elastic block remains active in `all` in either case.
- `--pace` schedules each control tick against a monotonic clock. The reported
  latency includes wakeup delay. Every tick still runs. No catch-up by skipping
  steps, resampling or replay is allowed.
- `--strict` returns a failure on any observed deadline miss. Without pacing,
  misses count individual calls exceeding the tick budget. Use pacing to
  measure accumulated lag. An average real-time factor of one does not ensure
  every deadline is met.
- `--tune` tests fine, balanced and fast in order of spatial resolution. It
  reports the first preset with at least 1.25× throughput, a p99 at or below
  80% of budget, and zero misses in each run. It exits unsuccessfully if none
  qualify. The JSON `selected` value holds the chosen settings. Check the
  physical metrics before trading the default for a denser mesh.
- For a custom setup copy a preset, edit it and pass `--preset /path/to/case.json`.
  The output includes the entire configuration, CPU, compiler, source digest,
  per-run timing, terminal state and peak diagnostics.

## Parameter guide

| Setting | [Fast](presets/fast.json) | [Balanced](presets/balanced.json) | [Fine](presets/fine.json) |
| --- | ---: | ---: | ---: |
| Controller, Hz | 60 | 60 | 60 |
| MAC air grid | 8³ | 12³ | 16³ |
| Air rate, Hz / pressure sweeps | 60 / 8 | 60 / 12 | 60 / 16 |
| SPH particles / spacing, mm | 192 / 45 | 192 / 45 | 648 / 30 |
| Liquid rate, Hz / numerical sound speed, m/s | 960 / 10 | 1920 / 18 | 1440 / 12 |
| Rigid rate, Hz | 480 | 480 | 480 |
| Deformable rate, Hz / XPBD iterations | 480 / 6 | 480 / 10 | 480 / 10 |
| Cloth nodes | 9 × 9 | 13 × 13 | 15 × 15 |
| Filament nodes | 36 | 52 | 60 |
| Optional block replacing cloth, nodes | 3 × 5 × 5 | 3 × 7 × 7 | 3 × 8 × 8 |
| Independent elastic block, nodes | 3 × 5 × 5 | 3 × 6 × 6 | 3 × 7 × 7 |
| Elastic block rate, Hz / XPBD iterations | 240 / 6 | 480 / 8 | 480 / 8 |
| Mono sample rate, Hz / resonators | 48,000 / 8 | 48,000 / 8 | 48,000 / 8 |
| First mode, Hz / decay time, s | 185 / 0.12 | 185 / 0.12 | 185 / 0.12 |

For the balanced scene the 16.67 ms control interval contains one air update,
32 liquid updates, eight steps each for the sphere, cloth and block, and
one audio block. The sample rate must divide into whole control blocks.
The fastest physics rate
must be divisible by all the others. Each rate must be divisible by the
control rate. To get 30 Hz feedback with the same integrators change only the
top-level `hz` to 30. This doubles work per call and leaves the work per
simulated second unchanged.

- Start with **balanced**. If deadlines slip, reduce spatial resolution before
  relaxing collision or pressure solves. Leave time for sensing and control.
- The liquid scale `s` gives `24 s³` particles with spacing `0.09 / s` m in
  the same initial column. Increasing `s` also requires smaller time steps.
  Check `(sound speed + peak flow speed) / (spacing × liquid rate)`. The initial
  acoustic contribution must be at most 0.30. The solver stops if measured CFL
  exceeds 0.50. Reduced sound speed permits compression. It is a numerical
  parameter, unsuitable for predicting acoustic transmission in real water.
- Increase pressure sweeps if the projected air divergence remains high.
  Inspect strain and signed volume when reducing constraint iterations.
  The benchmark rejects inversions, non-finite states, pin drift, peak edge
  strain over 25% and positive density error over 35%. These are smoke-test
  limits for this fixture. Apply task-specific tolerances before reuse.

## Drive the scene

```python
from String_World.solvers.reduced_cpu import World, preset

cfg = preset("balanced")
cfg["soft"]["geometry"] = "cloth"  # or "rope" or "solid"
with World(cfg) as world:
    state = world.state()
    for step in range(180):
        wind = 2.8 if state["soft_x"] < 0.74 else 1.2
        state = world.step(wind=wind, tank_accel=0.3,
                           force=(0, 0, 0), pin=(0.02, 0, 0))
    print(state["time_s"], state["peak_strain"], state["peak_cfl"])
    positions = world.field("water_position")
```

The domain is a 1 m cube with +Z up. Use SI units. `wind` drives an inlet
region at up to ±6 m/s, `tank_accel` adds an X acceleration of up to ±4 m/s²
to the liquid, and `force` applies up to ±12 N per axis to the centre of the
sphere. `pin` is the support offset from its rest position, limited to ±0.2 m
in X and Y and ±0.07 m in Z. The support moves at at most 0.4 m/s.
The returned dictionary gives centre positions, ball velocity, angular
velocity, orientation, contact counts and stability checks. Contact counts
are solver samples, not unique impacts. `field` copies selected arrays on
demand. Available names are `gas_velocity` (cell centres, X fastest),
`water_position`, `water_velocity`, `soft_position`, `soft_velocity`,
`solid_position` and `solid_velocity`.
Use `World(cfg, modes=("gas", "soft"))` to enable only those two modes.

To keep the audio, copy the read-only float32 view before the next step.
The following example captures the first second from the default scene.
Use `World(modes=("rigid", "audio"))` to hear the sphere in isolation.

```python
from String_World.solvers.reduced_cpu import World

with World() as world:
    blocks = []
    for _ in range(world.hz):
        world.step()
        blocks.append(world.audio().tolist())
    assert sum(map(len, blocks)) == world.sample_rate
```

## What is coupled

| Component | Live computation | Boundary of the model |
| --- | --- | --- |
| [Gas](src/air.hpp) | Staggered velocities, semi-Lagrangian advection and a closed-box pressure projection | Air loads the sphere and soft object through drag. They do not return momentum to the grid. No thermal or compressible flow. |
| [Liquid](src/liquid.hpp) | 3D weakly compressible SPH, symmetric pressure and velocity diffusion, confining walls | A finite column spreads under gravity. Sphere contact exchanges impulses in both directions. No surface tension, wetting or measured viscosity. |
| [Rigid](src/rigid.hpp) | Translation, spin, quaternion integration, wall restitution and Coulomb friction | One sphere. There is no articulated robot in this fixture. |
| [Soft](src/soft.hpp) | XPBD stretch, shear and distance-based bending, optional signed tetrahedron volumes | Sphere contact acts both ways. There is no self-collision, knot locking or material calibration. |
| [Elastic solid](src/soft.hpp) | Independently integrated tetrahedra with signed volume constraints, gravity and air drag | Shares compliance and damping settings with the cloth. The block has its own support, mesh and solver budget. |
| [Audio](src/audio.hpp) | Rigid impact impulses excite damped resonators whose state persists across ticks | Mono synthesis. No room reflections, measured timbre, wave propagation or device playback. |

The cloth and liquid exchange no direct forces. The common sphere links their
responses. Tank walls apply only to liquid. Gas and liquid have separate
fields. This fixture cannot certify a shoelace knot, a fitted garment, a
basketball policy or high-resolution pouring. Use [the timing notes](TIMING.md)
to compare costs and understand what a timing pass establishes.
