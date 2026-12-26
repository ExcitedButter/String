# Real-time card and paper-plane models

These two CUDA experiments advance physics from the
[shuffle](../../solvers/FEM/app/config/hand_shuffle_phys.json) and
[paper-plane](../../solvers/AERO/app/config/aero/teaser_rig_h100.json)
scene inputs. They use reduced equations. The
[stock solver results](../../solvers/realtime/README.md#stock-solver-comparison)
remain separate. The original task variants and solver sources are unchanged.

## Run from the repository root

Use an available NVIDIA GPU and a fresh output directory per run. We used
Linux, Python 3.11, NumPy 2.4.6, SciPy 1.17.1 and CUDA 12.4 on an H100 80 GB.
Set `NVCC` to the compiler path if `nvcc` is outside `PATH`.

```sh
export SW_OUT="$HOME/string-runs"
uv venv --python 3.11 "$SW_OUT/envs/rt-sheets"
py="$SW_OUT/envs/rt-sheets/bin/python"
uv pip install --python "$py" numpy==2.4.6 scipy==1.17.1
bench=String_World/harness/realtime/benchmark.py
for i in 1 2 3; do
    "$py" -B "$bench" shuffle --out "$SW_OUT/rt/cards-$i"
    "$py" -B "$bench" paper_plane --out "$SW_OUT/rt/plane-$i"
done
"$py" -B "$bench" paper_plane --no-jet --out "$SW_OUT/rt/no-jet"
```

[benchmark.py](benchmark.py) builds the selected executable in the output
directory. The driver exits nonzero on a late frame or failed model check.
Read `timing.json` for the verdict, `frames.csv` for end steps and wall
times, and `state.npy` for the computed motion. The jet control keeps the
surrounding air and turns off the nozzle.

## Timing

[timing.cuh](timing.cuh) uploads a CUDA graph before the first step.
A monotonic host clock measures each 30 Hz interval through GPU
synchronization, including every step needed to reach its end. Timing
starts at simulation time zero. Input processing, compilation, graph
setup, offline checks, disk writes, audio and rendering are outside the
interval. The report gives input setup, build and process times separately.

For the [results table](../../../README.md#real-time-requirements), pool
the complete frames from the three default runs per scene. Each frame must
finish in 1/30 s. The final 26.67 ms of each shuffle run is timed and
checked separately. Its longest compute time was 8.48 ms. The nozzle-off
control is excluded.

## Card shuffle

[cards.cu](cards.cu) models bending in the vertical cross-section with
eight nodes per card at mesh columns 0, 1, 3, 5, 7, 9, 11 and 14.
A strip spans the original 70 mm width. All 54 strips move. Each of the
3,630 steps lasts 2 ms and contains three substeps. The two grip columns
follow their input keyframes until steps 550 and 450 respectively.
The hands use projected thumb supports and moving palm boundaries.
Each substep solves bending, length constraints, friction and contact.
The strip tips' arrival times determine the merge order. The last contact
pass separates overlapping strips in that order.

Each state stores 54 × 8 pairs of x and z coordinates in metres.
The independent distance calculation checks all 1,431 pairs at every
2 ms sample. The minimum gap in `min_gap_m.npy` must reach 0.10 mm.
The driver also checks the grip positions, floor, positive horizontal
span of each segment, edge length changes below 5% and interleaving of
both piles across the centre. All 54 cards must cover the centre at the end.

The three runs reached a 0.112 mm minimum gap and a 2.36% peak change
in edge length. The [mesh clearance checker](../measurements/mesh_clearance.py)
independently found zero intersections and zero clearance deficits over
518,022 card pairs at 362 sampled states. These checks cover saved states.
The model omits twist and lateral motion. After linear interpolation back
to 15 columns, the mean absolute difference in deck centre height from
the [362 reference samples](../../../tasks/daily_life/shuffle/observations.json)
was 6.64 mm, with a 20.25 mm peak. Use the original FEM task for nodal loads.

## Paper plane

[plane.cu](plane.cu) uses the 2,963-vertex folded sheet to compute mass,
inertia and two spanwise bending modes. A fit to the 37 held nodes
sets the reference pose through release at 1.05 s. The subsequent flight
uses gravity, contact and forces from 4,158 exposed triangles. The
sheet advances at 600 Hz and exchanges equal and opposite impulses with
a 175 × 100 × 50 lattice Boltzmann grid at 1,800 Hz. The 40 mm grid
represents the 12 m/s circular outlet by its volume flux through one cell.
There are no Lagrangian air particles.

Each state stores the centre of mass, three body axes, linear and angular
velocity, two mode amplitudes, the air impulse and an error flag.
The driver checks finite values, lattice stability, domain bounds, the
floor and release speed. It reconstructs the deformed sheet at 200 Hz and
uses the original [glide criteria](../../solvers/AERO/tool/plane/check_glide.py)
for the ratio, pitch excursion and duration.

The measured release speed was 2.799 m/s. The jet runs gave a glide
ratio of 3.23, a maximum pitch change of 22.42° and a flight of 1.17 s.
The nozzle-off control gave 3.54 and 1.28 s. We tuned the coupling
strength and leading-edge weighting on this scene, using a 5 mm
regularization length. These checks describe this configuration only.
The model omits full shell deformation, hand collisions after release
and the adaptive pressure solve. Use the coupled AERO task for its
residual and momentum checks.
