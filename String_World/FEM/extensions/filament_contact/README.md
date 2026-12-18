# Filament and deformable contact

This is a separate String World extension for small dry mechanical fixtures.
It uses Eigen and pybind11 on the CPU. It does not change the historical
C++/CUDA FEM sources or their manifest. Cable motion is integrated in the
extension. The renderer reads the output of the physical solve.

## Build and check

Use a Python environment with NumPy and pybind11, a C++17 compiler and Eigen.
Run these commands in this directory after setting `SW_OUT` to a writable
external results directory. For a non-system installation set `EIGEN` to
the directory containing `Eigen/Core`. `PYTHON_EXE` may point at the
interpreter in an existing environment.

```sh
export PYTHON_EXE="${PYTHON_EXE:-python3}"
bash build.sh "$SW_OUT/bare"
PYTHONPATH="$SW_OUT/bare" "$PYTHON_EXE" -B test_contact.py
FILAMENT_MOVING_SURFACES=1 bash build.sh "$SW_OUT/surfaces"
PYTHONPATH="$SW_OUT/surfaces" "$PYTHON_EXE" -B test_contact.py
PYTHONPATH="$SW_OUT/surfaces" "$PYTHON_EXE" -B test_guides.py
```

The default build uses the rectangular opposed pads. The optional build
adds one-sided reactions between complete cable spans and supplied moving
triangle surfaces. It has no extra contacts until the caller registers a
surface. Record the build and all geometry hashes alongside the run.

## Model and API

Distances are mm, times are seconds, masses are kg, and forces are mN.
`World` advances a rod with axial and bending compliance, a volumetric
tetrahedral network, an optional rigid body, opposed moving pads, a joint
and a support surface. Supply positions, topology and material properties,
then start the world with the pad transforms. The inputs are kinematic drive
samples. Forces, elastic strains and sliding emerge from the solve.
The argument shapes and contact tests are in `test_contact.py`. The axial
solve can use the optional contact-space iteration in `coupled.inc`.

After `start`, a call to
`moving_surface(jaw, side, vertices, triangles, options)` adds a link.
Indices start at zero. `side` is +1 or −1. Vertex positions are in the
pivot frame. Triangles are triples of vertex indices. The single row in
`options` specifies pivot distance, neutral offset, three components of
the local pivot shift, normal stiffness in mN/mm, sliding friction and
clearance skin in mm. The skin is a numerical contact allowance. Measure
clearance independently against the original triangle mesh.
`surface_reactions()` returns one row per registered surface after each
`advance` call. The eight fields in order are peak normal force on one
row, its fractional span index, integrated normal and tangential impulse
magnitudes, peak tangential force, active constraint count across accepted
substeps, maximum computed compression (including skin), and maximum
positive excess over the friction cone. These reactions are kept separate
from opposed-pad loads. Register the same geometry and material settings
when restarting a saved state.

Use `measurements, q, p, t = world.sample_advance(goal, steps)` in the
moving-surface build to inspect motion between render frames. The first
result matches `advance(goal, steps)`. The remaining arrays record every
nominal step endpoint after any adaptive subdivisions. In order they are
world positions (steps × points × 3), drive poses (steps × jaws × 13) and
signed axial tension in mN (steps × cable segments). Subdivision attempts
are omitted. The first row is one nominal time step after the input state.
The arrays are independent copies with a memory cost proportional to the
step count. Use short intervals for large worlds. This call advances time
once, so call it in place of `advance` when taking measurements.

The moving-surface build can trace individual pad samples. Set
`trace_jaws = True` before calling `advance`, then read `jaw_samples()`.
The returned array has 16 columns. In order these give the zero-based
step within this call, jaw, material class (0 cable, 1 soft points,
2 rigid samples), point ID, two normal loads, paired load, shear
magnitude, opposed mode, slip flag, three components of force on the
sample and its final 3D position. Rigid IDs count from the first rigid
sample. The other IDs count from the first world point. The sparse
log includes loaded points at each nominal step boundary, matching
the aggregate readings. It resets on each call and omits internal
refinement steps. Only a positive paired load verifies opposition.
Use this field with the individual IDs when two parts of a loop can
touch the same jaw. The aggregate minimum and maximum ID include
one-sided contacts and can span disconnected groups.

`opposed_history()` returns just the jaw, class and ID for each active
opposed bristle, including immediately after restart. This is a mode
flag. Obtain the corresponding forces by replaying a step with the
trace enabled. Querying either array leaves the solver state unchanged.

In the moving-surface build, `surface_tolerance` defaults to 0.003 mm.
A larger residual in the unilateral spring equation can request a shorter
time step, up to the configured `refine` depth. This quantity excludes the
intended elastic compression. It is neither a guaranteed clearance nor
a cap on penetration. A nonpositive value disables this residual test.
The per-row sequential update is always active. `surface_coupling = True`
also includes active moving contacts in the axial contact block when
`coupling_every` enables that block. This option defaults to false. Use the
same flags, sampling interval and solver settings after a restart. Changing
the iteration scheme can change slip, contact timing and terminal pose.

The moving-surface build also provides `refine_floor` with default zero.
It sets a minimum bisection depth between zero and `refine`. For instance
a floor and ceiling of three prescribe eight intervals per nominal step.
The midpoint drive uses the same rotation and translation rule as adaptive
bisection. This can save work during sustained loading when the coarser
trials would be discarded. It can change results where adaptive integration
would have accepted fewer steps. Store both limits with the action, repeat
the clearance tests, and compare accepted endpoints before combining runs.
The clock used by `sample_advance` continues to count nominal steps.

The surface test suite checks a flat supported rod and normal impulse
balance, a sub-span obstacle outside both endpoint radii, zero and positive
friction, exact restart, absence of remote reactions, coupled load and slip,
mid-span support in the coupled block and invalid inputs.
The closest pair is evaluated from an initially clear configuration using
nodal and interior segment features. Separating planes move with the link.
Contacts have finite compliance. This is discrete collision handling and
does not guarantee continuous separation for arbitrary speeds. Validate
substeps and inspect the actual motion for the intended run. The optional
surfaces currently interact with the cable only. The other parts of the
apparatus require their own clearance tests. A passing synthetic run does
not establish physical performance of a manufactured device.
