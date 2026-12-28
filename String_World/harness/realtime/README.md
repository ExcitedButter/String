# Check the shuffle and paper plane at 30 Hz

Run from the repository root on an idle GPU. Use an absolute `SW_OUT` outside
the checkout and select one device in `CUDA_VISIBLE_DEVICES`. Keep each run
in a fresh directory. The [settings and measurements](../../solvers/realtime/README.md)
describe the reduced scenes, solver changes and stock comparisons.

## Build

The [shuffle](../../../tasks/daily_life/shuffle/README.md) and
[paper plane](../../../tasks/daily_life/paper_plane/README.md) setups build
the stock solvers. Skip the setup commands if those builds are available.
Keep their source trees, dependencies, static libraries and
`compile_commands.json`. The extension uses the matching double precision
release flags, headers and libraries. It leaves both stock builds intact.

```sh
python3 -B tasks/run.py shuffle --variant simulation --setup
python3 -B tasks/run.py paper_plane --variant coupled --setup
python3 -B tasks/run.py shuffle --variant simulation --check
python3 -B tasks/run.py paper_plane --variant coupled --check

work="$SW_OUT/native-30hz"
fem="$SW_OUT/envs/fem/bin/python"
air="$SW_OUT/envs/aero/bin/python"
export SW_CS_RUN="$SW_OUT/build/fem/stock/build/release/cs_run"
export SW_AERO_RUN="$SW_OUT/build/aero/rig/build/release/aero_run"

"$fem" -Bm String_World.harness.realtime.build --stock "$SW_CS_RUN" --out "$work/fem"
"$fem" -Bm String_World.harness.realtime.build --stock "$SW_AERO_RUN" --out "$work/aero"
```

The tested system used an H100 80 GB, SM 90, CUDA 13.0 and GCC 13.3.
The build accepts `--jobs N` for parallel compilation. Both drivers check
cooperative launch capacity. They use CUDA conditional graphs. Measurements
used eager CUDA module loading and four idle CPU cores on the GPU's NUMA
node. Keep output and solver logs for the checks below.

## Run the two extensions

The FEM environment supplies NumPy 2.4.6 and SciPy for both preparations.
The [dart generator](../../solvers/AERO/tool/plane/gen_paper_plane.py)
builds the folded mesh. The preparation script computes the air panels
and nose mass on this mesh, then transfers the eight held vertices with
the original rigid grip poses. Use the AERO environment for the original
flight validators.

```sh
export CUDA_MODULE_LOADING=EAGER
cards="$work/shuffle"
plane="$work/plane"

"$fem" -Bm String_World.harness.realtime.prepare shuffle "$cards" --optimized
"$work/fem/shuffle" "$cards/scene.json" "$cards/run" > "$cards/physics.log" 2>&1
"$fem" -Bm String_World.harness.realtime.deadlines shuffle "$cards/run" --per-frame > "$cards/timing.json"

"$fem" -Bm String_World.harness.realtime.prepare paper_plane "$plane" --optimized
"$work/aero/paper_plane" "$plane/scene.json" "$plane/run" > "$plane/physics.log" 2>&1
"$fem" -Bm String_World.harness.realtime.deadlines paper_plane "$plane/run" --per-frame > "$plane/timing.json"
"$air" -Bm String_World.harness.aero.verify "$plane/run" "$plane/strict.json" --strict
"$air" -Bm String_World.harness.realtime.flight "$plane"
```

The [flight adapter](flight.py) gives the stock throw checker the generated
OBJ and panel metadata. It runs the original throw and glide tests, including
release, clearance, landing, pitch, flight time and glide ratio. Read
`throw.json` and `glide.json` alongside the [coupling report](../aero/verify.py).

The shuffle task's clearance environment provides FCL for the
independent triangle checks. If it already exists, set the variable
and skip the two `uv` commands.

```sh
clearance="$SW_OUT/envs/clearance/bin/python"
uv venv --python 3.11 "$SW_OUT/envs/clearance"
uv pip install --python "$clearance" numpy==2.4.6 python-fcl==0.7.0.11
"$clearance" -Bm String_World.harness.realtime.deck "$cards/run" > "$cards/gaps.json"
```

The [deck check](deck.py) compares both grips against their keyframes until
release and checks all four hand meshes throughout. It checks 1,431 distinct
card pairs per save against the 0.10 mm sum of contact offsets. It checks
the entire deck against all four hand surfaces and the support plane with
a 0.05 mm offset. It also reports the largest change in principal stretch
relative to the initial triangles. These discrete checks complement the
continuous collision detection and penetration test at each solver step.

The last save has an additional stack test. A vertical line through the
median of the 54 four-corner centers must cross all 54 cards. At least two
changes of side in bottom-to-top order distinguish interleaving from two
unmixed packets. This is a separate task check. The output lists the actual
order, center span and maximum center displacement over the last 100 ms.

## Stock controls

To measure the stock executables on the very same scene files, keep the
extension results and supply separate, absolute output directories.

```sh
"$SW_CS_RUN" "$cards/scene.json" --output "$cards/stock" --frames 1815 --quiet
"$fem" -Bm String_World.harness.realtime.deadlines shuffle "$cards/stock" --per-frame
"$clearance" -Bm String_World.harness.realtime.deck "$cards/stock"
"$clearance" -Bm String_World.harness.realtime.deck "$cards/run" --reference "$cards/stock"

mkdir "$work/stock-plane"
"$SW_AERO_RUN" "$plane/scene.json" --output "$work/stock-plane/run" --frames 480 --quiet > "$work/stock-plane/physics.log" 2>&1
"$fem" -Bm String_World.harness.realtime.deadlines paper_plane "$work/stock-plane/run" --per-frame
"$air" -Bm String_World.harness.aero.verify "$work/stock-plane/run" "$work/stock-plane/strict.json" --strict
"$air" -Bm String_World.harness.realtime.flight "$work/stock-plane"
"$air" -Bm String_World.harness.realtime.flight "$plane" --reference "$work/stock-plane/run"
```

The stock deadline commands can exit 1. Run the geometry and flight checks
independently. The stock AERO default CFL policy chooses its own coupled
step, even when the JSON specifies `h0`. Compare actual `h` values in the
ledgers. Both `--reference` options report distances in meters. The deck
check compares each card at the 364 saved states. The flight command
compares mass centers in `sheet.csv` at the 481 boundaries of the
200 Hz output clock. It requires a sample at each boundary and uses no
interpolation. Neither comparison feeds reference data into the simulation.

To reproduce the earlier stock cases, prepare separate inputs.

```sh
"$fem" -Bm String_World.harness.realtime.prepare shuffle "$work/cards20"
"$SW_CS_RUN" "$work/cards20/scene.json" --output "$work/cards20/run" --frames 363
"$fem" -Bm String_World.harness.realtime.deadlines shuffle "$work/cards20/run" --per-frame

"$fem" -Bm String_World.harness.realtime.prepare paper_plane "$work/level2" --coarse-shell --air-level 2
"$SW_AERO_RUN" "$work/level2/scene.json" --output "$work/level2/run" --frames 480 --quiet > "$work/level2/physics.log" 2>&1
"$fem" -Bm String_World.harness.realtime.deadlines paper_plane "$work/level2/run" --per-frame
```

The stock shuffle preparation also supports `--card-vertices 6`, `9` or `10`
and `--step-ms 10` or `20`. Use 726 steps at 10 ms. For a stock plane with
a sampled jet, replace `--air-level 2` with `--air-level 3 --air-dump-stride 120`
in a fresh directory. Omit `--coarse-shell` for the original 2,963-vertex
shell. The extensions accept only the settings generated by `--optimized`.

## Read the timing report

The [checker](deadlines.py) sums the physics time through each successive
1/30 s boundary, starting at step zero. A crossing step is charged once,
to the first boundary it reaches. The partial tail has its own budget.
Timing excludes setup, output, rendering and audio. A valid run passes
only when every full frame and the tail meet their budgets and all required
solver checks pass. Exit 1 reports a failed check or deadline. Exit 2
indicates missing or inconsistent data. Geometry and flight tests have
their own exit codes.

Keep the CSV files together. Each phase must fit its enclosing step.
Every AERO shell time in `stats.csv` must match `shell_ms` in `ledger.csv`.
The frame clock uses the entire coupled step, including all air work.
`audit.csv` records the extensions' monotonic nanosecond timestamps and
peak linear residual ratio for each step. The checker reconstructs the
duration from those timestamps and rejects overlap or missing rows.

The deck check reports the number of cards, vertices per card, total card
vertices and triangles. These counts exclude the hand colliders. The air
timing report gives the finest cell width in metres (`finest_cell_m`) and
the minimum and peak particle counts across all coupled steps. The MAC
report also includes the three grid dimensions in `grid_cells`.

For the MAC extension the checker also matches wall counts, subdivision,
particle counts and grid dimensions. It checks both Robin projections,
the final prescribed projection, stored-velocity divergence, substep CFL,
the one-cell motion limit, closed flux balance and the prescribed nozzle
velocity. A downstream probe must detect both flow and dye after the ramp.
A stock grid with no outlet samples fails the jet check even when all
coupling residuals pass.
