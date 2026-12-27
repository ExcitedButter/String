# Native 30 Hz checks

Run these commands from the checkout root with Python, NumPy, SciPy and an external
`SW_OUT`. The [shuffle](../../../tasks/daily_life/shuffle/README.md) and
[paper plane](../../../tasks/daily_life/paper_plane/README.md) task guides
cover the CUDA builds. Use the stock FEM `cs_run` and coupled AERO `aero_run`.
The preparation step creates fresh directories. Use absolute paths for both
executables and the output directory.

```sh
export SW_CS_RUN="$SW_OUT/build/fem/stock/build/release/cs_run"
export SW_AERO_RUN="$SW_OUT/build/aero/rig/build/release/aero_run"
work="$SW_OUT/native-30hz"

python3 -Bm String_World.harness.realtime.prepare shuffle "$work/shuffle"
"$SW_CS_RUN" "$work/shuffle/scene.json" --output "$work/shuffle/run" --frames 363
python3 -Bm String_World.harness.realtime.deadlines shuffle "$work/shuffle/run" --per-frame
```

For the mesh sweep, pass `--card-vertices 6`, `9` or `10` and `--step-ms 10`
or `20` to the shuffle preparation command. Use 726 simulation steps at
10 ms or 363 at 20 ms. Each choice covers the same 7.26 s.

```sh
python3 -Bm String_World.harness.realtime.prepare paper_plane "$work/plane" --coarse-shell --air-level 2
"$SW_AERO_RUN" "$work/plane/scene.json" --output "$work/plane/run" --frames 480 --quiet > "$work/plane/physics.log" 2>&1
python3 -Bm String_World.harness.realtime.deadlines paper_plane "$work/plane/run" --per-frame
```

The reduced shell uses the AERO plane tools. The benchmark used NumPy 2.4.6.
Omit `--coarse-shell` for the original 2,963-vertex shell. Run the separate
throw and glide checks in the AERO environment with
`python3 -Bm String_World.harness.realtime.flight "$work/plane"`.
The throw check uses the generated mesh and panel metadata for the reduced
case. Both checks keep their original acceptance criteria. Their exit codes
are independent of the timing verdict.

## What is measured

The checker sums the solver-reported physics milliseconds through each
successive 1/30 s boundary. A step crossing a boundary is counted once.
It includes the first frame and all contact and release phases. A partial
tail is reported separately and must meet its own time budget. Output,
rendering and audio are excluded. Exit code 0 means all checks and deadlines
passed, 1 means a valid report with a failed check or deadline, and 2 means
invalid or missing data.

Keep each run's original CSV files together. The checker compares each
phase with the total step time in milliseconds. A phase longer than its
step indicates inconsistent timing data, such as a total recorded in
seconds. For AERO, each shell time in `stats.csv` must also match the
corresponding `shell_ms` in `ledger.csv`. The 30 Hz test uses the total
physics time, including the air solve.

- **FEM** runs the full 7.26 s with 54 deformable cards. The default mesh keeps
  columns 0, 1, 6, 10 and 14 from both outer rows. Hand and grip keyframes
  advance every 20 ms. The held columns release at 1.10 and 0.90 s.
  Continuous collision detection uses its native floating-point screen.
  The [FEM verifier](../fem/check_run.py) checks the complete step history,
  contact activity and saved positions. Capped steps or prescribed hits
  invalidate a pass.
- **AERO** keeps the weighted nose, self-contact, hand motion and jet.
  The [dart generator](../../solvers/AERO/tool/plane/gen_paper_plane.py)
  produces a 168-vertex shell with 286 triangles on ten panels at a target
  spacing of 23 mm. The grip selection extends 25 mm from the keel instead
  of 8 mm to retain vertices on both sides. The generator uses the folded
  rest shape without the original mesh’s relaxation step. Each of the 481
  original strip poses is fitted to the new eight-vertex grip by a rigid
  transform. The air mask and nose mass are recomputed from the panels.
  The coarse grid stays at level 1, so the air and collision floors
  coincide at 62.5 mm. Select `--air-level 1` for 62.5 mm cells or
  `--air-level 2` for 31.25 mm cells, with one particle per seeded cell. Up to 24
  coupling sweeps are allowed at the original residual tolerances. The
  [coupling verifier](../aero/verify.py) checks the sheet, residuals,
  momentum bound and output sequence over 2.40 s. The deadline check also
  matches every air ledger entry to the corresponding coupled step and
  requires an active interface.

These reduced settings test speed. A timing verdict alone cannot establish
task success or agreement with the full-resolution reference.
