# Bimanual robot tasks

The 15 tasks use contact between hands and objects. A closed loop reacts
to measured fingertip loads. An open loop follows fixed commands. Each
task README identifies its policy, supplied start, comparison and caveats.

## Run one task

Use Python 3.11 and `uv` from the checkout root. Start with CPU motion
generation. The full command reruns the required input stages in a fresh
directory and then executes the solver and analysis.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py keylock --plan
python3 -B tasks/run.py keylock --prepare --setup
python3 -B tasks/run.py keylock --prepare
# Choose a free GPU on this host before the following steps.
export CUDA_VISIBLE_DEVICES=0
python3 -B tasks/run.py keylock --setup
python3 -B tasks/run.py keylock --check
python3 -B tasks/run.py keylock
```

For a branched controller the full plan also runs the source trial.
The dry preparation tests geometry or initial commands. Force feedback and
checkpoint continuation require solver states. A failed control still has
a valid trace. Judge the physical outcome using the metrics in the task guide.

The nine closed-loop tasks can add `--reuse-device` to setup, check and
full execution on a selected GPU. This builds `cs_segments` alongside the
chosen `cs_run`. One worker per policy loads each scene and checkpoint
afresh, retaining the CUDA process across segments. Segment logs stay
separate and a failure or timeout stops that worker. The default launcher
starts a new solver process for every segment. Use a new output directory
when comparing the two modes. Both record their executable digests.

### Check the planned robot motion

[Check saved poses](check_plans.py) from the CPU suite on the standard
YAM and Sharpa bench. This requires the FEM Python environment and the
optional FCL wheel. Neither the data nor the dependency goes in the checkout.

```sh
export SW_OUT="$HOME/string-runs"
py="$SW_OUT/envs/fem/bin/python"
uv pip install --python "$py" --target "$SW_OUT/plan-check" --no-deps python-fcl==0.7.0.11
PYTHONPATH="$SW_OUT/plan-check" "$py" -B tasks/check_plans.py "$SW_OUT/check-cpu" \
  --out "$SW_OUT/plans.json"
```

For one task supply `--task jenga` and use the trial directory containing
its `receipt.json`. Use `--strict` for a nonzero exit on any standard-bench
finding. The script reads all `motion.npz` files and groups identical
joint and body tracks for each task. Review the extremes and their frame
numbers. Joint rates are finite differences between saved samples. The
limit check allows 10⁻⁶ rad of roundoff. No actuator speed limit is assumed.

The check evaluates each saved pose on the complete two-arm model.

* `forward_kinematics` recomputes every link transform from the joint
  angles. The comparison tolerates 0.001 mm and 0.00001 rad of roundoff.
  Either sign of a unit quaternion represents the same rotation.
* `left_right` checks triangle intersections between arms and reports the
  smallest gap. `standard_table` and `standard_rail` include the parts of
  faces inside each footprint after clipping to its four edges. Depths
  measure distance below the top surface. `missed_by_vertices` lists
  frames with a triangle crossing that a vertex check misses. Fixed
  bases are excluded. The short card support is reported separately as
  `card_table`. Use `bench_passed` for joints, pose agreement, cross-arm
  contacts and fixtures on the standard bench.
* `same_arm` checks all moving mesh pairs on each side separated by at
  least two movable joints. It reports each pair's first and last contact
  and the number of saved frames with intersecting faces. Contact need
  not persist between those endpoints. `default_pose_same_arm` uses the
  robot's initial angles before any commands. `frames_with_other_pairs`
  counts frames with contact between at least one pair absent from that
  reference. The reference can include overlaps near the thumb base.
  `passed` and `--strict` flag **all** of these intersections for review,
  including reference contacts and intentional fingertip opposition.

Mesh intersection alone cannot identify an allowable load. A different
bench, omitted arm or truncated clip can change the interpretation. No
test here checks task objects, deformed fingertips, adjacent links,
containment without surface intersection or motion between samples.
A dry plan includes no measured feedback from the GPU solve. Passing
cannot authorize hardware motion.

### Check step times and solver flags

Use the completed run directory printed by `tasks/run.py`. Supply a fresh
report path outside the checkout. The same command handles FEM audio and
card simulations that write the standard `stats.csv` format.

```sh
python3 -B String_World/harness/fem/profile.py "$run" --out "$SW_OUT/keylock-profile.json"
```

The profiler counts the actual steps in each branch from its restart index.
It rejects missing rows, unfinished segments, overlapping clocks and invalid
times. The combined real-time factor divides simulated time by the sum of
measured step times. It is a cost per unit of simulation, even when multiple
scenes ran concurrently. The task elapsed time also includes preparation and
analysis. Inspect `over_step_budget`, the nearest-rank P99, worst step and
`step_counts` for iteration limits, prescribed hits, inversion limits and
stall adaptations. An unavailable penetration check is reported as `null`.
Use a separate geometric test for contact clearance.

## Tasks

| Task | Folder | Loop | Reference run | Open-loop control | Solver build |
|---|---|---|---|---|---|
| Pull Jenga blocks by feel | [jenga](daily_life/tactile/jenga/README.md) | closed | `c9r` | `o9r` (fixed pushes) | spring |
| Fasten a button by feel | [button](daily_life/tactile/button/README.md) | closed | `v51p3` | `ol_shift2` | spring |
| Turn one page by feel | [pageturn](daily_life/tactile/pageturn/README.md) | closed | `pt-fD` | `pt-oD` | spring |
| Pick up exactly one sheet | [onesheet](daily_life/tactile/onesheet/README.md) | closed | `f1` | `o1` | spring |
| Open a child-safety cap | [childcap](daily_life/tactile/childcap/README.md) | closed | `f5` | `rr5` (replay of `c2`) | spring |
| Pick a pin-tumbler lock | [lockpick](daily_life/tactile/lockpick/README.md) | closed | `f5` | `r15` (replay of `k1`) | spring |
| Release a backpack buckle by feel | [buckle](daily_life/tactile/buckle/README.md) | closed | `r7_L135` | `r7_open_L135` (replay of `r6_L13g`) | spring + `buckle_patched` |
| Put a battery into a hand-held box by feel | [battery](daily_life/tactile/battery/README.md) | closed | `v14s4` | `o14s4` | spring + `buckle_patched` |
| Stand two cards into an A-frame on the table | [cardtable](daily_life/tactile/cardtable/README.md) | closed | `f0_c7u_hg45` | `f0_o5u_hg45` | spring + `ckpt` |
| Open a lock with a key | [keylock](daily_life/tactile/keylock/README.md) | open | `f000` | — | stock |
| Screw a nut down a bolt | [nut](daily_life/tactile/nut/README.md) | open | `screw8_i3` | — | stock |
| Put a letter into an envelope | [envelope](daily_life/tactile/envelope/README.md) | open | `f2` | — | spring |
| Fasten a necklace | [necklace](daily_life/tactile/necklace/README.md) | open | `f8` (restart chain f5 → f7 → f8) | — | spring |
| Sew a running stitch | [sewing](daily_life/tactile/sewing/README.md) | open | `c4` | — | spring |
| Cat's cradle with an elastic band | [cats_cradle](daily_life/tactile/cats_cradle/README.md) | open | `s2c` (stage 2, from stage-1 `fd1r`) | — | spring |

The cat's cradle uses a stretched elastic band. The card task covers one
A-frame. Button fastening had an equally effective open loop on the five-start
retest. The buckle model simulates hands alone.

## Building the solver

The [build helper](../String_World/harness/fem/build.py) copies the required
files into `$SW_OUT/build/fem/<variant>`, applies each patch with zero fuzz,
and builds a double-precision headless `cs_run`. Source and binary identities
are recorded in `source.json` and `build.json`. Keep the pinned tree intact.
The CUDA toolkit, C++20 compiler, CMake, Ninja, Git, patch and zlib development
headers are host prerequisites. Use a CUDA architecture supported by your GPU.

| Variant | Additional patches | Executable override |
| --- | --- | --- |
| `stock` | None | `SW_CS_RUN` |
| `spring` | `springs.diff` | `SW_CS_RUN_SPRING` |
| `buckle` | `springs.diff` and `buckle_patched.diff` | `SW_CS_RUN_PATCHED` |
| `checkpoint` | `springs.diff` and `ckpt.diff` | `SW_CS_RUN_CKPT` |

Build these four together with `bash String_World/harness.sh build-fem stock spring buckle checkpoint`.
The `all` shortcut includes the [shuffle measurement build](../String_World/solvers/FEM/extensions/measurements/README.md).
On a build host without GPU access, pass `--arch 90 --no-device-probe`
for an H100 target. For offline CMake dependencies, pass `--deps DIR` with
unpacked `eigen`, `json`, `spdlog` and `cuda-api-wrappers` directories matching
the versions in the [FEM source](../String_World/solvers/FEM/).
For example, `python3 -B tasks/run.py battery --setup --arch 90 --no-device-probe --deps "$DEPS"`
builds the spring working tree and the patched battery executable.

## Paths

Low-level scripts source [env.sh](../String_World/env.sh) and import
[paths.py](../String_World/paths.py). Set `SW_PY` to the FEM interpreter for
manual stages. `SW_SPRING_SRC` defaults to the external spring tree. The
launcher binds `SW_OUT` within each stage to the printed run directory,
preserving historical names including `sweep/` and `render_audit/`.
The receipt lists required files relative to that directory.
Source, calibration and reference commands are part of task inputs.
[Optional capture and presentation](../Rendering/harness/bimanual/README.md)
are separate from the task stages.
