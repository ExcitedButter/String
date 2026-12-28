# Measure the original solvers at 30 Hz

The [six measured cases](../../solvers/realtime/README.md) use stock task
programs with smaller inputs. Run from the repository root with an absolute
`SW_OUT` outside the checkout and one available GPU in `CUDA_VISIBLE_DEVICES`.
Use a fresh directory for each run. Run each command separately so a late
trajectory does not prevent the independent geometry or flight checks.

## Setup

Use the [managed environments](../../../REPRODUCIBILITY.md#reproduce-one-task).
Run setup only for the tasks you need. Skip existing installations and builds.

```sh
python3 -B tasks/run.py bread --realtime --setup
python3 -B tasks/run.py snowball --realtime --setup
python3 -B tasks/run.py water_pour --realtime --setup
python3 -B tasks/run.py harp --realtime --setup
python3 -B tasks/run.py shuffle --realtime --setup
python3 -B tasks/run.py paper_plane --realtime --setup

export CUDA_MODULE_LOADING=EAGER
work="$SW_OUT/stock-30hz"
mkdir -p "$work"
mpm="$SW_OUT/envs/mpm/bin/python"
fem="$SW_OUT/envs/fem/bin/python"
air="$SW_OUT/envs/aero/bin/python"
cs="$SW_OUT/build/fem/stock/build/release/cs_run"
aero="$SW_OUT/build/aero/rig/build/release/aero_run"
```

## Bread, snow and water

[mpm.py](mpm.py) reads the original task recipes, changes their resolution
and step flags, and runs the original entry points. For water, use the
cell culture replay cache produced by the managed task. If it is missing,
fetch it with `python3 -B tasks/fetch_assets.py cell_culture --root "$SW_OUT/replays"`.

```sh
export SW_CELL_CULTURE_REPLAY="$SW_OUT/replays/cell_culture/replay"
"$mpm" -Bu -m String_World.harness.realtime.mpm bread "$work/bread" > "$work/bread.log" 2>&1
"$mpm" -Bu -m String_World.harness.realtime.mpm snowball "$work/snowball" > "$work/snowball.log" 2>&1
"$mpm" -Bu -m String_World.harness.realtime.mpm water_pour "$work/water" > "$work/water.log" 2>&1
```

Read the original verdict in each log, the invocation in `inputs.json`
and the interval array in `timing.json`. Bread uses a process-local Python
audit hook to timestamp successive PLY opens. Snow uses PLY modification
times, so measure on a local filesystem with sub-millisecond or millisecond
timestamps. Water uses the synchronized step batches in `log.csv` and
checks each saved particle array against the recorded container poses.
Keep all files in `run/` until validation finishes.

## Harp, card shuffle and paper plane

[prepare.py](prepare.py) writes the meshes and scene JSON. The commands below
call the stock binaries directly. Select `--stock-only` on the [clock checker](deadlines.py)
to reject output marked with an extension configuration or audit file.
Use the managed binary paths above to establish which build ran.

```sh
harp="$work/harp"
"$fem" -Bm String_World.harness.realtime.prepare harp "$harp" --measured
"$cs" "$harp/scene.json" --output "$harp/run" --quiet > "$harp/physics.log" 2>&1
"$fem" -Bm String_World.harness.realtime.deadlines harp "$harp/run" --stock-only --per-frame > "$harp/timing.json"

cards="$work/shuffle"
"$fem" -Bm String_World.harness.realtime.prepare shuffle "$cards" --measured
"$cs" "$cards/scene.json" --output "$cards/run" --frames 1815 --quiet > "$cards/physics.log" 2>&1
"$fem" -Bm String_World.harness.realtime.deadlines shuffle "$cards/run" --stock-only --per-frame > "$cards/timing.json"

plane="$work/plane"
"$fem" -Bm String_World.harness.realtime.prepare paper_plane "$plane" --measured
"$aero" "$plane/scene.json" --output "$plane/run" --frames 480 --quiet > "$plane/physics.log" 2>&1
"$fem" -Bm String_World.harness.realtime.deadlines paper_plane "$plane/run" --stock-only --per-frame > "$plane/timing.json"
```

The timing commands return 0 for a passing run. A completed run with late
frames returns 1 and writes the report. Check the original logs if a solver
or validation step fails. For FEM and AERO, inspect `checks_ok`, `late`,
`tail_ms` and `tail_budget_ms` separately. The coupled AERO cost includes
both the shell and the air.

## Independent task checks

The harp checker validates the full step count, contact and fixed endpoints.
Use the original flight validators for the plane and the [triangle clearance
test](deck.py) for the cards. Skip the two installation lines if that
environment already exists.

```sh
"$air" -Bm String_World.harness.aero.verify "$plane/run" "$plane/strict.json" --strict
"$air" -Bm String_World.harness.realtime.flight "$plane"

clearance="$SW_OUT/envs/clearance/bin/python"
uv venv --python 3.11 "$SW_OUT/envs/clearance"
uv pip install --python "$clearance" numpy==2.4.6 python-fcl==0.7.0.11
"$clearance" -Bm String_World.harness.realtime.deck "$cards/run" > "$cards/gaps.json"
```

The [experimental extension instructions](EXTENSIONS.md) are separate.
No extension build is used for the results on the project homepage.
