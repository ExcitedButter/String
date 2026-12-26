# Tasks

[Task directory and run status](#task-directory) · [Run one task](#run-a-task) · [Check a group](#check-a-group-of-tasks)

Each task has one stable ID inside a group directory. Seeds, controls, sensor variants, presets and
recorded evidence stay with their owner. Shared numerical code lives in
[STRING World](../String_World/README.md), robot control in [STRING Agent](../String_Agent/README.md)
and presentation in [Rendering](../Rendering/README.md).

## Video library

[Daily Life](daily_life/README.md) has 36 task IDs. Its two demo folders are
[Precise Force Control](daily_life/precise_force_control/README.md) (01–13)
and [Tactile](daily_life/tactile/README.md) (14–32). The first includes a
link to the archived dressing video. Six more demos are listed in the repository. [Olympics](Olympics/README.md)
has one basketball task with five clips (A1–A5). The [video index](videos.json)
lists 42 numbered demos and five alternate replays with source paths, frame
counts and SHA-256 checksums. Folding and launching a paper plane share one
task ID. Demo numbers identify videos within a collection. Use stable task IDs
for commands and run records.
The other group directories are reserved for completed releases.

A clip can show recorded motion, an earlier simulation or a reference scene.
The review below counts completed runs separately. The arm comparison uses
three 90-frame MuJoCo trajectories. The other selections come from existing
project footage. The four impact and localization clips retain their sound.

## Run a task

From the checkout root with Python 3.11 and `uv`, use the same ID and variant
for setup, checking and execution. Replace `box` to run any task in the table.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py --list
python3 -B tasks/run.py box --plan
python3 -B tasks/run.py box --setup
python3 -B tasks/run.py box --check
python3 -B tasks/run.py box
```

Read `receipt.json` and `logs/` in the printed directory. Each run has a new
path. The [reproduction guide](../REPRODUCIBILITY.md#reproduce-one-task)
explains versions, external caches, offline parts and acceptance checks.
Keep `--prepare` on all three commands for CPU-only FEM preparation.
Use [the receipt audit](../REPRODUCIBILITY.md#audit-existing-runs) to identify
missing runs, changed files or incomplete controls across a directory.

[Real-Time Requirements](../String_World/solvers/realtime/README.md)

### Check a group of tasks

[The suite runner](suite.py) invokes the individual recipes in sequence and
audits their receipts against the current source. Use a fresh output directory.
Preview commands with `--plan`. Add `--setup` for initial installation.
The CPU check runs 32 non-CUDA workflows and prepares the inputs of the 33
CUDA workflows. It includes the seven public recording downloads, about
9.92 GB in total. Reuse an existing cache with `--replay-root DIR`. Pass
`--film-root DIR` for existing clip files. No command generates new video.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/suite.py cpu --setup --out "$SW_OUT/check-cpu"
```

| Group | What must pass |
| --- | --- |
| `trajectories` | Six numerical W2 reconstructions. Supplying `--records-root DIR` requires all six to use the full production records. |
| `archive` | The six detailed reconstructions and six checks of the published clips with their original records. Requires `--records-root DIR`. |
| `cpu` | All 65 input or execution checks, including exact historical touch arrays. |
| `all` | All 65 full runs including controls. Select a free CUDA device first. This can take days. `--reuse-device` enables supported FEM workers. |

After setup, individual failures do not stop the remaining tasks. The command
returns a nonzero exit code if any task or the audit fails. Inspect `audit.json`,
the per-task logs and, on failure, `failures.json`. Solve failures stay visible
even when the saved partial results are readable. See the [reproduction and
safety report](../SAFETY_CHECK.md) for measured outcomes and limitations.

| Workload | Entry point |
| --- | --- |
| Recorded surfaces | `box`, `bread`, `cell_culture`, `cloth`, `rope`, `shoelace`, `shuffle`. Read all 900 frames with zero solver steps. |
| [Fingertip sensing](TACTILE.md) | `button_press`, `pinch_slip`, `push_t`, `screw_cap`, plus `--variant tactile` for `rope`, `cell_culture` and `shoelace` |
| [Bimanual contact](BIMANUAL.md) | 15 task-specific policies with explicit solver builds and controls |
| [Impact and string audio](AUDIO.md) | `selfdrop`, `tabledrop`, `clutter`, `shakebox`, `harp`. Use `harp --variant all47` for isolated notes or `harp --variant performance` for the arpeggio. |
| Humanoid control in [basketball](Olympics/basketball/README.md) | Recorded kinematics or `--variant controls` for a walk and set shot |
| [Robot arm](daily_life/robot_arm_lab/README.md) | Model import, joint limits and kinematics |
| Filament contact in [surgery](daily_life/surgery/README.md) | Three-arm recording and 132-interval friction experiment. Use `--variant recording` for the recorded capture alone. |

## Six STRING World shots

Each [shot specification](../Rendering/harness/film/README.md#six-source-clips)
names a task variant, the video and decoded-frame checksums and the reference
field reading. Use `--variant film` on setup, check and run to verify a
published clip in memory. Pass `--film-root PATH` to the run to read local
copies. A reference check performs zero solver steps.

All six tasks support `--variant trajectory` on the CPU. This reads the
shot clock and measurements without generating media. The public inputs
recover different levels of detail. Pass `--records-root DIR` only if you
have the production archive with `DIR/world` and `DIR/仿真记录`. It adds
checks and more samples where available. A trajectory check never starts
a new dynamics solve.

### Transfer the original numerical records

Owners of the production archive can create one local ZIP containing only
the checked records. Set `RECORDS` to the directory with `world` and
`仿真记录`. The [transfer tool](shot_archive.py) reads the 1,134 checked
shot inputs plus eight original files for geometry, pose and sound. It
checks names and content against the task digests. No footage, scripts
or scratch folders are included. The ZIP is separate from the public
recordings and needs about 2.11 GB, plus as much again to unpack.

```sh
python3 -B tasks/shot_archive.py "$SW_OUT/w2-records.zip" --pack "$RECORDS"
```

For an offline handoff, install the `bread`, `cell_culture` and `shuffle`
replays on the packing machine. The following command adds just five
scene files from the public releases. Both archive forms have an exact
allowlist. Keep private production records with authorized collaborators.

```sh
python3 -B tasks/shot_archive.py "$SW_OUT/w2-offline.zip" --pack "$RECORDS" \
  --replay-root "$SW_OUT/replays"
```

The offline archive contains 1,147 files, about 2.20 GB. It makes all
six `trajectory` checks independent of replay downloads once the source
checkout and numeric Python environment are installed. It excludes the
published clips, full public replays, runtimes and simulator builds.

On the receiving machine use Python 3.11 or later. The unpacker creates
a new directory. Set the ZIP path to `w2-records.zip` if you have the
smaller archive. In that case three readers also need the full public
replays. A supplied `--replay-root` or `--from-dir` explicitly selects the
public replay path even with the larger archive.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/shot_archive.py "$SW_OUT/w2-offline.zip" --unpack "$SW_OUT/w2-records"
python3 -B tasks/suite.py trajectories --setup --records-root "$SW_OUT/w2-records" \
  --out "$SW_OUT/w2-motion"
```

### Run the six trajectory readers

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/suite.py trajectories --setup --out "$SW_OUT/w2-public"
```

The setup command creates the shared `numeric` Python environment. Shuffle,
water and bread download public recordings once. See the
[offline instructions](../REPRODUCIBILITY.md#environments-and-external-data).

With the unpacked original records, run both numerical and reference
checks in a fresh directory. Add `--film-root DIR` only to the film
executions if the original clips are already available locally.

```sh
check="$SW_OUT/w2-check"
for variant in trajectory film
do
  python3 -B tasks/run.py harp --variant "$variant" --setup || exit 1
  for id in harp shuffle paper_plane bread snowball water_pour
  do
    python3 -B tasks/run.py "$id" --variant "$variant" --check || exit 1
    python3 -B tasks/run.py "$id" --variant "$variant" --records-root "$SW_OUT/w2-records" \
      --out "$check/$id/$variant" || exit 1
  done
done
python3 -B tasks/audit.py "$check" --require archive --strict-source
```

This requires all 12 checks. A public subset of the particle or node
tracks cannot satisfy the production archive check. All 12 use zero
solver steps. Run the experiments below for independent dynamics.

| ID | View | Numerical or recorded variant |
| --- | --- | --- |
| [`paper_plane`](daily_life/paper_plane/README.md) | Dryer blowing across a held and released plane | `coupled`, `shell` control |
| [`water_pour`](daily_life/water_pour/README.md) | Grasped tube pouring into a beaker | `robot` for physics, `scripted` for the isolated tube |
| [`shuffle`](daily_life/shuffle/README.md) | Two hands and 54 playing cards | `contact` for positions and nodal forces, `simulation` for stock FEM, `recording` for surfaces |
| [`bread`](daily_life/bread/README.md) | Knife cutting a loaf | `trajectory` for the shot, `recording` for the full sequence, `tear` for a different experiment |
| [`snowball`](daily_life/snowball/README.md) | Snow compacted between two palms | `simulation` for the MPM scene |
| [`harp`](daily_life/harp/README.md) | Two-hand arpeggio | `performance`, individual plucks under `simulation` or `all47` |

### Recover the six scientific insets

[check_insets.py](check_insets.py) recomputes the measurements and sampling
used inside the six shots. Use the full numerical records from the transfer
step. No clip, browser or GPU is required. On Linux use Python 3.11 and
the numeric environment from the trajectory setup.

```sh
"$SW_OUT/envs/numeric/bin/python" -B tasks/check_insets.py \
  --records-root "$RECORDS" --out "$SW_OUT/insets" --strict
```

Read `report.json` and each task's `inset.json`. The full pass covers
894 shot times. Add `--task ID` to check one task in a new directory.
`--strict` additionally requires the original water array digest, which
can be sensitive to numerical library versions. The calculation uses the
recorded states and makes zero new solver steps. The following checks do
not test shading, editing, text rasterization or equipment calibration.

| Task | What the check recovers |
| --- | --- |
| [bread](daily_life/bread/README.md#check-the-cut-across-the-blade) | Local stretch, separated bonds and proximity on a cross section |
| [water_pour](daily_life/water_pour/README.md#recover-the-beaker-section) | Glass clearance, velocities and the earlier vorticity panel. Check the [published Weber number](daily_life/water_pour/README.md#recover-the-jet-cross-section) separately. |
| [paper_plane](daily_life/paper_plane/README.md#check-the-side-view-and-the-solver-residuals) | Normal speed, force directions and equivalent pressure |
| [shuffle](daily_life/shuffle/README.md#recover-the-deck-side-view) | Middle rows, near pairs and loaded cards |
| [snowball](daily_life/snowball/README.md#check-the-held-snow-and-nearby-hand-motion) | Packing, slip and estimated support |
| [harp](daily_life/harp/README.md#check-string-modes-and-support-forces) | Arc length, eight mode coefficients and endpoint slopes |

### Locate a physical sample in the feature

[check_feature.py](check_feature.py) maps the six individual 30 Hz clips to
the current, v23 master and extended STRING World cuts. Use the results of
`suite.py trajectories`, `suite.py archive` or the offline kit's `results`
directory. The first command reads just the saved numerical clocks. The
second also uses FFmpeg and ffprobe on existing local inputs. Set `FEATURE`
to the 1080p film, `CLIPS` to the published W2 directory and `EVOLUTION` to
the optional 25-second simulator self-evolution clip. Omit both the last
flag and its value when that clip is unavailable.

```sh
PY="$SW_OUT/envs/numeric/bin/python"
"$PY" -B tasks/check_feature.py --results "$SW_OUT/w2-motion" --out "$SW_OUT/feature.json"
"$PY" -B tasks/check_feature.py --results "$SW_OUT/w2-motion" --out "$SW_OUT/film-check.json" \
  --feature "$FEATURE" --film-root "$CLIPS" --evolution "$EVOLUTION"
```

Frames are zero-based. Look up `tasks.<id>.frames` in the JSON. Each row
lists the feature frame, the individual clip frame(s) and the original
simulation time for each contributing layer. The seconds in a layer refer
to that task's saved clock. Divide the feature frame by 30 for film time.

| Task | Feature frames, inclusive | Source edit |
| --- | ---: | --- |
| [water_pour](daily_life/water_pour/README.md#recover-the-jet-cross-section) | 426–640 | F0–119, with a wipe to F220–239 during the last 20 frames, then F240–334 |
| [paper_plane](daily_life/paper_plane/README.md#string-world-shot) | 686–1078 | All 393 frames |
| [shuffle](daily_life/shuffle/README.md#string-world-shot) | 1124–1483 | All 360 frames |
| [bread](daily_life/bread/README.md#string-world-shot) | 1529–1889 | All 361 frames, including 12 dual-layer frames |
| [snowball](daily_life/snowball/README.md#string-world-shot) | 1935–2275 | All 341 frames |
| [harp](daily_life/harp/README.md#string-world-shot) | 2321–2812 | A cubic time map shortens the room shot by 60 frames. All 208 graph samples remain. |

The map covers 2,162 scene frames. It skips the 426-frame introduction
and five 45-frame camera moves. It indexes 886 panel samples, including
the partially visible transition and the zero-weight start of the wipe.
Of the 894 source readings, the first eight water readings are absent.
For the self-evolution segment, the current and master cuts start at
F4907 and the extended cut at F5878. All three use 750 frames.

The optional check verifies file digests and chapter positions before
comparing 160 × 90 block averages of luminance. It also measures the error
with the source shifted 15 frames either way, excluding the water wipe
from those controls. It does not inspect final audio, certify pixel equality
or perform a new dynamics solve.

### Compare projected geometry to existing clips

Use the detailed trajectories and FFmpeg to measure local edge agreement.
`CLIPS` contains the six original MP4 files, `RECORDS` is the unpacked
record archive and `RUNS` is the output of `tasks/suite.py trajectories`.
The standalone numerical kit uses `RUNS="$work/results"` with one directory
per task and no nested `trajectory` folder. The loop accepts both layouts.

```sh
for id in bread water_pour paper_plane shuffle snowball harp
do
    trial="$RUNS/$id/trajectory"
    if [ ! -f "$trial/receipt.json" ]; then trial="$RUNS/$id"; fi
    "$SW_OUT/envs/numeric/bin/python" -B tasks/check_views.py "$id" "$trial" \
      --records-root "$RECORDS" --film-root "$CLIPS" --out "$SW_OUT/contours/$id.json"
done
```

The [measurement](check_views.py) checks the trajectory against its
receipt, verifies the original clip checksum and decodes luminance in
memory. For mesh and line probes, `fraction` counts samples and
`length_fraction` weights each sample by the projected length it represents.
Use the latter when comparing meshes with different triangle sizes, such
as the dryer's production housing and collision mesh. Compare each score
with its two shifted controls. The liquid check samples the projected
containers separately. See [probe geometry and limits](../Rendering/harness/film/README.md#contour-checks)
and the [harp insert check](daily_life/harp/README.md#check-the-sound-insert).
Use separate tests for forces, time integration and material accuracy.
The command produces only JSON.

## Task directory

The [26 December 2026 review](../SAFETY_CHECK.md#逐项复查) covered **37 tasks and 65 variants**.
For **24 tasks**, every variant has a completed run. Two have partial coverage.
The paper plane's `coupled` run and the snowball's `simulation` still lack a
verified completion. The remaining **11 tasks** have verified inputs and
reference material but no complete run receipt.

Use the names below with `--variant`. Each variant appears in one column.

- **29 reruns** passed the output checks and matched the recorded source hashes.
- **23 variants** have verified outputs from earlier runs only. At least one recorded source file has since changed.
- **13 variants** have verified inputs. A complete run remains unconfirmed.

A completed run covers its stated checks. A replay reads saved states, and
a film check verifies a reference clip. See the [physical findings](../SAFETY_CHECK.md#逐项复查)
for contact errors, missed targets and other limitations.

| Task | What you can do | Rerun | Earlier only | Unconfirmed |
| --- | --- | --- | --- | --- |
| [basketball](Olympics/basketball/README.md) | Replay the G1 and W02 clips, run ball handling and set shots, or localize a dribble by sound. | `recording` | `controls`, `olympics`, `audio` | — |
| [battery](daily_life/tactile/battery/README.md) | Seat a battery in a hand-held box using touch. | — | — | `simulation` |
| [box](daily_life/box/README.md) | Fold a paper box. | `recording` | — | — |
| [bread](daily_life/bread/README.md) | Cut and serve bread. | `recording`, `trajectory`, `film` | `tear` | — |
| [buckle](daily_life/tactile/buckle/README.md) | Release a stiff side-release buckle. | — | — | `simulation` |
| [button](daily_life/tactile/button/README.md) | Fasten a garment by passing a button through a buttonhole. | — | — | `simulation` |
| [button_press](daily_life/tactile/button_press/README.md) | Press a switch through its click point with a fingertip. | `tactile` | — | — |
| [cardtable](daily_life/tactile/cardtable/README.md) | Balance two cards in an A-frame. | — | — | `simulation` |
| [cats_cradle](daily_life/tactile/cats_cradle/README.md) | Form a cat’s cradle with an elastic band. | — | `simulation` | — |
| [cell_culture](daily_life/cell_culture/README.md) | Inspect the pipette transfer, pour, tactile stops and replay evidence. | `recording`, `tactile` | `pour` | — |
| [childcap](daily_life/tactile/childcap/README.md) | Open a child-resistant cap with two hands. | — | — | `simulation` |
| [cloth](daily_life/cloth/README.md) | Fold a T-shirt. | `recording` | — | — |
| [clutter](daily_life/clutter/README.md) | Identify which occluded object fell last. | — | `simulation` | — |
| [envelope](daily_life/tactile/envelope/README.md) | Insert a letter into an envelope. | — | `simulation` | — |
| [harp](daily_life/harp/README.md) | Pluck a harp string and inspect sound, vibration and tactile signals. | `trajectory`, `film` | `simulation`, `all47`, `probes`, `performance` | — |
| [jenga](daily_life/tactile/jenga/README.md) | Find loose blocks by touch and pull them out. | — | — | `simulation` |
| [keylock](daily_life/tactile/keylock/README.md) | Open a lock with a key. | — | `simulation` | — |
| [lockpick](daily_life/tactile/lockpick/README.md) | Inspect the simulated pin-tumbler manipulation task. | — | — | `simulation` |
| [necklace](daily_life/tactile/necklace/README.md) | Fasten a necklace. | — | — | `simulation` |
| [nut](daily_life/tactile/nut/README.md) | Thread a nut onto a bolt. | — | `simulation` | — |
| [onesheet](daily_life/tactile/onesheet/README.md) | Lift a single sheet from a stack. | — | — | `simulation` |
| [pageturn](daily_life/tactile/pageturn/README.md) | Turn one page by touch. | — | — | `simulation` |
| [paper_plane](daily_life/paper_plane/README.md) | Release a folded paper plane across a 12 m/s dryer jet. | `trajectory`, `film` | `shell` | `coupled` |
| [pinch_slip](daily_life/tactile/pinch_slip/README.md) | Inspect slip during a thumb and index finger pinch. | `tactile` | — | — |
| [push_t](daily_life/tactile/push_t/README.md) | Compare centred and off-centre pushes of a T-shaped block. | `tactile` | — | — |
| [robot_arm_lab](daily_life/robot_arm_lab/README.md) | Design an arm in the browser and check its motion in MuJoCo. | `kinematics` | — | — |
| [rope](daily_life/rope/README.md) | Knot a rope or inspect contact during a twirl. | `recording`, `tactile` | — | — |
| [screw_cap](daily_life/tactile/screw_cap/README.md) | Compare tightening and loosening a winged cap by touch. | `tactile` | — | — |
| [selfdrop](daily_life/selfdrop/README.md) | Localize a ball that falls toward the robot, out of view. | — | `simulation` | — |
| [sewing](daily_life/tactile/sewing/README.md) | Sew a running stitch. | — | — | `simulation` |
| [shakebox](daily_life/shakebox/README.md) | Tell a loose object from a fixed one by shaking the box. | — | `simulation` | — |
| [shoelace](daily_life/shoelace/README.md) | Tie a shoelace or inspect fingertip contact during a pull. | `recording`, `tactile` | — | — |
| [shuffle](daily_life/shuffle/README.md) | Shuffle cards. | `recording`, `trajectory`, `film` | `simulation`, `contact` | — |
| [snowball](daily_life/snowball/README.md) | Compact loose snow with two hands and lift the ball. | `trajectory`, `film` | — | `simulation` |
| [surgery](daily_life/surgery/README.md) | Inspect the three-arm recording frame by frame and restart the dry strand release experiment. | `recording` | `friction` | — |
| [tabledrop](daily_life/tabledrop/README.md) | Localize a ball after it rolls off the far edge of a table. | — | `simulation` | — |
| [water_pour](daily_life/water_pour/README.md) | Pour water from a moving tube and check particle transport. | `trajectory`, `film` | `robot`, `scripted` | — |

[Two-arm setup](BIMANUAL.md) · [Audio](AUDIO.md) · [Touch](TACTILE.md) · [Basketball controls](Olympics/basketball/CONTROLS.md) · [Repository overview](../README.md)

The shared solver lives in [String World](../String_World/README.md).
[Rendering](../Rendering/README.md) provides the common viewers and camera tools.
The [agent](../String_Agent/README.md) runs experiments and reviews evidence.
The [migration record](layout-migration.json) preserves the upstream authors and file locations.

## Object replay and experience libraries

Each of these seven tasks owns its replay manifest and `experience/` records. Geometry, saved states, full Lab materials and lighting are available in the versioned release. Generation uses the integrated `event-input`, `event-log`, `schema-input`, and `schema-save` commands; these candidate lessons do not automatically enter new tasks or scientific adoption.

| Object | Events | Candidate Schemas | History review |
|---|---:|---:|---|
| rope | 27 | 6 | [Records](daily_life/rope/experience/README.md) · [Coverage](daily_life/rope/experience/HISTORY.md) |
| cloth | 12 | 4 | [Records](daily_life/cloth/experience/README.md) · [Coverage](daily_life/cloth/experience/HISTORY.md) |
| shuffle | 7 | 3 | [Records](daily_life/shuffle/experience/README.md) · [Coverage](daily_life/shuffle/experience/HISTORY.md) |
| bread | 9 | 5 | [Records](daily_life/bread/experience/README.md) · [Coverage](daily_life/bread/experience/HISTORY.md) |
| [Cell culture](daily_life/cell_culture/README.md) (pipette) | 18 | 9 | [Records](daily_life/cell_culture/experience/README.md) · [Coverage](daily_life/cell_culture/experience/HISTORY.md) |
| shoelace | 16 | 5 | [Records](daily_life/shoelace/experience/README.md) · [Coverage](daily_life/shoelace/experience/HISTORY.md) |
| box | 16 | 9 | [Records](daily_life/box/experience/README.md) |

The 2026-11-16 six-object revision reviewed original Harness histories and retained failures, revisions, model/source boundaries and explicit exclusions. Counts reflect distinct evidence, not one Schema per object or per phase. See each HISTORY.md; full indexing is not a claim that every raw value was semantically interpreted.

Pipette keeps the latest `bomex250_guided_release_v6` asset with pouring and return; historical 90.539 s results remain historical. Bread uses knife cutting. Shoelace material transitions and cloth 60.6 s reference reset remain explicit. Bare Agent data were not substituted.

Open each `experience/index.html` locally for Event explanations, scalar plots and linked numeric evidence. [Workflow](../String_Agent/harness/docs/EVENTS.md).


## Verify the evidence

Run `python3 -B tasks/verify_experience.py` from the repository root to
check all 298 numerical references. Archive downloads use
[downloads.json](downloads.json) and each object's `replay/files.json`.
See [download sizes and offline installation](../REPRODUCIBILITY.md#download-only-the-cases-you-need)
and [historical verification](../Rendering/harness/replay/verification/).

## Individual Schema files

Each candidate is stored in `tasks/daily_life/<case>/experience/schemas/<schema_id>.json`.
There is no aggregate `schemas.json` or Schema index file. Shared method notes,
update records and unassigned Events live in `experience/schema-notes.json`,
without Schema bodies. The readable report links each candidate to its own file.
Schema values, evidence references and Event logs are unchanged by the split.
