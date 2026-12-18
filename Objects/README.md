# Objects: tasks and curated object assets

All maintained tasks are managed here. Reusable physics and sensors belong in
`String_World/`; shared rendering belongs in `Rendering/`. Follow the root
[README](../README.md) and [AGENTS.md](AGENTS.md) for task documentation and commits.

| Task family | Contents |
| --- | --- |
| [humanoid](humanoid/README.md) | G1 and dual W02 walking, jogging, changing pace, gathering, hand exchanges, a drive to a jump shot, [29-axis dribble feedback](humanoid/O01_basketball/README.md#o01drive-coupled-29-轴运球反馈) and set shooting with independent scoring |
| [humanoid_shot](humanoid_shot/README.md) | O01 set shot with task inputs, per-stage target history, servo checks and a synchronized action viewer |
| [bimanual](bimanual/README.md) | 15 dual-arm tasks, policies, evaluation and 33 archived videos |
| [audio_signal](audio_signal/README.md) | Audio manipulation tasks, scenarios and curated results |
| [robot_arm_lab](robot_arm_lab/README.md) | Interactive robot arm design, MuJoCo state branching, reference video and digital-twin checks |
| [tactile](tactile/README.md) | FEM probe and MuJoCo force-dependent scenarios |

## Task directory

**One task = one folder/README or one named README section.** The sections below
link to the actual task entry points. Shared generators stay with their family;
the per-task ID/config selects the scenario. A seed, note, camera angle or clip
variant is not counted as a separate implementation.

```text
Objects/
  robot_arm_lab/            # browser arm models and measurement checks
  humanoid/                 # family runner and O01 moving basketball tasks
    O01_basketball/         # dribbles, jumps, ball handling and feedback
    O01_olympics/           # three breakdowns, one continuous attack and one-on-one
  humanoid_shot/            # O01.shot, compiled with the shared humanoid harness
  bimanual/                 # one folder + README + run.sh per task
    jenga/      button/      pageturn/     onesheet/    childcap/
    lockpick/   buckle/      battery/      cardtable/   keylock/
    nut/        envelope/    necklace/     sewing/      cats_cradle/
    common/                 # shared task helpers
    render_presets/         # task-owned camera/material presets
    videos/                 # curated historical demonstrations
  audio_signal/             # six named task entries in README
    shakebox/  basketball/  tabledrop/  selfdrop/  clutter/
    make_pluck.py           # harp_pluck; shared run_pluck.sh + configs/
    console/  robot/  physaudio/  # suite UI, visualization and comparisons
  tactile/
    fem/
      README.md             # harp sensing workflow
      tasks/README.md       # seven probe IDs, eight presentation variants
      tasks/gen_string_task.py
      tasks/configs/<id>.json
      tasks/assets/<id>/
    mujoco/
      README.md             # one named section per scene (ten IDs)
      scenes.py             # shared dispatcher and scene functions
      out/<id>/             # archived scene evidence, not source code
  box/  bread/  cloth/  pipette/  rope/  shoelace/  shuffle/
                            # seven object libraries: replay + experience
  pipette/pour/             # pipette_pour: the pour's water re-simulated (MPM) at the recorded timing
```

| Group | Individual task entries | Runner / implementation |
| --- | --- | --- |
| Humanoid basketball | [Moving dribbles, two-hand gather, a drive to a jump shot, crossovers and between-the-legs exchanges](humanoid/O01_basketball/README.md) and [O01.shot](humanoid_shot/README.md) | [basketball.sh](humanoid/basketball.sh) generates each task for [harness.sh humanoid](../String_Agent/docs/HUMANOID.md) |
| Basketball Olympics | [Five tasks from running dribbles to a contested jumper](humanoid/O01_olympics/README.md) | [olympics.sh](humanoid/olympics.sh) checks each player with the humanoid harness and runs a shared native court for the duel |
| Bimanual, 15 tasks | [Complete task table](bimanual/README.md#tasks); each row links its own task README | `bimanual/<task>/run.sh` and task policy/scene/check scripts |
| Audio, six entries | [harp_pluck](audio_signal/README.md#harp_pluck), [shakebox](audio_signal/README.md#shakebox), [basketball](audio_signal/README.md#basketball), [tabledrop](audio_signal/README.md#tabledrop), [selfdrop](audio_signal/README.md#selfdrop), [clutter](audio_signal/README.md#clutter) | Harp uses `run_pluck.sh`; the other five own task folders |
| FEM tactile, harp | [harp_sensing](tactile/fem/README.md#harp_sensing) | Saved-run sensor conversion; `configs/harp_fine.json` selects fine sampling |
| FEM tactile, seven probe IDs | [tension](tactile/fem/tasks/README.md#tension), [thickness](tactile/fem/tasks/README.md#thickness), [count](tactile/fem/tasks/README.md#count), [two_strings](tactile/fem/tasks/README.md#two_strings), [vibration](tactile/fem/tasks/README.md#vibration), [loudness](tactile/fem/tasks/README.md#loudness), [slip_off](tactile/fem/tasks/README.md#slip_off) | Shared `gen_string_task.py <id>`, one config and asset directory per ID; vibration includes the mute variant |
| MuJoCo tactile, ten scenes | [push_t_centred](tactile/mujoco/README.md#push_t_centred), [push_t_off_centre](tactile/mujoco/README.md#push_t_off_centre), [cap_unscrew](tactile/mujoco/README.md#cap_unscrew), [cap_tighten](tactile/mujoco/README.md#cap_tighten), [pipette_first_stop](tactile/mujoco/README.md#pipette_first_stop), [pipette_second_stop](tactile/mujoco/README.md#pipette_second_stop), [button_click](tactile/mujoco/README.md#button_click), [lace_pull](tactile/mujoco/README.md#lace_pull), [rope_twirl](tactile/mujoco/README.md#rope_twirl), [pinch_slip](tactile/mujoco/README.md#pinch_slip) | Shared `scenes.py <id>`; compiled XML, sensor arrays and summaries are separated by ID |
| Pipette pour | [pipette_pour](pipette/pour/README.md) | `pipette/pour/run.sh` stages (simulate, mesh) from the pipette replay payload; close-up renderer in `Rendering/pipette_pour` |

New tasks should normally use this structure; only create directories the task
actually needs:

```text
Objects/<family>/<task>/
  README.md       # goal, author/source, backend/build, commands, checks, limits
  run.sh          # or a documented Python/module entry point
  scene.py        # scene construction and task logic (names may vary)
  policy.py       # only when a policy exists
  configs/        # small inputs and variant parameters
  assets/         # task-owned small assets or manifests for external data
  evaluate.py     # or documented task-specific analysis/check scripts
```

The same fields apply to named sections using a shared runner. New runtime
outputs go under `SW_OUT`, outside Git. Original solver demos (FEM shuffle/harp,
MPM bread tear/snowball/water pour and AERO paper plane) remain documented
baseline/regression examples in the pinned solver snapshot; see the
[solver architecture](../String_World/ARCHITECTURE.md#retained-backend-examples).
They are distinct from the seven replay libraries and the managed suites above.

## Object replay and experience libraries

The seven existing object libraries below keep their original records and replay
semantics. They are separate from the newly integrated task suites.

Each object owns its replay manifest and `experience/` records. Geometry, saved states, full Lab materials and lighting are installed in the same object folder from the versioned release. Generation uses the integrated `event-input`, `event-log`, `schema-input`, and `schema-save` commands; these candidate lessons do not automatically enter new tasks or scientific adoption.

| Object | Events | Candidate Schemas | History review |
|---|---:|---:|---|
| rope | 27 | 6 | [Records](rope/experience/README.md) · [Coverage](rope/experience/HISTORY.md) |
| cloth | 12 | 4 | [Records](cloth/experience/README.md) · [Coverage](cloth/experience/HISTORY.md) |
| shuffle | 7 | 3 | [Records](shuffle/experience/README.md) · [Coverage](shuffle/experience/HISTORY.md) |
| bread | 9 | 5 | [Records](bread/experience/README.md) · [Coverage](bread/experience/HISTORY.md) |
| pipette | 18 | 9 | [Records](pipette/experience/README.md) · [Coverage](pipette/experience/HISTORY.md) |
| shoelace | 16 | 5 | [Records](shoelace/experience/README.md) · [Coverage](shoelace/experience/HISTORY.md) |
| box | 16 | 9 | [Records](box/experience/README.md) |

The 2026-11-16 six-object revision reviewed original Harness histories and retained failures, revisions, model/source boundaries and explicit exclusions. Counts reflect distinct evidence, not one Schema per object or per phase. See each HISTORY.md; full indexing is not a claim that every raw value was semantically interpreted.

Pipette keeps the latest `bomex250_guided_release_v6` asset with pouring and return; historical 90.539 s results remain historical. Bread uses knife cutting. Shoelace material transitions and cloth 60.6 sreference reset remain explicit. Bare Agent data were not substituted.

Open each `experience/index.html` locally for Event explanations, scalar plots and linked numeric evidence. [Workflow](../String_Agent/docs/EVENTS.md).


## Install and use

From the repository root:

```sh
python Objects/fetch_assets.py --all
python Objects/fetch_assets.py --all --verify
python Objects/verify_experience.py
```

The [public replay release](https://github.com/ExcitedButter/String/releases/tag/objects-20261116)
supports anonymous downloads. To try a single case, run `python Objects/fetch_assets.py box`
(59 MB). Use `--from-dir /path/to/downloaded/release-parts` offline. An existing
`GH_TOKEN` or `GITHUB_TOKEN` is optional when downloading from GitHub.

The seven cases total about 9.9 GB of downloads. Allow extra room for temporary files
during extraction. Each payload installs into `Objects/<case>/replay/`.
File hashes, source boundaries and the 900-frame sequence mapping are committed
in each object folder and [payloads.json](payloads.json). Rendering code is in
[../Rendering/replay/](../Rendering/replay/README.md); the complete solver source
is in `../String_World/`. The latest pipette includes pouring and return.

The manifest JSONs are the small index, not a substitute for downloading the
meshes, textures and trajectory arrays. After installation, each object contains
its complete replay payload next to its Events and Schemas. See
[validation/](validation/) for checks and their limits.


## Individual Schema files

Each candidate is stored in `Objects/<case>/experience/schemas/<schema_id>.json`.
There is no aggregate `schemas.json` or Schema index file. Shared method notes,
update records and unassigned Events live in `experience/schema-notes.json`,
without Schema bodies. The readable report links each candidate to its own file.
Schema values, evidence references and Event logs are unchanged by the split.
