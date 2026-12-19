# Tasks

Choose a task below. Each directory contains its own inputs, variants, checks and instructions.
Run commands from the repository root. Set `SW_OUT` outside the checkout for new results.

## Task directory

| Task | What you can do |
| --- | --- |
| [basketball](basketball/README.md) | Replay the G1 and W02 clips, run ball handling and set shots, or localize a dribble by sound. |
| [B12](B12/README.md) | Inspect the three-arm recording frame by frame and restart the dry strand release experiment. |
| [B13](B13/README.md) | Inspect the pipette transfer, pour, tactile stops and replay evidence. |
| [battery](battery/README.md) | Seat a battery in a hand-held box using touch. |
| [box](box/README.md) | Fold a paper box. |
| [bread](bread/README.md) | Cut and serve bread. |
| [buckle](buckle/README.md) | Release a stiff side-release buckle. |
| [button](button/README.md) | Fasten a garment by passing a button through a buttonhole. |
| [button_press](button_press/README.md) | Press a switch through its click point with a fingertip. |
| [cardtable](cardtable/README.md) | Balance two cards in an A-frame. |
| [cats_cradle](cats_cradle/README.md) | Form a cat’s cradle with an elastic band. |
| [childcap](childcap/README.md) | Open a child-resistant cap with two hands. |
| [cloth](cloth/README.md) | Fold a T-shirt. |
| [clutter](clutter/README.md) | Identify which occluded object fell last. |
| [envelope](envelope/README.md) | Insert a letter into an envelope. |
| [harp](harp/README.md) | Pluck a harp string and inspect sound, vibration and tactile signals. |
| [jenga](jenga/README.md) | Find loose blocks by touch and pull them out. |
| [keylock](keylock/README.md) | Open a lock with a key. |
| [lockpick](lockpick/README.md) | Inspect the simulated pin-tumbler manipulation task. |
| [necklace](necklace/README.md) | Fasten a necklace. |
| [nut](nut/README.md) | Thread a nut onto a bolt. |
| [onesheet](onesheet/README.md) | Lift a single sheet from a stack. |
| [pageturn](pageturn/README.md) | Turn one page by touch. |
| [pinch_slip](pinch_slip/README.md) | Inspect slip during a thumb and index finger pinch. |
| [push_t](push_t/README.md) | Compare centred and off-centre pushes of a T-shaped block. |
| [robot_arm_lab](robot_arm_lab/README.md) | Design an arm in the browser and check its motion in MuJoCo. |
| [rope](rope/README.md) | Knot a rope or inspect contact during a twirl. |
| [screw_cap](screw_cap/README.md) | Compare tightening and loosening a winged cap by touch. |
| [selfdrop](selfdrop/README.md) | Localize a ball that falls toward the robot, out of view. |
| [sewing](sewing/README.md) | Sew a running stitch. |
| [shakebox](shakebox/README.md) | Tell a loose object from a fixed one by shaking the box. |
| [shoelace](shoelace/README.md) | Tie a shoelace or inspect fingertip contact during a pull. |
| [shuffle](shuffle/README.md) | Shuffle cards. |
| [tabledrop](tabledrop/README.md) | Localize a ball after it rolls off the far edge of a table. |

[Two-arm setup](BIMANUAL.md) · [Audio](AUDIO.md) · [Touch](TACTILE.md) · [Basketball controls](basketball/CONTROLS.md) · [Repository guide](../GUIDE.md)

The shared solver lives in [String World](../String_World/ARCHITECTURE.md).
[Rendering](../Rendering/README.md) provides the common viewers and camera tools.
The [agent](../String_Agent/README.md) runs experiments and reviews evidence.
The [migration record](layout-migration.json) preserves the upstream authors and file locations.

## Object replay and experience libraries

Each of these seven tasks owns its replay manifest and `experience/` records. Geometry, saved states, full Lab materials and lighting are installed in the same task folder from the versioned release. Generation uses the integrated `event-input`, `event-log`, `schema-input`, and `schema-save` commands; these candidate lessons do not automatically enter new tasks or scientific adoption.

| Object | Events | Candidate Schemas | History review |
|---|---:|---:|---|
| rope | 27 | 6 | [Records](rope/experience/README.md) · [Coverage](rope/experience/HISTORY.md) |
| cloth | 12 | 4 | [Records](cloth/experience/README.md) · [Coverage](cloth/experience/HISTORY.md) |
| shuffle | 7 | 3 | [Records](shuffle/experience/README.md) · [Coverage](shuffle/experience/HISTORY.md) |
| bread | 9 | 5 | [Records](bread/experience/README.md) · [Coverage](bread/experience/HISTORY.md) |
| B13 (pipette) | 18 | 9 | [Records](B13/experience/README.md) · [Coverage](B13/experience/HISTORY.md) |
| shoelace | 16 | 5 | [Records](shoelace/experience/README.md) · [Coverage](shoelace/experience/HISTORY.md) |
| box | 16 | 9 | [Records](box/experience/README.md) |

The 2026-11-16 six-object revision reviewed original Harness histories and retained failures, revisions, model/source boundaries and explicit exclusions. Counts reflect distinct evidence, not one Schema per object or per phase. See each HISTORY.md; full indexing is not a claim that every raw value was semantically interpreted.

Pipette keeps the latest `bomex250_guided_release_v6` asset with pouring and return; historical 90.539 s results remain historical. Bread uses knife cutting. Shoelace material transitions and cloth 60.6 s reference reset remain explicit. Bare Agent data were not substituted.

Open each `experience/index.html` locally for Event explanations, scalar plots and linked numeric evidence. [Workflow](../String_Agent/docs/EVENTS.md).


## Install and use

From the repository root:

```sh
python tasks/fetch_assets.py --all
python tasks/fetch_assets.py --all --verify
python tasks/verify_experience.py
```

The [public replay release](https://github.com/ExcitedButter/String/releases/tag/objects-20261116)
supports anonymous downloads. To try a single case, run `python tasks/fetch_assets.py box`
(59 MB). Use `--from-dir /path/to/downloaded/release-parts` offline. An existing
`GH_TOKEN` or `GITHUB_TOKEN` is optional when downloading from GitHub.

The seven cases total about 9.9 GB of downloads. Allow extra room for temporary files
during extraction. Each payload installs into `tasks/<case>/replay/`.
File hashes, source boundaries and the 900-frame sequence mapping are committed
in each object folder and [downloads.json](downloads.json). Rendering code is in
[../Rendering/replay/](../Rendering/replay/README.md); the complete solver source
is in `../String_World/`. The latest pipette includes pouring and return.

The downloader uses `downloads.json` for the release parts and `replay/files.json` in each task to check every extracted file. After installation, each object contains
its complete replay payload next to its Events and Schemas. See
[historical validation](../Rendering/replay/verification/) for checks and their limits.


## Individual Schema files

Each candidate is stored in `tasks/<case>/experience/schemas/<schema_id>.json`.
There is no aggregate `schemas.json` or Schema index file. Shared method notes,
update records and unassigned Events live in `experience/schema-notes.json`,
without Schema bodies. The readable report links each candidate to its own file.
Schema values, evidence references and Event logs are unchanged by the split.
