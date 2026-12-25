# Final object assets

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

The20261116six-object revision reviewed original Harness histories and retained failures, revisions, model/source boundaries and explicit exclusions. Counts reflect distinct evidence, not one Schema per object or per phase. See each HISTORY.md; full indexing is not a claim that every raw value was semantically interpreted.

Pipette keeps the latest `bomex250_guided_release_v6` asset with pouring and return; historical90.539s results remain historical. Bread uses knife cutting. Shoelace material transitions and cloth60.6sreference reset remain explicit. Bare Agent data were not substituted.

Open each `experience/index.html` locally for Event explanations, scalar plots and linked numeric evidence. [Workflow](../String_World_Harness/docs/EVENTS.md).


## Install and use

From the repository root:

```sh
python Objects/fetch_assets.py --all
python Objects/fetch_assets.py --all --verify
python Objects/verify_experience.py
```

Download requires an existing `GH_TOKEN`/`GITHUB_TOKEN` with access to this private
repository, or `--from-dir /path/to/downloaded/release-parts`. The roughly10GB
payload is distributed from this repository’s Release outside Git history and is installed into `Objects/<case>/replay/`.
File hashes, source boundaries and the900-frame sequence mapping are committed
in each object folder and [payloads.json](payloads.json). Rendering code is in
[../Rendering/replay/](../Rendering/replay/README.md); the complete solver source
is in `../String_World_Solver/`. The latest pipette includes pouring and return.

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
