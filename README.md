# Four-part String_World workspace

This repository has four main folders, plus `Bimanual_Tasks/` with the code of the bimanual robot tasks:

| Folder | Contents |
|---|---|
| [String_World_Harness](String_World_Harness/README.md) | Agent workflow, experiment runner, physical queries, Event/Schema generation and tests |
| [String_World_Solver](String_World_Solver/README.md) | Full original `ExcitedButter/String_World` solver source, with provenance checksums |
| [Rendering](Rendering/README.md) | Lab/Pretty source snapshots and portable replay renderers |
| [Objects](Objects/README.md) | Seven final objects, saved states, models/materials, Events and one JSON file per Schema |
| [Bimanual_Tasks](Bimanual_Tasks/README.md) | Code of the 15 bimanual tasks (YAM arms + Sharpa hands, FEM contact, force-controlled fingertips), solver patches and the Lab render pipeline; outputs stay outside the repository |

## Get the source

```sh
git clone https://github.com/ExcitedButter/String_World.git
cd String_World
```

The solver source is included directly in `String_World_Solver/`; no submodule or
second repository is required. Its original Git history is retained, and
`String_World_Harness/integrations/String_World-solver-files.json` records every original file.
See [String_World_Solver/README.md](String_World_Solver/README.md) for its own environment and
build instructions. Run those commands from inside `String_World_Solver/`.

## Final object data and replay

Small records and replay manifests are in Git. Large exact state/mesh/texture
payloads are versioned [release assets](https://github.com/ExcitedButter/String_World/releases/tag/objects-20261116) in this same repository with SHA-256 verification; the download
command installs them inside each `Objects/<case>/replay/` directory. Private
release downloads require an existing `GH_TOKEN`/`GITHUB_TOKEN` with read access;
`--from-dir` also accepts release parts downloaded separately.

```sh
python Objects/fetch_assets.py --all
python Objects/verify_experience.py
python -m pip install -r Rendering/replay/requirements.txt
python Rendering/replay/replay.py rope --output /tmp/rope.mp4
```

For the original Lab materials use Blender4.5/bpy rather than the quick MuJoCo
preview. See [Rendering](Rendering/README.md) for portable Lab/custom-camera use and the original Pretty production scripts.
State replay is not physics resimulation. The original source boundaries,
estimated cameras and candidate-experience limitations remain explicit.

## Harness

```sh
python -m pip install -e './String_World_Harness[mujoco,validation]'
bash String_World_Harness/harness.sh --help
python String_World_Harness/scripts/validate.py --out /tmp/String_World-validation
```

Start new research outside this repository. Existing object experience is an
explicit library and is not automatically injected into new task inputs.

## Verification

```sh
python Objects/validate_repository.py
python -B -m unittest discover -s Objects/tests
```

[Current migration checks](Objects/validation/full-repository-migration.json) cover all seven
payload installations, saved-state geometry, original/custom camera CPU renders,
266 Harness tests and unchanged historical experience records. Use
`python Objects/fetch_assets.py --all --verify` to check installed large data.
