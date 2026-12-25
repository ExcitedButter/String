# Four-part Cleave workspace

This repository has four main folders:

| Folder | Contents |
|---|---|
| [Cleave_Harness](Cleave_Harness/README.md) | Agent workflow, experiment runner, physical queries, Event/Schema generation and tests |
| [Cleave_Solver](Cleave_Solver/README.md) | Full original `ExcitedButter/Cleave` solver source, with provenance checksums |
| [Rendering](Rendering/README.md) | Lab/Pretty source snapshots and portable replay renderers |
| [Objects](Objects/README.md) | Seven final objects, saved states, models/materials, Events and Schemas |

## Get the source

```sh
git clone https://github.com/ExcitedButter/Cleave.git
cd Cleave
```

The solver source is included directly in `Cleave_Solver/`; no submodule or
second repository is required. Its original Git history is retained, and
`Cleave_Harness/integrations/cleave-solver-files.json` records every original file.
See [Cleave_Solver/README.md](Cleave_Solver/README.md) for its own environment and
build instructions. Run those commands from inside `Cleave_Solver/`.

## Final object data and replay

Small records and replay manifests are in Git. Large exact state/mesh/texture
payloads are versioned [release assets](https://github.com/ExcitedButter/Cleave/releases/tag/objects-20261116) in this same repository with SHA-256 verification; the download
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
python -m pip install -e './Cleave_Harness[mujoco,validation]'
bash Cleave_Harness/harness.sh --help
python Cleave_Harness/scripts/validate.py --out /tmp/cleave-validation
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
