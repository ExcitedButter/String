"""Checkout-relative paths for extensions and task adapters; no physics changes."""
from pathlib import Path
import json
import os

ROOT = str(Path(__file__).resolve().parents[1])
SOLVER = os.environ.get("SW_SOLVER", str(Path(ROOT) / "String_World"))
FEM = os.environ.get("STRING_WORLD_FEM", str(Path(SOLVER) / "FEM"))
AUDIO = str(Path(ROOT) / "tasks")
TACTILE_FEM = str(Path(ROOT) / "tasks/harp/tactile")
TACTILE_MUJOCO = str(Path(ROOT) / "Rendering/tactile")
BIMANUAL = str(Path(ROOT) / "tasks")
RENDERING = str(Path(ROOT) / "Rendering/bimanual")
OUT = os.environ.get("SW_OUT", str(Path(ROOT).parent / "String_World_runs"))
FEM_OUTPUT = os.environ.get("SW_FEM_OUTPUT", str(Path(OUT) / "fem"))
SPRING_SRC = os.environ.get("SW_SPRING_SRC", str(Path(OUT) / "fem_spring/src"))
CS_RUN_SPRING = os.environ.get("SW_CS_RUN_SPRING", str(Path(SPRING_SRC) / "build/release/cs_run"))
WAVE = os.environ.get("SW_SHARPA_WAVE", str(Path(OUT) / "dependencies/sharpa-urdf-usd-xml/wave_01"))
ENV = str(Path(SOLVER) / "extensions_env.sh")


def task_output(directory, kind="out", *, create=True):
    """Runtime outputs mirror tasks/<id>/ under SW_OUT, never source data."""
    relative = Path(directory).resolve().relative_to(ROOT)
    if relative.parts and relative.parts[0] == "tasks":
        relative = Path(*relative.parts[1:])
    elif not relative.parts or relative.parts[0] != "Rendering":
        raise ValueError("Expected a task or rendering directory")
    target = Path(OUT) / relative / kind
    if create:
        target.mkdir(parents=True, exist_ok=True)
    return str(target)


def resolve_paths(value):
    """Resolve portable repository paths in task configs without changing values.

    FEM accepts paths relative to its working directory. Python consumers may run
    elsewhere, so the same serialized paths are expanded when reading configs.
    Historical result records are not rewritten on disk.
    """
    if isinstance(value, dict):
        return {key: resolve_paths(item) for key, item in value.items()}
    if isinstance(value, list):
        return [resolve_paths(item) for item in value]
    if isinstance(value, str):
        for prefix in ("../../tasks/", "tasks/", "../../String_World/", "String_World/"):
            if value.startswith(prefix):
                return str(Path(ROOT) / value.removeprefix("../../"))
    return value


def load_json(path):
    with open(path) as stream:
        return resolve_paths(json.load(stream))
