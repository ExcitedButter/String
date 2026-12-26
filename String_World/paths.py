"""Checkout-relative paths for extensions and task adapters; no physics changes."""
from pathlib import Path
import json
import os
import sys

ROOT = str(Path(__file__).resolve().parents[1])
SOLVER = os.environ.get("SW_SOLVER", str(Path(ROOT) / "String_World"))
FEM = os.environ.get("STRING_WORLD_FEM", str(Path(SOLVER) / "solvers/FEM"))
AUDIO = str(Path(ROOT) / "tasks/daily_life")
TACTILE_FEM = str(Path(ROOT) / "tasks/daily_life/harp/tactile")
TACTILE_MUJOCO = str(Path(ROOT) / "Rendering/harness/tactile")
BIMANUAL = str(Path(ROOT) / "tasks/daily_life/tactile")
RENDERING = str(Path(ROOT) / "Rendering/harness/bimanual")
OUT = os.environ.get("SW_OUT", str(Path(ROOT).parent / "String_World_runs"))
FEM_OUTPUT = os.environ.get("SW_FEM_OUTPUT", str(Path(OUT) / "fem"))
SPRING_SRC = os.environ.get("SW_SPRING_SRC", str(Path(OUT) / "build/fem/spring"))
CS_RUN_SPRING = os.environ.get("SW_CS_RUN_SPRING", str(Path(SPRING_SRC) / "build/release/cs_run"))
CS_RUN_PATCHED = os.environ.get("SW_CS_RUN_PATCHED", str(Path(OUT) / "build/fem/buckle/build/release/cs_run"))
CS_RUN_CKPT = os.environ.get("SW_CS_RUN_CKPT", str(Path(OUT) / "build/fem/checkpoint/build/release/cs_run"))
WAVE = os.environ.get("SW_SHARPA_WAVE", str(Path(OUT) / "dependencies/sharpa-urdf-usd-xml/wave_01"))
ENV = str(Path(SOLVER) / "env.sh")


REPO = ROOT
OUT_ROOT = OUT
COMMON = str(Path(RENDERING) / "common")
FEM_TOOL = str(Path(FEM) / "tool")
stock = Path(OUT) / "build/fem/stock/build/release/cs_run"
CS_RUN = os.environ.get("SW_CS_RUN", str(stock if stock.exists() else Path(FEM) / "build/release/cs_run"))
_python = Path(SOLVER) / "env/bin/python"
PY = os.environ.get("SW_PY", str(_python) if os.access(_python, os.X_OK) else sys.executable)


TACTILE_TASKS = frozenset({
    "battery", "buckle", "button", "button_press", "cardtable", "cats_cradle",
    "childcap", "envelope", "jenga", "keylock", "lockpick", "necklace", "nut",
    "onesheet", "pageturn", "pinch_slip", "push_t", "screw_cap", "sewing",
})


def task_group(name):
    """Group a stable ID without changing its external run directory."""
    task = Path(name).parts[0]
    if task == "surgery":
        return "biology"
    if task in TACTILE_TASKS:
        return "daily_life/tactile"
    return "Olympics" if task == "basketball" else "daily_life"


def task_dir(name):
    return str(Path(ROOT) / "tasks" / task_group(name) / name)


def out(name, *parts, make=True):
    """Return the external run directory for a task or a render capture."""
    target = Path(OUT).joinpath(name, *parts)
    if make:
        if target.resolve().is_relative_to(ROOT):
            raise ValueError("Set SW_OUT to an external work directory")
        target.mkdir(parents=True, exist_ok=True)
    return str(target)


def task_output(directory, kind="out", *, create=True):
    """Runtime outputs use the stable task ID under SW_OUT, never source data."""
    relative = Path(directory).resolve().relative_to(ROOT)
    if relative.parts and relative.parts[0] == "tasks":
        relative = relative.relative_to("tasks")
        for group in ("daily_life/tactile", "daily_life", "Olympics", "biology"):
            if relative.is_relative_to(group):
                relative = relative.relative_to(group)
                break
    elif not relative.parts or relative.parts[0] != "Rendering":
        raise ValueError("Expected a task or rendering directory")
    return out(relative, kind, make=create)


def scene_config(directory, name, *, generate=False):
    """Keep generated task inputs separate from the shipped configurations.

    Each case has one external JSON file and a sibling folder for its meshes
    and trajectories. Concurrent cases may use the same asset basenames.
    """
    if not name or name in {".", ".."} or Path(name).name != name:
        raise ValueError("Choose one scene name without a directory")
    folder = Path(task_output(directory, "inputs", create=False)).resolve()
    config = folder / (name + ".json")
    if generate:
        assets = folder / name
        if folder.is_relative_to(ROOT) or assets.is_symlink() or config.is_symlink():
            raise ValueError("Set SW_OUT to an external work directory")
        assets.mkdir(parents=True, exist_ok=True)
    elif not config.is_file():
        return Path(directory).resolve() / "configs" / config.name
    return config


def scene_names(directory, pattern):
    """List generated cases when available, otherwise use the bundled set."""
    generated = Path(task_output(directory, "inputs", create=False))
    files = sorted(generated.glob(pattern))
    if not files:
        files = sorted((Path(directory) / "configs").glob(pattern))
    return [p.stem for p in files if p.is_file()]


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
        for prefix in ("../../../tasks/", "../../tasks/", "tasks/", "../../../String_World/", "../../String_World/", "String_World/"):
            if value.startswith(prefix):
                return str(Path(ROOT) / value.removeprefix("../../../").removeprefix("../../"))
    return value


def load_json(path):
    with open(path) as stream:
        return resolve_paths(json.load(stream))
