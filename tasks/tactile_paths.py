"""Tactile task locations and external output paths."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from String_World import paths as _sw

OWNER = {
    "push_t_centred": "push_t",
    "push_t_off_centre": "push_t",
    "cap_unscrew": "screw_cap",
    "cap_tighten": "screw_cap",
    "pipette_first_stop": "cell_culture",
    "pipette_second_stop": "cell_culture",
    "button_click": "button_press",
    "lace_pull": "shoelace",
    "rope_twirl": "rope",
    "pinch_slip": "pinch_slip",
}


def output_folder(name, *, archived=False):
    base = ROOT / "tasks/daily_life" / OWNER[name] / "tactile"
    out = base / "out" if archived else Path(_sw.task_output(base, create=False))
    return out / name
