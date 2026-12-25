"""Optional offline action inspector for a verified O01 shot."""
import base64
import json
from pathlib import Path


def write_signals(dest, npz, data, arrays, film):
    template = Path(__file__).with_name("shot_signals.html").read_text()
    archive = base64.b64encode(npz.read_bytes()).decode()
    template = template.replace("__ACTIONS__", archive)
    template = template.replace("__META__", json.dumps(data, separators=(",", ":")))
    template = template.replace("__BIN__", base64.b64encode(arrays.tobytes()).decode())
    template = template.replace("__MP4__", base64.b64encode(film.read_bytes()).decode())
    (dest / "O01_actions.html").write_text(template, encoding="utf-8")
