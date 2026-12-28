"""Bind an offline VisualKit metadata report to the corresponding text export."""
import json
import math
from pathlib import Path
import re

from .lens_check import compare_models

MAX_BYTES = 256 * 1024
TOPICS = {"S0/cam"+c: i for i,c in enumerate("abcd")}


def _agree(a, b):
    if isinstance(a, dict):
        return isinstance(b, dict) and a.keys() == b.keys() and all(_agree(a[k], b[k]) for k in a)
    return (type(a) is float and type(b) in (float, int) and math.isfinite(b)
            and math.isclose(a, b, rel_tol=2e-7, abs_tol=1e-12))


def _require(ok):
    if not ok:
        raise ValueError("Mismatched or incomplete VisualKit capture evidence")


def review(path: Path, export):
    if path.is_symlink() or not path.is_file() or path.stat().st_size > MAX_BYTES:
        raise ValueError("Use a local VisualKit metadata report up to 256 KiB")
    raw = json.loads(path.read_bytes())
    _require(raw["profile"] == "VisualKit" and export["status"] == "needs_review"
             and raw["export_sha256"] == export["sha256"]
             and re.fullmatch("[0-9a-f]{64}", raw["sha256"])
             and raw["hardware_commands"] is False and raw["deployment_approved"] is False)
    topics = {t["topic"]: t for t in export["topics"]}
    _require(topics.keys() == TOPICS.keys() and len(export["topics"]) == 4)
    result = {}
    for ch in raw["channels"]:
        count = ch["messages"]
        if count == 0:
            continue
        name = ch["topic"]
        _require(name in topics and name not in result and type(count) is int and 2 <= count <= 1200
                 and ch["consistent_across_frames"] is True and ch["invalid_frames"] == 0
                 and ch["channel_id"] in raw["candidate_channel_ids"]
                 and len(ch["variants"]) == 1 and ch["variants"][0]["count"] == count
                 and ch["image_check"]["decoded_jpeg"] == count)
        m = ch["variants"][0]["metadata"]
        size = [m["width"], m["height"]]
        _require(size == [1280,800] and m["encoding"] == "jpeg" and m["mipMapLevels"] == 0
                 and type(m["sensorIdx"]) is int and m["sensorIdx"] == TOPICS[name]
                 and m["streamName"] == name[3:] + "_encoded"
                 and m["rectified"] is False and topics[name]["rectified"] is False
                 and not m["invalid_models"] and _agree(topics[name]["models"], m["models"]))
        result[name] = dict(sensor_idx=m["sensorIdx"], stream_name=m["streamName"],
                            decoded_jpeg=count, native_size=size, rectified=False,
                            comparison=compare_models(m["models"], size))
    _require(result.keys() == TOPICS.keys() and sum(r["decoded_jpeg"] for r in result.values()) == raw["messages"])
    return dict(status="camera_metadata_only", recording_sha256=raw["sha256"],
                export_sha256=raw["export_sha256"], channels=result, selected_model=None,
                selected_stream=None, hardware_commands=False, deployment_approved=False,
                scope="Checked the metadata report against the text export. Re-read the local MCAP "
                      "to verify the source. Camera-internal frames do not register either arm.")
