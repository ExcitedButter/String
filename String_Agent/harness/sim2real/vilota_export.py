"""Read the optional camera_calibration.txt emitted by Vilota images_postprocessing.py.

Only inventory optical candidates. The file does not bind an image size, a physical
unit or a robot base to a stream. Sensor extrinsics are intentionally discarded.
"""
import hashlib
import math
from pathlib import Path
import re


MAX_BYTES = 256 * 1024
FIELDS = {"pinhole": set(), "ds": {"xi", "alpha"}, "kb4": {"k1", "k2", "k3", "k4"}}
NUMBER = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?"
TOKEN = re.compile(NUMBER + r"|[A-Za-z][A-Za-z0-9_]*|\S")


def _struct(text):
    """Parse the small nested scalar/struct subset of Cap'n Proto text."""
    tokens = iter(TOKEN.findall(text))

    def value(token, depth=0):
        if depth > 8:
            raise ValueError("Excessive nesting")
        if token == "(":
            obj = {}
            key = next(tokens)
            while key != ")":
                if not re.fullmatch("[A-Za-z][A-Za-z0-9_]*", key):
                    raise ValueError("Invalid field")
                if key in obj or next(tokens) != "=":
                    raise ValueError("Duplicate or malformed field")
                obj[key] = value(next(tokens), depth + 1)
                key = next(tokens)
                if key == ",":
                    key = next(tokens)
                elif key != ")":
                    raise ValueError("Missing comma")
            return obj
        if token in ("true", "false"):
            return token == "true"
        if not re.fullmatch(NUMBER, token) or not math.isfinite(float(token)):
            raise ValueError("Expected a finite scalar")
        return float(token)

    try:
        result = value(next(tokens))
    except StopIteration:
        raise ValueError("Incomplete structure") from None
    if not isinstance(result, dict) or next(tokens, None) is not None:
        raise ValueError("Expected a single struct")
    return result


def _models(data):
    if set(data) - FIELDS.keys() - {"rectified", "lastModified"}:
        raise ValueError("Unexpected intrinsic fields")
    if "rectified" in data and type(data["rectified"]) is not bool:
        raise ValueError("Invalid rectification flag")
    models = {}
    for name, fields in FIELDS.items():
        if name not in data:
            continue
        model = data[name]
        if not isinstance(model, dict):
            raise ValueError("Missing model parameters")
        if fields and set(model) != fields | {"pinhole"}:
            raise ValueError("Incomplete distortion coefficients")
        pinhole = model.get("pinhole") if fields else model
        if (not isinstance(pinhole, dict) or set(pinhole) != {"fx", "fy", "cx", "cy"}
                or any(type(x) is not float or x <= 0 for x in pinhole.values())
                or any(type(model[k]) is not float for k in fields)):
            raise ValueError("Invalid optical coefficients")
        models[name] = model
    return models


def _topics(text):
    sections = re.split(r"(?m)^[ \t]*={27}[ \t]*$", text)
    if len(sections) % 2 != 1 or any(piece.strip() for piece in sections[::2]):
        raise ValueError("Expected paired separators")
    seen = set()
    for block in sections[1::2]:
        header, _, body = block.strip().partition("\n")
        match = re.fullmatch(r"Camera:[ \t]*([A-Za-z0-9_./:-]{1,240})[ \t]*", header)
        parts = re.split(r"(?m)^[ \t]*Extrinsic:", body)
        if not match or match[1] in seen or len(parts) != 2 or not parts[0].strip().startswith("Intrinsic:"):
            raise ValueError("Malformed block or duplicate topic")
        seen.add(match[1])
        data = _struct(parts[0].partition(":")[2])
        _struct(parts[1])  # check syntax only, never return body or IMU coordinates
        yield dict(topic=match[1], rectified=data.get("rectified"), models=_models(data),
                   native_size=None)


def review_export(path: Path):
    result = dict(status="invalid", sha256=None, topics=[], reason=None,
                  hardware_commands=False, deployment_approved=False)
    try:
        if not path.is_file() or path.is_symlink():
            raise ValueError("Expected a local regular file")
        with path.open("rb") as file:
            raw = file.read(MAX_BYTES + 1)
        if len(raw) > MAX_BYTES:
            raise ValueError("Calibration export exceeds size limit")
        result["sha256"] = hashlib.sha256(raw).hexdigest()
        topics = list(_topics(raw.decode("utf-8-sig").replace("\r\n", "\n")))
    except (OSError, ValueError) as exc:
        result["reason"] = str(exc) or "Incomplete structure"
        return result
    result["topics"] = topics
    if not topics or any(not t["models"] or t["rectified"] is None for t in topics):
        result.update(status="incomplete", reason="Missing topic, optics or rectification flag")
    else:
        result.update(status="needs_review",
                      reason="Confirm camera identity, stream, model and resolution separately")
    return result
