"""Offline Vilota Image metadata inventory. No frame export, device I/O or calibration writes.

Use: python -B inspect_vk_mcap.py <local.mcap> <new.json>
Schema reference: https://github.com/vilota-dev/ecal-common/tree/main/src/capnp
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import struct

import capnp
from mcap.reader import NonSeekingReader, SeekingReader

SCHEMA = Path(__file__).resolve().with_name("vk-schema") / "image.capnp"
MAGIC = b"\x89MCAP0\r\n"
MiB = 1024**2
MAX_RECORD = 128 * MiB
MAX_FILE = 2 * 1024 * MiB
MAX_TOTAL = 4 * 1024 * MiB
MAX_FRAME = 32 * MiB
CODECS = {"capnp", "capnproto"}
OPTICS = {"pinhole": (), "kb4": ("k1", "k2", "k3", "k4"), "ds": ("xi", "alpha")}
VISUALKIT_TOPICS = frozenset(("S0/cama", "S0/camb", "S0/camc", "S0/camd"))
POSITION_LIMIT = 10_000  # Magnitude bound per component in source units, no conversion.


def _check_container(f, size):
    """Bound top-level and advertised expanded lengths before linear MCAP parsing."""
    if not 45 <= size <= MAX_FILE or f.read(8) != MAGIC:
        raise ValueError("Not a supported MCAP or outside file size limits")
    expanded = 0
    for _ in range(100000):
        op, length = struct.unpack("<BQ", f.read(9))
        end = f.tell() + length
        if end > size - 8 or length > MAX_RECORD:
            raise ValueError("Invalid MCAP record length")
        if op == 6:
            if length < 40:
                raise ValueError("Truncated chunk")
            _, _, actual, _, codec_len = struct.unpack("<QQQII", f.read(32))
            if codec_len > 4 or length < codec_len + 40 or not 0 < actual <= MAX_RECORD:
                raise ValueError("Invalid chunk bounds")
            codec = f.read(codec_len)
            compressed, = struct.unpack("<Q", f.read(8))
            if compressed + f.tell() != end or codec not in (b"", b"lz4", b"zstd"):
                raise ValueError("Invalid chunk storage")
            if codec == b"zstd":
                import zstandard
                params = zstandard.get_frame_parameters(f.read(min(compressed, 32)))
                if params.window_size > MAX_RECORD or params.content_size not in (
                        actual, zstandard.CONTENTSIZE_UNKNOWN):
                    raise ValueError("Unexpected Zstd frame parameters")
            if codec == b"lz4":
                import lz4.frame
                info = lz4.frame.get_frame_info(f.read(min(compressed, 32)))
                if info.get("content_size") != actual:
                    raise ValueError("No bounded LZ4 frame size")
            expanded += actual
        else:
            expanded += length
        if expanded > MAX_TOTAL:
            raise ValueError("Expanded recording exceeds limit")
        f.seek(end)
        if op == 2:
            if end != size - 8 or length != 20 or f.read(8) != MAGIC:
                raise ValueError("Missing MCAP footer")
            f.seek(0)
            return
    raise ValueError("Too many MCAP records")


def _label(s):
    return s if re.fullmatch(r"[\w./:+ -]{1,180}", s or "") else None


def _matches(schema, ch):
    if not schema or ch.message_encoding.lower() not in CODECS or schema.encoding.lower() not in CODECS:
        return False
    if not _label(ch.topic):
        return False
    return bool(re.fullmatch(r"(?:(?:vkc|vilota|capnp|image\.capnp)[:./]+)*Image", schema.name))


def _evidence(profile, schema, ch):
    if schema is not None and ch.schema_id != 0 and schema.id == ch.schema_id and _matches(schema, ch):
        return "declared_schema"
    if (profile == "VisualKit" and schema is None and ch.schema_id == 0
            and ch.message_encoding == "capnp::Image" and ch.topic in VISUALKIT_TOPICS):
        return "visualkit_profile_topic_encoding"
    return None


def _channel(profile, schema, ch):
    evidence = _evidence(profile, schema, ch)
    return dict(channel_id=ch.id, topic=_label(ch.topic),
                schema_id=ch.schema_id, channel_evidence=evidence,
                schema=_label(schema.name) if schema else None,
                schema_encoding=_label(schema.encoding) if schema else None,
                message_encoding=_label(ch.message_encoding), messages=0,
                declared_capnp_image=evidence == "declared_schema", variants=[], invalid_frames=0)


def _internal_extrinsic(im):
    """Retain only sensor-internal transforms, preserving source frame names and units."""
    out = dict(bodyFrame=None, imuFrame=None, calibration_timestamp_ns=None, issues={},
               scope="Camera internal only. Source units and transform direction unverified.")
    if not im._has("extrinsic"):
        out["issues"]["extrinsic"] = "absent"
        return out
    extr = im.extrinsic
    out["calibration_timestamp_ns"] = int(extr.lastModified) or None
    for key in ("bodyFrame", "imuFrame"):
        if not extr._has(key):
            out["issues"][key] = "absent"
            continue
        frame = getattr(extr, key)
        if not frame._has("position") or not frame._has("orientation"):
            out["issues"][key] = "missing_position_or_orientation"
            continue
        p = {k: float(getattr(frame.position, k)) for k in "xyz"}
        q = {k: float(getattr(frame.orientation, k)) for k in "xyzw"}
        if not all(math.isfinite(v) for v in (*p.values(), *q.values())):
            out["issues"][key] = "nonfinite_value"
        elif any(abs(v) > POSITION_LIMIT for v in p.values()):
            out["issues"][key] = "position_outside_report_limit"
        elif abs(math.hypot(*q.values()) - 1) > 1e-3:
            out["issues"][key] = "nonunit_quaternion"
        else:
            out[key] = dict(position=p, orientation=q)
    return out


def _metadata(module, payload):
    if not 0 < len(payload) <= MAX_FRAME or len(payload) % 8:
        raise ValueError("Unsupported serialized image")
    # Only the local, trusted schema is loaded. Never evaluate embedded schemas.
    with module.Image.from_bytes(payload, traversal_limit_in_words=MAX_FRAME // 8,
                                 nesting_limit=16) as im:
        width, height = int(im.width), int(im.height)
        if not (0 < width <= 16384 and 0 < height <= 16384 and width * height <= 64000000):
            raise ValueError("Unsupported frame dimensions")
        out = dict(width=width, height=height, sensorIdx=int(im.sensorIdx),
                   streamName=_label(im.streamName), encoding=str(im.encoding),
                   mipMapLevels=int(im.mipMapLevels), models={}, rectified=None,
                   invalid_models=[], model_issues={}, calibration_timestamp_ns=None,
                   camera_internal_extrinsic=_internal_extrinsic(im))
        if not im._has("intrinsic"):
            return out
        intr = im.intrinsic
        out.update(rectified=bool(intr.rectified),
                   calibration_timestamp_ns=int(intr.lastModified) or None)
        for key, extra in OPTICS.items():
            if not intr._has(key):
                continue
            model = getattr(intr, key)
            pin = model.pinhole if extra else model
            base = {k: float(getattr(pin, k)) for k in ("fx", "fy", "cx", "cy")}
            coeff = {k: float(getattr(model, k)) for k in extra}
            if not all(math.isfinite(v) for v in [*base.values(), *coeff.values()]):
                out["model_issues"][key] = "nonfinite_value"
            elif not any((*base.values(), *coeff.values())):
                out["model_issues"][key] = "all_zero"
            elif min(base["fx"], base["fy"]) <= 0:
                out["model_issues"][key] = "nonpositive_focal_length"
            elif not 0 <= base["cx"] < width or not 0 <= base["cy"] < height:
                out["model_issues"][key] = "principal_point_outside_frame"
            if key in out["model_issues"]:
                out["invalid_models"].append(key)
                continue
            out["models"][key] = dict(pinhole=base, **coeff) if extra else base
        return out


def inspect(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError("Use a local regular file")
    channels = {}
    module = None
    first = last = None
    count = 0
    with path.open("rb") as f:
        stat = os.fstat(f.fileno())
        _check_container(f, stat.st_size)
        digest = hashlib.file_digest(f, "sha256").hexdigest()
        f.seek(0)
        index = SeekingReader(f, record_size_limit=MAX_RECORD)
        profile = index.get_header().profile
        f.seek(0)
        reader = NonSeekingReader(f, validate_crcs=True, record_size_limit=MAX_RECORD)
        for schema, ch, msg in reader.iter_messages(log_time_order=False):
            count += 1
            if count > 100000 or len(msg.data) > MAX_FRAME:
                raise ValueError("Message or channel limit exceeded")
            first = msg.log_time if first is None else min(first, msg.log_time)
            last = msg.log_time if last is None else max(last, msg.log_time)
            if ch.id not in channels:
                if len(channels) >= 256:
                    raise ValueError("Channel limit exceeded")
                channels[ch.id] = _channel(profile, schema, ch)
            row = channels[ch.id]
            if (row["topic"] != _label(ch.topic) or row["schema_id"] != ch.schema_id
                    or row["channel_evidence"] != _evidence(profile, schema, ch)):
                raise ValueError("Inconsistent channel declaration")
            row["messages"] += 1
            if not row["channel_evidence"]:
                continue
            if module is None:
                module = capnp.load(str(SCHEMA), imports=[str(SCHEMA.parent),
                                    str(Path(capnp.__file__).resolve().parent.parent)])
            try:
                meta = _metadata(module, msg.data)
            except (capnp.KjException, ValueError, TypeError, OverflowError, UnicodeError):
                row["invalid_frames"] += 1
                continue
            for item in row["variants"]:
                if item["metadata"] == meta:
                    item["count"] += 1
                    break
            else:
                if len(row["variants"]) >= 32:
                    raise ValueError("Too many optical variants")
                row["variants"].append({"metadata": meta, "count": 1})
        # The optional index can also describe channels with zero messages.
        # Never use index metadata to authorize decoding of a message.
        summary = index.get_summary()
        if summary is not None:
            for cid, ch in summary.channels.items():
                if cid not in channels:
                    if len(channels) >= 256:
                        raise ValueError("Channel limit exceeded")
                    channels[cid] = _channel(profile, summary.schemas.get(ch.schema_id), ch)
        if (os.fstat(f.fileno()).st_size, os.fstat(f.fileno()).st_mtime_ns) != (stat.st_size, stat.st_mtime_ns):
            raise ValueError("Input changed during review")
    candidates = []
    for row in channels.values():
        if not row["channel_evidence"]:
            row["status"] = "unverified_or_other_channel"
            continue
        vs = row["variants"]
        row["consistent_across_frames"] = bool(row["messages"] >= 2 and len(vs) == 1
                                                and not row["invalid_frames"])
        good = False
        if row["consistent_across_frames"]:
            m = vs[0]["metadata"]
            good = bool(m["models"] and m["streamName"]
                        and m["sensorIdx"] >= 0 and m["rectified"] is not None)
        if good:
            candidates.append(row["channel_id"])
        row["status"] = "needs_review" if good else "incomplete_or_inconsistent"
    return dict(status="needs_review" if candidates else "incomplete", sha256=digest,
                profile=_label(profile), bytes=stat.st_size, messages=count,
                log_span_seconds=(last-first)/1e9 if count else None,
                channels=list(channels.values()), candidate_channel_ids=candidates, selected_model=None,
                scope="Review lens candidates and camera-internal body/IMU frames only. Confirm "
                      "sensor, stream, orientation, rectification and resolution. No robot transform.",
                deployment_approved=False, hardware_commands=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("new_json", type=Path)
    args = parser.parse_args()
    if args.new_json.exists() or args.new_json.is_symlink() or args.new_json.suffix.lower() != ".json":
        parser.error("Choose a new local JSON output path")
    try:
        report = inspect(args.recording)
        encoded = json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    except Exception as exc:
        # Native parser error strings may contain message fragments.
        parser.exit(2, f"MCAP review failed ({type(exc).__name__}), no report written.\n")
    with args.new_json.open("x", encoding="utf-8") as out:
        out.write(encoded)
    print(json.dumps({k: report[k] for k in ("status", "messages", "candidate_channel_ids")}))


if __name__ == "__main__":
    main()
