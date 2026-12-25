"""Check edit decisions against existing clips using block-average luminance."""
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np


def identify(path, sha256, frames, size):
    """Check a known local input before opening its video stream."""
    with Path(path).open("rb") as stream:
        key = hashlib.file_digest(stream, "sha256").hexdigest()
    if key != sha256:
        raise ValueError(f"Unexpected SHA-256 for {path}")
    cmd = ["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
           "stream=width,height,avg_frame_rate,nb_frames:chapter=start_time,end_time:chapter_tags=title",
           "-of", "json", str(Path(path).resolve())]
    description = json.loads(subprocess.check_output(cmd))
    video, = description["streams"]
    if ((video["width"], video["height"]) != size or video["avg_frame_rate"] != "30/1"
            or int(video["nb_frames"]) != frames):
        raise ValueError(f"Unexpected 30 Hz clock or dimensions for {path}")
    return {item["tags"]["title"]: round(float(item["start_time"]) * 30)
            for item in description.get("chapters", []) if "title" in item.get("tags", {})}


def luminance(path, start, count):
    """Read a half-open range at 30 Hz. No frame is written to disk."""
    if start < 0 or count <= 0:
        raise ValueError("An edit needs a valid start and a positive frame count")
    seconds, first = divmod(start, 30)
    filters = f"trim=start_frame={first}:end_frame={first+count},scale=160:90:flags=area,format=gray"
    command = ["ffmpeg", "-v", "error", "-nostdin", "-threads", "2", "-ss", str(seconds),
               "-i", str(Path(path).resolve()), "-map", "0:v:0", "-filter_threads", "1",
               "-vf", filters, "-vsync", "0", "-threads", "1", "-f", "rawvideo", "pipe:1"]
    values = np.frombuffer(subprocess.check_output(command), dtype=np.uint8)
    if values.size != count * 90 * 160:
        raise ValueError(f"Missing luminance samples at {start} in {path}")
    return values.reshape(count, 90, 160)


def error(target, source):
    """Mean absolute difference of the 160 by 90 measurements for each frame."""
    if (target.shape != source.shape or target.ndim != 3 or target.shape[1:] != (90, 160)
            or len(target) == 0 or not np.isfinite(target).all() or not np.isfinite(source).all()):
        raise ValueError("Expected two complete luminance tracks")
    return np.abs(target.astype(float) - source).mean(axis=(1, 2))


def check_range(target, source, take, *, transition=None):
    """Compare to the prescribed edit and to controls 15 source frames away."""
    take = np.asarray(take)
    if (take.shape != (len(target),) or take.dtype.kind not in "iu" or (take < 0).any()
            or (take >= len(source)).any() or (np.diff(take.astype(int)) < 0).any()):
        raise ValueError("Invalid source frame selection")
    take = take.astype(int)
    plain = error(target, source[take])
    mixed = np.zeros(len(target), bool)
    measured = plain.copy()
    if transition is not None:
        where, other, weight = transition
        where, other = np.asarray(where), np.asarray(other)
        if (where.ndim != 1 or where.shape != other.shape or not where.size
                or where.dtype.kind not in "iu" or other.dtype.kind not in "iu"
                or len(set(where)) != len(where) or np.min(where) < 0 or np.max(where) >= len(target)
                or np.min(other) < 0 or np.max(other) >= len(source)
                or weight.shape != (len(where), 90, 160) or not np.isfinite(weight).all()
                or weight.min() < 0 or weight.max() > 1):
            raise ValueError("Invalid transition range or weight")
        mixed[where] = True
        # The exposure lift is part of the original transition. Estimate its
        # effect on mean luminance only. Color transforms and encoding can differ.
        levels = source[take[where]] * (1-weight) + source[other] * weight
        measured[where] = error(target[where], levels + (255-levels) * (.17*weight*(1-weight)))
    control = {}
    for delta in (-15, 15):
        valid = ~mixed & (take+delta >= 0) & (take+delta < len(source))
        if valid.any():
            other = error(target[valid], source[take[valid]+delta])
            control[str(delta)] = dict(frames=len(other), aligned=float(measured[valid].mean()),
                                       shifted=float(other.mean()), closer=int((measured[valid] < other).sum()))
    return dict(frames=len(target), mean=float(measured.mean()), peak=float(measured.max()),
                peak_index=int(measured.argmax()), plain_frames=int((~mixed).sum()),
                plain_mean=float(measured[~mixed].mean()) if (~mixed).any() else None,
                blended_frames=int(mixed.sum()),
                blended_mean=float(measured[mixed].mean()) if mixed.any() else None,
                control=control, mae_by_frame=measured.round(7).tolist())
