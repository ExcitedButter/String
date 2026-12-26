"""Check W2's separate sound view against its earlier insert and the 50 Hz string motion."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from Rendering.harness.film.contours import gray_frames
from tasks.daily_life.harp.motion import clock, layout
from tasks.runtime import external

INSERT = dict(clip="07_harp_1203", frames=1201, bytes=5448909,
              sha256="eed904bb1629e748f8804d37c8cda5eb5c66a147b770da84efa470e5d49dcf09")


def rises(values, threshold, before):
    """Detect sharp upward crossings, with a six-frame refractory interval per string."""
    events = []
    for string, signal in enumerate(values.T):
        last = -7
        for i in np.flatnonzero((signal[1:] >= threshold) & (signal[:-1] < threshold)) + 1:
            if i-last > 6 and signal[max(0, i-3)] < before:
                events.append((int(i), string, float(signal[i:i+4].max())))
                last = i
    return sorted(events)


def bars(images):
    # The original meter had 47 columns. The crop is aligned to the 4:2:0 source grid.
    active = images[300:1100, 126:129].max(axis=1).mean(axis=0) > 60
    edges = np.flatnonzero(np.diff(active.astype(int)))
    if len(edges) != 94 or active[0] or active[-1]:
        raise ValueError("Failed to identify the 47 original meter columns")
    return np.column_stack([(images[:, :126, a+2:b].max(axis=2) > 110).sum(axis=1)
                            for a, b in zip(edges[::2], edges[1::2], strict=True)])


def timing(cut, original):
    """Compare interframe changes for 207 frames after the 15-frame dissolve."""
    a = np.diff(cut[15:].astype(float), axis=0)
    offsets = np.arange(-4, 5)
    errors = []
    for shift in offsets:
        source = original[20+shift:227+shift].astype(float)
        b = np.diff(source, axis=0)
        errors.append(np.mean(np.abs(a-b), axis=(1, 2)))
    errors = np.asarray(errors)
    exact = errors[4]
    return dict(transitions=len(exact), shifts=offsets.tolist(),
                median_luma_delta_mae=np.median(errors, axis=1).tolist(),
                best_at_zero=int((exact == errors.min(axis=0)).sum()),
                zero_shift_peak=float(exact.max()))


def compare(clip, insert, track):
    spec = json.loads((HERE / "shot.json").read_text())
    with np.load(track, allow_pickle=False) as data:
        keys = clock()
        if not all(np.array_equal(data[name], x) for name, x in keys.items()):
            raise ValueError("Unexpected sound or room clock")
        names, first, _ = layout()
        labels = [s["name"] for s in names]
        if not np.array_equal(labels, data["string_names"]):
            raise ValueError("String names changed")
        point = data["position_m"]
        panel = data["active_string"]
    if point.shape != (1128, 7401, 3) or not np.isfinite(point).all() or panel.shape != (208,):
        raise ValueError("Full 50 Hz string motion and 208 panel readings required")
    amplitude = np.maximum.reduceat(np.linalg.norm(point-point[0].astype(float), axis=2), first, axis=1)*1000
    plucks = rises(amplitude, 2.5, 1.5)
    meter, original, cut = [], [], []
    for i, frame in enumerate(gray_frames(insert, INSERT)):
        meter.append(frame[404:554, 862:1242].copy())
        if 374 <= i <= 604:
            original.append(frame[4::8, 4::8].copy())
    for i, frame in enumerate(gray_frames(clip, spec)):
        if i >= 330:
            cut.append(frame[4::8, 4::8].copy())
    rows = []
    for f, j, peak in rises(bars(np.stack(meter)), 45, 27.5):
        if not 379 <= f <= 600 or peak < 90:
            continue
        k = f - 379
        source = float(keys["sound_state"][k])
        same_string = [s for s, n, _ in plucks if n == j]
        if not same_string:
            raise ValueError(f"No candidate pluck on {labels[j]}")
        nearest = min(same_string, key=lambda s: abs(s-source))
        rows.append(dict(frame=int(keys["sound_frame"][k]), insert_frame=f, note=labels[j],
                         nearest_pull=nearest, estimated_state=float(source),
                         offset_frames=round(.6*(source-nearest), 4),
                         panel_matches=bool(panel[k-14] == j) if k >= 14 else None))
    if not rows:
        raise ValueError("No meter onsets on the insert clock")
    return dict(solver_steps=0, clip_sha256=spec["sha256"], insert_sha256=INSERT["sha256"],
                timing=timing(np.array(cut), np.array(original)), rises=len(rows),
                same_note_within_3_frames=sum(abs(r["offset_frames"]) <= 3 for r in rows),
                events=rows)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trajectory", type=Path, help="Full harp trajectory.npz")
    p.add_argument("--film-root", type=Path, required=True)
    p.add_argument("--insert", type=Path, required=True)
    p.add_argument("--out", type=external, required=True)
    args = p.parse_args()
    if args.out.exists():
        p.error("Choose a new report")
    report = compare(args.film_root / "harp.mp4", args.insert, args.trajectory)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(report, indent=2, allow_nan=False)
    with args.out.open("x") as dst:
        dst.write(text + "\n")
    print(report["timing"])
    print("Matched meter rises within three frames", report["same_note_within_3_frames"], "/", report["rises"])
