"""Map the W2 room and sound views to the same 50 Hz, 47-string performance."""
import hashlib
import json
from pathlib import Path
import wave

import numpy as np

from Rendering.harness.film.camera import camera
from String_World.harness.measurements.pitch import band_peak_hz
from tasks.fem_shots import HARP_STEPS, harp_row, reference

HERE = Path(__file__).resolve().parent
ASSETS = HERE.parents[1] / "String_World/solvers/FEM/asset/harp"


def clock():
    room = np.arange(345)
    sound = np.arange(330, 552)
    # The published sound view begins at frame 379 of a 30 Hz insert.
    # Each 148-frame repeat starts at source frame 305 + 148i.
    insert = sound - 330 + 379
    keys = np.round((insert - (insert - 305) // 148 * 148 - 117.6) / .6, 2)
    return dict(room_frame=room, room_state=np.rint(36 + room * 50 / 30).astype(int),
                sound_frame=sound, sound_insert=insert, sound_state=keys)


def layout():
    strings = json.loads((ASSETS / "harp_strings.json").read_text())["strings"]
    counts = np.array([row["n"] for row in strings])
    if len(strings) != 47 or counts.sum() != 7401:
        raise ValueError("Unexpected harp string layout")
    return strings, counts.cumsum() - counts, counts


def robot():
    with np.load(ASSETS / "motion.npz", allow_pickle=False) as src:
        labels = np.array([label.split("/")[-1] for label in src["body_names"]])
        visible = np.array([s != "world" and not s.endswith(("_wrist_mount", "_fingertip")) for s in labels])
        q = src["body_q"][:, visible].astype(float)
        if q.shape != (1128, 72, 7) or src["fps"] != 50 or not np.isfinite(q).all():
            raise ValueError("Missing body poses in harp motion")
        if np.max(np.abs(np.linalg.norm(q[:, :, 3:], axis=-1) - 1)) > 1e-6:
            raise ValueError("Invalid harp body rotations")
        # Preserve the original float32 quaternion precision of the armature.
        x, y, z, w = np.moveaxis(q[:, :, 3:], 2, 0)
        rotation = np.stack([1 - 2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                             2*(x*y+z*w), 1 - 2*(x*x+z*z), 2*(y*z-x*w),
                             2*(x*z-y*w), 2*(y*z+x*w), 1 - 2*(x*x+y*y)], axis=-1)
        poses = np.broadcast_to(np.eye(4, dtype=np.float32), (*q.shape[:2], 4, 4)).copy()
        poses[:, :, :3, :3] = rotation.reshape(*q.shape[:2], 3, 3)
        poses[:, :, :3, 3] = .01 * q[:, :, :3]
        return dict(link_name=labels[visible], link_matrices=poses, joint_q=src["joint_q"])


def transverse_samples(points, start, counts, selected, keys):
    """Return arc length in metres and transverse displacements in mm for each active string."""
    for j in np.unique(selected):
        use = np.flatnonzero(selected == j)
        idx = slice(start[j], start[j] + counts[j])
        k = keys[use].astype(int)
        w = (keys[use] - k)[:, None, None]
        rest = points[0, idx].astype(float)
        xyz = (1 - w)*points[k, idx] + w*points[k + 1, idx]
        axis = rest[-1] - rest[0]
        axis /= np.linalg.norm(axis)
        delta = xyz - rest
        delta -= (delta @ axis)[..., None] * axis
        mode = np.linalg.svd(delta.reshape(-1, 3), full_matrices=False)[2][0]
        y = delta @ mode * 1000
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(rest, axis=0), axis=1))]
        yield j, use, distance, y


def transverse(points, start, counts, selected, keys):
    """At the indicated keys project each active string onto its main transverse axis."""
    curves, peaks = np.zeros((len(selected), 41)), np.zeros(len(selected))
    for _, use, distance, y in transverse_samples(points, start, counts, selected, keys):
        for i, row in zip(use, y):
            curves[i] = np.interp(np.linspace(0, distance[-1], 41), distance, row)
            peaks[i] = np.abs(row).max()
    return np.rint(curves * 10000).astype(int), np.rint(peaks * 10000).astype(int)


def selected_strings(strings, labels):
    index = {s["name"]: i for i, s in enumerate(strings)}
    return np.array([index[name] for name in labels])


def fundamental(param):
    length = float(np.linalg.norm(np.subtract(param["p0"], param["p1"])))
    return float(np.sqrt(param["tension"] / param["mu"]) / (2*length)), length


def analyze_audio(path):
    """Measure the mono mix on the original W2 windows, including repeated notes."""
    with wave.open(str(path), "rb") as wav:
        frames = wav.getnframes()
        rate = wav.getframerate()
        if (rate, frames, wav.getnchannels(), wav.getsampwidth()) != (48000, 1081920, 1, 2):
            raise ValueError("Expected the complete 22.54 s mono performance")
        samples = np.frombuffer(wav.readframes(frames), dtype="<i2").astype(float)
    if len(samples) != frames or np.max(np.abs(samples)) == 0:
        raise ValueError("Truncated or silent performance")
    samples /= np.max(np.abs(samples))
    cfg = json.loads((HERE / "observations.json").read_text())
    theory = {row["name"]: fundamental(row)[0] for row in layout()[0]}
    observed = np.zeros(208)
    peaks, windows = {}, []
    cursor = 344
    for name, first, last, start, end in cfg["pitch_windows"]:
        if (not 0 <= start < end <= frames or not first == cursor <= last <= 551
                or any(label != name for label in cfg["active"][first-344:last-343])):
            raise ValueError(f"Invalid pitch window {name} at {first}")
        key = (name, start, end)
        if key not in peaks:
            peaks[key] = band_peak_hz(samples[start:end], rate, theory[name])
        observed[first-344:last-343] = peaks[key]
        windows.append(dict(note=name, first_frame=first, last_frame=last, begin_sample=start,
                            end_exclusive=end, estimated_hz=peaks[key], theoretical_hz=theory[name]))
        cursor = last + 1
    if cursor != 552:
        raise ValueError("Incomplete pitch windows")
    expected = np.asarray(cfg["pitch_mHz"])/1000
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    return dict(rate_hz=rate, audio_frames=frames, unique_windows=len(peaks), panel_frames=len(observed),
                sha256=digest, equal_to_production_wav=digest == cfg["audio_sha256"],
                matching_mHz=int(np.sum(np.rint(observed*1000) == cfg["pitch_mHz"])),
                max_error_vs_record_Hz=float(np.max(np.abs(observed-expected))),
                max_difference_vs_record_cents=float(np.max(np.abs(1200*np.log2(observed/expected)))),
                windows=windows)


def panels(strings, selected, measured, peaks, expected):
    for i, j in enumerate(selected):
        param = strings[j]
        tension = param["tension"]
        hz, length = fundamental(param)
        theory = round(hz, 3)
        cents = 1200 * np.log2(measured[i] / theory)
        values = [i+344, param["name"], f"{measured[i]:.2f} Hz", f"{theory:.2f} Hz", f"{cents:+.2f} cents",
                  f"{tension:.0f} N", f"{length:.3f} m", f"{peaks[i] / 10000:.3f} mm"]
        if expected[i] != values:
            raise ValueError(f"String readout differs at {344+i}. {values} vs {expected[i]}")


def peaks_um(position, start):
    d = np.linalg.norm(position.astype(float) - position[0], axis=2)
    return np.rint(np.maximum.reduceat(d, start, axis=1)*1e6).astype(int)


def recover(original, prepare):
    cfg = json.loads((HERE / "observations.json").read_text())
    rows = json.loads((HERE / "shot.json").read_text())["panel_frames"]
    refs = reference("harp")
    strings, start, counts = layout()
    names = [s["name"] for s in strings]
    selected = selected_strings(strings, cfg["active"])
    measured = np.array(cfg["pitch_mHz"]) / 1000
    curves = np.array(cfg["profiles_100nm"])
    peaks = np.array(cfg["peak_100nm"])
    envelopes = np.asarray(cfg["string_peak_um"])
    if (curves.shape != (208, 41) or envelopes.shape != (1128, 47) or selected.shape != (208,)
            or measured.shape != (208,) or peaks.shape != (208,) or not np.isfinite(curves).all()
            or not (measured > 0).all() or (envelopes < 0).any() or not np.all(curves[:, [0, -1]] == 0)
            or not np.array_equal(np.rint(refs[:, 1]*1000), envelopes.max(1))):
        raise ValueError("Harp reference arrays disagree")
    panels(strings, selected, measured, peaks, rows)
    out = {**clock(), **robot(), "string_names": names, "string_first": start, "string_count": counts,
           "solver_step": refs[:, 0].astype(int), "time_s": refs[:, 0]*.002,
           "peak_mm": refs[:, 1], "rms_mm": refs[:, 2], "string_peak_um": envelopes,
           "field_frame": np.arange(344, 552), "active_string": selected,
           "profile_mm": curves * .0001, "transverse_peak_mm": peaks * .0001, "measured_Hz": measured}
    out.update(camera(HERE / "camera.json", len(out["room_frame"])))
    report = dict(states=len(refs), frames=552, camera_frames=len(out["room_frame"]), camera_layer="room",
                  robot_links=72, strings=47, nodes_per_state=7401,
                  end_checks=0, panel_frames=len(rows), peak_mm=float(refs[:, 1].max()),
                  measured_pitch_source="W2 recorded audio analysis", has_full_nodes=False)
    if original and not prepare:
        audio = analyze_audio(original / "仿真记录/harp_play.wav")
        if not audio["equal_to_production_wav"] or audio["matching_mHz"] != len(rows):
            raise ValueError("Recorded audio differs from the W2 pitch table")
        report["recorded_audio"] = audio
        raw = original / "仿真记录/fields/harp/strings/positions.npy"
        points = np.load(raw, allow_pickle=False, mmap_mode="r") * .01
        if (points.shape != (1128, 7401, 3)
                or hashlib.sha256(points.tobytes()).hexdigest() != cfg["position_m_sha256"]):
            raise ValueError("Harp production states or units changed")
        ends = np.r_[start, start + counts - 1]
        if not np.all(points[:, ends] == points[0, ends]):
            raise ValueError("Moved string endpoint")
        values = [harp_row(step, points[i], points[0].astype(float)) for i, step in enumerate(HARP_STEPS)]
        if not np.array_equal(values, refs) or not np.array_equal(peaks_um(points, start), envelopes):
            raise ValueError("String envelope mismatch")
        actual, maximum = transverse(points, start, counts, selected, out["sound_state"][14:])
        if (not np.array_equal(maximum, peaks) or
                not np.all(np.minimum(abs(actual-curves).max(1), abs(actual+curves).max(1)) <= 1)):
            raise ValueError("String vibration profile mismatch")
        with np.load(original / "world/harp/data/harp_scene.npz", allow_pickle=False) as model:
            err = float(np.abs(model["link_M"] - out["link_matrices"]).max())
            if not np.array_equal(model["link_name"], out["link_name"]) or not err < 1e-6:
                raise ValueError(f"Harp robot alignment failed ({err})")
        out["position_m"] = points
        report.update(end_checks=len(ends)*len(refs), end_drift_m=0., has_full_nodes=True,
                      node_samples=len(refs)*7401, link_matrix_max_difference=err)
    return out, report
