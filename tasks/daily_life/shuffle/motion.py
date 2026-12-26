"""Rebuild the W2 G2 shuffle clock and check the displayed deck measurements."""
import hashlib
import json
from pathlib import Path

import numpy as np

from Rendering.harness.film.camera import camera
from String_World.harness.measurements.surface_gap import nearest_face_sample
from tasks.fem_shots import CARD_STEPS, DECK, card_row, reference

HERE = Path(__file__).resolve().parent
FIELD = range(38, 114)
LABELS = np.arange(DECK) // 105


def clock():
    frame = np.arange(360)
    time = np.where(frame < 192, .5 + .5*frame/30, .85 + .25*(frame-192)/30)
    state = (time/.002 - 11) / 10
    return frame, time, state


def release(source):
    with np.load(source / "scene.npz", allow_pickle=False) as data:
        steps = data["source_indices"]*10
        poses = data["transforms"]
        cameras = data["cameras"]
        nodes = np.stack([data[f"card_{i}_verts"] for i in range(54)], axis=1)
        faces = np.concatenate([data[f"card_{i}_faces"][:168] + i*105 for i in range(54)])
    if (nodes.shape != (210, 54, 210, 3) or faces.shape != (9072, 3)
            or not np.array_equal(steps, np.rint(15 + np.arange(210)*5/3).astype(int)*10)
            or poses.shape != (210, 72, 4, 4) or cameras.shape != (210, 3, 4, 4)
            or np.any(faces < 0) or np.any(faces >= DECK)
            or not all(np.isfinite(a).all() for a in (poses, cameras, nodes))):
        raise ValueError("The public recording has an invalid payload or clock")
    # The recording stores both sides of each shell. Their average recovers its mid-surface.
    middle = (nodes[:, :, :105] + nodes[:, :, 105:])*.5
    return dict(release_step=steps, release_position_m=middle.reshape(210, DECK, 3),
                release_links=poses, release_cameras=cameras, triangles=faces)


def edges(faces):
    return np.unique(np.sort(np.vstack((faces[:, :2], faces[:, 1:], faces[:, ::2])), axis=1), axis=0)


def edge_lengths(points, pairs):
    return np.linalg.norm(points[pairs[:, 0]] - points[pairs[:, 1]], axis=1)


def bend_radius_mm(points):
    grid = points.reshape(54, 7, 15, 3)
    a, b = np.diff(grid, axis=2)[:, :, :-1], np.diff(grid, axis=2)[:, :, 1:]
    chord = grid[:, :, 2:] - grid[:, :, :-2]
    den = np.linalg.norm(a, axis=-1)*np.linalg.norm(b, axis=-1)*np.linalg.norm(chord, axis=-1)
    curv = 2*np.linalg.norm(np.cross(a, b), axis=-1) / np.maximum(den, 1e-18)
    return round(1000 / max(float(curv.mean(1).max()), 1e-9), 2)


def field(points, forces, faces, *, section=None):
    """Use the same vertex to nearest 40 face centroids sample as the W2 panel."""
    pairs = edges(faces)
    rest = edge_lengths(points[0].astype(float), pairs)
    rows = []
    for k in FIELD:
        xyz = points[k].astype(float)
        speeds = np.linalg.norm(points[k+1].astype(float) - points[k-1], axis=1)/.04
        f = np.linalg.norm(forces[k].astype(float), axis=1)
        strain = np.max(np.abs(edge_lengths(xyz, pairs) / rest - 1))
        node, tri, d = nearest_face_sample(xyz, faces, LABELS)
        gap = np.full(DECK, np.inf)
        np.minimum.at(gap, node, d*1000)
        if not np.isfinite(gap.min()):
            raise ValueError(f"No inter-card distance at sample {k}")
        near = d < .0003
        neighbours = np.column_stack((LABELS[node[near]], LABELS[faces[tri[near], 0]]))
        n_pairs = len(np.unique(np.sort(neighbours, axis=1), axis=0))
        touching = ((gap < .3) & (f > .02)).reshape(54, 105).any(1)
        if section is not None:
            # The side inset follows row 3 on each 7 by 15 mid-surface.
            mid = np.arange(DECK).reshape(54, 7, 15)[:, 3]
            section.append(dict(xz_mm=(xyz[mid][..., [0, 2]] * 1000).astype("<f4"),
                                gap_mm=gap[mid].astype("<f4"), force_N=f[mid].astype("<f4")))
        rows.append([k, float(gap.min()), float(strain), bend_radius_mm(xyz), round(float(speeds.max()), 4),
                     float(f.sum()), int((f > .02).sum()), n_pairs, int(touching.sum())])
    return np.array(rows)


def readouts(rows):
    _, _, state = clock()
    result = []
    for frame in range(192, 360):
        k = int(state[frame])
        a = float(state[frame] - k)
        left, right = rows[k - FIELD.start:k - FIELD.start + 2]
        # Four decimals in the panel's state selector. Bend and speed keep the
        # unrounded display clock used by the earlier geometry pass.
        w = round(a, 4)
        _, gap, strain, _, _, load, *_ = (1 - w) * left + w * right
        radius, speed = ((1 - a)*left + a*right)[3:5]
        pressed = int((left if w < .5 else right)[6])
        result.append([frame, f"{max(.1-gap, 0):.4f} mm", f"{100*strain:.4f} %", f"{radius:.1f} mm",
                       f"{speed:.3f} m/s", f"{load:.1f} N", f"{pressed:,}"])
    return result


def records(root, refs, faces):
    folder = root / "仿真记录/G2/delivered_20261128"
    topology = np.load(folder / "surface_faces.npy", allow_pickle=False)
    if not np.array_equal(topology[(topology < DECK).all(1)], faces):
        raise ValueError("Recording and production deck topologies differ")
    x, f = [np.empty((362, DECK, 3), np.float32) for _ in range(2)]
    for i, step in enumerate(CARD_STEPS):
        p, g = [np.load(folder / f"{prefix}_{step}.npy", allow_pickle=False) for prefix in ("x", "fr")]
        if not np.array_equal(card_row(step, p, g), refs[i]):
            raise ValueError(f"Deck centroids or forces differ at step {step}")
        x[i], f[i] = p[:DECK], g[:DECK]
    return x, f


def interpolate(time, samples, values):
    i = np.searchsorted(samples, time, side="right") - 1
    if (i < 0).any() or (i >= len(samples) - 1).any():
        raise ValueError("Frame requires extrapolation")
    weight = ((time-samples[i])/(samples[i+1]-samples[i]))[:, None, None]
    return (1-weight)*values[i] + weight*values[i+1]


def recover(source, original, prepare):
    cfg = json.loads((HERE / "observations.json").read_text())
    refs = reference("shuffle")
    frame, time, state = clock()
    data = np.array(cfg["field"])
    if (data.shape != (76, 9) or not np.isfinite(data).all() or not np.array_equal(data[:, 0], FIELD)
            or data[:, 1].min() < .1 or not np.array_equal(data[:, 6], refs[FIELD, 4])
            or not np.allclose(data[:, 5], refs[FIELD, 6], rtol=0, atol=5.1e-7)):
        raise ValueError("G2 contact panel has inconsistent data")
    expected = json.loads((HERE / "shot.json").read_text())["panel_frames"]
    actual = readouts(data)
    if actual != expected:
        raise ValueError(next(f"Deck panel readout {a} differs from {b}" for a, b in zip(actual, expected, strict=True)
                              if a != b))
    out = release(source)
    out.update(camera(HERE / "camera.json", len(frame)))
    out.update(shot_frame=frame, shot_time_s=time, state=state, solver_step=refs[:, 0].astype(int),
               center_mm=refs[:, 1:4], pressed=refs[:, 4].astype(int), peak_N=refs[:, 5],
               total_N=refs[:, 6], contact_measurements=data)
    report = dict(states=len(refs), frames=len(frame), camera_frames=len(frame), panel_frames=len(actual), cards=54,
                  nodes_per_card=105, release_states=210, release_nodes=210*DECK,
                  minimum_sampled_gap_mm=float(data[:, 1].min()), exclusion_mm=.1,
                  gap_check="76 recorded snapshots, 40 nearest face centroids, vertex-face only",
                  interpolation_checked=False, mesh_review="tasks/daily_life/shuffle/clearance.py --mode review",
                  field_columns=cfg["field_columns"], has_original_vectors=False)
    if original and not prepare:
        x, f = records(original, refs, out["triangles"])
        for name, values in (("position", x), ("force", f)):
            if hashlib.sha256(values.tobytes()).hexdigest() != cfg[name + "_sha256"]:
                raise ValueError(f"G2 {name} array changed")
        checked = field(x, f, out["triangles"])
        if not np.allclose(data, checked, rtol=0, atol=1e-9) or readouts(checked) != expected:
            raise ValueError("G2 raw state and contact field disagree")
        with np.load(original / "world/cards/data/cards_scene.npz", allow_pickle=False) as model:
            if not np.array_equal(model["steps"], refs[:, 0]):
                raise ValueError("G2 hand clock changed")
            links = model["link_M"]
            if links.shape != (362, 60, 4, 4) or not np.isfinite(links).all():
                raise ValueError("Invalid fitted hand motion")
            out.update(fitted_hand_links=links, fitted_hand_names=model["link_name"])
        out.update(position_m=x, force_N=f)
        report.update(has_original_vectors=True, position_samples=DECK*len(x), force_samples=DECK*len(f),
                      fitted_hand_links=60, shot_source="G2 362-state mid-surfaces")
        out["shot_position_m"] = interpolate(time, refs[:, 0]*.002, x)
    elif not prepare:
        report.update(shot_source="linear interpolation of 210 public recording mid-surfaces")
        out["shot_position_m"] = interpolate(time, out["release_step"]*.002, out["release_position_m"])
    return out, report
