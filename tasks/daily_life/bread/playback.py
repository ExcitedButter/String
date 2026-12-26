"""Sample the knife, hands and loaf on both W2 layer clocks."""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from Rendering.harness.film.sampling import Samples, sample_poses, fit_rotation

HERE = Path(__file__).resolve().parent


def blend(a, b, f):
    w = np.clip(f, 0., 1.)
    return a + w*w*(3-2*w)*(b-a)


def cameras(spec, frame, layer):
    """The material layer holds at 249. Its close move begins 100 frames after the lead-in."""
    wide, middle, start, stop = np.array(spec["camera_keys"])
    first_close = blend(start, stop, 14/134)
    values = []
    for i, field in zip(frame, layer):
        if field:
            source = spec["field_map"][int(i) - spec["field_start"]]
        elif i <= 104:
            values.append(blend(wide, middle, i/104))
            continue
        elif i < 134:
            values.append(blend(middle, first_close, (i-104)/30))
            continue
        else:
            source = min(i, spec["material_hold"]) - 100
        values.append(blend(start, stop, (source-20)/134))
    return np.asarray(values)


def blade_faces():
    faces = []
    for base in range(0, 125, 5):
        for k in range(5):
            a, b = base + k, base + (k+1) % 5
            faces.extend([[a, b, a+5], [b, b+5, a+5]])
    for base in (0, 125):
        faces.extend([[base, base+i, base+i+1] for i in range(1, 4)])
    return faces


def depth(points, edge):
    """Largest penetration into the top surface of a 6 mm column over each edge sample."""
    columns = cKDTree(points[:, :2]).query_ball_point(edge[:, :2], .006)
    top = np.array([max(points[ids, 2], default=-1.) for ids in columns])
    return float(np.maximum(0., top - edge[:, 2]).max()*1e3)


def shot(spec, times, links, knife, frame, layer, t, points, readings):
    target = np.asarray(spec["display_link_local_basis"]).reshape(72, 4, 4)
    local = links @ target
    arm = sample_poses(times, local, t)
    blade = sample_poses(times, knife, t)
    sections = np.asarray(spec["blade_sections_m"]).reshape(26, 5, 3)
    edge = sections[:, 0] @ blade[:, :3, :3].transpose(0, 2, 1) + blade[:, None, :3, 3]
    hold = np.ones(points.y.shape[1], dtype=bool)
    hold[spec["loose"]] = False
    field = layer == 1
    measured = np.array([depth(points.at(u)[hold], b) for u, b in zip(t[field], edge[field])])
    delta = measured - readings["depth_mm"]
    counts = PchipInterpolator(times, np.array(spec["lost_counts"]), axis=0)(t[field])
    lost = np.round(counts.max(axis=1), 1)
    if not np.isfinite(measured).all() or np.max(np.abs(delta)) > .001:
        raise ValueError(f"Blade depth differs by {abs(delta).max():.6g} mm at field index {np.argmax(abs(delta))}")
    if (np.diff(lost) < 0).any():
        raise ValueError("Separated-neighbour count decreased")
    panels = json.loads((HERE / "shot.json").read_text())["panel_frames"]
    for j in range(2, len(lost)):
        row = [j+250, f"{lost[j]:,.0f}", f"{readings['force_N'][j]:.2f} N",
               f"{readings['depth_mm'][j]:.1f} mm", f"{readings['area_cm2'][j]:.2f} cm²",
               f"{readings['work_upper_mJ'][j]:.1f} mJ"]
        if row != panels[j-2]:
            raise ValueError(f"Knife readout differs at {j+250}. {row} vs {panels[j-2]}")
    extra = dict(shot_links=arm, shot_blade=blade, blade_sections_m=sections, shot_edge_m=edge,
                 shot_camera=cameras(spec, frame, layer), measured_depth_mm=measured,
                 lost_ever_interpolated=lost)
    info = dict(camera_columns=spec["camera_columns"], pose_samples=len(arm), edge_samples_per_pose=26,
                depth_checks=len(measured), max_depth_difference_mm=float(np.abs(delta).max()),
                rms_depth_difference_mm=float(np.sqrt(np.mean(delta**2))),
                panel_frames=len(panels), lost_ever_at_289=int(round(lost[39])))
    return extra, info


def grain_inputs(root):
    """Read only the numerical grain bindings from the optional production archive."""
    expected = json.loads((HERE / "knife.json").read_text())["display_inputs_sha256"]
    for name, digest in expected.items():
        h = hashlib.sha256()
        with (root / name).open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024*1024), b""):
                h.update(chunk)
        if h.hexdigest() != digest:
            raise ValueError(f"Grain binding source {name} changed")
    with np.load(root / "v7/pts.npz", allow_pickle=False) as pts, \
            np.load(root / "display_rest.npz", allow_pickle=False) as fit:
        rest = pts["rest"].astype(float)
        distance = (rest-fit["c0"]) @ fit["nk"] - float(fit["dk"])
        selected = (pts["dside"] < .003) | (rest[:, 2] < .001) | (np.abs(distance) < .0075)
        if rest.shape != (1836735, 3) or not selected.any():
            raise ValueError("Expected all W2 bread grain bindings")
        data = {k: pts[k][selected] for k in ("idx", "w", "wa", "base", "half", "rad")}
    if (data["idx"].shape != (int(selected.sum()), 12) or data["idx"].min() < 0
            or data["idx"].max() >= 72915 or np.any(data["rad"] <= 0)
            or not all(np.isfinite(a).all() for a in data.values())
            or not all(np.allclose(data[k].sum(axis=1), 1, atol=1e-5) for k in ("w", "wa"))):
        raise ValueError("Invalid grain weights, radii or particle IDs")
    data["index"] = np.flatnonzero(selected)
    return data


class GrainTrack:
    """Recover a numerical point cloud at any time in the recorded cut."""

    def __init__(self, root, curve, damage):
        self.g = grain_inputs(root)
        self.curve = curve
        self.field = Samples(curve.t, damage.astype(np.float32))
        with np.load(root / "v7/run.npz", allow_pickle=False) as src:
            self.rest = src["x0"]
            self.cores = [src["fit0"], src["fit1"]]
            if not np.array_equal(np.flatnonzero(src["loose"]), json.loads((HERE / "knife.json").read_text())["loose"]):
                raise ValueError("Loose crumb selection changed")

    def at(self, instant):
        g = self.g
        points = self.curve.at(instant)
        rotations = [fit_rotation(self.rest[select], points[select]) for select in self.cores]
        p32 = points.astype(np.float32)
        fraction = self.field.at(instant).astype(np.float32)
        xyz = np.empty_like(g["base"], dtype=np.float32)
        values = np.empty(len(xyz), dtype=np.float32)
        for off in range(0, len(xyz), 65536):
            sl = slice(off, off+65536)
            idx = g["idx"][sl]
            xyz[sl] = np.einsum("ij,ijk->ik", g["w"][sl], p32[idx])
            values[sl] = (g["wa"][sl] * fraction[idx]).sum(axis=1)
        for half, rot in enumerate(rotations):
            rows = g["half"] == half
            xyz[rows] += g["base"][rows] @ rot.T.astype(np.float32)
        xyz[:, 2] = np.maximum(.00025, xyz[:, 2])
        if not np.isfinite(xyz).all() or not np.all((values >= 0) & (values <= 1.00001)):
            raise ValueError(f"Invalid grain field at {instant}")
        return xyz, values


def crumbs(root, keys, requested):
    """Store each loose clump's motion once and keep its constituent offsets in local coordinates."""
    with np.load(root / "v7/run.npz", allow_pickle=False) as src:
        poses = Samples(keys, src["flake_pos"])
        growth = Samples(keys, src["flake_grow"])
        center = np.stack([poses.at(t) for t in requested])
        size = np.clip(np.stack([growth.at(t) for t in requested]), 0, 1)
        ids = src["cl_id"]
        if (center.shape != (len(requested), 286, 3) or size.shape != center.shape[:2]
                or len(ids) != 19697 or not np.array_equal(np.unique(ids), np.arange(286))):
            raise ValueError("Missing crumb or binding")
        rng = np.random.default_rng(21)
        yaw = Rotation.from_euler("z", rng.uniform(0., 2*np.pi, size=(286, 1))).as_matrix()
        spin = rng.normal(size=(286, 3))
        spin /= np.linalg.norm(spin, axis=-1, keepdims=True)
        z = center[..., 2]
        angle = blend(0., 1., (z-.0025)/.0055)*(1.2 + 260*z)
        rotations = Rotation.from_rotvec((spin*angle[..., None]).reshape(-1, 3)).as_matrix()
        rot = rotations.reshape(*size.shape, 3, 3) @ yaw
        # The field edit ends at 173.32 s, earlier than the last saved state.
        if (not all(np.isfinite(v).all() for v in (center, size, rot))
                or int((growth.at(keys[-1]) > .02).sum()) != 186 or int((size[-1] > .02).sum()) != 162):
            raise ValueError("Final detached crumb count or track changed")
        return dict(crumb_center_m=center, crumb_rotation=rot, crumb_scale=size, crumb_active=size > .02,
                    crumb_source_particle=src["flake_idx"], crumb_owner=ids, crumb_offset_m=src["cl_off"],
                    crumb_radius_m=src["cl_rad"])


def grains(root, curve, damage, frame, layer, t):
    """Recover grain centres at three anchor frames and crumb poses for all layer samples."""
    anchors = np.array([134, 252, 289])
    times = [t[(frame == f) & (layer == (f >= 250))].item() for f in anchors]
    track = GrainTrack(root, curve, damage)
    centers, fractions = zip(*(track.at(u) for u in times))
    return dict(grain_frame=anchors, grain_index=track.g["index"], grain_radius_m=track.g["rad"],
                grain_position_m=np.asarray(centers), grain_damage=np.asarray(fractions),
                **crumbs(root, curve.t, t))
