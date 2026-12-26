"""Read the six original W2 data sources offline. Never execute code in the production package."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from tasks.daily_life.water_pour.measure import Beaker, observations


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def checked(values, shape, name):
    require(values.shape == shape and np.isfinite(values).all(), f"Invalid {name} ({values.shape})")
    return values


class Records:
    """Hash the actual files opened, including their relative names and the revision-12 readouts."""
    def __init__(self, root, scene):
        self.root = root.resolve()
        self.scene = scene
        self.paths = set()

    def file(self, name):
        path = (self.root / name).resolve()
        require(path.is_relative_to(self.root) and path.is_file(), f"Missing production source {name}")
        self.paths.add(path)
        return path

    def source(self, name):
        return self.file(f"仿真记录/{name}")

    def shot(self, name):
        return self.file(f"world/{self.scene}/{name}")

    def digest(self):
        content = hashlib.sha256()
        for path in sorted(self.paths):
            name = path.relative_to(self.root).as_posix()
            content.update(name.encode() + b"\0")
            with path.open("rb") as f:
                content.update(hashlib.file_digest(f, "sha256").digest())
        return content.hexdigest()


def air(records, spec):
    from tasks.daily_life.paper_plane.flight import keys, mesh
    from tasks.daily_life.paper_plane.loads import reference
    ref = json.loads((REPO / "tasks/daily_life/paper_plane/flight.json").read_text())
    position, rotation, labels = keys(ref)
    xyz, topology = mesh()
    dryer, dryer_faces = mesh("dryer_rig")
    loads = reference(xyz, topology, position, rotation)
    with np.load(records.shot("data/scene.npz"), allow_pickle=False) as data:
        vertices = checked(data["plane_V"], (2963, 3), "A4 vertices")
        faces = checked(data["plane_F"], (5718, 3), "A4 triangles")
        require(faces.min() >= 0 and faces.max() < len(vertices), "Bad paper topology")
        require(np.array_equal(xyz, vertices) and np.array_equal(topology, faces), "Folded mesh mismatch")
        require(np.array_equal(dryer, data["dryer_V"]) and np.array_equal(dryer_faces, data["dryer_F"]),
                "Dryer mesh mismatch")
        require(np.allclose(data["jet"], [.875, 1, 1, .02]), "Dryer outlet has moved")
    poses = records.shot("data/plane5_labfit.npz")
    require(hashlib.sha256(poses.read_bytes()).hexdigest() == ref["file_sha256"], "Original flight record changed")
    with np.load(poses, allow_pickle=False) as data:
        rotations = checked(data["R"], (109, 3, 3), "air orientations")
        checked(data["p"], (109, 3), "air locations")
        require(np.array_equal(position, data["p"]) and np.array_equal(rotation, rotations)
                and np.array_equal(labels, data["source"]), "Display key mismatch")
        require(np.allclose(data["t"], np.arange(109) / 50), "Incorrect plane clock")
        require(np.allclose(rotations.transpose(0, 2, 1) @ rotations, np.eye(3), atol=1e-8)
                and np.allclose(np.linalg.det(rotations), 1.), "Invalid plane rotations")
        modes, counts = np.unique(data["source"], return_counts=True)
    with np.load(records.shot("data/dye5_measured.npz"), allow_pickle=False) as data:
        checked(data["tau"], (109, 702, 380), "tracer projection")
    series = json.loads(records.shot("data12.json").read_text())["normal_share_pct"]
    for i in range(spec["readout_frame"], spec["frames"]):
        require(0 <= series[str(i)] <= 100, "Invalid normal force share")
    return dict(poses=109, vertices=len(vertices), triangles=len(faces), dryer_vertices=len(dryer),
                estimated_load_frames=len(loads), observed_and_fitted=dict(zip(modes, map(int, counts))),
                field_time_s=1.06 + (spec["field_frame"] - 234)/360, normal_share_percent=series[str(spec["field_frame"])])


def liquid(records, spec):
    """Independently apply the film's below-rim crossing rule to all unfiltered saved particles."""
    name = "pipette_pour2/"
    rig = Beaker(records.source(name + "scene.npz"), records.source(name + "scene.json"))
    counts = []
    for row in observations():
        k, q = divmod(row[0], 4)
        filename = f"x_{k}_{q}.npy" if q else f"x_{k}.npy"
        path = records.source(name + "frames/" + filename)
        actual = rig.observe(row[0], np.load(path, allow_pickle=False), world=True)
        require(actual == row, f"Water observation changed at {filename}")
        counts.append(actual[1])
    with np.load(records.shot("data12.npz"), allow_pickle=False) as data:
        sampled = data["film"].astype(int) - 381
        require(len(sampled) == 129 and np.array_equal(np.asarray(counts)[sampled], data["n_in"]),
                "Per-frame beaker counts differ from the W2 particle data")
    require(not rig.through.any(), "A particle left the beaker below the 2 mm rim margin")
    return dict(states=len(counts), particles=len(rig.seen), samples=len(rig.seen)*len(counts),
                inside_at_field=counts[spec["field_frame"] - 210 + 520 - 381],
                entered_beaker=int(rig.seen.sum()), left_below_rim=int(rig.through.sum()),
                source_poses=len(rig.body), checked_container="beaker")


def cards(records, spec):
    from tasks.fem_shots import reference, card_row
    expected = reference("shuffle")
    folder = "G2/delivered_20261128/"
    hits = None
    for i, step in enumerate(range(11, 3622, 10)):
        data = {}
        for prefix in ("x", "fr"):
            path = records.source(f"{folder}{prefix}_{step}.npy")
            values = checked(np.load(path, allow_pickle=False), (19353, 3), f"{prefix}_{step}")
            data[prefix] = values
        require(np.array_equal(card_row(step, data["x"], data["fr"]), expected[i]), f"Changed G2 state {step}")
        if step == 701:
            force = np.linalg.norm(values[:54 * 105], axis=1)
            hits, peak = int((force > .02).sum()), float(force.max())
    require(hits == 1741 and round(peak, 2) == 2.53, "G2 load reference at step 701 differs")
    with np.load(records.shot("data12.npz"), allow_pickle=False) as data:
        require(np.array_equal(data["states"], np.arange(38, 114)), "Unexpected card strain clock")
        peak_strain = float(checked(data["strain"], (76,), "strain").max())
    return dict(cards=54, nodes_per_card=105, states=362, step_s=.002,
                nodes_over_20mN_at_701=hits, peak_N_at_701=peak, maximum_sampled_strain=peak_strain)


def bread(records, spec):
    from tasks.daily_life.bread.knife import check_fields, field_history
    history, readings = field_history(json.loads((REPO / "tasks/daily_life/bread/knife.json").read_text()))
    with np.load(records.shot("data/v7/run.npz"), allow_pickle=False) as run:
        checked(run["pos"], (157, 72915, 3), "bread motion")
        require(np.all(np.diff(run["T"]) > 0) and np.all(np.diff(run["sel"]) > 0), "Nonmonotone cut motion")
        with np.load(records.shot("data12.npz"), allow_pickle=False) as data:
            check_fields(history, readings, run, data)
    with np.load(records.shot("data/v7/pts.npz"), allow_pickle=False) as pts:
        rest = checked(pts["rest"], (1836735, 3), "display grains")
        idx = checked(pts["idx"], (len(rest), 12), "grain support")
        require(idx.min() >= 0 and idx.max() < 72915, "Grain references missing particle")
    with np.load(records.shot("data/v8_cut.npz"), allow_pickle=False) as cut:
        checked(cut["blade"], (193, 40, 2), "blade sections")
        flags = checked(cut["torn"], (193, 10812), "torn flags")
        require(flags.dtype == bool and not np.any(flags[:-1] & ~flags[1:]), "A severed bond healed")
    with np.load(records.shot("data12.npz"), allow_pickle=False) as data:
        index = spec["field_frame"] - 250
        fields = {k: float(checked(data[k], (111,), k)[index]) for k in ("F", "W", "depth", "A")}
    return dict(saved_states=157, particles=72915, display_grains=len(rest), blade_sections=193,
                final_torn_in_section=int(flags[-1].sum()), field_force_N=fields["F"],
                field_depth_mm=fields["depth"], field_work_mJ=fields["W"], field_area_cm2=fields["A"])


def snow(records, spec):
    with np.load(records.source("fields/snow.npz"), allow_pickle=False) as data:
        checked(data["pos"], (249, 86581, 3), "snow particles")
        checked(data["robot"], (249, 18720, 3), "hand samples")
        for name in ("speed", "d8"):
            require(checked(data[name], (249, 86581), name).min() >= 0, f"Negative {name}")
        t = data["time"]
        require(np.all(np.diff(t) > 0) and np.all(np.diff(data["sel"]) > 0), "Incorrect selection order")
    with np.load(records.shot("data12.npz"), allow_pickle=False) as data:
        require(np.array_equal(data["states"], np.arange(118, 209)), "Unexpected snow contact indices")
        require(checked(data["n"], (91,), "contact samples").min() > 0, "Missing snow contact")
    return dict(states=249, particles_per_state=86581, duration_s=float(t[-1]-t[0]), selected_contact_states=91)


def harp(records, spec):
    from tasks.fem_shots import harp_row, reference
    with np.load(records.shot("data/harp_scene.npz"), allow_pickle=False) as model:
        start, lengths = model["string_first"], model["string_n"]
        require(len(start) == 47 and sum(lengths) == 7401, "Harp layout mismatch")
    source = checked(np.load(records.source("fields/harp/strings/positions.npy"), mmap_mode="r",
                             allow_pickle=False), (1128, 7401, 3), "instrument")
    display = np.load(records.shot("data/strings.npy"), mmap_mode="r", allow_pickle=False)
    require(np.array_equal(source * .01, display), "Harp position or length-unit mismatch")
    measured = [harp_row(i*10, points, display[0].astype(float)) for i, points in enumerate(display)]
    require(np.array_equal(measured, reference("harp")), "Harp displacement history changed")
    ends = np.r_[start, start + lengths - 1]
    require(not np.any(display[:, ends] != display[0, ends]), "Moved string endpoint")
    note = json.loads(records.shot("data12.json").read_text())["frames"]
    for i in range(spec["readout_frame"], spec["frames"]):
        row = note[str(i)]
        require(row["measured"] > 0 and row["theory"] > 0, f"Pitch missing from frame {i}")
    return dict(states=len(display), strings=len(start), nodes=7401, end_drift_m=0,
                source_rate_hz=50, field=note[str(spec["field_frame"])])


CHECKS = dict(air=air, liquid=liquid, cards=cards, bread=bread, snow=snow, harp=harp)


def verify(spec, folder):
    name = spec["clip"]
    records = Records(folder, name)
    hud = json.loads(records.shot("hud12.json").read_text())
    require((hud["round"], hud["name"], hud["frames"]) == (12, name, spec["frames"]), "Wrong shot revision")
    panels = hud.get("cards") or hud.get("layers", [{}])[-1].get("cards") or hud["layer"]["cards"]
    panel = panels[0]
    require(panel["from"] == spec["readout_frame"], "Incorrect field onset")
    rows = panel["rows"]
    require([r["label"] for r in rows] == list(spec["field_readout"]), "Wrong panel labels or order")
    actual = [[i, *[r["values"][i] for r in rows]] for i in range(panel["from"], hud["frames"])]
    require(actual == spec["panel_frames"], "Panel time series differs from production")
    for row in rows:
        values = row["values"][panel["from"]:hud["frames"]]
        require(len(values) == hud["frames"] - panel["from"] and all(x not in ("", None) for x in values),
                "Missing panel observations")
    anchor = {r["label"]: r["values"][spec["field_frame"]] for r in rows}
    require(anchor == spec["field_readout"], "Field readout changed")
    result = CHECKS[name](records, spec)
    digest = records.digest()
    return dict(clip=name, files=len(records.paths), sha256=digest, solver_steps=0, rendered=False,
                readout_frames=hud["frames"]-panel["from"], metadata=anchor, measurements=result)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path)
    p.add_argument("records_root", type=Path, help="Directory containing world and 仿真记录")
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if args.output.resolve().is_relative_to(REPO) or args.output.suffix != ".json":
        p.error("Use an external JSON report")
    shot = json.loads(args.manifest.read_text())
    report = verify(shot, args.records_root)
    require(report["sha256"] == shot["records_sha256"], "Source data differs from the original records")
    with args.output.open("x") as f:
        json.dump(report, f, allow_nan=False, indent=2, ensure_ascii=False)
        f.write("\n")
