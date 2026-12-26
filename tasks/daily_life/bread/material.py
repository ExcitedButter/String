"""Recover the unlit grain attributes of the bread shot, with no image or scene output."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from Rendering.harness.film.sampling import Samples
from tasks.daily_life.bread.knife import clocks, digest
from tasks.daily_life.bread.playback import GrainTrack
from tasks.runtime import external


RAMP = ((0., (.015, .02, .22)), (.22, (.03, .22, .80)), (.45, (.05, .62, .55)),
        (.62, (.35, .75, .12)), (.80, (.95, .72, .05)), (1., (.80, .06, .03)))


def smooth(a, b, x):
    f = np.clip((x-a)/(b-a), 0., 1.)
    return f*f*(3 - 2*f)


def ramp(damage):
    """Linear RGB stops for a field whose upper scale limit is 40%."""
    f = np.clip(damage/.40, 0., 1.)
    rgb = np.zeros((len(f), 3), np.float32)
    for (left, c), (right, d) in zip(RAMP[:-1], RAMP[1:]):
        part = (left <= f) & (f <= right)
        u = ((f[part]-left)/(right-left))[:, None]
        rgb[part] = (1-u)*np.array(c) + u*np.array(d)
    return rgb


def layer_index(frame, field, frames, layers):
    row = np.flatnonzero((frames == frame) & (layers == field))
    if len(row) != 1:
        raise ValueError(f"Expected one sample for frame {frame} on layer {int(field)}")
    return int(row[0])


class Surface:
    """Each material grain follows 12 particles. Crust loss uses six separate neighbours."""

    def __init__(self, root, archive):
        spec = json.loads((HERE/"knife.json").read_text())
        spec["field_sha256"] = json.loads((HERE/"observations.json").read_text())["field_sha256"]
        t, points, damage = archive["time_s"], archive["particles"], archive["display_damage"]
        for values, key in ((t, "time_s_sha256"), (points, "particles_sha256"), (damage, "field_sha256")):
            if digest(values) != spec[key]:
                raise ValueError(f"Source data mismatch for {key}")
        self.track = GrainTrack(root, Samples(t, points), damage)
        ids = self.track.g["index"]
        if not np.array_equal(archive["grain_index"], ids):
            raise ValueError("Use the detailed bread trajectory with the original grain bindings")
        with np.load(root/"v7/pts.npz", allow_pickle=False) as p, \
                np.load(root/"display_rest.npz", allow_pickle=False) as fit:
            mapping = np.full(len(p["rest"]), -1, np.int64)
            mapping[ids] = np.arange(len(ids))
            index = mapping[p["tsub"]]
            valid = index >= 0
            self.subset = index[valid]
            self.neighbors = p["ik6"][valid]
            self.weights = p["w6"][valid]
            self.normalizer = np.maximum(p["c6"][valid], 1e-3)
            self.threshold = p["tthr"][valid]
            self.crust, self.interior, self.base = [p[k][ids].astype(np.float32)
                                                   for k in ("colc", "colm", "crustw")]
            signed = (p["rest"][ids].astype(float)-fit["c0"]) @ fit["nk"] - float(fit["dk"])
            self.near = (1-smooth(.014, .024, np.abs(signed))).astype(np.float32)
        with np.load(root/"v7/run.npz", allow_pickle=False) as r:
            self.torn = r["t_torn"].astype(float)
            self.skin = r["crustcol"].astype(np.float32)
            self.flake = r["flake_crust"].astype(np.float32)
            self.brightness = r["cl_lum"]
        # +/- infinity encodes a surface that is already torn or never tears.
        if np.isnan(self.torn).any() or len(np.unique(self.subset)) != len(self.subset):
            raise ValueError("Bad crust clock or duplicate grain")
        self.crumb = {k[6:]: archive[k] for k in archive.files if k.startswith("crumb_")}
        self.frames, self.field, self.times = [archive[k] for k in ("shot_frame", "layer", "source_time_s")]
        if not all(np.array_equal(a, b) for a, b in zip(
                clocks(spec), (self.frames, self.field, self.times), strict=True)):
            raise ValueError("Expected 373 layer samples")

    def loose(self, row, torn):
        c = self.crumb
        owner = c["owner"]
        active = c["active"][row, owner]
        j = owner[active]
        scale = c["scale"][row, j]
        off = scale[:, None] * c["offset_m"][active]
        xyz = c["center_m"][row, j] + np.einsum("nij,nj->ni", c["rotation"][row, j], off)
        xyz[:, 2] = np.maximum(.00015, xyz[:, 2])
        radius = c["radius_m"][active]*np.clip(scale*1.5, 0, 1)
        mix = self.flake*(1-torn[c["source_particle"]])
        crumb = np.array([.92, .775, .60], np.float32)
        crust = np.array([.82, .335, .155], np.float32)
        color = (crumb + mix[j, None]*(crust-crumb))*self.brightness[active, None]
        return dict(crumb_index=np.flatnonzero(active), crumb_position_m=xyz.astype(np.float32),
                    crumb_radius_m=radius.astype(np.float32), crumb_rgb=np.clip(color, 0, 1).astype(np.float32))

    def sample(self, row):
        instant = self.times[row]
        xyz, field = self.track.at(instant)
        torn = smooth(0., .60, instant-self.torn+.20).astype(np.float32)
        fraction = (self.weights*(self.skin*torn)[self.neighbors]).sum(axis=1)/self.normalizer
        exposed = np.clip((fraction-self.threshold)*9+.5, 0, 1)
        amount = self.base.copy()
        amount[self.subset] *= 1-exposed
        color = self.interior + amount[:, None]*(self.crust-self.interior)
        glow = np.zeros_like(field)
        if self.field[row]:
            mix = smooth(.015, .07, field)*self.near
            affected = mix > 0
            m = mix[affected, None]
            color[affected] = color[affected]*(1-m) + m*ramp(field[affected])
            glow = .25*mix
        result = dict(frame=self.frames[row], layer=self.field[row], time_s=instant, position_m=xyz,
                      grain_index=self.track.g["index"], radius_m=self.track.g["rad"], rgb=color,
                      glow=glow, damage=field, crust_weight=amount, **self.loose(row, torn))
        if (not all(np.isfinite(x).all() for x in result.values())
                or not all(np.all((0 <= result[k]) & (result[k] <= 1)) for k in ("rgb", "glow", "crumb_rgb"))
                or not (result["crumb_radius_m"] > 0).all()):
            raise ValueError(f"Malformed grain data at {instant} s")
        summary = dict(frame=int(self.frames[row]), layer=int(self.field[row]), time_s=float(instant),
                       grains=len(xyz), torn_over_half=int((exposed > .5).sum()), eligible=len(exposed),
                       field_grains=int((glow > 0).sum()), loose_points=len(result["crumb_index"]),
                       sha256={name: digest(a) for name, a in result.items() if np.ndim(a)})
        return result, summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trajectory", type=Path, help="Detailed knife.npz")
    p.add_argument("--records-root", type=Path, required=True)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--frame", type=int, help="Save the attributes at this picture")
    mode.add_argument("--all", action="store_true", help="Check all layer samples, save only statistics and digests")
    p.add_argument("--layer", choices=("material", "field"))
    p.add_argument("--out", type=external, required=True)
    args = p.parse_args()
    if args.all == bool(args.layer):
        p.error("Use --all alone or --frame with --layer")
    if args.out.exists():
        p.error("Choose a new output directory")
    with np.load(args.trajectory, allow_pickle=False) as archive:
        surface = Surface(args.records_root/"world/bread/data", archive)
    rows = range(len(surface.frames)) if args.all else [
        layer_index(args.frame, args.layer == "field", surface.frames, surface.field)]
    args.out.mkdir(parents=True, exist_ok=False)
    samples = []
    for row in rows:
        attributes, summary = surface.sample(row)
        samples.append(summary)
        if not args.all:
            np.savez(args.out/"grains.npz", **attributes)
        elif len(samples) % 20 == 0:
            print(f"Checked {len(samples)}/{len(rows)} layer samples", flush=True)
        del attributes
    with (args.out/"material.json").open("x") as f:
        json.dump(dict(solver_steps=0, samples=samples), f, allow_nan=False, indent=2)
        f.write("\n")
    print(len(samples), "layer samples checked")


if __name__ == "__main__":
    main()
