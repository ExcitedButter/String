"""Recover the published surface-tension insert from the recorded or a newly solved liquid."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from tasks.daily_life.water_pour.measure import Beaker, PARTICLE_ML, TICKS, require
from tasks.daily_life.water_pour.trajectory import FIRST_FILM_FRAME, read_states, sample_data

# SHA-256 of the 123 published stream.json rows, using the columns and decimal
# precision in fingerprint(). All quantities below are independently measured.
REFERENCE = "17e3298b1b2d40ddef8091202d8d72a9d906654c5e1e7e462d3f4b063010185c"
RHO, GAMMA = 1000., .072


def scales(count, speed):
    require(count > 0 and math.isfinite(speed) and speed >= 0, "Empty or invalid jet station")
    area = count * (PARTICLE_ML * 1e-6) / .020
    diameter = 2 * math.sqrt(area / math.pi)
    inertia, capillary = RHO * speed * speed, GAMMA / diameter
    return dict(particles=count, speed_m_s=speed, diameter_mm=1000*diameter,
                area_mm2=area*1e6, inertia_Pa=inertia, capillary_Pa=capillary, weber=inertia/capillary)


def fingerprint(rows):
    fields = [[r["source_frame"], r["particles"], round(r["speed_m_s"], 4),
               round(r["diameter_mm"], 3), round(r["weber"], 2)] for r in rows]
    return hashlib.sha256(json.dumps(fields, separators=(",", ":")).encode()).hexdigest()


def section(points, body):
    """Select the 20 mm slice used to measure the jet. Keep satellite particles."""
    xyz = (points - body[:3, 3]) @ body[:3, :3] * 1000
    station = ((np.hypot(xyz[:, 0], xyz[:, 1]) < 33) & (xyz[:, 2] > 55) & (xyz[:, 2] < 75))
    return np.flatnonzero(station), xyz[station]


def projected(local):
    """Remove mean lateral tilt, then apply the published in-plane axes."""
    offsets = local - local.mean(axis=0)
    z = offsets[:, 2]
    require(z @ z > 0, "Insufficient depth variation for jet cross-section")
    plane = offsets[:, :2] - z[:, None] * ((z @ offsets[:, :2]) / (z @ z))
    return plane @ np.array([[.98481, .17365], [.17365, -.98481]])


def measure(records, run=None):
    raw = records / "仿真记录/pipette_pour2"
    beaker = Beaker(raw / "scene.npz", raw / "scene.json")
    meta, ids, sample = sample_data()
    points = read_states(run or raw, run is None, beaker, meta, ids, sample)
    rows, particles, coords = [], [], []
    for frame in range(522, 645):
        i = frame - FIRST_FILM_FRAME
        require(TICKS[i+1] == TICKS[i]+1 == TICKS[i-1]+2, "Expected quarter-frame velocity stencil")
        k, q = divmod(TICKS[i], 4)
        body = (1-q/4)*beaker.body[k].astype(float) + q/4*beaker.body[k+1].astype(float)
        # The station uses table coordinates stored in single precision. Velocity
        # uses the original neighboring samples on the nominal 120 Hz clock.
        xyz = points[i].astype(float)
        if run is None:
            xyz = (xyz - beaker.shift).astype("f4").astype(float)
        mask, local = section(xyz, body)
        require(len(mask) > 0, f"Empty station at source frame {frame}")
        velocity = (points[i+1, mask].astype(float) - points[i-1, mask].astype(float)) * 60
        speed = float(np.linalg.norm(velocity, axis=1).astype("f4").astype(float).mean())
        rows.append(dict(short_frame=frame-310, source_frame=frame, quarter_tick=TICKS[i],
                         **scales(len(mask), speed)))
        coords.append(projected(local))
        particles.append(mask)
    offsets = np.r_[0, np.cumsum([len(p) for p in particles])]
    return rows, dict(offsets=offsets, particle=np.concatenate(particles), xy_mm=np.vstack(coords))


def compare(rows, fresh):
    require([r["quarter_tick"] for r in rows] == [r["quarter_tick"] for r in fresh],
            "Incompatible jet clocks")
    report = {}
    for key, digits in (("particles", 0), ("speed_m_s", 4), ("diameter_mm", 2), ("inertia_Pa", 0),
                        ("capillary_Pa", 1), ("weber", 1)):
        original, measured = (np.array([r[key] for r in source]) for source in (rows, fresh))
        diff = np.abs(measured-original)
        same = [f"{a:.{digits}f}" == f"{b:.{digits}f}" for a, b in zip(original, measured, strict=True)]
        report[key] = dict(mean_absolute=float(diff.mean()), maximum=float(diff.max()),
                           peak_short_frame=rows[int(diff.argmax())]["short_frame"],
                           decimals=digits, rounded_matches=sum(same), last_115_matches=sum(same[8:]))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records-root", type=Path, required=True)
    parser.add_argument("--run", type=Path, help="Optional new robot run ending in cell_culture/pour/run")
    parser.add_argument("--out", type=Path, required=True, help="New directory outside the checkout")
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(ROOT) or args.out.exists():
        parser.error("Supply a fresh external output directory")
    original, samples = measure(args.records_root)
    digest = fingerprint(original)
    require(digest == REFERENCE, f"Jet reference mismatch ({digest})")
    report = dict(solver_steps=0, reference_sha256=digest, density_kg_m3=RHO, tension_N_m=GAMMA,
                  origin="recorded", readouts=len(original), rows=original)
    if args.run:
        fresh, samples = measure(args.records_root, args.run)
        report.update(origin="new_integration", rows=fresh, comparison=compare(original, fresh))
    args.out.mkdir(parents=True)
    np.savez(args.out / "section.npz", **samples)
    with (args.out / "jet.json").open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(report["origin"], report["readouts"], "samples,", int(samples["offsets"][-1]), "points")


if __name__ == "__main__":
    main()
