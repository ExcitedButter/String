"""Reconstruct the measured side projection and compare it with an S8 passive tracer."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import label

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from String_World.harness.aero.tracer import jet_metrics, profile_distance

# Eye of the earlier side measurement, not a camera of the edited movie.
EYE = (3.042185770220368, 4.9768748222941674, 0.9287475024391123)
ORIGIN, SPACING, SHAPE = (0.86, 0.55), 0.0025, (702, 380)
OUTLET = (0.875, 1.0, 1.0)
STATIONS = (0.9375, 1.0, 1.125, 1.375, 1.75, 2.125, 2.5)
KEYS, STRIDE = 109, 4
SOURCE = "39dc8c228c30364838fb196264105c3743defa874dfed333e7c9bcc608501e0e"
CLEAN = "613863a24848ed9403a23f7d2f7a13c1f04d16b0d9a8241abb4d6ef0306a06d3"


def remove_specks(tau):
    """Keep the largest component by optical depth and any component peaking at 0.08 or more."""
    field = tau.astype(np.float32)
    if field.ndim != 2 or not np.isfinite(field).all() or (field < 0).any():
        raise ValueError("Expected nonnegative finite optical depths")
    groups, count = label(field > 0.004)
    if count <= 1:
        return tau.copy(), 0
    sums = np.bincount(groups.ravel(), weights=field.ravel(), minlength=count + 1)
    main = 1 + np.argmax(sums[1:])
    maxima = np.zeros(count + 1, np.float32)
    np.maximum.at(maxima, groups, field)
    discard = maxima < 0.08
    discard[[0, main]] = False
    result = tau.copy()
    result[discard[groups]] = 0
    return result, int(discard.sum())


def digest(a):
    return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()


def recorded(root):
    path = root / "world/air/data/dye5_measured.npz"
    with np.load(path, allow_pickle=False) as z:
        tau = z["tau"]
        if (
            tau.shape != (KEYS, *SHAPE)
            or digest(tau) != SOURCE
            or (float(z["x0"]), float(z["z0"])) != ORIGIN
            or float(z["h"]) != SPACING
            or float(z["key_dt"]) != 0.02
        ):
            raise ValueError("Wrong W2 tracer grid, sample times or array digest")
        x = ORIGIN[0] + (np.arange(SHAPE[0]) + 0.5) * SPACING
        if not np.allclose(z["kx"], (x - EYE[0]) / (1 - EYE[1]), rtol=0, atol=1e-7):
            raise ValueError("Side measurement eye disagrees with the archived rays")
    components = []
    clean = np.empty_like(tau)
    for i, section in enumerate(tau):
        clean[i], count = remove_specks(section)
        components.append(count)
    if digest(clean) != CLEAN:
        raise ValueError("The cleaned optical depth differs from the production array")
    change = tau - clean
    return clean, dict(
        keys=len(tau),
        raw_sha256=SOURCE,
        cleaned_sha256=CLEAN,
        changed_keys=int(np.count_nonzero(components)),
        discarded_components=sum(components),
        changed_samples=int(np.count_nonzero(change)),
        drop_max=float(change.max()),
        fraction_of_total=float(change.sum(dtype=float) / tau.sum(dtype=float)),
    )


def reduce_run(run):
    from String_World.solvers.AERO.tool.air_dump import read_dump

    config = json.loads((run / "resolved_config.json").read_text())
    air = config["air"]["scene"]
    box = air["box"]
    dryer = box["solids"][0]
    if (
        config["simulation"]["dt"] != 0.005
        or air["dump_stride"] != STRIDE
        or dryer["center"] != [0.8, 1.0, 1.0]
        or dryer["axis"] != [1.0, 0.0, 0.0]
        or dryer["length"] != 0.15
        or dryer["radius"] != 0.02
        or not dryer["dye"]
        or dryer["outlet"] != {"speed": 12.0, "ramp": 0.1}
        or box["rho"] != 1.2
    ):
        raise ValueError(
            "Expected S8 geometry, 12 m/s outlet, 0.1 s ramp and 50 Hz air dumps"
        )
    values = []
    stamps = []
    for i in range(KEYS):
        p = run / f"fluid{i * STRIDE:04d}.airdump"
        dump = read_dump(p)
        stamps.append(hashlib.sha256(p.read_bytes()).hexdigest())
        values.append(
            jet_metrics(dump, EYE, ORIGIN, SPACING, SHAPE, STATIONS, OUTLET, box["rho"])
        )
        if (i + 1) % 10 == 0:
            print(i + 1, "air dumps checked", flush=True)
    return dict(
        {k: np.stack([row[k] for row in values]) for k in values[0]},
        dump_sha256=np.array(stamps),
        seconds=np.arange(KEYS) / 50,
        x_m=np.array(STATIONS),
        eye_m=np.array(EYE),
        origin_m=np.array(ORIGIN),
        spacing_m=np.array(SPACING),
    )


def validate(values):
    for k, expected in [
        ("seconds", np.arange(KEYS) / 50),
        ("x_m", STATIONS),
        ("eye_m", EYE),
        ("origin_m", ORIGIN),
        ("spacing_m", SPACING),
    ]:
        if not np.array_equal(values[k], expected):
            raise ValueError(f"Wrong {k}")
    dims = {
        "x_profile": SHAPE[0],
        "z_profile": SHAPE[1],
        "flux_N": len(STATIONS),
        "area_m2": len(STATIONS),
    }
    for k in [
        *dims,
        "total",
        "cells",
        "min_scalar",
        "max_scalar",
        "below_zero",
        "above_one",
        "below_tolerance",
        "positive_integral_m3",
        "negative_magnitude_m3",
    ]:
        a = values[k]
        if (
            a.shape != ((KEYS, dims[k]) if k in dims else (KEYS,))
            or not np.isfinite(a).all()
            or (k != "min_scalar" and (a < 0).any())
        ):
            raise ValueError(f"Invalid air profile {k}")
    x = values["x_profile"].sum(axis=1)
    if (
        not np.allclose(x, values["z_profile"].sum(axis=1), rtol=1e-10, atol=1e-14)
        or (x > values["total"] + 1e-13).any()
        or (values["area_m2"] <= 0).any()
        or (values["cells"] <= 0).any()
        or (values["below_tolerance"] > values["below_zero"]).any()
        or (values["below_zero"] + values["above_one"] > values["cells"]).any()
        or (values["min_scalar"] > values["max_scalar"]).any()
    ):
        raise ValueError("Inconsistent profile statistics")
    if values["dump_sha256"].shape != (KEYS,) or any(
        len(v) != 64 or not set(v) <= set("0123456789abcdef")
        for v in values["dump_sha256"]
    ):
        raise ValueError("Invalid dump digests")


def compare(clean, values):
    validate(values)
    rows = []
    for k, section in enumerate(clean):
        row = dict(index=k, time_s=k / 50, source_frame=k * STRIDE)
        for axis, field in enumerate(("x", "z")):
            row[field] = profile_distance(
                section.sum(axis=1 - axis, dtype=float),
                values[field + "_profile"][k],
                ORIGIN[axis],
                SPACING,
            )
        rows.append(row)
    phases = {}
    for name, start, stop in [
        ("before_release", 0, 53),
        ("tracked", 53, 90),
        ("continued", 90, 109),
    ]:
        valid = [
            r for r in rows[start:stop] if r["x"] is not None and r["z"] is not None
        ]
        if not valid:
            raise ValueError("No tracer in " + name)
        phases[name] = {"keys": len(valid)}
        for axis in ("x", "z"):
            errors = [r[axis]["w1_mm"] for r in valid]
            phases[name][axis + "_median_w1_mm"] = float(np.median(errors))
            phases[name][axis + "_max_w1_mm"] = max(errors)
    positive = values["positive_integral_m3"]
    negative = values["negative_magnitude_m3"]
    ratio = np.divide(
        negative, positive, out=np.zeros_like(negative), where=positive > 0
    )
    return dict(
        solver_steps=0,
        air_dumps=KEYS,
        phases=phases,
        cells=int(values["cells"].sum()),
        minimum=float(values["min_scalar"].min()),
        maximum=float(values["max_scalar"].max()),
        negative_cells=int(values["below_zero"].sum()),
        above_one_cells=int(values["above_one"].sum()),
        scalar_tolerance=1e-6,
        below_negative_tolerance=int(values["below_tolerance"].sum()),
        scalar_in_range=bool(
            values["min_scalar"].min() >= -1e-6
            and values["max_scalar"].max() <= 1 + 1e-6
        ),
        maximum_negative_to_positive_integral=float(ratio.max()),
        minimum_key=int(values["min_scalar"].argmin()),
        stations_m=list(STATIONS),
        nominal_outlet_flux_N=1.2 * np.pi * 0.02**2 * 12**2,
        median_after_ramp_flux_N=np.median(values["flux_N"][5:], axis=0).tolist(),
        rows=rows,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--records-root", type=Path, required=True)
    source = p.add_mutually_exclusive_group()
    source.add_argument(
        "--run", type=Path, help="AERO directory with fluid0000 through fluid0432"
    )
    source.add_argument("--profiles", type=Path, help="Previously reduced profiles.npz")
    p.add_argument(
        "--strict-scalar",
        action="store_true",
        help="Reject passive tracer values outside [0, 1] by more than 1e-6",
    )
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if args.strict_scalar and not (args.run or args.profiles):
        p.error("--strict-scalar needs a physical run or reduced profiles")
    if (
        args.out.is_symlink()
        or args.out.exists()
        or args.out.resolve().is_relative_to(ROOT)
    ):
        p.error("Choose a new directory outside the checkout")
    clean, production = recorded(args.records_root)
    args.out.mkdir(parents=True, mode=0o700)
    report = dict(production=production, solver_steps=0)
    if args.run or args.profiles:
        if args.run:
            values = reduce_run(args.run)
        else:
            with np.load(args.profiles, allow_pickle=False) as z:
                values = {k: z[k] for k in z.files}
        report["comparison"] = compare(clean, values)
        if args.run:
            np.savez_compressed(args.out / "profiles.npz", **values)
        print(report["comparison"]["phases"])
    np.savez_compressed(args.out / "optical-depth.npz", tau=clean)
    (args.out / "jet.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n"
    )
    print(production)
    if args.strict_scalar and not report["comparison"]["scalar_in_range"]:
        raise SystemExit(
            "The passive tracer exceeded the specified bounds. See jet.json."
        )


if __name__ == "__main__":
    main()
