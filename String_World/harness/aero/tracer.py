"""Reduce adaptive air cells to scalar fluxes and one-dimensional tracer profiles."""

import numpy as np


def project_cells(points, concentration, size, eye, origin, spacing, shape):
    """Integrate cell-centred tracer on rays through y=1. All coordinates are in metres.

    Each cell contributes concentration times volume divided by the expansion
    of the projected cross section and the absolute ray cosine. Bin its
    centre, including the Jacobian for perspective. One-dimensional marginal
    distributions avoid any choice of brightness or extinction scale.
    """
    eye = np.asarray(eye, float)
    origin = np.asarray(origin, float)
    size = np.broadcast_to(np.asarray(size, float), (len(points),))
    if (
        points.shape != (len(points), 3)
        or concentration.shape != (len(points),)
        or eye.shape != (3,)
        or origin.shape != (2,)
        or len(shape) != 2
        or min(shape) <= 0
        or not np.isfinite(spacing)
        or spacing <= 0
        or eye[1] == 1.0
        or not np.isfinite([*eye, *origin]).all()
        or not np.isfinite(points).all()
        or not np.isfinite(concentration).all()
        or not np.isfinite(size).all()
        or (size <= 0).any()
        or (concentration < 0).any()
    ):
        raise ValueError("Invalid tracer field, observer or measurement grid")
    direction = points - eye
    if np.any(direction[:, 1] * (1 - eye[1]) <= 0):
        raise ValueError("Cells must lie ahead of the observer")
    factor = (1 - eye[1]) / direction[:, 1]
    screen = eye[[0, 2]] + factor[:, None] * direction[:, [0, 2]]
    indices = np.floor((screen - origin) / spacing).astype(np.int64)
    selected = ((indices >= 0) & (indices < np.asarray(shape))).all(axis=1)
    sec = np.linalg.norm(direction, axis=1) / np.abs(direction[:, 1])
    weights = concentration * (size**3) * factor**2 * sec
    profiles = [
        np.bincount(indices[selected, k], weights=weights[selected], minlength=shape[k])
        for k in range(2)
    ]
    return profiles, float(weights.sum())


def interior(dump):
    """Yield cell centres, lower x face velocity and dye grouped by cell size."""
    channels = dump["channels"]
    if "dye" not in channels or "u" not in channels:
        raise ValueError("This comparison requires velocity and dye channels")
    u, dye = channels.index("u"), channels.index("dye")
    offsets = np.stack(np.unravel_index(np.arange(512), (8, 8, 8)), axis=1)
    groups = {}
    for (level, i, j, k), tile in dump["tiles"].items():
        groups.setdefault(level, []).append(([i, j, k], tile))
    for level, tiles in sorted(groups.items()):
        dx = dump["h0"] / (2**level)
        if not 0 <= level <= dump["max_level"] or not np.isfinite(dx) or dx <= 0.0:
            raise ValueError("Invalid grid level")
        ijk, data = zip(*tiles)
        types = np.stack([tile["type"] for tile in data])
        slot, pos = np.nonzero((types & 15) == 2)
        if not len(slot):
            continue
        centres = (np.asarray(ijk)[slot] * 8 + offsets[pos] + 0.5) * dx
        ux, scalar = [
            np.stack([tile["data"][index] for tile in data])[slot, pos].astype(float)
            for index in (u, dye)
        ]
        if not np.isfinite(ux).all() or not np.isfinite(scalar).all():
            raise ValueError("Non-finite velocity or dye")
        yield dx, centres, ux, scalar


def jet_metrics(
    dump, eye, origin, spacing, shape, stations, outlet, density, radius=0.25
):
    """Measure advective x-momentum flux and positive passive tracer. Pressure is excluded."""
    stations = np.asarray(stations, float)
    outlet = np.asarray(outlet, float)
    if (
        stations.ndim != 1
        or not len(stations)
        or not np.isfinite(stations).all()
        or not np.all(np.diff(stations) > 0)
        or outlet.shape != (3,)
        or not np.isfinite(outlet).all()
        or not np.isfinite([density, radius]).all()
        or min(density, radius) <= 0
    ):
        raise ValueError("Invalid momentum flux probes")
    flux = np.zeros_like(stations)
    area = np.zeros_like(stations)
    profiles = [np.zeros(n, float) for n in shape]
    total = 0.0
    count = below = above = below_tolerance = 0
    positive = deficit = 0.0
    smallest, largest = np.inf, -np.inf
    for dx, centres, ux, dye in interior(dump):
        count += len(ux)
        below += int((dye < 0).sum())
        above += int((dye > 1).sum())
        below_tolerance += int((dye < -1e-6).sum())
        positive += float(np.maximum(dye, 0).sum() * dx**3)
        deficit += float(np.maximum(-dye, 0).sum() * dx**3)
        smallest, largest = min(smallest, dye.min()), max(largest, dye.max())
        near = np.hypot(centres[:, 1] - outlet[1], centres[:, 2] - outlet[2]) < radius
        x = centres[near, 0] - 0.5 * dx
        speed = ux[near]
        for i, value in enumerate(stations):
            on_plane = np.abs(x - value) <= 1e-9
            flux[i] += density * dx**2 * np.sum(speed[on_plane] ** 2)
            area[i] += dx**2 * int(on_plane.sum())
        mask = dye > 0
        if mask.any():
            projection, raw = project_cells(
                centres[mask], dye[mask], dx, eye, origin, spacing, shape
            )
            total += raw
            for a, b in zip(profiles, projection):
                a += b
    if not count or not np.all(area > 0):
        raise ValueError("Missing fluid or a station has no interior faces")
    return dict(
        x_profile=profiles[0],
        z_profile=profiles[1],
        total=total,
        flux_N=flux,
        area_m2=area,
        cells=count,
        min_scalar=float(smallest),
        max_scalar=float(largest),
        below_zero=below,
        above_one=above,
        below_tolerance=below_tolerance,
        positive_integral_m3=positive,
        negative_magnitude_m3=deficit,
    )


def profile_distance(a, b, origin, spacing):
    """Wasserstein-1 distance between normalized profiles on a common uniform grid."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if (
        a.ndim != 1
        or not a.size
        or a.shape != b.shape
        or not np.isfinite([a, b]).all()
        or not np.isfinite([origin, spacing]).all()
        or spacing <= 0
        or min(a.min(), b.min()) < 0
    ):
        raise ValueError("Expected aligned nonnegative 1D profiles")
    if a.sum() == 0 or b.sum() == 0:
        return None
    centres = origin + (np.arange(len(a)) + 0.5) * spacing
    row, cdfs = {}, []
    for prefix, weights in (("record", a), ("run", b)):
        unit = weights / weights.sum()
        cdf = unit.cumsum()
        cdfs.append(cdf)
        mean = float(unit @ centres)
        row[prefix + "_centre_m"] = mean
        row[prefix + "_std_m"] = float(np.sqrt(unit @ ((centres - mean) ** 2)))
        row[prefix + "_p95_m"] = float(centres[np.searchsorted(cdf, 0.95)])
    row["w1_mm"] = float(1000 * spacing * np.abs(cdfs[0][:-1] - cdfs[1][:-1]).sum())
    return row
