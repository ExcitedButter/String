"""Measure volume fraction and projected particle distributions without rasterization."""
import numpy as np
from scipy.ndimage import gaussian_filter


def projected_distance(reference, candidate):
    """RMS 1D transport over eight image directions, scaled to a planar translation.

    Compare equal-weight point distributions with no shared identity. Both
    clouds have total weight one even when the particle counts differ.
    """
    a, b = (np.asarray(p, dtype=float) for p in (reference, candidate))
    for points in (a, b):
        if (points.ndim != 2 or points.shape[1] != 2 or not len(points)
                or not np.isfinite(points).all()):
            raise ValueError("Expected a nonempty finite set of projected points")
    theta = np.arange(8) * (np.pi / 8)
    directions = np.stack([np.cos(theta), np.sin(theta)], axis=1)
    x, y = (np.sort(directions @ p.T, axis=1) for p in (a, b))
    n, m = len(a), len(b)
    if n == m:
        ms = np.mean((x - y)**2)
    else:
        # Integrate squared differences of the empirical quantiles exactly.
        # Express all cumulative masses as integers in units of 1/(n*m).
        knots = np.union1d(np.arange(n+1, dtype=np.int64)*m, np.arange(m+1, dtype=np.int64)*n)
        error = x[:, knots[:-1] // m] - y[:, knots[:-1] // n]
        ms = np.mean((error**2) @ (np.diff(knots) / (n*m)))
    # Averaging a translation over these directions halves its squared length.
    return float(np.sqrt(2 * ms))


def volume_fraction(points, bounds, cell, volume, sigma, padding=12):
    """Return the in-bounds mask and the smoothed volume fraction, in particle order."""
    x = np.asarray(points, dtype=float)
    box = np.asarray(bounds, dtype=float)
    if (x.ndim != 2 or x.shape[1] != 3 or not np.isfinite(x).all() or box.shape != (2, 3)
            or not np.isfinite(box).all() or not np.isfinite([cell, volume, sigma]).all()
            or min(cell, volume, sigma) <= 0 or type(padding) is not int or padding < round(4*sigma)):
        raise ValueError("Expected finite particle positions and a padded positive volume grid")
    lo, hi = box
    low, high = lo + padding*cell, hi - padding*cell
    if not np.all(low < high):
        raise ValueError("Grid padding leaves no usable interior")
    inbox = np.all((x > low) & (x < high), axis=1)
    fraction = np.zeros(len(x), dtype="<f4")
    if not inbox.any():
        return inbox, fraction
    keep = x[inbox]
    start = np.floor((keep.min(axis=0) - lo) / cell).astype(int) - padding
    stop = np.ceil((keep.max(axis=0) - lo) / cell).astype(int) + padding
    shape = tuple(stop - start)
    origin = lo + start*cell
    ijk = np.floor((keep - origin)/cell).astype(int).T
    grid = np.zeros(shape, dtype="<f4")
    np.add.at(grid, tuple(ijk), 1)
    grid *= volume / cell**3
    gaussian_filter(grid, sigma, mode="constant", output=grid)
    fraction[inbox] = grid[tuple(ijk)]
    return inbox, fraction
