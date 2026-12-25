"""Velocity and centred section-normal curl on an x-z particle section."""

import numpy as np
from scipy.ndimage import gaussian_filter


def section_curl(cell_xz, velocity_xz, shape, cell_m, *, min_count, sigma_cells):
    """Average occupied cells, then differentiate only across two valid neighbours per axis.

    The y component is du_x/dz - du_z/dx. Occupancy of the central
    cell is returned separately from the finite-difference stencil.
    """
    ij = np.asarray(cell_xz)
    v = np.asarray(velocity_xz, dtype=float)
    if (
        len(shape) != 2
        or any(type(n) is not int or n < 3 for n in shape)
        or not np.isfinite([cell_m, sigma_cells]).all()
        or cell_m <= 0
        or sigma_cells < 0
        or type(min_count) is not int
        or min_count < 1
        or ij.ndim != 2
        or ij.shape[1] != 2
        or not np.issubdtype(ij.dtype, np.integer)
        or v.shape != ij.shape
        or not np.isfinite(v).all()
        or (ij < 0).any()
        or (ij >= shape).any()
    ):
        raise ValueError(
            "Invalid section grid, particle velocity, smoothing or occupancy threshold"
        )
    index = tuple(ij.T)
    count = np.zeros(shape, dtype=np.int64)
    total = np.zeros((*shape, 2))
    np.add.at(count, index, 1)
    np.add.at(total, index, v)
    wet = count >= min_count
    total[wet] /= count[wet, None]
    total[~wet] = 0.0
    smoothed = gaussian_filter(total, (sigma_cells, sigma_cells, 0))
    weight = gaussian_filter(wet.astype(float), sigma_cells)
    smoothed[wet] /= weight[wet, None]
    smoothed[~wet] = np.nan
    curl = np.full(shape, np.nan)
    u, w = smoothed[..., 0], smoothed[..., 1]
    curl[1:-1, 1:-1] = ((u[1:-1, 2:] - u[1:-1, :-2]) - (w[2:, 1:-1] - w[:-2, 1:-1])) / (
        2 * cell_m
    )
    return count, smoothed, curl
