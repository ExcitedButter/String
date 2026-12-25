"""Local particle deformation estimated from a fixed reference neighbour list."""

import numpy as np


def bond_strain(reference_m, current_m, *, break_ratio, min_bonds, ridge_m2):
    """Fit dx = F dX on surviving bonds and return kinematics and separation.

    The fit uses a diagonal regularizer in square metres. The separation
    fraction is instantaneous and the caller chooses how to accumulate it.
    Values describe the chosen neighbourhood, without a constitutive law.
    """
    x, y = (np.asarray(a, dtype=float) for a in (reference_m, current_m))
    if (
        x.ndim != 3
        or x.shape != y.shape
        or x.shape[-1] != 3
        or not len(x)
        or not np.isfinite(x).all()
        or not np.isfinite(y).all()
        or type(min_bonds) is not int
        or not 3 <= min_bonds <= x.shape[1]
        or not np.isfinite([break_ratio, ridge_m2]).all()
        or break_ratio <= 1
        or ridge_m2 <= 0
    ):
        raise ValueError(
            "Expected finite N x K x 3 offsets, a stretch cutoff and a positive ridge"
        )
    length = np.linalg.norm(x, axis=-1)
    if np.any(length <= 0):
        raise ValueError("Coincident reference neighbours")
    intact = np.linalg.norm(y, axis=-1) / length < break_ratio
    kept = intact.sum(axis=1)
    valid = kept >= min_bonds
    weighted = x[valid] * intact[valid, :, None]
    gram = weighted.transpose(0, 2, 1) @ x[valid] + ridge_m2 * np.eye(3)
    cross = weighted.transpose(0, 2, 1) @ y[valid]
    ft = np.linalg.solve(gram, cross)
    stretches = np.full((len(x), 3), np.nan)
    jacobian = np.full(len(x), np.nan)
    stretches[valid] = np.linalg.svd(ft, compute_uv=False)
    jacobian[valid] = np.linalg.det(ft)
    if (
        not np.isfinite(stretches[valid]).all()
        or not np.isfinite(jacobian[valid]).all()
    ):
        raise ValueError("Nonfinite estimate with enough bonds")
    return {
        "min_stretch": stretches[:, -1],
        "max_stretch": stretches[:, 0],
        "jacobian": jacobian,
        "fraction_separated": 1 - kept / x.shape[1],
        "valid": valid,
    }
