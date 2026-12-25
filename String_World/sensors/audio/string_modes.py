"""Exact time solution for a released, simply supported, discrete stiff string.

Displacement is in metres and time in seconds. Both ends are stationary.
The bending stencil is the square of the interior Dirichlet difference
operator. This model is linear and decoupled from fingers and soundboards.
"""
import numpy as np


def displacement(problem, times):
    """Evaluate all nodes at the given times after a triangular pluck from rest."""
    n = problem["nodes"]
    j = problem["pluck_node"]
    if not 1 <= j < n - 1:
        raise ValueError("The pluck must be on an interior node")
    t = np.asarray(times, dtype=float)
    if t.ndim != 1 or not np.isfinite(t).all() or np.any(t < 0):
        raise ValueError("Expected finite non-negative sample times")
    for key in ("dx_m", "tension_N", "mu_kg_per_m", "EI_Nm2", "sigma0", "sigma1", "amplitude_m"):
        if not np.isfinite(problem[key]) or problem[key] < 0:
            raise ValueError("Invalid string parameter " + key)
    if min(problem["dx_m"], problem["mu_kg_per_m"], problem["tension_N"]) == 0:
        raise ValueError("Spacing, mass density and tension must be positive")
    k = np.arange(1, n - 1)
    basis = np.sqrt(2.0 / (n - 1)) * np.sin(np.pi * np.outer(k, k) / (n - 1))
    d = (2.0 * np.sin(np.pi * k / (2 * (n - 1))) / problem["dx_m"]) ** 2
    alpha = problem["sigma0"] + problem["sigma1"] * d
    stiffness = d * (problem["tension_N"] + problem["EI_Nm2"] * d) / problem["mu_kg_per_m"]
    if np.any(stiffness <= alpha ** 2):
        raise ValueError("This reference requires underdamped modes")
    omega = np.sqrt(stiffness - alpha ** 2)
    initial = problem["amplitude_m"] * np.minimum(k / j, (n - 1 - k) / (n - 1 - j))
    phase = t[:, None] * omega
    factors = np.exp(-t[:, None] * alpha) * (np.cos(phase) + alpha / omega * np.sin(phase))
    positions = (factors * (basis.T @ initial)) @ basis.T
    return np.pad(positions, ((0, 0), (1, 1)))
