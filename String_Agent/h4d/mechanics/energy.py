"""Boundary-aware energy accounting from actual, synchronized energy/power terms."""
import numpy as np
from .common import array


def energy_balance(time_s, stored_energy_J, external_power_W, internal_dissipation_W,
                   boundary, completeness, definitions):
    t = array(time_s)
    if t.ndim != 1 or len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError("At least two strictly increasing timestamps required")
    if not boundary or not definitions or completeness not in {"declared_complete", "partial"}:
        raise ValueError("State system boundary, term definitions, and completeness")
    collections = [stored_energy_J, external_power_W, internal_dissipation_W]
    keys = [name for group in collections for name in group]
    if len(set(keys)) != len(keys):
        raise ValueError("Same term appears more than once; avoid work/dissipation double counting")
    if not stored_energy_J or not set(keys) <= set(definitions):
        raise ValueError("Stored energy and a physical definition for every term required")
    values = [{key: array(value, t.shape, key) for key, value in group.items()} for group in collections]
    if any(np.any(v < 0) for v in values[2].values()):
        raise ValueError("Internal dissipation uses a nonnegative loss convention")
    changes = {key: float(value[-1] - value[0]) for key, value in values[0].items()}
    integrate = np.trapezoid if hasattr(np, "trapezoid") else np.trapz
    works = {key: float(integrate(value, t)) for key, value in values[1].items()}
    losses = {key: float(integrate(value, t)) for key, value in values[2].items()}
    residual = sum(changes.values()) - sum(works.values()) + sum(losses.values())
    return {"status": "computed", "query": "energy_balance", "nature": "supplied_model_energy_accounting",
            "boundary": boundary, "time_window_s": [float(t[0]), float(t[-1])], "definitions": definitions,
            "energy_changes_J": changes, "external_work_J": works, "internal_dissipation_J": losses,
            "unexplained_balance_J": residual, "completeness": completeness,
            "residual_interpretation": ("Candidate numerical/quadrature residual, conditional on complete accounting"
                                        if completeness == "declared_complete" else
                                        "Includes unmeasured physical terms; cannot be called numerical error"),
            "quadrature": "Trapezoidal on supplied simultaneous samples; sampling convergence not established"}
