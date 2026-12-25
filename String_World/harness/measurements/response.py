"""Directional finite-response experiments using a caller's isolated replay.

A replay must start from the same COMPLETE checkpoint every time, including its
controller/RNG/plugin state. The native adapter enforces a narrower supported
scope. A generic callback is a contract, not automatic isolation certification.
"""
import numpy as np
from .common import array
from harness.io import digest


def directional_response(replay, epsilon, intervention_unit, output_unit, identity,
                         relative_tolerance=0.02, absolute_tolerance=1e-9):
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0 or not identity or not intervention_unit or not output_unit:
        raise ValueError("Positive perturbation scale, units and checkpoint/model identity required")
    if not np.isfinite([relative_tolerance, absolute_tolerance]).all() or min(relative_tolerance, absolute_tolerance) < 0:
        raise ValueError("Invalid derivative comparison tolerances")
    records = []
    for amount in (0, epsilon, -epsilon, epsilon/2, -epsilon/2):
        record = replay(amount)
        if not {"output", "contact_signature", "checkpoint_identity"} <= set(record):
            raise ValueError("Replay must expose outputs, per-step contact signatures and checkpoint identity")
        if record["checkpoint_identity"] != identity:
            raise ValueError("Perturbation did not start from the declared checkpoint")
        output = array(record["output"])
        if output.ndim != 1:
            raise ValueError("Replay output must be a one-dimensional vector with declared units")
        records.append((amount, record, output))
    shapes = {item[2].shape for item in records}
    if len(shapes) != 1:
        raise ValueError("Perturbed outputs have different material identities/shapes")
    baseline, plus, minus, halfplus, halfminus = [item[2] for item in records]
    coarse = (plus-minus) / (2*epsilon)
    fine = (halfplus-halfminus) / epsilon
    error = float(np.linalg.norm(fine-coarse))
    scale = float(np.linalg.norm(fine))
    converged = error <= absolute_tolerance + relative_tolerance*scale
    signatures = [digest(item[1]["contact_signature"]) for item in records]
    changed = len(set(signatures)) > 1
    return {"status": "computed", "query": "directional_response", "nature": "new_perturbed_rollouts",
            "checkpoint_identity": identity, "epsilon": epsilon, "intervention_unit": intervention_unit,
            "output_unit": output_unit, "derivative_unit": output_unit + "/(" + intervention_unit + ")",
            "baseline": baseline.tolist(), "central_difference_coarse": coarse.tolist(),
            "central_difference_fine": fine.tolist(), "difference_norm": error,
            "tolerances": {"relative": relative_tolerance, "absolute": absolute_tolerance},
            "scale_check_passed": bool(converged), "contact_signature_changed": changed,
            "usable_local_estimate": bool(converged and not changed),
            "samples": [{"amount": a, "output": r["output"], "contact_signature": r["contact_signature"],
                         "provenance": r.get("provenance")} for a, r, _ in records],
            "limitation": "Fixed-horizon directional dynamics response, not static compliance. Equal pair signatures do not prove unchanged stick/slip branch."}
