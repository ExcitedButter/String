"""Actual CPU MuJoCo fixture; never presented as a reconstructed research object."""
import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "String_Agent"), str(ROOT)]
import numpy as np
import mujoco
from harness.io import atomic_json, file_record
from String_World.harness.adapters.mujoco_observer import capture_after_euler_step, integration_state, isolated_body_response
from String_World.harness.measurements.loads import contact_distribution


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=os.environ.get("H4D_RUN_DIR"))
    args = parser.parse_args()
    if not args.out:
        parser.error("--out or H4D_RUN_DIR required")
    root = Path(args.out)
    root.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).with_name("native_box.xml")
    identity = {"model": file_record(source)["sha256"], "backend": mujoco.__version__}
    m = mujoco.MjModel.from_xml_path(str(source))
    a, b = mujoco.MjData(m), mujoco.MjData(m)
    roles = {"geom:0": {"entity": "floor"}, "geom:1": {"entity": "object", "material_region": "whole_box"}}
    parity = True
    for step in range(350):
        time, velocity = float(b.time), b.qvel.copy()
        mujoco.mj_step(m, a)
        mujoco.mj_step(m, b)
        snapshot = capture_after_euler_step(m, b, step_started_at_s=time, model_identity=identity,
                                           roles=roles, velocity_before_step=velocity)
        parity = parity and bool(np.array_equal(integration_state(m, a), integration_state(m, b)))
        if step % 50 == 0:
            atomic_json(root / "progress.json", {"step": step+1, "sim_time_s": float(b.time)})
    loads = contact_distribution(snapshot, "object")
    response = isolated_body_response(m, b, body_id=1, point_local_m=[0, 0, 0],
                                      generalized_force_direction=[0, 0, 1, 0, 0, 0],
                                      epsilon=.01, steps=10, model_identity=identity)
    balance_error = float(np.linalg.norm(np.asarray(loads["resultant_force_query_N"]) - [0, 0, 9.81]))
    result = {"status": "PASS" if parity and balance_error < 1e-5 and response["usable_local_estimate"] else "FAIL",
              "nature": "native_analytic_fixture_only", "identity": identity, "samples": 350,
              "observer_integration_state_bit_exact": parity, "contact_force_balance_error_N": balance_error,
              "force_balance_tolerance_N": 1e-5, "dynamic_vertical_response_m_per_N": response["central_difference_fine"][2],
              "live_response_state_unchanged": response["live_state_unchanged"],
              "pressure_status": loads["pressure"]["status"],
              "limitations": ["Not a towel/rope/shoelace reconstruction", "No custom controllers/plugins", "No real pressure area"]}
    for name, value in (("snapshot", snapshot), ("loads", loads), ("response", response), ("result", result)):
        atomic_json(root / (name + ".json"), value)
    atomic_json(root / "progress.json", {"step": 350, "sim_time_s": float(b.time), "result": result["status"]})
    print(result)
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
