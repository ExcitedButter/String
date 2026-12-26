"""Rebuild the nine local pulse-response matrices from a nominal O01.drive.

Only nominal scene.xml, actions.npz and the window schedule are used by fit().
No recorded state, trial outcome, goal vector or stored derivative is an input.
Use one BLAS thread to reproduce the reference on the same MuJoCo build.
"""

import argparse
import json
import time
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from mujoco.rollout import Rollout
from pose_control import basis, project

ARM = slice(43, 50)
EPS = 1.2e-5
RATE = 9.66
CONFIG = Path(__file__).resolve().with_name("drive_response.json")


def end_features(state):
    """Free ball XYZ, velocity, world spin and selected body positions and rates."""
    q, v = state[..., 1:158], state[..., 158:]
    u, omega = q[..., -3:], v[..., -3:]
    t = 2.0 * np.cross(u, omega)
    spin = omega + q[..., -4:-3] * t + np.cross(u, t)
    return np.concatenate(
        (q[..., -7:-4], v[..., -6:-3], spin, q[..., :29], q[..., 50:57], v[..., :28], v[..., 49:56]),
        axis=-1,
    )


def fit(model, targets, schedule, workers):
    if not (
        1 <= workers <= 64
        and (model.nq, model.nv, model.nu, model.na, model.opt.timestep) == (157, 155, 71, 0, 0.00025)
        and targets.shape == (4450, 71)
    ):
        raise ValueError("Expected O01.drive and between one and 64 workers")
    copies = [mj.MjData(model) for _ in range(workers)]
    d = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, d, 0)
    mj.mj_forward(model, d)
    tick = 0
    limits = model.actuator_ctrlrange[ARM].T
    with Rollout(nthread=workers) as pool:
        for r in schedule:
            a, b, e = r["start"], r["end"], r["forecast_end"]
            if not 0 <= tick < a < b < e <= len(targets) or not np.array_equal(r["bounds"], limits):
                raise ValueError("Window order or arm limits changed")
            for cmd in targets[tick:a]:
                d.ctrl[:] = cmd
                mj.mj_step(model, d, nstep=8)
                mj.mj_forward(model, d)
            tick = a
            curve = basis(a, b, r["knots"])
            state = np.r_[d.time, d.qpos, d.qvel]
            template = targets[a:e]
            cols = curve.shape[1] * 7
            dx = EPS * np.eye(cols)
            probes = np.concatenate((np.zeros((1, cols)), dx, -dx))
            results = []
            for offset in range(0, len(probes), workers * 2):
                pulses = probes[offset : offset + workers * 2]
                n = len(pulses)
                plan = np.tile(template, (n, 1, 1))
                delta = curve @ pulses.reshape(n, -1, 7)
                plan[:, : b - a, ARM] = project(template[: b - a, ARM], delta, *limits, RATE * 0.002)
                paths, _ = pool.rollout(
                    model,
                    copies,
                    np.broadcast_to(state, (n, state.size)),
                    np.repeat(plan, 8, 1),
                    initial_warmstart=d.qacc_warmstart.copy(),
                    chunk_size=1,
                )
                if not np.allclose(paths[:, -1, 0], e * 0.002, atol=1e-9, rtol=0):
                    raise ArithmeticError("Premature forecast termination")
                results.append(end_features(paths[:, -1]))
            data = np.concatenate(results)
            positive, negative = np.split(data[1:], 2)
            pulse = ((positive - negative) / (2 * EPS)).T
            if not np.isfinite(data).all() or pulse.shape != (80, cols):
                raise ArithmeticError("Invalid forecast")
            yield dict(r, goal=data[0].tolist(), pulse=pulse.tolist())


def calibrate(nominal, workers, output):
    cfg = json.loads(CONFIG.read_text())
    expected = cfg.pop("strokes")
    schedule = [{k: v for k, v in row.items() if k not in ("pulse", "goal")} for row in expected]
    xml = nominal / "scene.xml"
    with np.load(nominal / "actions.npz", allow_pickle=False) as z:
        targets = z["targets_rad"]
        dt = z["dt_s"].item()
    if (
        dt != cfg["period_s"]
        or sha256(xml.read_bytes()).hexdigest() != cfg["model_sha256"]
        or sha256(targets.astype("<f8").tobytes()).hexdigest() != cfg["commands_sha256"]
    ):
        raise ValueError("Supply the nominal O01.drive folder before any perturbation")
    if output and output.exists():
        raise FileExistsError(output)
    start = time.monotonic()
    model = mj.MjModel.from_xml_path(str(xml))
    rows = []
    exact = True
    for row, ref in zip(fit(model, targets, schedule, workers), expected, strict=True):
        rows.append(row)
        errors = {k: float(abs(np.asarray(row[k]) - ref[k]).max()) for k in ("pulse", "goal")}
        print(
            f"tap {len(rows)} | maximum absolute errors {errors} | elapsed {time.monotonic() - start:.1f} s",
            flush=True,
        )
        exact &= row == ref
    cfg["strokes"] = rows
    if output:
        with output.open("x") as f:
            json.dump(cfg, f, allow_nan=False, separators=(",", ":"))
    if not exact or len(rows) != 9:
        raise ArithmeticError("Reference values differ. Check MuJoCo, SciPy and host arithmetic.")
    print("All nine nominal goals and pulse matrices match exactly.")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("nominal", type=Path, help="Folder with original actions.npz and scene.xml")
    cli.add_argument("--workers", type=int, default=4)
    cli.add_argument("--output", type=Path, help="Optional new JSON file outside the kit")
    args = cli.parse_args()
    calibrate(args.nominal, args.workers, args.output)
