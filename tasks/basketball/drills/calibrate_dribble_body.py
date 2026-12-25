"""Measure the response to leg, trunk and free-arm motion during each dribble.

Calibration uses only a nominal command sequence, the static model and the
stroke timing. Finite differences include free pelvis, fingers, ground contacts
and the changes in ball velocity and spin.
"""

import json, time, argparse
from pathlib import Path
from hashlib import sha256
import numpy as np
import mujoco as mj
from mujoco.rollout import Rollout
from pose_control import project, basis
from calibrate_response import end_features, EPS, RATE

N = 22


def design(m, u, recipe, workers=4):
    start_time = time.monotonic()
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    mj.mj_forward(m, d)
    tick = 0
    copies = [mj.MjData(m) for _ in range(workers)]
    limits = m.actuator_ctrlrange[:N].T
    assert (
        m.nu == 71 and m.nq == 157 and m.nv == 155 and m.opt.timestep == 0.00025 and u.shape == (4450, 71)
    )
    with Rollout(nthread=workers) as pool:
        for r in recipe["strokes"]:
            a, b, e = r["start"], r["end"], r["forecast_end"]
            while tick < a:
                d.ctrl[:] = u[tick]
                mj.mj_step(m, d, nstep=8)
                mj.mj_forward(m, d)
                tick += 1
            knots = [a + 22, a + 48, a + 71]
            spline = basis(a, b, knots)
            p = EPS * np.eye(N * len(knots))
            probes = np.concatenate([p[:1] * 0, p, -p])
            start = np.r_[d.time, d.qpos, d.qvel]
            result = []
            span = workers * 2
            for i in range(0, len(probes), span):
                part = probes[i : i + span]
                n = len(part)
                delta = spline @ part.reshape(n, -1, N)
                ref = u[a:b, :N]
                plan = np.tile(u[a:e], (n, 1, 1))
                plan[:, : b - a, :N] = project(ref, delta, *limits, RATE * 0.002)
                y, _ = pool.rollout(
                    m,
                    copies,
                    np.broadcast_to(start, (n, len(start))),
                    np.repeat(plan, 8, 1),
                    initial_warmstart=d.qacc_warmstart.copy(),
                    chunk_size=1,
                )
                assert np.allclose(y[:, -1, 0], e * 0.002, rtol=0.0, atol=1.0e-9)
                result.append(end_features(y[:, -1]))
            raw = np.concatenate(result)
            assert abs(raw[0] - r["goal"]).max() < 1e-8, abs(raw[0] - r["goal"]).max()
            high, low = np.split(raw[1:], 2)
            matrix = ((high - low) / (2 * EPS)).T
            assert matrix.shape == (80, 3 * N) and np.isfinite(matrix).all()
            print(
                a, b, round(time.monotonic() - start_time, 2), round(np.linalg.norm(matrix), 4), flush=True
            )
            yield dict(start=a, knots=knots, pulse=matrix.tolist())


def main(a):
    f = a.nominal / "scene.xml"
    r = json.loads(a.configuration.read_text())
    assert sha256(f.read_bytes()).hexdigest() == r["model_sha256"]
    u = np.load(a.nominal / "actions.npz")["targets_rad"]
    assert sha256(u.astype("<f8").tobytes()).hexdigest() == r["commands_sha256"]
    data = dict(
        command=r["commands_sha256"],
        scene=r["model_sha256"],
        eps=EPS,
        axes=N,
        strokes=list(design(mj.MjModel.from_xml_path(str(f)), u, r, a.workers)),
    )
    if a.output:
        with a.output.open("x") as out:
            json.dump(data, out, allow_nan=False, separators=(",", ":"))
    else:
        assert data == json.loads(a.compare.read_text())
        print("All nine 80 x 66 matrices match.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("nominal", type=Path)
    p.add_argument("configuration", type=Path)
    p.add_argument("--workers", type=int, default=5, choices=range(1, 17))
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--output", type=Path)
    g.add_argument("--compare", type=Path)
    main(p.parse_args())
