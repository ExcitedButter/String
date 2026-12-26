"""Finite-horizon whole-body feedback after landing with sensing and actuation latency.

Offline training derives the local response of free pelvis, leg and waist
coordinates to disturbance, the previous command offset, and the next offset.
Only the computed gains and nominal observation values are used online.
"""

from pathlib import Path
from hashlib import sha256
import time, argparse
import drive_response as base
import drive_recovery
from harness.io import read_json
from contact_choice import cushion, FIRST, STOP
from pose_control import project
from soft_shot import require
import numpy as np
import mujoco as mj
from mujoco.rollout import Rollout
from scipy.spatial.transform import Rotation

NQ = 22
NV = 21
NU = 15
NY = 42
NX = 57


def interpolation(length, fade=7):
    t = np.clip((np.arange(length) + 1.0) / fade, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def observe(m, state):
    return np.concatenate([state[..., 1 : 1 + NQ], state[..., 1 + m.nq : 1 + m.nq + NV]], axis=-1)


def deviation(y, y0):
    y = np.atleast_2d(y)
    d = y - y0
    q = Rotation.from_quat(y[:, [4, 5, 6, 3]])
    ref = Rotation.from_quat(y0[[4, 5, 6, 3]])
    return np.c_[d[:, :3], (ref.inv() * q).as_rotvec(), d[:, 7:]]


def delta_samples(m, x, step):
    n = len(step)
    dx = np.diag(step)
    perturb = np.r_[np.zeros((1, n)), dx, -dx]
    state = np.tile(x, (len(perturb), 1))
    v = np.zeros(m.nv)
    for i, s in enumerate(perturb):
        v[:NV] = s[:NV]
        mj.mj_integratePos(m, state[i, 1 : 1 + m.nq], v, 1.0)
        state[i, 1 + m.nq : 1 + m.nq + NV] += s[NV:NY]
    return state, perturb[:, NY:NX], perturb[:, NX:]


def options(p):
    first = p.get("first", 3510)
    length = p.get("period", 15)
    last = p.get("stop", 4410)
    lag = p.get("lag", 5)
    fade = p.get("fade", 7)
    assert (
        last <= 4450
        and first > 3354
        and length > lag
        and 0 < fade <= length - lag
        and (last - first) % length == 0
    )
    return first, length, last, lag, fade


def learn(m, u, p):
    wall = time.monotonic()
    first, length, last, lag, fade = options(p)
    require((m.nq, m.nv, m.nu) == (157, 155, 71), "Expected G1 and both W02 hands")
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    mj.mj_forward(m, d)
    # All references come from the nominal plan. No disturbed episode is read.
    history = []
    warm = []
    times = set(range(first - lag, last - lag + 1, length))
    for tick in range(last - lag + 1):
        if tick in times:
            history.append(np.r_[d.time, d.qpos, d.qvel])
            warm.append(d.qacc_warmstart.copy())
        d.ctrl[:] = u[tick]
        mj.mj_step(m, d, nstep=8)
        mj.mj_forward(m, d)
    hist = np.stack(history)
    ref = observe(m, hist)
    print("nominal", len(ref), round(time.monotonic() - wall, 1), flush=True)
    workers = p.get("workers", 5)
    copies = [mj.MjData(m) for _ in range(workers)]
    step = (
        p.get("scale", 1.0)
        * np.r_[
            np.full(3, 0.000015),
            np.full(3, 0.000035),
            np.full(15, 0.00007),
            np.full(3, 0.001),
            np.full(3, 0.001),
            np.full(15, 0.002),
            np.full(2 * NU, 0.00008),
        ]
    )
    a = np.r_[np.zeros(lag), interpolation(length - lag, fade)][None, :, None]
    matrices = []
    residuals = []
    with Rollout(nthread=workers) as pool:
        for j, at in enumerate(range(first, last, length)):
            initial, prev, cur = delta_samples(m, hist[j], step)
            commands = np.tile(u[at - lag : at - lag + length], (len(initial), 1, 1))
            commands[:, :, :NU] += (1.0 - a) * prev[:, None, :] + a * cur[:, None, :]
            y, _ = pool.rollout(
                m, copies, initial, np.repeat(commands, 8, 1), initial_warmstart=warm[j], chunk_size=1
            )
            assert np.allclose(y[:, -1, 0], 0.002 * (at + length - lag), rtol=0, atol=1.0e-8)
            diff = deviation(observe(m, y[:, -1]), ref[j + 1])
            plus, minus = np.split(diff[1:], 2)
            L = (plus - minus).T / (2 * step)
            latent = np.c_[np.zeros((NU, NX)), np.eye(NU)]
            A = np.vstack((L, latent))
            assert A.shape == (NX, NX + NU) and np.isfinite(A).all()
            matrices.append(A)
            residuals.append(0.5 * (plus + minus) - diff[0])
            if j % 5 == 0:
                print(
                    j,
                    "clock",
                    at * 0.002,
                    "zero",
                    abs(diff[0]).max(),
                    "curve",
                    abs(residuals[-1]).max(),
                    "elapsed",
                    round(time.monotonic() - wall, 2),
                    flush=True,
                )
    print("done", round(time.monotonic() - wall, 1), flush=True)
    return dict(reference=ref, linear=np.asarray(matrices), qctrlrange=m.actuator_ctrlrange[:NU])


def compute(model, cfg):
    A = model["linear"]
    H = np.eye(NX)
    for sl, k, value in [
        (slice(0, 2), "xy", 0.018),
        (2, "z", 0.012),
        (slice(3, 5), "lean", 0.023),
        (5, "yaw", 0.11),
        (slice(6, 18), "leg", 0.045),
        (slice(18, 21), "spine", 0.065),
        (slice(21, 24), "speed", 0.135),
        (slice(24, 27), "spin", 0.85),
        (slice(27, 42), "rates", 2.1),
        (slice(42, 57), "previous", 0.028),
    ]:
        H[sl] /= cfg.get(k, value)
    Q = H.T @ H
    U = np.diag(
        np.array(cfg.get("ctrl", [0.023, 0.026, 0.018, 0.022, 0.017, 0.016] * 2 + [0.01, 0.016, 0.016]))
        ** -1
    ) / cfg.get("strength", 1.0)
    R = U.T @ U
    D = np.eye(NU) / cfg.get("delta", 0.009)
    delta = D.T @ D
    cost = Q * cfg.get("terminal", 8.0)
    cost[42:, 42:] += R * cfg.get("last_cost", 25.0)
    gains = []
    for j in reversed(range(len(A))):
        M, N = A[j, :, :NX], A[j, :, NX:]
        Z = Q + M.T @ cost @ M
        Z[42:, 42:] += delta
        V = R + delta + N.T @ cost @ N
        B = N.T @ cost @ M
        B[:, 42:] -= delta
        gain = -np.linalg.solve(V, B)
        update = Z + B.T @ gain
        cost = (update + update.T) * 0.5 * cfg.get("discount", 1.0)
        gains.append(gain)
    return np.array(gains[::-1])


HERE = Path(__file__).resolve().parent
# Exact benchmark trajectory, generated by the unperturbed drive command.
STATE_SHA = "5132b46f8af09e6b108dc6f6626b344c238287253f60242c96f00bbbc3b2e577"


def reference(trial, cfg):
    """Plan from a newly reproduced *nominal* drive, before any perturbation.

    These samples serve as an arm reference for the inverse dynamics calculation.
    No stored body state is copied into a task. The plan used for linearization
    retains the original nominal arm sequence and uses only new lower targets.
    """
    desc = read_json(base.RESPONSE)
    for file, expected in (
        ("scene.xml", desc["model_sha256"]),
        ("targets.bin", desc["commands_sha256"]),
        ("states.bin", STATE_SHA),
    ):
        require(sha256((trial / file).read_bytes()).hexdigest() == expected, "Unexpected baseline " + file)
    m = mj.MjModel.from_xml_path(str(trial / "scene.xml"))
    x = np.memmap(trial / "states.bin", dtype="<f8", mode="r", shape=(4451, 384))
    u = np.fromfile(trial / "targets.bin", dtype="<f8").reshape(4450, 71)
    preview = drive_recovery.build(m, x, cfg["reference_design"])["u"]
    u[FIRST:STOP, :NU] = project(
        u[FIRST:STOP, :NU], cushion(cfg["support_pulses"]), *m.actuator_ctrlrange[:NU].T, 0.01978
    )
    j = drive_recovery.POLICY_START
    pre = u[j:, :NU]
    first, last = cfg["support_design"]
    phase = np.clip((np.arange(j, len(u)) - first) / (last - first), 0.0, 1.0)
    weight = phase * phase * (3.0 - 2.0 * phase)
    cmd = np.clip(pre + weight[:, None] * (preview - pre), *m.actuator_ctrlrange[:NU].T)
    for i in range(1, len(cmd)):
        cmd[i] = np.clip(cmd[i], cmd[i - 1] - 0.01980, cmd[i - 1] + 0.01980)
    u[j:, :NU] = cmd
    return m, u


def compare(trial, workers, reference_only):
    cfg = read_json(HERE / "drive_control.json")
    tables = {
        k: np.asarray(value, dtype=float) for k, value in read_json(HERE / "stance_gains.json").items()
    }
    model, u = reference(trial, cfg)
    require(np.array_equal(tables["recovery"], u[STOP:, :NU]), "Recovery reference mismatch")
    require(
        sha256(u.astype("<f8").tobytes()).hexdigest() == cfg["training"]["nominal_target_sha256"],
        "Unexpected calibration plan",
    )
    print("All 940 post-impact leg and waist commands match exactly.", flush=True)
    if reference_only:
        return
    p = dict(cfg["timing"], workers=workers, scale=cfg["training"]["scale"])
    arrays = learn(model, u, p)
    ref = arrays["reference"]
    gains = compute(arrays, cfg["stabilizer"])
    for key, v in (("reference", ref), ("limits", arrays["qctrlrange"]), ("gains", gains)):
        error = float(abs(v - tables[key]).max())
        print(key, v.shape, "maximum absolute error", error, flush=True)
        require(np.array_equal(v, tables[key]), "Calibration mismatch for " + key)
    print("All nominal reference packets and 60 delayed feedback matrices match exactly.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path, help="Verified unperturbed drive/trial")
    parser.add_argument("--workers", type=int, default=4, choices=range(1, 17))
    parser.add_argument("--reference-only", action="store_true")
    args = parser.parse_args()
    compare(args.trial, args.workers, args.reference_only)
