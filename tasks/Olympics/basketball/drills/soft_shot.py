"""Compile and score a post-release landing variant of O01.shot.

First compile the scheduled G1 shot from the static model in a new subdirectory.
Feed those *new commands* through a sparse leg spline. The compiler has no
simulation traces as inputs. The score command only reads a completed trial.
"""

import argparse
import os
from pathlib import Path
from hashlib import sha256
import subprocess
import sys

for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.interpolate import CubicSpline
from pose_control import project

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
AGENT = ROOT / "String_Agent"
SHOT = ROOT / "tasks/Olympics/basketball/shot"
sys.path.insert(0, str(AGENT))
from harness.humanoid import bind_task, write_targets
from harness.humanoid.program import load_task
from harness.humanoid.job import verify_run
from harness.io import atomic_json, read_json

DT = 0.002
START, END = 605, 805
GRID = DT * np.arange(START, END)
KNOTS = np.array([1.271, 1.310, 1.340, 1.365, 1.388, 1.423, 1.475, 1.542])
CURVE = CubicSpline([GRID[0], *KNOTS, GRID[-1]], np.eye(len(KNOTS) + 2)[:, 1:-1], bc_type="clamped")(GRID)

LEG = np.array([0, 3, 4, 5, 1, 6, 9, 10, 11, 7])
LOW = np.array([-2.0, 0.011, -0.703, -0.216, -0.439] * 2)
HIGH = np.array([2.0, 2.40, 0.434, 0.216, 0.439] * 2)
W = 10
# Independent changes of crouch depth, knee angle, foot pitch, ankle eversion,
# hip abduction. Mirrored terms first, then the asymmetric part of each motion.
SCALE = np.array([0.077, 0.125, 0.105, 0.041, 0.025, 0.043, 0.059, 0.050, 0.027, 0.021])


def mixing():
    p = np.eye(W) * SCALE[:, None]
    a, b, c, d, e, r, s, t, u, v = p.T

    def side(sign):
        knee = b + sign * s
        return [a + sign * r - 0.50 * knee, knee, c + sign * t - 0.43 * knee, sign * d + u, sign * e + v]

    return np.column_stack([*side(1), *side(-1)])


MIX = mixing()


def controls(base, params, sigma):
    p = np.asarray(params, float).reshape(-1, len(KNOTS), W)
    delta = CURVE @ (p @ MIX)
    if sigma:
        envelope = np.sin(np.clip((GRID - GRID[0]) / 0.063, 0, 1) * np.pi / 2) ** 2
        envelope *= np.sin(np.clip((GRID[-1] - GRID) / 0.063, 0, 1) * np.pi / 2) ** 2
        delta += (gaussian_filter1d(base, sigma, axis=0) - base) * envelope[:, None]
    out = project(base, delta, LOW, HIGH, 0.01972)
    # Conservative convex joint-rate projection in coupled ankle coordinates.
    # Separate verification computes nonlinear linkage and inertia at 4 kHz.
    for j in [2, 7]:
        T = np.array([[1.70, 1.70], [1.045, -1.045]])
        original = base[:, j : j + 2] @ T
        desired = out[:, :, j : j + 2] @ T
        ramp = np.arange(len(original))[:, None] * 0.01963
        L = np.maximum(original[0] - ramp, original[-1] - ramp[-1] + ramp)
        H = np.minimum(original[0] + ramp, original[-1] + ramp[-1] - ramp)
        desired = np.clip(desired, L, H)

        def smooth(z):
            lo = np.minimum.accumulate(z - ramp, axis=1) + ramp
            hi = np.minimum.accumulate((z + ramp)[:, ::-1], axis=1)[:, ::-1] - ramp
            return np.minimum(lo, hi)

        out[:, :, j : j + 2] = 0.5 * (smooth(desired) - smooth(-desired)) @ np.linalg.inv(T)
    return out.astype("<f4").astype(float)


def require(ok, issue):
    if not ok:
        raise ValueError(issue)


def digest(a):
    return sha256(np.ascontiguousarray(a, dtype="<f8").tobytes()).hexdigest()


def generate(u, joints, config):
    require(u.shape == (1680, 71) and np.array_equal(u, u.astype("<f4")), "Expected the scheduled shot")
    require(digest(u) == config["baseline_f64le_sha256"], "Unmatched scheduled controller")
    order = [
        side + "_" + name + "_joint"
        for side in ("left", "right")
        for name in ("hip_pitch", "knee", "ankle_pitch", "ankle_roll", "hip_roll")
    ]
    require([joints[j] for j in LEG] == order, "Incorrect joint names")
    params = np.array(config["p"], dtype=float)
    sigma = float(config["smoothing"])
    require(
        params.shape == (8, 10) and np.isfinite(params).all() and 0 < sigma <= 10, "Invalid landing recipe"
    )
    out = u.copy()
    out[START:END, LEG] = controls(u[START:END, LEG], params[None], sigma)[0]
    k, axes = np.nonzero(out != u)
    require(len(k) > 0 and k.min() > START and k.max() < END - 1, "Landing escaped the specified interval")
    require(set(axes) == set(LEG) and np.isfinite(out).all(), "Incorrect edited axes")
    return out, dict(
        changed=[joints[j] for j in sorted(set(axes))],
        samples=int(len(np.unique(k))),
        knots_s=KNOTS.tolist(),
        smoothing_samples=sigma,
        first_s=float(k.min() * DT),
        last_s=float(k.max() * DT),
        peak_change_deg=float(np.rad2deg(np.abs(out - u).max())),
    )


def build(model, folder):
    model = model.resolve(strict=True)
    folder = folder.resolve()
    require(not folder.is_relative_to(ROOT) and not folder.exists(), "Use a new external result folder")
    folder.mkdir(parents=True)
    ref = folder / "scheduled"
    subprocess.run(
        [sys.executable, "-B", str(SHOT / "build.py"), str(model), str(ref), "--delivery", "scheduled"],
        check=True,
    )
    _, records = load_task(ref / "task.json")
    cfg = HERE / "soft_shot.json"
    baseline = read_json(ref / "generation.json")
    with np.load(ref / "actions.npz", allow_pickle=False) as z:
        u = z["targets_rad"]
        names = z["joints"].tolist()
        require(
            z["dt_s"].item() == DT and digest(u) == baseline["delivered_f64le_sha256"],
            "Unexpected source timing or commands",
        )
    x, change = generate(u, names, read_json(cfg))
    note = dict(
        task="O01",
        motion="shot",
        variant="cushioned",
        controller="set_shot.synthesize and bounded leg spline after release",
        input_kind="newly compiled scheduled commands and 8 fitted leg knots",
        learned_policy=None,
        replay_input=False,
        low_level_feedback="joint angle and velocity",
        policy_feedback_ticks=[],
        axes=len(names),
        dt_s=DT,
        command_samples=len(x),
        duration_s=len(x) * DT,
        integration_dt_s=baseline["integration_dt_s"],
        stride=baseline["stride"],
        versions=baseline["versions"],
        transport=baseline["transport"],
        baseline_f64le_sha256=digest(u),
        delivered_f64le_sha256=digest(x),
        **change,
    )
    meta = folder / "generation.json"
    atomic_json(meta, note)
    scene = folder / "scene.xml"
    scene.write_bytes((ref / "scene.xml").read_bytes())
    dest = write_targets(folder / "actions.npz", names, x, DT)
    inputs = [Path(r["path"]) for r in records if r["role"] != "rig"]
    inputs.extend([ref / "task.json", Path(__file__), HERE / "pose_control.py", cfg, meta])
    request = bind_task(
        folder / "task.json",
        task_id="O01.shot",
        rig=AGENT / "harness/config/unitree_g1_w02.json",
        scene=scene,
        targets=dest,
        controller="G1 set shot with post-release leg compliance / bounded angle targets",
        sources=inputs,
    )
    load_task(request)
    print("Compiled", request, change)


def impact(N, time, begin=1.21, end=1.85):
    require(
        N.shape == (len(time), 2) and np.isfinite(N).all() and np.all(N >= 0.0), "Bad foot contact log"
    )
    require(np.allclose(np.diff(time), 0.00025, rtol=0.0, atol=1e-13), "Expected 4 kHz foot contact log")
    z = (time >= begin) & (time < end)
    f = N[z].sum(1)
    t = time[z]
    require(len(t) == round((end - begin) * 4000), "Incomplete landing")
    a = int(np.argmax(f > 80.0))
    require(a > 0, "Missing flight or landing")
    edges = np.diff(np.r_[False, f[a:] < 4.0, False].astype(int))
    gaps = np.flatnonzero(edges).reshape(-1, 2) + a
    c = np.r_[0.0, np.cumsum(f)]
    peaks = {}
    for k in [1, 16, 80, 200, 400]:
        r = (c[k:] - c[:-k]) / k
        j = int(r.argmax())
        peaks[str(k)] = dict(window_ms=k * 0.25, start_s=float(t[j]), peak_N=float(r[j]))
    return dict(
        contact80_s=float(t[a]),
        foot_max_N=N[z].max(0).tolist(),
        peak=peaks,
        near_zero_after_contact_ms=float(np.diff(gaps, axis=1).sum() * 0.25),
        intervals_s=[[round(float(t[i]), 6), round(float(t[i] + 0.00025 * (j - i)), 6)] for i, j in gaps],
        impulse_Ns=float(c[-1] * 0.00025),
        squared_kN_ms=float(((f / 1000.0) ** 2).sum() * 0.25),
    )


def report(folder):
    # Same evaluation for direct, scheduled and cushioned shots. Keep the
    # observed impact separate from the standard basket and numerics checks.
    folder = folder.resolve(strict=True)
    require(not folder.is_relative_to(ROOT), "Use external results")
    trial = folder / "trial"
    verified = verify_run(trial)
    require(verified["numerically_verified"], "Trial did not pass numerical checks")
    check = read_json(folder / "evidence/check.json")
    meta = read_json(folder / "generation.json")
    for name in ("scene.xml", "states.bin", "targets.bin"):
        require(
            sha256((trial / name).read_bytes()).hexdigest() == check["sources"][name]["sha256"],
            "Mismatched shot evidence",
        )
    require(
        sha256((trial / "targets.bin").read_bytes()).hexdigest() == meta["delivered_f64le_sha256"],
        "Wrong command digest",
    )
    with np.load(trial / "support.npz", allow_pickle=False) as z:
        impact_data = impact(z["normal_N"], z["time_s"])
    event = check["observed_outcome"]
    result = dict(
        landing=impact_data,
        observed_outcome=event,
        measurement_s=[1.21, 1.85],
        support_sha256=sha256((trial / "support.npz").read_bytes()).hexdigest(),
        command_sha256=meta["delivered_f64le_sha256"],
        role="simulation only",
    )
    if meta.get("variant") == "cushioned":
        with np.load(folder / "scheduled/actions.npz", allow_pickle=False) as z:
            expected, change = generate(
                z["targets_rad"], z["joints"].tolist(), read_json(HERE / "soft_shot.json")
            )
        require(
            digest(expected) == result["command_sha256"],
            "Leg spline did not reproduce the delivered targets",
        )
        require(event["release_s"] < change["first_s"] < impact_data["contact80_s"], "Wrong event order")
        result["change"] = change
    dest = folder / "evidence/landing.json"
    atomic_json(dest, result)
    print("Measured", dest, impact_data["peak"]["1"], impact_data["peak"]["80"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_subparsers(dest="mode", required=True)
    g = mode.add_parser("build")
    g.add_argument("model", type=Path)
    g.add_argument("out", type=Path)
    mode.add_parser("report").add_argument("out", type=Path)
    args = p.parse_args()
    if args.mode == "build":
        build(args.model, args.out)
    else:
        report(args.out)
