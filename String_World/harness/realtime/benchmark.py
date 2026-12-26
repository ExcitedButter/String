"""Measure reduced sheet physics on the stock shuffle and paper-plane inputs."""

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SOLVERS = HERE.parents[1] / "solvers"


def obj(path):
    lines = path.read_text().splitlines()
    v = np.array([line.split()[1:] for line in lines if line.startswith("v ")], float)
    tri = np.array([line.split()[1:] for line in lines if line.startswith("f ")], int)
    return v, tri - 1


def packed(*arrays):
    return b"".join(np.asarray(a, dtype=np.float32).tobytes() for a in arrays)


def plane_inputs(jet=True):
    root = SOLVERS / "AERO"
    scene = json.loads((root / "app/config/aero/teaser_rig_h100.json").read_text())
    (body,) = scene["bodies"]
    paper = scene["materials"]["paper"]
    (held,) = body["dirichlet"]
    asset = root / "asset"
    v, tri = obj(asset / body["file"])
    faces = v[tri]
    area = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]) * 0.5
    mass = np.linalg.norm(area, axis=1) * paper["density"] * paper["thickness"]
    for first, count, scale in body["mass_scale"]:
        mass[first : first + count] *= scale
    m = np.bincount(tri.ravel(), np.repeat(mass / 3, 3))
    center = m @ v / m.sum()
    r = v - center
    second = (r.T * m) @ r
    inertia = np.trace(second) * np.eye(3) - second

    # Quadratic bending across each half span. Project out translation and
    # rotations about both in-plane axes in the lumped mass inner product.
    span = np.abs(v[:, 1]).max()
    u = v[:, 1] / span
    modes = np.column_stack((u.clip(max=0) ** 2, u.clip(min=0) ** 2))
    basis = np.column_stack((np.ones(len(v)), r[:, :2]))
    linear = np.linalg.solve((basis.T * m) @ basis, (basis.T * m) @ modes)
    modes -= basis @ linear
    inv_modal = np.linalg.inv((modes.T * m) @ modes)
    aero = np.concatenate([np.arange(i, i + n) for i, n in body["air_triangles"]])
    mid = r[tri[aero]].mean(axis=1)
    shape = modes[tri[aero]].mean(axis=1)
    gradient = 2 * mid[:, 1] / span**2
    left = mid[:, 1] < 0
    gradients = np.column_stack((gradient * left, gradient * ~left)) - linear[2]
    panels = np.column_stack(
        (
            mid,
            area[aero],
            shape[:, 0],
            np.full(len(mid), -linear[1, 0]),
            gradients[:, 0],
            shape[:, 1],
            np.full(len(mid), -linear[1, 1]),
            gradients[:, 1],
        )
    )
    wing_area = np.abs(area[aero, 2])
    stiffness = np.diag([wing_area[left].sum(), wing_area[~left].sum()])
    stiffness *= paper["k_bend"] * 4 / span**4

    # Only the prescribed keel motion through release enters the integrator.
    stop = round(held["release_time"] / scene["simulation"]["dt"])
    k = np.load(asset / held["motion"]["file"])[: stop + 1]
    a = r[held["select"]]
    U, _, Vt = np.linalg.svd((a - a.mean(0)).T @ (k - k.mean(1, keepdims=True)))
    U[:, :, -1] *= np.linalg.det(U @ Vt)[:, None]
    rotation = U @ Vt
    positions = k.mean(1) - a.mean(0) @ rotation
    fit = np.abs(a @ rotation + positions[:, None] - k).max()
    from scipy.spatial.transform import Rotation, Slerp

    times = np.arange(631) / 3
    interp = Slerp(np.arange(len(k)), Rotation.from_matrix(rotation))
    p = np.column_stack([np.interp(times, np.arange(len(k)), c) for c in positions.T])
    hold = np.column_stack((p, interp(times).as_matrix().reshape(len(times), 9)))
    box = scene["air"]["scene"]["box"]
    (nozzle,) = box["solids"]
    flux = nozzle["outlet"]["speed"] * np.pi * nozzle["radius"] ** 2
    if (
        panels.shape != (4158, 12)
        or len(v) != 2963
        or stop != 210
        or fit > 1e-6
        or scene["simulation"]["frames"] != 480
        or box["rho"] != 1.2
    ):
        raise ValueError("Unexpected folded sheet or rig")
    # A coarse grid washes out the leading-edge pressure peak. Use a
    # regularized thin-airfoil weight per 5 mm strip, normalized to keep
    # the total projected area. The air receives the same weighted load.
    strip = np.floor(np.abs(mid[:, 1]) / 0.005).astype(int)
    leading = np.full(strip.max() + 1, -np.inf)
    np.maximum.at(leading, strip, mid[:, 0])
    aft = mid[:, 0] - mid[:, 0].min()
    fore = leading[strip] - mid[:, 0]
    weight = np.sqrt((aft + 0.005) / (fore + 0.005))
    panels[:, 3:6] *= (weight / np.average(weight, weights=wing_area))[:, None]
    return packed(
        panels,
        hold,
        m.sum(),
        inertia,
        np.linalg.inv(inertia),
        inv_modal,
        stiffness,
        (flux / 0.04**2 if jet else 0),
        np.column_stack((r, modes)),
    )


def plane_checks(state, data):
    sys.path.insert(0, str(SOLVERS / "AERO/tool/plane"))
    import check_glide

    # Reconstruct the full deformed sheet on the rig's original 200 Hz clock.
    nodes = np.frombuffer(data, np.float32)[-2963 * 5 :].reshape(-1, 5).astype(float)
    ref = nodes[:, :3]
    pitch, gap, far = [], [], []
    for row in state[629::3]:
        v = ref.copy()
        v[:, 2] += nodes[:, 3:] @ row[18:20]
        v = v @ row[3:12].reshape(3, 3) + row[:3]
        pitch.append(check_glide.attitude(check_glide.kabsch(ref, v)[0])[0])
        gap.append(v[:, 2].min() - 0.0625 - 0.00005)
        far.append(v[:, 0].max())
    glide = check_glide.analyse_flight(
        np.arange(len(gap)) / 200, state[629::3, :3], pitch, gap, 0.0001, far, 6.9, 6.83
    )
    c = state[:, :3]
    v = state[:, 12:15]
    launch = np.linalg.norm(v[629])
    flight = np.linalg.norm(c[630:, :2] - c[629, :2], axis=1).max()
    bend = np.abs(state[:, 18:20]).max()
    flag = int(state[:, -1].max())
    valid = flag == 0 and 0.0 < bend < 0.04 and abs(launch - 2.8) < 0.01 and min(gap) >= -1.0e-6
    return {
        "valid": bool(valid),
        "glide": glide,
        "launch_m_s": float(launch),
        "horizontal_m": float(flight),
        "max_mode_m": float(bend),
        "max_flag": flag,
        "end_m": c[-1].tolist(),
    }


def card_inputs():
    root = SOLVERS / "FEM"
    scene = json.loads((root / "app/config/hand_shuffle_phys.json").read_text())
    asset = root / "asset"
    cards = scene["bodies"]
    material = scene["materials"]["card"]
    cols = [0, 1, 3, 5, 7, 9, 11, 14]
    frames = scene["simulation"]["frames"]
    if (
        frames != 3630
        or len(cards) != 54
        or scene["simulation"]["dt"] != 0.002
        or scene["planes"][0]["point"][2] != 0.005
    ):
        raise ValueError("Unexpected deck")
    init = np.empty((54, 8, 2))
    target = np.empty((frames + 1, 54, 2, 2))

    def samples(a):
        t = np.arange(frames + 1) / 10
        return np.column_stack([np.interp(t, np.arange(len(a)), col) for col in a.T])

    for j, card in enumerate(cards):
        mesh, _ = obj(asset / card["file"])
        q = mesh.reshape(7, 15, 3) + card["translation"]
        init[j] = q.mean(axis=0)[cols][:, [0, 2]]
        held = card["dirichlet"]
        if [h["release_frame"] for h in held] != [550, 450]:
            raise ValueError("Unexpected release")
        for k, constraint in enumerate(held):
            key = np.load(asset / constraint["motion"]["file"])
            target[:, j, k] = samples(key.mean(axis=1)[:, [0, 2]])
    width = np.ptp(mesh[:, 1])
    length = np.linalg.norm(np.diff(init[0], axis=0), axis=1)
    dual = 0.5 * (np.r_[0, length] + np.r_[length, 0])
    mass = dual * width * material["density"] * material["thickness"]
    # Euler-Bernoulli bending energy integrated on a nonuniform mesh.
    derivative = np.diff(np.eye(8), axis=0) / length[:, None]
    d2 = np.diff(derivative, axis=0) / dual[1:-1, None]
    K = width * material["k_bend"] * (d2.T * dual[1:-1]) @ d2
    filters = []
    for fixed in range(3):
        A = np.diag(mass) + (0.002 / 3) ** 2 * K
        A[:fixed] = np.diag(mass)[:fixed]
        filters.append(np.linalg.solve(A, np.diag(mass)))
    # Pad planes use the projected support of the moving thumb tip.
    # The palm is a moving fence at the inner lower edge of each hand.
    # Store two padding floats per entry to match CUDA float2 alignment.
    hands = np.zeros((frames + 1, 2, 5 + 17 * 3))
    for i, hand in enumerate(scene["colliders"]):
        k = np.load(asset / hand["motion"]["file"])
        side = i // 2
        x, y, z = k.transpose(2, 0, 1)
        band = (y >= 0.265) & (y <= 0.335)
        if i % 2 == 0:
            sign = 1 if side == 0 else -1
            reach = np.where(band & (z < 0.035), sign * x, -1).max(axis=1)
            hands[:, side, 2] = samples(sign * reach[:, None])[:, 0]
        else:
            tip = band[0] & (z[0] < z[0].min() + 0.013)
            angle = np.linspace(np.pi, 2 * np.pi, 17)
            directions = np.column_stack((np.cos(angle) * (-1 if side else 1), np.sin(angle)))
            h = (k[:, tip][:, :, [0, 2]] @ directions.T).max(axis=1)
            hands[:, side, 4:-1].reshape(-1, 17, 3)[:, :, :2] = directions
            hands[:, side, 4:-1].reshape(-1, 17, 3)[:, :, 2] = samples(h)
            low = np.where(band, z, 1).min(axis=1)
            pad = band & (z <= low[:, None] + 0.0005)
            center = (x * pad).sum(axis=1) / np.maximum(1, pad.sum(axis=1))
            hands[:, side, :2] = samples(np.column_stack((center, low + 0.009)))
    return packed(init, np.r_[length, 0], mass.mean() / mass, filters, target, hands)


def card_checks(state, data, gaps):
    sheets = state.reshape(-1, 54, 8, 2)
    rest = np.frombuffer(data, np.float32, count=54 * 8 * 2).reshape(54, 8, 2)
    edges = np.diff(sheets, axis=2)
    lengths = np.linalg.norm(edges, axis=3)
    strain = lengths / np.linalg.norm(np.diff(rest, axis=1), axis=2) - 1
    target = np.frombuffer(
        data, np.float32, offset=(54 * 8 * 2 + 8 + 8 + 3 * 8 * 8) * 4, count=3631 * 54 * 4
    ).reshape(-1, 54, 2, 2)
    pin_error = max(
        np.abs(sheets[:end, :, col] - target[1 : end + 1, :, col]).max()
        for col, end in enumerate([550, 450])
    )
    final = sheets[-1]
    covering = (final[:, :, 0].min(axis=1) < 0) & (final[:, :, 0].max(axis=1) > 0)
    heights = [np.interp(0, *(card[::-1] if i < 27 else card).T) for i, card in enumerate(final)]
    switches = np.count_nonzero(np.diff(np.argsort(heights) >= 27))
    reversed_edges = (edges[:, :27, :, 0] >= 0).sum() + (edges[:, 27:, :, 0] <= 0).sum()
    valid = (
        pin_error < 1.0e-6
        and covering.all()
        and switches > 1
        and reversed_edges == 0
        and gaps.min() >= 0.0001
        and sheets[..., 1].min() >= 0.005049
        and np.abs(strain).max() < 0.05
    )
    return {
        "valid": bool(valid),
        "min_gap_mm": float(gaps.min() * 1000),
        "pair_checks": len(sheets) * 1431,
        "max_pin_error_m": float(pin_error),
        "cards_across_center": int(covering.sum()),
        "side_changes": int(switches),
        "max_strain": float(np.abs(strain).max()),
        "reversed_edges": int(reversed_edges),
        "z_min_m": float(sheets[..., 1].min()),
        "z_max_m": float(sheets[..., 1].max()),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("scene", choices=("paper_plane", "shuffle"))
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--no-jet", action="store_true")
    args = p.parse_args()
    if args.no_jet and args.scene != "paper_plane":
        p.error("--no-jet needs paper_plane")
    out = args.out.resolve()
    if out.is_relative_to(HERE.parents[2]):
        p.error("Choose a fresh directory outside the checkout")
    out.mkdir(parents=True)
    begin = time.perf_counter()
    if args.scene == "paper_plane":
        name, hz, steps, width = "plane", 600, 1440, 24
        data = plane_inputs(not args.no_jet)
    else:
        name, hz, steps, width = "cards", 500, 3630, 864
        data = card_inputs()
    exe = out / name
    start = time.perf_counter()
    subprocess.run(
        [
            os.environ.get("NVCC", "nvcc"),
            "-arch=native",
            "-std=c++17",
            "-O3",
            str(HERE / (name + ".cu")),
            "-o",
            str(exe),
        ],
        check=True,
        cwd=out,
    )
    compiled = time.perf_counter()
    buf = subprocess.run([str(exe)], input=data, stdout=subprocess.PIPE, check=True, cwd=out).stdout
    elapsed = time.perf_counter() - compiled
    n = (steps * 30 + hz - 1) // hz
    ms = np.frombuffer(buf, np.float64, n)
    payload = np.frombuffer(buf, np.float32, offset=n * 8)
    state = payload[: steps * width].reshape(steps, width)
    if not np.isfinite(state).all() or not np.isfinite(ms).all() or not np.all(ms > 0):
        raise ValueError("Invalid step or timing")
    if name == "plane":
        checks = plane_checks(state, data)
        valid = checks["valid"] and checks["glide"]["verdict"] == "PASS"
    else:
        gaps = payload[steps * width :].reshape(steps, 53)
        checks = card_checks(state, data, gaps)
        valid = checks["valid"]
        np.save(out / "min_gap_m.npy", gaps.min(axis=1))
    np.save(out / "state.npy", state)
    end = np.minimum(steps, (np.arange(1, n + 1) * hz + 29) // 30)
    np.savetxt(
        out / "frames.csv",
        np.column_stack((end, ms)),
        fmt="%d,%.9f",
        header="end_step,wall_ms",
        comments="",
    )
    # Use the same complete-frame convention as the harp row. Also
    # check any remaining time against its own (shorter) budget.
    complete, rem = divmod(steps * 30, hz)
    measured = ms[:complete]
    late = int(np.sum(measured * 30 > 1000))
    tail = float(ms[-1]) if rem else None
    tail_ok = not rem or tail * 30 * hz <= 1000 * rem
    report = {
        "scene": args.scene,
        "steps": steps,
        "hz": hz,
        "frames": complete,
        "mean_ms": float(measured.mean()),
        "max_ms": float(measured.max()),
        "late": late,
        "tail_ms": tail,
        "tail_ok": tail_ok,
        "checks": checks,
        "timing_pass": late == 0 and tail_ok,
        "passed": valid and late == 0 and tail_ok,
        "setup_s": start - begin,
        "compile_s": compiled - start,
        "process_s": elapsed,
    }
    if name == "plane":
        report["jet"] = not args.no_jet
    text = json.dumps(report, indent=2, allow_nan=False)
    (out / "timing.json").write_text(text + "\n")
    print(text)
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
