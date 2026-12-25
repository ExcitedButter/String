"""V2, the added mass (doc/aero-s2-spec.md section 7 test 11): a run's impulse on the sheet per step against potential flow.

usage: python tool/air_v2.py RUN_DIR --reference plate|disk|strip [--c 0.1] [--rho 1.2] [--v0 0.2] [--span 0.875] [--normal z]
       python tool/air_v2.py RUN_DIR --reference plate --oscillate [--amplitude 0.002] [--frequency 2.0] [--c 0.1] [--rho 1.2]

RUN_DIR is an air_run output directory of a scene with sheets and "ledger": true: J_per_step.csv (per step sum_f J_c,f n_f, the
air's impulse on the sheet in the step, kg m/s: J_c the commit's J per wall, the step's pressure impulse, CM section 7.7),
ledger.csv (src/air/air_ledger.h; its phase column, the flow-map phase of each step) and config.json (the sheet's motion, checked
against the mode). The reference added mass m_a (kg), c the plate's side, the disk's diameter (a = c / 2) or the strip's chord:
  plate  C_A rho (pi / 4) c^3, C_A = 0.579 (Brennen 1982, Table 2; DNV-RP-C205 Table A-2)
  disk   8 rho a^3 / 3
  strip  rho pi c^2 / 4 per unit span, times --span (m; default 0.875, the air between the y- and y+ NEUMANN layers of a 1 m box
         at coarse_level 1, where a strip spanning the box has its walls)
The impulse is projected on the unit normal e_{--normal} (default z, the scenes' plates).

The flow map. Cirrus's projection removes the flow map's gauge accumulated over the flow-map cycle (CM section 7.7; doc/aero-s2-
measurements.md section 2.2), and the air solver converts it per wall to the step's pressure impulse (src/air/README.md, The gauge),
so J_per_step.csv holds each step's impulse as it is: no differencing. The phase column of the tables is the ledger's (the flow-map
phase k of the step, (n - 1) mod flowmap_stride for step n; phase 0 reinitialises the flow map).

Impulsive mode (the sheet at rest before t = 0, then v0 along the normal; air_run's first step starts at 1/fps): the first step's
sum_f J_f n_f . n against -m_a v0, the ratio, the measured m_a = -(J . n) / v0 and the verdict within 10 %; the tail (every
later step, for information) with each step's impulse against -m_a v0; the probe's m_a_heave (M_zz) and m_a_trace from the ledger
and m_a_heave against the measured m_a.
Oscillating mode (x0 + A sin(2 pi f t) along the normal): the first step is the impulsive start of the air at rest at the
sheet's first velocity v1 = (x(t1 + h1) - x(t1)) / h1 (reported, left out of the fit); then the reaction
F_n = (step n's impulse) / h_n with h_n = (h_(n-1) + h_n) / 2, the time between the midpoints of the steps whose velocities
it separates, at t_n + (h_n - h_(n-1)) / 4 (h_n and t_n for steps of one size), over the steps of the first half-cycle,
least-squares fitted by a sin(2 pi f t) + b cos(2 pi f t): the in-phase m_a = a / ((2 pi f)^2 A) against the reference and the
verdict within 10 %; the probe's m_a_heave against the fitted m_a.
Exit code 0 when the analysis ran (whatever the verdict), 1 with a one-line error on stderr for a missing or malformed file, a
run without the steps the mode needs, or a config.json whose motion is not the mode's.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from air_ledger import read_ledger  # noqa: E402

C_A_SQUARE = 0.579
AXES = {"x": 0, "y": 1, "z": 2}


def fail(msg):
    sys.exit(f"air_v2: {msg}")  # message on stderr, exit code 1


def read_impulses(path):
    """J_per_step.csv -> {column: np.array}, steps ascending from 1"""
    if not path.is_file():
        fail(f"no such file: {path} (air_run writes it for a scene with sheets and \"ledger\": true)")
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    names = ["step", "t", "h", "Jx", "Jy", "Jz", "J_norm", "n_walls"]
    if not rows or any(n not in rows[0] for n in names):
        fail(f"{path}: no rows, or not the columns {','.join(names)}")
    try:
        cols = {n: np.array([float(r[n]) for r in rows]) for n in names}
    except (TypeError, ValueError) as e:
        fail(f"{path}: {e}")
    if not np.array_equal(cols["step"], np.arange(1, len(rows) + 1)):
        fail(f"{path}: the steps are not 1, 2, ... in order")
    return cols


def reference(kind, c, rho, span):
    """(m_a in kg, its formula as text)"""
    if kind == "plate":
        return C_A_SQUARE * rho * math.pi / 4 * c ** 3, f"C_A rho (pi/4) c^3, C_A = {C_A_SQUARE}, c = {c:g} m"
    if kind == "disk":
        a = c / 2
        return 8 * rho * a ** 3 / 3, f"8 rho a^3 / 3, a = {a:g} m"
    per_span = rho * math.pi * c * c / 4
    return per_span * span, f"rho pi c^2 / 4 = {per_span:.6e} kg/m per unit span, c = {c:g} m, times the span {span:g} m"


def phases(rows, n, stride):
    """the flow-map phase of each step: the ledger's phase column, or (step - 1) mod stride for a ledger written before it"""
    if "phase" in rows:
        return [int(p) for p in rows["phase"][:n]]
    return [i % stride for i in range(n)]


def check_motion(run, mode, args):
    """config.json's first sheet's motion against the mode and its parameters (when the file exists)"""
    path = run / "config.json"
    if not path.is_file():
        print("config.json: not found, the motion is not checked")
        return
    try:
        sheets = json.loads(path.read_text())["scene"]["box"]["sheets"]
        motion, mesh = sheets[0]["motion"], sheets[0]["mesh"]
    except (KeyError, IndexError, TypeError, ValueError) as e:
        fail(f"{path}: no scene.box.sheets[0] with a motion ({e})")
    print(f"sheet: {mesh}, motion {json.dumps(motion)}")
    n = AXES[args.normal]
    if mode == "impulsive":
        v = motion.get("velocity")
        if motion.get("type") != "impulsive" or not v or abs(v[n] - args.v0) > 1e-12 or abs(math.hypot(*v) - abs(args.v0)) > 1e-12:
            fail(f"{path}: the motion is not impulsive at {args.v0} m/s along {args.normal}")
    else:
        axis = motion.get("axis") or [0, 0, 0]
        norm = math.sqrt(sum(a * a for a in axis))
        if (motion.get("type") != "oscillate" or norm == 0 or abs(axis[n] / norm - 1) > 1e-12 or abs(motion.get("amplitude", -1) - args.amplitude) > 1e-15
                or abs(motion.get("frequency", -1) - args.frequency) > 1e-12):
            fail(f"{path}: the motion is not an oscillation of {args.amplitude} m at {args.frequency} Hz along +{args.normal}")


def verdict(ratio):
    return "PASS" if abs(ratio - 1) <= 0.10 else "FAIL"


def probe_lines(rows, measured, what):
    probed = [i for i, p in enumerate(rows["probe"]) if p == 1]
    if not probed:
        print("probe: no step ran it")
        return
    heave = np.array([rows["m_a_heave"][i] for i in probed])
    trace = np.array([rows["m_a_trace"][i] for i in probed])
    first = probed[0]
    print(f"probe ({len(probed)} steps, the first at step {first + 1}): m_a_heave (M_zz) {rows['m_a_heave'][first]:.6e} kg, m_a_trace "
          f"{rows['m_a_trace'][first]:.6e} kg at that step; over the probed steps m_a_heave {heave.min():.6e} to {heave.max():.6e} kg, "
          f"m_a_trace {trace.min():.6e} to {trace.max():.6e} kg")
    ratio = rows["m_a_heave"][first] / measured
    print(f"m_a_heave / {what} = {ratio:.6f}: within 10 %: {verdict(ratio)}")


def impulsive(args, imp, rows, header, m_ref, n):
    Jn = imp["J" + "xyz"[n]]
    stride = int(header["flowmap_stride"])
    J1, v0 = Jn[0], args.v0
    target = -m_ref * v0
    ratio = J1 / target
    print(f"step 1 (t {imp['t'][0]:.6g} s, h {imp['h'][0]:.6g} s, {int(imp['n_walls'][0])} walls): sum_f J_f n_f = ({imp['Jx'][0]:.6e}, "
          f"{imp['Jy'][0]:.6e}, {imp['Jz'][0]:.6e}) kg m/s, along +{args.normal} {J1:.6e} kg m/s")
    print(f"-m_a v0 = {target:.6e} kg m/s; (sum J n . n) / (-m_a v0) = {ratio:.6f}: within 10 %: {verdict(ratio)}")
    measured = -J1 / v0
    print(f"measured m_a = -(sum J n . n) / v0 = {measured:.6e} kg")
    if args.reference == "strip":
        print(f"per unit span: {measured / args.span:.6e} kg/m against rho pi c^2 / 4 = {m_ref / args.span:.6e} kg/m")
    probe_lines(rows, measured, "measured m_a")
    phase = phases(rows, len(Jn), stride)
    replaced = rows.get("faces_replaced_sl")
    print(f"tail (for information; flow-map stride {stride}; J.n is the step's impulse, 0 in potential flow at constant velocity):")
    print(f"{'step':>5} {'phase':>5} {'t':>10} {'h':>10} {'J.n':>14} {'J.n/(-m_a v0)':>14} {'faces_replaced_sl':>18}")
    for i in range(1, len(Jn)):
        rep = f"{int(replaced[i]):>18}" if replaced is not None and i < len(replaced) else f"{'-':>18}"
        print(f"{i + 1:>5} {phase[i]:>5} {imp['t'][i]:10.6f} {imp['h'][i]:10.6f} {Jn[i]:14.6e} {Jn[i] / target + 0.0:14.4f} {rep}")


def fit_in_phase(t, F, w):
    """least squares F = a sin(w t) + b cos(w t) -> (a, b)"""
    M = np.stack([np.sin(w * t), np.cos(w * t)], axis=1)
    (a, b), *_ = np.linalg.lstsq(M, F, rcond=None)
    return a, b


def oscillating(args, imp, rows, header, m_ref, n):
    Jn = imp["J" + "xyz"[n]]
    stride = int(header["flowmap_stride"])
    A, f = args.amplitude, args.frequency
    w = 2 * math.pi * f
    t, h = imp["t"], imp["h"]
    x = lambda s: A * np.sin(w * s)  # noqa: E731
    v = (x(t + h) - x(t)) / h        # air_run's velocity over each step (S2 section 3.2)
    print(f"oscillation A = {A:g} m, f = {f:g} Hz along +{args.normal}: m_a (2 pi f)^2 A = {m_ref * w * w * A:.6e} N with the reference m_a")
    target1 = -m_ref * v[0]
    print(f"step 1, the impulsive start of the air at rest (t {t[0]:.6g} s, h {h[0]:.6g} s, v1 = {v[0]:.6e} m/s): J . n = {Jn[0]:.6e} kg m/s, "
          f"-m_a v1 = {target1:.6e}, ratio {Jn[0] / target1:.6f} (left out of the fit)")
    hb = np.full_like(h, np.nan)
    hb[1:] = (h[1:] + h[:-1]) / 2
    tm = t.copy()
    tm[1:] = t[1:] + (h[1:] - h[:-1]) / 4
    F = Jn / hb
    half = 1 / (2 * f)
    sel = np.arange(len(t)) >= 1
    sel &= tm <= half + 1e-12
    if sel.sum() < 3:
        fail(f"{len(t)} steps: fewer than three after the first in the first half-cycle (t <= {half:g} s)")
    a, b = fit_in_phase(tm[sel], F[sel], w)
    fitted = a / (w * w * A)
    ratio = fitted / m_ref
    print(f"reaction F_n = the step's impulse / ((h_(n-1) + h_n) / 2) at t_n + (h_n - h_(n-1)) / 4, steps 2 to {int(np.nonzero(sel)[0][-1]) + 1} "
          f"({int(sel.sum())} points, t <= {half:g} s); least squares F = a sin(2 pi f t) + b cos(2 pi f t): a = {a:.6e} N, b = {b:.6e} N")
    print(f"in-phase m_a = a / ((2 pi f)^2 A) = {fitted:.6e} kg; / reference = {ratio:.6f}: within 10 %: {verdict(ratio)}")
    probe_lines(rows, fitted, "the fitted in-phase m_a")
    phase = phases(rows, len(t), stride)
    replaced = rows.get("faces_replaced_sl")
    print(f"per step (flow-map stride {stride}; model = m_a (2 pi f)^2 A sin(2 pi f t) with the reference m_a):")
    print(f"{'step':>5} {'phase':>5} {'t':>9} {'h':>9} {'J.n':>14} {'F (N)':>12} {'model (N)':>12} {'faces_replaced_sl':>18}")
    for i in range(len(t)):
        rep = f"{int(replaced[i]):>18}" if replaced is not None and i < len(replaced) else f"{'-':>18}"
        Fi = f"{F[i]:12.4e}" if i > 0 else f"{'-':>12}"
        model = m_ref * w * w * A * math.sin(w * tm[i])
        print(f"{i + 1:>5} {phase[i]:>5} {t[i]:9.5f} {h[i]:9.6f} {Jn[i]:14.6e} {Fi} {model:12.4e} {rep}")


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("run", type=Path, help="the air_run output directory (J_per_step.csv, ledger.csv, config.json)")
    p.add_argument("--reference", choices=["plate", "disk", "strip"], required=True)
    p.add_argument("--c", type=float, default=0.1, help="the plate's side, the disk's diameter or the strip's chord in m (default 0.1)")
    p.add_argument("--rho", type=float, default=1.2, help="the air's density in kg/m^3 (default 1.2)")
    p.add_argument("--v0", type=float, default=0.2, help="impulsive: the sheet's velocity along the normal in m/s (default 0.2)")
    p.add_argument("--span", type=float, default=0.875, help="strip: the span in m (default 0.875)")
    p.add_argument("--normal", choices=["x", "y", "z"], default="z", help="the sheet's normal axis (default z)")
    p.add_argument("--oscillate", action="store_true", help="the oscillating mode (default: impulsive)")
    p.add_argument("--amplitude", type=float, default=0.002, help="oscillate: A in m (default 0.002)")
    p.add_argument("--frequency", type=float, default=2.0, help="oscillate: f in Hz (default 2.0)")
    args = p.parse_args()
    if args.c <= 0 or args.rho <= 0 or args.span <= 0 or args.amplitude <= 0 or args.frequency <= 0 or args.v0 == 0:
        fail("--c, --rho, --span, --amplitude and --frequency must be above 0, --v0 not 0")
    mode = "oscillate" if args.oscillate else "impulsive"
    imp = read_impulses(args.run / "J_per_step.csv")
    header, names, rows = read_ledger(args.run / "ledger.csv")
    if len(rows["step"]) != len(imp["step"]) or any(int(a) != int(b) for a, b in zip(rows["step"], imp["step"])):
        fail("ledger.csv and J_per_step.csv do not hold the same steps")
    if "flowmap_stride" not in header:
        fail("ledger.csv: no flowmap_stride in its header")
    m_ref, formula = reference(args.reference, args.c, args.rho, args.span)
    print(f"V2 {mode}: {args.run} (fine_level {header.get('fine_level')}, dx_band {header.get('dx_band')} m, rho {header.get('rho')} kg/m^3, "
          f"{len(imp['step'])} steps)")
    if header.get("rho") is not None and abs(float(header["rho"]) - args.rho) > 1e-12:
        fail(f"the run's rho is {header['rho']}, not --rho {args.rho}")
    check_motion(args.run, mode, args)
    print(f"reference ({args.reference}): m_a = {formula} = {m_ref:.6e} kg")
    n = AXES[args.normal]
    if mode == "impulsive":
        impulsive(args, imp, rows, header, m_ref, n)
    else:
        oscillating(args, imp, rows, header, m_ref, n)


if __name__ == "__main__":
    main()
