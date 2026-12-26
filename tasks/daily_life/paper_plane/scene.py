"""Reproduce the two-arm S8 hold-h100 release, with and without the air solver."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from String_World.harness.aero.verify import check, check_shell

AERO = ROOT / "String_World/solvers/AERO"
TOOLS = AERO / "tool/plane"
ASSET = AERO / "asset/aero"


def inputs():
    subprocess.run([sys.executable, "-B", TOOLS / "gen_teaser_scene.py",
                    "--rig-stage", "--cross-tag", "h100", "--check"], cwd=AERO, check=True)
    config = AERO / "app/config/aero/teaser_rig_h100.json"
    motion = ASSET / "throw_motion_rig_h100.npz"
    cfg = json.loads(config.read_text())
    sim = cfg["simulation"]
    outlet = cfg["air"]["scene"]["box"]["solids"][0]
    with np.load(motion, allow_pickle=False) as track:
        q, t = track["joint_q"], track["t"]
        if (q.shape != (76, 28) or not np.isfinite(q).all() or not np.all(np.diff(t) > 0)
                or not np.all(q >= track["joint_lower"]) or not np.all(q <= track["joint_upper"])):
            raise ValueError("Invalid throwing motion or joint limits")
        speed = float(np.linalg.norm(track["release_v"]))
        release = float(track["t_release"])
    if (sim["frames"] != 480 or sim["dt"] != .005 or len(cfg["colliders"]) != 4
            or outlet["outlet"]["speed"] != 12 or not math.isclose(speed, 2.8, abs_tol=1e-6)
            or not math.isclose(release, 1.05)):
        raise ValueError("Expected the S8 12 m/s dryer and 2.8 m/s release at 1.05 s")
    return dict(scene=config.name, jet_m_s=12., release_s=release, speed_m_s=speed,
                frames=sim["frames"], dt_s=sim["dt"], duration_s=sim["dt"] * sim["frames"],
                sha256={str(p.relative_to(AERO)): hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in (config, motion, ASSET / "plane_a4.obj", ASSET / "hand_meta_rig_h100.json")})


def simulate(out, shell):
    engine = Path(os.environ["SW_AERO_RUN"]).resolve()
    name = "teaser_rig_h100_shell_only.json" if shell else "teaser_rig_h100.json"
    binary = engine.with_name("cs_run") if shell else engine
    with (out / "physics.log").open("x") as log:
        subprocess.run([binary, AERO / "app/config/aero" / name, "--output", out / "run", "--quiet"],
                       stdout=log, stderr=subprocess.STDOUT, cwd=out, check=True)


def verify(out, shell):
    validators = {"throw": ["--log", out / "physics.log", "--meta", ASSET / "hand_meta_rig_h100.json"]}
    if not shell:
        validators["glide"] = ["--from-t", "1.05"]
    codes = {}
    for test, params in validators.items():
        codes[test] = subprocess.run([sys.executable, "-B", TOOLS / f"check_{test}.py", out / "run",
                                      *params, "--json", out / f"{test}.json"], cwd=out).returncode
    stats = (check_shell if shell else check)(out / "run")
    frames, duration = (2000, 2.) if shell else (480, 2.4)
    if stats["frames"] != frames or not math.isclose(stats["simulated_s"], duration, abs_tol=1e-7):
        raise ValueError("Incomplete simulation clock")
    (out / "timing.json").write_text(json.dumps(stats, indent=2, allow_nan=False) + "\n")
    if any(codes.values()):
        raise ValueError(f"Missing output or rejection by physical checks {codes}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["inputs", "simulate", "verify"])
    parser.add_argument("--shell-only", action="store_true", help="Control run without airflow")
    args = parser.parse_args()
    dest = Path(os.environ["SW_OUT"]).resolve()
    if dest.is_relative_to(ROOT):
        parser.error("Set SW_OUT outside the checkout")
    if args.stage == "inputs":
        (dest / "inputs.json").write_text(json.dumps(inputs(), indent=2, allow_nan=False) + "\n")
    else:
        (simulate if args.stage == "simulate" else verify)(dest, args.shell_only)
