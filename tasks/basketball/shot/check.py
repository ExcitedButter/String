"""Compare a newly integrated humanoid shot to an explicit same-conditions record."""
from __future__ import annotations
import argparse
import base64
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent


def require(check, label):
    if not check:
        raise ValueError(label)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run", type=Path)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--reference", type=Path, help="Require an exact match to a historical run")
    mode.add_argument("--score", action="store_true", help="Measure a fresh run without a prior result")
    p.add_argument("--agent", type=Path, default=HERE.parents[2] / "String_Agent")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--video", type=Path, help="Optional matching 50 fps, 168-frame queued film")
    args = p.parse_args()
    root = args.run.resolve(strict=True)
    ref = args.reference.resolve(strict=True) if args.reference else None
    require(ref is not None or args.video is None, "An existing illustration needs its matching reference")
    dest = args.out.resolve()
    require(not dest.is_relative_to(HERE.parents[2]), "Write results outside the repository")
    sys.path.insert(0, str(args.agent.resolve()))
    from h4d.humanoid.job import verify_run
    from h4d.io import read_json, atomic_json
    verify_run(root)
    meta = read_json(root / "model.json")
    source = read_json(root.parent / "generation.json")
    engine = read_json(root / "backend.json")
    result = read_json(root / "result.json")
    require(result["numerically_verified"] and engine["external_forces"] is False, "Integration failed")
    joints = meta["joints"]
    n = len(joints)
    dt, step = meta["dt_physics_s"], meta["stride"]
    require(n == 71 and dt == .00025 and step == 8, "Unexpected control grid")
    report = {}
    for observed, historical in [("scene.xml", "scene.xml"), ("targets.bin", "targets.bin"),
                                 ("states.bin", "world.bin")]:
        digest = sha(root / observed)
        report[observed] = dict(sha256=digest)
        if ref is not None:
            require(digest == sha(ref / historical), "Different historical "+historical)
            report[observed].update(reference=historical, byte_identical=True)
    target = np.fromfile(root / "targets.bin", "<f8").reshape(-1, n)
    require(len(target) == 1680 and sha(root/"targets.bin") == source["delivered_f64le_sha256"],
            "Generated targets changed")
    with np.load(root / "support.npz", allow_pickle=False) as support:
        t, q, v, tau = [support[k] for k in ("time_s", "angle_rad", "velocity_rad_s", "applied_Nm")]
        require(support["joints"].tolist() == joints and len(t) == len(target)*step, "Drive mapping")
        require(np.array_equal(t, dt*np.arange(len(t))), "Unexpected physics timing")
    kp, kd = map(np.array, (meta["kp"], meta["kd"]))
    fmin, fmax = np.array(meta["torque_range_Nm"]).T
    demanded = kp*(target.repeat(step, axis=0) - q) - kd*v
    clipped = np.clip(demanded, fmin, fmax)
    error = np.max(abs(clipped - tau), axis=0)
    require(np.isfinite(error).all() and error.max() < 1.e-7, "Unexplained torque")
    # Raw String World states have one more boundary than the held targets.
    with np.load(root / "trajectory.npz", allow_pickle=False) as traj:
        all_states = np.c_[traj["time_s"], traj["qpos"], traj["qvel"], traj["boundary_torque_Nm"]]
        require(np.array_equal(all_states.ravel(), np.fromfile(root/"states.bin", "<f8")), "State packing")
        require(np.array_equal(traj["targets_rad"], target), "Unexpected targets in trajectory")
        ball = traj["qpos"][:, -7:-4]
        times = traj["time_s"]
    # Derive event timing from this execution. The ball is a free body. Its last
    # seven coordinates are world XYZ and orientation, in that order.
    contacts = read_json(root / "contacts.json")
    require(contacts["dt_s"] == dt, "Contact clock mismatch")
    touches = [k for k, a, b, force, gap in contacts["records"] if force > 0 and
               "leather" in (a, b) and any(n.startswith(("left_", "right_")) for n in (a, b))]
    require(touches, "No hand contact before the shot")
    heights = ball[:, 2]
    crossings = np.flatnonzero((heights[1:] < 3.041) & (heights[:-1] >= 3.041))
    require(len(crossings), "No downward crossing")
    i = int(crossings[0])
    f = (heights[i] - 3.041) / (heights[i] - heights[i+1])
    centre = ball[i, :2] + f * (ball[i+1, :2] - ball[i, :2])
    selected = dict(apex_m=float(heights.max()), apex_s=float(times[np.argmax(heights)]),
                    release_s=float((max(touches)+1) * dt),
                    crossing_s=float(times[i] + f*(times[i+1]-times[i])),
                    centre_error_m=float(np.linalg.norm(centre - [2.4, 0.])))
    require(0 < selected["release_s"] < selected["apex_s"] < selected["crossing_s"] and
            np.min(heights[i:]) < 3.041-.129 and selected["centre_error_m"] < .105,
            "Ball failed to pass through the nominal hoop aperture")
    if ref is not None:
        outcome = read_json(ref / "result.json")
        require(outcome["action"] == "shot", "Not a shot reference")
        fitted = outcome["metrics"]
        for key, value in selected.items():
            require(abs(float(fitted[key]) - value) < 1e-10, "New event differs from record: "+key)
    dest.mkdir(exist_ok=True, parents=True)
    with (dest / "servo.csv").open("w") as fp:
        wr = csv.writer(fp)
        wr.writerow(("axis", "name", "kp_Nm_per_rad", "kd_Nm_s_per_rad", "min_Nm", "max_Nm",
                     "peak_abs_requested_Nm", "peak_abs_delivered_Nm", "saturation_steps", "max_abs_error_Nm"))
        for i, name in enumerate(joints):
            wr.writerow((i, name, kp[i], kd[i], fmin[i], fmax[i], np.max(abs(demanded[:, i])),
                         np.max(abs(tau[:, i])), np.count_nonzero(clipped[:, i] != demanded[:, i]), error[i]))
    report = dict(task="O01.shot", sources=report, new_run_sha256=sha(root/"run.json"),
                  controller=result["controller"], transport=source["transport"],
                  physics_samples=len(t), action_samples=len(target), dimensions=n,
                  motor_samples=int(tau.size), max_pd_error_Nm=float(error.max()),
                  numerics=result["numerics"], observed_outcome=selected,
                  matched_reference=ref is not None,
                  scoring="Current 4 kHz hand-contact log and interpolated 500 Hz ball states",
                  no_external_forces=not engine["external_forces"],
                  scope="A single simulated shot, initialized from its own pose. No learned controller or live hardware.")
    if args.video:
        require(source["transport"] and source["transport"]["mode"] == "scheduled", "Use queued film only")
        film = args.video.resolve(strict=True)
        inspect = subprocess.check_output([
            "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
            "stream=width,height,duration,nb_frames,r_frame_rate", "-of", "json", str(film)
        ])
        stream = json.loads(inspect)["streams"][0]
        require(stream["nb_frames"] == "168" and stream["r_frame_rate"] == "50/1"
                and abs(float(stream["duration"]) - 3.36) < 1e-5, "Film grid mismatch")
        report["illustration"] = dict(file=film.name, sha256=sha(film), **stream)
        template = (HERE / "signals.html").read_text()
        data = dict(axes=joints, groups=meta["groups"], kp=meta["kp"], kd=meta["kd"],
                    limits=meta["torque_range_Nm"], steps=len(t), stride=step, dt=dt,
                    events=selected, samples=len(target), reference=report["sources"])
        # Float64 for torque reconstruction, including per-tick command changes.
        arrays = np.concatenate([target.ravel(), q.ravel(), v.ravel(), tau.ravel()]).astype("<f8")
        phases = []
        if source.get("stages"):
            with np.load(root.parent / "design.npz", allow_pickle=False) as design:
                require(design["joints"].tolist() == joints, "Wrong design joint order")
                for ix, key in [(0, "base_rad"), (1, "profile_rad"), (37, "before_edits_rad"),
                                (38, "after_edits_rad"), (45, "intent_rad")]:
                    values = np.ascontiguousarray(design[key], dtype="<f8")
                    identity = hashlib.sha256(values.tobytes()).hexdigest()
                    require(values.shape == target.shape and identity == source["stages"][ix]["sha256"],
                            "Stage mismatch in "+key)
                    phases.append(values)
            touched = phases[3] != phases[2]
            require((int(touched.sum()), int(touched.any(1).sum()), int(touched.any(0).sum())) ==
                    (2044, 470, 29), "Changed sparse event map")
            edit = np.unravel_index(int(np.argmax(abs(phases[3]-phases[2]))), target.shape)
            data["edit"] = list(map(int, edit))
            data["stageCount"] = len(phases)
            arrays = np.concatenate([arrays, *[phase.ravel() for phase in phases]]).astype("<f8")
            report["timeline"] = dict(stages=len(source["stages"]), edit_example=data["edit"],
                                      sparse_samples=int(touched.sum()), observed_stages=[0,1,37,38,45,46])
        npz = root.parent / "actions.npz"
        with np.load(npz, allow_pickle=False) as artifact:
            require(artifact["joints"].tolist() == joints and np.array_equal(artifact["targets_rad"], target),
                    "The packaged action is different from the simulation input")
        report["download_sha256"] = sha(npz)
        archive = base64.b64encode(npz.read_bytes()).decode()
        template = template.replace("__ACTIONS__", archive)
        template = template.replace("__META__", json.dumps(data, separators=(",", ":")))
        template = template.replace("__BIN__", base64.b64encode(arrays.tobytes()).decode())
        template = template.replace("__MP4__", base64.b64encode(film.read_bytes()).decode())
        (dest / "O01_actions.html").write_text(template, encoding="utf-8")
    atomic_json(dest / "check.json", report)
    print("VERIFIED", n, "x", len(t), "PD samples, peak residual", error.max(), "N m")
    print("STATE", report["sources"]["states.bin"]["sha256"])
    print("MEASURED", json.dumps(selected, sort_keys=True))


if __name__ == "__main__":
    main()
