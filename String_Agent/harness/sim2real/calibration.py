"""Bound offline evidence review. Does not connect to hardware."""
import json
import os
from pathlib import Path
import subprocess
import sys

from ..io import atomic_json, read_json
from . import ROOT
from .tool_review import review_tool
from .vilota_export import MAX_BYTES, review_export
from .arm_model import verify as verify_arm_models
from .frame_review import review_frames
from . import vkl_review

HERE = Path(__file__).resolve().parent
SIDES = ("left", "right")
FILES = ("tools.json", "camera.json", "arms.json")
VILOTA = "camera_calibration.txt"
VKL = "vkl.json"
MODEL_FILES = ("arm_capture.json", "lite6_kinematics_left.yaml", "lite6_kinematics_right.yaml")


def data_files(folder):
    paths = [folder / key for key in FILES]
    groups = {}
    for key in ("fit", "check", "reference"):
        folder_in = folder / key
        groups[key] = [str(p.resolve()) for p in sorted(folder_in.glob("*"))
                       if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"}]
        paths.extend(map(Path, groups[key]))
    export = folder / VILOTA
    if export.is_symlink():
        raise ValueError("Provide the original camera export inside the input directory")
    if export.exists():
        if not export.is_file() or export.stat().st_size > MAX_BYTES:
            raise ValueError(f"Use a camera calibration text export of at most {MAX_BYTES} bytes")
        paths.append(export)
    capture = folder / VKL
    if capture.is_symlink() or capture.exists():
        if (capture.is_symlink() or not capture.is_file() or export not in paths
                or capture.stat().st_size > vkl_review.MAX_BYTES):
            raise ValueError("Provide a local vkl.json with its camera_calibration.txt")
        paths.append(capture)
    models = folder / "arm_models"
    if models.is_symlink():
        raise ValueError("Use a local folder for the arm models")
    if models.exists():
        model_files = [models / file for file in MODEL_FILES]
        if any(p.is_symlink() or not p.is_file() or p.stat().st_size > 65536 for p in model_files):
            raise ValueError("Require both local arm models and their acquisition report")
        paths.extend(model_files)
    if len(paths) > 169 or any(not p.is_file() or not p.resolve().is_relative_to(folder)
                               for p in paths):
        raise ValueError("Missing inputs, too many frames, or input outside calibration directory")
    return paths, groups


def compute(folder, python, groups, has_export=False, has_models=False, has_vkl=False):
    tools, camera, raw = [read_json(folder / key) for key in FILES]
    if set(tools) != set(SIDES) or raw.get("hardware_commands") is not False or raw.get("port") != 30002:
        raise ValueError("Use both tool entries and an original sim2real-read rich capture")
    arms = {}
    for side in SIDES:
        rows = raw["arms"][side]
        if not rows or len(rows) != raw["reports_per_arm"]:
            raise ValueError("Incomplete arm capture")
        latest = rows[-1]
        keys = ("tcp_payload_kg", "tcp_center_of_mass_raw", "tcp_offset_mm_rad",
                "world_offset_mm_rad", "collision_tool_type", "collision_sensitivity",
                "self_collision_detection", "firmware")
        if any(row["robot_type"] != 9 or row["axes"] != 6
               or any(row[k] != latest[k] for k in keys) for row in rows):
            raise ValueError("Controller type or configuration changed within the sample")
        arms[side] = dict(reports=len(rows), states=sorted({r["state"] for r in rows}),
                          reported={k: latest[k] for k in keys}, tool=review_tool(tools[side], latest))
    metadata = review_export(folder / VILOTA) if has_export else None
    recording = vkl_review.review(folder / VKL, metadata) if has_vkl else None
    vkl = None
    stream = camera.get("stream")
    if recording and stream in recording["channels"]:
        info = recording["channels"][stream]
        if (camera.get("sensor_idx") != info["sensor_idx"]
                or camera.get("recording_sha256") != recording["recording_sha256"]):
            raise ValueError("Confirm the sensor and recording for the chosen view")
        topic = next(t for t in metadata["topics"] if t["topic"] == stream)
        vkl = dict(topic=stream, models=topic["models"], size=info["native_size"],
                   sensor_idx=info["sensor_idx"])
        recording["offline_review_stream"] = stream
    proc = subprocess.run([python, "-I", "-B", str(HERE / "charuco.py")], timeout=120,
                          input=json.dumps(dict(config=camera, groups=groups, vkl=vkl)),
                          text=True, capture_output=True)
    if proc.returncode:
        raise ValueError(proc.stderr[-800:])
    vision = json.loads(proc.stdout)
    # Sensor extrinsics describe frames internal to the camera. Keep them
    # separate from both arm surveys and never select a lens from this file.
    if has_export:
        vision["vilota_export"] = metadata
        topics = [entry["topic"] for entry in metadata["topics"]]
        if metadata["status"] != "needs_review":
            vision["missing"].append("check_vilota_export")
        elif camera.get("stream") not in topics:
            vision["missing"].append("match_export_to_camera_stream")
        if recording:
            vision["vkl"] = recording
        if vision["missing"]:
            vision["status"] = "incomplete"
    comparison = None
    if has_models:
        models = folder / "arm_models"
        comparison = verify_arm_models(models, read_json(models / MODEL_FILES[0]), raw)
    return dict(arms=arms, camera=vision, arm_model_review=comparison,
                frame_review=review_frames(raw, vision),
                capture_start=raw["started_at"], capture_end=raw["finished_at"],
                hardware_commands=False, deployment_approved=False, observation_synchronized=False,
                status="incomplete" if vision["missing"] or any(a["tool"]["missing"] for a in arms.values())
                else "needs_review")


def submit_review(args):
    from ..runner import run_experiment
    root = args.directory.resolve()
    folder = args.inputs.resolve(strict=True)
    if root.exists() or root.is_relative_to(ROOT) or root.is_relative_to(folder):
        raise ValueError("Use a new directory outside the source and input trees")
    python = str(args.vision_python.absolute()) if args.vision_python else sys.executable
    paths, groups = data_files(folder)
    files = [dict(path=str(HERE / name), role="code") for name in
             ("calibration.py", "tool_review.py", "charuco.py", "vilota_export.py",
              "arm_model.py", "frame_review.py", "vkl_review.py", "lens_check.py")]
    files += [dict(path=str(p), role="evidence") for p in paths]
    spec = dict(phase="infrastructure", question="Which mounted-tool and camera measurements are available?",
                identity=dict(workflow="sim2real-calibrate", hardware_commands=False), task_revision=5,
                files=files, cwd=str(HERE.parents[1]), wall_timeout_s=150,
                argv=[sys.executable, "-B", "-m", "harness.sim2real.calibration", str(folder),
                      python, json.dumps(groups), str(int((folder / VILOTA) in paths)),
                      str(int((folder / "arm_models" / MODEL_FILES[0]) in paths)),
                      str(int((folder / VKL) in paths))],
                expected_outputs=[dict(path="review.json", format="json", required_keys=["camera","arms","status"],
                                       required_values=dict(hardware_commands=False, deployment_approved=False))])
    run = run_experiment(spec, root)
    if run["status"] != "completed":
        return dict(status=run["status"], stderr=(root / "stderr.log").read_text()[-800:]), 1
    result = read_json(root / "review.json")
    return dict(process=run["status"], calibration=result["status"], directory=str(root),
                camera_missing=result["camera"]["missing"],
                tool_missing={s: result["arms"][s]["tool"]["missing"] for s in SIDES},
                hardware_commands=False, deployment_approved=False), 0


if __name__ == "__main__":
    base, python, groups, exported, calibrated, *vkl = sys.argv[1:]
    atomic_json(Path(os.environ["H4D_RUN_DIR"]) / "review.json",
                compute(Path(base), python, json.loads(groups), exported == "1", calibrated == "1",
                        vkl == ["1"]))
