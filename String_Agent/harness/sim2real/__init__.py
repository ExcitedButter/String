"""Submit offline sim-to-real data checks to the shared STRING experiment runner."""
from pathlib import Path
import sys

from ..io import read_json

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RIG = ROOT / "String_World/solvers/FEM/asset/robot/yam_sharpa"
URDFS = [RIG / f"yam_sharpa_{side}.urdf" for side in ("left", "right")]
HARP = ROOT / "String_World/solvers/FEM/asset/harp/motion.npz"
AERO = ROOT / "String_World/solvers/AERO/asset/aero"
PLANE = [AERO / "throw_motion_rig_h100.npz", AERO / "dryer_arm_pose_rig.npz"]


def add_parser(commands):
    inventory = commands.add_parser("sim2real-inventory", help="Inspect local W2 action NPZ files offline")
    inventory.add_argument("inputs", type=Path, help="One folder of NPZ files for review")
    inventory.add_argument("directory", type=Path, help="New external run directory")
    cal = commands.add_parser("sim2real-calibrate", help="Review tool data and fixed-camera observations offline")
    cal.add_argument("inputs", type=Path, help="External directory with tools.json, camera.json, arms.json and images")
    cal.add_argument("directory", type=Path, help="New external run directory")
    cal.add_argument("--vision-python", type=Path, help="Local Python with OpenCV 4.8+ and NumPy")
    photo = commands.add_parser("sim2real-photo", help="Review orange regions in an offline JPEG in pixel space")
    photo.add_argument("image", type=Path, help="Upright JPEG without EXIF orientation")
    photo.add_argument("directory", type=Path, help="New external run directory")
    photo.add_argument("--review", type=Path, help="Optional manual annotations bound to this JPEG by SHA-256")
    probe = commands.add_parser("sim2real-check", help="Query arm state, kinematics and limits without motion")
    probe.add_argument("devices", type=Path, help="Local device inventory with IP and MAC addresses")
    probe.add_argument("directory", type=Path, help="New external run directory")
    reader = commands.add_parser("sim2real-read", help="Receive UFACTORY telemetry from the two registered arms")
    reader.add_argument("devices", type=Path, help="Local device inventory with IP and MAC addresses")
    reader.add_argument("directory", type=Path, help="New external run directory")
    limits = reader.add_mutually_exclusive_group()
    limits.add_argument("--samples", type=int, default=20, help="Rich reports per arm, between 1 and 500")
    limits.add_argument("--monitor-seconds", type=int, metavar="N",
                        help="Monitor fast reports for 1 to 120 seconds and update live.json")
    p = commands.add_parser("sim2real", help="Check W2 / UTRA motion and feedback offline")
    p.add_argument("source", type=Path, help="tasks/run.py trajectory directory or UTRA motion JSON")
    p.add_argument("directory", type=Path, help="New external run directory")
    p.add_argument("--frames", type=int, nargs=2, metavar=("FIRST", "STOP"),
                   help="Zero-based half-open range on the source clock")
    p.add_argument("--station", type=Path, help="Measured registration and material record")
    p.add_argument("--feedback", type=Path, help="Synchronized TCP samples for this station")


def inputs(source):
    if source.is_file() and source.suffix == ".json" and source.name != "receipt.json":
        return "utra550", [source]
    receipt = source / "receipt.json"
    run = read_json(receipt)
    if (run["status"] != "completed" or run["variant"] != "trajectory"
            or run["preparation"] is not False):
        raise ValueError("Use a completed, non-preparation W2 trajectory run")
    task = run["task"]
    if task == "paper_plane":
        if not all(str(p.relative_to(ROOT)) in run.get("sources", {}) for p in PLANE):
            raise ValueError("Missing bound arm tracks for the paper plane")
        return task, [receipt, source / "flight.json", source / "flight.npz", *PLANE]
    if task not in {"snowball", "harp", "water_pour", "bread", "shuffle"}:
        raise ValueError("Unsupported W2 source")
    stem = "knife" if task == "bread" else "trajectory"
    files = [receipt, source / (stem + ".json"), source / (stem + ".npz")]
    if task in {"snowball", "harp"}:
        files.extend(URDFS)
    if task == "harp":
        files.append(HARP)
    return task, files


def submit(args):
    from ..runner import run_experiment

    root = args.directory.resolve()
    if root.is_relative_to(ROOT) or root.exists():
        raise ValueError("Choose a new output directory outside the checkout")
    source = args.source.resolve(strict=True)
    task, files = inputs(source)
    argv = [sys.executable, "-B", "-m", "harness.sim2real.worker", str(source), task]
    if args.frames:
        argv.extend(["--frames", *map(str, args.frames)])
    if args.feedback and not args.station:
        raise ValueError("Feedback requires --station")
    if args.station:
        station = args.station.resolve(strict=True)
        cfg = read_json(station)
        for key in ("registration_evidence", "material_evidence"):
            files.append((station.parent / cfg[key]).resolve(strict=True))
        files.append(station)
        argv.extend(["--station", str(station)])
    if args.feedback:
        files.append(args.feedback.resolve(strict=True))
        argv.extend(["--feedback", str(files[-1])])
    code = [*sorted(HERE.glob("*.py")), HERE.parent / "robot_arm/utra550.py",
            HERE.parent / "robot_arm/utra550_reach.py"]
    spec = dict(phase="infrastructure", task_revision=1,
                question="Which time-aligned robot references and tracking errors can be recovered?",
                identity=dict(workflow="sim2real", task=task, hardware_commands=False),
                cwd=str(HERE.parents[1]), argv=argv, wall_timeout_s=120,
                files=[dict(path=str(p), role="input") for p in files] +
                      [dict(path=str(p), role="code") for p in code],
                expected_outputs=[
                    dict(path="reference.npz", format="npz"),
                    dict(path="review.json", format="json", required_keys=["source", "window", "limits"],
                         required_values={"hardware_commands": False, "deployment_approved": False})])
    receipt = run_experiment(spec, root)
    summary = dict(status=receipt["status"], directory=str(root), task=task, hardware_commands=False)
    if receipt["status"] != "completed":
        summary.update(errors=receipt["errors"], stderr=(root / "stderr.log").read_text()[-1500:])
        return summary, 1
    review = read_json(root / "review.json")
    summary.update(window=review["window"], limits=review["limits"], review=str(root / "review.json"))
    if "feedback" in review:
        summary["feedback"] = review["feedback"]
    return summary, 0
