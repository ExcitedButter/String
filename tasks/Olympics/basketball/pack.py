"""Create a portable O01 source bundle with the static model. No run directories."""

from pathlib import Path
from hashlib import sha256
import argparse, json, zipfile

ROOT = Path(__file__).resolve().parents[3]


def prepare(model, assets, out):
    if out.resolve().is_relative_to(ROOT):
        raise ValueError("Use an external archive")
    if out.suffix != ".zip":
        raise ValueError("Supply a .zip output")
    sources = ROOT / "tasks/Olympics/basketball/shot"
    identity = json.loads((sources / "model_inputs.json").read_text())
    if sha256(model.read_bytes()).hexdigest() != identity["model_sha256"]:
        raise ValueError("Expected the O01-B model without any initial state keyframes")
    files = {}

    def add(path, name=None):
        name = name or str(path.relative_to(ROOT))
        if name in files or path.is_symlink() or not path.is_file():
            raise ValueError("Invalid source " + name)
        files[name] = path.read_bytes()

    for prefix, patterns in (
        (
            "String_Agent",
            [
                "h4d.py",
                "harness/*.py",
                "harness/schemas/*.json",
                "harness/humanoid/**/*.py",
                "harness/manipulation/*.py",
                "harness/robot_arm/*.py",
                "harness/humanoid/session.mjs",
                "harness/humanoid/feedback/*.mjs",
                "harness.sh",
                "harness/humanoid/GUIDE.md",
                "harness/config/*.json",
                "harness/tests/test_humanoid*.py",
            ],
        ),
        ("String_World", ["solvers/mujoco/session.mjs", "harness/__init__.py",
                          "harness/self_evolution/*.py", "harness/measurements/*.py",
                          "harness/adapters/*.py"]),
        ("Rendering", ["harness/self_evolution/*.py"]),
        (
            "tasks/Olympics/basketball",
            [
                "CONTROLS.md",
                "*.sh",
                "pack.py",
                "drills/*.json",
                "drills/*.py",
                "drills/*.md",
                "olympics/*.json",
                "olympics/*.py",
                "olympics/*.md",
            ],
        ),
        ("tasks/Olympics/basketball/shot", ["*.py", "*.cjs", "*.md", "*.html", "*.json", "references/ankle/*"]),
    ):
        for pattern in patterns:
            paths = sorted((ROOT / prefix).glob(pattern))
            if not paths:
                raise FileNotFoundError(prefix + "/" + pattern)
            for p in paths:
                add(p)
    # The replay README links to recorded films and tables outside this
    # standalone control pack. Keep its landing page specific to the pack.
    files["tasks/Olympics/basketball/README.md"] = (
        "# Basketball controllers\n\n"
        "Use [the control guide](CONTROLS.md) to generate and verify a new trial. "
        "The [repository replay guide](https://github.com/ExcitedButter/String/tree/main/tasks/Olympics/basketball) "
        "covers the separate recorded trajectories.\n"
    ).encode()
    add(model, "inputs/O01-B.xml")
    for k in (
        "sources.json",
        "physics.json",
        "references/w02/NOTICE.txt",
        "references/w02/LICENSE.txt",
        "references/w02/Apache-2.0.txt",
        "assets/g1/LICENSE",
    ):
        add(assets / k, "inputs/" + k)
    files["run.sh"] = (
        b'#!/usr/bin/env bash\nset -eu\ncd "$(dirname "$0")"\nexec bash tasks/Olympics/basketball/basketball.sh "$@"\n'
    )
    files["README.md"] = (
        """# STRING basketball controls

This controller pack includes the [humanoid harness](String_Agent/harness/humanoid/GUIDE.md), [basketball plans and feedback experiments](tasks/Olympics/basketball/CONTROLS.md), a static G1 model with two W02 hands, fitted parameters and the source and license records. Each run generates its own controls and states for offline verification with two backends. Some changes of hand and shots use corrections at individual samples. See the [drills](tasks/Olympics/basketball/drills/README.md) and [shot](tasks/Olympics/basketball/shot/README.md).

Install Python 3.11, NumPy 2.4.6, SciPy 1.17.1, PyYAML, MuJoCo 3.7.0, Node.js and `@mujoco/mujoco` 3.7.0. The original tasks used Node.js 18.19.1. Set `MJ_WASM` to the JavaScript package directory, `H4D_PYTHON` to the absolute interpreter path and `SW_OUT` to an external results directory. Check `SHA256SUMS` before running. Each action runs separately from one initial state.

[Basketball Olympics](tasks/Olympics/basketball/olympics/README.md) includes three drills, a continuous drive and a one-on-one against the original defender 37. Each robot has 71 joint targets at 500 Hz and limited PD drives. The last task also integrates 142 controls on a shared court. Install the dependencies separately.

    sha256sum -c SHA256SUMS
    bash run.sh olympics all
    bash run.sh olympics verify "$SW_OUT/O01/olympics/all"

In the 29-joint feedback example the program plans gait and contacts. Delayed ball poses update both legs, the waist and both arms during the first nine bounces. The robot gathers, shoots, lands and recovers with limited PD on all 71 axes. Prediction runs offline. No trained policy is needed.

    sha256sum -c SHA256SUMS
    bash run.sh drive-coupled 42
    bash String_Agent/harness.sh humanoid trace "$SW_OUT/O01/drive-coupled-42/trial" left_shoulder_yaw_joint 1379

For a new humanoid task, the authoring command defaults to G1 with two W02 hands. Pass `--rig` to select a different joint table. Without a scene the command creates a draft. Follow its `TASK.md` to supply standalone MJCF with one home state. Basketball code initializes the bundled `O01-B.xml`.

    bash String_Agent/harness.sh humanoid new "$SW_OUT/example" --task-id example
    bash String_Agent/harness.sh humanoid --help

On the sixth bounce a ball observation from 2.694 s contributes to the left shoulder target at 2.758 s. Seed 42 is a development example. Seed 50 also passed and seed 7 failed numerical verification. See [29-joint feedback](tasks/Olympics/basketball/drills/README.md#coupled).

The launcher also supports these variants.

    bash run.sh drive-control 7
    bash run.sh drive-control-arm 7
    bash run.sh drive
    bash run.sh drive hold
    bash run.sh drive-feedback 7
    bash run.sh shot
    bash run.sh shot direct
    bash run.sh shot cushioned
    bash run.sh advance
    bash run.sh gather
    bash run.sh gather stable
    bash run.sh gather hold
    bash run.sh walk
    bash run.sh run
    bash run.sh crossover
    bash run.sh between
    bash run.sh advance-feedback

Find results under `$SW_OUT/O01`. The simulated trace is `trial/trajectory.npz` and the numerical check is `verification.json`. For shots inspect `evidence/check.json` and, where applicable, `evidence/landing.json`. Drills use `score.json`. Feedback also writes `policy-receipt.json`. These checks cover the specified simulations. Hardware remains untested.

Use `drive-control 7` to inspect closed-loop synthesis. Delayed ball poses adjust the right arm. After release, pelvis and joint history guide landing and recovery. There are 72 decisions. Some take seconds while simulation waits. Compare with `drive-control-arm 7` for arm-only updates. The high-level fixed control `bash run.sh drive-control-fixed 7` is an expected failure with a nonzero exit. The three groups share a reference, initial ball state, PD settings and net contact parameters. The drill notes explain the differences from the original `drive`.

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace "$SW_OUT/O01/drive-control-7/trial" right_ankle_pitch_joint 3443
    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace "$SW_OUT/O01/drive-control-7/trial" left_knee_joint 3966

Start with `drive`. A separate 1.32 s preparation simulation begins at rest. The main run continues from its result through walking, jogging, dribbling, catching, jumping, scoring and recovery. Code, planning and offline fits generate 500 Hz targets. Limited PD updates torque every 0.25 ms. Trace the right elbow target, actual angle and eight torque samples around release.

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace "$SW_OUT/O01/drive/trial" right_elbow_joint 3353

`drive hold` repeats the same start and holds the final target for six more seconds. The ball can rebound into the hand. Both tests retain the 21 checks.

`drive-feedback 7` rebuilds the baseline plan and uses nine sets of delayed ball poses to update right-arm targets during dribbling. A separate model predicts short movements in seconds of host time. Inspect command 1650 below. The drill notes cover calibration. `bash run.sh drive-fixed 7` uses the same ball-center offset. This control exceeded the cross-backend torque error threshold. Expect a nonzero exit and no task score.

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace "$SW_OUT/O01/drive-feedback-7/trial" right_elbow_joint 1650

With the original net, neither group passed any of 20 additional paired starts in full. Run `bash run.sh drive-net-feedback 5` and `bash run.sh drive-net-fixed 5` for the separate net sensitivity comparison. These include expected failures with nonzero exits. See the drill notes for scoring revisions.

After running `advance-feedback`, inspect the planned right shoulder angle, ball update and eight PD torques at 5.574 s.

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m harness.humanoid.actions trace "$SW_OUT/O01/advance-feedback/trial" right_shoulder_pitch_joint 2787

`shot cushioned` changes only the leg targets after release. Inspect foot loads in `evidence/landing.json`. The gather starts with walking, acceleration, dribbling and deceleration. The arms catch with targets fitted at 97 times while dynamics advance the ball. `gather stable` adds a wrist turn from 6.90 s. `gather hold` then repeats the final target for 12 s. The first `gather` passed the short test but lost the ball during an extended hold.

`bash run.sh advance-fixed` reuses the small initial offset from `advance-feedback` with no high-level ball corrections. The tested control lost the ball. After numerical verification the action scorer exits with code 1.
"""
    ).encode()
    checks = "".join(f"{sha256(files[n]).hexdigest()}  {n}\n" for n in sorted(files))
    files["SHA256SUMS"] = checks.encode()
    out.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=8) as zf:
        for name, data in sorted(files.items()):
            record = zipfile.ZipInfo(name, (2026, 12, 15, 0, 0, 0))
            record.create_system = 3
            record.external_attr = (0o100755 if name.endswith(".sh") else 0o100644) << 16
            zf.writestr(record, data, compress_type=zipfile.ZIP_DEFLATED, compresslevel=8)
    print(out, len(files), sha256(out.read_bytes()).hexdigest())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", type=Path)
    p.add_argument("assets", type=Path, help="original O01_command_timing/src")
    p.add_argument("archive", type=Path)
    a = p.parse_args()
    prepare(a.model, a.assets, a.archive)
