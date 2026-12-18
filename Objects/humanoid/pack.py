"""Create a portable O01 source bundle with the static model. No run directories."""

from pathlib import Path
from hashlib import sha256
import argparse, json, zipfile

ROOT = Path(__file__).resolve().parents[2]


def prepare(model, assets, out):
    if out.resolve().is_relative_to(ROOT):
        raise ValueError("Use an external archive")
    if out.suffix != ".zip":
        raise ValueError("Supply a .zip output")
    sources = ROOT / "Objects/humanoid_shot"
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
                "h4d/**/*.py",
                "h4d/humanoid/session.mjs",
                "h4d/humanoid/feedback/sensor.mjs",
                "h4d/humanoid/feedback/whole_body.mjs",
                "harness.sh",
                "pyproject.toml",
                "docs/HUMANOID.md",
                "registry/capabilities.json",
                "setups/unitree_g1_w02.json",
                "tests/test_humanoid.py",
                "tests/test_humanoid_feedback.py",
                "tests/test_humanoid_whole_body.py",
                "tests/test_humanoid_actions.py",
                "tests/test_humanoid_authoring.py",
                "setups/dual_hand_yam_box.json",
            ],
        ),
        ("String_World", ["Robotics/session.mjs"]),
        (
            "Objects/humanoid",
            [
                "*.md",
                "*.sh",
                "pack.py",
                "O01_basketball/*.json",
                "O01_basketball/*.py",
                "O01_basketball/*.md",
                "O01_olympics/*.json",
                "O01_olympics/*.py",
                "O01_olympics/*.md",
            ],
        ),
        ("Objects/humanoid_shot", ["*.py", "*.cjs", "*.md", "*.html", "*.json", "references/ankle/*"]),
    ):
        for pattern in patterns:
            paths = sorted((ROOT / prefix).glob(pattern))
            if not paths:
                raise FileNotFoundError(prefix + "/" + pattern)
            for p in paths:
                add(p)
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
        b'#!/usr/bin/env bash\nset -eu\ncd "$(dirname "$0")"\nexec bash Objects/humanoid/basketball.sh "$@"\n'
    )
    files["README.md"] = (
        """# String World · O01

包含 [Humanoid harness](String_Agent/docs/HUMANOID.md)、[篮球动作与反馈实验](Objects/humanoid/README.md)、静态 G1 + 双 W02 模型与控制参数。可离线重新生成动作并做双后端数值复核。保留原有来源和许可证。包内含模型、控制源码和拟合参数。部分换手和投篮修正细到单个采样点。各次仿真自行生成指令和状态。详见[运球说明](Objects/humanoid/O01_basketball/README.md)与[投篮说明](Objects/humanoid_shot/README.md)。

使用 Python 3.11、NumPy 2.4.6、SciPy 1.17.1、PyYAML、MuJoCo 3.7.0、Node.js 和 @mujoco/mujoco 3.7.0。原任务在 Node.js 18.19.1 上生成。将 MJ_WASM 设为已安装的 JavaScript 包目录。将 H4D_PYTHON 设为 Python 解释器绝对路径。将 SW_OUT 设为包外的结果目录。运行前核对 SHA256SUMS。仿真在模型的唯一初态开始，每个动作单独运行。

[篮球 Olympics](Objects/humanoid/O01_olympics/README.md) 含三项分解、一条连续进攻和一条原创 37 号防守的一对一。按 500 Hz 生成 71 轴关节目标，使用限幅 PD。最后一项还以 142 列指令在同一球场复算。源码包保留静态模型与生成参数，必须另行安装上述依赖。

    sha256sum -c SHA256SUMS
    bash run.sh olympics all
    bash run.sh olympics verify "$SW_OUT/O01/olympics/all"

单独运行 29 轴运球反馈示例时，代码规划步态与接触，前九拍根据延迟球位姿同时修正双腿、腰和双臂。随后双手收球、起跳投篮、着地并恢复平衡。使用 71 轴限幅 PD，没有调用 SONIC、Metaphor 或策略网络。此版本使用离线预测。

    sha256sum -c SHA256SUMS
    bash run.sh drive-coupled 42
    bash String_Agent/harness.sh humanoid trace "$SW_OUT/O01/drive-coupled-42/trial" left_shoulder_yaw_joint 1379

从零新建人形短任务时使用独立入口。默认关节表为 G1 与双 W02，支持 --rig 替换。未指定场景时只会创建草稿。请按草稿中的 TASK.md 提供含唯一 home 初态的独立 MJCF。篮球用的 O01-B.xml 仍需要任务代码初始化。

    bash String_Agent/harness.sh humanoid new "$SW_OUT/example" --task-id example
    bash String_Agent/harness.sh humanoid --help

第六拍中，2.694 秒的球位姿参与了 2.758 秒的左肩目标计算。示例球位为开发用，另有 50 号通过以及 7 号数值核对未过。详见 [29 轴运球](Objects/humanoid/O01_basketball/README.md#o01drive-coupled-29-轴运球反馈)。

同一入口还支持以下配置。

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

每次输出位置在 SW_OUT 下的 O01 子目录。trial/trajectory.npz 包含本次仿真轨迹。verification.json 对应仿真复核。投篮查看 evidence/check.json 和 evidence/landing.json，运球查看 score.json。反馈生成还会写入 policy-receipt.json。软件测试覆盖这些指定工况，不含真实硬件验证。

用 `drive-control 7` 查看完整闭环合成。程序根据延迟的球位姿更新右臂，出手后根据骨盆与关节读数决定落地与站稳动作。共 72 个决策，实际计算最长需要数秒。仿真在计算期间等待。对照 `drive-control-arm 7` 只修改右臂。运行 `bash run.sh drive-control-fixed 7` 可检查关闭所有上层反馈的失败例，预期返回非零状态。三组共享参考、初始球位、PD 与网绳接触配置，和原始 `drive` 的差别见任务说明。

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$SW_OUT/O01/drive-control-7/trial" right_ankle_pitch_joint 3443
    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$SW_OUT/O01/drive-control-7/trial" left_knee_joint 3966

推荐从 `drive` 开始。独立的 1.32 秒准备仿真从静止计算初态。主仿真中走跑运球、收球、起跳、穿网与站稳连续完成。目标角由代码、轨迹规划和离线拟合参数生成。没有调用 SONIC、Metaphor 或训练策略。在 500 Hz 位置目标下，限幅 PD 每 0.25 毫秒更新力矩。用以下命令查看覆盖出手时刻的右肘目标、实际角度以及八次力矩响应。

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$SW_OUT/O01/drive/trial" right_elbow_joint 3353

`drive hold` 在相同初态下重新运行，随后保持最后的目标 6 秒。篮球依然可以弹回并与右手接触。主任务与复验都要通过 21 项检查。

`drive-feedback 7` 重新生成基础计划，再使用 9 组延迟球位姿更新运球期间的右臂目标。控制器在独立的动力学模型上做短时预测，主机一次求解需要几秒。用下面的命令检查第 1650 条动作。标定方法和算法见 Objects/humanoid/O01_basketball/README.md。对照入口 `bash run.sh drive-fixed 7` 使用相同的初始球心偏差。已测固定组的跨后端力矩误差超限，预期以非零状态退出，不计入任务评分。

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$SW_OUT/O01/drive-feedback-7/trial" right_elbow_joint 1650

原网绳下另测了 20 对初态，两组都没有完整通过。用 `bash run.sh drive-net-feedback 5` 和 `bash run.sh drive-net-fixed 5` 可运行单独的网绳敏感性测试。这是含失败案例的材料对照，预计会返回非零状态。具体范围和评分修订见 Objects/humanoid/O01_basketball/README.md。

要检查 5.574 秒右肩的计划角、球位修正和连续 8 次 PD 力矩，请在上面的反馈试验完成后运行

    PYTHONPATH="$PWD/String_Agent" "$H4D_PYTHON" -B -m h4d.humanoid.actions trace "$SW_OUT/O01/advance-feedback/trial" right_shoulder_pitch_joint 2787

`shot cushioned` 从新编译的定时指令出发，只调整出手后两腿的目标。可在 `evidence/landing.json` 查看双脚接触力。投篮、收球和走跑变速各有三种运行配置。`gather` 在同一次仿真内执行慢走、加速运球、减速和双手持球。双臂的收球指令由 97 个拟合控制点生成，球的位置随动力学演化。推荐 `gather stable` 在 6.90 秒后增加双臂转腕，`gather hold` 接着用相同目标继续积分 12 秒。初版 `gather` 的短任务通过，但无法长期持球。

可用 `bash run.sh advance-fixed` 复现与 advance-feedback 相同的小幅初态偏移，关闭上层球位修正。所测固定组丢球，数值复核完成后任务评分退出码为 1。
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
