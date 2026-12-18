"""Create task-owned configuration, never copy previous experiment outputs."""
from pathlib import Path
import shlex

from .io import atomic_json, read_json
from .transfer_gate import PROFILES

ROOT = Path(__file__).resolve().parents[1]


def create_task(destination, object_id, profile):
    if profile == "humanoid_short":
        from .humanoid.authoring import create
        return create(destination, object_id)
    target = Path(destination).resolve()
    if target == ROOT or ROOT in target.parents:
        raise ValueError("Create task workspaces outside the reusable harness directory")
    if profile not in PROFILES or not object_id.strip():
        raise ValueError("Declare a supported profile and object_id")
    if target.exists():
        raise ValueError("Task directory already exists; refusing to mix histories")
    policy = {"profile": profile}
    if profile != "reconstruction":
        policy["fit_datasets"] = []
    if profile in {"reconstruction", "human_object_transfer"}:
        policy.update(target={"dataset": None, "window_s": None}, boundary_tolerance_s=0)
    shared = read_json(ROOT / "setups/dual_hand_yam_box.json")
    policy["capture_setup_id"] = shared["capture_setup_id"]
    if profile == "human_object_transfer":
        policy["hand_count"] = shared["hand_count"]
        policy.update({key: shared[key] for key in ("physics_workflow", "require_mano_physics")})
    if profile in {"robot_manipulation", "human_object_transfer"}:
        policy["robot_setup_kind"] = shared["robot_setup_kind"]
    task = {"object_id": object_id, "objective": "", "mode": {
        "reconstruction": "reconstruction_4d", "physical_identification": "physics_fit",
        "robot_manipulation": "manipulation", "human_object_transfer": "interaction_transfer"}[profile],
        "deliverable_claims": [], "pipeline": policy,
        "constraints": {"raw_data": "read_only", "prior_task_outputs": "excluded"}}
    target.mkdir(parents=True, exist_ok=False)
    atomic_json(target / "task.json", task)
    atomic_json(target / "inputs.json", {"capture_setup_id": shared["capture_setup_id"],
                                         "datasets": [], "calibrations": [], "public_assets": []})
    atomic_json(target / "runtime.json", {"python_executable": None, "backend": "mujoco", "device": None,
                                         "model_weights": [], "asset_paths": []})
    (target / ".agents").symlink_to(ROOT / ".agents", target_is_directory=True)
    (target / ".codex").mkdir()
    (target / ".codex/agents").symlink_to(ROOT / ".codex/agents", target_is_directory=True)
    (target / "docs").symlink_to(ROOT / "docs", target_is_directory=True)
    (target / "harness.sh").write_text("#!/usr/bin/env bash\nset -euo pipefail\nexec bash " +
                                      shlex.quote(str(ROOT / "harness.sh")) + ' "$@"\n')
    (target / "AGENTS.md").write_text(
        "# 当前任务\n\n先读 " + str(ROOT / "AGENTS.md") + "，再读 TASK.md、task.json、inputs.json、runtime.json。\n"
        "所有任务产物写入本目录；不要修改共享 harness、读取其他任务产物或继承它们的结论。\n"
        "研究、实验安排和恢复由 Main 自主决定；Context 与历史查询可选，不自动继承旧计划。\n"
        "正式实验、冻结和验收使用共享契约所需配置与记录；配置未完成不代表已拟合或验收通过。\n")
    (target / "TASK.md").write_text(
        "# 从零开始的任务\n\n按用户指定的物体与目标填写 task.json。\n\n"
        "1. 默认同一套 cam1/cam2/head 的 RGB、左 IR、右 IR 人类数据；在 inputs.json 登记原始数据、适用标定和公开资产。\n"
        "核查流配置、同步和外参；安装变化或核验失败时重新标定。已有深度仅在来源与坐标对齐有效时使用。\n"
        "2. 审核素材后选择目标窗口、拟合事件与留出用途，补齐 pipeline 和 deliverable_claims。\n"
        "3. runtime.json 记录复用的环境与资源；选择解释器后设置 H4D_PYTHON。它是记录，不自动配置运行时。\n"
        "4. 在正式实验或验收需要时执行 bash harness.sh init research task.json；实际目标/约束和科学绑定变更用原接口更新，不要求日常方法选择逐条 steer。\n"
        "默认联合几何4D后估计物理初值，直接以 YAM box＋Sharpa 探索动作与参数，选定模型后固定版本整段验证；不要求独立拟合视频或MANO物理完成。\n"
        "在本文件简短转录示教的任务目标、必要折叠/拓扑关系与最终形态，区分用户要求、观测和不确定解释；双手分工、抓点、手型、路径与时序默认自由。\n"
        "5. 按 docs/PIPELINE.md 推进。runs/、重建、参数、日志和视频均写在本任务目录。\n\n"
        "此脚手架仅隔离目录和上下文，不限制操作系统对其他目录的读取权限。严格盲测需单独配置只读挂载/容器。\n")
    return {"status": "NEEDS_TASK_INPUTS", "directory": str(target), "profile": profile,
            "next": "Fill task.json/inputs.json/runtime.json, then init research task.json",
            "filesystem_sandbox": False}
