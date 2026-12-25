"""Create a task workspace with the shared scaffold, then add Claude Code entry points."""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
from harness.io import atomic_json  # noqa: E402
from harness.scaffold import create_task  # noqa: E402
from harness.transfer_gate import PROFILES  # noqa: E402


def add_claude(target):
    target = Path(target)
    (target / ".claude").mkdir()
    (target / ".claude/skills").symlink_to(ROOT / ".agents/skills", target_is_directory=True)
    # No bundled inactive roles; keep the public directory for user-defined agents.
    (target / ".claude/agents").mkdir()
    # Shared docs/skills resolve into the harness; allow reading them without per-file prompts.
    atomic_json(target / ".claude/settings.json", {"permissions": {"additionalDirectories": [str(ROOT)]}})
    shared = [ROOT / "AGENTS.md", HERE / "CLAUDE.md"]
    # External imports load only after a one-time interactive approval; the text covers -p and declined imports.
    (target / "CLAUDE.md").write_text(
        "# Current task (Claude Code)\n\n@AGENTS.md\n\n" + "".join("@" + str(p) + "\n\n" for p in shared) +
        "If either shared file is absent from context, use Read to open it before starting. This can happen in headless mode or after declining an external import.\n" +
        "".join("- " + str(p) + "\n" for p in shared))


def main(argv=None):
    p = argparse.ArgumentParser(description="Create a Claude Code task workspace outside the harness")
    p.add_argument("directory")
    p.add_argument("--object-id", required=True)
    p.add_argument("--profile", choices=sorted(PROFILES), default="human_object_transfer")
    args = p.parse_args(argv)
    try:
        result = create_task(args.directory, args.object_id, args.profile)
        add_claude(result["directory"])
    except ValueError as exc:
        print(json.dumps({"status": "ERROR", "error": str(exc)}, ensure_ascii=False))
        return 2
    result["agent"] = "claude_code"
    result["start"] = "cd " + result["directory"] + " && claude"
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
