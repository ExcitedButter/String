"""Check the Claude Code adapter; the scaffold smoke test writes only under --out."""
import argparse
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
from scaffold_claude import main as scaffold  # noqa: E402


def check_scaffold(out, problems):
    task = out / "task"
    if scaffold([str(task), "--object-id", "validation_object"]) != 0:
        problems.append("scaffold_claude failed")
        return
    for rel in (".claude/skills/verify-stage/SKILL.md", "docs/PIPELINE.md",
                "AGENTS.md", "task.json", ".claude/settings.json"):
        if not (task / rel).exists():
            problems.append("Task workspace missing: " + rel)
    agents = task / ".claude/agents"
    if not agents.is_dir() or agents.is_symlink() or list(agents.iterdir()):
        problems.append("Expected an empty user-owned .claude/agents directory")
    skills = ROOT / ".agents/skills"
    for source in sorted(skills.glob("*/SKILL.md")):
        linked = task / ".claude/skills" / source.relative_to(skills)
        if not linked.is_file() or linked.resolve() != source.resolve():
            problems.append("Shared skill does not resolve: " + str(source.relative_to(skills)))
    refs = re.findall(r"^@(\S+)$", (task / "CLAUDE.md").read_text(), re.M)
    if set(refs) != {"AGENTS.md", str(ROOT / "AGENTS.md"), str(HERE / "CLAUDE.md")}:
        problems.append("CLAUDE.md is missing required Main imports")
    for ref in refs:
        if not (task / ref).exists():
            problems.append("CLAUDE.md import does not resolve: " + ref)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    out = Path(parser.parse_args().out).resolve()
    if out == ROOT or ROOT in out.parents or out.exists():
        parser.error("Use a new output directory outside the harness")
    out.mkdir(parents=True)
    problems = []
    check_scaffold(out, problems)
    receipt = {"status": "FAIL" if problems else "PASS", "problems": problems,
               "scope": "Adapter files and scaffold layout; does not start Claude Code or run research"}
    (out / "validation_claude.json").write_text(json.dumps(receipt, ensure_ascii=False, indent=2) + "\n")
    print(receipt)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
