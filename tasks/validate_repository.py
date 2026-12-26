"""Check the four source areas, pinned snapshots, experience and local links."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]
AREAS = ("Rendering", "String_Agent", "String_World", "tasks")
PIN = "7dd1aac672ec81b0f0a1e8e5fcbd46b194bf9827"
SOLVER_INDEX = "f3bc19289d3c184c2f2f3426634489904eb2cbaf7f5e0db1b3c92dd6fb433462"
SOLVER_SOURCE = "b5b12364a74f46ce6beb13478ba4fce52fd3bff5c8b6c24fd5df81b43be1b547"
RENDER_INDEX = "b7668a7bc822dc931ff186fdb137f273ad8e113a1ac87d63bc08ab8b6017ebe1"
REPLAYS = ("box", "bread", "cloth", "cell_culture", "rope", "shoelace", "shuffle")


def check(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def verify_file(path, digest, length=None):
    check(path.is_file() and not path.is_symlink() and path.resolve().is_relative_to(ROOT),
          f"Missing or redirected source file {path}")
    check(length is None or path.stat().st_size == length, f"Size changed for {path}")
    h = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            h.update(chunk)
    check(h.hexdigest() == digest, f"SHA-256 mismatch for {path}")


def repository_files(root, areas, suffix):
    """Include tracked files and new source, skipping ignored runs and local archives."""
    if (root / ".git").exists():
        files = subprocess.check_output([
            "git", "-C", str(root), "ls-files", "-z", "--cached", "--others",
            "--exclude-standard", "--", *areas,
        ])
        ending = os.fsencode(suffix)
        return sorted(root / os.fsdecode(name) for name in files.split(b"\0")
                      if name and name.endswith(ending))
    return sorted(p for area in areas for p in (root / area).rglob("*" + suffix)
                  if p.is_file() and (not p.is_symlink() or p.resolve().is_relative_to(root)))


def verify_solvers():
    world = ROOT / "String_World"
    solver = world / "solvers"
    index = solver / "String_World-solver-files.json"
    metadata = solver / "String_World-source.json"
    verify_file(index, SOLVER_INDEX)
    verify_file(metadata, SOLVER_SOURCE)
    snapshot = read(index)
    check(read(metadata)["commit"] == snapshot["commit"] == PIN, "Solver revision changed")
    expected = set()
    for row in snapshot["files"]:
        path = solver / row["path"]
        verify_file(path, row["sha256"], row["bytes"])
        expected.add(path)
    check(len(expected) == len(snapshot["files"]) == 1477, "Incomplete upstream solver tree")
    if (ROOT / ".git").exists():
        tracked = subprocess.check_output(["git", "-C", str(ROOT), "ls-files", "--", "String_World"],
                                          text=True).splitlines()
        missing = expected - {ROOT / name for name in tracked}
        check(not missing, f"Missing tracked solver files {sorted(missing)[:5]}")
        extensions = ("solvers/FEM/extensions/", "solvers/MPM/extensions/", "solvers/realtime/", "solvers/reduced_cpu/",
                      "solvers/mujoco/", "sensors/audio/", "sensors/tactile/", "harness/fem/",
                      "harness/adapters/", "harness/aero/", "harness/mpm/", "harness/measurements/", "harness/self_evolution/")
        support = {"paths.py", "env.sh", "harness.sh", "AGENTS.md", "README.md", "harness/README.md",
                   "harness/__init__.py", "harness/__main__.py", "harness/cuda_build.py", "sensors/README.md",
                   "solvers/String_World-source.json", "solvers/String_World-solver-files.json"}
        for path in set(repository_files(ROOT, ("String_World",), "")) - expected:
            relative = path.relative_to(world).as_posix()
            check(relative in support or relative.startswith(extensions),
                  f"Unexpected simulator file {relative}")
    return expected


def verify_rendering():
    index = ROOT / "Rendering/SOURCE_SHA256SUMS"
    verify_file(index, RENDER_INDEX)
    sources = set()
    for line in index.read_text().splitlines():
        digest, name = line.split("  ", 1)
        path = index.parent / name
        verify_file(path, digest)
        sources.add(path)
    check(len(sources) == 184, "Incomplete rendering source archive")
    return sources


def verify_experience():
    sys.path.insert(0, str(ROOT / "String_Agent"))
    from harness.schema_store import load_schema_collection
    downloads = read(ROOT / "tasks/downloads.json")
    check(downloads["repository"] == "ExcitedButter/String", "Unexpected data source")
    check(set(downloads["cases"]) == set(REPLAYS), "Changed replay inventory")
    counts = {}
    for name in REPLAYS:
        task = ROOT / "tasks/daily_life" / name
        records = task / "experience"
        events = read(records / "event-index.json")
        schemas = load_schema_collection(records / "schemas")["schemas"]
        check(not (records / "schemas.json").exists(), f"Duplicate schema file in {name}")
        check(len(list((records / "schemas").glob("*.json"))) == len(schemas),
              f"Incomplete schema index for {name}")
        frames = read(task / "replay/frames.json")
        manifest = read(task / "replay/manifest.json")
        check(len(frames) == manifest["frames"] == 900 and manifest["fps"] == 30
              and not manifest["dynamics_enabled"], f"Replay semantics changed for {name}")
        for row in events.values():
            verify_file(records / row["path"], row["sha256"])
        counts[name] = dict(events=len(events), schemas=len(schemas), display_frames=len(frames))
    totals = {key: sum(item[key] for item in counts.values()) for key in ("events", "schemas")}
    check(totals == {"events": 105, "schemas": 41}, f"Experience count changed {totals}")
    subprocess.run([sys.executable, "-B", str(ROOT / "tasks/verify_experience.py")], check=True)
    return dict(objects=counts, **totals)


def check_links(ignored):
    docs = set(repository_files(ROOT, (*AREAS, "docs"), ".md")) | set(ROOT.glob("*.md"))
    problems = []
    for path in sorted(docs - ignored):
        text = path.read_text(encoding="utf-8")
        links = re.findall(r"\]\(([^)]+)\)", text)
        links += re.findall(r'<(?:a|img)\s[^>]*?(?:href|src)="([^"]+)"', text)
        for link in links:
            if "://" in link or link.startswith(("#", "mailto:", "data:")):
                continue
            target = path.parent / unquote(link.partition("#")[0])
            if not target.exists() or not target.resolve().is_relative_to(ROOT):
                problems.append(f"{path.relative_to(ROOT)} -> {link}")
    check(not problems, "Unresolved local links\n" + "\n".join(problems))
    return len(docs - ignored)


def main():
    actual = {p.name for p in ROOT.iterdir() if p.is_dir() and not p.name.startswith(".")}
    check(actual == set(AREAS) | {"docs"}, f"Unexpected repository layout {sorted(actual)}")
    sources = verify_solvers()
    archive = verify_rendering()
    counts = verify_experience()
    documents = check_links(sources | archive)
    print(json.dumps(dict(passed=True, folders=sorted(actual), solver_commit=PIN,
                          source_snapshots_verified=len(archive), solver_files_verified=len(sources),
                          documents_checked=documents, **counts)))


if __name__ == "__main__":
    main()
