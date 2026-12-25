"""Build AERO's coupled runner on Linux without writing to the solver snapshot."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

WORLD = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORLD.parent))
from String_World.harness.cuda_build import dependency, flags_for

AERO = WORLD / "solvers/AERO"
DEPS = ("eigen", "json", "spdlog", "fmt", "cccl")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(root):
    """Use the exact released assets, with GCC header fixes only in the build copy."""
    dest = root / "rig"
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        stage = Path(tmp)
        for name in ("app", "cmake", "ext", "src", "test"):
            shutil.copytree(AERO / name, stage / name)
        shutil.copy2(AERO / "CMakeLists.txt", stage)
        header = stage / "src/linsys/shell_factor.h"
        text = header.read_text()
        old = "explicit RefactorRule(Config c = {});"
        if text.count(old) != 1:
            raise ValueError("Review the GCC constructor adaptation against the current source")
        header.write_text(text.replace(old, "RefactorRule() : RefactorRule(Config{}) {}\n"
                                            "    explicit RefactorRule(Config c);"))
        # All translation units must include the same version of Thrust.
        for path in (stage / "src").rglob("*"):
            if path.suffix in {".h", ".cuh", ".cpp", ".cu"}:
                data = path.read_bytes()
                if b"#include <cccl/thrust/" in data:
                    path.write_bytes(data.replace(b"#include <cccl/thrust/", b"#include <thrust/"))
        config = stage / "CMakeLists.txt"
        block = ('include_directories(BEFORE "${CS_CCCL}/thrust" "${CS_CCCL}/cub" '
                 '"${CS_CCCL}/libcudacxx/include")\n')
        config.write_text(config.read_text().replace("add_subdirectory(src)", block + "add_subdirectory(src)"))
        identity = {str(p.relative_to(stage)): digest(p) for p in sorted(stage.rglob("*")) if p.is_file()}
        (stage / "source.json").write_text(json.dumps(identity, indent=2) + "\n")
        (stage / "asset").symlink_to(AERO / "asset", target_is_directory=True)
        if dest.exists():
            if (dest.is_symlink() or (dest / "asset").resolve() != AERO / "asset"
                    or not (dest / "source.json").is_file()
                    or json.loads((dest / "source.json").read_text()) != identity
                    or any(not (dest / name).is_file() or digest(dest / name) != sha
                           for name, sha in identity.items())):
                raise ValueError(f"Build inputs changed at {dest}. Choose a fresh output directory.")
        else:
            stage.rename(dest)
    return dest


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    default = Path(os.environ.get("SW_OUT", WORLD.parents[1] / "String_World_runs")) / "build/aero"
    ap.add_argument("--out", type=Path, default=default)
    ap.add_argument("--arch", type=int)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--no-device-probe", action="store_true")
    ap.add_argument("--deps", type=Path, help="Offline directory with " + ", ".join(DEPS))
    ap.add_argument("--prepare", action="store_true", help="Check source preparation without any download")
    args = ap.parse_args()
    root = args.out.expanduser().resolve()
    if root.is_relative_to(WORLD.parent) or args.jobs < 1:
        ap.error("Choose an external output folder and at least one build job")
    root.mkdir(parents=True, exist_ok=True)
    source = prepare(root)
    if args.prepare:
        return
    flags = flags_for(args)
    deps = {d: dependency(root.parent / "sources", d, args.deps) for d in DEPS}
    flags.append(f"-DCS_CCCL={deps.pop('cccl')}")
    fmt = root / "fmt"
    if fmt.is_symlink():
        raise ValueError(f"Unexpected link at {fmt}")
    if not fmt.exists():
        shutil.copytree(deps["fmt"], fmt)
    subprocess.run(["cmake", f"-DFMT_SRC={fmt}", "-P", source / "ext/patch_fmt.cmake"], check=True)
    deps["fmt"] = fmt
    flags.extend(f"-DFETCHCONTENT_SOURCE_DIR_{name.upper()}={path}" for name, path in deps.items())
    build = source / "build/release"
    subprocess.run(["cmake", "-S", source, "-B", build, "-G", "Ninja", *flags], check=True)
    subprocess.run(["cmake", "--build", build, "--target", "aero_run", "cs_run",
                    "--parallel", str(args.jobs)], check=True)
    executables = {t: digest(build / t) for t in ("aero_run", "cs_run")}
    (source / "build.json").write_text(json.dumps({"flags": flags, "sha256": executables}, indent=2) + "\n")


if __name__ == "__main__":
    main()
