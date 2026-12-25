"""Build the headless FEM variants in separate, reproducible external trees."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import sys

WORLD = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORLD.parent))
from String_World.harness.cuda_build import dependency, flags_for

FEM = WORLD / "solvers/FEM"
PATCHES = FEM / "extensions/bimanual/patches"
VARIANTS = {
    "stock": ("SW_CS_RUN", []),
    "contact": ("SW_CS_RUN_CONTACT", ["contact_forces"]),
    "spring": ("SW_CS_RUN_SPRING", ["springs"]),
    "buckle": ("SW_CS_RUN_PATCHED", ["springs", "buckle_patched"]),
    "checkpoint": ("SW_CS_RUN_CKPT", ["springs", "ckpt"]),
}
DEPS = ("eigen", "json", "spdlog", "cuda-api-wrappers")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(root, variant):
    """Never apply patches to the retained snapshot or a user's working tree."""
    destination = root / variant
    _, patches = VARIANTS[variant]
    with tempfile.TemporaryDirectory(dir=root) as temp:
        stage = Path(temp)
        for name in ("app", "cmake", "ext", "src"):
            shutil.copytree(FEM / name, stage / name)
        shutil.copy2(FEM / "CMakeLists.txt", stage)
        for name in patches:
            folder = FEM / "extensions/measurements" if name == "contact_forces" else PATCHES
            subprocess.run(["patch", "--batch", "--fuzz=0", "-p1", "-i",
                            str(folder / (name + ".diff"))], cwd=stage, check=True)
        files = {str(p.relative_to(stage)): digest(p) for p in sorted(stage.rglob("*")) if p.is_file()}
        identity = {"variant": variant, "source": str(FEM), "patches": patches, "files": files}
        (stage / "source.json").write_text(json.dumps(identity, indent=2) + "\n")
        (stage / "asset").symlink_to(FEM / "asset", target_is_directory=True)
        if destination.exists():
            if (destination.is_symlink() or (destination / "asset").resolve() != FEM / "asset"
                    or not (destination / "source.json").is_file()
                    or json.loads((destination / "source.json").read_text()) != identity
                    or any(not (destination / path).is_file() or digest(destination / path) != checksum
                           for path, checksum in files.items())):
                raise ValueError(f"Source changed at {destination}. Choose a fresh --out.")
        else:
            stage.rename(destination)
    return destination


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    default = Path(os.environ.get("SW_OUT", WORLD.parents[1] / "String_World_runs")) / "build/fem"
    ap.add_argument("variants", nargs="+", choices=[*VARIANTS, "all"])
    ap.add_argument("--out", type=Path, default=default, help="Root for the external build trees")
    ap.add_argument("--deps", type=Path, help="Offline directory containing unpacked " + ", ".join(DEPS))
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--arch", type=int, help="Optional CUDA compute capability without the dot")
    ap.add_argument("--no-device-probe", action="store_true",
                    help="Configure for --arch without executing test binaries on the build host")
    ap.add_argument("--prepare", action="store_true", help="Check patch application without compiling")
    ap.add_argument("--reuse-device", action="store_true", help="Also build the single-process FEM segment driver")
    args = ap.parse_args()
    root = args.out.expanduser().resolve()
    if root.is_relative_to(WORLD.parent) or args.jobs < 1:
        ap.error("Choose an external output folder and at least one build job")
    root.mkdir(parents=True, exist_ok=True)
    flags = flags_for(args)
    if args.reuse_device:
        flags.append(f"-DCMAKE_PROJECT_contact_solver_INCLUDE={Path(__file__).with_name('segments.cmake').resolve()}")
    else:
        flags.append("-UCMAKE_PROJECT_contact_solver_INCLUDE")
    if not args.prepare:
        for dep in DEPS:
            src = dependency(root.parent / "sources", dep, args.deps)
            flags.append(f"-DFETCHCONTENT_SOURCE_DIR_{dep.upper()}={src}")
    for variant in (VARIANTS if "all" in args.variants else dict.fromkeys(args.variants)):
        src = prepare(root, variant)
        print(f"{variant} sources ready in {src}", flush=True)
        if args.prepare:
            continue
        build = src / "build/release"
        subprocess.run(["cmake", "-S", src, "-B", build, "-G", "Ninja", *flags], check=True)
        targets = ["cs_run", "cs_segments"] if args.reuse_device else ["cs_run"]
        subprocess.run(["cmake", "--build", build, "--target", *targets, "--parallel", str(args.jobs)],
                       check=True)
        binary = build / "cs_run"
        variable, _ = VARIANTS[variant]
        record = {"executable": str(binary), "sha256": digest(binary), "flags": flags}
        if args.reuse_device:
            record["segment_driver"] = {name: digest(path) for name, path in (
                ("cs_segments", build / "cs_segments"), ("segments.cpp", Path(__file__).with_name("segments.cpp")),
                ("segments.cmake", Path(__file__).with_name("segments.cmake")))}
        (src / "build.json").write_text(json.dumps(record, indent=2) + "\n")
        print(f"export {variable}={shlex.quote(str(binary))}", flush=True)


if __name__ == "__main__":
    main()
