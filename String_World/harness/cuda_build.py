"""Shared, out-of-tree configuration for the headless CUDA solvers."""
import hashlib
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tarfile
import tempfile
from urllib.request import urlopen

GITHUB = "https://codeload.github.com/{}/tar.gz/refs/tags/{}"
# Repository tags in the two original ext/CMakeLists.txt files. CCCL supplies
# thrust::no_init for AERO on toolkits predating the new resize overload.
ARCHIVES = {
    "eigen": ("https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz",
              "8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72"),
    "json": (GITHUB.format("nlohmann/json", "v3.11.3"),
             "0d8ef5af7f9794e3263480193c491549b2ba6cc74bb018906202ada498a79406"),
    "spdlog": (GITHUB.format("gabime/spdlog", "v1.14.1"),
               "1586508029a7d0670dfcb2d97575dcdc242d3868a259742b69f100801ab4e16b"),
    "cuda-api-wrappers": (GITHUB.format("eyalroz/cuda-api-wrappers", "v0.8.2-b1"),
                          "63a22a25545057a04e972399612c49daedf7160b0946e131056a2832337b6c28"),
    "fmt": (GITHUB.format("fmtlib/fmt", "10.2.1"),
            "1250e4cc58bf06ee631567523f48848dc4596133e163f02615c97f78bab6c811"),
    "cccl": (GITHUB.format("NVIDIA/cccl", "v3.4.0"),
             "f566ac36e2e4e9f8b85122baa131e445113b6c1b4d395c94944fe9037b2a6352"),
}


def dependency(root, name, offline=None):
    """Respect caller-supplied offline sources and never patch them in place."""
    if offline:
        path = (offline / name).resolve()
        if not (path / "CMakeLists.txt").is_file():
            raise ValueError(f"Missing dependency source at {path}")
        return path
    url, sha = ARCHIVES[name]
    root.mkdir(parents=True, exist_ok=True)
    target = root / (name + "-" + sha[:16])
    if target.is_symlink():
        raise ValueError(f"Unexpected link at {target}")
    if not target.is_dir():
        with tempfile.TemporaryDirectory(dir=root) as tmp:
            archive = Path(tmp) / "source.tar.gz"
            with urlopen(url, timeout=120) as response, archive.open("wb") as out:
                shutil.copyfileobj(response, out)
            if hashlib.sha256(archive.read_bytes()).hexdigest() != sha:
                raise ValueError(f"Unexpected source archive for {name}")
            with tarfile.open(archive, "r:gz") as source:
                source.extractall(Path(tmp) / "src", filter="data")
            folder, = (Path(tmp) / "src").iterdir()
            if not (folder / "CMakeLists.txt").is_file():
                raise ValueError(f"Invalid source archive for {name}")
            try:
                folder.rename(target)
            except OSError:
                if not target.is_dir():
                    raise
    return target.resolve()


def flags_for(args):
    flags = ["-DCMAKE_BUILD_TYPE=Release", "-DCS_ENABLE_GUI=OFF", "-DCS_USE_DOUBLE=ON"]
    if args.arch:
        flags += [f"-DCUDA_ARCHS=compute_{args.arch}", f"-DCMAKE_CUDA_ARCHITECTURES={args.arch}"]
    if args.no_device_probe:
        if not args.arch:
            raise ValueError("--no-device-probe requires an explicit --arch")
        # Compile-only CMake tests omit the Linux multiarch search directory.
        flags.append("-DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY")
        compiler = shutil.which(os.environ.get("CUDACXX", "nvcc"))
        if compiler:
            toolkit = Path(compiler).resolve().parents[1]
            for lib in (toolkit / "lib64", toolkit / "lib"):
                if (lib / "libcudadevrt.a").is_file():
                    flags.append(f"-DCMAKE_EXE_LINKER_FLAGS=-L{shlex.quote(str(lib))}")
                    break
        arch = subprocess.run([os.environ.get("CXX", "c++"), "-print-multiarch"],
                              capture_output=True, text=True).stdout.strip()
        if arch and Path("/usr/lib", arch).is_dir():
            flags.append(f"-DCMAKE_LIBRARY_PATH=/usr/lib/{arch}")
    return flags
