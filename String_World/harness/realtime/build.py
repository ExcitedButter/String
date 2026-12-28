"""Build a 30 Hz extension against the matching external release build."""
import argparse
import concurrent.futures
import json
import os
from pathlib import Path
import shlex
import subprocess

WORLD = Path(__file__).resolve().parents[2]
SOURCE = WORLD / "solvers/realtime"
SHELL = SOURCE / "shell"
AIR = SOURCE / "air"


def build(stock, out, jobs=1):
    """Reuse the solver's precision, ABI, include paths and CUDA architecture."""
    stock = stock.resolve(strict=True)
    root = stock.parent
    if stock.name not in ("cs_run", "aero_run") or not stock.is_file():
        raise ValueError("Expected the stock FEM cs_run or AERO aero_run executable")
    coupled = stock.name == "aero_run"
    entries = json.loads((root / "compile_commands.json").read_text())
    step, = (r for r in entries if r["file"].endswith("/src/solver/stepper.cu"))
    cmd = shlex.split(step["command"])
    if "-DCS_USE_DOUBLE" not in cmd or "-DNDEBUG" not in cmd:
        raise ValueError("Use the double precision release build")
    # Our CUDA calls across translation units are host calls. No separate device link.
    flags = [v for v in cmd[:cmd.index("-c")] if not v.startswith("-rdc=")]
    flags += ["-I" + str(Path(step["file"]).parents[2] / "ext"), f"-I{SHELL}", "--threads=2"]
    cuda = Path(cmd[0]).resolve(strict=True).parents[1] / "lib64"
    sources = [SHELL / "linear.cu", SHELL / "ccd.cu"]
    libs = ["cs_device", "cs_host", "spdlog", "HouGeoIO", "HouJson", "cnpy"]
    if coupled:
        sources.insert(0, AIR / "main.cu")
        sources.extend(AIR / f for f in ("interface.cu", "flow.cu", "air.cu", "axis.cpp"))
        flags += ["-DCOUPLED_SHELL", f"-I{AIR}", "-lineinfo"]
        walls, = (r for r in entries if r["file"].endswith("/air/walls.cu"))
        includes = [v for v in shlex.split(walls["command"]) if v.startswith("-I") and v not in flags]
        libs += ["cusolver", "cublas", "cufft", "aero_couple", "fmt", "air", "air_facade",
                 "cusparse", "nvJitLink", "cupti"]
    else:
        sources.insert(0, SHELL / "shuffle.cu")
    out = out.resolve()
    if out.is_relative_to(WORLD.parent) or out.is_relative_to(root):
        raise ValueError("Use a separate build directory outside the checkout and stock build")
    if jobs < 1:
        raise ValueError("Expected at least one compile job")
    out.mkdir(parents=True, exist_ok=False)

    def compile_one(source):
        obj = out / f"{source.stem}.o"
        opts = flags
        if source.name == "interface.cu":
            opts = [*flags, *includes]
        elif source.suffix == ".cpp":
            opts = ["c++", "-O3", "-std=c++20", "-ffp-contract=off",
                    *(v for v in flags if v.startswith("-I"))]
        subprocess.run([*opts, "-c", source, "-o", obj], cwd=root, check=True)
        return obj

    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        objects = list(pool.map(compile_one, sources))
    binary = out / ("paper_plane" if coupled else "shuffle")
    subprocess.run(["c++", "-O3", *objects, "-o", binary, "-L.", f"-L{cuda}",
                    f"-Wl,-rpath,{cuda}", f"-L{cuda}/stubs", "-Wl,--start-group",
                    *["-l" + name for name in libs], "-Wl,--end-group",
                    "-lz", "-lcuda", "-lcudart", "-ldl", "-lpthread"], cwd=root, check=True)
    return binary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stock", type=Path, default=os.getenv("SW_CS_RUN"),
                        help="stock cs_run or aero_run (defaults to SW_CS_RUN)")
    parser.add_argument("--out", type=Path, required=True, help="fresh external build directory")
    parser.add_argument("--jobs", type=int, default=1, help="concurrent translation units (default 1)")
    args = parser.parse_args()
    if not args.stock:
        parser.error("Set SW_CS_RUN or pass --stock")
    print(build(args.stock, args.out, args.jobs))
