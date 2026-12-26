"""Dependency profiles shared by the task launcher. All installations are external."""
from dataclasses import dataclass
import json
import os
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "String_World"
FEM = WORLD / "solvers/FEM"
MPM = WORLD / "solvers/MPM"
PLANE = WORLD / "solvers/AERO/tool/plane"
NUMERIC = {"numpy": "2.4.6", "scipy": "1.17.1"}
PINS = {
    "numeric": NUMERIC,
    "film": {"numpy": NUMERIC["numpy"]},
    "aero": {"numpy": "2.5.3", "scipy": "1.18.1", "trimesh": "5.1.1"},
    "recording": {"numpy": NUMERIC["numpy"], "mujoco": "3.3.7"},
    "robot": {**NUMERIC, "mujoco": "3.7.0"},
    "touch": {"numpy": "2.5.2", "scipy": "1.18.1", "mujoco": "4.0.1"},
    "filament": {"numpy": "1.26.4", "scipy": "1.15.3", "pybind11": "3.1.0"},
    "mpm": {**NUMERIC, "warp-lang": "1.16.0", "torch": "2.13.0", "h5py": "3.16.0",
            "scikit-image": "0.26.0", "newton": "1.5.1"},
    "fem": {**NUMERIC, "warp-lang": "1.17.0", "newton": "1.6.0"},
}
BINARY = {"stock": "SW_CS_RUN", "contact": "SW_CS_RUN_CONTACT", "spring": "SW_CS_RUN_SPRING",
          "buckle": "SW_CS_RUN_PATCHED", "checkpoint": "SW_CS_RUN_CKPT"}
VERSION_PROBE = """import sys,json,importlib.metadata as m
def version(pkg):
    try: return m.version(pkg)
    except m.PackageNotFoundError: return None
print(json.dumps(dict(python=sys.version.split()[0], packages={p:version(p) for p in sys.argv[1:]})))
"""


def external(path):
    path = Path(path).expanduser().resolve()
    if path.is_relative_to(ROOT):
        raise ValueError(f"Choose an external work directory instead of {path}")
    return path


def run(command, env, **kwargs):
    return subprocess.run(list(map(str, command)), cwd=ROOT, env=env, check=True, **kwargs)


def check_models(folder):
    """Verify the same upstream Git blobs without importing browser tooling or fetching anything."""
    lock = json.loads((ROOT / "tasks/daily_life/robot_arm_lab/upstream.json").read_text())
    for model in lock["models"].values():
        for name, digest in model["blobs"].items():
            path = folder / model["directory"] / name
            data = path.read_bytes()
            actual = hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest()
            if actual != digest:
                raise ValueError(f"Model input changed {path}")


@dataclass(frozen=True)
class Runtime:
    base: Path
    profile: str
    build: str | None = None
    extra: str | None = None

    @property
    def python_version(self):
        return "3.12" if self.profile in {"aero", "touch"} else "3.11"

    @property
    def venv(self):
        return self.base / "envs" / self.profile

    @property
    def python(self):
        if (self.venv / "bin/python").is_file():
            return str(self.venv / "bin/python")
        return os.environ.get("SW_PY") or sys.executable

    @property
    def shared(self):
        return self.base / "dependencies"

    def environment(self, work):
        env = os.environ.copy()
        if work.resolve().is_relative_to(ROOT):
            raise ValueError("Set SW_OUT to an external task directory")
        py = self.python
        build = self.base / "build/fem"
        env.update(SW_REPO=str(ROOT), SW_SOLVER=str(WORLD), SW_OUT=str(work),
                   SW_FEM_OUTPUT=str(work / "fem"), SW_PY=py, H4D_PYTHON=py, PYTHON_EXE=py,
                   PYTHONDONTWRITEBYTECODE="1", PYTHONNOUSERSITE="1", PYTHONUNBUFFERED="1",
                   PYTHONPATH=str(ROOT) + os.pathsep + str(ROOT / "String_Agent"),
                   PATH=str(Path(py).parent) + os.pathsep + env.get("PATH", ""),
                   OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1",
                   NUMEXPR_NUM_THREADS="1", WARP_CACHE_PATH=str(self.base / "cache/warp"))
        for name in ("PYTHONOPTIMIZE", "CPT_ROOT", "CC_ROOT0", "O01_MODEL", "STRING_WORLD_FEM", "POUR_OUT"):
            env.pop(name, None)
        for name in tuple(env):
            if name.startswith("SW_") and name.endswith("_DIR"):
                env.pop(name)
        env.setdefault("SW_SHARPA_WAVE", str(self.shared / "sharpa-urdf-usd-xml/wave_01"))
        env.setdefault("MJ_WASM", str(self.shared / "mujoco-3.7.0"))
        env.setdefault("SW_ARM_ASSETS", str(self.shared / "robot_arm_lab"))
        env.setdefault("SW_SPRING_SRC", str(build / "spring"))
        for variant, var in BINARY.items():
            src = Path(env["SW_SPRING_SRC"]) if variant == "spring" else build / variant
            binary = src / "build/release/cs_run"
            if variant == "stock" and not binary.exists() and (FEM / "build/release/cs_run").is_file():
                binary = FEM / "build/release/cs_run"
            env.setdefault(var, str(binary))
        env.setdefault("SW_AERO_RUN", str(self.base / "build/aero/rig/build/release/aero_run"))
        if self.build or self.profile in {"mpm", "aero"}:
            env.setdefault("CUDA_VISIBLE_DEVICES", "0")
        return env

    def install(self, args):
        """Use a separate venv for each incompatible engine. Do not alter the caller's Python."""
        if not shutil.which("uv"):
            raise ValueError("Install uv for --setup or supply SW_PY pointing to an existing environment")
        env = self.environment(self.base)
        self.base.mkdir(parents=True, exist_ok=True)
        env.pop("PYTHONPATH", None)
        env.pop("VIRTUAL_ENV", None)
        if (self.venv.is_symlink() or not self.venv.resolve().is_relative_to(self.base)
                or (self.venv.exists() and not (self.venv / "pyvenv.cfg").is_file())):
            raise ValueError(f"Use a fresh environment location at {self.venv}")
        if not self.venv.exists():
            run(["uv", "venv", "--python", args.python or self.python_version, self.venv], env)
        install = ["uv", "pip", "install", "--python", self.venv / "bin/python"]
        if self.profile in {"fem", "mpm", "aero"}:
            project = {"fem": FEM, "mpm": MPM, "aero": PLANE}[self.profile]
            # Export without changing the pinned project. Reusing an explicit venv
            # avoids replacing it during setup for a second task on the same host.
            lock = run(["uv", "export", "--no-config", "--project", project, "--frozen", "--no-emit-project",
                        "--format", "requirements-txt", "--no-header"], env, stdout=subprocess.PIPE)
            run([*install, "--require-hashes", "-r", "-"], env, input=lock.stdout)
        else:
            requirements = [f"{p}=={v}" for p, v in PINS[self.profile].items()]
            if self.profile == "filament":
                requirements = ["-r", ROOT / "tasks/daily_life/surgery/requirements.txt"]
            run([*install, *requirements], env)
        env = self.environment(self.base)
        if self.profile == "touch":
            from String_World.sensors.tactile.backends.mujoco.wave_assets import install as install_wave
            install_wave(Path(env["SW_SHARPA_WAVE"]))
        if self.extra == "arm":
            assets = Path(env["SW_ARM_ASSETS"])
            if assets.exists():
                check_models(assets)
            else:
                run([self.python, "-B", "tasks/daily_life/robot_arm_lab/assets.py", external(assets), "--models-only"], env)
        if self.extra == "wasm":
            from String_World.harness.adapters.mujoco_wasm import install as install_wasm
            install_wasm(Path(env["MJ_WASM"]), args.wasm_archive)
        if (self.build or self.profile == "aero") and not args.prepare:
            command = [self.python, "-B", WORLD / "harness" / self.profile / "build.py"]
            if self.build in ("checkpoint", "buckle"):
                command.append("spring")
            if self.build:
                command.append(self.build)
            command.extend(["--jobs", str(args.jobs)])
            if args.arch:
                command.extend(["--arch", str(args.arch)])
            if args.deps:
                command.extend(["--deps", args.deps.resolve()])
            if args.no_device_probe:
                command.append("--no-device-probe")
            if args.reuse_device:
                command.append("--reuse-device")
            run(command, env)

    def inspect(self, env, *, preparation=False, hardware=True):
        """Return all missing prerequisites at once, without installing anything."""
        issues = []
        versions = {}
        expected = PINS[self.profile]
        try:
            proc = run([self.python, "-B", "-c", VERSION_PROBE, *expected], env,
                       text=True, capture_output=True)
            versions = json.loads(proc.stdout)
            if not versions["python"].startswith(self.python_version + "."):
                issues.append(f"Python {self.python_version} required, found {versions['python']}")
            for package, required in expected.items():
                found = versions["packages"][package]
                if found != required:
                    issues.append(f"{package}=={required} required, found {found or 'no installation'}")
        except (OSError, ValueError, subprocess.CalledProcessError) as error:
            issues.append(f"Cannot inspect {self.python} ({error})")
        tools = ["ffmpeg", "ffprobe"] if self.profile == "film" and not preparation else []
        if self.profile == "filament" and not preparation:
            tools += [env.get("CXX", "c++")]
            if not (Path(env.get("EIGEN", "/usr/include/eigen3")) / "Eigen/Core").is_file():
                issues.append("Set EIGEN to the Eigen 3 header directory")
        if self.extra == "wasm":
            tools += ["node"]
        for tool in tools:
            if not shutil.which(tool, path=env.get("PATH")):
                issues.append(f"Missing executable {tool}")
        try:
            if self.profile == "touch":
                from String_World.sensors.tactile.backends.mujoco.wave_assets import validate
                validate(Path(env["SW_SHARPA_WAVE"]))
            if self.extra == "wasm":
                from String_World.harness.adapters.mujoco_wasm import validate
                validate(Path(env["MJ_WASM"]))
            if self.extra == "arm":
                check_models(Path(env["SW_ARM_ASSETS"]))
        except (OSError, ValueError) as error:
            issues.append(str(error))
        if self.build and not preparation:
            executable = Path(env[BINARY[self.build]])
            if not executable.is_file() or not os.access(executable, os.X_OK):
                issues.append(f"Missing executable for {self.build} at {executable}")
            if env.get("SW_FEM_REUSE") == "1":
                driver = executable.with_name("cs_segments")
                if not driver.is_file() or not os.access(driver, os.X_OK):
                    issues.append(f"Missing --reuse-device solver driver at {driver}")
            if self.build in {"spring", "checkpoint", "buckle"} and not Path(env["SW_SPRING_SRC"]).is_dir():
                issues.append("Set SW_SPRING_SRC to the prepared spring build tree")
        if self.profile == "aero" and not preparation:
            binary = Path(env["SW_AERO_RUN"])
            target = binary.with_name("cs_run") if self.extra == "shell" else binary
            if not target.is_file() or not os.access(target, os.X_OK):
                issues.append(f"Missing AERO executable {target}")
        if (self.build or self.profile in {"mpm", "aero"}) and not preparation:
            if hardware and env["CUDA_VISIBLE_DEVICES"].strip() in {"", "-1"}:
                issues.append("Select an available GPU in CUDA_VISIBLE_DEVICES")
            if hardware and not any(Path("/dev").glob("nvidia[0-9]*")) and not Path("/dev/dxg").exists():
                issues.append("CUDA device unavailable on this host")
        return versions, issues
