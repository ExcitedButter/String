"""Headless multirate CPU physics. Python 3.10+ and a C++17 compiler on Linux."""
from __future__ import annotations

import ctypes as ct
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import tempfile
from functools import lru_cache

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
MECHANICS = ("gas", "liquid", "rigid", "soft")
MODES = (*MECHANICS, "solid", "audio")
GEOMETRIES = ("cloth", "rope", "solid")
FIELDS = ("gas_velocity", "water_position", "water_velocity", "soft_position", "soft_velocity",
          "solid_position", "solid_velocity")
REPORT = (
    "time_s gas_max_m_s div_before_s_inv div_after_s_inv div_peak_s_inv "
    "ball_x ball_y ball_z ball_vx ball_vy ball_vz ball_wx ball_wy ball_wz "
    "qw qx qy qz wall_contacts "
    "water_x water_y water_z water_mass_kg peak_compression peak_cfl water_contacts "
    "soft_x soft_y soft_z strain peak_strain min_volume_ratio pin_error_m soft_contacts "
    "pin_x pin_y pin_z solid_x solid_y solid_z solid_peak_strain solid_min_volume_ratio "
    "solid_pin_error_m solid_contacts audio_samples audio_rms audio_peak"
).split()


class _Config(ct.Structure):
    _fields_ = [(k, ct.c_int) for k in (
        "mask hz air_hz soft_hz rigid_hz water_hz grid poisson water_scale "
        "sheet_n iterations geometry solid_hz solid_n solid_iterations sample_rate audio_modes").split()] + [(k, ct.c_double) for k in (
        "sound viscosity compliance bend damping radius mass restitution fundamental decay").split()]


def outside(path):
    path = Path(path).expanduser().resolve()
    if path.is_relative_to(ROOT):
        raise ValueError("Set SW_OUT or the report path outside the checkout")
    return path


def output_dir():
    return outside(os.environ.get("SW_OUT", ROOT.parent / "String_World_runs")) / "Realtime"


def preset(name="balanced"):
    """Load an independent JSON configuration. Custom files use the same keys."""
    path = HERE / "presets" / (name + ".json") if name in ("fast", "balanced", "fine") else Path(name)
    return json.loads(path.read_text(encoding="utf-8"))


def checked(cfg, modes):
    """Check the Python data before building any native allocations."""
    template = preset()
    if isinstance(cfg, dict) and set(cfg) == {"hz", *MECHANICS}:
        cfg = {**template, **cfg}
    if not isinstance(cfg, dict) or set(cfg) != set(template):
        raise ValueError("Expected hz, gas, liquid, rigid, soft, solid and audio")
    for key in MODES:
        if not isinstance(cfg[key], dict) or set(cfg[key]) != set(template[key]):
            raise ValueError(f"Bad keys under {key}. Expected {sorted(template[key])}")
    if not modes or len(set(modes)) != len(modes) or set(modes).difference(MODES):
        raise ValueError(f"Select one or more distinct modes from {MODES}")

    def number(x, lo, hi, kind=float):
        if (type(x) not in (float, int) or (kind is int and type(x) is not int)
                or not lo <= x <= hi):
            raise ValueError(f"Expected {kind.__name__} in [{lo}, {hi}], got {x!r}")
        return x

    hz = number(cfg["hz"], 1, 240, int)
    if "audio" in modes and "rigid" not in modes:
        raise ValueError("Impact audio needs a rigid source")
    gas, water, ball, soft, solid, audio = (cfg[k] for k in MODES)
    sample_rate = number(audio["sample_rate_hz"], 24000, 96000, int)
    if sample_rate % hz:
        raise ValueError("Use an integral number of samples per control interval")
    rates = [number(cfg[k]["hz"], low, 7680, int)
             for k, low in zip(MODES[:5], (30, 120, 120, 120, 120))]
    if any(rate % hz or max(rates) % rate for rate in rates):
        raise ValueError("Each rate must be a multiple of hz and divide the fastest rate")
    args = _Config(
        sum(1 << MODES.index(name) for name in modes), hz, rates[0], rates[3], rates[2], rates[1],
        number(gas["grid"], 6, 64, int), number(gas["pressure_iterations"], 1, 128, int),
        number(water["scale"], 1, 8, int), number(soft["nodes"], 5, 48, int),
        number(soft["iterations"], 1, 64, int), GEOMETRIES.index(soft["geometry"]),
        rates[4], number(solid["nodes"], 4, 20, int), number(solid["iterations"], 1, 64, int),
        sample_rate, number(audio["modes"], 1, 8, int),
        number(water["sound_speed_m_s"], 2, 30),
        number(water["velocity_diffusion_s_inv"], 0, 100),
        number(soft["stretch_compliance_m_N"], 0, .01),
        number(soft["bend_compliance_m_N"], 0, .5),
        number(soft["damping_s_inv"], 0, 50), number(ball["radius_m"], .045, .125),
        number(ball["mass_kg"], .1, 5), number(ball["restitution"], 0, 1),
        number(audio["fundamental_hz"], 20, 1000), number(audio["decay_s"], .005, 2))
    number(gas["inlet_m_s"], -6, 6)
    if "liquid" in modes and args.sound / (.09 / args.water_scale * args.water_hz) > .30:
        raise ValueError("Raise liquid.hz or lower scale. Initial acoustic CFL must be <= 0.30")
    return args


def source_id():
    digest = hashlib.sha256()
    for file in sorted((HERE / "src").glob("*")):
        if file.suffix in {".cpp", ".hpp"}:
            digest.update(file.name.encode())
            digest.update(file.read_bytes())
    return digest.hexdigest()


@lru_cache(maxsize=1)
def native():
    compiler = os.environ.get("CXX", "c++")
    cache = output_dir() / "build"
    cache.mkdir(parents=True, exist_ok=True)
    version = subprocess.check_output([compiler, "--version"])
    key = hashlib.sha256(version + platform.machine().encode() + source_id().encode()).hexdigest()
    library = cache / ("physics-" + key[:20] + ".so")
    if not library.exists():
        with tempfile.TemporaryDirectory(dir=cache) as temp:
            target = Path(temp) / "physics.so"
            subprocess.run([compiler, "-O3", "-std=c++17", "-shared", "-fPIC",
                            str(HERE / "src" / "world.cpp"), "-o", str(target)],
                           env=dict(os.environ, TMPDIR=temp), check=True)
            os.replace(target, library)
    lib = ct.CDLL(str(library))
    ptr, doubles = ct.c_void_p, ct.POINTER(ct.c_double)
    for func, types, result in [
        (lib.rt_config_size, [], ct.c_int), (lib.rt_error, [], ct.c_char_p),
        (lib.rt_new, [ct.POINTER(_Config)], ptr), (lib.rt_free, [ptr], None),
        (lib.rt_step, [ptr, doubles], ct.c_int),
        (lib.rt_report, [ptr, doubles, ct.c_int], ct.c_int),
        (lib.rt_audio, [ptr, ct.POINTER(ct.c_float), ct.c_int], ct.c_int),
        (lib.rt_field, [ptr, ct.c_int, doubles, ct.c_int], ct.c_int),
    ]:
        func.argtypes, func.restype = types, result
    if lib.rt_config_size() != ct.sizeof(_Config):
        raise RuntimeError("Configuration ABI mismatch")
    return lib


class World:
    """Step a single world by one control interval. All quantities use SI units."""

    def __init__(self, cfg=None, modes=MODES):
        cfg = preset() if cfg is None else cfg
        self.modes = tuple(modes)
        opt = checked(cfg, self.modes)
        self.hz = opt.hz
        self.wind = cfg["gas"]["inlet_m_s"]
        self.sample_rate = opt.sample_rate
        self._block = (ct.c_float * (self.sample_rate // self.hz))()
        self.lib = native()
        self.handle = self.lib.rt_new(ct.byref(opt))
        if not self.handle:
            raise RuntimeError(self.lib.rt_error().decode())
        self._out = (ct.c_double * len(REPORT))()
        self._invalid = False

    def _require(self):
        if not self.handle or self._invalid:
            raise RuntimeError("Closed or invalid world. Create a new World")

    def close(self):
        if getattr(self, "handle", None):
            self.lib.rt_free(self.handle)
            self.handle = None

    def __enter__(self):
        self._require()
        return self

    def __exit__(self, *unused):
        self.close()

    def __del__(self):
        self.close()

    def step(self, *, wind=None, tank_accel=0., force=(0., 0., 0.), pin=(0., 0., 0.)):
        self._require()
        if len(force) != 3 or len(pin) != 3:
            raise ValueError("force and pin must have three components")
        values = (self.wind if wind is None else wind, tank_accel, *force, *pin)
        if any(not math.isfinite(v) or abs(v) > limit
               for v, limit in zip(values, (6., 4., 12., 12., 12., .2, .2, .07))):
            raise ValueError("Input outside the finite control range")
        inputs = (ct.c_double * 8)(*values)
        if not self.lib.rt_step(self.handle, inputs):
            self._invalid = True
            raise RuntimeError(self.lib.rt_error().decode())
        if "audio" in self.modes and self.lib.rt_audio(self.handle, self._block, len(self._block)) != len(self._block):
            raise RuntimeError("Audio ABI mismatch")
        return self.state()

    def audio(self):
        """Most recent mono block as a float32 memoryview. Copy to retain it."""
        self._require()
        if "audio" not in self.modes:
            raise ValueError("Enable rigid and audio")
        return memoryview(self._block).cast("B").cast("f").toreadonly()

    def state(self):
        self._require()
        if not self.lib.rt_report(self.handle, self._out, len(self._out)):
            raise RuntimeError("Report ABI mismatch")
        state = dict(zip(REPORT, self._out))
        if not all(math.isfinite(v) for v in state.values()):
            self._invalid = True
            raise RuntimeError("Non-finite state")
        for name, start, stop in zip(MODES, (1, 19, 5, 26, 37, 44), (5, 26, 19, 37, 44, 47)):
            if name not in self.modes:
                for field in REPORT[start:stop]:
                    del state[field]
        return state

    def field(self, name):
        """Copy a selected vector field for inspection. Disabled modes return []."""
        self._require()
        field = FIELDS.index(name)
        count = self.lib.rt_field(self.handle, field, None, 0)
        if count < 0:
            raise RuntimeError(self.lib.rt_error().decode())
        values = (ct.c_double * (count * 3))()
        if self.lib.rt_field(self.handle, field, values, len(values)) != count:
            raise RuntimeError("Field size changed unexpectedly")
        return [tuple(values[i:i+3]) for i in range(0, len(values), 3)]
