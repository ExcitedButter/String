"""V3, the fixed plate at an angle of attack (doc/aero-s2-spec.md section 7 test 12), and the landing pocket (section 7 test 14).

usage: python tool/air_v3.py RUN_DIR [--alpha DEG] [--U 6] [--c 0.2] [--rho 1.2] [--window 0.2] [--frame F]
       python tool/air_v3.py RUN_DIR --reduce [--delete] [--keep F ...] [--rewrite-summary]
       python tool/air_v3.py RUN_DIR --pocket [--v 0.5] [--c 0.2] [--rho 1.2]

RUN_DIR is an air_run output directory of a scene with sheets and "ledger": true: J_per_step.csv (per step sum_f J_c,f n_f, the air's
impulse on the sheet in the step, kg m/s, J_c the step's pressure impulse per wall: CM section 7.7, src/air/README.md, The gauge),
ledger.csv (src/air/air_ledger.h) and config.json (the scene, with the defaults filled in), and its dumps fluidNNNN.airdump (AIRDUMP2,
tool/air_dump.py), the dump of frame F written at the frame's end, t = (F + 1) / fps (frame 0's, the initial grid, at the first step's
start, 1 / fps). doc/aero-s2-measurements.md sections 3 and 5 use it.

--reduce: every dump not yet in RUN_DIR/dump_summary.csv is read and reduced to one line of it (t, the frame, the air's momentum, the
volume and momentum fluxes and the pressure force through the six control planes, the largest vorticity and where, the band's
divergence); with --delete each reduced dump is then deleted unless its frame is one of --keep (a run's dumps at fine_level 6 are 40 to
100 MB each). It may run beside the run (a dump under its final name is complete). A summary that an older version of this tool wrote
with fewer columns takes no new line: --rewrite-summary rewrites it first with the current columns (the new ones nan), and without it the
run ends with an error. --reduce is the only mode that writes into RUN_DIR: the analyses read dump_summary.csv as it is (a column it
lacks is nan) and reduce the dumps not in it in memory.
  The control planes are the faces between the interior and the six sides' layers, one cell of coarse_level thick (0.0625 m at
  coarse_level 1): x = 0.0625 and Lx - 0.0625, the same along y and z, each within the other two axes' interior range (a closed
  surface around the interior). A plane's faces are the lower faces (along its normal) of the leaf cells that own them, the layer's
  cells on a + side and the first interior cells on a - side; each face's area dx^2 at its cell's level, so the faces tile the plane
  once. Through each plane: the outward volume flux sum u_n A (m^3/s) and the outward flux of z- and x-momentum, sum rho u_n w A and
  sum rho u_n u A (N), w (or u) on a face of another axis taken as its owner's cell-centred value (the mean of the owner's two faces
  along that axis; its lower face when the upper is not a leaf of its level; an open side's layer copies the interior's velocity, its
  zero gradient, src/air/README.md, Boundaries). The pressure force on the air inside, along the plane's normal (press_x-, ...; the z
  planes' is what the z balance needs): -p n A per face, p = -rho pc / h at the interior cell next to the face (the dump's pc, the
  frame's last step's pressure impulse per cell, h that step's size from J_per_step.csv). The layer's own pressure is about the same,
  not 0: the gauge x is 0 on an open side's layer, and P = (x - xp) - h |u|^2 / 2 makes p = rho |u|^2 / 2 there, the stream's dynamic
  pressure (21.6 Pa at 6 m/s). press_found_... is the fraction of the plane's faces whose interior cell is a leaf of the face owner's
  level (the others are left out). The air's momentum is sum rho u_a V over the INTERIOR leaf cells, u_a on each cell's lower face (a
  staggered sum). The vorticity is the dump's vor (|omega| at the cell centres, 1/s): its largest value over the INTERIOR cells, and
  over those more than 0.12 m downstream of the plate's centre (2 cm past a 20 cm plate's trailing edge), with the cell centre. The
  staircase impulse (stair_x, stair_y, stair_z, kg m/s): sum_f A_f (q(c-) - q(c+)) e_f = sum_f rho A_f (P(c+) - P(c-)) e_f over the
  wall faces (the cells with a wall bit, c+, and the cell below them along the bit's axis, c-), the impulse of the pressure on the
  staircase faces on the sheet in the frame's last step, with J's sign (the air's momentum changes by -S; the sheet's sum_f J_f n_f
  differs from it by the ledger's mom_tan, CM section 10). The band's
  divergence: on the INTERIOR leaf cells of fine_level within 0.15 m of the plate's centre in x and y and 0.1 m in z whose upper
  neighbours along x, y, z are leaf cells of fine_level, D u = sum_a (u_a(upper) - u_a(lower)) / dx (a wall face carries its datum, 0
  for a static plate), as |D u| dx / U: its largest and its RMS value.

V3 (the default mode; a static plate in a stream U along +x, angle of attack --alpha (default: from the mesh's normal), chord and span
--c): per step the lift L = J_z / h (J_per_step.csv, the step's impulse: no differencing), C_L = L / (rho U^2 c^2 / 2); over the last
--window seconds the mean C_L (the window's sum of J_z / (q sum of h)), the same per flow-map phase (the ledger's phase), against the
Polhamus form C_L = K_p sin a cos^2 a + K_v cos a sin^2 a, K_p = 1.48, K_v = pi (S2 section 7 test 12: within 30 %), and C_L per 0.05 s;
sum J_x / sum J_z against tan a (the impulse lies along the plate's normal); the ledger's mom_tan against |sum_f J_f n_f| per step
(within 5 %); the ledger's poisson_residual, commit_iters, n_pockets, leak, walls, leaf cells and particles; the momentum balance over
the window's dumps (dump_summary.csv, reduced first): the plate's impulse sum J_z against what the air's z-momentum lost, -(P_z(t_b) -
P_z(t_a)) less the planes' outward z-momentum flux integrated over the dumps (trapezoid), with the pressure force on the z planes added
when every dump of the window has it, and against the x+ plane's flux alone (within 5 %); the volume balance; the staircase impulse's z
component against the step's J_z at the window's dumps (from the summary when every one has it, else from the dumps still on disk), with
|sum J n - S| against the ledger's mom_tan at those steps; the vorticity and divergence lines of the dumps; and from the dump of --frame
(default the last) the tangential jump at mid-span: at each column of z-walls along the chord (c+ the cell above the wall, c- below it),
u . t (t = (cos a, 0, -sin a), the chord from the leading to the trailing edge) k = 0, 1, 2, 4, 8 cells beyond c+ above and c- below,
the chord's mean and the jump above - below, against the potential-flow jump of the measured lift's circulation at mid-span, (2 / pi)
C_L U (an elliptic loading: Gamma(0) = (4 / pi) L / (rho U b)).

--pocket (a sheet descending at --v onto the floor of a closed box, S2 section 7 test 14): per step (ledger.csv, J_per_step.csv) the
phase, the gap g = z_sheet(t) - floor_z (the sheet's height from config.json's mesh and motion), the walls, components, pockets, the
leak h |Q_P| (before the correction; Q_P after it is 0 by construction) and its bound 1e-3 h v A_W (A_W 0 when the ledger has one
component, every wall then having both sides in it; nan otherwise: the ledger gives no A_W), the Robin solve's and the commit's
iterations, the step's pressure difference across the sheet from its impulse, J_z / (h A), and the inviscid squeeze-film estimate 1/2
rho (v c / (2 g))^2; the layer changes (the steps whose walls lie a face lower than the step before's: the face k dx with (k - 1/2) dx <
z_sheet <= (k + 1/2) dx); per frame the h-weighted mean of J_z / (h A) over its steps with walls and over those without a layer change,
against the estimate at the frame's middle, and the iterations; per layer period (from a layer change to the step before the next) the
h-weighted mean against the estimate's mean over the period; per dump the pressure p = -rho P / h of the committed grid (P the dump's
pc, h the frame's last step) averaged over the pocket (the INTERIOR cells under the sheet: centre within the sheet's square, between the
floor and the sheet) less its mean over a slab above the sheet (the same square, the gap's thickness), against the estimate and the
step's J_z / (h A).

Exit code 0 when the analysis ran (whatever the verdicts), 1 with a one-line error on stderr for a missing or malformed file.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from air_dump import read_dump  # noqa: E402
from air_ledger import read_ledger  # noqa: E402

INTERIOR, NEUMANN, DIRICHLET = 2, 4, 1
SUMMARY = "dump_summary.csv"
PLANES = ["x-", "x+", "y-", "y+", "z-", "z+"]
SUMMARY_COLUMNS = (["frame", "t", "n_tiles", "n_interior", "Px", "Py", "Pz"]
                   + [f"{q}_{p}" for p in PLANES for q in ("vol", "zmom", "xmom")]
                   + ["vor_max", "vor_x", "vor_y", "vor_z", "wake_vor_max", "wake_vor_x", "wake_vor_y", "wake_vor_z",
                      "div_cells", "div_max", "div_rms", "h_last", "stair_x", "stair_y", "stair_z"]
                   + [f"press_{p}" for p in PLANES] + [f"press_found_{p}" for p in PLANES])


def fail(msg):
    sys.exit(f"air_v3: {msg}")  # message on stderr, exit code 1


def read_impulses(path):
    """J_per_step.csv -> {column: np.array}, steps ascending from 1"""
    if not path.is_file():
        fail(f"no such file: {path} (air_run writes it for a scene with sheets and \"ledger\": true)")
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    names = ["step", "t", "h", "Jx", "Jy", "Jz", "J_norm", "n_walls"]
    if not rows or any(n not in rows[0] for n in names):
        fail(f"{path}: no rows, or not the columns {','.join(names)}")
    try:
        cols = {n: np.array([float(r[n]) for r in rows]) for n in names}
    except (TypeError, ValueError) as e:
        fail(f"{path}: {e}")
    if not np.array_equal(cols["step"], np.arange(1, len(rows) + 1)):
        fail(f"{path}: the steps are not 1, 2, ... in order")
    return cols


def read_config(run):
    path = run / "config.json"
    if not path.is_file():
        fail(f"no such file: {path}")
    try:
        cfg = json.loads(path.read_text())
        return cfg, cfg["scene"], cfg["scene"]["box"], cfg["driver"]
    except (KeyError, ValueError) as e:
        fail(f"{path}: not a box scene ({e})")


def read_obj(path):
    verts, tris = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                verts.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                tris.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(verts), np.array(tris, dtype=np.int64)


def dump_time(frame, fps):
    """the time of frame F's dump: the frame's end, (F + 1) / fps; frame 0's (the initial grid) is the first step's start, 1 / fps"""
    return (frame + 1) / fps if frame > 0 else 1 / fps


# ------------------------------------------------------------------------------------------------------------ the dump's cells

class Cells:
    """the leaf cells of a dump as flat arrays: level, global index g (n, 3), type, the channels by tag, the cell size and centre;
    lookup of a cell by (level, g)"""

    def __init__(self, path):
        d = read_dump(path)
        self.h0 = d["h0"]
        keys = sorted(d["tiles"].keys())
        if not keys:
            fail(f"{path}: no tiles")
        n = len(keys)
        tiles = d["tiles"]
        lev = np.array([k[0] for k in keys], dtype=np.int64)
        tc = np.array([k[1:] for k in keys], dtype=np.int64)
        self.n_tiles = n
        off = np.arange(512)
        local = np.stack([off // 64, (off // 8) % 8, off % 8], axis=1)
        self.level = np.repeat(lev, 512)
        self.g = (tc[:, None, :] * 8 + local[None, :, :]).reshape(-1, 3)
        self.type = np.concatenate([tiles[k]["type"] for k in keys]) & 0x0F
        self.walls = (np.concatenate([tiles[k]["type"] for k in keys]) >> 4) & 0x7
        data = np.stack([tiles[k]["data"] for k in keys])   # (n_tiles, channels, 512)
        self.ch = {tag: data[:, c, :].reshape(-1).astype(np.float64) for c, tag in enumerate(d["channels"])}
        self.dx = self.h0 / (2.0 ** self.level)
        self.centre = (self.g + 0.5) * self.dx[:, None]
        self.key = self._keys(self.level, self.g)
        self.order = np.argsort(self.key)
        self.sorted_keys = self.key[self.order]

    @staticmethod
    def _keys(level, g):
        return (level.astype(np.int64) << 48) | (g[:, 0].astype(np.int64) << 32) | (g[:, 1].astype(np.int64) << 16) | g[:, 2].astype(np.int64)

    def find(self, level, g):
        """indices of the cells (level, g), -1 where no leaf cell of that level is there"""
        k = self._keys(level, g)
        pos = np.searchsorted(self.sorted_keys, k)
        pos = np.minimum(pos, len(self.sorted_keys) - 1)
        hit = self.sorted_keys[pos] == k
        return np.where(hit, self.order[pos], -1)

    def neighbour(self, idx, axis, step):
        g = self.g[idx].copy()
        g[:, axis] += step
        return self.find(self.level[idx], g)

    def centred(self, idx, axis):
        """the cell-centred velocity component along axis: the mean of the cell's lower face and its upper neighbour's (of its level),
        the lower face alone where there is none"""
        u = self.ch["uvw"[axis]]
        up = self.neighbour(idx, axis, +1)
        lo = u[idx]
        return np.where(up >= 0, 0.5 * (lo + u[np.maximum(up, 0)]), lo)


def staircase(c, rho):
    """the staircase impulse of the dump's step, sum_f A_f (q(c-) - q(c+)) e_f = sum_f rho A_f (P(c+) - P(c-)) e_f over the wall faces (the
    cells c+ with a wall bit on their lower face along axis a, c- the cell below of their level; P the dump's pc): the impulse of the
    pressure on the staircase faces on the sheet in the step, with J's sign (the air's momentum changes by -S), against the sheet's
    sum_f J_f n_f (their difference is the ledger's mom_tan, CM section 10).
    Returns (x, y, z) in kg m/s, nan when a wall's c- is not found (it always is: walls lie between leaf cells of fine_level)"""
    out = np.zeros(3)
    P = c.ch.get("pc")
    if P is None:
        return np.full(3, np.nan)
    for a in range(3):
        owners = np.nonzero(((c.walls >> a) & 1).astype(bool))[0]
        below = c.neighbour(owners, a, -1)
        if (below < 0).any():
            return np.full(3, np.nan)
        out[a] = rho * float(np.sum(c.dx[owners] ** 2 * (P[owners] - P[below])))
    return out


def reduce_dump(path, frame, scene, box, driver, rho, U, plate_centre, h_last):
    c = Cells(path)
    fps = float(driver["fps"])
    layer = c.h0 / 2 ** int(scene["coarse_level"])   # one cell of coarse_level (h0: the dump's level-0 cell size)
    size = [float(n) for n in box["domain_tiles"]]
    interior = c.type == INTERIOR
    vol = c.dx ** 3
    rec = {"frame": frame, "t": dump_time(frame, fps), "n_tiles": c.n_tiles, "n_interior": int(interior.sum())}
    for a, name in enumerate("xyz"):
        rec["P" + name] = rho * float(np.sum(c.ch["uvw"[a]][interior] * vol[interior]))
    for p in PLANES:
        axis, plus = "xyz".index(p[0]), p[1] == "+"
        coord = size[axis] - layer if plus else layer
        within = np.ones(len(c.type), dtype=bool)   # the face's centre inside the other two axes' interior range: one closed surface
        for b in range(3):
            if b != axis:
                within &= (c.centre[:, b] > layer) & (c.centre[:, b] < size[b] - layer)
        on = np.nonzero(np.isclose(c.g[:, axis] * c.dx, coord, rtol=0, atol=1e-9) & within)[0]
        sign = 1.0 if plus else -1.0
        un = c.ch["uvw"[axis]][on]
        area = c.dx[on] ** 2
        w = un if axis == 2 else c.centred(on, 2)
        u = un if axis == 0 else c.centred(on, 0)
        rec[f"vol_{p}"] = sign * float(np.sum(un * area))
        rec[f"zmom_{p}"] = sign * rho * float(np.sum(un * w * area))
        rec[f"xmom_{p}"] = sign * rho * float(np.sum(un * u * area))
        # the pressure force on the air inside, along the plane's normal: -p n A, p the interior cell's next to the face
        inner = on if not plus else c.neighbour(on, axis, -1)   # a + plane's faces are the layer cells' lower faces
        found = (inner >= 0) & (c.type[np.maximum(inner, 0)] == INTERIOR)
        if h_last and np.isfinite(h_last) and h_last > 0:
            pin = -rho * c.ch["pc"][np.maximum(inner, 0)] / h_last
            rec[f"press_{p}"] = -sign * float(np.sum(np.where(found, pin * area, 0.0)))
        else:
            rec[f"press_{p}"] = float("nan")
        rec[f"press_found_{p}"] = float(found.mean()) if len(found) else float("nan")
    vor = np.where(interior, c.ch["vor"], -np.inf)
    i = int(np.argmax(vor))
    rec.update(vor_max=float(vor[i]), vor_x=float(c.centre[i, 0]), vor_y=float(c.centre[i, 1]), vor_z=float(c.centre[i, 2]))
    wake = np.where(interior & (c.centre[:, 0] > plate_centre[0] + 0.12), c.ch["vor"], -np.inf)
    i = int(np.argmax(wake))
    rec.update(wake_vor_max=float(wake[i]), wake_vor_x=float(c.centre[i, 0]), wake_vor_y=float(c.centre[i, 1]), wake_vor_z=float(c.centre[i, 2]))
    fine = int(scene["fine_level"])
    near = (interior & (c.level == fine) & (np.abs(c.centre[:, 0] - plate_centre[0]) < 0.15) & (np.abs(c.centre[:, 1] - plate_centre[1]) < 0.15)
            & (np.abs(c.centre[:, 2] - plate_centre[2]) < 0.1))
    idx = np.nonzero(near)[0]
    div = np.zeros(len(idx))
    ok = np.ones(len(idx), dtype=bool)
    for a in range(3):
        up = c.neighbour(idx, a, +1)
        ok &= up >= 0
        u = c.ch["uvw"[a]]
        div += np.where(up >= 0, u[np.maximum(up, 0)] - u[idx], 0.0)
    rel = np.abs(div[ok]) / U   # |D u| dx / U: div holds sum_a (u(upper) - u(lower)), D u times dx
    rec.update(div_cells=int(ok.sum()), div_max=float(rel.max()) if ok.any() else float("nan"),
               div_rms=float(np.sqrt(np.mean(rel ** 2))) if ok.any() else float("nan"), h_last=float(h_last) if h_last else float("nan"))
    sx, sy, sz = staircase(c, rho)
    rec.update(stair_x=float(sx), stair_y=float(sy), stair_z=float(sz))
    return rec


def read_summary(run):
    """(dump_summary.csv by frame, the file's columns), read only: a column of SUMMARY_COLUMNS that the file lacks (an older version of
    this tool wrote it) is nan"""
    path = run / SUMMARY
    if not path.is_file():
        return {}, []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        rows = list(reader)
    out = {}
    for r in rows:
        out[int(float(r["frame"]))] = {k: (float(r[k]) if r.get(k) not in (None, "") else float("nan")) for k in SUMMARY_COLUMNS}
    return out, fields


def unreduced_dumps(run, done):
    """[(frame, path)] of the dumps fluidNNNN.airdump in run whose frame is not in done, by frame"""
    return sorted((int(p.stem[5:]), p) for p in run.glob("fluid*.airdump") if p.stem[5:].isdigit() and int(p.stem[5:]) not in done)


def last_step_sizes(run, fps):
    """{frame: the size of the frame's last step} from J_per_step.csv (the step that ends at (frame + 1) / fps)"""
    path = run / "J_per_step.csv"
    if not path.is_file():
        return {}
    out = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            end = float(r["t"]) + float(r["h"])
            frame = int(round(end * fps)) - 1
            if abs(end - (frame + 1) / fps) < 1e-9:
                out[frame] = float(r["h"])
    return out


def reduce_run(run, delete, keep, rho, U, plate_centre, rewrite):
    """--reduce: the dumps not yet in dump_summary.csv reduced and appended to it; a summary with other columns than SUMMARY_COLUMNS (an
    older version's) is rewritten with them first (the new ones nan) when rewrite (--rewrite-summary), else the run ends with an error.
    Returns the summary by frame"""
    _, scene, box, driver = read_config(run)
    done, fields = read_summary(run)
    path = run / SUMMARY
    new = unreduced_dumps(run, done)
    sizes = last_step_sizes(run, float(driver["fps"]))
    if new and fields and fields != SUMMARY_COLUMNS:
        if not rewrite:
            fail(f"{path} has other columns than this tool writes (an older version's): --rewrite-summary rewrites it with the current ones "
                 "(the new ones nan) before the new dumps' lines")
        tmp = path.with_suffix(".tmp")
        with open(tmp, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=SUMMARY_COLUMNS)
            w.writeheader()
            for frame in sorted(done):
                w.writerow({k: (f"{v:.10g}" if k != "frame" else int(v)) for k, v in done[frame].items()})
        tmp.replace(path)
    if new:
        exists = path.is_file()
        with open(path, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=SUMMARY_COLUMNS)
            if not exists:
                w.writeheader()
            for frame, p in new:
                rec = reduce_dump(p, frame, scene, box, driver, rho, U, plate_centre, sizes.get(frame))
                w.writerow({k: (f"{v:.10g}" if isinstance(v, float) else v) for k, v in rec.items()})
                f.flush()
                done[frame] = {k: float(v) for k, v in rec.items()}
                if delete and frame not in keep:
                    p.unlink()
    for frame, p in sorted((int(p.stem[5:]), p) for p in run.glob("fluid*.airdump") if p.stem[5:].isdigit()):
        if delete and frame in done and frame not in keep:
            p.unlink()
    return done


def summary_of(run, rho, U, plate_centre):
    """the analysis's summary by frame, read only: dump_summary.csv as it is and the dumps not in it reduced in memory"""
    _, scene, box, driver = read_config(run)
    done, _ = read_summary(run)
    sizes = last_step_sizes(run, float(driver["fps"]))
    for frame, p in unreduced_dumps(run, done):
        rec = reduce_dump(p, frame, scene, box, driver, rho, U, plate_centre, sizes.get(frame))
        done[frame] = {k: float(v) for k, v in rec.items()}
    return done


# ------------------------------------------------------------------------------------------------------------ V3

def trapezoid(y, x):
    """the trapezoid rule (numpy's trapz, renamed trapezoid in numpy 2)"""
    y, x = np.asarray(y, dtype=float), np.asarray(x, dtype=float)
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(x)))


def polhamus(alpha):
    a = math.radians(alpha)
    return 1.48 * math.sin(a) * math.cos(a) ** 2 + math.pi * math.cos(a) * math.sin(a) ** 2


def verdict(ok):
    return "PASS" if ok else "FAIL"


OFFSETS = [0, 1, 2, 4, 8]   # the tangential jump's cells beyond c+ and c-: c+ + k e_z above, c- - k e_z below


def tangential_jump(path, alpha, U, plate_centre, fine):
    """at mid-span (the column of cells of fine_level holding the plate's centre in y), per column of z-walls (the owner c+ above the
    wall, c- below it): u . t, t the chord's direction, at the cells k = OFFSETS beyond c+ (above) and c- (below), along the axis;
    returns (x, above, below): the columns' x and two arrays (columns, len(OFFSETS)), the columns along the chord where every one of those
    cells is a leaf cell of fine_level"""
    c = Cells(path)
    a = math.radians(alpha)
    t = np.array([math.cos(a), 0.0, -math.sin(a)])
    dxf = c.h0 / 2 ** fine
    jy = int(math.floor(plate_centre[1] / dxf))   # the column of cells at mid-span: y index of the cell holding the centre
    owners = np.nonzero((c.walls & 0x4).astype(bool) & (c.level == fine) & (c.g[:, 1] == jy) & (c.type == INTERIOR))[0]
    owners = owners[np.argsort(c.g[owners, 0])]
    above, below = [], []
    ok = np.ones(len(owners), dtype=bool)
    for k in OFFSETS:
        up = c.neighbour(owners, 2, k) if k else owners
        dn = c.neighbour(owners, 2, -1 - k)
        ok &= (up >= 0) & (dn >= 0)
        above.append(up)
        below.append(dn)

    def ut(idx):
        return sum(t[d] * c.centred(idx, d) for d in range(3))

    A = np.stack([ut(np.maximum(i, 0)) for i in above], axis=1)[ok]
    B = np.stack([ut(np.maximum(i, 0)) for i in below], axis=1)[ok]
    return c.centre[owners[ok], 0], A, B


def v3(args, run):
    cfg, scene, box, driver = read_config(run)
    sheets = box.get("sheets") or fail("config.json: no sheets")
    if sheets[0]["motion"].get("type") != "static":
        fail("config.json: the sheet is not static (V3's plate is)")
    U = float(box["inflow_velocity"][0]) if args.U is None else args.U
    rho = float(box.get("rho", 1.2))
    if abs(rho - args.rho) > 1e-12:
        fail(f"the run's rho is {rho}, not --rho {args.rho}")
    verts, _ = read_obj(sheets[0]["mesh"]) if Path(sheets[0]["mesh"]).is_file() else (None, None)
    plate_centre = verts.mean(axis=0) if verts is not None else np.array([0.5, 0.5, 0.5])
    alpha = args.alpha
    if alpha is None:   # from the mesh: its first triangle's normal, (sin a, 0, cos a) for V3's plates
        if verts is None:
            fail("--alpha is needed when the sheet's mesh cannot be read")
        tri = read_obj(sheets[0]["mesh"])[1][0]
        nrm = np.cross(verts[tri[1]] - verts[tri[0]], verts[tri[2]] - verts[tri[0]])
        alpha = math.degrees(math.atan2(nrm[0], nrm[2]))
    imp = read_impulses(run / "J_per_step.csv")
    header, names, rows = read_ledger(run / "ledger.csv")
    n = len(imp["step"])
    if len(rows["step"]) != n:
        fail("ledger.csv and J_per_step.csv do not hold the same steps")
    c = args.c
    q = 0.5 * rho * U * U * c * c
    t, h, Jz, Jx = imp["t"], imp["h"], imp["Jz"], imp["Jx"]
    t_end = float(t[-1] + h[-1])
    t0 = t_end - args.window
    win = t >= t0 - 1e-12
    phase = np.array(rows["phase"][:n], dtype=int)
    cl_ref = polhamus(alpha)
    cl = Jz[win].sum() / (q * h[win].sum())
    print(f"V3: {run} (fine_level {header.get('fine_level')}, dx_band {header.get('dx_band')} m, rho {rho} kg/m^3, {n} steps to t = {t_end:.6g} s; "
          f"particles_per_cell {header.get('particles_per_cell')}, particle_life {header.get('particle_life')} s)")
    print(f"sheet: {sheets[0]['mesh']} (static), centre ({plate_centre[0]:.4f}, {plate_centre[1]:.4f}, {plate_centre[2]:.4f}) m; stream U = {U:g} m/s, "
          f"angle of attack {alpha:g} deg, c = {c:g} m, q c^2 = rho U^2 c^2 / 2 = {q:.6e} N")
    print(f"lift: L = J_z / h per step (the step's impulse), C_L = L / (rho U^2 c^2 / 2); over t >= {t0:.6g} s ({int(win.sum())} steps): "
          f"C_L = {cl:.4f}")
    print(f"Polhamus (K_p 1.48, K_v pi): C_L = {cl_ref:.4f}; C_L / reference = {cl / cl_ref:.4f}: within 30 %: {verdict(abs(cl / cl_ref - 1) <= 0.30)}")
    per_phase = []
    for p in range(int(header.get("flowmap_stride", 5))):
        sel = win & (phase == p)
        per_phase.append(Jz[sel].sum() / (q * h[sel].sum()) if sel.any() else float("nan"))
    print("C_L per flow-map phase over the window: " + ", ".join(f"phase {p} {v:.4f}" for p, v in enumerate(per_phase)))
    ratio = Jx[win].sum() / Jz[win].sum()
    print(f"the impulse's direction: sum J_x / sum J_z over the window = {ratio:.6f}, tan(alpha) = {math.tan(math.radians(alpha)):.6f} "
          f"(the impulse lies along the plate's normal: C_D / C_L = tan alpha identically, no drag check)")
    # C_L(t) per 0.05 s
    edges = np.arange(0.0, t_end + 1e-9, 0.05)
    parts = []
    for a, b in zip(edges[:-1], edges[1:]):
        sel = (t >= a - 1e-12) & (t < b - 1e-12)
        if sel.any():
            parts.append(f"[{a:.2f}, {b:.2f}) {Jz[sel].sum() / (q * h[sel].sum()):.4f}")
    print("C_L(t), each 0.05 s: " + "; ".join(parts))
    # mom_tan
    Jn = np.sqrt(imp["Jx"] ** 2 + imp["Jy"] ** 2 + imp["Jz"] ** 2)
    mt = np.array(rows["mom_tan"][:n])
    rel = mt[win] / Jn[win]
    agg = mt[win].sum() / Jn[win].sum()
    print(f"mom_tan (the ledger, CM section 10) / |sum_f J_f n_f| per step over the window: mean {rel.mean():.4e}, max {rel.max():.4e}; "
          f"summed {agg:.4e}: within 5 %: {verdict(agg <= 0.05)}")
    res = np.array(rows["poisson_residual"][:n])
    print(f"the ledger: poisson_residual max {res.max():.3e} (tolerance 1e-6), commit_iters {int(min(rows['commit_iters'][:n]))} to "
          f"{int(max(rows['commit_iters'][:n]))} (mean {np.mean(rows['commit_iters'][:n]):.1f}), n_pockets max {int(max(rows['n_pockets'][:n]))}, "
          f"leak_sum_m3 max {max(rows['leak_sum_m3'][:n]):.3e}, n_walls {int(min(rows['n_walls'][:n]))} to {int(max(rows['n_walls'][:n]))}, "
          f"n_leaf_cells {int(min(rows['n_leaf_cells'][:n]))} to {int(max(rows['n_leaf_cells'][:n]))}, n_particles max {int(max(rows['n_particles'][:n]))}")
    # the dumps
    summary = summary_of(run, rho, U, plate_centre)
    frames = sorted(summary)
    if frames:
        wf = [f for f in frames if summary[f]["t"] >= t0 - 1e-9]
        if len(wf) >= 2:
            ta, tb = summary[wf[0]]["t"], summary[wf[-1]]["t"]
            sel = (t >= ta - 1e-12) & (t + h <= tb + 1e-12)
            plate = Jz[sel].sum()   # the air's impulse on the plate over [ta, tb]
            dPz = summary[wf[-1]]["Pz"] - summary[wf[0]]["Pz"]
            ts = np.array([summary[f]["t"] for f in wf])
            flux_all = np.array([sum(summary[f][f"zmom_{p}"] for p in PLANES) for f in wf])
            flux_xp = np.array([summary[f]["zmom_x+"] for f in wf])
            out_all = trapezoid(flux_all, ts)
            out_xp = trapezoid(flux_xp, ts)
            press = np.array([summary[f]["press_z-"] + summary[f]["press_z+"] for f in wf])
            press_ok = bool(np.all(np.isfinite(press)))
            in_press = trapezoid(press, ts) if press_ok else 0.0
            lost = -dPz - out_all   # the impulse the air's z-momentum lost to the plate over [ta, tb], without the planes' pressure
            lost_p = lost + in_press   # with the pressure force on the z planes
            print(f"momentum balance (z) over the dumps' window [{ta:.4g}, {tb:.4g}] s ({len(wf)} dumps): the plate's impulse sum J_z = {plate:.6e} kg m/s "
                  f"(mean lift {plate / (tb - ta):.6e} N); the air: -(P_z(t_b) - P_z(t_a)) = {-dPz:.6e}, minus the planes' outward z-momentum "
                  f"flux, integrated, {out_all:.6e} (x+ {out_xp:.6e}; " + ", ".join(f"{p} {trapezoid([summary[f][f'zmom_{p}'] for f in wf], ts):.3e}" for p in PLANES)
                  + f"): {lost:.6e} kg m/s")
            print(f"  -(dP_z + flux) / sum J_z = {lost / plate if plate else float('nan'):.4f} (the air gives the plate what it loses: 1); "
                  f"within 5 %: {verdict(abs(lost / plate - 1) <= 0.05) if plate else '-'}")
            print(f"  the x+ plane's flux alone: -integral / sum J_z = {-out_xp / plate if plate else float('nan'):.4f}; with dP_z, "
                  f"-(dP_z + x+ flux) / sum J_z = {(dPz + out_xp) / -plate if plate else float('nan'):.4f}")
            if press_ok:
                found = min(min(summary[f]["press_found_z-"], summary[f]["press_found_z+"]) for f in wf)
                print(f"  with the pressure force on the z planes (p the interior cell's next to the face; one step's p per dump, the frame's "
                      f"last), integrated {in_press:.6e} kg m/s (z- {trapezoid([summary[f]['press_z-'] for f in wf], ts):.3e}, z+ "
                      f"{trapezoid([summary[f]['press_z+'] for f in wf], ts):.3e}; faces with their interior cell found: {found:.3f} at least): "
                      f"(-dP_z - flux + pressure) / sum J_z = {lost_p / plate:.4f}: within 5 %: {verdict(abs(lost_p / plate - 1) <= 0.05)}")
            else:
                print("  the pressure force on the planes: not in every dump of the window (dump_summary.csv reduced before it was added)")
            vols = [sum(summary[f][f"vol_{p}"] for p in PLANES) for f in wf]
            print(f"  volume balance through the six planes per dump (m^3/s, 0 for an incompressible air): {min(vols):.3e} to {max(vols):.3e} "
                  f"(x- {summary[wf[-1]]['vol_x-']:.4f}, x+ {summary[wf[-1]]['vol_x+']:.4f} at the last)")
        # the staircase impulse against the step's J (both with J's sign: the impulse on the sheet): from the summary when every window
        # dump has it, else from the window's dumps still on disk
        last_step = {}
        for i in range(n):
            end = t[i] + h[i]
            f = int(round(end * float(driver["fps"]))) - 1
            if abs(end - (f + 1) / float(driver["fps"])) < 1e-9:
                last_step[f] = i
        stair = {}
        if all(np.isfinite(summary[f].get("stair_z", float("nan"))) for f in wf):
            stair = {f: np.array([summary[f]["stair_x"], summary[f]["stair_y"], summary[f]["stair_z"]]) for f in wf}
            source = "dump_summary.csv"
        else:
            for f, path in sorted((int(p.stem[5:]), p) for p in run.glob("fluid*.airdump") if p.stem[5:].isdigit()):
                if f in wf:
                    stair[f] = staircase(Cells(path), rho)
            source = "the window's dumps on disk"
        pairs = [(f, stair[f], last_step[f]) for f in sorted(stair) if f in last_step]
        if pairs:
            Sz = np.array([sv[2] for _, sv, _ in pairs])
            Jz_s = np.array([Jz[i] for _, _, i in pairs])
            Jn = np.array([[imp["Jx"][i], imp["Jy"][i], imp["Jz"][i]] for _, _, i in pairs])
            Sv = np.array([sv for _, sv, _ in pairs])
            mt = np.linalg.norm(Jn - Sv, axis=1)
            print(f"the staircase impulse sum_f A_f (q- - q+) e_f (the impulse on the sheet, with J's sign; {source}, {len(pairs)} steps, the "
                  f"frames' last): its z component against the step's sum J_f n_f . e_z, S_z / J_z "
                  + ", ".join(f"{a / b:.4f} (frame {f})" for (f, _, _), a, b in zip(pairs, Sz, Jz_s))
                  + f"; summed {Sz.sum() / Jz_s.sum():.4f}; |sum J n - S| / |sum J n| " + ", ".join(f"{v:.4f}" for v in mt / np.linalg.norm(Jn, axis=1))
                  + " (the ledger's mom_tan / |J n| at those steps: "
                  + ", ".join(f"{rows['mom_tan'][i] / np.linalg.norm(Jn[k]):.4f}" for k, (_, _, i) in enumerate(pairs)) + ")")
        print("dumps: frame, t, leaf tiles, max |vor| (1/s) at (x, y, z) m; downstream of the plate; the band's divergence |D u| dx / U max and RMS over its cells")
        for f in frames:
            s = summary[f]
            if f % 10 == 9 or f == frames[-1] or f == 0:
                print(f"  {f:4d} {s['t']:.4f} {int(s['n_tiles']):6d}  {s['vor_max']:9.2f} at ({s['vor_x']:.4f}, {s['vor_y']:.4f}, {s['vor_z']:.4f})  "
                      f"{s['wake_vor_max']:8.2f} at ({s['wake_vor_x']:.4f}, {s['wake_vor_y']:.4f}, {s['wake_vor_z']:.4f})  "
                      f"{s['div_max']:.3e} {s['div_rms']:.3e} ({int(s['div_cells'])} cells)")
        div_max = max(summary[f]["div_max"] for f in frames if summary[f]["div_cells"] > 0)
        print(f"  the band's |D u^{{n+1}}| dx / U over every reduced dump: max {div_max:.3e}")
    else:
        print("dumps: none (dump_summary.csv empty and no fluid*.airdump)")
    # the tangential jump
    dumps = sorted((int(p.stem[5:]), p) for p in run.glob("fluid*.airdump") if p.stem[5:].isdigit())
    if dumps:
        frame, path = dumps[-1] if args.frame is None else next(((f, p) for f, p in dumps if f == args.frame), (None, None))
        if path is None:
            fail(f"no dump of frame {args.frame}")
        fine = int(scene["fine_level"])
        x, A, B = tangential_jump(path, alpha, U, plate_centre, fine)
        if len(x):
            ref = 2 / math.pi * cl * U
            print(f"tangential jump at mid-span, frame {frame} (t = {dump_time(frame, float(driver['fps'])):.4g} s), {len(x)} columns of z-walls "
                  f"from x = {x.min():.4f} to {x.max():.4f} m; u.t (t the chord from the leading edge to the trailing edge) above c+ and below "
                  f"c- by k cells, the chord's mean, and the jump above - below; the potential-flow jump of the measured lift's circulation at "
                  f"mid-span (2 / pi) C_L U = {ref:.4f} m/s (an elliptic loading):")
            for j, k in enumerate(OFFSETS):
                jump = (A[:, j] - B[:, j]).mean()
                print(f"  k = {k}: (cell centres {k + 0.5:g} cells from the wall's face) above {A[:, j].mean():8.4f}, below {B[:, j].mean():8.4f}, "
                      f"jump {jump:8.4f} m/s, / the potential-flow jump {jump / ref:8.4f}")
            step = max(1, len(x) // 8)
            print("  along the chord, x and the jump at k = 0, 1, 2, 4, 8: " + "; ".join(
                f"{x[i]:.4f}: " + " ".join(f"{A[i, j] - B[i, j]:.2f}" for j in range(len(OFFSETS))) for i in range(0, len(x), step)))


# ------------------------------------------------------------------------------------------------------------ the pocket

def pocket(args, run):
    cfg, scene, box, driver = read_config(run)
    sheets = box.get("sheets") or fail("config.json: no sheets")
    motion = sheets[0]["motion"]
    if motion.get("type") != "impulsive":
        fail("config.json: the sheet's motion is not impulsive")
    vz = float(motion["velocity"][2])
    verts, _ = read_obj(sheets[0]["mesh"])
    z0 = float(verts[:, 2].mean())
    lo, hi = verts.min(axis=0), verts.max(axis=0)
    area = float((hi[0] - lo[0]) * (hi[1] - lo[1]))
    rho = float(box.get("rho", 1.2))
    imp = read_impulses(run / "J_per_step.csv")
    header, names, rows = read_ledger(run / "ledger.csv")
    floor = float(header["floor_z"])
    fine = int(header["fine_level"])
    dx = float(header["dx_band"])
    n = len(imp["step"])
    t, h = imp["t"], imp["h"]
    gap = z0 + vz * np.maximum(t, 0.0) - floor
    v, c = abs(vz), args.c
    print(f"pocket: {run} (fine_level {fine}, dx_band {dx} m, rho {rho} kg/m^3, {n} steps); sheet {sheets[0]['mesh']}, {hi[0] - lo[0]:g} x "
          f"{hi[1] - lo[1]:g} m at z = {z0:g} m moving at {vz:g} m/s from t = 0; floor_z {floor:g} m")
    robin = np.array(rows["poisson_iters"][:n]) - np.array(rows["commit_iters"][:n])
    walls = np.array(rows["n_walls"][:n], dtype=int)
    phase = np.array(rows["phase"][:n], dtype=int)
    # the walls' face layer at each step's start: the face k dx crossed by the sheet's plane z_s, (k - 1/2) dx < z_s <= (k + 1/2) dx; a step
    # whose layer differs from the step before's is a layer change (S2 section 4.7(e): the cells the sheet passed change sides)
    zs = z0 + vz * np.maximum(t, 0.0)
    layer = np.ceil(zs / dx - 0.5 - 1e-12).astype(int)
    change = np.zeros(n, dtype=bool)
    change[1:] = layer[1:] != layer[:-1]
    # the leak's bound, 1e-3 h v A_W of the sheet's pocket: the ledger gives no A_W, but with one component (the closed box) every wall
    # has both its sides in it, so A_W is 0 (S2 section 4.4: a wall adds A_f to A_W only between two components); otherwise unknown here
    ncomp = np.array(rows["n_components"][:n], dtype=int)
    area_W = np.where(ncomp == 1, 0.0, np.nan)
    known = "0 (one component at every step: every wall has both sides in it)" if (ncomp == 1).all() else "unknown (nan) where there is more than one component"
    print(f"the leak's bound 1e-3 h v A_W: A_W {known}")
    print(f"{'step':>5} {'phase':>5} {'t':>9} {'h':>10} {'gap(cells)':>10} {'walls':>6} {'comp':>4} {'pock':>4} {'leak_sum':>10} {'bound':>10} "
          f"{'robin':>5} {'commit':>6} {'dp(J) Pa':>10} {'squeeze Pa':>10}  (* a layer change)")
    last_walls = None
    for i in range(n):
        g = gap[i]
        est = 0.5 * rho * (v * c / (2 * g)) ** 2 if g > 0 else float("inf")
        dpJ = imp["Jz"][i] / (h[i] * area)
        bound = 1e-3 * h[i] * v * area_W[i]
        print(f"{i + 1:5d} {phase[i]:5d} {t[i]:9.5f} {h[i]:10.3e} {g / dx:10.3f} {walls[i]:6d} {int(ncomp[i]):4d} {int(rows['n_pockets'][i]):4d} "
              f"{rows['leak_sum_m3'][i]:10.3e} {bound:10.3e} {int(robin[i]):5d} {int(rows['commit_iters'][i]):6d} {dpJ:10.4f} {est:10.4f}"
              f"{'  *' if change[i] else ''}")
        if walls[i] > 0:
            last_walls = i
    # per frame: the steps' h-weighted mean pressure difference from J, the squeeze-film estimate at the frame's mid-time gap, iterations
    fps_ = float(driver["fps"])
    frame_of = np.floor(t * fps_ + 1e-9).astype(int)
    print(f"layer changes (the walls one face lower): steps {', '.join(str(i + 1) for i in np.nonzero(change)[0])}")
    print(f"per frame (the steps of [f / fps, (f + 1) / fps)): the gap at the frame's middle, the h-weighted mean of J_z / (h A) (the step's "
          f"pressure difference across the sheet) over its steps with walls and over those without a layer change, the squeeze-film estimate "
          f"there, the ratios, the Robin solve's and the commit's iterations (mean, max)")
    print(f"{'frame':>5} {'steps':>5} {'gap(cells)':>10} {'dp(J) Pa':>10} {'w/o change':>10} {'squeeze Pa':>10} {'ratio':>7} {'w/o ch.':>7} "
          f"{'robin':>11} {'commit':>11}")
    for f in sorted(set(frame_of)):
        sel = (frame_of == f) & (walls > 0)
        if not sel.any():
            print(f"{f:5d} {int((frame_of == f).sum()):5d}  (no walls)")
            continue
        tm = (f + 0.5) / fps_
        g = z0 + vz * tm - floor
        dp = imp["Jz"][sel].sum() / (h[sel].sum() * area)
        calm = sel & ~change
        dpc = imp["Jz"][calm].sum() / (h[calm].sum() * area) if calm.any() else float("nan")
        est = 0.5 * rho * (v * c / (2 * g)) ** 2
        print(f"{f:5d} {int(sel.sum()):5d} {g / dx:10.3f} {dp:10.4f} {dpc:10.4f} {est:10.4f} {dp / est:7.3f} {dpc / est:7.3f} {robin[sel].mean():5.1f} "
              f"{int(robin[sel].max()):5d} {np.mean(np.array(rows['commit_iters'][:n])[sel]):5.1f} {int(np.max(np.array(rows['commit_iters'][:n])[sel])):5d}")
    # per layer period: from one layer change to the step before the next (each period holds one change, whose step carries the
    # staircase's impulse of the cells that changed sides), the steps with walls: the h-weighted mean of J_z / (h A) against the estimate's
    # mean over the period's time
    starts = [i for i in np.nonzero(change)[0]] + [n]
    print(f"per layer period (from a layer change to the step before the next; the steps with walls): the h-weighted mean of J_z / (h A) "
          f"against the squeeze-film estimate's mean over the period's time")
    print(f"{'steps':>9} {'t (ms)':>15} {'gap (cells)':>13} {'dp(J) Pa':>10} {'squeeze Pa':>10} {'ratio':>7}")
    for a, b in zip(starts[:-1], starts[1:]):
        sel = np.arange(a, b)
        sel = sel[walls[sel] > 0]
        if len(sel) == 0:
            continue
        ts, te = t[sel[0]], t[sel[-1]] + h[sel[-1]]
        dp = imp["Jz"][sel].sum() / (h[sel].sum() * area)
        tt = np.linspace(ts, te, 200)
        est = float(np.mean(0.5 * rho * (v * c / (2 * (z0 + vz * tt - floor))) ** 2))
        print(f"{a + 1:4d}-{sel[-1] + 1:4d} {1e3 * ts:7.2f}-{1e3 * te:7.2f} {(z0 + vz * ts - floor) / dx:6.2f}-{(z0 + vz * te - floor) / dx:6.2f} "
              f"{dp:10.4f} {est:10.4f} {dp / est:7.3f}")
    first_none = next((i for i in range(n) if walls[i] == 0), None)
    print(f"leak_sum_m3 over the steps: max {max(rows['leak_sum_m3'][:n]):.3e} (h |Q_P| before the correction; Q_P after it 0 by construction)")
    if first_none is not None:
        print(f"the walls vanish at step {first_none + 1} (t {t[first_none]:.5f} s, gap {gap[first_none] / dx:.3f} cells; the last step with walls "
              f"{last_walls + 1 if last_walls is not None else '-'}, gap {gap[last_walls] / dx:.3f} cells)" if last_walls is not None else "")
    # per dump: p = -rho P / h in the pocket and above the sheet
    fps = float(driver["fps"])
    ends = t + h
    print(f"per dump: p = -rho pc / h (h the frame's last step), the mean over the pocket (under the sheet) and over the slab above it of the gap's "
          f"thickness; their difference against 1/2 rho (v c / (2 g))^2 and the step's J_z / (h A)")
    print(f"{'frame':>5} {'t':>8} {'gap(cells)':>10} {'cells':>6} {'p pocket':>10} {'p above':>10} {'dp':>10} {'squeeze':>10} {'dp/sq':>7} {'dp(J)':>10}")
    for frame, path in sorted((int(p.stem[5:]), p) for p in run.glob("fluid*.airdump") if p.stem[5:].isdigit()):
        if frame == 0:
            continue
        td = dump_time(frame, fps)
        i = int(np.argmin(np.abs(ends - td)))
        if abs(ends[i] - td) > 1e-9:
            continue
        cells = Cells(path)
        zs = z0 + vz * td   # the sheet at the frame's end (the next step's x^n)
        g = zs - floor
        ctr = cells.centre
        inside = (cells.type == INTERIOR) & (ctr[:, 0] > lo[0]) & (ctr[:, 0] < hi[0]) & (ctr[:, 1] > lo[1]) & (ctr[:, 1] < hi[1])
        under = inside & (ctr[:, 2] > floor) & (ctr[:, 2] < zs)
        above = inside & (ctr[:, 2] > zs) & (ctr[:, 2] < zs + max(g, 2 * dx))
        p = -rho * cells.ch["pc"] / h[i]
        if under.sum() == 0 or above.sum() == 0:
            print(f"{frame:5d} {td:8.4f} {g / dx:10.3f} {int(under.sum()):6d} {'-':>10} (no pocket cells)")
            continue
        pu, pa = float(p[under].mean()), float(p[above].mean())
        est = 0.5 * rho * (v * c / (2 * g)) ** 2
        print(f"{frame:5d} {td:8.4f} {g / dx:10.3f} {int(under.sum()):6d} {pu:10.4f} {pa:10.4f} {pu - pa:10.4f} {est:10.4f} {(pu - pa) / est:7.3f} "
              f"{imp['Jz'][i] / (h[i] * area):10.4f}")


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("run", type=Path, help="the air_run output directory")
    p.add_argument("--alpha", type=float, default=None, help="V3: the angle of attack in degrees (default: from the mesh's normal)")
    p.add_argument("--U", type=float, default=None, help="V3: the stream's speed in m/s (default: the scene's inflow_velocity[0])")
    p.add_argument("--c", type=float, default=0.2, help="the plate's chord and span (V3) or the sheet's side (--pocket) in m (default 0.2)")
    p.add_argument("--rho", type=float, default=1.2, help="the air's density in kg/m^3 (default 1.2)")
    p.add_argument("--window", type=float, default=0.2, help="V3: the averaging window, the run's last seconds (default 0.2)")
    p.add_argument("--frame", type=int, default=None, help="V3: the dump of the tangential jump (default the last)")
    p.add_argument("--reduce", action="store_true", help="reduce the dumps into dump_summary.csv and stop")
    p.add_argument("--delete", action="store_true", help="--reduce: delete each reduced dump unless its frame is in --keep")
    p.add_argument("--keep", type=int, nargs="*", default=[], help="--reduce --delete: the frames whose dumps stay")
    p.add_argument("--rewrite-summary", action="store_true",
                   help="--reduce: rewrite a dump_summary.csv of an older version's columns with the current ones before appending")
    p.add_argument("--pocket", action="store_true", help="the landing pocket's analysis instead of V3's")
    p.add_argument("--v", type=float, default=0.5, help="--pocket: the sheet's speed in m/s (default 0.5)")
    args = p.parse_args()
    if not args.run.is_dir():
        fail(f"no such directory: {args.run}")
    if args.pocket:
        pocket(args, args.run)
        return
    if args.reduce:
        _, scene, box, _ = read_config(args.run)
        sheets = box.get("sheets") or []
        centre = np.array([0.5, 0.5, 0.5])
        if sheets and Path(sheets[0]["mesh"]).is_file():
            centre = read_obj(sheets[0]["mesh"])[0].mean(axis=0)
        U = float(box["inflow_velocity"][0]) if args.U is None else args.U
        done = reduce_run(args.run, args.delete, set(args.keep), float(box.get("rho", 1.2)), U if U else 1.0, centre, args.rewrite_summary)
        print(f"{args.run / SUMMARY}: {len(done)} dumps reduced")
        return
    v3(args, args.run)


if __name__ == "__main__":
    main()
