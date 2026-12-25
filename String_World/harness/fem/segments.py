"""Run closed-loop FEM experiments with explicit restart boundaries.

The solver only replays keyframes, so a policy cannot react inside one run. This harness cuts an episode into SEGMENTS:

    runner = SegmentRunner(run_dir, hand_mesh, fingers=["left_thumb"], make_cfg=make_cfg, objects=[...], mu=0.8, fc=dict(K=500, F_max=1.0))
    runner.append(kf0)                      # {side: float [n, n_vertices, 3] (m)}: the first call starts with the INITIAL frame
    sig = runner.run()                      # simulate up to the last appended keyframe; returns the tactile signals of that segment
    while not done:
        kf = policy(sig)                    # the caller turns its decision into the next hand keyframes (IK + FK, CPU)
        runner.append(kf); sig = runner.run()

How a segment is run (the workable way found for keyframed colliders): every segment is the SAME scene with LONGER keyframe
files (the frames already simulated are never changed), started with `simulation.restart` at the absolute step of the last
checkpoint (`ckpt_x/ckpt_v_<step>.npy`, float64 positions + velocities of every vertex) and `frames` = the new absolute end
step. The solver evaluates keyframed colliders at the absolute step, so no zero-offset trick is needed. All segments write
into one output directory, so `x_<step>.npy` / `springs_<step>.npy` read as one run.

The tactile signal is that of fem_spring/compliant_hand.py: each force-controlled link is a stiff tet body tied to its
commanded pose by force-capped springs. Per saved step and link, `run()` returns
    force [n, 3]   N, world: force of the tie on the link (= minus contact force minus weight when quasi-static)
    cmd [n, 3], act [n, 3]   m, world: commanded and simulated position of the link's reference point (centroid of its tie anchors)
    saturated [n, 3], error_mm [n], t [n], steps [n]
What is NOT in a checkpoint: the contact multipliers and the lagged friction normal forces. Measured (onesheet/runs/plate1 against
plate1_one, a thumb pressed and sheared on a fixed plate of friction 0.5, 28 segments against one piece, 2100 steps):
  - without contact the segmented run is BITWISE the one-piece run (every x file equal up to the first contact, step 1050);
  - with contact, every restart starts with ONE FRICTION-LESS STEP (the friction force uses the previous step's normal force, which a
    restart does not have). Normal forces are unaffected (0.56 N in both), but whatever shear a contact stores is partly released at
    each restart: with 0.1 s segments the sliding thumb read T/N = 0.21 where the one-piece run reads 0.497 (the set 0.5), and the
    positions differ by up to 0.9 mm.
RULE: a measurement that depends on friction building up (a rub / slip test, a friction-held drag) must lie INSIDE one segment; put the
segment boundaries where nothing is held by a loaded friction contact, or accept one free step of slip there (a sheet held in a pinch
against its own weight moves well below a micron in that step). Cost of a segment: 0.7-1.5 s of solver start-up (scene load, 13 k
collider vertices) + 0.6-0.9 s of preparation (keyframe files, compliant links) + 0.1-0.5 s of reading, against 0.06-0.5 s per step.

Use the spring solver for ordinary segments. The card-table experiment
selects the checkpoint build and explicitly requests contact restoration.
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import glob, json, math, os, subprocess, sys, time
import numpy as np

from String_World.solvers.FEM.extensions.bimanual import compliant_hand  # noqa: E402
from String_World.harness.fem.segment_driver import SegmentDriver


class SegmentRunner:
    def __init__(self, run_dir, hand_mesh, fingers, make_cfg, objects=(), mu=None, fc=None, fps=50.0, dt=0.002, save_every=5,
                 solver=_sw.CS_RUN_SPRING, solver_cwd=compliant_hand.SOLVER_CWD, post_install=None, extra_sim=None, verbose=True, restore_contacts=False):
        """run_dir:    everything goes here (asset/ = growing hand keyframes + compliant links, sim/ = solver output, seg_<k>.json/.log)
        hand_mesh:  {side: dict(F=int [m, 3], links={link: [lo, hi]})}: the baked hand colliders' triangles and per-link vertex ranges
        fingers:    compliant_hand.build `fingers` (force-controlled links); fc: its keyword arguments (K, F_max, zeta, friction, mu_hand...)
        make_cfg:   () -> scene dict WITHOUT the hands and without the simulation block's frames/restart (bodies, colliders, materials,
                    contact, newton, linear_solver...). Must return the same scene every time.
        objects, mu: passed to CompliantHand.install (pair friction link-object); post_install(cfg, ch): last edits of the scene dict."""
        self.dir = os.path.abspath(run_dir); self.asset = os.path.join(self.dir, "asset"); self.sim = os.path.join(self.dir, "sim"); self.fcdir = os.path.join(self.asset, "fc")
        for d in (self.asset, self.sim): os.makedirs(d, exist_ok=True)
        self.mesh, self.fingers, self.make_cfg, self.objects, self.mu = hand_mesh, list(fingers), make_cfg, list(objects), mu
        self.fc = dict(K=500.0, F_max=1.0, zeta=1.0, friction=0.8, mu_hand=0.5); self.fc.update(fc or {})
        self.fps, self.dt, self.save_every = float(fps), float(dt), int(save_every); self.sub = int(round(1.0 / fps / dt))
        self.solver, self.cwd, self.post, self.extra_sim, self.verbose = solver, solver_cwd, post_install, dict(extra_sim or {}), verbose
        self.restore_contacts = restore_contacts
        self.driver = SegmentDriver(solver, solver_cwd) if os.environ.get("SW_FEM_REUSE") == "1" else None
        self.kf = {s: [] for s in hand_mesh}; self.step = 0; self.seg = 0; self.meta_file = os.path.join(self.fcdir, "compliant_meta.json")
        self.log = []                     # per segment: steps, wall times
        self._x0 = None; self._pose = {}

    # ---------------------------------------------------------------- keyframes
    @property
    def n_frames(self): return sum(len(k) for k in next(iter(self.kf.values())))

    @property
    def end_step(self): return (self.n_frames - 1) * self.sub

    def append(self, kf):
        """kf: {side: [n, n_vertices, 3] metres}. The very first call must start with the initial frame (frame 0)."""
        for s in self.kf: self.kf[s].append(np.asarray(kf[s], dtype=np.float32))

    def _write_asset(self):
        for s, parts in self.kf.items():
            K = np.concatenate(parts, 0); self.kf[s] = [K]
            np.save(os.path.join(self.asset, "hand_%s_kf.npy" % s), np.concatenate([K, K[-1:]], 0))     # one padding frame (never reached)
            obj = os.path.join(self.asset, "hand_%s.obj" % s)
            if not os.path.exists(obj): compliant_hand.write_obj(obj, K[0].astype(np.float64), self.mesh[s]["F"])
        json.dump(dict(first=0, last=self.n_frames, fps=self.fps, phases=[], scene_cm={}, links={s: m["links"] for s, m in self.mesh.items()}),
                  open(os.path.join(self.asset, "hand_meta.json"), "w"))

    # ---------------------------------------------------------------- one segment
    def run(self, timeout=None):
        """Simulate from the current step to the last appended keyframe. Returns the signals of the new steps."""
        t0 = time.time(); start, end = self.step, self.end_step
        assert end > start, "append keyframes first"
        self._write_asset()
        ch = compliant_hand.build(self.asset, self.fcdir, self.fingers, substeps=self.sub, report_error=(self.seg == 0), **self.fc)
        cfg = self.make_cfg()
        sim = cfg.setdefault("simulation", {})
        sim.update(dt=self.dt, frames=int(end), output_dir=self.sim, save_bgeo=False, save_npy=True, save_every=self.save_every,
                   checkpoint_every=int(math.gcd(start, end)) if start > 0 else int(end))
        sim.setdefault("gravity", [0, 0, -9.81]); sim.setdefault("abort_after_capped_steps", 20); sim.update(self.extra_sim)
        if start > 0:
            sim["restart"] = {"step": int(start), "positions": os.path.join(self.sim, "ckpt_x_%d.npy" % start), "velocities": os.path.join(self.sim, "ckpt_v_%d.npy" % start)}
            if self.restore_contacts:
                contacts = os.path.join(self.sim, "ckpt_contact_%d.bin" % start)
                if os.path.exists(contacts):
                    sim["restart"]["contact"] = contacts
        ch.install(cfg, objects=self.objects, mu=self.mu)
        if self.post: self.post(cfg, ch)
        cp = os.path.join(self.dir, "seg_%03d.json" % self.seg); json.dump(cfg, open(cp, "w"), indent=1)
        t1 = time.time()
        with open(os.path.join(self.dir, "seg_%03d.log" % self.seg), "w") as lg:
            if self.driver is not None:
                rc = self.driver.run(cp, lg, timeout=timeout)
            else:
                rc = subprocess.run([self.solver, cp], cwd=self.cwd, stdout=lg, stderr=subprocess.STDOUT, timeout=timeout).returncode
        t2 = time.time()
        st = os.path.join(self.sim, "stats.csv"); solve_s = float("nan")
        if os.path.exists(st):
            os.replace(st, os.path.join(self.sim, "stats_seg%03d.csv" % self.seg))
            try:
                with open(os.path.join(self.sim, "stats_seg%03d.csv" % self.seg)) as f:
                    hd = f.readline().strip().split(","); col = hd.index("time_ms") if "time_ms" in hd else -1
                    solve_s = sum(float(l.split(",")[col]) for l in f if l.strip()) / 1e3 if col >= 0 else float("nan")
            except Exception: pass
        ok = rc == 0 and os.path.exists(os.path.join(self.sim, "ckpt_x_%d.npy" % end))
        rec = dict(seg=self.seg, start=int(start), end=int(end), rc=rc, prep_s=t1 - t0, solver_wall_s=t2 - t1, solver_steps_s=solve_s, restart_overhead_s=(t2 - t1) - solve_s)
        if not ok:
            self.log.append(rec); raise RuntimeError("segment %d (steps %d..%d) failed: rc %d, see %s" % (self.seg, start, end, rc, os.path.join(self.dir, "seg_%03d.log" % self.seg)))
        sig = self.signals(start, end); rec["read_s"] = time.time() - t2; self.log.append(rec)
        if self.verbose: print("[seg %d] steps %d..%d  prep %.1fs  solver %.1fs (steps %.1fs, start-up %.1fs)  read %.1fs" % (self.seg, start, end, rec["prep_s"], rec["solver_wall_s"], solve_s, rec["restart_overhead_s"], rec["read_s"]), flush=True)
        self.step = end; self.seg += 1
        return sig

    # ---------------------------------------------------------------- reading
    def signals(self, start, end):
        """Signals of the saved steps in (start, end] (and step 0 with the first segment)."""
        steps = [s for s in range((start // self.save_every) * self.save_every, end + 1, self.save_every) if (s > start or start == 0)]
        r = compliant_hand.read_run(self.sim, self.meta_file, steps=steps); meta = _sw.load_json(self.meta_file)
        if self._x0 is None: self._x0 = np.load(os.path.join(self.sim, "x_0.npy")).astype(np.float64)
        out = {}
        for name, g in meta["links"].items():
            d = r[name]; ib = d["body_anchor_vertices"]
            if name not in self._pose: self._pose[name] = np.array(g["anchors"])
            z = np.load(g["pose"]); a0 = self._pose[name]
            cmd_f = (np.einsum("fij,nj->fni", z["R"].astype(np.float64), a0) + z["p"].astype(np.float64)[:, None]).mean(1)       # per keyframe
            fr = np.asarray(d["steps"]) / float(self.sub); f0 = np.clip(np.floor(fr).astype(int), 0, len(cmd_f) - 1); f1 = np.clip(f0 + 1, 0, len(cmd_f) - 1); w = (fr - f0)[:, None]
            cmd = (1 - w) * cmd_f[f0] + w * cmd_f[f1]
            act = np.array([np.load(os.path.join(self.sim, "x_%d.npy" % s))[ib].astype(np.float64).mean(0) for s in d["steps"]])
            out[name] = dict(t=d["t"], steps=np.asarray(d["steps"]), force=d["force"], force_norm=d["force_norm"], cmd=cmd, act=act, error_mm=d["error_mm"], saturated=d["saturated"])
        return out

    def all_signals(self): return self.signals(0, self.step)

    def summary(self):
        ov = [r["restart_overhead_s"] for r in self.log if r["rc"] == 0]; pr = [r["prep_s"] for r in self.log]
        return dict(segments=len(self.log), steps=int(self.step), solver_wall_s=float(sum(r["solver_wall_s"] for r in self.log)), solver_steps_s=float(np.nansum([r["solver_steps_s"] for r in self.log])),
                    restart_overhead_mean_s=float(np.nanmean(ov)) if ov else None, restart_overhead_max_s=float(np.nanmax(ov)) if ov else None, prep_mean_s=float(np.mean(pr)) if pr else None, log=self.log)


def concat(sigs):
    """Join the per-segment signal dicts of SegmentRunner.run into one."""
    out = {}
    for name in sigs[0]:
        out[name] = {k: np.concatenate([np.asarray(s[name][k]) for s in sigs], 0) for k in sigs[0][name]}
    return out


def compare_runs(sim_a, sim_b, steps=None):
    """Largest position difference (m) between two runs of the same scene, per common saved step: [(step, max |dx|, rms)]."""
    sa = {int(os.path.basename(f)[2:-4]) for f in glob.glob(os.path.join(sim_a, "x_*.npy"))}; sb = {int(os.path.basename(f)[2:-4]) for f in glob.glob(os.path.join(sim_b, "x_*.npy"))}
    res = []
    for s in sorted(sa & sb):
        if steps is not None and s not in steps: continue
        a = np.load(os.path.join(sim_a, "x_%d.npy" % s)).astype(np.float64); b = np.load(os.path.join(sim_b, "x_%d.npy" % s)).astype(np.float64)
        d = np.linalg.norm(a - b, axis=1); res.append((s, float(d.max()), float(np.sqrt((d ** 2).mean())), bool(np.array_equal(a, b))))
    return res
