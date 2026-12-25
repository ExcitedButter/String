#!/usr/bin/env python
"""Direct console for the String_World FEM harp: every request runs the real solver (cs_run), then the body/sound model,
and optionally the renderer. Binds to 127.0.0.1 only. Start: python server.py [--port 8791] [--gpu 0]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os, re, subprocess, threading, time, uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np

FEM = (_sw.FEM)
ENV = (_sw.ENV)
HERE = os.path.dirname(os.path.abspath(__file__)); JOBS = _sw.task_output(HERE, "jobs"); os.makedirs(JOBS, exist_ok=True)
LAYOUT = _sw.load_json(f"{FEM}/asset/harp/harp_layout.json"); STR = {s["name"]: s for s in LAYOUT["strings"]}
BASE = _sw.load_json(f"{FEM}/app/config/harp_pluck_angled.json"); DT = BASE["simulation"]["dt"]
CAMS = {c["name"]: c for c in _sw.load_json(f"{FEM}/asset/harp/cams.json")}
jobs, lock, ARGS = {}, threading.Lock(), None


def build_config(name, events, ring):
    cfg = json.loads(json.dumps(BASE)); cols = [c for c in cfg["colliders"] if c["name"] != "plectrum"]; names = []; meta = []; last = 0
    for k, e in enumerate(events):
        s = STR[e["note"]]; P = np.array(s["pluck_cm"]) / 100.0; u = np.array(s["dir"]); w = np.cross([1.0, 0, 0], u); w /= np.linalg.norm(w)
        d = 1.0 * np.array([1.0, 0, 0]) + e["across"] * w; d /= np.linalg.norm(d)
        if e["side"] == "right": d[0] = -d[0]                                   # come from the other side of the string plane
        travel = 2 * 0.025 / max(abs(d[0]), 0.2); sf = int(round(e["t"] / DT)); ef = sf + int(round(travel / e["speed"] / DT)); last = max(last, ef)
        nm = "plectrum_%d" % k; names.append(nm)
        cols.append({"name": nm, "type": "tri", "file": "harp/plectrum.obj", "thickness": 0.0, "friction": 0.3, "translation": (P - 0.5 * travel * d).tolist(),
                     "motion": {"type": "translation", "velocity": (e["speed"] * d).tolist(), "start_frame": sf, "end_frame": ef}})
        meta.append({**e, "f0": s["f0"], "material": s["material"], "point_m": P.tolist(), "start_frame": sf, "end_frame": ef, "t_cross_s": round((sf + ef) / 2 * DT, 3)})
    cfg["colliders"] = cols; cfg["strings"]["colliders"] = names
    cfg["simulation"].update(frames=last + int(round(ring / DT)), output_dir=_sw.FEM_OUTPUT + "/" + name, save_every=20, checkpoint_every=100000)
    cfg["_events"] = meta
    return cfg


def sh(cmd, log):
    with open(log, "a") as f:
        return subprocess.call(["bash", "-c", f"source {ENV} && export CUDA_VISIBLE_DEVICES={ARGS.gpu} EGL_DEVICE={ARGS.gpu} && cd {FEM} && {cmd}"], stdout=f, stderr=subprocess.STDOUT)


def camera(job):
    c = job["req"]["camera"]
    if c in CAMS: return dict(CAMS[c])
    P = np.array(STR[job["req"]["events"][0]["note"]]["pluck_cm"])
    if c == "CLOSE": return {"name": "CLOSE", "pos": (P + [-55, 8, 6]).tolist(), "target": P.tolist(), "fov": 30.0}
    return {"name": "AWAY", "pos": [-150.0, 150.0, 40.0], "target": [0.0, 150.0, -40.0], "fov": 40.0}      # looks at the floor beside the column: the strings are out of view


def run(job):
    with lock:
        jid = job["id"]; d = os.path.join(JOBS, jid); os.makedirs(d, exist_ok=True); log = f"{d}/log.txt"; name = "console_" + jid; t0 = time.time()
        try:
            cfg = build_config(name, job["req"]["events"], job["req"]["ring"]); json.dump(cfg, open(f"{d}/config.json", "w"), indent=1)
            job.update(stage="simulating", frames=cfg["simulation"]["frames"], events=cfg["_events"])
            if sh(f"build/release/cs_run {d}/config.json", f"{d}/sim.log"): raise RuntimeError("solver failed, see sim.log")
            job["t_sim"] = round(time.time() - t0, 1)
            cont = [int(m.group(1)) for m in re.finditer(r"strings: (\d+) of \d+ in contact", open(f"{d}/sim.log").read())]
            job["contact_steps"] = sum(1 for c in cont if c > 0); job["stuck"] = bool(cont) and sum(1 for c in cont[-50:] if c > 0) > 25
            job["stage"] = "synthesizing sound"; t1 = time.time()
            if sh(f"python tool/harp_sound.py {_sw.FEM_OUTPUT}/{name} --out {d}/sound.wav --report {d}/sound.json", log): raise RuntimeError("sound model failed")
            rep = _sw.load_json(f"{d}/sound.json"); job.update(peak_pa=rep["peak_pa"], rms_pa=rep["rms_pa"], t_sound=round(time.time() - t1, 1))
            sh(f"python tool/analyze_harp.py {_sw.FEM_OUTPUT}/{name} > {d}/analyze.txt", log)
            rows = []
            for ln in open(f"{d}/analyze.txt"):
                p = ln.split()
                if len(p) >= 7 and p[0] in STR:
                    try: rows.append({"note": p[0], "f0": float(p[1]), "peak_hz": float(p[2]), "cents": float(p[3]), "t60": p[4], "fmax_n": float(p[5]), "amp_mm": float(p[6])})
                    except ValueError: pass
            job["sounded"] = rows; job["audio"] = f"/file/{jid}/sound.wav"
            if job["req"]["video"]:
                job["stage"] = "rendering video"; t2 = time.time(); json.dump([camera(job)], open(f"{d}/cams.json", "w"))
                if sh(f"python tool/render_harp.py --run {_sw.FEM_OUTPUT}/{name} --config {d}/config.json --cams {d}/cams.json --out {d}/clip.mp4 --isolated --iso-size 960 510 --ss 1 --audio --title 'String_World console {jid}'", log):
                    job["video_error"] = "render failed, see log.txt"
                else:
                    os.replace(f"{d}/clip_{camera(job)['name']}.mp4", f"{d}/view.mp4"); job["video"] = f"/file/{jid}/view.mp4"
                job["t_render"] = round(time.time() - t2, 1)
            job["stage"] = "done"
        except Exception as e:
            job.update(stage="error", error=str(e))
        job["t_total"] = round(time.time() - t0, 1); json.dump(job, open(f"{d}/job.json", "w"), indent=1)


class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)): body = json.dumps(body).encode()
        self.send_response(code); self.send_header("Content-Type", ctype); self.send_header("Content-Length", str(len(body))); self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(body)
    def do_GET(self):
        p = self.path.split("?")[0]
        if p == "/": return self.send(200, open(f"{HERE}/index.html", "rb").read(), "text/html; charset=utf-8")
        if p == "/strings": return self.send(200, [{"n": s["name"], "f0": s["f0"], "len": s["length_cm"], "mat": s["material"].split()[0]} for s in LAYOUT["strings"]])
        m = re.fullmatch(r"/status/([0-9a-f]{8})", p)
        if m and m.group(1) in jobs: return self.send(200, jobs[m.group(1)])
        m = re.fullmatch(r"/file/([0-9a-f]{8})/(sound\.wav|view\.mp4|config\.json|log\.txt|sim\.log|analyze\.txt)", p)
        if m and os.path.exists(f"{JOBS}/{m.group(1)}/{m.group(2)}"):
            ct = {"wav": "audio/wav", "mp4": "video/mp4", "json": "application/json"}.get(m.group(2).split(".")[-1], "text/plain; charset=utf-8")
            return self.send(200, open(f"{JOBS}/{m.group(1)}/{m.group(2)}", "rb").read(), ct)
        self.send(404, {"error": "not found"})
    def do_POST(self):
        if self.path != "/run": return self.send(404, {"error": "not found"})
        try:
            r = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0)))); ev = []
            for e in r["events"][:12]:
                if e["note"] not in STR: raise ValueError("unknown string " + str(e["note"]))
                ev.append({"note": e["note"], "t": min(max(float(e["t"]), 0.05), 20.0), "speed": min(max(float(e.get("speed", 0.3)), 0.05), 1.0),
                           "across": min(max(float(e.get("across", 0.3)), -1.0), 1.0), "side": "right" if e.get("side") == "right" else "left"})
            if not ev: raise ValueError("no pluck given")
            req = {"events": ev, "ring": min(max(float(r.get("ring", 2.0)), 0.3), 10.0), "video": bool(r.get("video")), "camera": r.get("camera") if r.get("camera") in ("LEFT", "FRONT", "RIGHT", "CLOSE", "AWAY") else "LEFT"}
        except Exception as e: return self.send(400, {"error": str(e)})
        job = {"id": uuid.uuid4().hex[:8], "req": req, "stage": "queued"}; jobs[job["id"]] = job
        threading.Thread(target=run, args=(job,), daemon=True).start(); self.send(200, job)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--port", type=int, default=8791); ap.add_argument("--gpu", type=int, default=0); ARGS = ap.parse_args()
    print(f"String_World console on http://127.0.0.1:{ARGS.port} (GPU {ARGS.gpu})", flush=True)
    ThreadingHTTPServer(("127.0.0.1", ARGS.port), H).serve_forever()
