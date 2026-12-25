"""Where the T's top edge crosses each real tactile image, for the replay's gel-height calibration.
    edge_row.py SEG T0 T1
In the pushT recordings the sensors press on the T's side walls and the wall's top edge shows as one straight line across the gel.
For frames in [T0, T1] with recorded normal force > 2 N, the row where |frame - untouched frame| (averaged along the row) is largest.
Writes out/<seg>/edge_rows.json: per side the median row as a fraction of the image height (0 = top), its quartiles and the count."""
import sys, os, json, subprocess, numpy as np
H = os.path.dirname(os.path.abspath(__file__)); SEG, T0, T1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]); D = f"{H}/out/{SEG.replace('/', '_')}"
VID = f"{H}/data/pushT/videos/{SEG}"; real = np.load(f"{D}/real.npz"); tr = np.arange(len(real["force_L"])) / 30.0; W, Hh = 320, 240


def frames(stream, t_a, n, fps):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", "%.4f" % t_a, "-i", f"{VID}/{stream}.mp4", "-vf", f"fps={fps},scale={W}:{Hh}", "-frames:v", str(n), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True).stdout
    return np.frombuffer(raw, np.uint8).reshape(-1, Hh, W, 3).astype(float)


out = {}
for s, Sd in (("left", "L"), ("right", "R")):
    allf = frames(f"tactile_{s}", 0, 2000, 5); f5 = np.interp(np.arange(len(allf)) / 5.0, tr, real[f"force_{Sd}"]); bg = np.median(allf[f5 < 0.3], 0) if (f5 < 0.3).sum() >= 5 else np.median(allf, 0)
    n = int((T1 - T0) * 15); F = frames(f"tactile_{s}", T0, n, 15); tj = T0 + np.arange(len(F)) / 15.0; fj = np.interp(tj, tr, real[f"force_{Sd}"])
    rows = np.array([10 + np.argmax(np.abs(F[j] - bg).sum(2)[:, 20:-20].mean(1)[10:-10]) for j in range(len(F)) if fj[j] > 2.0]) / Hh
    out[Sd] = dict(row=float(np.median(rows)), q25=float(np.percentile(rows, 25)), q75=float(np.percentile(rows, 75)), n=int(len(rows)))
    print(Sd, out[Sd])
json.dump(out, open(f"{D}/edge_rows.json", "w"), indent=1)
