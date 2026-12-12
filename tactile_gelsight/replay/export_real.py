"""export_real.py SEG : the per-frame parquet of a React pushT segment -> out/<seg>/real.npz (needs pyarrow; the solver's environment has none).
pose_<side> [n, 7] (m, quaternion xyzw, Z-up world), force_<side> [n] (N), new_<side> [n] (tactile frame is a new capture), valid_<side> [n]."""
import sys, os, numpy as np, pyarrow.parquet as pq
H = os.path.dirname(os.path.abspath(__file__)); SEG = sys.argv[1]; t = pq.read_table(f"{H}/data/pushT/meta/{SEG}.parquet").to_pydict(); o = {}
for s, S in (("left", "L"), ("right", "R")):
    o[f"pose_{S}"] = np.array(t[f"sensor_{s}_pose"]); o[f"force_{S}"] = np.array(t[f"force_{s}_normal_n"]); o[f"new_{S}"] = np.array(t[f"tactile_{s}_is_new"]); o[f"valid_{S}"] = np.array(t[f"pose_{s}_valid"])
d = f"{H}/out/{SEG.replace('/', '_')}"; os.makedirs(d, exist_ok=True); np.savez(f"{d}/real.npz", **o); print(d, len(o["force_L"]), "frames")
