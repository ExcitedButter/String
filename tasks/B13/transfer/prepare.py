"""Index user-supplied clips without changing their timestamps or raw bytes."""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import cv2
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def external_output(path):
    out = Path(path).resolve()
    root = HERE.parents[2]
    if out == root or root in out.parents:
        raise ValueError("Run outputs must be outside the repository (SW_OUT).")
    out.mkdir(parents=True, exist_ok=True)
    return out


def prepare(videos, out, config):
    records = []
    for key, path in videos.items():
        path = path.resolve(strict=True)
        probe = json.loads(subprocess.check_output([
            "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_streams",
            "-show_frames", "-show_entries",
            "stream=width,height,avg_frame_rate,time_base,duration,nb_frames:frame=best_effort_timestamp_time",
            "-of", "json", str(path)], text=True))
        stream = probe["streams"][0]
        times = [float(f["best_effort_timestamp_time"]) for f in probe["frames"]]
        if not times or any(b <= a for a, b in zip(times, times[1:])):
            raise ValueError(f"Missing or nonmonotonic frame timestamps: {path}")
        write_json(out / "inputs" / f"clip{key}_timestamps.json", times)
        requested = sorted(set([v["time_s"] for v in config["views"] if v["video"] == key]
                               + [e["window_s"][0] for e in config["events"][key]]
                               + [5.0 * i for i in range(int(times[-1] // 5) + 1)]))
        cap = cv2.VideoCapture(str(path))
        frames = []
        for t in requested:
            frame_id = min(range(len(times)), key=lambda i: abs(times[i] - t))
            cap.set(cv2.CAP_PROP_POS_FRAMES, frame_id)
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError(f"Cannot decode {path}, frame {frame_id}")
            name = f"frames/clip{key}_{t:08.3f}.png"
            (out / "frames").mkdir(exist_ok=True)
            if not cv2.imwrite(str(out / name), frame):
                raise OSError(f"Cannot write {name}")
            frames.append({"requested_s": t, "frame_index": frame_id,
                           "native_pts_s": times[frame_id], "file": name})
        cap.release()
        sheet = Image.new("RGB", (4 * 242, ((len(frames) + 3) // 4) * 346), "white")
        draw = ImageDraw.Draw(sheet)
        for i, item in enumerate(frames):
            im = Image.open(out / item["file"]).convert("RGB")
            im.thumbnail((242, 320))
            x, y = (i % 4) * 242, (i // 4) * 346
            sheet.paste(im, (x, y + 26))
            draw.text((x + 4, y + 5), f"clip {key} | {item['native_pts_s']:.3f}s", fill="black")
        sheet.save(out / f"clip{key}_contact_sheet.jpg")
        records.append({"id": f"clip{key}", "path": str(path), "sha256": sha256(path),
                        "video": stream, "decoded_frame_count": len(times),
                        "timestamps": f"inputs/clip{key}_timestamps.json", "frames": frames})
    manifest = {"capture": config["capture"], "datasets": records,
                "config_sha256": sha256(HERE / "config.json"),
                "annotation_basis": "Manual visual review; coarse event windows, not measured contact or fluid states",
                "events": config["events"]}
    write_json(out / "inputs.json", manifest)
    return manifest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video1", required=True, type=Path)
    parser.add_argument("--video2", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    result = prepare({"1": args.video1, "2": args.video2}, external_output(args.out),
                     json.loads((HERE / "config.json").read_text()))
    print(json.dumps({"datasets": [{k: r[k] for k in ["id", "decoded_frame_count", "sha256"]}
                                   for r in result["datasets"]]}, indent=2))
