"""Read an existing W2 reference into memory and verify the decoded timeline. No media output."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[3]
BASE = "https://excitedbutter.github.io/STRING_web/media/w2/"
CLIPS = {"air", "liquid", "cards", "bread", "snow", "harp"}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def inspect(spec):
    name, frames, length = spec["clip"], spec["frames"], spec["bytes"]
    if name not in CLIPS or not 0 < length <= 16 * 1024 ** 2 or not 0 < frames <= 1000:
        raise ValueError("Unknown reference or implausible size")
    if not 0 <= spec["material_frame"] < spec["readout_frame"] <= spec["field_frame"] < frames:
        raise ValueError("Invalid material, readout or field time")
    if spec["edition"] != 12 or spec["fps"] != 30 or not spec["field_readout"]:
        raise ValueError("Expected a revision 12 reference with a field readout at 30 Hz")
    panel = spec["panel_frames"]
    labels = list(spec["field_readout"])
    start = spec["readout_frame"]
    if (len(panel) != frames - start or any(
            len(row) != len(labels) + 1 or row[0] != i
            or not all(isinstance(v, str) and v.strip() for v in row[1:])
            for i, row in enumerate(panel, start))):
        raise ValueError("Missing or invalid reference panel data")
    text = json.dumps([labels, panel], ensure_ascii=False, separators=(",", ":")).encode()
    if (sha(text) != spec["panel_sha256"]
            or panel[spec["field_frame"] - start][1:] != list(spec["field_readout"].values())):
        raise ValueError("Changed panel readings or field anchor")
    anchors = {str(spec[key]) for key in ("material_frame", "readout_frame", "field_frame")}
    if len(anchors) != 3 or set(spec["frame_sha256"]) != anchors:
        raise ValueError("Expected exactly three frame anchors")
    if any(not re.fullmatch("[a-f0-9]{64}", h) for h in spec["frame_sha256"].values()):
        raise ValueError("Invalid anchor digest")
    for key in ("sha256", "decoded_sha256", "records_sha256"):
        if not re.fullmatch("[a-f0-9]{64}", spec[key]):
            raise ValueError(f"Invalid {key}")
    return BASE + name + ".mp4?v=" + spec["sha256"][:12]


def read_reference(spec, folder):
    url = inspect(spec)
    path = folder / (spec["clip"] + ".mp4") if folder else None
    source = path.open("rb") if path else urlopen(url, timeout=60)
    with source:
        payload = source.read(spec["bytes"] + 1)
    if len(payload) != spec["bytes"] or sha(payload) != spec["sha256"]:
        raise ValueError(f"Reference bytes do not match {spec['clip']}")
    return payload


def decode(payload, count):
    """Check every decoded picture and its presentation timestamp, without storing pictures."""
    source = ["-v", "error", "-threads", "2", "-protocol_whitelist", "pipe", "-f", "mov", "-i", "pipe:0"]
    probe = subprocess.run(["ffprobe", *source, "-show_streams", "-of", "json"], check=True,
                           input=payload, stdout=subprocess.PIPE, timeout=90)
    streams = json.loads(probe.stdout)["streams"]
    expected = dict(codec_type="video", codec_name="h264", width=1280, height=720, pix_fmt="yuv420p",
                    avg_frame_rate="30/1", nb_frames=str(count))
    if len(streams) != 1 or any(streams[0].get(k) != v for k, v in expected.items()):
        raise ValueError("Expected one silent 1280×720 YUV420P H.264 stream at 30 Hz")
    result = subprocess.run(["ffmpeg", "-nostdin", "-xerror", *source, "-map", "0:v:0", "-fps_mode",
                             "passthrough", "-threads", "1", "-f", "framehash", "-hash", "sha256", "pipe:1"],
                            check=True, input=payload, stdout=subprocess.PIPE, timeout=180)
    lines = result.stdout.decode("ascii").splitlines()
    if "#tb 0: 1/30" not in lines:
        raise ValueError("The decoded frame clock differs from 30 Hz")
    frames = []
    for line in lines:
        if not line or line.startswith("#"):
            continue
        stream, dts, pts, duration, size, digest = (field.strip() for field in line.split(","))
        if (int(stream), int(dts), int(pts), int(duration), int(size)) != (0, len(frames), len(frames), 1, 1382400):
            raise ValueError(f"Unexpected frame clock or size at F{len(frames)}")
        if not re.fullmatch("[0-9a-f]{64}", digest):
            raise ValueError("Invalid decoded checksum")
        frames.append(digest)
    if len(frames) != count:
        raise ValueError(f"Expected {count} frames, found {len(frames)}")
    return frames


def signature(frames):
    return sha(b"".join(bytes.fromhex(h) for h in frames))


def verify(spec, folder, prepare=False):
    report = dict(clip=spec["clip"], reference=inspect(spec), solver_steps=0,
                  panel_frames=len(spec["panel_frames"]), panel_sha256=spec["panel_sha256"],
                  verified_reference=False, rendered=False, physically_reproduced=False)
    if not prepare:
        payload = read_reference(spec, folder)
        frames = decode(payload, spec["frames"])
        digest = signature(frames)
        if digest != spec["decoded_sha256"]:
            raise ValueError("Decoded YUV sequence differs from the reference")
        anchors = {str(spec[k]): frames[spec[k]] for k in ("material_frame", "readout_frame", "field_frame")}
        if anchors != spec["frame_sha256"]:
            raise ValueError("Reference anchor frames have changed")
        report.update(verified_reference=True, frames=len(frames), fps=30, sha256=sha(payload),
                      decoded_sha256=digest, frame_sha256=anchors, source="local" if folder else "published")
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path)
    p.add_argument("--film-root", type=Path, help="Directory of unmodified W2 clips for offline verification")
    p.add_argument("--prepare", action="store_true", help="Only inspect the shot manifest")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if args.out.resolve().is_relative_to(ROOT) or args.out.suffix != ".json":
        p.error("Use an external JSON file")
    result = verify(json.loads(args.manifest.read_text()), args.film_root, args.prepare)
    with args.out.open("x") as output:
        json.dump(result, output, indent=2)
        output.write("\n")
