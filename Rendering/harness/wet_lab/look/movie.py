"""Stream, encode and verify one camera pair. Never opens an input for writing."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess as sp
import time

from PIL import Image, ImageChops, ImageStat

if __package__:
    from .composite import Composite, FRAME, HEIGHT, WIDTH, WINDOWS
else:
    from composite import Composite, FRAME, HEIGHT, WIDTH, WINDOWS

FF = ["ffmpeg", "-nostdin", "-v", "error", "-xerror", "-threads", "1",
      "-filter_threads", "1", "-hwaccel", "none"]
SPEC = dict(width=WIDTH, height=HEIGHT, codec_name="h264", pix_fmt="yuv420p",
            color_range="tv", color_space="bt709", color_primaries="bt709",
            color_transfer="bt709", avg_frame_rate="24/1", r_frame_rate="24/1",
            time_base="1/24000", start_pts=0)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    with Path(path).open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def inspect(path):
    args = ["ffprobe", "-v", "error", "-threads", "1", "-show_packets", "-show_streams",
            "-show_entries", "packet=pts,duration,flags:stream=" +
            ",".join([*SPEC, "nb_frames", "duration_ts", "level"]), "-of", "json", str(path)]
    info = json.loads(sp.check_output(args))
    stream, = info["streams"]
    for key, value in SPEC.items():
        require(stream.get(key) == value, f"Unsupported {key} in {path}")
    count = int(stream["nb_frames"])
    require(count > 0 and stream["duration_ts"] == count * 1000, "Invalid duration")
    packets = sorted(info["packets"], key=lambda p: p["pts"])
    require(len(packets) == count and all(p["pts"] == i*1000 and p["duration"] == 1000
            for i, p in enumerate(packets)), "Unexpected presentation timestamps")
    keys = [i for i, p in enumerate(packets) if "K" in p["flags"]]
    return stream, keys


def decode(path, count):
    args = FF + ["-i", str(path), "-map", "0:v", "-fps_mode", "passthrough",
                 "-pix_fmt", "yuv420p", "-threads:v", "1", "-f", "rawvideo", "-"]
    with sp.Popen(args, stdout=sp.PIPE) as decoder:
        data = bytearray(FRAME)
        try:
            for i in range(count):
                require(decoder.stdout.readinto(data) == FRAME, f"Short decode at frame {i}")
                yield data
            require(not decoder.stdout.read(1) and decoder.wait() == 0, "Decode failed")
        finally:
            if decoder.poll() is None:
                decoder.terminate()


def hud(data):
    # Pack top, bottom and vertical separator, including both chroma planes.
    result = bytearray()
    start = 0
    for scale in (1, 2, 2):
        width, height = WIDTH//scale, HEIGHT//scale
        end = start + width*height
        v = memoryview(data)[start:end]
        result.extend(v[:width*(60//scale)])
        result.extend(v[width*(1004//scale):])
        plane = Image.frombuffer("L", (width, height), v, "raw", "L", 0, 1)
        result.extend(plane.crop((1176//scale, 60//scale, 1180//scale, 1004//scale)).tobytes())
        start = end
    return bytes(result)


def reduction(data):
    y = Image.frombuffer("L", (WIDTH, HEIGHT), data, "raw", "L", 0, 1)
    return [y.crop((x, t, x+w, t+h)).reduce(4) for x, t, w, h in WINDOWS]


def psnr(a, b):
    rms = ImageStat.Stat(ImageChops.difference(a, b)).rms[0]
    return 20 * math.log10(255 / max(.001, rms))


def check_space(folder, maximum, reserve):
    stat = os.statvfs(folder)
    used = sum(p.stat().st_blocks*512 for p in folder.rglob("*") if not p.is_symlink())
    if used >= maximum or shutil.disk_usage(folder).free <= reserve or stat.f_favail < 1000:
        raise OSError("Insufficient space to continue this encode safely")


def verify(movie, refs, keys):
    stream, encoded_keys = inspect(movie)
    require(keys == encoded_keys, "Seek points differ from the master")
    require(int(stream["nb_frames"]) == len(refs) and stream["level"] <= 51, "Stream mismatch")
    with movie.open("rb") as f:
        header = f.read(128000)
        require(header.index(b"moov") < header.index(b"mdat"), "Missing fast start")
    hud_scores, scores = [], [[], []]
    luminances, peaks, motion = [[], []], [[], []], [[], []]
    previous = None
    for i, data in enumerate(decode(movie, len(refs))):
        saved_hud, cameras = refs[i]
        size = (len(saved_hud), 1)
        hud_scores.append(psnr(Image.frombytes("L", size, saved_hud), Image.frombytes("L", size, hud(data))))
        current = reduction(data)
        for j, view in enumerate(current):
            scores[j].append(psnr(view, cameras[j]))
            stat = ImageStat.Stat(view)
            require(stat.stddev[0] > 8, f"Flat view at frame {i}")
            luminances[j].append(stat.mean[0])
            peaks[j].append(stat.extrema[0][1])
            if previous:
                motion[j].append(ImageStat.Stat(ImageChops.difference(view, previous[j])).mean[0])
        previous = current
    require(min(hud_scores) > 35, f"HUD quality below threshold: {min(hud_scores)}")
    require(all(min(s) > 34 for s in scores), "Camera readback differs from composite")
    require(all(max(m) > .2 for m in motion), "No motion in at least one view")
    return dict(stream=stream, decoded_frames=len(refs), seek_frames=encoded_keys,
                min_hud_yuv_psnr_db=round(min(hud_scores), 3),
                min_quarter_y_psnr_db=[round(min(s), 3) for s in scores],
                mean_luma=[round(sum(s)/len(s), 2) for s in luminances],
                peak_luma=list(map(max, peaks)),
                peak_motion=[round(max(s), 2) for s in motion])


def produce(src, release, dst, library, low_key, crf, budget, reserve):
    require(dst.suffix == ".mp4" and dst.name != "latest.mp4", "Use a candidate name")
    parts = (dst, dst.with_suffix(".release.json"), dst.with_suffix(".checks.json"))
    require(all(not os.path.lexists(p) for p in parts), "Candidate must have a fresh name")
    original = sha(src)
    metadata = sha(release)
    info = json.loads(release.read_text())
    require(info["sha256"] == original, "Stale source and release pair")
    stream, keys = inspect(src)
    count = int(stream["nb_frames"])
    cues = {round(ms * 24 / 1000) for ms, _ in info["cues"]}
    require(all(0 <= cue < count for cue in cues), "Chapter outside timeline")
    check_space(dst.parent, budget, reserve)
    args = FF + ["-f", "rawvideo", "-s", f"{WIDTH}x{HEIGHT}", "-pix_fmt", "yuv420p", "-r", "24",
                 "-i", "-", "-an", "-vf", "setsar=1", "-c:v", "libx264", "-preset", "medium",
                 "-crf", str(crf), "-threads:v", "2", "-x264-params", "lookahead_threads=1:sync-lookahead=0",
                 "-pix_fmt", "yuv420p", "-colorspace", "bt709", "-color_primaries", "bt709",
                 "-color_trc", "bt709", "-color_range", "tv", "-g", "48", "-keyint_min", "5",
                 "-force_key_frames", "expr:" + "+".join(f"eq(n,{k})" for k in keys),
                 "-movflags", "+faststart", "-video_track_timescale", "24000"]
    start = time.monotonic()
    refs = []
    raw_luma = [0., 0.]
    tmp = dst.with_name(f".{dst.stem}-{os.getpid()}.mp4")
    created = []
    tmp.touch(exist_ok=False)
    try:
        with Composite(library, low_key) as comp, sp.Popen(args + ["-y", str(tmp)], stdin=sp.PIPE) as proc:
            try:
                for i, frame in enumerate(decode(src, count)):
                    check_space(dst.parent, budget, reserve)
                    original_hud = hud(frame)
                    for j, view in enumerate(reduction(frame)):
                        raw_luma[j] += ImageStat.Stat(view).mean[0] / count
                    comp.apply(frame)
                    require(hud(frame) == original_hud, "Overlay modified before encoding")
                    refs.append((original_hud, reduction(frame)))
                    proc.stdin.write(frame)
                    if i % 60 == 0:
                        print(dst.stem, i, count, round(time.monotonic()-start, 1), flush=True)
                proc.stdin.close()
                require(proc.wait() == 0, "Encoder failed")
            finally:
                if proc.poll() is None:
                    proc.terminate()
        check_space(dst.parent, budget, reserve)
        checks = verify(tmp, refs, keys)
        require(sha(src) == original and sha(release) == metadata, "Input changed during encoding")
        require(all(a-b > 20 for a, b in zip(raw_luma, checks["mean_luma"])), "Expected a visible finish")
        info["sha256"] = sha(tmp)
        checks.update(source_sha256=original, source_release_sha256=metadata, sha256=info["sha256"],
                      source_mean_luma=[round(v, 2) for v in raw_luma], bytes=tmp.stat().st_size,
                      source_hud_preserved_before_encoding=True, low_key=low_key, crf=crf,
                      elapsed_seconds=round(time.monotonic()-start, 2), filter_sha256=sha(library))
        for name, obj in zip(parts[1:], (info, checks)):
            with name.open("x") as f:
                created.append(name)
                json.dump(obj, f, ensure_ascii=False, indent=2)
                f.write("\n")
        os.link(tmp, dst)
    except BaseException:
        for name in created:
            name.unlink()
        raise
    finally:
        tmp.unlink()
    print(dst.name, checks["bytes"], checks["min_hud_yuv_psnr_db"], checks["elapsed_seconds"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("src", "release", "dst", "library"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--low-key", action="store_true")
    parser.add_argument("--crf", type=float, default=18)
    parser.add_argument("--budget", type=int, default=177_000_000)
    parser.add_argument("--reserve", type=int, default=320_000_000)
    produce(**vars(parser.parse_args()))
