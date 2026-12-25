"""aero_view's recorded frames to an MP4 and a frame strip (S3 Task 11; app/aero_view/README.md).

    uv run --project tool/plane python tool/aero_video.py FRAMES_DIR [-o OUT.mp4] [--fps 50] [--every K] [--size WxH]
                                                          [--strip N | --strip-frames n1,n2,...] [--strip-cols C]
                                                          [--strip-out PATH] [--no-video] [--crf 18] [--glob 'frame_*.png']

FRAMES_DIR holds the PNGs of `aero_view --record` (frame_<n>.png), taken in the order of the last number in their names. The MP4
is H.264 (libx264, yuv420p, -crf 18 by default, +faststart) through the ffmpeg binary that imageio-ffmpeg ships: every K-th PNG
(--every, default 1) at --fps frames per second (default 50: a run of 200 frames per second recorded every 4th frame plays at
real time), each scaled to --size (default: the first PNG's size, cropped to even numbers, which 4:2:0 H.264 needs). It is
written to OUT (default: FRAMES_DIR's name with .mp4, beside the directory), and read back with ffmpeg to report its frame count.
--strip N also writes N frames evenly spaced over the selection (the first and the last among them for N >= 2; the middle one for
N = 1), side by side in one PNG (--strip-out, default OUT's name with _strip.png); --strip-frames takes the strip's frames by
their number instead (the n of frame_<n>.png, in the order given, each among the selection); --strip-cols C lays the strip out in
rows of C frames (the last row filled with white); --no-video writes the strip alone, each frame at --size. A failure to read a
PNG, or of ffmpeg, exits with status 1 and the reason (an argument refused by the parser: status 2).

Needs imageio, imageio-ffmpeg and Pillow: main dependencies of tool/plane's environment (`uv sync --project tool/plane`); in
another Python, `pip install imageio imageio-ffmpeg pillow`. The argument handling and the frame selection need none of them
(the tests).
"""
from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path


def parse_size(text: str) -> tuple[int, int]:
    """'WxH' -> (W, H): even numbers from 2 to 8192 (4:2:0 H.264 needs even dimensions)."""
    m = re.fullmatch(r"(\d+)[xX](\d+)", text.strip())
    if not m:
        raise ValueError(f"size {text!r}: WxH expected, e.g. 1920x1080")
    w, h = int(m.group(1)), int(m.group(2))
    if not (2 <= w <= 8192 and 2 <= h <= 8192):
        raise ValueError(f"size {text!r}: 2 to 8192 pixels each way")
    if w % 2 or h % 2:
        raise ValueError(f"size {text!r}: even width and height (H.264 4:2:0)")
    return w, h


def parse_frame_numbers(text: str) -> list[int]:
    """'40,120,172' -> [40, 120, 172]: frame numbers >= 0, each once."""
    parts = [s.strip() for s in text.split(",")]
    if not parts or any(not re.fullmatch(r"\d+", s) for s in parts):
        raise ValueError(f"{text!r}: comma-separated frame numbers (>= 0) expected, e.g. 40,120,192")
    numbers = [int(s) for s in parts]
    if len(set(numbers)) != len(numbers):
        raise ValueError(f"{text!r}: a frame named twice")
    return numbers


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="aero_video.py",
                                description="aero_view's PNG frames to an H.264 MP4 and a frame strip (app/aero_view/README.md)")
    p.add_argument("frames_dir", type=Path, help="the directory aero_view --record wrote (frame_<n>.png)")
    p.add_argument("-o", "--output", type=Path, default=None, help="the MP4 (default: FRAMES_DIR's name with .mp4, beside it)")
    p.add_argument("--fps", type=float, default=50.0, help="frames per second of the MP4 (default 50)")
    p.add_argument("--every", type=int, default=1, help="take every K-th PNG (default 1: all)")
    p.add_argument("--size", type=str, default=None, help="WxH of the MP4's frames, even numbers (default: the PNGs' size)")
    p.add_argument("--strip", type=int, default=None, metavar="N", help="also write N evenly spaced frames side by side in one PNG")
    p.add_argument("--strip-frames", type=str, default=None, metavar="n1,n2,...",
                   help="the strip's frames by their number (frame_<n>.png), in this order, instead of --strip N")
    p.add_argument("--strip-cols", type=int, default=None, metavar="C", help="the strip in rows of C frames (default: one row)")
    p.add_argument("--strip-out", type=Path, default=None, help="the strip PNG (default: OUT's name with _strip.png)")
    p.add_argument("--no-video", action="store_true", help="write the strip alone (needs --strip or --strip-frames)")
    p.add_argument("--crf", type=int, default=18, help="libx264's constant rate factor, 0 (lossless) to 51 (default 18)")
    p.add_argument("--glob", type=str, default="frame_*.png", help="the PNGs of FRAMES_DIR to take (default frame_*.png)")
    return p


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """The command line, checked: a bad value exits through argparse (SystemExit 2) with the reason."""
    parser = build_parser()
    a = parser.parse_args(argv)
    if not (a.fps > 0 and math.isfinite(a.fps)):
        parser.error(f"--fps {a.fps}: a positive number expected")
    if a.every < 1:
        parser.error(f"--every {a.every}: 1 or more expected")
    if a.strip is not None and a.strip < 1:
        parser.error(f"--strip {a.strip}: 1 or more expected")
    if a.strip is not None and a.strip_frames is not None:
        parser.error("--strip N or --strip-frames n1,n2,..., not both")
    if a.strip_frames is not None:
        try:
            a.strip_frames = parse_frame_numbers(a.strip_frames)
        except ValueError as e:
            parser.error(f"--strip-frames: {e}")
    if a.strip_cols is not None and a.strip_cols < 1:
        parser.error(f"--strip-cols {a.strip_cols}: 1 or more expected")
    if a.no_video and a.strip is None and a.strip_frames is None:
        parser.error("--no-video needs --strip N or --strip-frames n1,n2,...")
    if not 0 <= a.crf <= 51:
        parser.error(f"--crf {a.crf}: 0 to 51 expected")
    if a.size is not None:
        try:
            a.size = parse_size(a.size)
        except ValueError as e:
            parser.error(f"--size: {e}")
    if a.output is None:
        a.output = default_output(a.frames_dir)
    if a.strip_out is None:
        a.strip_out = strip_path(a.output)
    return a


def default_output(frames_dir: Path) -> Path:
    """FRAMES_DIR's name with .mp4, beside the directory: output/s3/task11/side -> output/s3/task11/side.mp4."""
    d = Path(frames_dir)
    if d.name in ("", ".", ".."):   # a directory given as . or .. has its name only once resolved
        d = d.resolve()
    return d.parent / (d.name + ".mp4")


def strip_path(output: Path) -> Path:
    """The strip beside the MP4: side.mp4 -> side_strip.png."""
    return Path(output).with_name(Path(output).stem + "_strip.png")


def frame_key(path: Path) -> tuple[int, str]:
    """The order of the frames: the last number in the file's stem (frame_00012 -> 12), then the name."""
    numbers = re.findall(r"\d+", Path(path).stem)
    return (int(numbers[-1]) if numbers else -1, Path(path).name)


def list_frames(frames_dir: Path, pattern: str = "frame_*.png") -> list[Path]:
    """The PNGs of the directory matching the pattern, in frame order; ValueError when there is none."""
    d = Path(frames_dir)
    if not d.is_dir():
        raise ValueError(f"{d}: not a directory")
    frames = sorted((p for p in d.glob(pattern) if p.is_file()), key=frame_key)
    if not frames:
        raise ValueError(f"{d}: no file matching {pattern}")
    return frames


def select(frames: list, every: int) -> list:
    """Every K-th frame from the first."""
    if every < 1:
        raise ValueError("every must be >= 1")
    return list(frames[::every])


def strip_indices(n_frames: int, n: int) -> list[int]:
    """N indices evenly spaced over n_frames: the first and the last for N >= 2, the middle one for N = 1."""
    if n < 1 or n_frames < 1:
        raise ValueError("a strip needs at least one frame")
    if n > n_frames:
        raise ValueError(f"a strip of {n} frames from {n_frames}")
    if n == 1:
        return [(n_frames - 1) // 2]
    return [int(math.floor(i * (n_frames - 1) / (n - 1) + 0.5)) for i in range(n)]


def pick_frames(frames: list[Path], numbers: list[int]) -> list[Path]:
    """The frames with these numbers (frame_key), in the order given; ValueError naming a number the selection does not hold."""
    by_number = {frame_key(p)[0]: p for p in frames}
    missing = [n for n in numbers if n not in by_number]
    if missing:
        raise ValueError(f"--strip-frames: frame {', '.join(map(str, missing))} not among the selected PNGs "
                         f"({frame_key(frames[0])[0]} to {frame_key(frames[-1])[0]}, {len(frames)} of them)")
    return [by_number[n] for n in numbers]


def strip_grid(n: int, cols: int | None) -> tuple[int, int]:
    """The strip's (rows, columns) for n frames in rows of cols (one row when cols is None or >= n)."""
    c = n if cols is None else max(1, min(cols, n))
    return -(-n // c), c


def even_size(size: tuple[int, int]) -> tuple[int, int]:
    """A frame size with even numbers, rounded down (the frames are cropped by at most a pixel each way)."""
    w, h = size
    return w - w % 2, h - h % 2


# ----------------------------------------------------------------------------------------------- the image work (Pillow, imageio)
def load_rgb(path: Path, size: tuple[int, int]):
    """A PNG as an RGB uint8 array of the given size: scaled when its size differs by more than the odd pixel, else cropped."""
    import imageio.v3 as iio
    import numpy as np
    from PIL import Image

    a = iio.imread(path)
    if a.ndim == 2:
        a = np.stack([a] * 3, axis=-1)
    a = a[..., :3]
    h, w = a.shape[:2]
    if (w, h) != size:
        if (w - w % 2, h - h % 2) == size:
            a = a[:size[1], :size[0]]
        else:
            a = np.asarray(Image.fromarray(np.ascontiguousarray(a)).resize(size, Image.LANCZOS))
    return np.ascontiguousarray(a, dtype=np.uint8)


def frame_size(first: Path, size: tuple[int, int] | None) -> tuple[int, int]:
    if size is not None:
        return size
    from PIL import Image

    with Image.open(first) as im:
        return even_size(im.size)


def write_video(frames: list[Path], output: Path, fps: float, size: tuple[int, int], crf: int = 18) -> tuple[int, float]:
    """The MP4 (H.264, yuv420p) through imageio-ffmpeg; returns ffmpeg's frame count and duration of the file read back."""
    import imageio_ffmpeg

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    writer = imageio_ffmpeg.write_frames(str(output), size, fps=fps, codec="libx264", pix_fmt_out="yuv420p", quality=None,
                                         macro_block_size=1, output_params=["-crf", str(crf), "-preset", "medium",
                                                                           "-movflags", "+faststart"])
    writer.send(None)
    try:
        for p in frames:
            writer.send(load_rgb(p, size).tobytes())
    finally:
        writer.close()
    return imageio_ffmpeg.count_frames_and_secs(str(output))


def write_strip(frames: list[Path], output: Path, size: tuple[int, int], cols: int | None = None) -> tuple[int, int]:
    """The frames side by side in one PNG, in rows of cols (the last row filled with white); returns its size."""
    import numpy as np
    from PIL import Image

    rows, c = strip_grid(len(frames), cols)
    w, h = size
    strip = np.full((rows * h, c * w, 3), 255, dtype=np.uint8)
    for i, p in enumerate(frames):
        r, k = divmod(i, c)
        strip[r * h:(r + 1) * h, k * w:(k + 1) * w] = load_rgb(p, size)
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(strip).save(output)
    return strip.shape[1], strip.shape[0]


def main(argv: list[str] | None = None) -> int:
    a = parse_args(argv)
    # the frames, a PNG Pillow cannot read, ffmpeg's failures (imageio-ffmpeg raises OSError writing, RuntimeError reading back) and
    # a missing package: the reason and status 1, not a traceback
    try:
        frames = select(list_frames(a.frames_dir, a.glob), a.every)
        picked = None
        if a.strip is not None:
            picked = [frames[i] for i in strip_indices(len(frames), a.strip)]
        elif a.strip_frames is not None:
            picked = pick_frames(frames, a.strip_frames)
        size = frame_size(frames[0], a.size)
        if not a.no_video:
            n, secs = write_video(frames, a.output, a.fps, size, a.crf)
            print(f"{a.output}: {len(frames)} frames ({frame_key(frames[0])[0]} to {frame_key(frames[-1])[0]}, every {a.every}), "
                  f"{size[0]}x{size[1]}, {a.fps:g} fps, H.264 crf {a.crf}; read back: {n} frames, {secs:.3f} s")
            if n != len(frames):
                print(f"aero_video.py: {a.output}: {n} frames read back, {len(frames)} written", file=sys.stderr)
                return 1
        if picked is not None:
            w, h = write_strip(picked, a.strip_out, size, a.strip_cols)
            rows, cols = strip_grid(len(picked), a.strip_cols)
            print(f"{a.strip_out}: frames {', '.join(str(frame_key(p)[0]) for p in picked)} in {rows} row(s) of {cols}, {w}x{h}")
    except ValueError as e:   # the tool's own refusals (no frames, a strip frame missing)
        print(f"aero_video.py: {e}", file=sys.stderr)
        return 1
    except (OSError, RuntimeError, ImportError) as e:
        print(f"aero_video.py: {type(e).__name__}: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
