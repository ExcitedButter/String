"""Tests of tool/aero_video.py (S3 Task 11): its argument handling, the frame order and selection, the strip's indices and the
default paths need neither ffmpeg nor an image library; the strip is checked on tiny PNGs written here (Pillow), and a tiny MP4
round trip runs when imageio-ffmpeg is installed (it is a main dependency of tool/plane's environment). No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_aero_video.py
"""
from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path

import numpy as np
import pytest

TOOL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if TOOL not in sys.path:
    sys.path.insert(0, TOOL)
import aero_video as av  # noqa: E402

HAS_PIL = importlib.util.find_spec("PIL") is not None
HAS_FFMPEG = importlib.util.find_spec("imageio_ffmpeg") is not None and importlib.util.find_spec("imageio") is not None


# ----------------------------------------------------------------------------------------------- arguments
def test_defaults(tmp_path):
    a = av.parse_args([str(tmp_path / "side")])
    assert a.fps == 50.0 and a.every == 1 and a.size is None and a.strip is None and a.crf == 18 and not a.no_video
    assert a.glob == "frame_*.png"
    assert a.output == tmp_path / "side.mp4"
    assert a.strip_out == tmp_path / "side_strip.png"


def test_explicit_values(tmp_path):
    a = av.parse_args([str(tmp_path / "f"), "-o", str(tmp_path / "v.mp4"), "--fps", "25", "--every", "4", "--size", "1280x720",
                       "--strip", "5", "--crf", "23"])
    assert a.fps == 25.0 and a.every == 4 and a.size == (1280, 720) and a.strip == 5 and a.crf == 23
    assert a.output == tmp_path / "v.mp4" and a.strip_out == tmp_path / "v_strip.png"
    a = av.parse_args([str(tmp_path / "f"), "--strip", "3", "--strip-out", str(tmp_path / "s.png"), "--no-video"])
    assert a.no_video and a.strip_out == tmp_path / "s.png"


@pytest.mark.parametrize("bad", [
    ["--fps", "0"], ["--fps", "-50"], ["--fps", "nan"], ["--every", "0"], ["--strip", "0"], ["--no-video"],
    ["--crf", "52"], ["--crf", "-1"], ["--size", "1920"], ["--size", "1921x1080"], ["--size", "1920x1081"],
    ["--size", "0x0"], ["--size", "10000x1080"], ["--size", "axb"], ["--every", "two"], ["--unknown", "1"],
])
def test_refused(tmp_path, bad, capsys):
    with pytest.raises(SystemExit) as e:
        av.parse_args([str(tmp_path / "f")] + bad)
    assert e.value.code == 2
    assert "error" in capsys.readouterr().err


def test_strip_frames_args(tmp_path):
    a = av.parse_args([str(tmp_path / "f"), "--strip-frames", "40, 120,192", "--strip-cols", "4", "--no-video"])
    assert a.strip_frames == [40, 120, 192] and a.strip_cols == 4 and a.no_video and a.strip is None
    assert av.parse_frame_numbers("0") == [0]


@pytest.mark.parametrize("bad", [
    ["--strip-frames", ""], ["--strip-frames", "a,b"], ["--strip-frames", "40,-1"], ["--strip-frames", "40,40"],
    ["--strip-frames", "40,"], ["--strip-frames", "40", "--strip", "2"], ["--strip-cols", "0"], ["--strip-cols", "-2"],
])
def test_strip_frames_refused(tmp_path, bad, capsys):
    with pytest.raises(SystemExit) as e:
        av.parse_args([str(tmp_path / "f")] + bad)
    assert e.value.code == 2
    assert "error" in capsys.readouterr().err


def test_pick_frames_and_grid():
    frames = [Path(f"frame_{n:05d}.png") for n in (0, 4, 8, 12)]
    assert [p.name for p in av.pick_frames(frames, [8, 0])] == ["frame_00008.png", "frame_00000.png"]
    with pytest.raises(ValueError, match="frame 6 not among the selected PNGs"):
        av.pick_frames(frames, [4, 6])
    assert av.strip_grid(8, 4) == (2, 4)
    assert av.strip_grid(5, 2) == (3, 2)
    assert av.strip_grid(3, None) == (1, 3)
    assert av.strip_grid(3, 10) == (1, 3)
    assert av.strip_grid(1, 1) == (1, 1)


def test_parse_size():
    assert av.parse_size("1920x1080") == (1920, 1080)
    assert av.parse_size("640X360") == (640, 360)
    with pytest.raises(ValueError, match="even"):
        av.parse_size("641x360")


def test_default_paths(tmp_path, monkeypatch):
    assert av.default_output(Path("output/s3/task11/side")) == Path("output/s3/task11/side.mp4")
    assert av.default_output(Path("output/s3/task11/side/")) == Path("output/s3/task11/side.mp4")
    monkeypatch.chdir(tmp_path)
    assert av.default_output(Path(".")) == tmp_path.parent / (tmp_path.name + ".mp4")
    assert av.strip_path(Path("a/b/side.mp4")) == Path("a/b/side_strip.png")


# ----------------------------------------------------------------------------------------------- the frames
def touch(d: Path, names):
    d.mkdir(parents=True, exist_ok=True)
    for n in names:
        (d / n).write_bytes(b"")


def test_frame_order_and_glob(tmp_path):
    touch(tmp_path, ["frame_00010.png", "frame_2.png", "frame_00001.png", "frame_00400.png", "notes.txt", "side_strip.png"])
    frames = av.list_frames(tmp_path)
    assert [p.name for p in frames] == ["frame_00001.png", "frame_2.png", "frame_00010.png", "frame_00400.png"]
    assert [p.name for p in av.list_frames(tmp_path, "*.png")][-1] == "frame_00400.png"   # side_strip.png has no number: first
    assert av.list_frames(tmp_path, "*.png")[0].name == "side_strip.png"
    assert av.frame_key(Path("frame_00012.png")) == (12, "frame_00012.png")


def test_no_frames(tmp_path):
    with pytest.raises(ValueError, match="no file matching"):
        av.list_frames(tmp_path)
    with pytest.raises(ValueError, match="not a directory"):
        av.list_frames(tmp_path / "missing")
    assert av.main([str(tmp_path)]) == 1


def test_select_every():
    assert av.select(list(range(10)), 1) == list(range(10))
    assert av.select(list(range(10)), 3) == [0, 3, 6, 9]
    assert av.select(list(range(10)), 20) == [0]
    with pytest.raises(ValueError):
        av.select([1, 2], 0)


def test_strip_indices():
    assert av.strip_indices(5, 5) == [0, 1, 2, 3, 4]
    assert av.strip_indices(10, 5) == [0, 2, 5, 7, 9]
    assert av.strip_indices(201, 2) == [0, 200]
    assert av.strip_indices(7, 1) == [3]
    assert av.strip_indices(1, 1) == [0]
    for n_frames in (2, 3, 17, 401):
        for n in range(1, min(n_frames, 9) + 1):
            idx = av.strip_indices(n_frames, n)
            assert len(idx) == n and idx == sorted(set(idx)) and 0 <= idx[0] and idx[-1] <= n_frames - 1
            if n >= 2:
                assert idx[0] == 0 and idx[-1] == n_frames - 1
    with pytest.raises(ValueError):
        av.strip_indices(3, 4)
    with pytest.raises(ValueError):
        av.strip_indices(3, 0)


def test_even_size():
    assert av.even_size((1920, 1080)) == (1920, 1080)
    assert av.even_size((1921, 1081)) == (1920, 1080)


# ----------------------------------------------------------------------------------------------- the images (Pillow; ffmpeg)
def write_pngs(d: Path, colors, size=(32, 16)):
    from PIL import Image

    d.mkdir(parents=True, exist_ok=True)
    for i, c in enumerate(colors):
        Image.new("RGB", size, tuple(int(v) for v in c)).save(d / f"frame_{10 * i:05d}.png")


@pytest.mark.skipif(not HAS_PIL, reason="Pillow is not installed")
def test_strip(tmp_path):
    from PIL import Image

    colors = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0), (0, 255, 255)]
    write_pngs(tmp_path / "f", colors, size=(9, 7))   # odd: cropped to 8 x 6
    assert av.main([str(tmp_path / "f"), "--strip", "3", "--no-video"]) == 0
    strip = np.asarray(Image.open(tmp_path / "f_strip.png"))
    assert strip.shape == (6, 24, 3)
    for k, c in enumerate([colors[0], colors[2], colors[4]]):
        assert (strip[:, 8 * k:8 * (k + 1)] == np.array(c, dtype=np.uint8)).all()
    # scaled to --size
    assert av.main([str(tmp_path / "f"), "--strip", "2", "--no-video", "--size", "16x12", "--strip-out", str(tmp_path / "s.png")]) == 0
    assert Image.open(tmp_path / "s.png").size == (32, 12)


@pytest.mark.skipif(not (HAS_PIL and HAS_FFMPEG), reason="imageio-ffmpeg is not installed")
def test_mp4_round_trip(tmp_path, capsys):
    import imageio_ffmpeg

    rng = np.random.default_rng(0)
    write_pngs(tmp_path / "f", rng.integers(0, 256, size=(7, 3)))
    assert av.main([str(tmp_path / "f"), "--fps", "25"]) == 0
    out = tmp_path / "f.mp4"
    assert out.is_file() and out.stat().st_size > 0
    n, secs = imageio_ffmpeg.count_frames_and_secs(str(out))
    assert n == 7 and secs == pytest.approx(7 / 25, abs=0.01)
    assert "read back: 7 frames" in capsys.readouterr().out
    reader = imageio_ffmpeg.read_frames(str(out))
    meta = next(reader)
    assert tuple(meta["size"]) == (32, 16) and meta["fps"] == pytest.approx(25.0)
    # every other frame, scaled
    assert av.main([str(tmp_path / "f"), "--every", "2", "--size", "64x32", "-o", str(tmp_path / "half.mp4")]) == 0
    assert imageio_ffmpeg.count_frames_and_secs(str(tmp_path / "half.mp4"))[0] == 4
    assert tuple(next(imageio_ffmpeg.read_frames(str(tmp_path / "half.mp4")))["size"]) == (64, 32)


@pytest.mark.skipif(not HAS_PIL, reason="Pillow is not installed")
def test_strip_by_frames_in_rows(tmp_path, capsys):
    from PIL import Image

    colors = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0), (0, 255, 255)]
    write_pngs(tmp_path / "f", colors, size=(8, 6))   # frame_00000 to frame_00040
    assert av.main([str(tmp_path / "f"), "--strip-frames", "30,0,40", "--strip-cols", "2", "--no-video"]) == 0
    assert "frames 30, 0, 40 in 2 row(s) of 2, 16x12" in capsys.readouterr().out
    strip = np.asarray(Image.open(tmp_path / "f_strip.png"))
    assert strip.shape == (12, 16, 3)
    tiles = {(0, 0): colors[3], (0, 1): colors[0], (1, 0): colors[4], (1, 1): (255, 255, 255)}   # the last row filled with white
    for (r, c), color in tiles.items():
        assert (strip[6 * r:6 * (r + 1), 8 * c:8 * (c + 1)] == np.array(color, dtype=np.uint8)).all()
    # a frame the selection does not hold (frame 10 is not every 2nd): the reason, status 1
    assert av.main([str(tmp_path / "f"), "--every", "2", "--strip-frames", "0,10", "--no-video"]) == 1
    assert "frame 10 not among the selected PNGs" in capsys.readouterr().err


@pytest.mark.skipif(not HAS_PIL, reason="Pillow is not installed")
def test_unreadable_png_exits_1(tmp_path, capsys):
    write_pngs(tmp_path / "f", [(1, 2, 3), (4, 5, 6)])
    (tmp_path / "f" / "frame_00010.png").write_bytes(b"not a png")
    assert av.main([str(tmp_path / "f"), "--strip", "2", "--no-video"]) == 1
    err = capsys.readouterr().err
    assert err.startswith("aero_video.py: ") and "frame_00010.png" in err and "Traceback" not in err


@pytest.mark.skipif(not (HAS_PIL and HAS_FFMPEG), reason="imageio-ffmpeg is not installed")
def test_ffmpeg_failure_exits_1(tmp_path, capsys):
    write_pngs(tmp_path / "f", [(10, 20, 30)] * 3)
    out = tmp_path / "out.mp4"
    out.mkdir()   # ffmpeg cannot write its file where a directory is
    assert av.main([str(tmp_path / "f"), "-o", str(out)]) == 1
    err = capsys.readouterr().err
    assert ("aero_video.py: RuntimeError" in err or "aero_video.py: OSError" in err) and "Traceback" not in err


@pytest.mark.skipif(not HAS_PIL, reason="Pillow is not installed")
def test_missing_ffmpeg_package_exits_1(tmp_path, capsys, monkeypatch):
    write_pngs(tmp_path / "f", [(10, 20, 30)] * 2)
    monkeypatch.setitem(sys.modules, "imageio_ffmpeg", None)   # `import imageio_ffmpeg` raises ImportError
    assert av.main([str(tmp_path / "f")]) == 1
    assert "aero_video.py: ModuleNotFoundError" in capsys.readouterr().err
