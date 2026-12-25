"""subset_run.py RUN OUT FIRST LAST [--copy]

Make a run folder that holds only frames FIRST..LAST of RUN (the sim_*.ply
and hand_*.npz pairs, plus motion.npz and log.npz), as symlinks or, with
--copy, as copies. render_triview.py renders every frame of the folder it is
given, so this is how a clip of a run is rendered with other cameras or a
different caption:

    uv run python tools/subset_run.py run run_ball 1600 1976
    EGL_DEVICE=0 uv run python render_triview.py run_ball --out snowball_ball_closeup.mp4 \
        --cams cams/cams_ball.json --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5

The frame numbers in the file names are kept, so the clock in the title bar
still shows the simulation time (frame / 30 s).
"""
import argparse
import os
import shutil


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("first", type=int)
    ap.add_argument("last", type=int)
    ap.add_argument("--copy", action="store_true", help="copy the files instead of symlinking")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    names = [f"sim_{f:010d}.ply" for f in range(a.first, a.last + 1)]
    names += [f"hand_{f:06d}.npz" for f in range(a.first, a.last + 1)]
    names += [n for n in ("motion.npz", "log.npz") if os.path.exists(os.path.join(a.run, n))]
    n = 0
    for name in names:
        src, dst = os.path.realpath(os.path.join(a.run, name)), os.path.join(a.out, name)
        if not os.path.exists(src):
            raise SystemExit(f"missing: {src}")
        if os.path.lexists(dst):
            os.remove(dst)
        if a.copy:
            shutil.copyfile(src, dst)
        else:
            os.symlink(src, dst)
        n += 1
    print(f"[subset] {n} files for frames {a.first}..{a.last} -> {a.out}")


if __name__ == "__main__":
    main()
