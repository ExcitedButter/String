#!/usr/bin/env python
"""Render a water run of run_mpm.py (the pour scene; any folder of sim_*.ply
renders as water): the water as a reconstructed glossy surface, stray drops
as small spheres, the shells (container, test tube) as see-through glass, two
cameras side by side, one mp4 at real time.

    EGL_DEVICE=0 uv run python render_pour.py outputs/pour --out outputs/pour/pour.mp4
    EGL_DEVICE=0 uv run python render_pour.py outputs/pour --frames 0,45,60,80,107 --png-dir outputs/pour/png

Input: sim_*.ply (particle positions, metres) and, when the scene wrote one,
shells.npz (kinds, dims, thickness, poses (frames, shells, 13) = t, centre,
R row-major) as the pour scene writes it; the frame time comes from the poses
(else --frame-dt). The shells are meshed from their signed distance
(rigid_shell.shell_mesh) once in the body frame and moved per frame. Glass:
every view is drawn twice, with the shells collapsed and with them in place,
and the shells are blended in at --glass-alpha only where they are in front
of what the first pass drew, so the water inside stays visible and water in
front of a wall hides it as it should.
"""
import argparse
import glob
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
os.environ.setdefault("EGL_DEVICE", "0")
from render_mesh import look_at, read_frame_gl, read_ply  # noqa: E402  (flips pyglet to headless EGL)
from render_triview import (BG, TEAL, disable_distance_fog, draw_tag, font,  # noqa: E402
                            read_depth_gl, surface)
from rigid_shell import shell_mesh  # noqa: E402

import imageio.v2 as iio  # noqa: E402
import warp as wp  # noqa: E402
from newton import ModelBuilder  # noqa: E402
from newton.viewer import ViewerGL  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

WATER_COL = (0.20, 0.47, 0.84)
GLASS_COL = (0.80, 0.88, 0.94)
TABLE_COL = (0.90, 0.88, 0.84)
MAX_V, MAX_F = 2000000, 4000000


def load_run(run):
    plys = sorted(glob.glob(os.path.join(run, "sim_*.ply")),
                  key=lambda p: int(re.search(r"(\d+)\.ply$", p).group(1)))
    if not plys:
        raise SystemExit(f"no sim_*.ply in {run}")
    shells = None
    path = os.path.join(run, "shells.npz")
    if os.path.exists(path):
        with np.load(path, allow_pickle=False) as z:
            shells = dict(kinds=[str(k) for k in z["kinds"]], dims=z["dims"],
                          thickness=z["thickness"], poses=z["poses"],
                          spacing=float(z["spacing"]) if "spacing" in z.files else None)
    return plys, shells


def spacing_cm(p_cm, n=4000, seed=0):
    """Lattice spacing estimated from nearest-neighbour distances: for a
    lattice jittered over its whole cell the median distance is about 0.65 of
    the spacing (measured on the pour scene's sampling)."""
    rng = np.random.default_rng(seed)
    sub = p_cm[rng.choice(len(p_cm), min(n, len(p_cm)), replace=False)]
    d, _ = cKDTree(p_cm).query(sub, k=2)
    return float(np.median(d[:, 1])) / 0.65


def default_cams(shells, grid_hint):
    """Two cameras around the container (cm): a 3/4 view from the front-left
    and a side view along +y, the plane the tube tilts in."""
    if shells is not None and "box" in shells["kinds"]:
        k = shells["kinds"].index("box")
        c = shells["poses"][0, k, 1:4] * 100.0
        H = shells["dims"][k][2] * 100.0
        target = [c[0] + 3.0, c[1], c[2] + 0.5 * H + 8.0]
    else:
        target = [0.5 * grid_hint, 0.5 * grid_hint, 0.3 * grid_hint]
    t = np.asarray(target)
    return [
        {"name": "FRONT", "pos": (t + [-30.0, -50.0, 24.0]).tolist(), "target": target, "fov": 34.0},
        {"name": "SIDE", "pos": (t + [0.0, -64.0, 6.0]).tolist(), "target": target, "fov": 34.0},
    ]


def compose(panels, names, title, clock, right, caption, header=40, footer=34):
    pw, ph = panels[0].size
    W, H = len(panels) * pw, header + ph + footer
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    f_title, f_clock = font("DejaVuSans-Bold.ttf", 18), font("DejaVuSansMono.ttf", 15)
    f_small, f_label = font("DejaVuSans.ttf", 13), font("DejaVuSansMono-Bold.ttf", 12)
    for k, (p, n) in enumerate(zip(panels, names)):
        x0 = k * pw
        img.paste(p, (x0, header))
        d.rectangle([x0, header, x0 + pw - 1, header + ph - 1], outline=TEAL, width=1)
        draw_tag(d, x0 + 8, header + 8, n, f_label)
    cy = header // 2
    d.rectangle([14, cy - 6, 26, cy + 6], fill=TEAL)
    d.text((38, cy), title, font=f_title, fill=(238, 242, 244), anchor="lm")
    d.text((W // 2, cy), clock, font=f_clock, fill=(205, 214, 218), anchor="mm")
    d.text((W - 16, cy), right, font=f_small, fill=(128, 142, 148), anchor="rm")
    d.text((16, header + ph + footer // 2), caption, font=f_small, fill=(128, 142, 148), anchor="lm")
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", default=None, help="mp4 (default <run>/pour.mp4)")
    ap.add_argument("--frames", default=None, help="comma list: render only these frames as PNGs")
    ap.add_argument("--png-dir", default=None)
    ap.add_argument("--cams", default=None, help="json list of {name,pos,target,fov} (cm); default: two around the container")
    ap.add_argument("--panel", type=int, nargs=2, default=[960, 540])
    ap.add_argument("--ss", type=int, default=2, help="supersampling factor")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--frame-dt", type=float, default=1.0 / 30.0,
                    help="seconds of simulation per saved frame when there is no shells.npz")
    ap.add_argument("--spacing", type=float, default=None,
                    help="particle spacing (cm) for the iso level and the drop test; default: "
                         "from shells.npz, else estimated from nearest neighbours")
    ap.add_argument("--voxel", type=float, default=0.20, help="water surface voxel (cm)")
    ap.add_argument("--sigma", type=float, default=0.7, help="blur (voxels)")
    ap.add_argument("--iso-frac", type=float, default=0.5, help="iso level / interior density")
    ap.add_argument("--drops", type=float, default=None, metavar="R",
                    help="radius (cm) of the stray particles drawn as drops (those with fewer than 6 "
                         "neighbours within 2 spacings); 0 disables (default 0.8 x spacing)")
    ap.add_argument("--shell-voxel", type=float, default=0.1, help="shell mesh voxel (cm)")
    ap.add_argument("--glass-alpha", type=float, default=0.38)
    ap.add_argument("--no-table", action="store_true")
    ap.add_argument("--no-shadows", action="store_true")
    ap.add_argument("--case-id", default="06")
    ap.add_argument("--title", default="WATER: TEST TUBE POUR")
    ap.add_argument("--right-text", default=None)
    ap.add_argument("--caption", default=None)
    args = ap.parse_args()

    run = args.run_dir
    plys, shells = load_run(run)
    n_frames = len(plys)
    if shells is not None:
        times = shells["poses"][:, 0, 0]
        frame_dt = float(times[1] - times[0]) if len(times) > 1 else args.frame_dt
        if len(times) < n_frames:
            raise SystemExit(f"shells.npz has {len(times)} poses for {n_frames} frames")
    else:
        frame_dt = args.frame_dt
    p0 = read_ply(plys[0]) * 100.0
    if args.spacing:
        sp, how = args.spacing, "given"
    elif shells is not None and shells["spacing"]:
        sp, how = shells["spacing"] * 100.0, "from shells.npz"
    else:
        sp, how = spacing_cm(p0), "estimated from nearest neighbours"
    level = args.iso_frac * (args.voxel / sp) ** 3
    if args.drops is None:
        args.drops = 0.8 * sp
    print(f"[pour] {len(p0)} particles, spacing {sp:.3f} cm ({how}), voxel {args.voxel} cm, "
          f"iso level {level:.2f}, {n_frames} frames at {frame_dt * 1000:.2f} ms")
    grid_hint = float(np.ceil(p0.max() / 10.0) * 10.0)
    cams = json.load(open(args.cams)) if args.cams else default_cams(shells, grid_hint)

    # the shells, meshed once in their body frames (cm)
    shell_meshes = []
    if shells is not None:
        for k, kind in enumerate(shells["kinds"]):
            v, f = shell_mesh(kind, shells["dims"][k], float(shells["thickness"][k]),
                              args.shell_voxel / 100.0)
            shell_meshes.append((v.astype(np.float64) * 100.0, f.astype(np.int32)))
            print(f"[pour] {kind}: {len(v)} vertices")

    # a table slab under the container's outer bottom
    builder = ModelBuilder()
    if shells is not None and "box" in shells["kinds"] and not args.no_table:
        k = shells["kinds"].index("box")
        c = shells["poses"][0, k, 1:4] * 100.0
        top = c[2] - float(shells["thickness"][k]) * 100.0
        builder.add_shape_box(body=-1, xform=wp.transform((c[0], c[1], top - 1.5), wp.quat_identity()),
                              hx=40.0, hy=40.0, hz=1.5,
                              cfg=ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False))
        builder.shape_color[-1] = wp.vec3(*TABLE_COL)
    else:
        builder.add_shape_box(body=-1, xform=wp.transform((0.0, 0.0, -1000.0), wp.quat_identity()),
                              hx=0.1, hy=0.1, hz=0.1,
                              cfg=ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False))
    model = builder.finalize()
    state = model.state()

    disable_distance_fog()
    pw, ph = args.panel
    viewer = ViewerGL(width=pw * args.ss, height=ph * args.ss, headless=True)
    viewer.set_model(model)
    rnd = viewer.renderer
    rnd.draw_sky = False
    rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.82, 0.85, 0.89)
    rnd.ambient_sky = (0.56, 0.63, 0.80)
    rnd.ambient_ground = (0.36, 0.38, 0.43)
    rnd._light_color = (0.95, 0.93, 0.90)
    rnd.exposure = 1.3
    rnd.shadow_radius = 4.0
    rnd.draw_shadows = not args.no_shadows
    rnd.spotlight_enabled = False
    try:
        rnd.shadow_extents = 120.0
    except AttributeError:
        rnd._shadow_extents = 120.0
    viewer.begin_frame(0.0)
    viewer.log_state(state)
    viewer.end_frame()

    def shell_world(i, k):
        v, f = shell_meshes[k]
        pose = shells["poses"][i, k]
        c, R = pose[1:4] * 100.0, pose[4:13].reshape(3, 3)
        return (v @ R.T + c).astype(np.float32), f

    def render_views(i):
        p = read_ply(plys[i]) * 100.0
        v, f = surface(p, args.voxel, args.sigma, level)
        if len(v) > MAX_V or len(f) > MAX_F:
            raise RuntimeError(f"surface too dense: {len(v)} v {len(f)} f")
        vp = np.zeros((MAX_V, 3), np.float32)
        vp[: len(v)] = v if len(v) else 0.0
        fp = np.zeros((MAX_F, 3), np.int32)
        fp[: len(f)] = f
        water = (wp.array(vp, dtype=wp.vec3), wp.array(fp.flatten(), dtype=wp.int32))
        drops = None
        if args.drops > 0 and len(p) > 0:
            cnt = cKDTree(p).query_ball_point(p, r=2.0 * sp, return_length=True, workers=-1)
            loose = p[cnt < 6]
            if len(loose):
                drops = (wp.array(np.ascontiguousarray(loose, dtype=np.float32), dtype=wp.vec3),
                         wp.array(np.tile(np.array([WATER_COL], np.float32), (len(loose), 1)), dtype=wp.vec3))
        shells_w = [shell_world(i, k) for k in range(len(shell_meshes))]

        def draw(with_shells):
            viewer.begin_frame(i * frame_dt)
            viewer.log_state(state)
            q = viewer._qualify("/water") if hasattr(viewer, "_qualify") else "/water"
            if q in getattr(viewer, "objects", {}):
                viewer.objects[q].indices = None   # topology changes every frame
            viewer.log_mesh("/water", water[0], water[1], color=WATER_COL, roughness=0.12,
                            metallic=0.0, backface_culling=False)
            for k, (vw, fw) in enumerate(shells_w):
                vv = vw if with_shells else np.zeros_like(vw)
                viewer.log_mesh(f"/shell{k}", wp.array(vv, dtype=wp.vec3),
                                wp.array(fw.flatten(), dtype=wp.int32), color=GLASS_COL,
                                roughness=0.25, metallic=0.0, backface_culling=False)
            if drops is not None:
                viewer.log_points("/drops", drops[0], radii=args.drops, colors=drops[1])
            else:
                viewer.log_points("/drops", None)
            viewer.end_frame()

        out = []
        for cam in cams:
            viewer.set_camera(*look_at(cam["pos"], cam["target"]))
            viewer.camera.fov = float(cam["fov"])
            draw(False)
            bg, d_bg = read_frame_gl(viewer).astype(np.float32), read_depth_gl(viewer)
            if shells_w:
                draw(True)
                fg, d_fg = read_frame_gl(viewer).astype(np.float32), read_depth_gl(viewer)
                glass = (d_fg < d_bg - 1e-7)[..., None]
                a = args.glass_alpha
                frame = np.where(glass, a * fg + (1.0 - a) * bg, fg)
            else:
                frame = bg
            im = Image.fromarray(np.clip(frame + 0.5, 0, 255).astype(np.uint8))
            if args.ss > 1:
                im = im.resize((pw, ph), Image.LANCZOS)
            out.append(im)
        return out

    names = [c["name"] for c in cams]
    title = f"{args.case_id}   {args.title}".strip()
    count = f"{len(p0) / 1e6:.2f}M" if len(p0) >= 1e6 else f"{len(p0) / 1000.0:.0f}k"
    right = args.right_text or f"MPM, Tait water  |  {count} particles"
    caption = args.caption or (
        "Simulation: a test tube of water turned about its mouth over a container of water.  "
        "Water: weakly compressible Tait fluid (K 4e5 Pa, gamma 7); shells: slip walls on the MPM grid.")

    def composite(i, views):
        clock = f"simulation t = {i * frame_dt:6.2f} s   |   {args.fps * frame_dt:.2f}x playback"
        return compose(views, names, title, clock, right, caption)

    if args.frames:
        png_dir = args.png_dir or os.path.join(run, "pour_png")
        os.makedirs(png_dir, exist_ok=True)
        for i in [int(s) for s in args.frames.split(",")]:
            views = render_views(i)
            for n, v in zip(names, views):
                v.save(os.path.join(png_dir, f"{n}_{i:04d}.png"))
            composite(i, views).save(os.path.join(png_dir, f"pour_{i:04d}.png"))
            print(f"[pour] frame {i} -> {png_dir}")
        viewer.close()
        return

    out = args.out or os.path.join(run, "pour.mp4")
    writer = iio.get_writer(out, fps=args.fps, codec="libx264", quality=9,
                            macro_block_size=1, pixelformat="yuv420p")
    for i in range(n_frames):
        writer.append_data(np.asarray(composite(i, render_views(i))))
        if i % 20 == 0:
            print(f"[pour] frame {i}/{n_frames}")
    writer.close()
    viewer.close()
    print(f"[pour] wrote {out} ({n_frames} frames @ {args.fps} fps)")


if __name__ == "__main__":
    main()
