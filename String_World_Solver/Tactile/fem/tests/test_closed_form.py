#!/usr/bin/env python
"""The ray caster against closed forms and against itself (analytic string versus the two-pass mesh path). No run needed.
  python tests/test_closed_form.py"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import os, sys
import numpy as np
import trimesh
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from String_World_Solver.Tactile.fem.tacmap import CapsuleChain, MeshTarget, deform_quantize, deform_dequantize, blur, deform_map, load_sensor_map, sense

FAILED = []


def check(name, ok, detail=""):
    print("%s  %-58s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok: FAILED.append(name)


def flat_grid(half=0.004, pitch=1e-4):
    """A flat sensing patch in z = 0; the finger is below it, so the rays go along -z."""
    g = np.arange(-half, half + 1e-12, pitch); X, Y = np.meshgrid(g, g, indexing="ij")
    O = np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], 1); U = np.tile([0.0, 0.0, -1.0], (len(O), 1))
    return O, U, X.shape


def test_quantize():
    d = np.array([0.0, 1e-6, 0.0001, 0.000499, 0.0005, 0.001, 0.005149, 0.0052, 0.02])
    ref = []
    for v in d * 1e3:                                             # Sharpa's deform_quantize, written out per value
        q = v / 5e-3 if v < 0.5 else (v - 0.5) / 3e-2 + 100
        ref.append(int(min(max(q, 0), 255)))
    got = deform_quantize(d)
    check("quantisation equals Sharpa's formula", np.array_equal(got, ref), str(got.tolist()))
    lv = np.arange(256); back = deform_quantize(deform_dequantize(lv) + 1e-9)
    check("quantise(dequantise(level)) == level for all 256 levels", np.array_equal(back, lv))


def test_blur():
    img = np.zeros((240, 240), np.uint8); img[100:140, 60:180] = 200
    b = blur(img)
    check("blur keeps a flat interior and the total", b[120, 120] == 200 and abs(int(b.sum()) - int(img.sum())) < 0.002 * img.sum(), "sum %d vs %d" % (b.sum(), img.sum()))
    try:
        import torch, torchvision.transforms as T
        rng = np.random.default_rng(0); x = (rng.random((3, 240, 240)) * 255).astype(np.uint8); x[:, :50] = 0
        ref = T.GaussianBlur(kernel_size=(9, 9), sigma=(1.5, 1.5))(torch.from_numpy(x)).numpy()
        diff = np.abs(blur(x).astype(int) - ref.astype(int))
        check("blur equals torchvision GaussianBlur(9, 1.5) on uint8", diff.max() <= 1, "max level difference %d, differing pixels %.4f%%" % (diff.max(), 100 * (diff > 0).mean()))
    except ImportError:
        print("SKIP  blur versus torchvision (torch not installed)")


def test_cylinder():
    O, U, shape = flat_grid()
    for r, delta in [(0.00074, 0.0002), (0.00148, 0.0002), (0.00025, 0.0001), (0.00074, 0.0006)]:
        zc = r - delta                                            # axis along y, its lowest line `delta` below the patch
        ch = CapsuleChain(np.array([[0, -0.02, zc], [0, -0.006, zc], [0, 0.003, zc], [0, 0.02, zc]]), r)
        got = ch.depth(O, U)
        exp = np.maximum(np.sqrt(np.maximum(r * r - O[:, 0] ** 2, 0)) - zc, 0)
        w_exp = 2 * np.sqrt(r * r - zc * zc); w_got = np.ptp(O[got > 0, 0])
        check("cylinder r %.2f mm pressed %.2f mm: depth profile" % (r * 1e3, delta * 1e3), np.abs(got - exp).max() < 1e-9,
              "max error %.1e mm, peak %.4f mm, stripe width %.2f mm on a 0.1 mm grid (closed form %.2f)" % (np.abs(got - exp).max() * 1e3, got.max() * 1e3, w_got * 1e3, w_exp * 1e3))


def test_capsule_vs_mesh():
    O, U, shape = flat_grid(half=0.005, pitch=1.25e-4)
    r = 0.0012; a = np.array([-0.012, -0.004, 0.0013]); b = np.array([0.011, 0.006, 0.0006])     # oblique, sinking toward one end
    ch = CapsuleChain(np.array([a, b]), r); got = ch.depth(O, U)
    cap = trimesh.creation.capsule(height=np.linalg.norm(b - a), radius=r, count=[96, 96])
    w = (b - a) / np.linalg.norm(b - a); R = trimesh.geometry.align_vectors([0, 0, 1], w)
    cap.apply_transform(R); cap.apply_translation((a + b) / 2 - cap.centroid)
    mt = MeshTarget(cap.vertices, cap.faces).depth(O, U)
    err = np.abs(got - mt)
    check("analytic capsule equals the two-pass mesh path", err.max() < 5e-6 and (got > 0).sum() > 500,
          "max difference %.2f um over %d contact pixels (mesh faceting)" % (err.max() * 1e6, (got > 0).sum()))


def test_bent_chain():
    O, U, shape = flat_grid(half=0.005, pitch=1.25e-4)
    r = 0.0008; nodes = np.array([[-0.009, -0.002, 0.0011], [-0.003, 0.0, 0.0005], [0.0, 0.0005, 0.0004], [0.003, 0.0, 0.0005], [0.009, -0.002, 0.0011]])
    got = CapsuleChain(nodes, r).depth(O, U)
    # brute force: march each ray in 0.2 um steps and find where it leaves the union of the capsules
    from String_World_Solver.Tactile.fem.tacmap import _seg_dist
    ts = np.arange(0, 2 * r, 2e-7); idx = np.nonzero(got > 0)[0][::7]
    exit_t = np.zeros(len(idx))
    for j, i in enumerate(idx):
        P = O[i] + ts[:, None] * U[i]; inside = (_seg_dist(P, nodes[:-1], nodes[1:]) < r).any(1)
        exit_t[j] = ts[np.argmin(inside)] if not inside.all() else ts[-1]
    err = np.abs(got[idx] - exit_t)
    check("bent chain: exit of the union of capsules (ray marching)", err.max() < 5e-7, "max difference %.2f um over %d rays" % (err.max() * 1e6, len(idx)))


def test_sphere_mesh_on_sensor_map():
    """Sharpa's own pixel grid and normals (index finger), a 5 mm ball pressed 0.4 mm into the pad's centre."""
    P, N, valid = load_sensor_map("4F"); p = P[valid]; n = N[valid]
    c0 = P[120, 120]; n0 = N[120, 120]; Rb = 0.005; delta = 0.0004
    C = c0 + (Rb - delta) * n0
    oc = p - C; b = (oc * -n).sum(1); cc = (oc * oc).sum(1) - Rb * Rb
    exp = np.where(cc < 0, -b + np.sqrt(np.maximum(b * b - cc, 0)), 0.0)          # start inside the ball: distance to its surface along the ray
    ball = trimesh.creation.icosphere(subdivisions=6, radius=Rb); ball.apply_translation(C)
    got = MeshTarget(ball.vertices, ball.faces).depth(p, -n)
    err = np.abs(got - exp); edge = np.abs(cc) < 2 * Rb * 3e-6                     # within 3 um of the ball's surface the facets decide
    check("ball on Sharpa's index map: mesh path equals closed form", err[~edge].max() < 3e-6, "max error %.2f um, peak %.4f mm (pressed %.2f)" % (err[~edge].max() * 1e6, got.max() * 1e3, delta * 1e3))
    img = deform_map(got, valid); n_exp = int((exp > 0).sum())
    check("ball: contact patch and image peak", abs(int((got > 0).sum()) - n_exp) <= 0.02 * n_exp and abs(int(img.max()) - 80) <= 4,
          "%d pixels in contact (closed form %d), image peak level %d (0.4 mm is level 80 before the blur)" % ((got > 0).sum(), n_exp, img.max()))
    # the inside test: a ball wholly behind the surface (inside the finger, not touching) is hit by rays but must read zero
    ball2 = trimesh.creation.icosphere(subdivisions=4, radius=0.002); ball2.apply_translation(c0 - 0.004 * n0)
    hid = MeshTarget(ball2.vertices, ball2.faces)
    first = hid.rm.first_hit(p, -n, 0.015)
    check("an object behind the surface is hit by rays but reads zero", np.isfinite(first).sum() > 100 and hid.depth(p, -n).max() == 0.0, "%d rays hit it" % np.isfinite(first).sum())
    far = trimesh.creation.icosphere(subdivisions=3, radius=Rb); far.apply_translation(c0 + (Rb + 0.0005) * n0)
    check("an object 0.5 mm clear of the surface reads zero", sense(p, -n, [MeshTarget(far.vertices, far.faces)]).max() == 0.0)


if __name__ == "__main__":
    for t in (test_quantize, test_blur, test_cylinder, test_capsule_vs_mesh, test_bent_chain, test_sphere_mesh_on_sensor_map): t()
    print("\n%d failed" % len(FAILED)); sys.exit(1 if FAILED else 0)
