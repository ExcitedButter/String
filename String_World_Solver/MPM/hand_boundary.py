#!/usr/bin/env python
"""Hand boundary generation: collider spheres fitted to the Sharpa link meshes.

The bread demo drives the MPM with one heuristic sphere per hand body
(robot_scene.py: a 2.8 cm palm ball, 1.1-1.3 cm phalanx balls), good
enough for a pinch at the pads. Forming a snowball is a *palm* task: the
whole inner hand surface presses the powder, so the boundary must follow
the real geometry. This module samples every hand link's render mesh and
places a sphere tangent to each sample, offset inward along the surface
normal and limited by the local mesh thickness, so the union of spheres is
a thin shell hugging the mesh -- no bloat at the samples, at most a
fraction of the spacing between them (~700 spheres per hand at the
default 1.6 cm spacing; the GroupedColliderBC in coupling.py culls them
per hand and per link). The
link meshes are what Newton loaded from the URDF, so the boundary is, by
construction, the hand the renders show.

    bench = YamSharpaBench(device="cpu", with_table=False)
    kin = ArmKin(bench, "left")
    hb = HandBoundary(bench, kin, spacing_cm=1.6)
    c_cm = hb.world(kin.fk(q))            # (n, 3) sphere centers, rig cm
    hb.radius_cm                          # (n,)

Units: centimetres in the link / rig frames (yam_kin's convention). The
coupled demo converts to metres and then to the MPM domain.

    uv run python hand_boundary.py            # stats + outputs/hand_boundary/*.png
"""
from __future__ import annotations

import logging
import os
import sys

import numpy as np

logging.getLogger("trimesh").setLevel(logging.ERROR)  # sample_surface_even chatter

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from yam_kin import FK, ArmKin, _xform  # noqa: E402


def _link_meshes(bench, kin: ArmKin, from_body: str):
    """{our body index: trimesh.Trimesh in the link frame (cm)} for every
    link of this arm from `from_body` outward (the whole hand)."""
    import trimesh
    m = bench.model
    sb = m.shape_body.numpy()
    st = m.shape_transform.numpy()
    mine = {gb: b for b, gb in kin.global_body.items()}
    b0 = kin.b(from_body)
    parts = {}
    for i, src in enumerate(m.shape_source):
        if src is None or not hasattr(src, "vertices") or int(sb[i]) not in mine:
            continue
        b = mine[int(sb[i])]
        if b < b0:
            continue
        T = _xform(st[i])
        v = np.asarray(src.vertices, dtype=np.float64) @ T[:3, :3].T + T[:3, 3]
        f = np.asarray(src.indices, dtype=np.int64).reshape(-1, 3)
        parts.setdefault(b, []).append(trimesh.Trimesh(v, f, process=False))
    out = {}
    for b, lst in parts.items():
        mesh = lst[0] if len(lst) == 1 else trimesh.util.concatenate(lst)
        mesh = trimesh.Trimesh(mesh.vertices, mesh.faces, process=True)
        if mesh.is_watertight:
            mesh.fix_normals()
        out[b] = mesh
    return out


class HandBoundary:
    """Tangent spheres on the hand link meshes.

    spacing_cm   target distance between neighbouring sample points
    radius_frac  sphere radius as a fraction of the spacing (the shell's
                 thickness); each sphere is further limited to 0.45 x the
                 local mesh thickness so it cannot poke out of the far side
                 of a thin phalanx
    """

    def __init__(self, bench, kin: ArmKin, spacing_cm: float = 1.6,
                 radius_frac: float = 0.6, from_body: str = "hand_flange",
                 min_thickness_cm: float = 0.2, fill: bool = True, seed: int = 0):
        import trimesh
        self.kin = kin
        self.spacing = float(spacing_cm)
        self.meshes = _link_meshes(bench, kin, from_body)
        body, center, radius, group, normal = [], [], [], [], []
        self.per_link = {}
        self.skipped = []
        rng = np.random.default_rng(seed)
        for b, mesh in sorted(self.meshes.items()):
            # Poisson-disk sampling at 0.4 x spacing: `count` is the number
            # of attempts, several times the expected yield so the disk
            # packing fills in (otherwise flat faces keep holes)
            count = max(40, int(5.0 * mesh.area / self.spacing ** 2))
            pts, fidx = trimesh.sample.sample_surface_even(
                mesh, count, radius=0.4 * self.spacing, seed=int(rng.integers(1 << 30)))
            if len(pts) == 0:
                pts, fidx = trimesh.sample.sample_surface(mesh, count)
            n = mesh.face_normals[fidx]
            r = np.full(len(pts), radius_frac * self.spacing)
            # local thickness along the inward normal: a ray from just inside
            # the surface, cast inward, hits the far wall at distance t
            loc, ridx, _ = mesh.ray.intersects_location(
                pts - n * 1e-3, -n, multiple_hits=False)
            t = np.full(len(pts), np.inf)
            if len(ridx):
                t[ridx] = np.linalg.norm(loc - pts[ridx], axis=1)
            if np.isfinite(t).any() and np.median(t[np.isfinite(t)]) < min_thickness_cm:
                # a hollow shell (the joint housings are 0.5 mm skins hidden
                # inside the fingers): nothing a grid can resolve, and a
                # sphere could only bloat it
                self.skipped.append(b)
                continue
            r = np.minimum(r, np.maximum(0.45 * t, 0.15))
            c = pts - n * r[:, None]
            if fill:
                # solid, not a shell: a kinematic squeeze forces powder
                # through the gaps between the surface spheres into the
                # hollow of a thick link, where it is trapped and carried
                # away (measured: the withdrawing hands took 40 % of the
                # snow). Stack spheres inward along each sample's normal
                # until the far wall, so the interior is filled too.
                extra_c, extra_r, extra_n = [], [], []
                for i in np.flatnonzero(np.isfinite(t)):
                    d = r[i] + 1.5 * r[i]
                    while d + 0.5 * r[i] < t[i]:
                        extra_c.append(pts[i] - n[i] * d)
                        extra_r.append(r[i])
                        extra_n.append(n[i])
                        d += 1.5 * r[i]
                if extra_c:
                    c = np.vstack([c, np.asarray(extra_c)])
                    r = np.concatenate([r, np.asarray(extra_r)])
                    n = np.vstack([n, np.asarray(extra_n)])
            if mesh.is_watertight:
                inside = mesh.contains(c)
                if inside.mean() < 0.5:   # normals point inward: flip
                    c = np.vstack([pts + n[:len(pts)] * r[:len(pts), None], c[len(pts):]])
                    inside = mesh.contains(c)
                    n = -n
                self.per_link[b] = dict(n=len(c), inside=float(inside.mean()),
                                        watertight=True)
            else:
                self.per_link[b] = dict(n=len(c), inside=float("nan"),
                                        watertight=False)
            body.extend([b] * len(c))
            group.extend([len(self.per_link) - 1] * len(c))
            center.append(c)
            radius.append(r)
            normal.append(n)
        self.body = np.asarray(body, dtype=int)
        self.group = np.asarray(group, dtype=int)   # one group per link
        self.n_groups = len(self.per_link)
        self.center = np.vstack(center)
        self.radius_cm = np.concatenate(radius)
        self.normal = np.vstack(normal)   # outward surface normal of each sphere's sample (link frame)
        self.n = len(self.radius_cm)
        # spheres are stored grouped by link, in link order
        assert np.all(np.diff(self.group) >= 0)
        self.group_start = np.searchsorted(self.group, np.arange(self.n_groups + 1))

    # ------------------------------------------------------------------ pose
    def world(self, fk: FK) -> np.ndarray:
        """Sphere centers (cm) for an FK pose."""
        return (np.einsum("nij,nj->ni", fk.R[self.body], self.center)
                + fk.p[self.body])

    def groups(self, fk: FK, prev_centers: np.ndarray | None = None,
               frame_dt: float = 1.0 / 30.0, scale: float = 1.0, friction=None):
        """Per-link (centers, velocities, radii) for the grouped collider,
        all multiplied by `scale` (e.g. 0.01 for cm -> m); velocities are
        finite differences against `prev_centers` (same units as output).
        `friction` (per sphere) is passed on as each group's fifth element."""
        c = self.world(fk) * scale
        v = np.zeros_like(c) if prev_centers is None else (c - prev_centers) / frame_dt
        r = self.radius_cm * scale
        if friction is None:
            out = [(c[a:b], v[a:b], r[a:b]) for a, b in
                   zip(self.group_start[:-1], self.group_start[1:])]
        else:
            out = [(c[a:b], v[a:b], r[a:b], None, friction[a:b]) for a, b in
                   zip(self.group_start[:-1], self.group_start[1:])]
        return out, c

    def mesh_points(self, fk: FK, stride: int = 1) -> np.ndarray:
        """World positions of the link mesh vertices (for coverage checks)."""
        return np.vstack([np.asarray(m.vertices)[::stride] @ fk.R[b].T + fk.p[b]
                          for b, m in self.meshes.items()])

    def lowest_point(self, fk: FK) -> float:
        """Lowest mesh vertex of the hand (cm): table penetration check."""
        return float(self.mesh_points(fk)[:, 2].min())

    # ------------------------------------------------------------ diagnostics
    def coverage(self, fk: FK | None = None):
        """How well the shell follows the meshes, in cm:
        gap   = worst distance from a mesh vertex to the nearest sphere
                surface (positive = that bit of hand is not covered)
        bloat = worst protrusion of a sphere surface sample outside its
                mesh (watertight links only)."""
        from scipy.spatial import cKDTree
        fk = fk if fk is not None else self.kin.fk(self.kin.home())
        c = self.world(fk)
        tree = cKDTree(c)
        gaps, bloats = [], []
        self.gap_per_link = {}
        for b, mesh in self.meshes.items():
            v = np.asarray(mesh.vertices) @ fk.R[b].T + fk.p[b]
            d, j = tree.query(v, k=1)
            gaps.append(float((d - self.radius_cm[j]).max()))
            self.gap_per_link[b] = gaps[-1]
            if mesh.is_watertight and b not in self.skipped:
                sel = self.body == b
                cl = self.center[sel]
                rl = self.radius_cm[sel]
                # sample each sphere's surface in the link frame
                u = np.random.default_rng(1).normal(size=(len(cl), 12, 3))
                u /= np.linalg.norm(u, axis=2, keepdims=True)
                s = (cl[:, None, :] + u * rl[:, None, None]).reshape(-1, 3)
                out = ~mesh.contains(s)
                if out.any():
                    _, dist, _ = __import__("trimesh").proximity.closest_point(
                        mesh, s[out])
                    bloats.append(float(dist.max()))
                else:
                    bloats.append(0.0)
        return dict(gap=max(gaps), bloat=max(bloats) if bloats else float("nan"))

    def preview(self, path: str, fk: FK | None = None, title: str = ""):
        """Three orthographic views: mesh vertices (grey) and sphere outlines."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fk = fk if fk is not None else self.kin.fk(self.kin.home())
        c = self.world(fk)
        v = self.mesh_points(fk, stride=3)
        fig, axes = plt.subplots(1, 3, figsize=(15, 5), dpi=110)
        for ax, (i, j), lab in zip(axes, ((0, 1), (0, 2), (1, 2)),
                                   ("xy", "xz", "yz")):
            ax.scatter(v[:, i], v[:, j], s=0.4, c="#999999", lw=0)
            for ck, rk in zip(c, self.radius_cm):
                ax.add_patch(plt.Circle((ck[i], ck[j]), rk, fill=False,
                                        lw=0.4, color="#1f77b4", alpha=0.8))
            ax.set_aspect("equal")
            ax.set_title(f"{lab}  ({self.n} spheres)")
            ax.set_xlabel(f"{lab[0]} [cm]"); ax.set_ylabel(f"{lab[1]} [cm]")
        fig.suptitle(title)
        fig.tight_layout()
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        fig.savefig(path)
        plt.close(fig)


if __name__ == "__main__":
    import argparse
    import time

    from robot_scene import YamSharpaBench

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--spacing", type=float, default=1.6, help="cm")
    ap.add_argument("--out", default="outputs/hand_boundary")
    args = ap.parse_args()

    bench = YamSharpaBench(device="cpu", with_table=False)
    for side in ("left", "right"):
        kin = ArmKin(bench, side)
        t0 = time.time()
        hb = HandBoundary(bench, kin, spacing_cm=args.spacing)
        dt = time.time() - t0
        print(f"[{side}] {hb.n} spheres over {len(hb.meshes)} links in {dt:.1f} s, "
              f"radius {hb.radius_cm.min():.2f}..{hb.radius_cm.max():.2f} cm")
        cov = hb.coverage()
        for b, info in hb.per_link.items():
            print(f"    {kin.names[b]:22s} {info['n']:4d} spheres  "
                  f"watertight={info['watertight']!s:5s}  inside={info['inside']:.2f}  "
                  f"gap={hb.gap_per_link[b]:+.2f} cm")
        print(f"    skipped thin shells: {[kin.names[b] for b in hb.skipped]}")
        print(f"[{side}] coverage: worst gap {cov['gap']:+.2f} cm, "
              f"worst bloat {cov['bloat']:.2f} cm")
        hb.preview(os.path.join(args.out, f"{side}_open.png"),
                   title=f"{side} hand, open, spacing {args.spacing} cm")
        np.savez(os.path.join(args.out, f"spheres_{side}.npz"), body=hb.body,
                 center_cm=hb.center, radius_cm=hb.radius_cm,
                 names=np.array(kin.names, dtype=object), spacing=args.spacing)
