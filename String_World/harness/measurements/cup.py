"""Measure particle centres against an open cylindrical MPM cup in its local frame."""
import numpy as np


class Cup:
    """Keep the MPM cup's signed solid test distinct from escape through its open rim."""

    def __init__(self, particles, radius, height, thickness):
        dims = (radius, height, thickness)
        if particles < 1 or not np.isfinite(dims).all() or min(dims) <= 0:
            raise ValueError("Expected particles and positive finite cup dimensions")
        self.radius, self.height, self.thickness = dims
        self.seen = np.zeros(particles, bool)
        self.inside_last = self.seen.copy()
        self.armed = self.seen.copy()
        self.wall = self.seen.copy()
        self.below = self.seen.copy()
        self.lip = self.seen.copy()
        self.started = None
        self.last = None
        self.samples = 0
        self.overlaps = 0
        self.worst = None
        self.later = None
        self.first_exit = None

    @staticmethod
    def location(i, tick, rho, z, depth, part):
        return dict(particle=int(i), quarter_tick=int(tick), radius_mm=float(rho[i] * 1000),
                    z_mm=float(z[i] * 1000), overlap_mm=float(depth[i] * 1000), part=part)

    def observe(self, tick, local):
        """The origin is on the inner floor, with z pointing up the cylinder axis."""
        if (self.last is not None and tick <= self.last) or local.shape != (len(self.seen), 3):
            raise ValueError("Expected ascending times and a fixed particle count")
        if not np.isfinite(local).all():
            raise ValueError("Nonfinite particle positions")
        rho = np.hypot(local[:, 0], local[:, 1])
        z = local[:, 2]
        r, h, t = self.radius, self.height, self.thickness
        inner = np.maximum(rho - r, -z)
        outer = np.maximum(np.maximum(rho - r - t, -z - t), z - h)
        # Same max/min construction as cup_solid_sdf in rigid_shell_ext.py.
        # This is a centre overlap measure, not an exact corner distance.
        depth = np.maximum(0., np.minimum(-outer, inner))
        inside = (inner < 0) & (z < h)
        self.seen |= inside
        self.wall |= depth > 0
        self.overlaps += int(np.count_nonzero(depth))
        i = int(np.argmax(depth))
        if depth[i] > 0:
            part = "side" if rho[i] - r >= -z[i] else "floor"
            loc = self.location(i, tick, rho, z, depth, part)
            if self.worst is None or loc["overlap_mm"] > self.worst["overlap_mm"]:
                self.worst = loc
            if self.samples and (self.later is None or loc["overlap_mm"] > self.later["overlap_mm"]):
                self.later = loc
        if self.started is None:
            self.started = dict(in_cavity=int(inside.sum()), in_material=int(self.wall.sum()))

        # An above-rim observation disarms the test until the next entry.
        # A complete traversal can be separated by samples still inside the wall.
        outside = self.armed & (outer > 0) & (z < h)
        if outside.any() and self.first_exit is None:
            i = int(np.flatnonzero(outside)[0])
            self.first_exit = self.location(i, tick, rho, z, depth, "floor" if z[i] < -t else "side")
        self.below |= outside
        self.lip |= self.armed & (z >= h)
        self.armed = (self.armed | inside) & (z < h) & ~outside
        self.inside_last = inside
        self.last = tick
        self.samples += 1

    def report(self):
        if not self.samples:
            raise ValueError("No observed particles")
        return dict(radius_m=self.radius, height_m=self.height, thickness_m=self.thickness,
                    states=self.samples, initial=self.started, ever_inside=int(self.seen.sum()),
                    final_inside=int(self.inside_last.sum()), above_rim_after_entry=int(self.lip.sum()),
                    particles_in_material=int(self.wall.sum()), samples_in_material=self.overlaps,
                    worst=self.worst, worst_after_first_save=self.later,
                    exits_below_rim=int(self.below.sum()), first_exit=self.first_exit)
