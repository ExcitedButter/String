"""Test straight chords between particle centres expressed in the moving cup frame."""
import numpy as np

from .cup import Cup


def radial_range(a, b, low, high):
    """Extrema of squared radius on the chord clipped to the open axial slab."""
    z0, z1 = a[:, 2], b[:, 2]
    nonempty = (np.minimum(z0, z1) < high) & (np.maximum(z0, z1) > low)
    dz = z1-z0
    rising = dz > 0
    enter, leave = np.where(rising, low, high), np.where(rising, high, low)
    first = np.divide(enter-z0, dz, out=np.zeros_like(dz), where=dz != 0).clip(0., 1.)
    last = np.divide(leave-z0, dz, out=np.ones_like(dz), where=dz != 0).clip(0., 1.)
    # r² is convex. Its largest value is at an endpoint and its smallest
    # value is at the projection of the axis, clipped to this interval.
    x, y = a[:, 0], a[:, 1]
    dx, dy = b[:, 0]-x, b[:, 1]-y
    length2 = dx*dx + dy*dy
    closest = np.divide(-(x*dx + y*dy), length2, out=np.zeros_like(dz), where=length2 > 0)

    def radius2(t):
        return (x+dx*t)**2 + (y+dy*t)**2

    return nonempty, radius2(np.clip(closest, first, last)), np.maximum(radius2(first), radius2(last))


def intersects(a, b, r, h, t, d):
    """Whether the native cup overlap function exceeds d somewhere on each local chord."""
    if d < 0:
        raise ValueError("Negative depth")
    if d*2 >= t:
        return np.zeros(len(a), dtype=bool)
    outer2 = (r+t-d)**2
    slab, nearest, farthest = radial_range(a, b, -t+d, h-d)
    side = slab & (nearest < outer2) & (farthest > (r+d)**2)
    base, bottom, _ = radial_range(a, b, -t+d, -d)
    return side | (base & (bottom < outer2))


class CupPath(Cup):
    """Report both the measured endpoints and the conditional linear interpolation."""

    def __init__(self, particles, radius, height, thickness):
        super().__init__(particles, radius, height, thickness)
        self.previous = None
        self.chords = {str(mm): dict(over=0, between_only=0) for mm in (0., .01, .1, .5, 1.)}
        self.hidden = np.zeros(particles, bool)
        self.peaks = {"all": None, "between_only": None}

    def _peak(self, group, ids, a, b, start, end):
        prev = self.peaks[group]
        left = 0. if prev is None else prev["lower_mm"]/1000
        right = .5*self.thickness
        if not len(ids):
            return

        def test(d):
            return intersects(a, b, self.radius, self.height, self.thickness, d)

        current = test(left)
        if not current.any():
            return
        ids, a, b = ids[current], a[current], b[current]
        while right - left > 1e-9:
            middle = .5*(left+right)
            over = test(middle)
            if over.any():
                ids, a, b = ids[over], a[over], b[over]
                left = middle
            else:
                right = middle
        self.peaks[group] = dict(particle=int(ids[0]), quarter_ticks=[int(start), int(end)],
                                 lower_mm=float(left*1000), upper_mm=float(right*1000))

    def observe(self, tick, local):
        start = self.last
        super().observe(tick, local)
        r, h, t = self.radius, self.height, self.thickness
        rho = np.hypot(local[:, 0], local[:, 1])
        z = local[:, 2]
        overlap = np.minimum.reduce([r+t-rho, z+t, h-z, np.maximum(rho-r, -z)])
        previous = self.previous
        self.previous = local.copy(), rho, overlap
        if previous is None:
            return
        a, r0, depth0 = previous
        # If the entire chord lies inside the inner infinite half-cylinder,
        # or entirely above or below the outside of the cup, there is no hit.
        possible = ((np.maximum(rho, r0) > r) | (np.minimum(z, a[:, 2]) < 0))
        possible &= (np.minimum(z, a[:, 2]) < h) & (np.maximum(z, a[:, 2]) > -t)
        for axis in (0, 1):
            possible &= ((np.minimum(a[:, axis], local[:, axis]) < r+t)
                         & (np.maximum(a[:, axis], local[:, axis]) > -r-t))
        ids = np.flatnonzero(possible)
        if not len(ids):
            return
        a, b = a[ids], local[ids]
        # Retain every segment hitting the wall. A deeper level can only shrink this set.
        hit = intersects(a, b, r, h, t, 0.)
        ids, a, b = ids[hit], a[hit], b[hit]
        if not len(ids):
            return
        ends = np.maximum(depth0[ids], overlap[ids])
        for mm, record in self.chords.items():
            d = float(mm)/1000
            over = intersects(a, b, r, h, t, d)
            record["over"] += int(over.sum())
            record["between_only"] += int((over & (ends <= d)).sum())
        hidden = ends <= 0.
        self.hidden[ids[hidden]] = True
        self._peak("all", ids, a, b, start, tick)
        self._peak("between_only", ids[hidden], a[hidden], b[hidden], start, tick)

    def report(self):
        result = super().report()
        result.update(local_linear_chords=(self.samples-1)*len(self.seen),
                      by_depth_mm=self.chords, hidden_particles=int(self.hidden.sum()), peaks=self.peaks)
        return result
