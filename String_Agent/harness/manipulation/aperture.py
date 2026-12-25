"""Measure signed passages through a chosen loop in an ordered 3D polyline."""
import numpy as np

from .shoelace import _strand


def _dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def _fan(loop, path, distances, origin, eps):
    # Close the selected arc by a straight chord. Each oriented face runs
    # from the fan centre to consecutive samples in increasing material order.
    a, b = loop - origin, np.roll(loop, -1, axis=0) - origin
    n = np.cross(a, b)
    lens = np.linalg.norm(n, axis=1)
    if np.any(lens <= eps * np.linalg.norm(b - a, axis=1)):
        return None, "degenerate fan"
    lo = np.minimum(np.minimum(a, b), 0.) - eps
    hi = np.maximum(np.maximum(a, b), 0.) + eps
    x = path - origin
    # The opposite strand can have many more points than the aperture.
    # Cull segments outside its box, then evaluate a bounded batch at a time.
    xlo, xhi = np.minimum(x[:-1], x[1:]), np.maximum(x[:-1], x[1:])
    nearby = np.flatnonzero(np.all((xhi >= lo.min(0)) & (xlo <= hi.max(0)), axis=1))
    hits = []
    batch = max(1, 65536 // len(loop))
    for offset in range(0, len(nearby), batch):
        ids = nearby[offset:offset + batch]
        i, j = np.nonzero(np.all((xhi[ids, None] >= lo) & (xlo[ids, None] <= hi), axis=2))
        if not len(i):
            continue
        i = ids[i]
        h = _dot(x[i], n[j]) / lens[j]
        g = _dot(x[i + 1], n[j]) / lens[j]
        if np.any((abs(h) <= eps) & (abs(g) <= eps)):
            return None, "coplanar segment near a face"
        h[abs(h) <= eps] = 0.
        g[abs(g) <= eps] = 0.
        # Handle a strand vertex at a face once, at its outgoing segment.
        mask = (h * g < 0.) | (h == 0.) | ((g == 0.) & (i == len(path) - 2))
        if not mask.any():
            continue
        i, j, h, g = i[mask], j[mask], h[mask], g[mask]
        t = h / (h - g)
        p = x[i] + (x[i + 1] - x[i]) * t[:, None]
        # Signed distances to all three edges in the plane of the face.
        unit = n[j] / lens[j, None]
        def side(u, v):
            return _dot(np.cross(u, v), unit) / np.linalg.norm(u, axis=1)
        u = side(a[j], p)
        v = side(-b[j], p - b[j])
        w = side(b[j] - a[j], p - a[j])
        inside = np.minimum(np.minimum(u, v), w) >= -eps
        if np.any(inside & (w <= eps)):
            return None, "contact with the loop or its closing chord"
        if np.any(inside & (np.minimum(u, v) <= eps)):
            return None, "intersection on an internal fan edge"
        for k in np.flatnonzero(inside):
            m = i[k]
            if (h[k] == 0. and m == 0) or g[k] == 0.:
                return None, "strand endpoint on the surface"
            if h[k] == 0.:
                previous = x[m - 1] @ unit[k]
                if abs(previous) <= eps or previous * g[k] > 0.:
                    return None, "tangent or coplanar strand vertex"
            s = distances[m] + t[k] * (distances[m + 1] - distances[m])
            hits.append(dict(material_index=float(m + t[k]),
                             distance_to_tip_m=float(distances[-1] - s),
                             sign=1 if g[k] > h[k] else -1))
    return sorted(hits, key=lambda hit: hit["material_index"]), None


def _nearest_span(strand, search, eps):
    """Find the two closest samples on opposite sides of a marked loop."""
    if (not isinstance(search, (list, tuple, np.ndarray)) or np.ndim(search) != 1
            or len(search) != 3 or any(isinstance(x, (bool, np.bool_))
                                      or not isinstance(x, (int, np.integer)) for x in search)):
        raise ValueError("Use integer [center, inner, outer] for each neck search")
    center, inner, outer = map(int, search)
    if not (1 <= inner <= outer and 0 <= center - outer and center + outer < len(strand)):
        raise ValueError("Both search windows must fit on the marked strand")
    # Search over material indices, allowing the sides to slide independently.
    # Keep one row at a time so the memory cost stays linear in window width.
    right = strand[center + inner:center + outer + 1]
    best, second, span = np.inf, np.inf, None
    for left in range(center - inner, center - outer - 1, -1):
        gaps = np.linalg.norm(right - strand[left], axis=1)
        j = int(gaps.argmin())
        length = float(gaps[j])
        gaps[j] = np.inf
        second = min(second, float(gaps.min()))
        if length < best:
            second, best = min(second, best), length
            span = [left, center + inner + j]
        else:
            second = min(second, length)
    if span is None:
        raise ValueError("Distances overflowed, use finite coordinates in metres")
    margin = None if np.isinf(second) else second - best
    tied = margin is not None and margin <= eps
    return dict(center=center, inner=inner, outer=outer, minimum_chord_m=best,
                margin_m=margin, span=None if tied else span, cut_index=None,
                unresolved="indistinguishable neck chords" if tied else None)


def _closest_segments(x, y):
    """Return one minimum as fractional sample positions on two polylines."""
    if len(x) == len(y) == 1:
        return 0, 0
    u, v = np.diff(x, axis=0), np.diff(y, axis=0)
    # A boundary minimum has one endpoint at a vertex, including the
    # parallel case. The remaining candidates lie inside both segments.
    best = (np.inf, 0., 0.)

    def consider(delta, a, b):
        nonlocal best
        d = _dot(delta, delta)
        i, j = np.unravel_index(d.argmin(), d.shape)
        best = min(best, (float(d[i, j]), float(i + a[i, j]), float(j + b[i, j])))

    # Bound the working set even for long material windows.
    batch = max(1, 65536 // len(y))
    for start in range(0, len(x), batch):
        w = x[start:start + batch, None] - y[None, :]
        p = u[start:start + batch, None]
        t = np.clip(_dot(w[:, :-1], v) / _dot(v, v), 0., 1.)
        consider(w[:, :-1] - v * t[..., None], np.full_like(t, start), t)
        if not len(p):
            continue
        s = np.clip(-_dot(w[:len(p)], p) / _dot(p, p), 0., 1.)
        consider(w[:len(p)] + p * s[..., None], s + start, np.zeros_like(s))
        w = w[:len(p), :-1]
        normal = np.cross(p, v)
        det = _dot(normal, normal)
        usable = det > 0.
        denom = np.where(usable, det, 1.)
        s = _dot(np.cross(v, w), normal) / denom
        t = _dot(np.cross(p, w), normal) / denom
        inside = usable & (s > 0) & (s < 1) & (t > 0) & (t < 1)
        if inside.any():
            delta = w + p * s[..., None] - v * t[..., None]
            consider(np.where(inside[..., None], delta, np.inf), s + start, t)
    return best[1:]


def _alternatives(strand, search, band, eps, register):
    center = search["center"]
    left = center - search["outer"]
    right = center + search["inner"]
    x = strand[left:center - search["inner"] + 1]
    y = strand[right:center + search["outer"] + 1]
    limit = search["minimum_chord_m"] + band + eps
    nearby = []
    for i, point in enumerate(x):
        for j in np.flatnonzero(np.linalg.norm(y - point, axis=1) <= limit):
            nearby.append(register([left + i, right + int(j)]))
    a, b = _closest_segments(x, y)
    # Avoid creating a sliver next to a vertex due to round-off alone.
    def snap(t):
        return round(t) if abs(t - round(t)) <= 64 * np.spacing(max(t, 1.)) else t

    span = [snap(left + a), snap(right + b)]
    search.update(band_m=band, nearby_cut_indices=nearby, segment_cut_index=register(span))


def _subarc(strand, first, last):
    if isinstance(first, int) and isinstance(last, int):
        return strand[first:last + 1]

    def point(t):
        i = int(t)
        return strand[i] + (t - i) * (strand[int(np.ceil(t))] - strand[i])

    return np.vstack((point(first), strand[int(first) + 1:int(np.ceil(last))], point(last)))


def lace_threading(loop_m, through_m, spans, *, tolerance_m=0., neck_searches=None,
                   neck_band_m=None, tip_grip_start=None):
    """Compare 3D passages across inclusive spans of a bight, in metres.

    Supply the entire other strand in material order, ending at the free tip.
    Each span defines an oriented surface. The two ends of the span are
    joined by a straight virtual chord. Optional [center, inner, outer]
    searches add the shortest sampled chord across each marked loop.
    The widths count material samples on either side of the center.
    Set neck_band_m to compare all sampled chords that far from the
    shortest length and one closest segment pair. Results depend on closure.
    Set tip_grip_start to the first sample of the tip grip on through_m
    for the signed arc length from the last crossing to that sample.
    """
    strand, _, _ = _strand(loop_m)
    through, _, sizes = _strand(through_m)
    bounds = np.asarray(spans)
    if (bounds.ndim != 2 or bounds.shape[1] != 2 or len(bounds) == 0
            or bounds.dtype.kind not in "iu"):
        raise ValueError("Each span needs two integer indices")
    if (np.any(bounds >= len(strand)) or np.any(bounds < 0)
            or np.any(bounds[:, 1] < bounds[:, 0] + 2)):
        raise ValueError("Use increasing indices enclosing at least three samples")
    if (not np.isscalar(tolerance_m) or not np.isfinite(tolerance_m) or tolerance_m < 0):
        raise ValueError("Expected a finite nonnegative length tolerance")
    if len({tuple(row) for row in bounds}) != len(bounds):
        raise ValueError("Use distinct material spans")
    arc = np.r_[0., sizes.cumsum()]
    if tip_grip_start is not None:
        if (isinstance(tip_grip_start, (bool, np.bool_))
                or not isinstance(tip_grip_start, (int, np.integer))
                or not 0 <= tip_grip_start < len(through)):
            raise ValueError("tip_grip_start must index a sample of through_m")
        grip_length = float(arc[-1] - arc[tip_grip_start])
    scale = max(np.abs(strand).max(), np.abs(through).max())
    eps = max(float(tolerance_m), 64 * np.finfo(float).eps * scale)
    selected = bounds.tolist()
    searches = []
    if neck_band_m is not None:
        if (isinstance(neck_band_m, (bool, np.bool_))
                or not isinstance(neck_band_m, (int, float, np.integer, np.floating))
                or not np.isfinite(neck_band_m) or neck_band_m < 0):
            raise ValueError("Use a finite nonnegative neck band in metres")
    indices = {tuple(span): i for i, span in enumerate(selected)}

    def register(span):
        key = tuple(span)
        if key not in indices:
            indices[key] = len(selected)
            selected.append(span)
        return indices[key]

    if neck_searches is not None:
        if (not isinstance(neck_searches, (list, tuple, np.ndarray))
                or (isinstance(neck_searches, np.ndarray) and neck_searches.ndim == 0)):
            raise ValueError("Provide a sequence of neck searches")
        for search in neck_searches:
            choice = _nearest_span(strand, search, eps)
            span = choice["span"]
            if span is not None:
                choice["cut_index"] = register(span)
            searches.append(choice)
    if neck_band_m is not None:
        if not searches:
            raise ValueError("A neck band requires at least one neck search")
        for choice in searches:
            _alternatives(strand, choice, float(neck_band_m), eps, register)
    rows = []
    for index, (first, last) in enumerate(selected):
        ring = _subarc(strand, first, last)
        gap = float(np.linalg.norm(ring[-1] - ring[0]))
        if gap == 0.:
            ring = ring[:-1]
        if len(ring) < 3:
            if index < len(bounds) or neck_band_m is None:
                raise ValueError("A closed span needs at least three distinct vertices")
            rows.append(dict(span=[first, last], closing_chord_m=gap, signed_passages=None,
                             hits=None, unresolved="collapsed loop", fan_center_m=None))
            continue
        middle = ring.mean(0)
        # A perfectly centred passage can touch several triangles sharing
        # the same radial edge. Retry at an interior weighted average.
        for k in range(3):
            if k == 0:
                center = middle
            else:
                center = .73 * middle + .19 * ring[0] + .08 * ring[k]
            hits, reason = _fan(ring, through, arc, center, eps)
            if hits is not None or reason not in ("degenerate fan", "intersection on an internal fan edge"):
                break
        net = None if hits is None else sum(hit["sign"] for hit in hits)
        rows.append(dict(span=[first, last], closing_chord_m=gap, signed_passages=net,
                         hits=hits, unresolved=reason, fan_center_m=center.tolist()))
    if tip_grip_start is not None:
        # A return crossing still takes up grip space even when the net is zero.
        # Use the last actual intersection, including for fractional neck cuts.
        for row in rows:
            hits = row["hits"]
            row["grip_margin_m"] = hits[-1]["distance_to_tip_m"] - grip_length if hits else None
    nets = [row["signed_passages"] for row in rows]
    if neck_band_m is not None:
        for choice in searches:
            ids = set(choice["nearby_cut_indices"]) | {choice["segment_cut_index"]}
            counts = {nets[k] for k in ids}
            choice["agreement"] = len(counts) == 1 if None not in counts and len(ids) > 1 else None
    resolved = None not in nets and all(item["unresolved"] is None for item in searches)
    result = dict(status="measured" if resolved else "unresolved", cuts=rows,
                  agreement=(len(set(nets)) == 1 if resolved and len(rows) > 1 else None),
                  scope="Signed centreline crossings of selected surfaces. Open laces have no unique closure. "
                        "These counts alone cannot certify a knot, friction, contact or load capacity.")
    if neck_searches is not None:
        result["neck_searches"] = searches
    if tip_grip_start is not None:
        result.update(tip_grip_start=int(tip_grip_start), tip_grip_length_m=grip_length)
    return result
