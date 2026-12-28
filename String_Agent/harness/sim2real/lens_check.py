"""Offline comparison of two lens descriptions for one raw image stream."""
import math


def _values(record, fields):
    if not isinstance(record, dict) or set(record) != set(fields):
        raise ValueError("Incomplete or unexpected optical fields")
    values = [record[k] for k in fields]
    if any(type(v) not in (int, float) for v in values):
        raise ValueError("Expected numeric lens parameters")
    try:
        if not all(map(math.isfinite, values)):
            raise ValueError("Nonfinite lens parameters")
    except OverflowError:
        raise ValueError("Lens parameter outside float range") from None
    return values


def _parse(model, fields, size):
    if not isinstance(model, dict) or "pinhole" not in model:
        raise ValueError("Missing pinhole parameters")
    fx, fy, cx, cy = _values(model["pinhole"], ("fx", "fy", "cx", "cy"))
    if min(fx, fy) <= 0 or not (0 <= cx < size[0] and 0 <= cy < size[1]):
        raise ValueError("Check focal lengths, principal point and image size")
    coeffs = _values({k: v for k, v in model.items() if k != "pinhole"}, fields)
    return (fx, fy, cx, cy), coeffs


def _radii(theta, ds, kb4):
    # Unit ray (sin(theta) cos(phi), sin(theta) sin(phi), cos(theta)).
    xi, alpha = ds
    s, z = math.sin(theta), math.cos(theta) + xi
    den = alpha * math.hypot(s, z) + (1 - alpha) * z
    if not math.isfinite(den) or den <= 0:
        raise ValueError("Undefined double sphere projection")
    k1, k2, k3, k4 = kb4
    t = theta * theta
    return s / den, theta * (1 + t * (k1 + t * (k2 + t * (k3 + t * k4))))


def _pixel(pin, radius, phi):
    fx, fy, cx, cy = pin
    p = cx + fx * radius * math.cos(phi), cy + fy * radius * math.sin(phi)
    if not all(map(math.isfinite, p)):
        raise ValueError("Nonfinite lens projection")
    return p


def compare_models(models, size):
    """Compare DS and KB4 on identical forward rays. No image data required.

    Caller must establish both models refer to the same unrectified image.
    Each sampled ray counts once. This grid is not uniform in solid angle.
    """
    if (not isinstance(size, (list, tuple)) or len(size) != 2
            or any(type(v) is not int or not 0 < v <= 65536 for v in size)):
        raise ValueError("Expected image size [width, height] in pixels")
    if not isinstance(models, dict) or set(models) != {"ds", "kb4"}:
        raise ValueError("Expected exactly one DS and one KB4 model")
    dp, ds = _parse(models["ds"], ("xi", "alpha"), size)
    kp, kb4 = _parse(models["kb4"], ("k1", "k2", "k3", "k4"), size)
    if ds[0] <= -1 or not 0 <= ds[1] <= 1:
        raise ValueError("Invalid double sphere parameters for forward rays")

    def inside(uv):
        return 0 <= uv[0] < size[0] and 0 <= uv[1] < size[1]

    counts = dict(sampled_rays=0, ds_only_rays=0, kb4_only_rays=0, outside_both_rays=0)
    errors = []
    prior = (-1., -1.)
    for angle in range(0, 81, 5):
        radii = _radii(math.radians(angle), ds, kb4)
        if any(not math.isfinite(r) or r <= last for r, last in zip(radii, prior)):
            raise ValueError("Nonfinite or non-increasing sampled lens radius")
        prior = radii
        for azimuth in (range(0, 360, 10) if angle else (0,)):
            phi = math.radians(azimuth)
            a = _pixel(dp, radii[0], phi)
            b = _pixel(kp, radii[1], phi)
            counts["sampled_rays"] += 1
            if inside(a) and inside(b):
                errors.append(math.dist(a, b))
            elif inside(a):
                counts["ds_only_rays"] += 1
            elif inside(b):
                counts["kb4_only_rays"] += 1
            else:
                counts["outside_both_rays"] += 1
    errors.sort()
    n = len(errors)
    return dict(
        status="comparison_only" if n > 1 else "insufficient_overlap",
        size=list(size), polar_max_deg=80, polar_step_deg=5, azimuth_step_deg=10,
        common_rays=n, **counts,
        mean_px=math.fsum(errors) / n if n else None,
        rms_px=math.sqrt(math.fsum(e * e for e in errors) / n) if n else None,
        p95_px=errors[math.ceil(.95 * n) - 1] if n else None,
        max_px=errors[-1] if n else None, selected_model=None,
        scope="Internal model comparison only. Distances use rays inside both image bounds. "
              "No observed features, physical accuracy or robot registration verified.",
        hardware_commands=False, deployment_approved=False,
    )
