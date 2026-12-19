"""G1 paired ankle chart used only in the O01 shot target projection.

Adapted from O01_command_timing ankle.py. Geometry derived from the G1 ankle
model by Kevin Zakka and Qiayuan Liao, 2026. This version retains only the
analytic crank angle and Jacobian calculation in the design coordinates.
See references/ankle/NOTICE and references/ankle/LICENSE.
"""

import numpy as np

PIVOT = np.array([0.0, -9.4445e-5, -0.30001])
CENTER = np.array([[0.039941, -4.6937e-5, -0.14991], [0.045763, -2.647e-5, -0.085014]])
BETA = 2.0 * np.arctan2(0.0101738, 0.999948)
ARM_Y = np.array([0.016626, -0.016484])
ARM_Z = np.array([-0.0035474, -0.0041567])
RODS = np.array([0.15714, 0.221671])


def linkage(x, side):
    """Return crank angles and exact differential transmission du/d[pitch, roll].

    Both constraint equations have the form a cos(u)+b sin(u)=k. Select the
    branch that contains the neutral assembled position, then differentiate the
    rod-length constraint. A point off the reachable manifold is reported.
    """
    mirror = 1.0 if side == "left" else -1.0
    p = x[:, 0, None]
    r = x[:, 1, None] * mirror
    cp, sp, cr, sr = np.cos(p), np.sin(p), np.cos(r), np.sin(r)
    y0 = np.array([0.015, -0.015])
    fy = y0 * cr - 0.0079999 * sr
    fz = y0 * sr + 0.0079999 * cr
    fx = 0.022 * cp + sp * (fz - 0.017558)
    h = -0.022 * sp + cp * (fz - 0.017558)
    dx = fx + PIVOT[0] - CENTER[:, 0]
    dy = fy + PIVOT[1] - CENTER[:, 1]
    dz = h + PIVOT[2] - CENTER[:, 2]
    cb, sb = np.cos(BETA), np.sin(BETA)
    # Work in each crank's pre-rotated local frame.
    X = cb * dx - sb * dz
    Y = dy
    Z = sb * dx + cb * dz
    a = Y * ARM_Y + Z * ARM_Z
    b = Z * ARM_Y - Y * ARM_Z
    k = (X * X + Y * Y + Z * Z + ARM_Y**2 + ARM_Z**2 - RODS**2) * 0.5
    arg = k / np.maximum(1.0e-15, np.hypot(a, b))
    ok = np.abs(arg) <= 1.0
    # Clipping avoids NaNs in failed trials. The check always fails for unreachable poses.
    u = np.arctan2(b, a) + np.array([1.0, -1.0]) * np.arccos(np.clip(arg, -1.0, 1.0))
    u = (u + np.pi) % (2 * np.pi) - np.pi
    cy = ARM_Y * np.cos(u) - ARM_Z * np.sin(u)
    cz = ARM_Y * np.sin(u) + ARM_Z * np.cos(u)
    D = X * cb + (Z - cz) * sb
    E = Y - cy
    F = -X * sb + (Z - cz) * cb
    denominator = (Z - cz) * cy - E * cz
    err = np.sqrt(D**2 + E**2 + F**2) - RODS
    good = ok & (np.abs(denominator) > 1.0e-10)
    den = np.where(good, denominator, 1.0)
    Jp = (D * h - F * fx) / den
    Jr = mirror * ((D * sp + F * cp) * fy - E * fz) / den
    jac = np.stack((Jp, Jr), axis=-1)
    return u, jac, good.all(axis=1), err
