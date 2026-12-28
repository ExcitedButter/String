"""Necessary geometry checks for a straight, empty cylinder and two parallel jaws.

All dimensions are in mm. The clear band is the unobstructed straight wall height.
Finger height includes the whole part of a jaw entering that band. Side clearances
are from the cylinder wall to the nearest obstruction over the full jaw envelope.
Thickness is the maximum outward jaw projection from its inner contact face.

uncertainty_mm bounds each scalar measurement independently. alignment_error_mm
bounds relative centring error on each axis. Both must be positive measured bounds.
The checks assume opposing parallel faces and an ideal continuously adjustable
opening. Passing these necessary inequalities cannot prove a grasp. Aperture
control, force, compliance, contact, calibration and swept paths remain untested.
"""
from collections.abc import Mapping
from fractions import Fraction
import math

FIELDS = (
    "diameter_mm", "clear_band_height_mm", "finger_height_mm",
    "min_opening_mm", "max_opening_mm",
    "left_clearance_mm", "right_clearance_mm",
    "left_thickness_mm", "right_thickness_mm",
    "uncertainty_mm", "alignment_error_mm",
)
_ZERO_ALLOWED = {"min_opening_mm", "left_clearance_mm", "right_clearance_mm"}


def assess(measurements):
    """Return only blockers and unknowns. Empty lists never authorize movement."""
    result = {"blockers": [], "unknowns": []}
    block = result["blockers"].append
    unknown = result["unknowns"].append
    if not isinstance(measurements, Mapping):
        unknown("invalid:measurements")
        return result
    if any(key not in FIELDS for key in measurements):
        unknown("unexpected_fields")

    # Use exact decimal comparisons so equality cannot slip through via binary
    # roundoff. Numeric strings, bools and nonfinite floats are not measurements.
    values = {}
    for key in FIELDS:
        value = measurements.get(key)
        if value is None:
            unknown("missing:" + key)
        elif (type(value) not in (int, float)
              or (type(value) is float and not math.isfinite(value))
              or value < 0 or (value == 0 and key not in _ZERO_ALLOWED)):
            unknown("invalid:" + key)
        else:
            values[key] = Fraction(str(value)) if type(value) is float else Fraction(value)

    e = values.get("uncertainty_mm")
    a = values.get("alignment_error_mm")
    lo = values.get("min_opening_mm")
    hi = values.get("max_opening_mm")
    if lo is not None and hi is not None and lo >= hi:
        block("opening_range")
    if e is None:
        return result
    for key, value in values.items():
        if key not in _ZERO_ALLOWED and key not in ("uncertainty_mm", "alignment_error_mm") and value <= e:
            unknown("unresolved:" + key)
    if lo is not None and hi is not None and lo < hi and lo + e >= hi - e:
        block("opening_range")
    if a is None:
        return result

    d = values.get("diameter_mm")
    if d is not None:
        if lo is not None and lo + e + 2*a >= d - e:
            block("closure_margin")
        if hi is not None and hi - e <= d + e + 2*a:
            block("opening_margin")

    band, height = values.get("clear_band_height_mm"), values.get("finger_height_mm")
    if band is not None and height is not None and band - e <= height + e + 2*a:
        block("height_margin")

    # The widest plausible cylinder needs e + 2*a extra opening. On the
    # narrowest cylinder this costs e + a per side, plus a for centre shift.
    # Diameter cancels. Test each side separately without choosing an opening.
    for side in ("left", "right"):
        space = values.get(side + "_clearance_mm")
        thickness = values.get(side + "_thickness_mm")
        if space is not None and thickness is not None and space - e <= thickness + e + e + 2*a:
            block(side + "_margin")
    return result
