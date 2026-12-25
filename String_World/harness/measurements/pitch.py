"""Estimate an isolated spectral line in a specified band of a measured signal."""
import math

import numpy as np


def band_peak_hz(signal, rate, nominal, width=3., fft_size=1 << 20):
    """Use a Hann window and three-bin quadratic interpolation in log amplitude.

    This estimates a peak near a known pitch. It cannot identify the instrument
    or distinguish multiple sources sounding at nearly the same frequency.
    """
    y = np.asarray(signal, dtype=float)
    if (y.ndim != 1 or not 8 <= len(y) <= fft_size or not np.isfinite(y).all()
            or not all(math.isfinite(x) for x in (rate, nominal, width))
            or not 0 < width < nominal < rate/2 - width):
        raise ValueError("Invalid frequency search or observation")
    df = rate / fft_size
    lo = math.floor((nominal-width)/df) + 1
    hi = math.ceil((nominal+width)/df)
    if hi - lo < 3:
        raise ValueError("Narrower than three FFT bins")
    spectrum = np.abs(np.fft.rfft(y*np.hanning(len(y)), fft_size)[lo:hi])
    k = int(np.argmax(spectrum))
    if (k == 0 or k == len(spectrum)-1 or not np.isfinite(spectrum).all()
            or not np.all(spectrum[k-1:k+2] > 0)):
        raise ValueError("No resolved interior spectral peak")
    left, center, right = np.log(spectrum[k-1:k+2])
    curvature = left - 2*center + right
    if not curvature < 0:
        raise ValueError("No distinct spectral maximum")
    return float((lo + k + .5*(left-right)/curvature) * df)
