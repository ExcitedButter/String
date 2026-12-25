"""Measure the interaural delay of one timed impact from a stereo waveform."""
import functools

import numpy as np


@functools.lru_cache(maxsize=2)
def _basis(rate, length):
    # Hypotheses for the lateral direction cosine of a single point source.
    # Use the published head radius and propagation speed independently of
    # the synthesiser. A reflection or several sources can invalidate this fit.
    mu = np.linspace(-1., 1., 1001)
    scale = .0875 / 343.
    delay = scale * (mu + np.arcsin(mu))
    omega = 2j * np.pi * np.fft.rfftfreq(length, 1/rate)[1:]
    theta = np.arccos(np.array([-mu, mu]))
    alpha = 1.05 + .95 * np.cos(theta * (180 / 150))
    left, right = 1 + (alpha * scale / 2)[..., None] * omega
    ratio = left / right * np.exp(-delay[:, None] * omega)
    # Squared distance to the complex line L = ratio * R, per frequency.
    weight = 1 / (1 + np.abs(ratio)**2)
    return delay * 1000, weight, weight * ratio


def arrival(stereo, rate, seconds):
    """Fit the first direct sound. Positive delay in ms means the right ear leads.

    The caller supplies impact time, never location or delay. Return a separate
    energy difference in dB and the fraction unexplained by a single source.
    This measures consistency with a spherical head, not front/back location.
    """
    y = np.asarray(stereo)
    if (y.ndim != 2 or y.shape[1] != 2 or rate != 48000 or
            not np.isfinite(seconds) or not 0 <= seconds < len(y) / rate):
        raise ValueError("Expected a timed impact in 48 kHz stereo")
    start = round(rate * seconds) - 240  # 5 ms pre-roll, 20 ms after impact
    if start < 0 or start + 1200 > len(y):
        raise ValueError("Incomplete impact window")
    pair = y[start:start+1200].astype(float)
    if not np.isfinite(pair).all():
        raise ValueError("Non-finite impact")
    taper = np.sin(np.linspace(0, np.pi/2, 240))**2
    pair[:240] *= taper[:, None]
    pair[-240:] *= taper[::-1, None]
    left, right = np.fft.rfft(pair, axis=0)[1:].T
    lp, rp = np.abs(left)**2, np.abs(right)**2
    if min(lp.sum(), rp.sum()) <= 0:
        raise ValueError("Empty channel at impact")
    delay, weight, cross = _basis(rate, len(pair))
    error = rp.sum() + weight @ (lp - rp) - 2 * (cross @ (left.conj() * right)).real
    peak = np.argmin(error)
    return {"delay_ms": float(delay[peak]),
            "level_db": float(10*np.log10(rp.sum()/lp.sum())),
            "residual": float(max(0., error[peak])/(lp.sum()+rp.sum()))}
