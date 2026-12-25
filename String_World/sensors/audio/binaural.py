"""Shared spherical-head and resonator models, extracted without numerical changes."""
import numpy as np
from scipy.signal import lfilter

C_AIR, HEAD_A = 343.0, 0.0875

def resonator(x, f, zeta, fs):
    w0 = 2 * np.pi * f; wd = w0 * np.sqrt(1 - zeta ** 2); T = 1 / fs; ex = np.exp(-zeta * w0 * T)
    return lfilter([0, T * ex * np.sin(wd * T) / wd], [1, -2 * ex * np.cos(wd * T), ex * ex], x)

def ear_filter(x, direction, r, ear, fs):
    """x at 1 m -> the ear's signal: spherical-head delay and shadow (Brown & Duda), 1/r, r/c."""
    th = np.arccos(np.clip(np.dot(direction, ear), -1, 1))
    delay = r / C_AIR + (-HEAD_A / C_AIR * np.cos(th) if th < np.pi / 2 else HEAD_A / C_AIR * (th - np.pi / 2))
    amin, thmin = 0.1, np.deg2rad(150.0); alpha = (1 + amin / 2) + (1 - amin / 2) * np.cos(th / thmin * np.pi)
    n = len(x); nfft = 1 << int(np.ceil(np.log2(n + fs // 4))); w = 2 * np.pi * np.fft.rfftfreq(nfft, 1 / fs); w0 = C_AIR / HEAD_A
    H = (1 + 1j * alpha * w / (2 * w0)) / (1 + 1j * w / (2 * w0)) * np.exp(-1j * w * delay) / r
    return np.fft.irfft(np.fft.rfft(x, nfft) * H, nfft)[:n], delay
