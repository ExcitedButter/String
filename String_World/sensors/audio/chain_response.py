"""Four-chain acoustics and numeric checks for the solver experiment."""
import io
import wave

import numpy as np

from String_World.harness.self_evolution.film import problem


def response(path):
    """Drive each measured unit-impulse response with its chain's left reaction."""
    p = problem()
    pieces = []
    with np.load(path, allow_pickle=False) as z:
        for i, case in enumerate(p["cases"]):
            x = z[f"chain{i}"][:, 0, 0, 1]
            count = len(x)-1
            # x[1] is proportional to the reaction at the fixed left endpoint.
            # Integrate over every 48 kHz bin instead of downsampling pointwise.
            cumulative = np.r_[0., np.cumsum(.5*(x[1:]+x[:-1]))] / count
            edges = np.linspace(0, count, round(p["rate"]*case["H"])+1)
            impulses = np.diff(np.interp(edges, np.arange(count+1), cumulative))
            ring = z[f"body{i}"][:, 0]
            trace = np.convolve(impulses, ring)[:p["audio_frames"]]
            trace[-240:] *= np.linspace(1, 0, 240)
            peak = np.max(np.abs(trace))
            if not np.isfinite(peak) or peak <= 0:
                raise ValueError("Expected an audible finite modal response")
            pieces.extend((trace/peak, np.zeros(p["rate"]//10)))
    pcm = np.rint(np.concatenate(pieces)*26000).astype("<i2")
    buf = io.BytesIO()
    with wave.open(buf, "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(p["rate"])
        out.writeframes(pcm.tobytes())
    return buf.getvalue()


def verify_audio(work, result):
    output = work / "response.wav"
    if result["audio"]:
        ref = response(work / result["best"]["folder"] / "run/chains.npz")
        if output.is_symlink() or output.read_bytes() != ref:
            raise ValueError("Changed response audio")
    elif output.exists() or output.is_symlink():
        raise ValueError("Unexpected response before the chains pass")
