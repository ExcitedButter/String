import numpy as np


def array(value, shape=None, name="array"):
    a = np.asarray(value, dtype=float)
    if not np.isfinite(a).all() or (shape is not None and a.shape != shape):
        raise ValueError("Invalid/nonfinite " + name + "; expected shape " + str(shape))
    return a


def rotation(value):
    r = array(value, (3, 3), "world_from_query rotation")
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-9, rtol=0) or not np.isclose(
            np.linalg.det(r), 1, atol=1e-9, rtol=0):
        raise ValueError("Frame must be an orthonormal, right-handed rotation")
    return r


def unit(value):
    v = array(value, (3,))
    length = np.linalg.norm(v)
    if length <= 0:
        raise ValueError("Zero direction")
    return v / length
