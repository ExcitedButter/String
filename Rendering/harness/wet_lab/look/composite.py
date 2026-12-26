"""In-place grading of two camera regions in a limited-range YUV420p frame."""
import ctypes as ct
from pathlib import Path

WIDTH, HEIGHT = 1920, 1080
FRAME = WIDTH * HEIGHT * 3 // 2
WINDOWS = ((0, 60, 1176, 944), (1180, 60, 740, 944))


class Composite:
    def __init__(self, library, low_key=False):
        self.lib = lib = ct.CDLL(str(Path(library).resolve(strict=True)))
        lib.make_lens.argtypes = [ct.c_int] * 4
        lib.make_lens.restype = ct.c_void_p
        lib.free_lens.argtypes = [ct.c_void_p]
        lib.free_lens.restype = None
        lib.finish.argtypes = [ct.c_void_p, ct.c_void_p] + [ct.c_int] * 4
        lib.finish.restype = ct.c_int
        self.lenses = []
        for i, (_, _, w, h) in enumerate(WINDOWS):
            lens = lib.make_lens(w, h, i, low_key)
            if not lens:
                self.close()
                raise ValueError("Could not create camera window")
            self.lenses.append(lens)

    def apply(self, frame):
        if len(frame) != FRAME or len(self.lenses) != len(WINDOWS):
            raise ValueError("Expected an open compositor and one YUV420p frame")
        data = (ct.c_ubyte * FRAME).from_buffer(frame)
        for lens, (x, y, _, _) in zip(self.lenses, WINDOWS):
            if self.lib.finish(lens, data, WIDTH, HEIGHT, x, y):
                raise ValueError("Invalid camera placement")
        return frame

    def close(self):
        while self.lenses:
            self.lib.free_lens(self.lenses.pop())

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
