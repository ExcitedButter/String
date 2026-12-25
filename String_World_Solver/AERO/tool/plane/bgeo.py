"""A reader of the .bgeo files contact_solver's runs write (cs_run, aero_run: surface_<n>.bgeo), for the S4 checks.

The files are Houdini's binary JSON as ext/HouGeoIO writes it (extern/houjson/json.cpp, BinaryWriter; src/HouGeo.cpp,
ExportHouGeo): the magic byte 0x7f and 'NSJb', then one array ["pointcount", n, "vertexcount", m, "primitivecount", k,
"topology", ["pointref", ["indices", <int32 uniform array>]], "attributes", ["pointattributes", [[<definition>,
["size", 3, "storage", "fpreal32", "values", ["size", 3, "storage", "fpreal32", "pagesize", 1024, "rawpagedata",
<float32 uniform array>]]], ...]], "primitives", [...]]. The positions are float32 (src/io/mesh_io.cpp writes them so),
interleaved per point; the triangles are the topology's indices taken three at a time, over the run's global vertex
numbering (free vertices of the bodies, then their prescribed vertices, then the colliders'). numpy only.

    from bgeo import read_bgeo
    P, T = read_bgeo("output/s4/plane_freefall/surface_100.bgeo")     # float64 [n, 3] (from float32), int64 [k, 3]
"""
from __future__ import annotations

import os
import re
import struct

import numpy as np

MAGIC = b"\x7fNSJb"
_INT = {0x11: "<b", 0x12: "<h", 0x13: "<i", 0x14: "<q", 0x21: "<B", 0x22: "<H"}
_REAL = {0x19: "<f", 0x1a: "<d"}
_UNIFORM = {0x11: np.int8, 0x12: np.int16, 0x13: np.int32, 0x14: np.int64, 0x19: np.float32, 0x1a: np.float64,
            0x21: np.uint8, 0x22: np.uint16}


class _Reader:
    def __init__(self, data):
        self.d, self.i = data, 0

    def byte(self):
        b = self.d[self.i]
        self.i += 1
        return b

    def unpack(self, fmt):
        v = struct.unpack_from(fmt, self.d, self.i)[0]
        self.i += struct.calcsize(fmt)
        return v

    def length(self):
        b = self.byte()
        if b < 0xf1:
            return b
        return self.unpack({0xf2: "<H", 0xf4: "<I", 0xf8: "<q"}[b])

    def value(self):
        tok = self.byte()
        if tok == 0x5b:                                   # '[' array
            out = []
            while self.d[self.i] != 0x5d:
                out.append(self.value())
            self.i += 1
            return out
        if tok == 0x7b:                                   # '{' map: key, value pairs
            out = {}
            while self.d[self.i] != 0x7d:
                k = self.value()
                out[k] = self.value()
            self.i += 1
            return out
        if tok == 0x27:                                   # string
            n = self.length()
            s = self.d[self.i:self.i + n].decode("utf-8")
            self.i += n
            return s
        if tok in _INT:
            return self.unpack(_INT[tok])
        if tok in _REAL:
            return self.unpack(_REAL[tok])
        if tok in (0x30, 0x31):
            return tok == 0x31
        if tok == 0x10:
            return self.byte() != 0
        if tok == 0x00:
            return None
        if tok == 0x40:                                   # uniform array: element type, length, raw data
            et = self.byte()
            n = self.length()
            dt = np.dtype(_UNIFORM[et])
            a = np.frombuffer(self.d, dtype=dt.newbyteorder("<"), count=n, offset=self.i).copy()
            self.i += n * dt.itemsize
            return a
        raise ValueError(f"bgeo: unknown token 0x{tok:02x} at byte {self.i - 1}")


def _pairs(lst):
    """["key", value, "key", value, ...] -> dict."""
    return {lst[k]: lst[k + 1] for k in range(0, len(lst) - 1, 2)}


def read_bgeo(path):
    """(P, T): the point positions (float64 [n, 3], their float32 values) and the triangles (int64 [k, 3])."""
    with open(path, "rb") as f:
        data = f.read()
    if not data.startswith(MAGIC):
        raise ValueError(f"{path}: not a binary geometry file (no 0x7f NSJb magic)")
    r = _Reader(data)
    r.i = len(MAGIC)
    top = _pairs(r.value())
    n = int(top["pointcount"])
    idx = np.asarray(_pairs(_pairs(top["topology"])["pointref"])["indices"], np.int64)
    P = None
    for attr in _pairs(top["attributes"]).get("pointattributes", []):
        definition, body = _pairs(attr[0]), _pairs(attr[1])
        if definition.get("name") == "P":
            values = _pairs(body["values"])
            P = np.asarray(values["rawpagedata"], np.float64).reshape(n, int(values["size"]))
    if P is None:
        raise ValueError(f"{path}: no P attribute")
    if len(idx) % 3:
        raise ValueError(f"{path}: {len(idx)} vertex references are not triangles")
    return P, idx.reshape(-1, 3)


def frames(run_dir):
    """The frame numbers of a run's surface_<n>.bgeo files, sorted."""
    pat = re.compile(r"surface_(\d+)\.bgeo$")
    return sorted(int(m.group(1)) for m in (pat.match(f) for f in os.listdir(run_dir)) if m)


def read_frame(run_dir, n):
    return read_bgeo(os.path.join(run_dir, f"surface_{n}.bgeo"))
