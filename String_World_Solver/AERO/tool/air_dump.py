"""Reader for the air solver's frame dumps (src/air/air_dump.h): AIRDUMP1 and AIRDUMP2.

read_dump(path) -> {"format": 1 or 2, "h0": float, "max_level": int, "channels": [tag, ...],
                    "tiles": {(level, i, j, k): {"type": uint8[512], "data": float32[n_channels, 512]}}}
AIRDUMP1's channels are u, v, w (the velocity on each cell's lower faces), vor (vorticity) and dye; an AIRDUMP2 file lists its own
(u, v, w, vor, dye, xc, the committed x of the grid, the flow map's gauge, and pc, the commit's pressure impulse per cell: the
pressure is p = -rho pc / h; src/air/README.md, The gauge). The type bytes are raw: bits 0-3 the cell
type (1 DIRICHLET, 2 INTERIOR, 4 NEUMANN), bits 4-6 the wall bits of the cell's lower x, y, z faces. Cell offset = i*64 + j*8 + k.
usage: python tool/air_dump.py FILE   (prints the format, h0, the maximum level, the channels and the leaf tiles per level)
"""
import struct
import sys
from pathlib import Path

import numpy as np

MAGIC1 = b"AIRDUMP1"
MAGIC2 = b"AIRDUMP2"
HEADER = struct.Struct("<8siiifiq")   # AIRDUMP1: magic, dim, channels, cells, h0, max_level, n_tiles
HEADER2 = struct.Struct("<8siifiqi")  # AIRDUMP2: magic, dim, cells, h0, max_level, n_tiles, n_channels; then the 8-byte tags
CHANNELS1 = ["u", "v", "w", "vor", "dye"]


def tile_dtype(n_channels, cells=512):
    """One tile record: int32[4] (coordinates, level), uint8[cells] types, float32[n_channels, cells] data."""
    return np.dtype([("head", "<i4", (4,)), ("type", "u1", (cells,)), ("data", "<f4", (n_channels, cells))])


TILE_DTYPE = tile_dtype(len(CHANNELS1))   # AIRDUMP1's record


def read_dump(path):
    """Raises ValueError for a .tmp name, a file shorter than its header, a magic other than AIRDUMP1 and AIRDUMP2, a wrong
    layout, a negative tile count, and a tile count that does not match the file size (truncated or corrupted)."""
    path = Path(path)
    if path.suffix == ".tmp":
        raise ValueError(f"{path}: unfinished dump")
    size = path.stat().st_size
    with open(path, "rb") as f:
        magic = f.read(8)
        if magic == MAGIC1:
            head = magic + f.read(HEADER.size - 8)
            if len(head) < HEADER.size:
                raise ValueError(f"{path}: shorter than the AIRDUMP1 header ({len(head)} of {HEADER.size} bytes)")
            _, dim, n_channels, cells, h0, max_level, n_tiles = HEADER.unpack(head)
            if dim != 8 or n_channels != 5 or cells != 512:
                raise ValueError(f"{path}: AIRDUMP1 layout mismatch")
            channels, header_size, fmt = list(CHANNELS1), HEADER.size, 1
        elif magic == MAGIC2:
            head = magic + f.read(HEADER2.size - 8)
            if len(head) < HEADER2.size:
                raise ValueError(f"{path}: shorter than the AIRDUMP2 header ({len(head)} of {HEADER2.size} bytes)")
            _, dim, cells, h0, max_level, n_tiles, n_channels = HEADER2.unpack(head)
            if not (1 <= dim <= 64) or cells != dim ** 3:
                raise ValueError(f"{path}: AIRDUMP2 layout mismatch (dim {dim}, cells {cells})")
            if not (1 <= n_channels <= 64):
                raise ValueError(f"{path}: AIRDUMP2 channel count {n_channels} outside 1 to 64")
            tags = f.read(8 * n_channels)
            if len(tags) < 8 * n_channels:
                raise ValueError(f"{path}: shorter than the AIRDUMP2 header and its channel tags")
            channels = []
            for c in range(n_channels):
                tag = tags[8 * c: 8 * c + 8].split(b"\0", 1)[0]
                if not tag or any(ch < 0x21 or ch > 0x7E for ch in tag):
                    raise ValueError(f"{path}: AIRDUMP2 channel tag {c} is empty or not printable ASCII")
                channels.append(tag.decode("ascii"))
            header_size, fmt = HEADER2.size + 8 * n_channels, 2
        elif len(magic) < 8:
            raise ValueError(f"{path}: shorter than a dump's header ({len(magic)} bytes)")
        else:
            raise ValueError(f"{path}: not an AIRDUMP1 or AIRDUMP2 file (magic {magic!r})")
        if n_tiles < 0:
            raise ValueError(f"{path}: negative tile count {n_tiles}")
        # checked before reading, so a corrupted count cannot ask numpy for a huge array
        dtype = tile_dtype(len(channels), cells)
        record_bytes = size - header_size
        if record_bytes != n_tiles * dtype.itemsize:
            raise ValueError(f"{path}: {n_tiles} tiles in the header but {record_bytes} bytes of tile records "
                             f"(truncated or corrupted)")
        raw = np.fromfile(f, dtype=dtype, count=n_tiles)
    if raw.shape[0] != n_tiles:
        raise ValueError(f"{path}: truncated ({raw.shape[0]} of {n_tiles} tiles)")
    tiles = {}
    for rec in raw:
        i, j, k, level = (int(v) for v in rec["head"])
        tiles[(level, i, j, k)] = {"type": rec["type"].copy(), "data": rec["data"].copy()}
    return {"format": fmt, "h0": float(h0), "max_level": int(max_level), "channels": channels, "tiles": tiles}


if __name__ == "__main__":
    d = read_dump(sys.argv[1])
    levels = {}
    for (level, *_), _t in d["tiles"].items():
        levels[level] = levels.get(level, 0) + 1
    print(f"AIRDUMP{d['format']}  h0 {d['h0']}  max_level {d['max_level']}  channels {' '.join(d['channels'])}  "
          f"leaf tiles per level {dict(sorted(levels.items()))}")
