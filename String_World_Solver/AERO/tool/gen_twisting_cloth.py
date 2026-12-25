#!/usr/bin/env python3
"""Generates the [Z25] Figure 22 twisting-cloth assets from the authors' OGC script
(Barrier-Free-Supplementary, OGC/example_cloth_twist.py): a 50x50 sheet and, per difficulty,
the keyframes of its two gripped edges.

The two opposite edges (columns i = 0 and i = 49) are counter-rotated at pi/3 rad/s each about
the sheet's LONG axis -- the line through the centre between the grips -- so each gripped edge
spins in place like a propeller and the relative twist grows at 2 pi/3 rad/s; the angle is a
triangle wave reversing every end_time (6 s easy, 15 s hard). h = 1/60. Keyframe 0 is the
placed geometry; frame f reads keyframe f + 1 (scene.cpp region_target).

Output: asset/twisting_cloth/sheet_50x50.obj, grip_{easy,hard}_{left,right}.npy (gitignored,
regenerable). Pure Python, no numpy: the .npy writer is inlined.
"""
import math, struct, os
n, dt = 50, 1.0 / 60.0
LX, LY = 1.5, 1.0    # OGC's square_cloth.usd is 150 x 100 units at scale 0.01: 1.5 m grip-to-grip, 1.0 m along the grips
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'asset', 'twisting_cloth')
os.makedirs(out, exist_ok=True)
V = [(-LX / 2 + LX * i / (n - 1), -LY / 2 + LY * j / (n - 1), 0.0) for j in range(n) for i in range(n)]
with open(os.path.join(out, 'sheet_50x50.obj'), 'w') as f:
    f.write('# 50x50-vertex sheet, %.2f x %.2f m, x-y plane (2500 V / 4802 F, [Z25] Table 2 Fig. 22; OGC geometry)\n' % (LX, LY))
    for v in V: f.write('v %.6f %.6f %.6f\n' % v)
    for j in range(n - 1):
        for i in range(n - 1):
            a = j * n + i + 1; b = a + 1; c = a + n; d = c + 1
            if (i + j) % 2 == 0: f.write('f %d %d %d\nf %d %d %d\n' % (a, b, d, a, d, c))
            else: f.write('f %d %d %d\nf %d %d %d\n' % (a, b, c, b, d, c))
def theta_of(t, end_time, w=math.pi / 3):
    per = 2 * end_time; tt = t % per
    return w * tt if tt <= end_time else w * (per - tt)
def write_npy(path, frames_xyz):
    nk, nv = len(frames_xyz), len(frames_xyz[0])
    header = "{'descr': '<f8', 'fortran_order': False, 'shape': (%d, %d, 3), }" % (nk, nv)
    pad = 64 - ((10 + len(header) + 1) % 64); header += ' ' * pad + '\n'
    with open(path, 'wb') as f:
        f.write(b'\x93NUMPY' + bytes([1, 0]) + struct.pack('<H', len(header)) + header.encode('latin1'))
        f.write(struct.pack('<%dd' % (nk * nv * 3), *[c for fr in frames_xyz for v in fr for c in v]))
for name, end_time, frames in (('easy', 6.0, 720), ('hard', 15.0, 1800)):
    for side, i0, sign in (('left', 0, +1.0), ('right', n - 1, -1.0)):
        ids = [j * n + i0 for j in range(n)]   # select_vertices order: ascending local id
        frames_xyz = []
        for k in range(frames + 1):
            th = sign * theta_of(k * dt, end_time); c, s = math.cos(th), math.sin(th)
            frames_xyz.append([(x, c * y - s * z, s * y + c * z) for (x, y, z) in (V[v] for v in ids)])
        write_npy(os.path.join(out, 'grip_%s_%s.npy' % (name, side)), frames_xyz)
    print('%s: %d keyframes per grip' % (name, frames + 1))
