"""A die for the audio scenes: the simulated body (a rounded cube of tetrahedra), its pips for the renders, and shared paths.

    V, T, w = die_tets(side)          vertices (m, centred), tetrahedra, lumped vertex volumes
    Vp, Fp = pips(side)               the 21 pips as small discs just above the faces (die frame), for the renders
Opposite faces add to seven: +z 1 / -z 6, +x 2 / -x 5, +y 3 / -y 4.
The solver runs the die softer than the plastic it stands for (the implicit solve stays well conditioned and a landing is resolved
over several steps); the sound scripts use the real material ("plastic" of physaudio.MATERIALS)."""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); AUDIO = os.path.dirname(HERE); ROOT = os.path.dirname(AUDIO)
FEM = os.environ.get("SW_FEM", f"{ROOT}/String_World_Solver/FEM")              # the solver checkout: build/release/cs_run, output/output/<run>
RUNS = f"{FEM}/output/output"
DIE_COL, PIP_COL = (0.80, 0.08, 0.10), (0.97, 0.97, 0.95)
ROUND_P = 8.0                                                                   # the die's surface is |x|^p + |y|^p + |z|^p = h^p: flat faces, rounded edges
FACES = {1: (2, 1), 6: (2, -1), 2: (0, 1), 5: (0, -1), 3: (1, 1), 4: (1, -1)}   # number -> (axis, sign)
_PIPS = {1: [(0, 0)], 2: [(-1, -1), (1, 1)], 3: [(-1, -1), (0, 0), (1, 1)], 4: [(-1, -1), (-1, 1), (1, -1), (1, 1)], 5: [(-1, -1), (-1, 1), (0, 0), (1, -1), (1, 1)],
         6: [(-1, -1), (-1, 0), (-1, 1), (1, -1), (1, 0), (1, 1)]}


def die_tets(side, n=4):
    h = side / 2; g = np.linspace(-1, 1, n + 1); U = np.array([[x, y, z] for x in g for y in g for z in g]); idx = lambda i, j, k: (i * (n + 1) + j) * (n + 1) + k; T = []
    for i in range(n):
        for j in range(n):
            for k in range(n):
                c = [idx(i + a, j + b, k + d) for a in (0, 1) for b in (0, 1) for d in (0, 1)]      # corner (a, b, d) -> c[4a + 2b + d]
                for p in ((1, 2, 4), (1, 4, 2), (2, 1, 4), (2, 4, 1), (4, 1, 2), (4, 2, 1)):      # six tets around the cell's main diagonal
                    T.append([c[0], c[p[0]], c[p[0] + p[1]], c[7]])
    m = np.abs(U).max(1); lp = (np.abs(U) ** ROUND_P).sum(1) ** (1 / ROUND_P); V = U * (np.where(lp > 0, m / np.maximum(lp, 1e-12), 1.0))[:, None] * h; T = np.array(T)
    vol = np.einsum("ij,ij->i", V[T[:, 1]] - V[T[:, 0]], np.cross(V[T[:, 2]] - V[T[:, 0]], V[T[:, 3]] - V[T[:, 0]])) / 6; T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]; vol = np.abs(vol)
    w = np.zeros(len(V)); np.add.at(w, T.ravel(), np.repeat(vol / 4, 4)); return V, T, w


def write_mesh(path, V, T):
    with open(path, "w") as f:
        f.write("MeshVersionFormatted 1\nDimension 3\nVertices\n%d\n" % len(V))
        for p in V: f.write("%.9g %.9g %.9g 0\n" % tuple(p))
        f.write("Tetrahedra\n%d\n" % len(T))
        for t in T: f.write("%d %d %d %d 0\n" % tuple(t + 1))
        f.write("End\n")


def write_obj(path, parts):
    Vs, Fs, k = [], [], 0
    for V, F in parts: Vs.append(V); Fs.append(F + k); k += len(V)
    V = np.vstack(Vs); F = np.vstack(Fs)
    with open(path, "w") as f:
        for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in F: f.write("f %d %d %d\n" % tuple(t + 1))
    return V, F


def pips(side, lift=0.0006, seg=14):
    h = side / 2; r = 0.085 * side; off = 0.27 * side; Vs, Fs = [], []; ang = np.linspace(0, 2 * np.pi, seg, endpoint=False)
    for num, (ax, sg) in FACES.items():
        u, v = (ax + 1) % 3, (ax + 2) % 3
        for a, b in _PIPS[num]:
            c = np.zeros(3); c[ax] = sg * (h + lift); c[u] = a * off; c[v] = b * off; ring = np.tile(c, (seg, 1)); ring[:, u] += r * np.cos(ang); ring[:, v] += r * np.sin(ang)
            k = sum(len(x) for x in Vs); Vs.append(np.vstack([c[None], ring])); Fs.append(np.array([[k, k + 1 + i, k + 1 + (i + 1) % seg] for i in range(seg)]))
    return np.vstack(Vs), np.vstack(Fs)


def pose(X, X0):
    """Rigid fit of a die's vertices X to its rest vertices X0 (centred): centre c and rotation R with X ~ c + X0 R^T."""
    c = X.mean(0); U, _, Vt = np.linalg.svd((X - c).T @ (X0 - X0.mean(0))); R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt; return c, R


def top_face(R):
    """The number on the face that points up."""
    return max(FACES, key=lambda k: FACES[k][1] * R[2, FACES[k][0]])


def surface(T):
    """Boundary triangles of a tet mesh, outward."""
    f = np.vstack([T[:, [1, 2, 3]], T[:, [0, 3, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 1]]]); key = np.sort(f, 1); _, i, c = np.unique(key, axis=0, return_index=True, return_counts=True); return f[i[c == 1]]


if __name__ == "__main__":
    V, T, w = die_tets(0.06); F = surface(T); Vp, Fp = pips(0.06)
    print("die 6 cm: %d vertices, %d tets, %d surface triangles, volume %.1f cm3 (cube 216), %d pip vertices" % (len(V), len(T), len(F), w.sum() * 1e6, len(Vp)))
