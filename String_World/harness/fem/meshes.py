"""Primitive meshes shared by the impact and dribbling experiments."""
import numpy as np


def icosphere(sub):
    t = (1 + 5 ** 0.5) / 2
    V = np.array([[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t], [0, -1, -t], [0, 1, -t],
                  [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]], float)
    F = [[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8],
         [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9], [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]]
    V /= np.linalg.norm(V, axis=1)[:, None]; V = list(V)
    for _ in range(sub):
        cache = {}; F2 = []
        def mid(a, b):
            k = (min(a, b), max(a, b))
            if k not in cache:
                m = V[a] + V[b]; V.append(m / np.linalg.norm(m)); cache[k] = len(V) - 1
            return cache[k]
        for a, b, c in F:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a); F2 += [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
        F = F2
    return np.array(V), np.array(F)


def write_ball_mesh(path, radius, sub=1):
    V, F = icosphere(sub); V = np.vstack([V * radius, [0, 0, 0]]); c = len(V)       # centre fan of tets
    with open(path, "w") as f:
        f.write("MeshVersionFormatted 1\nDimension 3\nVertices\n%d\n" % len(V))
        for v in V: f.write("%.9g %.9g %.9g 0\n" % tuple(v))
        f.write("Tetrahedra\n%d\n" % len(F))
        for a, b, cc in F: f.write("%d %d %d %d 0\n" % (a + 1, b + 1, cc + 1, c))
        f.write("End\n")
    vol = sum(abs(np.dot(V[a], np.cross(V[b], V[cc]))) / 6 for a, b, cc in F)
    return V, vol


def box_mesh(half, n=4):
    """Closed box, each face n x n quads. Returns V, F and the face id of every triangle."""
    V = []; F = []
    for ax in range(3):
        u, w = (ax + 1) % 3, (ax + 2) % 3
        for sgn in (-1, 1):
            base = len(V)
            for i in range(n + 1):
                for j in range(n + 1):
                    p = np.zeros(3); p[ax] = sgn * half[ax]; p[u] = (2 * i / n - 1) * half[u]; p[w] = (2 * j / n - 1) * half[w]
                    V.append(p)
            for i in range(n):
                for j in range(n):
                    a = base + i * (n + 1) + j; b = a + 1; c = a + n + 1; d = c + 1
                    F += [[a, c, b], [b, c, d]] if sgn > 0 else [[a, b, c], [b, d, c]]
    return np.array(V), np.array(F)
