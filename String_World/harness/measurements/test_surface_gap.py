"""Geometry tests for the saved-mesh checks."""
import unittest
import numpy as np

from String_World.harness.measurements.surface_gap import point_triangle_distance, nearest_face_sample


class SurfaceGap(unittest.TestCase):
    def test_projection_inside_edge_vertex_winding_and_degenerate(self):
        tri = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0.]])
        points = [[.25, .25, .3], [.5, -.1, 0], [-1, -1, 0], [1., 1., 1.]]
        triangles = np.broadcast_to(tri, (4, 3, 3))
        target = [.3, .1, np.sqrt(2), np.sqrt(1.5)]
        for faces in [triangles, triangles[:, ::-1]]:
            np.testing.assert_allclose(point_triangle_distance(points, faces), target, atol=1e-15)
        with self.assertRaises(ValueError):
            point_triangle_distance(points, np.zeros_like(triangles))

    def test_parallel_surfaces_exclude_own_faces(self):
        plane = np.array([[0., .0, 0], [1, 0, 0], [0, 1, 0]])
        vertices = np.vstack([plane, plane + [0, 0, .0001]])
        f = np.arange(6).reshape(2, 3)
        labels = np.repeat([3, 4], 3)
        node, face, d = nearest_face_sample(vertices, f, labels, candidates=2)
        self.assertEqual(len(node), 6)
        self.assertTrue(np.all(labels[node] != labels[f[face, 0]]))
        np.testing.assert_allclose(d, .0001, atol=1e-15)
        with self.assertRaises(ValueError):
            nearest_face_sample(vertices, f, labels[::-1].copy() * np.arange(6), candidates=2)


if __name__ == "__main__":
    unittest.main()
