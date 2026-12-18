"""Regression checks for the optional moving-surface build.

Use the same millimetre, second and kilogram convention as the extension.
These tests use a synthetic flat obstacle far from the opposed pads.
"""
import unittest
import numpy as np
from filament_contact import World


def carrier(rise=0., slide=0.):
    return np.r_[0, slide, rise, np.eye(3).ravel(), .30][None, :]


def plane(radius=.8):
    return [[-radius, -6, 0], [radius, -6, 0], [radius, 6, 0], [-radius, 6, 0]]


def strand(mu=.31, radius=1.3, h=.4, bend=.04, refine=0, attach=True):
    w = World()
    w.dt = 1/1440
    w.refine = refine
    w.iterations = 24
    n = 6
    w.points([[4+(i-2.5)*.4, 0, h, 1e-7, .12] for i in range(n)])
    w.cable(n, .4, 920., bend, .2, 540.)
    w.start(carrier(), [[.68,.25,.455,.069,.62,325.,1100.,.19]])
    if attach:
        i = w.moving_surface(0, 1, plane(radius), [[0, 1, 2], [0, 2, 3]],
                             [[4., .40, 0., 0., 0., 600., mu, 0.]])
        assert i == 0
    return w


class Surface(unittest.TestCase):
    def test_minimum_refinement(self):
        # A reference with a vanishing travel tolerance must bisect on
        # every interval. Skipping discarded coarse steps leaves all
        # accepted results unchanged, including the active guide.
        a,b=strand(h=.109, refine=3),strand(h=.109, refine=3)
        a.limit=1.e-16
        self.assertEqual(a.refine_floor,0)
        b.refine_floor=3
        for goal in [carrier(.016,.038),carrier(.004,.21),carrier(-.08,.25)]:
            for x,y in zip(a.sample_advance(goal,9),b.sample_advance(goal,9)):
                np.testing.assert_array_equal(x,y)
            np.testing.assert_array_equal(a.surface_reactions(),b.surface_reactions())
            np.testing.assert_array_equal(a.save(),b.save())
        self.assertEqual(a.substeps,3*9*8)
        self.assertEqual(b.substeps,a.substeps)
        for invalid in [-1,4]:
            saved=b.save()
            b.refine_floor=invalid
            with self.assertRaises(ValueError):
                b.advance(carrier(),1)
            np.testing.assert_array_equal(b.save(),saved)

    def test_sample_advance_is_observational(self):
        from test_contact import held, tool
        a = held()
        a.refine = 2
        a.trace_jaws = True
        b = a.clone()
        for goal, n in [(tool(1.), 18), (tool(.94, .53), 11), (tool(.85, 1.), 8)]:
            result, q, p, t = a.sample_advance(goal, n)
            control = b.advance(goal, n)
            self.assertEqual(q.shape, (n, 28, 3))
            self.assertEqual(p.shape, (n, 1, 13))
            self.assertEqual(t.shape, (n, 27))
            for logged, expected in [(result, control), (q[-1], b.positions()),
                                     (p[-1], goal), (t[-1], b.tension()),
                                     (a.jaw_samples(), b.jaw_samples()),
                                     (a.save(), b.save())]:
                np.testing.assert_array_equal(logged, expected)
            rows = a.jaw_samples()
            for row in rows:
                np.testing.assert_array_equal(q[int(row[0]), int(row[3])], row[13:16])
            # Observations must not alias the next integration step.
            q.fill(0.)
            p.fill(0.)
            t.fill(0.)
            np.testing.assert_array_equal(a.save(), b.save())
        with self.assertRaises(ValueError):
            a.sample_advance(tool(), 0)

    def test_sample_advance_without_a_rod(self):
        from test_contact import tool, pads
        w = World()
        w.points([[0., 0., 10., 1e-7, .18]])
        w.start(tool(), pads())
        loads, points, jaws, tension = w.sample_advance(tool(.45), 9)
        self.assertEqual(tension.shape, (9, 0))
        self.assertEqual(points.shape, (9, 1, 3))
        np.testing.assert_array_equal(points[-1], w.positions())
        np.testing.assert_allclose(jaws[:, 0, 0], np.linspace(.05, .45, 9))

    def test_trace_grip_and_restart(self):
        from test_contact import held, tool
        a = held()
        a.refine = 2
        b = a.clone()
        self.assertFalse(a.trace_jaws)
        self.assertEqual(a.opposed_history().shape, (0, 3))
        a.trace_jaws = True
        log = a.advance(tool(1.), 18)
        np.testing.assert_array_equal(log, b.advance(tool(1.), 18))
        np.testing.assert_array_equal(a.save(), b.save())
        self.assertGreater(a.substeps, 18)
        self.assertEqual(b.jaw_samples().shape, (0, 16))
        rows = a.jaw_samples()
        for step, ref in enumerate(log):
            r = rows[rows[:, 0] == step]
            np.testing.assert_array_equal(r[:, 3], [26, 27])
            np.testing.assert_allclose(r[:, 4:8].sum(axis=0), ref[:4], atol=1e-13)
            np.testing.assert_allclose(r[:, 10:13].sum(axis=0), ref[6:9], atol=1e-13)
            loc = np.average(r[:, 13:16], axis=0, weights=r[:, 4]+r[:, 5])
            np.testing.assert_allclose(loc, ref[9:12], atol=1e-13)
        c = held()
        c.refine = 2
        c.trace_jaws = True
        c.restart(a.save())
        np.testing.assert_array_equal(c.opposed_history(), [[0, 0, 26], [0, 0, 27]])
        self.assertEqual(c.jaw_samples().shape, (0, 16))
        np.testing.assert_array_equal(c.advance(tool(1.03), 5), a.advance(tool(1.03), 5))
        np.testing.assert_array_equal(c.jaw_samples(), a.jaw_samples())
        self.assertEqual(c.jaw_samples()[:, 0].max(), 4)
        a.trace_jaws = False
        a.advance(tool(gap=1.2), 120)
        self.assertFalse(a.jaw_samples().size)
        self.assertFalse(a.opposed_history().size)

    def test_trace_disjoint_and_unilateral(self):
        # The min/max indices alone cannot identify two disjoint opposed
        # contact islands, or disambiguate an unrelated outer pad contact.
        from test_contact import tool, pads
        w = World()
        w.setg(0., 0., 0.)
        w.points([[0, 0, 10., 1e-7, .18], [0, 0, 14., 1e-7, .18],
                  [0, 0, 10.38, 1e-7, .18], [0, .882, 10., 1e-7, .18]])
        w.start(tool(), pads())
        w.trace_jaws = True
        loads = w.advance(tool(), 1)[0, 14:28]
        r = w.jaw_samples()
        np.testing.assert_array_equal(loads[12:14], [0, 3])
        np.testing.assert_array_equal(r[:, 3], [0, 2, 3])
        np.testing.assert_array_equal(r[:, 8], [1, 1, 0])
        np.testing.assert_array_equal(r[r[:, 6] > 0., 3], [0, 2])
        np.testing.assert_array_equal(w.opposed_history(), [[0, 1, 0], [0, 1, 2]])
        self.assertGreater(r[-1, 5], 0.)
        np.testing.assert_allclose(r[:, 4:8].sum(axis=0), loads[:4], atol=1e-13)

    def test_supported(self):
        w = strand()
        r = w.advance(carrier(), 320)
        self.assertTrue(np.isfinite(r).all())
        self.assertEqual(np.max(r[:, 2]), 0.)
        np.testing.assert_allclose(w.positions()[:, 2], .12, atol=.00002)
        self.assertGreater(w.surface_reactions()[0, 0], 0)
        w.advance(carrier(), 30)
        expected = 6*1.e-7*9810*30*w.dt
        self.assertAlmostEqual(w.surface_reactions()[0, 2], expected, delta=expected*.018)
        w.advance(carrier(-1), 1)
        self.assertEqual(w.surface_reactions().max(), 0.)
        w.advance(carrier(-1), 8)
        self.assertLess(w.positions()[:, 2].max(), .05)

    def test_interior_edge(self):
        # A very thin crossbar midway along a link, all six node centres
        # too far to contact it even when it reaches the initial cable plane.
        w = strand(radius=.02, h=.20, bend=.04, refine=3)
        w.setg(0., 0., 0.)
        a = w.advance(carrier(.20), 38)
        row = w.surface_reactions()[0]
        self.assertEqual(a[:, 2].max(), 0.)
        self.assertGreater(row[0], 0.)
        self.assertGreater(row[1], 2.32)
        self.assertLess(row[1], 2.68)
        self.assertGreaterEqual(w.positions()[2:4, 2].mean(), .318)
        self.assertTrue(np.isfinite(w.positions()).all())

    def test_sliding_and_restart(self):
        w = strand()
        z = strand(mu=0.)
        for obj in (w, z):
            obj.advance(carrier(), 180)
        u = strand()
        u.restart(w.save())
        log = []
        for obj in (w, z, u):
            obj.advance(carrier(slide=.26), 72)
            q = obj.surface_reactions()[0]
            self.assertLessEqual(q[7], 1.e-12)
            log.append(q)
        self.assertGreater(w.positions()[:, 1].min(), .21)
        self.assertLess(np.abs(z.positions()[:, 1]).max(), 1.e-8)
        self.assertGreater(log[0][3], 0.)
        self.assertEqual(log[1][3], 0.)
        np.testing.assert_array_equal(u.positions(), w.positions())
        np.testing.assert_array_equal(log[0], log[2])

    def test_no_remote_force(self):
        u = strand(h=7.)
        z = strand(h=7., attach=False)
        a = u.advance(carrier(.1, .6), 31)
        b = z.advance(carrier(.1, .6), 31)
        np.testing.assert_array_equal(a, b)
        np.testing.assert_array_equal(u.positions(), z.positions())
        self.assertEqual(u.surface_reactions().sum(), 0.)

    def test_coupled_transport(self):
        # No soft or self-contact rows. Only a moving guide can carry the rod.
        # Its tangent must follow the link rather than an inertial reference.
        for mu in (0., .31):
            w = strand(mu=mu, refine=2)
            self.assertFalse(w.surface_coupling)
            w.surface_coupling = True
            w.coupling_every = 8
            w.coupling_tol = 0.
            copy = w.clone()
            w.advance(carrier(), 280)
            initial = w.blocks
            saved = w.save()
            w.advance(carrier(slide=.23), 64)
            copy.restart(saved)
            copy.advance(carrier(slide=.23), 64)
            self.assertGreater(w.blocks, initial)
            np.testing.assert_array_equal(w.positions(), copy.positions())
            np.testing.assert_array_equal(w.surface_reactions(), copy.surface_reactions())
            self.assertLessEqual(w.surface_reactions()[0, 7], 1.e-12)
            target = .23 if mu else 0.
            np.testing.assert_allclose(w.positions()[:, 1], target, atol=.015)
            w.advance(carrier(slide=.23), 60)
            expected = 6.e-7 * 9810 * 60 * w.dt
            self.assertAlmostEqual(w.surface_reactions()[0, 2], expected,
                                   delta=expected*.018)
            np.testing.assert_allclose(w.positions()[:, 2], .12, atol=.00002)

    def test_midspan_coupling(self):
        w = strand(radius=.02, h=.20, refine=3)
        w.setg(0., 0., 0.)
        w.surface_coupling = True
        w.coupling_every = 8
        w.coupling_tol = 0.
        w.advance(carrier(.20), 38)
        row = w.surface_reactions()[0]
        self.assertGreater(w.blocks, 0)
        self.assertTrue(2.32 < row[1] < 2.68)
        self.assertGreaterEqual(w.positions()[2:4, 2].mean(), .318)
        self.assertTrue(np.isfinite(w.positions()).all())
        self.assertLessEqual(row[7], 1.e-12)

    def test_invalid_surface(self):
        w = strand(attach=False)
        for face in [[0,1,4], [-1,1,2], [1,1,1], [0.,1.1,3]]:
            with self.assertRaises(ValueError):
                w.moving_surface(0, 1, plane(), [face],
                                 [[4., .40, 0., 0., 0., 600., .31, 0.]])


if __name__ == '__main__':
    unittest.main()
