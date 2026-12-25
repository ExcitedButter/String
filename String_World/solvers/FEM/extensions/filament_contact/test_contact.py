"""Run in a clean build folder with the compiled extension on PYTHONPATH."""
import unittest
import numpy as np
from filament_contact import World


def tool(x=0, gap=.30, height=10):
    return np.r_[x, 0, height, np.eye(3).ravel(), gap][None, :]


def pads(mu=.82, spin=.2):
    return np.array([[.75, .28, .54, .08, mu, 630, 2600, spin]])


def held():
    w = World()
    w.dt = 1/720
    count = 27
    w.points([[0, 0, 10 + i * .4, 1e-7, .18] for i in range(-count, 1)])
    w.cable(count + 1, .4, 1200, .012, .4, 520)
    w.start(tool(), pads())
    return w


def travel(w, offset, steps=240):
    a = w.advance(tool(offset), steps)
    return np.linalg.norm(w.positions()[-1] - [offset, 0, 10]), a


class Contact(unittest.TestCase):
    def test_release(self):
        w = held()
        a = w.advance(tool(), 72)
        self.assertGreater(a[:, 2].min(), 0)
        b = w.clone()
        c = w.clone()
        b.material(pads(0))
        ha, diag = travel(w, 2)
        b.advance(tool(), 240)
        rel = c.advance(tool(gap=1.2), 240)
        self.assertLess(ha, .01)
        self.assertLess(diag[:, -15].max(), 1.03)
        self.assertLess(b.positions()[-1, 2], 0)
        self.assertLess(c.positions()[-1, 2], 0)
        self.assertEqual(rel[-1, 2], 0)
        self.assertTrue(np.isfinite(diag).all())

    def test_rigid(self):
        w = World()
        pts = np.array([[0, 0, .2*i, .2] for i in range(-12, 13)])
        w.solid(pts, 1.8e-5, tool()[0, :12])
        w.start(tool(), pads())
        a = w.advance(tool(1), 360)
        self.assertGreater(a[:, 2*14 + 2].min(), 0)
        self.assertLess(np.linalg.norm(w.rigid()[:3] - [1, 0, 10]), .01)
        w.advance(tool(1, gap=2), 210)
        self.assertLess(w.rigid()[2], 0)

    def test_lattice(self):
        w = World()
        w.points([[-1,-1,0,0,.15], [1,-1,0,0,.15], [0,1,0,0,.15], [0,.6,1,1.e-6,.15]])
        w.lattice([[i,3,7] for i in range(3)], [[0,1,2,3,16]], [[0,1,3]], np.empty((0,2)))
        w.start(tool(0, .6, 2), pads())
        w.advance(tool(0, .6, 1.45), 90)
        z = w.positions()[-1, 2]
        self.assertLess(z, .93)
        w.advance(tool(0, .6, 2), 150)
        self.assertAlmostEqual(w.positions()[-1, 2], 1., 2)

    def test_determinism(self):
        a = held()
        b = a.clone()
        np.testing.assert_array_equal(travel(a, 2)[1], travel(b, 2)[1])

    def test_restart_at_frame_boundary(self):
        a = held()
        a.advance(tool(1), 155)
        b = held()
        b.restart(a.save())
        self.assertGreater(np.max(abs(a.tension())),.001)
        np.testing.assert_array_equal(a.tension(),b.tension())
        np.testing.assert_array_equal(a.save(),b.save())
        np.testing.assert_array_equal(travel(a, 2)[1], travel(b, 2)[1])
        np.testing.assert_array_equal(a.positions(), b.positions())

    def test_previous_snapshot_schema(self):
        a=held()
        a.advance(tool(1),155)
        snapshot=a.save()
        self.assertEqual(snapshot[-29],-1.)
        b=held()
        b.restart(snapshot[:-29])
        np.testing.assert_array_equal(b.tension(),np.zeros(27))
        np.testing.assert_array_equal(travel(a,2)[1],travel(b,2)[1])

    def test_one_sided_bearing(self):
        w=World()
        w.dt=1/1440
        w.points([[0.,0.,1.,1.e-6,.12]])
        w.foundation([[0,1.,.15,.10]])
        w.start(tool(),pads())
        f=w.advance(tool(),960)
        self.assertAlmostEqual(float(w.positions()[0,2]),1.-.00981/.15,4)
        self.assertAlmostEqual(f[-1,-2],.00981,5)
        w.setg(0.,0.,9810.)
        f=w.advance(tool(),180)
        self.assertGreater(w.positions()[0,2],2.)
        self.assertEqual(f[-1,-2],0.)

    def test_web_shear_and_restart(self):
        def fixture(mu):
            w=World();w.dt=1/1440;w.iterations=16
            w.refine=2;w.pad_mu=mu;w.pad_k=184.;w.web_shear=216.
            w.points([[0.,i*.4,.17,2.e-7,.17]for i in range(-2,3)])
            w.cable(5,.4,730.,.04,.45,440.)
            w.points([[-25.,-20.,0.,0.,.03],[25.,-20.,0.,0.,.03],[0.,30.,0.,0.,.03]])
            w.lattice(np.empty((0,3)),np.empty((0,5)),[[5,6,7]],np.empty((0,2)))
            w.start(tool(),pads())
            w.setg(580.,0.,-9810.)
            return w
        w=fixture(.42);b=fixture(0.)
        w.advance(tool(),150);b.advance(tool(),150)
        self.assertLess(abs(w.positions()[2,0]),.0001)
        self.assertGreater(b.positions()[2,0],.8)
        self.assertEqual(w.stick_contacts,5)
        self.assertEqual(b.stick_contacts,0)
        new=fixture(.42)
        new.restart(w.save())
        np.testing.assert_array_equal(w.advance(tool(),196),new.advance(tool(),196))
        np.testing.assert_array_equal(w.positions(),new.positions())
        w.setg(0.,0.,9810.);w.advance(tool(),62)
        self.assertEqual(w.stick_contacts,0)
        self.assertGreater(w.positions()[2,2],.2)

    def test_free_string_constitutive_terms(self):
        from string_spec import FreeString
        spec=FreeString(.0004,.21,4.8e-12,.000165,.000158)
        rng=np.random.default_rng(9)
        p=np.outer(np.arange(21),[.4,0.,0.])+rng.normal(0,.009,(21,3))
        # Evaluate both interior force terms as in string_system.cu,
        # independently of the mixed mm/mN units of the contact backend.
        x=p*.001
        d=np.diff(x,axis=0)
        L=np.linalg.norm(d,axis=1)
        f=spec.EA*(L/spec.h0-1)[:,None]*d/L[:,None]
        b=-spec.EI*(x[:-4]-4*x[1:-3]+6*x[2:-2]-4*x[3:-1]+x[4:])/spec.h0**3
        direct=1000.*(f[2:-1]-f[1:-2]+b)
        got=spec.internal_force_mN(p)
        np.testing.assert_allclose(got[2:-2],direct,atol=2.e-11)
        np.testing.assert_allclose(got.sum(0),0,atol=2.e-11)
        np.testing.assert_allclose(np.cross(p,got).sum(0),0,atol=2.e-11)

    def test_surface_reaction(self):
        # A free vertex is supported above the interior of a wide triangle.
        w=World();w.dt=1/1440;w.iterations=17
        w.points([[-3.,-2.,0.,0.,.01],[3.,-2.,0.,0.,.01],[0.,3.,0.,0.,.01],
                  [.2,-.1,.43,1.e-6,.01]])
        w.lattice(np.empty((0,3)),np.empty((0,5)),[[0,1,2]],np.empty((0,2)))
        with self.assertRaises(ValueError):
            w.patches([[0,1],[0,2]],.32,150.,.31)
        w.patches([[0,1],[1,1],[2,1],[3,2]],.32,150.,.31)
        with self.assertRaises(ValueError):
            w.points([[0.,2.,.53,1e-6,.02]])
        w.start(tool(),pads())
        w.advance(tool(),720)
        self.assertAlmostEqual(w.positions()[3,2],.32-.00981/150,5)
        w.setg(0.,0.,9810.);w.advance(tool(),64)
        self.assertGreater(w.positions()[3,2],1.)

    def test_surface_crossed_edges(self):
        # Lower indices are pinned, and the free edge lies over an
        # interior span. Endpoint-only collision detection would miss it.
        def simulate(reverse):
            base=np.array([[-2.,0.,0.,0.,.01],[2.,0.,0.,0.,.01],[0.,0.,-1.,0.,.01]])
            top=np.array([[0.,-2.,.301,1.e-6,.01],[0.,2.,.301,1.e-6,.01],[0.,0.,1.3,0.,.01]])
            w=World();w.dt=1/1440;w.iterations=20
            w.points(np.vstack((top,base)if reverse else(base,top)))
            w.lattice(np.empty((0,3)),np.empty((0,5)),[[0,1,2],[3,4,5]],np.empty((0,2)))
            w.patches([[j,1+j//3]for j in range(6)],.3,185.,.14)
            w.start(tool(),pads());w.advance(tool(),110)
            i=0 if reverse else 3
            return w.positions()[i:i+2,2]
        a=simulate(True);b=simulate(False)
        np.testing.assert_allclose(a,b,atol=1e-8)
        np.testing.assert_allclose(a,.3-2*.00981/185,atol=1e-6)

    def test_filament_self_contact(self):
        # The first and last spans pass at right angles. No two
        # particle centres approach within two radii.
        w=World();w.iterations=24;w.dt=1/1440
        pts=np.array([[-.30,0.,0.],[.30,0.,0.],[0.,.30,.23],[0.,-.30,.23]])
        w.points(np.c_[pts,[0.,0.,1e-7,1e-7],np.full(4,.123)])
        w.cable(4,.6,6.,.0001,.15,660.)
        w.setg(0.,0.,0.)
        w.start(tool(),pads())
        w.advance(tool(),1)
        self.assertGreater(w.positions()[2:,2].mean(),.244)
        np.testing.assert_array_equal(w.positions()[:2],pts[:2])

    def test_loaded_rim_equilibrium(self):
        # Localized support combined with fully implicit axial constraints.
        # The transverse ridge is an independent, fixed triangle mesh.
        def run(nit, every):
            w=World();w.dt=1/1440;w.iterations=nit
            w.coupling_every=every;w.coupling_tol=1.e-6
            w.web_shear=228.;w.pad_mu=.24;w.pad_k=183.;w.string_drag=16.
            x=np.arange(-8,9)*.374
            w.points(np.stack((x,x*0,.170-.051*np.abs(x),
                      np.where(np.abs(x)>2.9,0,8.2e-8),np.full(17,.158)),axis=1))
            w.cable(17,.374,710.,.063,.46,540.)
            w.points([[0,-1,0,0,.15],[0,1,0,0,.15],[-.85,0,-.85,0,.15],[.85,0,-.85,0,.15]])
            w.lattice(np.empty((0,3)),np.empty((0,5)),[[17,18,19],[18,17,20]],np.empty((0,2)))
            w.start(tool(),pads());w.advance(tool(),175)
            q=w.positions()[:17];t=w.tension()
            mechanical=(np.linalg.norm(np.diff(q,axis=0),axis=1)-.374)*710.
            return abs(t-mechanical).max(),t.max(),q[8,2],w.blocks
        raw=run(24,0)
        corrected=run(24,8)
        refined=run(96,8)
        self.assertLess(corrected[0],.0005)
        self.assertLess(corrected[0],raw[0]*.015)
        self.assertGreater(corrected[3],0)
        self.assertLess(abs(corrected[1]-refined[1]),.002)
        self.assertAlmostEqual(corrected[2],refined[2],4)
        self.assertGreater(corrected[2],.157)
        self.assertGreater(corrected[1],.28)
        self.assertLess(corrected[1],.32)

    def test_bad_tetra(self):
        w = World()
        w.points([[0,0,0,1,.18]]*4)
        with self.assertRaises(ValueError):
            w.lattice(np.empty((0,3)), [[0,1,2,3,2]], np.empty((0,3)), np.empty((0,2)))


if __name__ == "__main__":
    unittest.main()
