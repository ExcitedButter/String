"""Tests of the public W2 reference contracts. No GPU, downloads or media output."""
from contextlib import redirect_stderr
from io import BytesIO, StringIO
from importlib.util import find_spec
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from Rendering.harness.film import check_clip
from tasks import run, shot_archive
from tasks.daily_life.cell_culture.pour.sampling import integration_step, sample_steps


class Shots(unittest.TestCase):
    @unittest.skipUnless(find_spec("scipy"), "harp feature mix")
    def test_harp_mix_alignment(self):
        import numpy as np
        from tasks.daily_life.harp.check_mix import similarity

        voice = np.zeros(500)
        voice[120:124] = [-.1, .3, -.4, .2]
        same = similarity(voice, 2*voice)
        self.assertEqual(same["peak_lag_samples"], 0)
        self.assertAlmostEqual(same["aligned"], 1)
        self.assertAlmostEqual(same["fit_gain"], 2)
        self.assertEqual(similarity(voice, np.roll(voice, 17))["peak_lag_samples"], 17)
        with self.assertRaises(ValueError):
            similarity(voice, np.zeros_like(voice))

    @unittest.skipUnless(find_spec("scipy"), "feature clocks")
    def test_feature_frame_selection(self):
        import numpy as np
        from tasks.check_feature import CUTS, physical_times, pour_transition, selection, spec

        cursor, count, readouts = 426, 0, 0
        for key, (first, length, _) in CUTS.items():
            self.assertEqual(cursor, first)
            take = selection(key)
            self.assertEqual(len(take), length)
            self.assertEqual(take[-1], spec(key)["frames"] - 1)
            self.assertTrue(np.all(np.diff(take) > 0))
            readouts += int((take >= spec(key)["readout_frame"]).sum())
            cursor += length + 45
            count += length
        self.assertEqual((cursor-45, count, readouts+20), (2813, 2162, 886))
        np.testing.assert_array_equal(selection("harp")[196:], np.arange(256, 552))
        self.assertEqual(selection("harp")[83], 108)
        where, other, weights = pour_transition()
        self.assertEqual((where[0], where[-1], other[0], other[-1]), (100, 119, 220, 239))
        self.assertTrue((weights[0] == 0).all() and (weights[-1] == 1).all())
        data = dict(shot_frame=np.array([0, 0]), layer=np.array([0, 1]),
                    sample=np.array([0, 1]), integration_time_s=np.array([.5, .05]))
        self.assertEqual([x["time_s"] for x in physical_times("water_pour", data, 1)[0]], [.5, .05])
        with self.assertRaises(ValueError):
            physical_times("water_pour", data, 2)
        with self.assertRaises(ValueError):
            physical_times("water_pour", dict(data, sample=np.array([0, -1])), 1)

    @unittest.skipUnless(find_spec("numpy"), "luminance controls")
    def test_feature_luminance_control(self):
        import numpy as np
        from Rendering.harness.film.edits import check_range

        samples = np.broadcast_to(np.arange(40, dtype=np.uint8)[:, None, None], (40, 90, 160))
        take = np.arange(4, 36)
        report = check_range(samples[take], samples, take)
        self.assertEqual(report["mean"], 0.)
        self.assertEqual(report["control"]["15"]["shifted"], 15.)
        self.assertEqual(report["control"]["-15"]["closer"], 21)
        with self.assertRaises(ValueError):
            check_range(samples[take], samples, take[::-1])
        with self.assertRaises(ValueError):
            check_range(samples[take], samples, take, transition=([0], [-1], np.ones((1, 90, 160))))

    @unittest.skipUnless(find_spec("scipy"), "liquid jet")
    def test_jet_station_and_stress_ratio(self):
        import numpy as np
        from tasks.daily_life.water_pour.jet import compare, projected, scales, section

        points = np.array([[0., 0., 55.], [0., 0., 75.], [33., 0., 62.],
                           [2., 2., 60.], [3., 4., 66.], [4., 6., 72.]])
        selected, local = section(points/1000., np.eye(4))
        np.testing.assert_array_equal(selected, [3, 4, 5])
        np.testing.assert_allclose(projected(local), 0., atol=1e-12)
        example = scales(5450, 1.040752008114386)
        self.assertAlmostEqual(example["diameter_mm"], 9.20361, places=5)
        self.assertAlmostEqual(example["weber"], 138.45873, places=5)
        self.assertAlmostEqual(scales(5450, 2*example["speed_m_s"])["weber"], 4*example["weber"])
        with self.assertRaises(ValueError):
            scales(0, 1.)
        with self.assertRaises(ValueError):
            compare([dict(quarter_tick=2)], [dict(quarter_tick=3)])

    @unittest.skipUnless(find_spec("scipy"), "tracer projections")
    def test_tracer_cleanup_and_profile_distance(self):
        import numpy as np
        from tasks.daily_life.paper_plane.jet import remove_specks
        from String_World.harness.aero.tracer import profile_distance, project_cells

        original = np.array([[.07, .07, 0., .1], [0., 0., .02, 0.],
                             [.003, 0., 0., 0.]], dtype=np.float16)
        expected = original.copy()
        expected[1, 2] = 0.
        clean, removed = remove_specks(original)
        self.assertEqual(removed, 1)
        np.testing.assert_array_equal(clean, expected)
        self.assertGreater(original[1, 2], 0.)
        # Normalization drops the amplitude factor. A two-bin shift at 2.5 mm is 5 mm.
        self.assertAlmostEqual(profile_distance([3, 0, 0], [0, 0, 8], .86, .0025)["w1_mm"], 5.)
        self.assertIsNone(profile_distance([0, 0], [0, 1], .86, .0025))
        with self.assertRaises(ValueError):
            profile_distance([-1, 3], [2, 1], 0., .1)
        p = np.array([[0., 1., 0.], [0., 0., 0.], [10., 1., 0.]])
        profiles, total = project_cells(p, np.ones(3), 1., [0., 2., 0.], [-.5, -.5], 1., (2, 2))
        np.testing.assert_allclose(profiles, [[1.25, 0.], [1.25, 0.]])
        self.assertAlmostEqual(total, 1.25 + np.sqrt(101))

    @unittest.skipUnless(find_spec("numpy"), "adaptive air grid")
    def test_dye_bounds_and_advective_momentum_flux(self):
        import numpy as np
        from String_World.harness.aero.tracer import jet_metrics

        t = np.zeros(512, np.uint8)
        t[[0, 64, 128]] = [18, 2, 4]  # wall bit, interior, non-interior
        v = np.zeros((2, 512))
        v[:, [0, 64, 128]] = [[-2., 3., 500.], [.5, -.01, 7.]]
        dump = dict(tiles={(0, 0, 0, 0): dict(type=t, data=v)},
                    h0=1., max_level=0, channels=["u", "dye"])
        r = jet_metrics(dump, [.5, 3., .5], [0., 0.], 1., (3, 3), [0., 1.], [0., .5, .5], 2.)
        self.assertEqual((r["below_zero"], r["above_one"], r["cells"]), (1, 0, 2))
        self.assertAlmostEqual(r["negative_magnitude_m3"], .01)
        self.assertAlmostEqual(r["total"], .32)
        np.testing.assert_array_equal(r["flux_N"], [8., 18.])
        np.testing.assert_array_equal(r["area_m2"], [1., 1.])

    @unittest.skipUnless(find_spec("scipy"), "analytical inset checks")
    def test_inset_force_modes_clock_and_vorticity(self):
        import numpy as np
        from tasks.daily_life.harp.inset import profile
        from tasks.daily_life.snowball.inset import acceleration
        from tasks.daily_life.water_pour.inset import compare_curl

        distance = np.linspace(0., 1., 101)
        harp = profile(distance, 2*np.sin(np.pi * distance), 100.)
        self.assertEqual(harp["b"], [2.] + [0.]*7)
        self.assertAlmostEqual(harp["Fb"], harp["Fp"])
        self.assertAlmostEqual(harp["Fb"], .2 * np.pi, places=3)
        t = np.array([0., .01, .04, .09, .10, .16])
        a = acceleration(np.column_stack([t**2, t + 2, 1 - t**2]), t)
        np.testing.assert_allclose(a[1:-1], np.tile([2., 0., -2.], (4, 1)), atol=1e-10)
        self.assertTrue(np.isnan(a[[0, -1]]).all())
        with self.assertRaises(ValueError):
            acceleration(np.zeros((6, 3)), t[::-1])
        x = np.full((129, 36, 32), np.nan)
        y = x.copy()
        x[4, 1:3, 2] = 4.
        y[4, 2:4, 2] = 7.
        clock = dict(source_frame=np.arange(129), quarter_tick=np.arange(129))
        result = compare_curl(dict(clock, curl_s=x), dict(clock, curl_s=y))
        self.assertEqual((result["common"], result["union"], result["rms_per_s"]), (1, 3, 3.))
        with self.assertRaises(ValueError):
            compare_curl(dict(clock, curl_s=x), dict(clock, curl_s=y, quarter_tick=np.arange(129)+1))

    @unittest.skipUnless(find_spec("scipy"), "projected particle distributions")
    def test_projected_water_distance(self):
        import numpy as np
        from Rendering.harness.film.particles import projected_distance

        reference = np.array([[1., 3.], [4., 7.], [6., 5.]])
        self.assertEqual(projected_distance(reference, reference[::-1]), 0.)
        shifted = np.repeat(reference + [3., -4.], 2, axis=0)
        self.assertAlmostEqual(projected_distance(shifted, reference), 5.)
        a, b = np.array([[0., 0.], [1., 0.]]), np.array([[0., 0.], [0., 0.], [1., 0.]])
        # On a line the unmatched probability is 1/6, moved one unit.
        self.assertAlmostEqual(projected_distance(a, b)**2, 1/6)
        self.assertAlmostEqual(projected_distance(a, b), projected_distance(b, a))
        for invalid in (np.empty((0, 2)), np.zeros((1, 3)), a * np.nan):
            with self.assertRaises(ValueError):
                projected_distance(invalid, a)

    @unittest.skipUnless(find_spec("scipy"), "W2 water station")
    def test_projected_water_keeps_sparse_counts(self):
        import numpy as np
        from tasks.daily_life.water_pour.projection import compare_points, summary

        camera = np.eye(3, 4)
        points = np.tile([0., 0., 1.], (20, 1))
        mask = np.ones(20, dtype=bool)
        result = compare_points(camera, points, points, mask, np.arange(20) != 0)
        self.assertEqual((result["recorded_count"], result["simulated_count"]), (20, 19))
        self.assertIsNone(result["station"])
        self.assertEqual(summary([result], "station"), {"samples": 0})
        self.assertEqual(summary([result], "all")["transport_px"]["maximum"], 0.)
        with self.assertRaises(ValueError):
            compare_points(camera, -points, points, mask, mask)

    @unittest.skipUnless(find_spec("numpy"), "rigid alignment")
    def test_display_registration_changes_pose_only(self):
        import numpy as np
        from Rendering.harness.film.registration import rigid_pose

        p = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [.2, .3, .1]])
        r = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        target = p @ r.T + [2., 3., -4.]
        fit, shift = rigid_pose(p, target)
        np.testing.assert_allclose(p @ fit.T + shift, target, atol=1e-12)
        for impossible in (target * 2., target * [1., 1., -1.]):
            fit, shift = rigid_pose(p, impossible)
            self.assertAlmostEqual(np.linalg.det(fit), 1.)
            np.testing.assert_allclose(fit @ fit.T, np.eye(3), atol=1e-12)
            self.assertFalse(np.allclose(p @ fit.T + shift, impossible))
        for invalid in (np.zeros_like(p), p * [1., 0., 0.], p * np.nan, p[:2]):
            with self.assertRaises(ValueError):
                rigid_pose(invalid, invalid)

    @unittest.skipUnless(find_spec("numpy"), "saved geometry")
    def test_sheet_samples_require_matching_clocks_and_topology(self):
        import numpy as np
        from tasks.daily_life.paper_plane.register import load_samples
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "sample.npz"
            frame, times, triangles = [0, 1], [0., .012], [[0, 1, 2]]
            points = np.arange(18.).reshape(2, 3, 3)
            np.savez(path, frame=frame, time_s=times, triangles=triangles, solver_m=points)
            np.testing.assert_array_equal(load_samples(path, frame, times, triangles, 3), points)
            for t, cells in ((times[::-1], triangles), (times, [[1, 2, 0]])):
                with self.assertRaises(ValueError):
                    load_samples(path, frame, t, cells, 3)

    @unittest.skipUnless(find_spec("numpy"), "paper mesh export")
    def test_portable_sheet_verifies_time_precision_geometry_and_full_path(self):
        import numpy as np
        from tasks.daily_life.paper_plane.flight import export_sheet, saved_clock, simulation_reader

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            triangles = np.array([[0, 1, 2]])
            for dt, steps in ((.005, 480), (.001, 2000)):
                states = np.arange((steps + 1) * 9, dtype=float).reshape(-1, 3, 3) / 1024
                p = root / f"{steps}.npz"
                export_sheet(p, states.__getitem__, triangles, dt, steps)
                self.assertEqual(saved_clock(p), (dt, steps))
                read = simulation_reader(p, states[0], triangles)
                np.testing.assert_array_equal([read(i) for i in range(steps + 1)], states)
                with self.assertRaisesRegex(ValueError, "topology"):
                    simulation_reader(p, states[0], triangles[:, ::-1])
                with self.assertRaisesRegex(ValueError, "different frames"):
                    simulation_reader(p, states[0] + 1, triangles)
                with np.load(p, allow_pickle=False) as data:
                    payload = dict(data)
                broken = root / "altered.npz"
                payload["sheet_m"][steps // 2, 1, 2] = np.nan
                np.savez(broken, **payload)
                with self.assertRaisesRegex(ValueError, "Invalid saved"):
                    simulation_reader(broken, states[0], triangles)
                payload["time_s"][steps - 1] += .0001
                np.savez(broken, **payload)
                with self.assertRaisesRegex(ValueError, "clock"):
                    saved_clock(broken)
                states[steps // 2, 0, 0] = 1 / 3
                with self.assertRaisesRegex(ValueError, "precision"):
                    export_sheet(root / "lossy.npz", states.__getitem__, triangles, dt, steps)
                self.assertFalse((root / "lossy.npz").exists())

    def test_air_stop_uses_both_residuals_and_the_impulse_bound(self):
        from String_World.harness.aero.verify import convergence, observe
        self.assertIsNone(convergence({"coupling": {"eps_a": 0, "eps_r": 0}}))
        monitor = convergence({"coupling": {"eps_a": 1e-6, "eps_r": .01}})
        row = dict(dv=.1, r_p=0., r_d=.002, mom_err=1e-8, mom_err_bound=1e-7, capped=1,
                   leak_sum_m3=0., poisson_resid_max=1e-6)
        limit, rejected = observe(monitor, row)
        self.assertAlmostEqual(limit, .001001)
        self.assertTrue(rejected)
        self.assertEqual(monitor["cap_disagreements"], 0)
        observe(monitor, dict(row, r_p=2*limit, r_d=0., capped=0, mom_err_bound=0))
        self.assertEqual(monitor["primal_exceeded"], 1)
        self.assertEqual(monitor["dual_exceeded"], 1)
        self.assertEqual(monitor["either_exceeded"], 2)
        self.assertEqual(monitor["momentum_bound_exceeded"], 1)
        self.assertEqual(monitor["cap_disagreements"], 1)
        self.assertAlmostEqual(monitor["peak_momentum_fraction"], .1)
        with self.assertRaises(ValueError):
            observe(monitor, dict(row, mom_err=-1))

    @unittest.skipUnless(find_spec("scipy"), "knife cross section")
    def test_knife_slice_distinguishes_inside_and_near(self):
        import numpy as np
        from tasks.daily_life.bread.inset import cross_section, proximity
        section = np.array([[0., 0.], [1., 1.], [1., 4.], [-1., 4.], [-1., 1.]])
        rails = np.stack([np.column_stack([np.full(5, v), section]) for v in [-1., 1.]])
        cut = cross_section(rails, np.zeros(3), np.array([1., 0., 0.]))
        np.testing.assert_allclose(cut[:, 1:], section)
        points = np.array([[0., 2.], [1., 1.], [1.49, 2.], [1.5, 3.]])
        for poly in (section, section[::-1]):
            np.testing.assert_array_equal(proximity(points, poly, .5), [True, True, True, False])
        missing = cross_section(rails, np.full(3, 4.), np.array([1., 0., 0.]))
        self.assertFalse(proximity(points, missing[:, 1:], 1.).any())

    def test_air_timings_preserve_caps_stalls_and_missing_rows(self):
        from String_World.harness.aero.verify import check
        with tempfile.TemporaryDirectory() as folder:
            work = Path(folder)
            cfg = {"simulation": {"dt": .005, "frames": 1, "save_bgeo": False},
                   "air": {"scene": {"dump_stride": 0}}}
            (work / "resolved_config.json").write_text(json.dumps(cfg))
            (work / "sheet.csv").write_text(
                "step,t,h,x_c,y_c,z_c,vx_c,vy_c,vz_c,speed_max,finite\n"
                "-1,0,0,0,0,0,0,0,0,0,1\n"
                "0,.002,.002,0,0,0,0,0,0,0,1\n"
                "1,.005,.003,0,0,0,0,0,0,0,1\n")
            columns = "step,t,h,sweeps,capped,flagged,r_p,r_d,mom_err,total_ms,shell_ms,air_ms\n"
            start = "0,0,.002,2,0,0,0,0,0,1,.3,.6\n"
            end = "1,.002,.003,8,1,0,0,.0009,0,60001,60000,.8\n"
            ledger = work / "ledger.csv"
            ledger.write_text(columns + start + end)
            result = check(work)
            self.assertAlmostEqual(result["step_time_s"], 60.002)
            self.assertEqual(result["phase_timings"]["shell_ms"]["max"], 60000)
            self.assertEqual(result["capped"], 1)
            self.assertEqual(result["flagged"], 0)
            self.assertEqual(result["convergence_events"][0]["t"], .002)
            for last in ("", end.replace("60000", "-1"), end.replace("60000", "nan")):
                ledger.write_text(columns + start + last)
                with self.assertRaises(ValueError):
                    check(work)

    @unittest.skipUnless(find_spec("numpy"), "housing and grip geometry")
    def test_dryer_housing_is_distinct_from_the_static_collider(self):
        import numpy as np
        from tasks.daily_life.paper_plane.dryer import SPEC, frame, housing
        from tasks.daily_life.paper_plane.flight import mesh
        from tasks.daily_life.paper_plane.grip import depth

        spec = json.loads(SPEC.read_text())
        v = housing()
        x, f = v["housing_vertices_m"], v["housing_triangles"]
        self.assertEqual((x.shape, f.shape), ((8171, 3), (15968, 3)))
        self.assertEqual(len(v["housing_parts"]), len(f))
        self.assertEqual(len(v["housing_zones"]), len(f))
        self.assertEqual(mesh("dryer_rig")[0].shape, (264, 3))
        self.assertTrue(np.all(np.diff(np.sort(f, axis=1), axis=1) > 0))
        origin, matrix = frame(spec)
        q = (x-origin) @ matrix
        mouth = q[np.isclose(q[:, 0], 0., atol=1e-12)]
        self.assertAlmostEqual(np.max(np.linalg.norm(mouth[:, 1:], axis=1)), .0221)
        p = np.array([spec["grip_m"]]) + np.array([[0., 0, 0], [.015, 0, 0], [.02, 0, 0]])
        np.testing.assert_allclose(depth(p, spec), [16., 1., 0.], atol=1e-10)

    @unittest.skipUnless(find_spec("numpy") and find_spec("scipy"), "clearance checks")
    def test_continuous_motion_limits_include_rotation_between_pose_keys(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from Rendering.harness.film.sampling import evaluate_poses, pose_curves
        from String_World.harness.measurements.rigid_clearance import motion_limits, clearance_grid
        from tasks.daily_life.bread.clearance import minimum_height

        poses = np.tile(np.eye(4), (3, 2, 1, 1))
        poses[:, 0, :3, :3] = Rotation.from_euler("y", [[0], [160], [225]], degrees=True).as_matrix()
        poses[:, 0, 2, 3] = .75
        poses[:, 1, 0, 3] = [0, .1, -.1]
        t = np.array([0., 1., 2.])
        curves = pose_curves(t, poses)
        with self.assertRaises(ValueError):
            motion_limits(curves, [0, 2], [1., .5])
        grid, closure = clearance_grid(curves, [1., .5], .1, 1.8, .06)
        self.assertLessEqual(closure, .06)
        self.assertIn(1., grid)
        substeps = np.linspace(grid[:-1], grid[1:], 7)
        x = evaluate_poses(curves, substeps.ravel())
        points = (x[:, 0, :3, 0] + x[:, 0, :3, 3]).reshape(7, -1, 3)
        actual = np.linalg.norm(points-points[:1], axis=2).max(axis=0)
        self.assertTrue((actual <= motion_limits(curves, grid, [1., .5])[:, 0]+1e-12).all())
        # All three recorded heights are positive, but the intervening arc crosses z=0.
        blade = np.array([[1., 0., 0.]])
        z = minimum_height(t, poses[:, 0], blade, (0., 2.), tolerance=1e-4)
        self.assertLessEqual(z["lower_mm"], -250.)
        self.assertGreaterEqual(z["measured_mm"], -250.000001)
        self.assertLessEqual(z["measured_mm"] - z["lower_mm"], .100001)

    @unittest.skipUnless(find_spec("numpy") and find_spec("scipy"), "numerical reconstruction")
    def test_snow_display_layers_and_modes_are_independent(self):
        import numpy as np
        from tasks.daily_life.snowball.display import counts

        self.assertEqual(counts(17, np.array([0, 1, 2, 3]), np.array([1, 1, 0, 1]),
                                np.array([0, 1, 1, 0])), [17, 2, 2, 3, 2])

    @unittest.skipUnless(find_spec("numpy"), "numerical reconstruction")
    def test_plane_interpolation_respects_saved_geometry(self):
        import numpy as np
        from tasks.daily_life.paper_plane.flight import at_shot_time

        points = np.arange(12, dtype=float).reshape(2, 2, 3)
        self.assertTrue(np.array_equal(at_shot_time(points.__getitem__, .005, .005), points[1]))
        self.assertTrue(np.allclose(at_shot_time(points.__getitem__, .00125, .005), points[0] + 1.5))
        self.assertTrue(np.allclose(at_shot_time(points.__getitem__, .00025, .001), points[0] + 1.5))
        with self.assertRaisesRegex(ValueError, "clock"):
            at_shot_time(points.__getitem__, -.001, .001)

    @unittest.skipUnless(find_spec("numpy"), "numerical reconstruction")
    def test_plane_control_uses_its_own_clock_and_never_extends_the_last_pose(self):
        import numpy as np
        from tasks.daily_life.paper_plane import flight

        spec = json.loads((ROOT / "tasks/daily_life/paper_plane/flight.json").read_text())
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            config = run / "resolved_config.json"
            for dt, n, expected in ((.001, 2000, 101), (.005, 480, 109)):
                sim = dict(dt=dt, frames=n, save_bgeo=True, save_every=1)
                config.write_text(json.dumps({"simulation": sim}))
                calls = []

                def sample(i):
                    calls.append(i)
                    return np.zeros((2963, 3))

                with (patch.object(flight, "simulation_reader", return_value=sample),
                      patch.object(flight, "compare_view", return_value={}) as view,
                      patch.object(flight.loads, "compare", return_value={})):
                    result = flight.compare(run, spec)
                self.assertEqual(calls, [round(i / (50 * dt)) for i in range(expected)])
                self.assertEqual(view.call_args.args[-1], dt)
                self.assertEqual(sum(g["keys"] for g in result["groups"].values()), expected)
                self.assertEqual(len(result["samples"]), expected)
                self.assertEqual(result["unavailable_key_times_s"], [i/50 for i in range(expected, 109)])
            sim["save_every"] = 2
            config.write_text(json.dumps({"simulation": sim}))
            with self.assertRaisesRegex(ValueError, "schedule"):
                flight.saved_clock(run)

    @unittest.skipUnless(find_spec("numpy"), "sheet forces")
    def test_free_fall_has_no_force_direction_but_still_has_speed(self):
        import numpy as np
        from tasks.daily_life.paper_plane import flight, loads

        vertices, triangles = flight.mesh()
        spec = json.loads((ROOT / "tasks/daily_life/paper_plane/flight.json").read_text())
        positions, rotations, _ = flight.keys(spec)
        meshes = [vertices + [t, 0, 3 - .5 * 9.81 * t**2] for t in np.arange(101) / 50]
        result = loads.compare(vertices, triangles, positions, rotations, meshes)
        self.assertEqual(result["undefined_normal_share_frames"], list(range(236, 393)))
        self.assertIsNone(result["computed_315"][1])
        self.assertIsNone(result["rms"]["normal_share_percent"])
        self.assertLess(result["computed_315"][2], 1.e-7)
        self.assertGreater(result["computed_315"][-1], 12.)
        self.assertEqual(len(result["computed_com_m"]), 101)
        json.dumps(result, allow_nan=False)

    def test_shell_clock_includes_stalls_flags_and_all_saved_meshes(self):
        from String_World.harness.aero.verify import check_shell

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for i in range(3):
                (root / f"surface_{i}.bgeo").write_bytes(b"test")
            sim = dict(frames=2, dt=.001, save_every=1, save_bgeo=True)
            cfg = root / "resolved_config.json"
            cfg.write_text(json.dumps({"simulation": sim}))
            stats = root / "stats.csv"
            columns = "frame,time_ms,energy,max_penetration,hit_cap,prescribed_hits,stall_adaptations,outer_continued\n"
            rows = "0,.9,.2,-.0001,0,0,2,0\n1,60000,.1,.0001,1,0,0,1\n"
            stats.write_text(columns + rows)
            result = check_shell(root)
            self.assertAlmostEqual(result["step_time_s"], 60.0009)
            self.assertEqual(result["over_step_budget"], 1)
            self.assertEqual(result["step_counts"]["stall_adaptations"], 1)
            self.assertEqual(result["step_counts"]["hit_cap"], 1)
            self.assertIsNone(result["peak_logged_penetration_m"])
            cfg.write_text(json.dumps({"simulation": sim, "logging": {"debug_check_penetration": True}}))
            self.assertEqual(check_shell(root)["peak_logged_penetration_m"], .0001)
            for invalid in (rows.splitlines()[0], rows.replace("1,60000", "0,60000"),
                            rows.replace("60000", "nan"), rows.replace(",2,0", ",-1,0")):
                stats.write_text(columns + invalid)
                with self.assertRaises(ValueError):
                    check_shell(root)
            stats.write_text(columns + rows)
            (root / "surface_2.bgeo").unlink()
            with self.assertRaisesRegex(ValueError, "surface"):
                check_shell(root)

    @unittest.skipUnless(find_spec("numpy"), "particle tracking requires numpy")
    def test_snow_carry_follows_the_picked_group_at_phase_ends(self):
        import numpy as np
        from tasks.daily_life.snowball.carry import MARKERS, track

        phases = np.repeat(np.asarray(MARKERS), 2)
        phases = np.pad(phases, (0, 1977 - len(phases)), mode="edge")
        selected = np.array([True, False, True])

        def positions(k):
            z = .1 if phases[k] in {"lift_p", "carry_p"} else 0.
            y = -.1 if phases[k] == "carry_p" else 0.
            return np.array([[0., y, z], [0., 5., 0.], [1., y, z]])

        summary = track(phases, selected, positions)
        self.assertEqual(summary["tracked"], 2)
        self.assertEqual(summary["transfer_mm"], [0., -100., 0.])
        self.assertEqual(summary["lift_mm"], 100.)
        self.assertEqual(summary["phases"]["end"]["frame"], 1976)
        with self.assertRaisesRegex(ValueError, "nonfinite"):
            track(phases, selected, lambda _: np.full((3, 3), np.nan))
        phases[phases == "lift_p"] = "hold_x2"
        with self.assertRaisesRegex(ValueError, "phase"):
            track(phases, selected, positions)

    @unittest.skipUnless(find_spec("fcl") and find_spec("numpy"), "optional mesh distances require python-fcl")
    def test_edge_face_intersection_and_crossed_edge_gap(self):
        import numpy as np
        from String_World.harness.measurements.mesh_clearance import component_gaps

        # The vertices all miss the opposite triangle. A vertex-only search
        # cannot detect either the crossing or the exact feature distance.
        a = np.array([[-1., -.1, 0], [1., -.1, 0], [-1., .1, 0]])
        b = np.array([[-.1, -1., 0], [-.1, 1., 0], [.1, -1., 0]])
        f = np.arange(6).reshape(2, 3)
        owners = np.repeat([1, 4], 3)
        far = component_gaps(np.vstack((a, b+[0, 0, .3])), f, owners, .2)
        self.assertEqual((far["tested_pairs"], far["below_clearance"], far["intersections"]), (1, 0, 0))
        self.assertAlmostEqual(far["min_gap"], .3)
        near = component_gaps(np.vstack((a, b+[0, 0, .1])), f, owners, .2)
        self.assertEqual((near["below_clearance"], near["intersections"]), (1, 0))
        self.assertAlmostEqual(near["min_gap"], .1)
        b[:, 2] = [-.1, .1, -.1]
        crossed = component_gaps(np.vstack((a, b)), f, owners, .2)
        self.assertEqual((crossed["intersections"], crossed["min_gap"]), (1, 0.))
        with self.assertRaises(ValueError):
            component_gaps(np.vstack((a, b)), f, np.zeros(6, dtype=int), .2)

    def test_physical_acceptance_does_not_discard_plane_measurements(self):
        work = ROOT.parent / "shot-read-test"
        for variant in ("coupled", "shell"):
            args = run.parse(["paper_plane", "--variant", variant])
            commands, outputs = run.plan(args, {"SW_PY": sys.executable}, work)
            self.assertIn("simulate", commands[-3])
            self.assertIn("--run", commands[-2])
            self.assertIn("verify", commands[-1])
            self.assertEqual("--shell-only" in commands[-1], variant == "shell")
            self.assertEqual("glide.json" in outputs, variant == "coupled")
            self.assertIn("timing.json", outputs)
            self.assertIn("flight_comparison.json", outputs)

    def test_all_six_cpu_readers_have_distinct_outputs_from_physics(self):
        work = ROOT.parent / "shot-read-test"
        for task in sorted(run.FILM):
            args = run.parse([task, "--variant", "trajectory", "--records-root", str(work / "archive")])
            args.replay_root = work / "replays"
            runtime = run.runtime(work, task, args.variant)
            self.assertEqual(runtime.profile, "numeric")
            self.assertIsNone(runtime.build)
            commands, outputs = run.plan(args, runtime.environment(work), work)
            self.assertIn("--records-root", commands[-1])
            self.assertTrue(any(p.endswith(".npz") for p in outputs))
            self.assertEqual(len(commands), 3 if task in {"water_pour", "bread", "shuffle"} else 1)
        self.assertEqual(run.parse(["bread", "--variant", "knife"]).variant, "trajectory")

    @unittest.skipUnless(find_spec("numpy"), "Numerical shot readers need NumPy")
    def test_harp_and_card_timing_and_numeric_fields(self):
        import numpy as np
        from tasks.daily_life.harp.motion import clock as harp_clock, recover
        from tasks.daily_life.shuffle.motion import clock, readouts, interpolate

        t = harp_clock()
        self.assertEqual((t["room_state"][0], t["room_state"][-1]), (36, 609))
        self.assertEqual(t["sound_state"][442-330], 375.67)
        self.assertEqual((np.diff(t["sound_state"]) < 0).sum(), 1)
        self.assertEqual(recover(None, True)[1]["panel_frames"], 208)
        _, time, state = clock()
        np.testing.assert_allclose(time[[0, 192, 288]], [.5, .85, 1.65])
        self.assertAlmostEqual(state[288], 81.4)
        values = json.loads((ROOT / "tasks/daily_life/shuffle/observations.json").read_text())["field"]
        expected = json.loads((ROOT / "tasks/daily_life/shuffle/shot.json").read_text())["panel_frames"]
        self.assertEqual(readouts(np.array(values)), expected)
        with self.assertRaises(ValueError):
            interpolate(np.asarray([-1.]), np.arange(2), np.ones((2, 3, 3)))

    @unittest.skipUnless(find_spec("numpy"), "Load estimate needs NumPy")
    def test_air_load_matches_all_157_displayed_values(self):
        from tasks.daily_life.paper_plane import flight, loads

        spec = json.loads((ROOT / "tasks/daily_life/paper_plane/flight.json").read_text())
        positions, rotations, _ = flight.keys(spec)
        values = loads.reference(*flight.mesh(), positions, rotations)
        self.assertEqual(values.shape, (157, 5))
        self.assertEqual(values[79, 0], 315)
        self.assertAlmostEqual(values[79, 2], 61.05, places=2)

    def test_each_clip_has_a_task_and_a_separate_physics_or_motion_path(self):
        names = set()
        total = 0
        readouts = 0
        for task in sorted(run.FILM):
            spec = json.loads((ROOT / "tasks/daily_life" / task / "shot.json").read_text())
            self.assertEqual(spec["task"], task)
            self.assertIn(spec["task_variant"], run.VARIANTS[task])
            self.assertNotEqual(spec["task_variant"], "film")
            report = check_clip.verify(spec, None, prepare=True)
            self.assertFalse(report["verified_reference"])
            self.assertEqual(report["solver_steps"], 0)
            self.assertFalse(report["rendered"])
            self.assertFalse(report["physically_reproduced"])
            total += spec["frames"]
            readouts += report["panel_frames"]
            names.add(report["clip"])
        self.assertEqual(names, check_clip.CLIPS)
        self.assertEqual(total, 2342)
        self.assertEqual(readouts, 894)

    def test_rejects_dropped_and_changed_panel_reading(self):
        spec = json.loads((ROOT / "tasks/daily_life/bread/shot.json").read_text())
        spec["panel_frames"][1][2] = "3.0 N"
        with self.assertRaisesRegex(ValueError, "panel"):
            check_clip.inspect(spec)
        spec["panel_frames"].pop()
        with self.assertRaisesRegex(ValueError, "panel"):
            check_clip.inspect(spec)

    def test_invalid_clock_anchor_or_source_is_rejected_before_decoding(self):
        spec = json.loads((ROOT / "tasks/daily_life/paper_plane/shot.json").read_text())
        for item in ({"fps": 60}, {"edition": 11}, {"field_frame": spec["frames"]},
                     {"records_sha256": ""}, {"frame_sha256": {}}, {"clip": "../air"}):
            with self.assertRaises(ValueError):
                check_clip.inspect({**spec, **item})
        with patch.object(check_clip, "urlopen", return_value=BytesIO(b"invalid")), patch.object(check_clip, "decode") as decoder:
            with self.assertRaisesRegex(ValueError, "bytes"):
                check_clip.verify(spec, None)
            decoder.assert_not_called()

    def test_new_samples_do_not_replace_native_frames(self):
        self.assertEqual(integration_step([0, 1602], 1), 401)
        self.assertEqual(integration_step([0, 1602], 4), 1602)
        self.assertEqual(integration_step([0, 1599], 2), 800)
        with self.assertRaises(ValueError):
            integration_step([0, 1599], 5)
        steps = [0]
        for i in range(2300):
            steps.append(steps[-1] + (1602 if i % 3 == 0 else 1599))
        extra = sample_steps(steps, 8521, 8865)
        self.assertEqual(len(extra), 259)
        self.assertFalse(set(extra) & set(steps))
        for step, (frame, q) in extra.items():
            target = steps[frame] + (steps[frame + 1] - steps[frame]) * q / 4
            self.assertLessEqual(abs(step - target), .5)
        rows = json.loads((ROOT / "tasks/daily_life/water_pour/observations.json").read_text())["samples"]
        self.assertEqual([r[0] for r in rows if r[0] % 4], [4 * k + q for k, q in extra.values()])
        self.assertEqual([r[0] // 4 for r in rows if not r[0] % 4], list(range(2090, 2217)))
        self.assertEqual(rows[197][:2], [8677, 79395])
        for clock in ([0, 2], [2, 1]):
            with self.assertRaises(ValueError):
                sample_steps(clock, 1, 3)

    def test_knife_selector_and_overlap(self):
        spec = json.loads((ROOT / "tasks/daily_life/bread/knife.json").read_text())
        self.assertEqual(len(spec["key_indices"]), 157)
        self.assertEqual(sorted(set(spec["key_indices"])), spec["key_indices"])
        self.assertEqual(sorted(spec["w2_link_for_native"]), list(range(72)))
        self.assertEqual(len(spec["field_map"]) + spec["field_start"], 361)
        self.assertEqual(spec["fade_frames"], 12)

    def test_reference_only_options_cannot_change_a_simulation(self):
        with redirect_stderr(StringIO()):
            for args in (["bread", "--variant", "tear", "--records-root", "."],
                         ["harp", "--film-root", "."], ["paper_plane", "--reuse-device"]):
                with self.assertRaises(SystemExit):
                    run.parse(args)


class ShotArchive(unittest.TestCase):
    def test_offline_scenes_are_checked_and_explicit_replays_take_priority(self):
        names = shot_archive.scenes(shot_archive.SCENES)
        self.assertEqual(len(names), 5)
        self.assertTrue(all(name.endswith(("scene.json", "scene.npz")) for name in names))
        with self.assertRaisesRegex(ValueError, "manifest"):
            shot_archive.check_scenes(lambda name: BytesIO(b"changed"), ["shuffle"])
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            (root / "scenes").mkdir()
            for task in ["water_pour", "bread", "shuffle"]:
                argv = [task, "--variant", "trajectory", "--records-root", str(root)]
                args = run.parse(argv)
                self.assertTrue(args.bundled_scenes)
                runtime = run.runtime(root, task, args.variant)
                commands, _ = run.plan(args, runtime.environment(root), root)
                self.assertEqual(len(commands), 2)
                self.assertIn("--check-scene", commands[0])
                self.assertEqual("--archive-positions" in commands[1], task == "bread")
                self.assertFalse(run.parse(argv + ["--replay-root", str(root / "full")]).bundled_scenes)

    def test_inventory_is_exclusively_numerical_inputs_and_audio(self):
        groups = list(shot_archive.groups())
        self.assertEqual({t for t, _, _ in groups}, run.FILM | {"trajectory"})
        names = [name for _, files, _ in groups for name in files]
        self.assertEqual(len(set(names)), len(names))
        self.assertEqual(len(names), 1142)
        for name in names:
            path = Path(name)
            self.assertIn(path.parts[0], {"world", "仿真记录"})
            self.assertNotIn("..", path.parts)
            self.assertIn(path.suffix, {".json", ".npz", ".npy", ".wav"})

    def test_roundtrip_rejects_incomplete_altered_and_unrelated_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp).resolve()
            name = "仿真记录/a.npy"
            entry = folder / name
            entry.parent.mkdir()
            entry.write_bytes(b"sample")
            (entry.parent / "unrelated.txt").write_text("private")
            expected = hashlib.sha256(name.encode() + b"\0" + hashlib.sha256(b"sample").digest()).hexdigest()
            target = folder / "bundle.zip"
            with patch.object(shot_archive, "groups", return_value=[("a", [name], expected)]):
                self.assertEqual(shot_archive.pack(folder, target), [name])
                shot_archive.unpack(target, folder / "copy")
                self.assertEqual((folder / "copy" / name).read_bytes(), entry.read_bytes())
                with self.assertRaises(FileExistsError):
                    shot_archive.unpack(target, folder / "copy")
                for names in [[], [name], [name, "../another"]]:
                    with ZipFile(target, "w") as archive:
                        for key in names:
                            archive.writestr(key, b"changed")
                    with self.assertRaises(ValueError):
                        shot_archive.unpack(target, folder / "bad")
                    self.assertFalse((folder / "bad").exists())


@unittest.skipUnless(find_spec("numpy") and find_spec("scipy"), "needs the numeric environment")
class Sampling(unittest.TestCase):
    def test_plane_contours_use_native_and_exported_time_steps(self):
        import numpy as np
        from tasks.check_views import plane_samples
        from tasks.daily_life.paper_plane.flight import export_sheet

        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            track = dict(frame=np.arange(3), time_s=np.array([0., .0025, .01]),
                         vertices_m=np.zeros((3, 3)), triangles=np.array([[0, 1, 2]]),
                         key_rotation=np.eye(3)[None], key_position_m=np.zeros((1, 3)))
            for steps, dt in ((480, .005), (2000, .001)):
                cfg = dict(dt=dt, frames=steps, save_every=1, save_bgeo=True)
                (base / "resolved_config.json").write_text(json.dumps(dict(simulation=cfg)))
                def sample(i):
                    return np.full((3, 3), float(i))
                with patch("tasks.daily_life.paper_plane.flight.native_reader", return_value=sample):
                    native = plane_samples(track, base)
                np.testing.assert_allclose(native[:, 0, 0], track["time_s"] / dt)
                sheet = base / f"sheet-{steps}.npz"
                export_sheet(sheet, sample, track["triangles"], dt, steps)
                np.testing.assert_array_equal(native, plane_samples(track, sheet))
                saved = base / "registration.npz"
                np.savez(saved, frame=track["frame"], time_s=track["time_s"],
                         triangles=track["triangles"], solver_m=native)
                np.testing.assert_array_equal(native, plane_samples(track, saved))
                with self.assertRaisesRegex(ValueError, "ends before"):
                    plane_samples(dict(track, time_s=np.array([0., 2.5])), sheet)

    def test_compact_water_window_preserves_bits_and_detects_altered_interior(self):
        import numpy as np
        from tasks.daily_life.water_pour.check_window import export_window, read_window

        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "window.npz"
            states = np.random.default_rng(8730).normal(size=(37, 9, 3)).astype("<f4")
            states[7, 6] = [0., -0., 1e-39]
            meta = {"wall_window": {"first_tick": 8730}}
            export_window(p, meta, states, states[0], states[-1])
            original, restored, first, last = read_window(p, 8730, states.shape)
            self.assertEqual(original, meta)
            self.assertEqual(restored.tobytes(), states.tobytes())
            np.testing.assert_array_equal(first, states[0])
            np.testing.assert_array_equal(last, states[-1])
            with self.assertRaisesRegex(ValueError, "size"):
                read_window(p, 8730, (36, 9, 3))
            with np.load(p, allow_pickle=False) as archive:
                modified = dict(archive)
            modified["planes"][0, 0, 10] ^= 1
            np.savez(p, **modified)
            with self.assertRaisesRegex(ValueError, "Changed particle"):
                read_window(p, 8730, states.shape)

    def test_display_marker_distinguishes_exterior_from_escape(self):
        import numpy as np
        from String_World.harness.measurements.cup import Cup
        from tasks.daily_life.water_pour.inset import marker_history

        marks = {90: [(30, "wall", -0.2), (30, "base", -3.)], 4: [(30, "base", -3.)]}
        local = np.array([[[.014, 0., .006], [.008, 0., .006]],
                          [[.014, 0., .002], [.008, 0., -.001]],
                          [[.0102, 0., -.003], [.008, 0., -.003]]])
        outside, escaped = marker_history(marks, [10, 20, 30], local, Cup(2, .01, .02, .002))
        self.assertEqual(outside["particle"], 90)
        self.assertEqual(len(outside["negative_readouts"]), 2)
        self.assertTrue(outside["negative_readouts"][0]["below_outer_base"])
        self.assertEqual(escaped["negative_readouts"][0]["height_mm"], -3.)
        for field in ("ever_inside", "touched_material", "exited_below_rim"):
            self.assertFalse(outside[field])
            self.assertTrue(escaped[field])

    def test_snow_drift_matches_ids_without_fitting_a_translation(self):
        import numpy as np
        from tasks.daily_life.snowball.carry import drift

        base = np.zeros((2, 3))
        def load(i):
            return base, np.array([[.003, .004, .0], [0., 0., 0.]])*i
        trial = drift(["hold", "lift"], np.array([True, False]), load, 2)
        self.assertEqual(trial["first"]["rms_mm"]["1"], 1)
        self.assertAlmostEqual(trial["rows"][1]["common_mm"], 5.)
        self.assertAlmostEqual(trial["rows"][1]["rms_mm"], 5./np.sqrt(2))
        self.assertEqual(trial["rows"][1]["common_centroid_offset_mm"], [-3., -4., 0.])
        with self.assertRaises(ValueError):
            drift(["hold"], np.zeros(2, bool), load, 2)

    def test_solver_substeps_can_disagree_with_local_chords(self):
        import numpy as np
        from String_World.harness.measurements.cup_path import CupPath
        from tasks.daily_life.water_pour.check_window import trace

        points = np.array([[[.009, 0, .009], [0, 0, .007]],
                           [[.011, 0, .012], [0, 0, -.001]],
                           [[.013, 0, .009], [0, 0, .007]]])
        result = trace(CupPath(2, .010, .01, .002), points, np.zeros((3, 3)),
                       np.tile(np.eye(3), (3, 1, 1)), 45, 80)
        measured = result["solver_samples"]
        self.assertEqual(result["hidden_particles"], 1)
        self.assertEqual(measured["predicted_and_measured"], 0)
        self.assertEqual(measured["predicted_only"], 1)
        self.assertEqual(measured["measured_only"], 1)
        self.assertEqual(measured["peak_step"], 81)
        self.assertEqual(measured["peak_particle"], 1)
        self.assertAlmostEqual(measured["peak_mm"], 1.)

    def test_intermediate_cup_overlaps_and_clear_endpoints(self):
        import numpy as np
        from String_World.harness.measurements.cup_path import CupPath, intersects

        a = np.array([[.009, 0, .005], [.005, 0, .005], [-.007, 0, .005],
                      [.013, 0, .02], [.0, 0, .01], [-.013, 0, .003]])
        b = np.array([[.013, 0, .005], [.005, 0, -.003], [.007, 0, .005],
                      [-.013, 0, .02], [.0, 0, .016], [.013, 0, .003]])
        c = CupPath(len(a), .010, .01, .002)
        c.observe(0, a)
        c.observe(1, b)
        result = c.report()
        self.assertEqual(result["samples_in_material"], 0)
        self.assertEqual(result["hidden_particles"], 3)
        self.assertEqual(result["by_depth_mm"]["0.5"]["between_only"], 3)
        self.assertEqual(result["by_depth_mm"]["1.0"]["over"], 0)
        peak = result["peaks"]["between_only"]
        self.assertLessEqual(peak["lower_mm"], 1.)
        self.assertGreaterEqual(peak["upper_mm"], 1.)
        self.assertLess(peak["upper_mm"]-peak["lower_mm"], 1e-6)
        expected = [True, True, False, False, False, True]
        for u, v in ((a, b), (b, a)):
            self.assertEqual(intersects(u, v, .01, .01, .002, 0.).tolist(), expected)
        with self.assertRaises(ValueError):
            c.observe(1, b)

    def test_open_cup_chords_agree_with_dense_samples_away_from_the_boundary(self):
        import numpy as np
        from String_World.harness.measurements.cup_path import intersects

        rng = np.random.default_rng(573)
        a, b = rng.uniform(-.015, .015, (2, 192, 3))
        b[:4] = a[:4]
        # Each depth function is 1-Lipschitz along the segment. An interior
        # maximum cannot exceed the best sample by more than half a step.
        step = 1/2048
        values = a[:, None, :] + np.linspace(0, 1, 2049)[None, :, None]*(b-a)[:, None, :]
        z = values[:, :, 2]
        r = np.linalg.norm(values[:, :, :2], axis=2)
        depth = np.minimum.reduce([.012-r, z+.002, .01-z, np.maximum(r-.01, -z)]).max(axis=1)
        bound = depth + .5*step*np.linalg.norm(b-a, axis=1)
        for d in (0., .00001, .0001, .0005, .00099):
            found = intersects(a, b, .01, .01, .002, d)
            self.assertTrue(np.all(found[depth > d]))
            self.assertFalse(np.any(found[bound < d]))

    def test_blade_sides_and_interpolated_crossing(self):
        import numpy as np
        from Rendering.harness.film.sampling import Samples, pose_curves
        from tasks.daily_life.bread.contact import Blade, examine, inspect_crossings

        section = np.array([[0., .01, 0.], [0., .005, -.001], [0., 0., -.001],
                            [0., 0., .001], [0., .005, .001]])
        sections = np.tile(section, (26, 1, 1))
        sections[:, :, 0] = np.arange(26)[:, None]*.005
        blade = Blade(sections)
        pts = np.array([[.014, .002, .0005], [.023, .0075, -.00025],
                        [.036, .008, -.0009], [.031, .011, .001], [.132, .002, .0005]])
        depth, sides = blade.probe(pts, np.eye(4))
        np.testing.assert_allclose(depth, [.0005, .00025, 0., 0., 0.], atol=1e-10)
        np.testing.assert_array_equal(sides, [1, -1, -1, 0, 0])
        poses = np.tile(np.eye(4), (2, 1, 1))
        poses[:, 2, 3] = [.002, -.002]
        path = Samples([0., 1.], np.array([[[.021, .004, 0.]]]*2))
        loose = np.array([False])
        trial = examine(blade, loose, path.t, poses, path.at)
        inspect_crossings(trial, blade, path, pose_curves(path.t, poses), loose)
        self.assertEqual(trial["max_inside"], 0)
        self.assertEqual(trial["opposite_outside"], 1)
        event, = trial["interpolated_crossings"]
        self.assertAlmostEqual(event["crossing_time_s"], .5)
        self.assertAlmostEqual(event["midplane_depth_mm"], 1.)
        with self.assertRaises(ValueError):
            blade.probe(pts*np.nan, np.eye(4))

    def test_crust_exposure_and_layer_selection(self):
        import numpy as np
        from tasks.daily_life.bread.knife import clocks
        from tasks.daily_life.bread.material import layer_index, ramp, smooth

        np.testing.assert_allclose(smooth(0, .6, np.array([-np.inf, 0., .3, .6, np.inf])),
                                   [0., 0., .5, 1., 1.])
        np.testing.assert_allclose(ramp(np.array([0., .08*2.25, .4, .9])),
                                   [[.015, .02, .22], [.05, .62, .55], [.8, .06, .03], [.8, .06, .03]])
        f, layers, t = clocks(json.loads((ROOT/"tasks/daily_life/bread/knife.json").read_text()))
        self.assertNotEqual(t[layer_index(252, True, f, layers)], t[layer_index(252, False, f, layers)])
        with self.assertRaises(ValueError):
            layer_index(289, False, f, layers)

    def test_harp_insert_keeps_the_published_clock_and_note_boundaries(self):
        import numpy as np
        from tasks.daily_life.harp.check_insert import rises, timing

        pulse = np.zeros((20, 2))
        pulse[[2, 4, 13], 1] = 3.
        self.assertEqual(rises(pulse, 2.5, 1.5), [(2, 1, 3.), (13, 1, 3.)])
        original = np.random.default_rng(9).random((231, 2, 2))
        report = timing(original[5:227], original)
        self.assertEqual(report["transitions"], 206)
        self.assertEqual(report["best_at_zero"], 206)
        self.assertEqual(report["median_luma_delta_mae"][4], 0.)
        self.assertEqual(timing(original[6:228], original)["best_at_zero"], 0)

    def test_exterior_ignores_internal_edges_and_covered_faces(self):
        import numpy as np
        from Rendering.harness.film.contours import Outline, line_samples

        # A square with a flipped second face plus a small internal triangle.
        points = np.array([[60., 60], [90, 60], [90, 90], [60, 90], [65, 68], [78, 71], [70, 82]])
        mesh = Outline([[0, 1, 2], [0, 3, 2], [4, 5, 6]])
        samples = mesh.sample(points, np.ones(7))
        self.assertEqual(samples.shape, (40, 6))
        self.assertTrue(np.all(np.max(abs(samples[:, :2] - 75), axis=1) == 15))
        np.testing.assert_allclose(np.linalg.norm(samples[:, 2:4], axis=1), 1.)
        self.assertEqual(len(mesh.sample(points - 90., np.ones(7))), 0)
        line = line_samples(points[:2], np.array([[0, 1]]), np.array([1., 3.]), spacing=40.)
        self.assertAlmostEqual(line[0, 4], 1.5)
        self.assertAlmostEqual(line[0, 5], 30.)
        self.assertAlmostEqual(samples[:, 5].sum(), 120.)
        with self.assertRaises(ValueError):
            Outline([[-1, 0, 1]])

    def test_projected_length_reduces_bias_from_short_segments(self):
        import numpy as np
        from Rendering.harness.film.contours import support, summary

        x = np.zeros((120, 120))
        x[:, 50:] = 255
        probes = np.array([[50., 60., 1., 0., 1., .1], [83., 60., 1., 0., 1., .9]])
        hits, weights = support(x, probes, lengths=True)
        row = summary({"case": hits}, {"case": weights})["contours"]["case"]
        self.assertAlmostEqual(row["fraction"], .5)
        self.assertAlmostEqual(row["length_fraction"], .1)

    def test_knife_occlusion_requires_foreground_and_close_projection(self):
        import numpy as np
        from tasks.check_views import blocked

        c = np.array([[100., 0, 100, 0], [0., 100, 100, 0], [0., 0., 1, 0]])
        probes = np.array([[99.5, 99.5, 0., 1., 2.], [109.5, 99.5, 0., 1., 2.]])
        cloud = np.array([[0., 0., 1.], [.3, 0., 3.]])
        np.testing.assert_array_equal(blocked(probes, cloud, c), [True, False])

    def test_reference_projection_rejects_dryer_shift(self):
        import numpy as np
        from tasks.daily_life.paper_plane.flight import check_projection

        c = np.array([[100., 0, 100, 0], [0., 100, 100, 0], [0., 0., 1, 0]])
        points = np.array([[0., -.1, 1.], [0., .1, 1.]])
        annotation = dict(nozzle=[100., 100.], centroid=[100., 100.], plane_box=[100, 90, 100, 110])
        record = dict(frames=[dict(px=annotation)], constants=dict(jet=dict(nozzle_centre_m=[0, 0, 1])))
        args = (record, points, [np.zeros(3)], [np.eye(3)], [c])
        self.assertLess(check_projection(*args)["max_box_edge_px"], 1e-8)
        annotation["nozzle"][1] += 5
        with self.assertRaises(ValueError):
            check_projection(*args)

    def test_liquid_camera_reuses_the_estimate_for_equal_source_times(self):
        import numpy as np
        from Rendering.harness.film.camera import project
        from tasks.daily_life.water_pour.trajectory import clock, fitted_camera

        frame, layer, source = clock()
        result = fitted_camera(source)
        projection = result["camera_projection"]
        self.assertEqual(projection.shape, (347, 3, 4))
        np.testing.assert_array_equal(projection[90:210], projection[222:342])
        self.assertEqual(np.count_nonzero(frame == 212), 2)
        self.assertEqual(np.count_nonzero(layer == 1), 125)
        for i in [0, 124, 222, 346]:
            eye, direction = result["camera_eye_m"][i], result["camera_forward"][i]
            np.testing.assert_allclose(project(projection[i], eye + direction), [640., 360.], atol=1e-9)
            with self.assertRaisesRegex(ValueError, "behind-camera"):
                project(projection[i], eye - direction)
        with self.assertRaisesRegex(ValueError, "clocks"):
            fitted_camera(source[:-1])

    def test_air_projection_uses_both_edit_clocks(self):
        import numpy as np
        from tasks.daily_life.paper_plane.flight import display_clock, keys

        position, rotation, _ = keys(json.loads((ROOT / "tasks/daily_life/paper_plane/flight.json").read_text()))
        _, _, frames, times, _, _, _, projection = display_clock(position, rotation)
        self.assertEqual(projection.shape, (393, 3, 4))
        self.assertAlmostEqual(times[frames == 315][0], 1.285)
        self.assertLess(times[234], times[233])
        self.assertTrue(np.isfinite(projection).all())

    def test_studio_projection_and_close_cut(self):
        import numpy as np
        from Rendering.harness.film.camera import camera, matrices, sample_keys

        for task, n in {"snowball": 341, "shuffle": 360, "harp": 345}.items():
            motion = camera(ROOT / "tasks/daily_life" / task / "camera.json", n)
            p = motion["camera_projection"]
            self.assertEqual(p.shape, (n, 3, 4))
            eye = np.column_stack([motion["camera_eye_m"], np.ones(n)])
            np.testing.assert_allclose(np.einsum("ijk,ik->ij", p, eye), 0, atol=1e-10)
            if task == "shuffle":
                self.assertEqual(motion["camera_lens_mm"][192], 62)
                self.assertLess(motion["camera_lens_mm"][191], 53)
        key = dict(t=0, eye=[0, -1, 0], target=[0, 0, 0], focus_at=[0, 0, 0], shift=[10, 20],
                   lens=36, fstop=5.6)
        path = sample_keys([key, dict(key, t=1, lens=72)], [-1, .5, 2])
        np.testing.assert_allclose(path["lens"], [36, 54, 72])
        np.testing.assert_allclose(matrices(path)[0] @ [.1, 0, .1, 1], [778, 252, 1])
        with self.assertRaises(ValueError):
            sample_keys([key, key], [0])

    def test_volume_fraction_keeps_particle_order_and_repeated_cells(self):
        import numpy as np
        from scipy.ndimage import gaussian_filter
        from Rendering.harness.film.particles import volume_fraction
        from tasks.daily_life.water_pour.visibility import select

        inside, fraction = volume_fraction([[16.1, 16, 16], [0, 2, 2], [16.3, 16, 16]],
                                           [[0]*3, [32]*3], 1, .25, 1)
        grid = np.zeros((32, 32, 32))
        grid[16, 16, 16] = .5
        v = gaussian_filter(grid, 1)[16, 16, 16]
        np.testing.assert_array_equal(inside, [True, False, True])
        np.testing.assert_allclose(fraction, [v, 0, v], atol=1e-8)
        box, shown, core = select(np.array([[0, .2, .1], [0, .2, .8]], dtype="f4"))
        self.assertEqual([box.sum(), shown.sum(), core.sum()], [1, 0, 0])

    def test_capture_times_survive_roundoff_at_half_steps(self):
        import numpy as np
        from tasks.daily_life.cell_culture.pour.containment import instants

        source = np.array([0., 1602 / 48000 - 2e-9, 3201 / 48000])
        at = instants(source, range(9))
        self.assertEqual(np.rint(at * 48000).astype(int).tolist(),
                         [0, 401, 801, 1202, 1602, 2002, 2402, 2801, 3201])
        with self.assertRaises(ValueError):
            instants(source + 1e-6, [0])

    def test_container_overlap_is_distinct_from_escape(self):
        import numpy as np
        from String_World.harness.measurements.cup import Cup

        cup = Cup(4, .010, .020, .002)
        cup.observe(0, np.array([[0, 0, .01]] * 3 + [[.0103, 0, .01]]))
        cup.observe(1, np.array([[0, 0, .021], [.0101, 0, .01], [0, 0, -.0002], [0, 0, .01]]))
        cup.observe(2, np.array([[.013, 0, .01], [.013, 0, .01], [0, 0, -.003], [0, 0, .011]]))
        result = cup.report()
        self.assertEqual(result["initial"], {"in_cavity": 3, "in_material": 1})
        self.assertEqual(result["exits_below_rim"], 2)
        self.assertEqual(result["above_rim_after_entry"], 1)
        self.assertEqual(result["samples_in_material"], 3)
        self.assertAlmostEqual(result["worst"]["overlap_mm"], .3)
        self.assertAlmostEqual(result["worst_after_first_save"]["overlap_mm"], .2)
        self.assertEqual(result["worst_after_first_save"]["part"], "floor")
        self.assertEqual(result["first_exit"]["particle"], 1)
        for tick, positions in [(2, np.zeros((4, 3))), (3, np.zeros((3, 3))), (3, np.full((4, 3), np.inf))]:
            with self.assertRaises(ValueError):
                cup.observe(tick, positions)

    def test_piecewise_cubic_matches_reference_across_chunks(self):
        import numpy as np
        from scipy.interpolate import PchipInterpolator
        from Rendering.harness.film.sampling import Samples

        keys = [0., .05, .11, .45]
        field = np.random.default_rng(5).normal(size=(4, 520, 3)).astype("f4")
        curve = Samples(keys, field)
        direct = PchipInterpolator(keys, field)
        for t in [0., .015, .05, .08, .19, .45]:
            np.testing.assert_allclose(curve.at(t), direct(t), atol=1e-6)
        for t in [-.01, .46, np.nan]:
            with self.assertRaises(ValueError):
                curve.at(t)
        for invalid in [[0., 0., .11, .45], [0., 1.], [0., .01, np.nan, 1.]]:
            with self.assertRaises(ValueError):
                Samples(invalid, field)

    def test_rigid_motion_across_a_quaternion_sign_change(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from Rendering.harness.film.sampling import sample_poses

        poses = np.broadcast_to(np.eye(4), (2, 2, 4, 4)).copy()
        poses[:, 0, :3, :3] = Rotation.from_euler("z", [[269], [271]], degrees=True).as_matrix()
        poses[1, :, 0, 3] = [1., -1.]
        result = sample_poses([0, 1], poses, [1, .5, 0, .5])
        np.testing.assert_allclose(result[[2, 0]], poses, atol=1e-13)
        np.testing.assert_allclose(result[1, 0, :3, 0], [0, -1, 0], atol=1e-13)
        np.testing.assert_allclose(result[1, :, 0, 3], [.5, -.5])
        np.testing.assert_array_equal(result[1], result[3])
        for t in ([], [0], [1, 0], [0, np.inf]):
            with self.assertRaises(ValueError):
                sample_poses(t, poses, [.5])
        poses[0, 1, 1, 1] = -1
        with self.assertRaises(ValueError):
            sample_poses([0, 1], poses, [.5])

    def test_bread_core_and_depth_use_local_geometry(self):
        import numpy as np
        from Rendering.harness.film.sampling import fit_rotation
        from tasks.daily_life.bread.playback import depth

        points = np.array([[0., 0., .02], [.005, 0., .03], [.007, 0., .06]])
        z90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        np.testing.assert_allclose(fit_rotation(points, points @ z90.T + 1), z90, atol=1e-12)
        with self.assertRaises(ValueError):
            fit_rotation(points, np.zeros_like(points))
        self.assertAlmostEqual(depth(points, np.array([[0., 0., .021]])), 9.)
        self.assertEqual(depth(points, np.array([[.1, .2, .021]])), 0.)


if __name__ == "__main__":
    unittest.main()
