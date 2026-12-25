import unittest
import numpy as np
import mujoco
from String_World.harness.adapters.mujoco_observer import capture_after_euler_step, capture_after_step, integration_state, isolated_body_response
from String_World.harness.measurements.loads import contact_distribution

CONTACT_XML = '''<mujoco><option timestep="0.001" integrator="Euler"><flag energy="enable"/></option>
<worldbody><geom name="floor" type="plane" size="1 1 .1" condim="6"/>
<body name="box" pos="0 0 .049"><freejoint/><geom name="object" type="box" size=".05 .05 .05" mass="1" condim="6"/></body>
</worldbody></mujoco>'''

FLEX_XML = '''<mujoco><option timestep=".001"/><worldbody>
<flexcomp name="chain" type="grid" count="5 1 1" spacing=".05 .05 .05" pos="0 0 .2" mass=".01" dim="1" radius=".002">
<edge stiffness="100" damping=".01"/><pin id="0"/></flexcomp>
</worldbody></mujoco>'''


class NativeTests(unittest.TestCase):
    def test_implicit_observer_parity_timing_and_spatial_moments(self):
        roles = {"geom:0": {"entity": "floor"}, "geom:1": {"entity": "box"}}
        for integrator in ("implicit", "implicitfast"):
            with self.subTest(integrator=integrator):
                m = mujoco.MjModel.from_xml_string(CONTACT_XML.replace('integrator="Euler"',
                                                                        'integrator="' + integrator + '"'))
                a, b = mujoco.MjData(m), mujoco.MjData(m)
                for _ in range(350):
                    start, velocity = float(b.time), b.qvel.copy()
                    mujoco.mj_step(m, a)
                    mujoco.mj_step(m, b)
                    packet = capture_after_step(m, b, step_started_at_s=start,
                                                model_identity="implicit_box", roles=roles,
                                                velocity_before_step=velocity)
                    np.testing.assert_array_equal(integration_state(m, a), integration_state(m, b))
                loads = contact_distribution(packet, "box")
                np.testing.assert_allclose(loads["resultant_force_query_N"], [0, 0, 9.81], atol=1e-5)
                # Four symmetric corner loads: first moments cancel in x/y;
                # the two in-plane second moments are weight * halfwidth**2.
                np.testing.assert_allclose(np.asarray(loads["first_spatial_force_moment_query_Nm"])[:2],
                                           0, atol=1e-10)
                m2 = np.asarray(loads["second_spatial_force_moment_query_Nm2"])
                np.testing.assert_allclose([m2[0, 0, 2], m2[1, 1, 2]], [9.81*.05**2]*2, atol=1e-7)
                self.assertEqual(packet["integrator"], integrator)
                self.assertAlmostEqual(packet["force_time_s"], start)
                self.assertAlmostEqual(packet["state_time_s"] - packet["force_time_s"], .001)
                self.assertEqual(loads["pressure"]["status"], "unavailable")
                with self.assertRaises(ValueError):
                    capture_after_euler_step(m, b, step_started_at_s=start,
                                             model_identity="implicit_box", roles=roles)

    def test_general_observer_rejects_rk4_and_wrong_step_time(self):
        m = mujoco.MjModel.from_xml_string(CONTACT_XML.replace('integrator="Euler"', 'integrator="RK4"'))
        d = mujoco.MjData(m)
        mujoco.mj_step(m, d)
        with self.assertRaises(ValueError):
            capture_after_step(m, d, step_started_at_s=0, model_identity="rk4", roles={})
        m = mujoco.MjModel.from_xml_string(CONTACT_XML.replace('integrator="Euler"', 'integrator="implicitfast"'))
        d = mujoco.MjData(m)
        mujoco.mj_step(m, d)
        with self.assertRaises(ValueError):
            capture_after_step(m, d, step_started_at_s=.0005, model_identity="bad_clock", roles={})

    def test_native_flex_strain_and_observer_parity(self):
        m = mujoco.MjModel.from_xml_string(FLEX_XML)
        a, b = mujoco.MjData(m), mujoco.MjData(m)
        for _ in range(50):
            start, velocity = float(b.time), b.qvel.copy()
            mujoco.mj_step(m, a)
            mujoco.mj_step(m, b)
            snapshot = capture_after_euler_step(m, b, step_started_at_s=start, model_identity="chain_fixture",
                                               roles={"flex:0": {"entity": "chain"}}, velocity_before_step=velocity)
            np.testing.assert_array_equal(integration_state(m, a), integration_state(m, b))
        state = snapshot["flex_edge_state"][0]
        self.assertEqual(len(state["engineering_edge_strain"]), m.nflexedge)
        self.assertGreater(max(abs(x) for x in state["engineering_edge_strain"]), 1e-5)
        lengths, reference = np.array(state["current_length_m"]), np.array(state["reference_length_m"])
        np.testing.assert_allclose(state["engineering_edge_strain"], lengths/reference-1)
        self.assertEqual(state["young_modulus"]["status"], "unavailable")
        self.assertEqual(state["stress"]["status"], "unavailable")

    def test_observer_exact_integration_parity_and_force_balance(self):
        model = mujoco.MjModel.from_xml_string(CONTACT_XML)
        baseline, observed = mujoco.MjData(model), mujoco.MjData(model)
        roles = {"geom:0": {"entity": "floor"}, "geom:1": {"entity": "box", "material_region": "box"}}
        snapshot = None
        for _ in range(350):
            start, velocity = float(observed.time), observed.qvel.copy()
            mujoco.mj_step(model, baseline)
            mujoco.mj_step(model, observed)
            snapshot = capture_after_euler_step(model, observed, step_started_at_s=start,
                                               model_identity="unit_box", roles=roles, velocity_before_step=velocity)
            np.testing.assert_array_equal(integration_state(model, baseline), integration_state(model, observed))
        result = contact_distribution(snapshot, "box")
        self.assertEqual(result["contact_count"], 4)
        np.testing.assert_allclose(result["resultant_force_query_N"], [0, 0, 9.81], atol=1e-5)
        opposite = contact_distribution(snapshot, "floor")
        np.testing.assert_allclose(opposite["resultant_force_query_N"], [0, 0, -9.81], atol=1e-5)
        self.assertEqual(snapshot["energy"]["status"], "native_model_prediction")
        self.assertAlmostEqual(snapshot["state_time_s"] - snapshot["force_time_s"], .001)
        self.assertEqual(result["pressure"]["status"], "unavailable")

    def test_native_observer_rejects_unsupported_timing(self):
        m = mujoco.MjModel.from_xml_string(CONTACT_XML)
        d = mujoco.MjData(m)
        with self.assertRaises(ValueError):
            capture_after_euler_step(m, d, step_started_at_s=0, model_identity="m", roles={})
        m.opt.integrator = mujoco.mjtIntegrator.mjINT_RK4
        mujoco.mj_step(m, d)
        with self.assertRaises(ValueError):
            capture_after_euler_step(m, d, step_started_at_s=0, model_identity="m", roles={})

    def test_native_observer_rejects_nonfinite_cache(self):
        m = mujoco.MjModel.from_xml_string(CONTACT_XML)
        d = mujoco.MjData(m)
        mujoco.mj_step(m, d)
        d.qfrc_actuator[0] = float("nan")
        with self.assertRaisesRegex(ValueError, "Nonfinite native snapshot"):
            capture_after_euler_step(m, d, step_started_at_s=0, model_identity="m", roles={})

    def test_isolated_free_mass_response_matches_semiimplicit_euler(self):
        m = mujoco.MjModel.from_xml_string('''<mujoco><option timestep=".01" gravity="0 0 0" integrator="Euler"/>
<worldbody><body><freejoint/><geom size=".1" mass="2"/></body></worldbody></mujoco>''')
        d = mujoco.MjData(m)
        before = integration_state(m, d).copy()
        result = isolated_body_response(m, d, body_id=1, point_local_m=[0, 0, 0],
                                        generalized_force_direction=[1, 0, 0, 0, 0, 0],
                                        epsilon=.1, steps=10, model_identity="free_mass_2kg")
        expected = .01**2 * 10 * 11 / (2 * 2)
        np.testing.assert_allclose(result["central_difference_fine"], [expected, 0, 0], atol=1e-12)
        self.assertTrue(result["usable_local_estimate"])
        np.testing.assert_array_equal(before, integration_state(m, d))

    def test_contact_coupled_response_and_live_state_unchanged(self):
        m = mujoco.MjModel.from_xml_string(CONTACT_XML)
        d = mujoco.MjData(m)
        for _ in range(350):
            mujoco.mj_step(m, d)
        before = integration_state(m, d).copy()
        result = isolated_body_response(m, d, body_id=1, point_local_m=[0, 0, 0],
                                        generalized_force_direction=[0, 0, 1, 0, 0, 0],
                                        epsilon=.01, steps=10, model_identity="supported_box")
        free_response = .001**2 * 10 * 11 / 2
        self.assertGreater(result["central_difference_fine"][2], 0)
        self.assertLess(result["central_difference_fine"][2], free_response)
        self.assertTrue(result["usable_local_estimate"])
        np.testing.assert_array_equal(before, integration_state(m, d))

    def test_callback_and_mixed_units_rejected(self):
        m = mujoco.MjModel.from_xml_string(CONTACT_XML)
        d = mujoco.MjData(m)
        args = dict(body_id=1, point_local_m=[0, 0, 0], generalized_force_direction=[0, 0, 0, 1, 0, 0],
                    epsilon=.1, steps=1, model_identity="fixture")
        with self.assertRaises(ValueError):
            isolated_body_response(m, d, **args)
        args["generalized_force_direction"] = [1, 0, 0, 0, 0, 0]
        mujoco.set_mjcb_control(lambda model, data: None)
        try:
            with self.assertRaises(ValueError):
                isolated_body_response(m, d, **args)
        finally:
            mujoco.set_mjcb_control(None)


if __name__ == "__main__":
    unittest.main()
