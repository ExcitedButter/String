import unittest
import numpy as np
from String_World.harness.measurements.loads import contact_distribution
from String_World.harness.measurements.material import (deformation_state, tetrahedron_states, neo_hookean,
                                    rod_geometry, thickness_compression)
from String_World.harness.measurements.geometry import mesh_section, pad_coordinates
from String_World.harness.measurements.energy import energy_balance
from String_World.harness.measurements.response import directional_response
from harness.compare import compare_prefix


def contact(position, force, material="r0", couple=(0, 0, 0)):
    return {"side_a": {"entity": "hand", "material_region": "pad"},
            "side_b": {"entity": "rope", "material_region": material},
            "position_world_m": list(position), "force_on_b_world_N": list(force),
            "couple_on_b_world_Nm": list(couple), "normal_load_N": float(np.linalg.norm(force))}


def packet(rows):
    return {"contacts": rows, "coverage": "all_contacts", "identity": "analytic_fixture",
            "entities": ["hand", "rope", "floor"], "material_regions": {"rope": ["r0", "r1"]},
            "force_time_s": 1.0, "contact_geometry_time_s": 1.0}


class LoadTests(unittest.TestCase):
    def test_symmetric_loads_reveal_distribution_beyond_wrench(self):
        concentrated = contact_distribution(packet([contact([0, 0, 0], [0, 0, 10])]), "rope")
        spread = contact_distribution(packet([contact([-1, 0, 0], [0, 0, 5]),
                                               contact([1, 0, 0], [0, 0, 5])]), "rope")
        self.assertEqual(concentrated["resultant_force_query_N"], spread["resultant_force_query_N"])
        self.assertEqual(concentrated["total_torque_query_Nm"], spread["total_torque_query_Nm"])
        self.assertEqual(spread["second_spatial_force_moment_query_Nm2"][0][0][2], 10)
        self.assertEqual(spread["normal_load_distribution"]["covariance_query_m2"][0][0], 1)
        self.assertEqual(spread["pressure"]["status"], "unavailable")

    def test_force_couple_and_first_moment(self):
        result = contact_distribution(packet([contact([1, 0, 0], [0, 2, 0], couple=[0, 0, 3])]), "rope")
        self.assertEqual(result["first_spatial_force_moment_query_Nm"][0][1], 2)
        self.assertEqual(result["force_moment_torque_query_Nm"], [0, 0, 2])
        self.assertEqual(result["total_torque_query_Nm"], [0, 0, 5])

    def test_origin_translation_and_rotation_covariance(self):
        rows = [contact([1, 2, 3], [2, -3, 5]), contact([-2, 1, 0], [4, 2, -1])]
        base = contact_distribution(packet(rows), "rope")
        delta = np.array([0.3, 0.5, 0.7])
        shifted = contact_distribution(packet(rows), "rope", origin_world_m=delta)
        F = np.array(base["resultant_force_query_N"])
        A = np.array(base["first_spatial_force_moment_query_Nm"])
        B = np.array(base["second_spatial_force_moment_query_Nm2"])
        np.testing.assert_allclose(shifted["first_spatial_force_moment_query_Nm"], A-np.outer(delta, F))
        expected = B - np.einsum("i,jk->ijk", delta, A) - np.einsum("j,ik->ijk", delta, A) + np.einsum("i,j,k->ijk", delta, delta, F)
        np.testing.assert_allclose(shifted["second_spatial_force_moment_query_Nm2"], expected)
        Q = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        local = contact_distribution(packet(rows), "rope", world_from_query=Q)
        np.testing.assert_allclose(local["first_spatial_force_moment_query_Nm"], Q.T @ A @ Q)
        np.testing.assert_allclose(local["second_spatial_force_moment_query_Nm2"],
                                   np.einsum("ia,jb,kc,ijk->abc", Q, Q, Q, B))

    def test_equal_opposite_and_region_boundary(self):
        row = contact([1, 0, 0], [0, 2, 0])
        a = contact_distribution(packet([row]), "rope")
        b = contact_distribution(packet([row]), "hand")
        np.testing.assert_array_equal(np.array(a["resultant_force_query_N"]), -np.array(b["resultant_force_query_N"]))
        row["side_a"] = {"entity": "rope", "material_region": "r1"}
        self.assertEqual(contact_distribution(packet([row]), "rope")["contact_count"], 0)
        self.assertEqual(contact_distribution(packet([row]), "rope", ["r0"])["contact_count"], 1)

    def test_missing_is_not_empty_or_zero(self):
        empty = contact_distribution(packet([]), "rope")
        self.assertEqual(empty["resultant_force_query_N"], [0, 0, 0])
        self.assertIsNone(empty["normal_load_distribution"]["center_world_m"])
        missing = packet([])
        del missing["contacts"]
        self.assertEqual(contact_distribution(missing, "rope")["status"], "unavailable")
        row = contact([0, 0, 0], [0, 0, 1])
        del row["couple_on_b_world_Nm"]
        self.assertEqual(contact_distribution(packet([row]), "rope")["status"], "unavailable")

    def test_quadrature_pressure_and_bad_time(self):
        row = contact([0, 0, 0], [0, 0, 2])
        row.update(area_m2=0.01, area_source="analytic_surface_quadrature",
                   area_semantics="nonoverlapping_current_surface_quadrature")
        result = contact_distribution(packet([row]), "rope")
        self.assertEqual(result["pressure"]["cell_mean_pressure_Pa"], [200])
        wrong = packet([row])
        wrong["contact_geometry_time_s"] = 2
        self.assertEqual(contact_distribution(wrong, "rope")["status"], "unavailable")

    def test_unknown_entity_or_material_is_not_zero_load(self):
        self.assertEqual(contact_distribution(packet([]), "misspelled_rope")["status"], "unavailable")
        self.assertEqual(contact_distribution(packet([]), "rope", ["unmapped_region"])["status"], "unavailable")
        self.assertEqual(contact_distribution(packet([]), "rope", ["r0"])["resultant_force_query_N"], [0, 0, 0])
        absent_catalog = packet([])
        del absent_catalog["entities"]
        self.assertEqual(contact_distribution(absent_catalog, "rope")["status"], "unavailable")


class MaterialTests(unittest.TestCase):
    def test_rigid_motion_has_zero_strain(self):
        Q = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        state = deformation_state(Q)
        np.testing.assert_array_equal(state["green_lagrange_strain"], np.zeros((3, 3)))
        self.assertEqual(state["stress"]["status"], "unavailable")
        self.assertEqual(state["volume_ratio_J"], 1)

    def test_affine_tetrahedron_and_inversion(self):
        X = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1.]])
        F = np.array([[1.1, .2, 0], [0, .9, 0], [0, 0, 1.05]])
        result = tetrahedron_states(X, X @ F.T + [2, -1, 3], [[0, 1, 2, 3]], ["tet0"])
        np.testing.assert_allclose(result["elements"][0]["F"], F, atol=1e-15)
        self.assertAlmostEqual(result["elements"][0]["reference_volume_m3"], 1/6)
        with self.assertRaises(ValueError):
            deformation_state(np.diag([-1, 1, 1]))

    def test_constitutive_tangent_and_energy_derivative(self):
        F = np.array([[1.1, .12, .02], [0, .94, .06], [.01, 0, 1.04]])
        actual = neo_hookean(F, 15000, .31)
        tangent = np.array(actual["tangent_dP_dF_Pa"])
        P = np.array(actual["first_piola_Pa"])
        step = 1e-6
        for k in range(3):
            for L in range(3):
                perturb = np.zeros((3, 3)); perturb[k, L] = step
                plus, minus = neo_hookean(F+perturb, 15000, .31), neo_hookean(F-perturb, 15000, .31)
                fd = (np.array(plus["first_piola_Pa"])-np.array(minus["first_piola_Pa"]))/(2*step)
                np.testing.assert_allclose(tangent[:, :, k, L], fd, rtol=1e-7, atol=5e-6)
                energy_derivative = (plus["energy_density_reference_J_per_m3"]-minus["energy_density_reference_J_per_m3"])/(2*step)
                self.assertAlmostEqual(P[k, L], energy_derivative, delta=2e-6)

    def test_constitutive_objectivity(self):
        F = np.diag([1.2, .9, 1.05])
        Q = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        a, b = neo_hookean(F, 1000, .3), neo_hookean(Q @ F, 1000, .3)
        self.assertAlmostEqual(a["energy_density_reference_J_per_m3"], b["energy_density_reference_J_per_m3"])
        np.testing.assert_allclose(b["stress"]["tensor"], Q @ np.array(a["stress"]["tensor"]) @ Q.T)

    def test_thickness_and_rod_do_not_fabricate_force(self):
        self.assertEqual(thickness_compression(.01, .008, "fixed_radius", "r")["status"], "unavailable")
        result = thickness_compression(.01, .008, "explicit_thickness_dof", "r")
        self.assertAlmostEqual(result["engineering_compression"], .2)
        rod = rod_geometry([[0, 0, 0], [1.1, 0, 0], [2.2, 0, 0]], [1, 1], ["e0", "e1"])
        np.testing.assert_allclose(rod["edge_stretch"], [1.1, 1.1])
        self.assertEqual(rod["tension"]["status"], "unavailable")

class GeometryAndResponseTests(unittest.TestCase):
    def test_section_true_triangle_intersection(self):
        result = mesh_section([[-1, 0, -1], [1, 0, 1], [0, 2, 1]], [[0, 1, 2]], [0, 0, 0], [0, 0, 1], ["f0"])
        points = np.array(result["segments"][0]["endpoints_world_m"])
        self.assertEqual(len(result["segments"]), 1)
        np.testing.assert_allclose(points, [[0, 0, 0], [-.5, 1, 0]])
        self.assertEqual(result["segments"][0]["material_face_id"], "f0")

    def test_section_coplanar_and_degenerate_are_explicit(self):
        result = mesh_section([[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 1, 2], [0, 0, 1]], [0, 0, 0], [0, 0, 1])
        self.assertEqual(result["coplanar_faces"], [0])
        self.assertEqual(result["degenerate_faces"], [1])
        self.assertEqual(result["segments"], [])

    def test_pad_localization_and_margin(self):
        result = pad_coordinates([[.002, 0, 0], [.02, 0, 0]], [0, 0, 0], np.eye(3), [[-.01, .01], [-.01, .01]])
        np.testing.assert_allclose(result["projected_rectangle_edge_margin_m"], [.008, -.01])

    def test_energy_boundary_and_double_count(self):
        arguments = dict(time_s=[0, 1, 2], stored_energy_J={"mechanical": [0, 2, 4]},
                         external_power_W={"boundary_work": [3, 3, 3]}, internal_dissipation_W={"internal_friction": [1, 1, 1]},
                         boundary="whole_rope", completeness="declared_complete",
                         definitions={"mechanical": "kinetic+stored", "boundary_work": "hand work", "internal_friction": "self friction"})
        self.assertEqual(energy_balance(**arguments)["unexplained_balance_J"], 0)
        arguments["internal_dissipation_W"] = {"boundary_work": [1, 1, 1]}
        with self.assertRaises(ValueError):
            energy_balance(**arguments)

    def test_response_scale_and_branch_change(self):
        identity = {"checkpoint": "fixture"}
        def replay(delta):
            return {"output": [2 * delta], "checkpoint_identity": identity, "contact_signature": [[1, 2]]}
        good = directional_response(replay, .01, "N", "m", identity)
        self.assertTrue(good["usable_local_estimate"])
        self.assertAlmostEqual(good["central_difference_fine"][0], 2)
        def branch(delta):
            return {"output": [2 * delta], "checkpoint_identity": identity,
                    "contact_signature": [[1, 2]] if delta >= 0 else []}
        bad = directional_response(branch, .01, "N", "m", identity)
        self.assertFalse(bad["usable_local_estimate"])
        self.assertTrue(bad["contact_signature_changed"])

    def test_prefix_rejects_model_change_truncation_and_missing_material(self):
        base = {"identity": {"model": "A", "controller": "C"}, "time_s": [0, 1, 2],
                "fields": {"qpos": [[0], [1], [2]], "material_position": [[0, 0, 0], [0, 1, 0], [0, 2, 0]]}}
        fields = {"qpos": {"unit": "rad", "atol": 0}, "material_position": {"unit": "m", "atol": 0}}
        self.assertEqual(compare_prefix(base, base, 1, fields)["status"], "PASS")
        candidate = {**base, "identity": {"model": "B", "controller": "C"}}
        self.assertEqual(compare_prefix(base, candidate, 1, fields)["status"], "FAIL")
        candidate = {**base, "time_s": [0], "fields": {"qpos": [[0]]}}
        self.assertEqual(compare_prefix(base, candidate, 1, fields)["status"], "FAIL")


if __name__ == "__main__":
    unittest.main()
