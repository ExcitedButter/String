import inspect
import unittest
from unittest.mock import patch
from harness.queries import QUERIES, resolve_query


class QueryInterfaceTests(unittest.TestCase):
    def test_actual_cli_signatures_never_assert_data_or_execution(self):
        for name, function in QUERIES.items():
            with self.subTest(name=name):
                answer = resolve_query(name)
                self.assertEqual(answer["status"], "interface_available")
                self.assertEqual(answer["interface"], "cli_query")
                self.assertEqual(answer["target"], name)
                arguments = inspect.signature(function).parameters.values()
                self.assertEqual(answer["required_arguments"], [p.name for p in arguments
                                  if p.default is inspect.Parameter.empty])
                self.assertEqual(answer["input_status"], "unknown")
                self.assertFalse(answer["executable"])

    def test_registry_callable_and_explicit_subfield_resolution(self):
        self.assertEqual(resolve_query("constitutive_reference")["target"], "neo_hookean")
        pressure = resolve_query("area_pressure", backend="mujoco")
        self.assertEqual(pressure["target"], "contact_distribution")
        self.assertEqual(pressure["result_field"], "pressure")
        self.assertIn("no native MuJoCo area provider", pressure["limits"][0])
        self.assertFalse(pressure["executable"])
        thickness = resolve_query("represented_thickness")
        self.assertEqual(thickness["target"], "thickness_compression")
        self.assertIn("fixed-radius", thickness["limits"][0])
        self.assertEqual(thickness["input_status"], "unknown")

    def test_missing_diagnostics_and_hooks_are_unavailable(self):
        for name in ("material_mapping", "material_tracking", "multiview_reprojection",
                     "reprojection", "boundary_review", "parameter_response", "fit_metrics",
                     "event_residuals", "numerical_sensitivity", "constitutive_internal_telemetry"):
            with self.subTest(name=name):
                answer = resolve_query(name)
                self.assertEqual(answer["status"], "unavailable")
                self.assertIsNone(answer["interface"])
                self.assertIsNone(answer["target"])
                self.assertFalse(answer["executable"])

    def test_native_backend_and_dependency_are_checked_without_model_execution(self):
        with patch("harness.queries.find_spec", return_value=object()):
            observer = resolve_query("native_mujoco_observer")
            self.assertEqual(observer["status"], "unverified")
            self.assertEqual(observer["interface"], "python_api")
            self.assertEqual(observer["target"], "String_World.harness.adapters.mujoco_observer.capture_after_step")
            self.assertIn("step_started_at_s", observer["required_arguments"])
            self.assertIn("RK4 rejected", observer["limits"][0])
            current = resolve_query("native_mujoco_observer", backend="mujoco")
            self.assertEqual(current["status"], "interface_available")
            self.assertEqual(current["input_status"], "unknown")
            self.assertFalse(current["executable"])
            response = resolve_query("native_dynamic_response", backend="mujoco")
            self.assertIn("body_id", response["required_arguments"])
            self.assertIn("No custom callbacks/plugins", response["limits"][0])
            self.assertEqual(resolve_query("native_mujoco_observer", backend="al_contact")["status"], "unavailable")
        with patch("harness.queries.find_spec", return_value=None):
            self.assertEqual(resolve_query("native_mujoco_observer", backend="mujoco")["status"], "unavailable")

    def test_registry_mismatch_and_module_do_not_fabricate_a_dispatch(self):
        wrong = [{"id": "represented_thickness", "implementation": "harness.missing.callable",
                  "limits": "fixture"}]
        self.assertEqual(resolve_query("represented_thickness", capabilities=wrong)["status"], "unavailable")
        wrong[0].update(id="native_mujoco_observer")
        self.assertEqual(resolve_query("native_mujoco_observer", backend="mujoco", capabilities=wrong)["status"], "unavailable")
        for name in ("material_kinematics", "exact_mesh_sections"):
            self.assertEqual(resolve_query(name)["status"], "unavailable")

    def test_reuses_supplied_registry_without_cache_or_extra_reads(self):
        with patch("harness.queries.read_json", side_effect=AssertionError("Unexpected registry read")):
            answer = resolve_query("pad_coordinates", capabilities=[])
            self.assertEqual(answer["required_arguments"], ["points_world_m", "pad_origin_world_m", "world_from_pad"])
            self.assertEqual(resolve_query("capabilities", capabilities=[])["interface"], "cli_registry")


if __name__ == "__main__":
    unittest.main()
