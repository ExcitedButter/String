"""Synthetic control-flow regressions; these do not validate any real-object model."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from harness.io import atomic_json, file_record, digest, read_json
from harness.physics_gate import authorize, check_current, record_physics_usage, verify_usage
from harness.mano import EXECUTION, record_mano_usage
from harness.runner import run_experiment
from harness.workspace import Workspace


class GateFixture:
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="h4d_fit_gate_")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.ws = Workspace(self.root / "research")
        self.ws.init({"objective": "synthetic gate fixture", "object_id": "fixture",
                      "mode": "physics_fit", "deliverable_claims": [], "pipeline": {
                          "profile": "human_object_transfer", "fit_datasets": ["fit_clip"],
                          "target": {"dataset": "target_clip", "window_s": [2, 4]},
                          "hand_count": 2, "robot_setup_kind": "synthetic_station"}})
        self.params = self.root / "parameters.json"
        atomic_json(self.params, {"mass_kg": 1, "stiffness": 2, "friction": 0.5})
        self.model = self.root / "model.py"
        self.model.write_text("# synthetic model identity\n")
        self.mesh = self.root / "rest_mesh.json"
        atomic_json(self.mesh, {"nodes": [[i * 0.01, 0, 0] for i in range(68)],
                               "elements": [[i, i + 1] for i in range(67)]})
        self.discretization = self.root / "discretization.json"
        atomic_json(self.discretization, {"representation": "cable", "node_count": 68,
            "element_count": 67, "mesh_path": str(self.mesh),
            "collision_representation": "capsules", "numerics": {
                "timestep_s": 0.001, "integrator": "implicitfast", "solver": "Newton"}})
        self.evidence = self.root / "evidence.json"
        self.worker = self.root / "worker.py"
        self.worker.write_text(
            "import os\nfrom pathlib import Path\n"
            "from harness.io import atomic_json\n"
            "from harness.physics_gate import load_frozen_parameters, load_frozen_discretization, record_physics_usage\n"
            "p=load_frozen_parameters()\n"
            "m=load_frozen_discretization()\n"
            "record_physics_usage(p, 'initial', m)\n"
            "record_physics_usage(p, 'final', m)\n"
            "if 'H4D_MANO_LOCK' in os.environ:\n"
            " from harness.io import read_json\n"
            " from harness.mano import record_mano_usage\n"
            " from mano_fixture import write_result\n"
            " ml=read_json(os.environ['H4D_MANO_LOCK'])\n"
            " limits=read_json(ml['definition']['actuation_limits']['path'])\n"
            " record_mano_usage(ml['execution'], limits, 'initial')\n"
            " record_mano_usage(ml['execution'], limits, 'final')\n"
            " write_result(Path(os.environ['H4D_RUN_DIR']), ml, write_usage=False)\n"
            "atomic_json(Path(os.environ['H4D_RUN_DIR'])/'result.json', {'ok': True})\n")
        self.base = Path(__file__).resolve().parents[2]
        self.old_path = os.environ.get("PYTHONPATH")
        os.environ["PYTHONPATH"] = os.pathsep.join(
            [str(self.base), str(self.base / "harness/tests")] + ([self.old_path] if self.old_path else []))
        self.addCleanup(self.restore_env)
        self.install_receipts()

    def restore_env(self):
        if self.old_path is None:
            os.environ.pop("PYTHONPATH", None)
        else:
            os.environ["PYTHONPATH"] = self.old_path

    def policy(self):
        return self.ws.fit_policy({"task_revision": self.ws.read()["revision"],
            "rationale": "Synthetic test threshold, not a task recommendation",
            "metrics": {"shape_error": {"maximum": 0.01, "unit": "m",
                                         "rationale": "synthetic fixture"}}})

    def candidate(self, error=0.005, boundary=True):
        policy = self.ws.read().get("physics_policy") or self.policy()
        atomic_json(self.evidence, {"candidate_id": "fit1", "policy_sha256": policy["sha256"],
            "prerequisites": self.spec("physics_fit")["prerequisites"],
            "parameters_sha256": file_record(self.params)["sha256"],
            "discretization_sha256": file_record(self.discretization)["sha256"],
            "mesh_sha256": file_record(self.mesh)["sha256"],
            "metrics": {"shape_error": error}, "coverage": ["synthetic event"],
            "limitations": ["not a real material fit"], "checks": {
                "finite_stable_dynamics": True, "valid_geometry": True, "valid_boundary": boundary}})
        self.ws.register_candidate({"id": "fit1", "mode": "physics_fit",
            "prerequisites": self.spec("physics_fit")["prerequisites"], "source_datasets": ["fit_clip"],
            "question": "synthetic regression", "task_revision": self.ws.read()["revision"],
            "identity": {k: "synthetic" for k in ("model", "inputs", "code", "config")},
            "artifacts": [{"path": str(p)} for p in [self.params, self.evidence, self.model,
                                                        self.mesh, self.discretization]]})
        return {"version": "physics1", "task_revision": self.ws.read()["revision"],
                "candidate_id": "fit1", "parameters_path": str(self.params),
                "discretization_path": str(self.discretization),
                "evidence_path": str(self.evidence), "model_files": [{"path": str(self.model)}]}

    def ready(self):
        return self.ws.freeze_physics(self.candidate())

    def spec(self, phase="manipulation"):
        from harness.transfer_gate import required_receipts
        from harness.mano import EXECUTION
        required = required_receipts(self.ws.read()['task']['pipeline'], phase)
        hashes = {name: file_record(self.ws.root / 'prerequisites' / (name + '.json'))['sha256']
                  for name in required if (self.ws.root / 'prerequisites' / (name + '.json')).exists()}
        return {**EXECUTION, "mano_plan": self.mano_lock["plan"],
                "question": "synthetic launch", "phase": phase, "prerequisites": hashes,
                "source_datasets": ["fit_clip"], "validation_scope": "object_fit",
                "robot_setup_digest": "a" * 64, "hand_model": "MANO", "execution_mode": "native_contact",
                "object_state_overwrite": False, "robot_model_absent": True,
                "workspace": str(self.ws.root), "task_revision": self.ws.read()["revision"],
                "physics_version": "physics1", "identity": {"kind": "synthetic"},
                "discretization_digest": digest(read_json(self.discretization)),
                "argv": [sys.executable, "-B", str(self.worker)], "cwd": str(self.root),
                "files": [{"path": str(self.worker)}], "wall_timeout_s": 10,
                "expected_outputs": [{"path": "result.json", "format": "json",
                                      "required_values": {"ok": True}}]}

    def install_receipts(self):
        from harness.transfer_gate import CHECKS, FIT_OBSERVATION_CHECKS
        from harness.mano import EXECUTION
        from mano_fixture import make_plan, write_result
        state = self.ws.read()
        policy = state['task']['pipeline']
        target = policy.get('target', {'dataset': 'fit_clip', 'window_s': [0, 1]})
        records = {}
        evidence = file_record(self.model, 'synthetic_evidence')
        reference = self.root / 'reference_4d.json'
        relations = self.root / 'relations_4d.json'
        atomic_json(reference, {'fixture': True, 'motion': 'reconstructed hand and object'})
        atomic_json(relations, {'fixture': True, 'relations': ['grasp', 'lift', 'release']})
        for name, checks in CHECKS.items():
            if policy['profile'] == 'physical_identification' and name in {'mano_replay', 'robot_setup'}:
                continue
            receipt = {'kind': name, 'status': 'PASS', 'task_revision': state['revision'],
                       'pipeline_digest': digest(policy), 'assessment': 'Synthetic receipt, not scientific evidence',
                       'checks': dict.fromkeys(checks, True),
                       'evidence': [file_record(reference), file_record(relations), evidence],
                       'datasets': policy['fit_datasets'] + [target['dataset']],
                       'dataset': target['dataset'], 'window_s': target['window_s'],
                       'hand_model': 'MANO', 'hand_count': policy.get('hand_count', 2),
                       'execution_mode': 'native_contact', 'object_state_overwrite': False,
                       'robot_model_absent': True, 'physics_version': 'physics1',
                       'discretization_digest': digest(read_json(self.discretization)),
                       'setup_kind': policy.get('robot_setup_kind', 'synthetic_station'), 'robot_setup_digest': 'a' * 64}
            for dep in ('calibration', 'target_4d'):
                if dep in records:
                    receipt[dep + '_sha256'] = records[dep]['sha256']
            if name == 'target_4d':
                from temporal_fixture import make_review
                receipt['temporal_review'] = make_review(self.root, receipt, file_record(reference), evidence)
                receipt['fit_observations'] = [{'dataset': dataset, 'window_s': [0, 1], 'status': 'PASS',
                    'calibration_sha256': records['calibration']['sha256'], 'assessment': 'Synthetic boundary observations',
                    'checks': dict.fromkeys(FIT_OBSERVATION_CHECKS, True), 'evidence': [evidence]}
                    for dataset in policy['fit_datasets']]
            if name == 'mano_replay':
                fake_state = dict(state, frozen_physics={'version': 'physics1',
                    'discretization_digest': digest(read_json(self.discretization))})
                self.mano_lock = make_plan(self.root, fake_state, records['target_4d'])
                result = write_result(self.root / 'synthetic_mano_validation', self.mano_lock)
                receipt.update(EXECUTION)
                receipt.update(mano_plan=self.mano_lock['plan'], mano_result=result)
                receipt['evidence'].append(result)
            path = self.ws.root / 'prerequisites' / (name + '.json')
            atomic_json(path, receipt)
            records[name] = file_record(path)


class PhysicsGateTests(GateFixture, unittest.TestCase):
    def test_no_fit_no_launch(self):
        with self.assertRaisesRegex(ValueError, "FIT_ACCEPTABLE"):
            run_experiment(self.spec(), self.root / "blocked")
        self.assertFalse((self.root / "blocked").exists())

    def test_accepted_robot_candidate_cannot_bypass_transfer_prerequisites(self):
        self.ready()
        (self.ws.root / "prerequisites/calibration.json").unlink()
        self.ws.register_candidate({"id": "robot1", "mode": "interaction_transfer",
            "question": "No adoption bypass", "task_revision": self.ws.read()["revision"],
            "identity": {k: "fixture" for k in ("model", "inputs", "code", "config")},
            "physics_version": "physics1", "discretization_digest": digest(read_json(self.discretization)),
            "artifacts": [{"path": str(self.worker)}]})
        with self.assertRaisesRegex(FileNotFoundError, "calibration.json"):
            self.ws.adopt("robot1", "accepted")

    def test_mano_phase_requires_observation_receipts_before_launch(self):
        self.ready()
        (self.ws.root / "prerequisites/calibration.json").unlink()
        with self.assertRaisesRegex(FileNotFoundError, "calibration.json"):
            run_experiment(self.spec("mano_replay"), self.root / "mano_blocked")
        self.assertFalse((self.root / "mano_blocked").exists())

    def test_missing_phase_rejected(self):
        spec = self.spec(); spec.pop("phase")
        with self.assertRaisesRegex(ValueError, "phase"):
            authorize(spec)

    def test_fit_requires_policy(self):
        with self.assertRaisesRegex(ValueError, "criteria"):
            authorize(self.spec("physics_fit"))
        self.policy()
        authorize(self.spec("physics_fit"))

    def test_policy_cannot_be_relaxed_in_place(self):
        self.policy()
        with self.assertRaisesRegex(ValueError, "already registered"):
            self.policy()

    def test_high_error_cannot_freeze(self):
        spec = self.candidate(error=0.02)
        with self.assertRaisesRegex(ValueError, "not acceptable"):
            self.ws.freeze_physics(spec)
        self.assertIsNone(self.ws.read().get("frozen_physics"))

    def test_invalid_boundary_cannot_hide_behind_low_loss(self):
        spec = self.candidate(error=0, boundary=False)
        with self.assertRaisesRegex(ValueError, "boundary"):
            self.ws.freeze_physics(spec)

    def test_acceptable_imperfect_fit_can_run(self):
        frozen = self.ready()
        self.assertEqual(frozen["status"], "FIT_ACCEPTABLE")
        for n in (1, 2):
            spec = self.spec(); spec["identity"]["control_revision"] = n
            result = run_experiment(spec, self.root / str(n))
            self.assertEqual(result["status"], "completed", result["errors"])
            self.assertEqual(result["physics_gate"]["frozen_physics"]["version"], "physics1")

    def test_second_version_cannot_replace_active(self):
        self.ready()
        with self.assertRaisesRegex(ValueError, "One frozen"):
            self.ws.freeze_physics({"version": "physics2"})
        with self.assertRaisesRegex(ValueError, "unique active"):
            authorize(dict(self.spec(), physics_version="physics2"))

    def test_parameter_and_builder_drift_rejected(self):
        self.ready()
        original = self.params.read_bytes()
        atomic_json(self.params, {"mass_kg": 1, "stiffness": 200, "friction": 0.5})
        with self.assertRaisesRegex(ValueError, "changed"):
            authorize(self.spec())
        self.params.write_bytes(original)
        self.model.write_text("# changed physics construction\n")
        with self.assertRaisesRegex(ValueError, "changed"):
            authorize(self.spec())

    def test_frozen_fit_cannot_be_tuned(self):
        self.ready()
        with self.assertRaisesRegex(ValueError, "reopen"):
            authorize(self.spec("physics_fit"))

    def test_missing_worker_attestation_rejected(self):
        self.ready()
        self.worker.write_text("import os,json\nfrom pathlib import Path\n"
            "(Path(os.environ['H4D_RUN_DIR'])/'result.json').write_text(json.dumps({'ok':True}))\n")
        result = run_experiment(self.spec(), self.root / "no_attestation")
        self.assertEqual(result["status"], "invalid_output_or_identity")

    def test_effective_override_rejected(self):
        self.ready()
        self.worker.write_text(self.worker.read_text().replace(
            "record_physics_usage(p, 'final', m)", "p['friction']=9\nrecord_physics_usage(p, 'final', m)"))
        result = run_experiment(self.spec(), self.root / "override")
        self.assertEqual(result["status"], "failed")
        self.assertIn("differ from frozen", (self.root / "override/stderr.log").read_text())

    def test_same_parameters_different_node_count_rejected(self):
        self.ready()
        self.worker.write_text(self.worker.read_text().replace(
            "record_physics_usage(p, 'initial', m)",
            "m['node_count']=98\nm['element_count']=97\nrecord_physics_usage(p, 'initial', m)"))
        result = run_experiment(self.spec(), self.root / "mesh_override")
        self.assertEqual(result["status"], "failed")
        self.assertIn("discretization differs", (self.root / "mesh_override/stderr.log").read_text())

    def test_same_node_count_changed_topology_asset_rejected(self):
        self.ready()
        mesh = read_json(self.mesh)
        mesh["elements"][0] = [0, 2]
        atomic_json(self.mesh, mesh)
        with self.assertRaisesRegex(ValueError, "changed"):
            authorize(self.spec())

    def test_same_node_count_changed_rest_positions_rejected(self):
        self.ready()
        mesh = read_json(self.mesh)
        mesh["nodes"][1][1] = 0.003
        atomic_json(self.mesh, mesh)
        with self.assertRaisesRegex(ValueError, "changed"):
            authorize(self.spec())

    def test_runtime_numerics_change_rejected(self):
        self.ready()
        self.worker.write_text(self.worker.read_text().replace(
            "record_physics_usage(p, 'final', m)",
            "m['numerics']['timestep_s']=0.0005\nrecord_physics_usage(p, 'final', m)"))
        result = run_experiment(self.spec(), self.root / "numerics_override")
        self.assertEqual(result["status"], "failed")

    def test_run_cannot_omit_or_replace_discretization_binding(self):
        self.ready()
        for value in (None, "different_mesh"):
            spec = self.spec()
            spec["discretization_digest"] = value
            with self.assertRaisesRegex(ValueError, "discretization"):
                authorize(spec)

    def test_runtime_must_declare_mesh_as_well_as_parameters(self):
        self.ready()
        self.worker.write_text(self.worker.read_text().replace(
            "record_physics_usage(p, 'initial', m)", "record_physics_usage(p, 'initial')"))
        result = run_experiment(self.spec(), self.root / "missing_mesh")
        self.assertEqual(result["status"], "failed")

    def test_compiled_mujoco_node_count_change_is_rejected(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest("MuJoCo compilation check runs in the isolated MuJoCo environment")
        self.ready()
        self.worker.write_text(self.worker.read_text().replace(
            "record_physics_usage(p, 'initial', m)",
            "import mujoco\n"
            "xml='<mujoco><worldbody>'+''.join('<body name=\"node_%d\"/>' % i for i in range(98))+'</worldbody></mujoco>'\n"
            "compiled=mujoco.MjModel.from_xml_string(xml)\n"
            "m['node_count']=compiled.nbody-1\n"
            "record_physics_usage(p, 'initial', m)"))
        result = run_experiment(self.spec(), self.root / "compiled_mesh_override")
        self.assertEqual(result["status"], "failed")
        self.assertIn("discretization differs", (self.root / "compiled_mesh_override/stderr.log").read_text())

    def test_reopen_invalidates_existing_gate_and_archives_version(self):
        self.ready()
        spec = self.spec(); gate = authorize(spec)
        self.ws.reopen_physics("synthetic evidence requires model revision")
        state = self.ws.read()
        self.assertIsNone(state.get("frozen_physics"))
        self.assertEqual(state["physics_history"][0]["version"], "physics1")
        self.assertEqual(len(state["physics_policy_history"]), 1)
        with self.assertRaisesRegex(ValueError, "stale"):
            check_current(spec, gate)
        with self.assertRaisesRegex(ValueError, "FIT_ACCEPTABLE"):
            authorize(self.spec())

    def test_unbound_interaction_candidate_cannot_be_adopted(self):
        self.ready()
        self.ws.register_candidate({"id": "interaction1", "mode": "interaction_transfer",
            "question": "synthetic unbound candidate", "task_revision": 1,
            "identity": {k: "synthetic" for k in ("model", "inputs", "code", "config")},
            "artifacts": [{"path": str(self.worker)}]})
        with self.assertRaisesRegex(ValueError, "current frozen"):
            self.ws.adopt("interaction1", "working")

    def test_cli_uses_the_same_gate(self):
        spec_path = self.root / "spec.json"
        atomic_json(spec_path, self.spec())
        args = [sys.executable, "-B", "-m", "h4d", "run", str(spec_path), str(self.root / "cli")]
        bad = subprocess.run(args, capture_output=True, text=True)
        self.assertEqual(bad.returncode, 2)
        self.assertIn("FIT_ACCEPTABLE", bad.stderr)
        self.ready()
        good = subprocess.run(args, capture_output=True, text=True)
        self.assertEqual(good.returncode, 0, good.stderr)
        self.assertEqual(json.loads(good.stdout)["status"], "completed")


class UsageReceiptTests(unittest.TestCase):
    """Effective definitions remain checked at both ends of a worker attempt."""

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="h4d_usage_")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def test_physics_usage_roundtrip_and_final_drift_protection(self):
        parameters = {"mass_kg": 1, "friction": .5}
        discretization = {"node_count": 68, "numerics": {"timestep_s": .001}}
        frozen = {"version": "synthetic", "parameters_digest": digest(parameters),
                  "discretization_digest": digest(discretization)}
        lock = self.root / "physics_lock.json"
        atomic_json(lock, frozen)
        path = self.root / "physics_usage.json"
        with patch.dict(os.environ, {"H4D_RUN_DIR": str(self.root), "H4D_PHYSICS_LOCK": str(lock)}):
            record_physics_usage(parameters, "initial", discretization)
            initial = path.read_bytes()
            for when, params, mesh, message in (
                ("final", dict(parameters, friction=9), discretization, "parameters differ"),
                ("final", parameters, dict(discretization, node_count=98), "discretization differs"),
                ("final", parameters, None, "discretization differs"),
                ("other", parameters, discretization, "initial or final"),
            ):
                with self.subTest(when=when, message=message):
                    with self.assertRaisesRegex(ValueError, message):
                        record_physics_usage(params, when, mesh)
                    self.assertEqual(path.read_bytes(), initial)
            record_physics_usage(parameters, "final", discretization)
        expected = {"version": "synthetic", "initial": {
            "parameters": frozen["parameters_digest"], "discretization": frozen["discretization_digest"]}}
        expected["final"] = expected["initial"]
        self.assertEqual(path.read_bytes(), (json.dumps(expected, indent=2, sort_keys=True,
                         ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8"))
        self.assertEqual(verify_usage(self.root, {"frozen_physics": frozen})["path"], str(path))

    def test_mano_usage_roundtrip_and_execution_limits_drift_protection(self):
        limits = {"actuators": [{"name": "synthetic_wrist", "force_range": [-20, 20]}]}
        lock_value = {"plan": {"sha256": "synthetic_plan"}, "actuation_limits_digest": digest(limits)}
        lock = self.root / "mano_lock.json"
        atomic_json(lock, lock_value)
        path = self.root / "mano_usage.json"
        with patch.dict(os.environ, {"H4D_RUN_DIR": str(self.root), "H4D_MANO_LOCK": str(lock)}):
            record_mano_usage(EXECUTION, limits, "initial")
            initial = path.read_bytes()
            for when, execution, actual_limits, message in (
                ("final", dict(EXECUTION, object_attachments=True), limits, "object_attachments"),
                ("final", EXECUTION, {"actuators": []}, "actuation limits differ"),
                ("other", EXECUTION, limits, "initial or final"),
            ):
                with self.subTest(when=when, message=message):
                    with self.assertRaisesRegex(ValueError, message):
                        record_mano_usage(execution, actual_limits, when)
                    self.assertEqual(path.read_bytes(), initial)
            record_mano_usage(EXECUTION, limits, "final")
        expected = {"plan_sha256": "synthetic_plan", "initial": {
            "execution": EXECUTION, "actuation_limits_digest": lock_value["actuation_limits_digest"]}}
        expected["final"] = expected["initial"]
        self.assertEqual(path.read_bytes(), (json.dumps(expected, indent=2, sort_keys=True,
                         ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8"))


if __name__ == "__main__":
    unittest.main()
