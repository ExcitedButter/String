import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from harness.io import atomic_json, file_record, read_json
from harness.physics_gate import authorize, check_current
from harness.scaffold import create_task, ROOT
from harness.transfer_gate import required_receipts
from harness.workspace import Workspace
from test_physics_gate import GateFixture


class StageTests(GateFixture, unittest.TestCase):
    def edit_receipt(self, name, **changes):
        path = self.ws.root / 'prerequisites' / (name + '.json')
        receipt = read_json(path)
        receipt.update(changes)
        atomic_json(path, receipt)

    def test_no_policy_does_not_disable_gate(self):
        state = self.ws.read()
        state['task'].pop('pipeline')
        atomic_json(self.ws.path, state)
        with self.assertRaisesRegex(ValueError, 'pipeline.profile'):
            authorize({'phase': 'observation', 'workspace': str(self.ws.root), 'task_revision': 1})

    def test_fit_requires_calibration_and_measured_boundary(self):
        self.policy()
        self.edit_receipt('target_4d', checks={})
        with self.assertRaisesRegex(ValueError, 'Incomplete checks'):
            authorize(self.spec('physics_fit'))

    def test_ir_alignment_and_joint_optimization_cannot_be_omitted(self):
        self.policy()
        path = self.ws.root / 'prerequisites/calibration.json'
        checks = read_json(path)['checks']
        checks.pop('rgb_ir_alignment_review')
        self.edit_receipt('calibration', checks=checks)
        with self.assertRaisesRegex(ValueError, 'Incomplete checks for calibration'):
            authorize(self.spec('physics_fit'))
        self.install_receipts()
        checks = read_json(self.ws.root / 'prerequisites/target_4d.json')['checks']
        checks['multiview_joint_optimization'] = False
        self.edit_receipt('target_4d', checks=checks)
        with self.assertRaisesRegex(ValueError, 'Incomplete checks for target_4d'):
            authorize(self.spec('physics_fit'))

    def test_fit_data_is_distinct_from_target_interaction(self):
        self.policy()
        spec = self.spec('physics_fit')
        spec['source_datasets'] = ['target_clip']
        with self.assertRaisesRegex(ValueError, 'allowed source'):
            authorize(spec)

    def test_human_replay_cannot_be_replaced_by_animation(self):
        self.ready()
        spec = self.spec('mano_replay')
        spec['object_state_overwrite'] = True
        with self.assertRaisesRegex(ValueError, 'object_state_overwrite'):
            authorize(spec)
        self.edit_receipt('mano_replay', execution_mode='kinematic_animation')
        with self.assertRaisesRegex(ValueError, 'execution_mode'):
            authorize(self.spec())

    def test_target_interval_and_hand_count_are_enforced(self):
        self.policy()
        self.edit_receipt('target_4d', window_s=[2, 3])
        with self.assertRaisesRegex(ValueError, 'incomplete window'):
            authorize(self.spec('physics_fit'))
        self.install_receipts()
        self.edit_receipt('target_4d', hand_count=1)
        with self.assertRaisesRegex(ValueError, 'hand geometry'):
            authorize(self.spec('physics_fit'))

    def test_calibration_change_invalidates_downstream_observations(self):
        self.ready()
        self.edit_receipt('calibration', assessment='New calibration evidence')
        with self.assertRaisesRegex(ValueError, 'Artifact changed'):
            authorize(self.spec())

    def test_prerequisite_hash_and_setup_must_match_actual_request(self):
        self.ready()
        spec = self.spec()
        spec['prerequisites']['mano_replay'] = '0' * 64
        with self.assertRaisesRegex(ValueError, 'prerequisite hashes'):
            authorize(spec)
        self.edit_receipt('robot_setup', setup_kind='different_station')
        with self.assertRaisesRegex(ValueError, 'does not match'):
            authorize(self.spec())

    def test_evidence_change_is_detected_during_execution(self):
        self.ready()
        spec = self.spec()
        gate = authorize(spec)
        self.edit_receipt('mano_replay', assessment='Reassessed')
        with self.assertRaises(ValueError):
            check_current(spec, gate)

    def test_object_and_acquisition_names_are_not_hardcoded(self):
        for object_id, hands, dataset, window in [('cloth', 2, 'folding', [0, 9]),
                                                 ('flat_band', 1, 'threading', [51, 80]),
                                                 ('foam', 2, 'compression', [7, 11])]:
            state = self.ws.read()
            state['task']['object_id'] = object_id
            state['task']['pipeline'].update(hand_count=hands, target={'dataset': dataset, 'window_s': window})
            atomic_json(self.ws.path, state)
            self.install_receipts()
            # Observation dependency authorization is independent of object representation.
            from harness.transfer_gate import authorize_transfer
            authorize_transfer(self.spec('physics_fit'), self.ws, self.ws.read())

    def test_object_only_fit_does_not_require_human_or_robot_receipts(self):
        state = self.ws.read()
        policy = {'profile': 'physical_identification', 'fit_datasets': ['fit_clip']}
        state['task']['pipeline'] = policy
        atomic_json(self.ws.path, state)
        self.install_receipts()
        self.ready()
        for name in ('mano_replay', 'robot_setup'):
            (self.ws.root / 'prerequisites' / (name + '.json')).unlink()
        authorize(self.spec('physics_validation'))
        with self.assertRaisesRegex(ValueError, 'outside this task profile'):
            required_receipts(policy, 'manipulation')


class ScaffoldTests(unittest.TestCase):
    def test_default_cli_retains_shared_dual_hand_yam_setup_without_old_results(self):
        with tempfile.TemporaryDirectory() as folder:
            dest = Path(folder) / 'new object'
            result = subprocess.run([sys.executable, '-B', '-m', 'h4d', 'new', str(dest), '--object-id', 'new-object'],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            task = read_json(dest / 'task.json')
            self.assertEqual(task['pipeline']['hand_count'], 2)
            self.assertEqual(task['pipeline']['robot_setup_kind'], 'yam_box')
            self.assertEqual(task['pipeline']['profile'], 'human_object_transfer')
            self.assertEqual(task['pipeline']['physics_workflow'], 'joint_robot')
            self.assertIs(task['pipeline']['require_mano_physics'], False)
            self.assertEqual(read_json(dest / 'inputs.json')['capture_setup_id'], 'three_view_rgb_ir')
            self.assertFalse((dest / 'research/state.json').exists())
            self.assertFalse((dest / 'runs').exists())
            self.assertEqual(read_json(dest / 'inputs.json')['datasets'], [])
            self.assertIsNone(task['pipeline']['target']['window_s'])
            self.assertEqual({p.stem for p in (dest / '.codex/agents').glob('*.toml')},
                             {'efficiency_auditor', 'physical_auditor'})
            for skill in ('verify-stage', 'diagnose-failure', 'interaction-evidence',
                          'agent-tool-interface-adaptation'):
                self.assertTrue((dest / '.agents/skills' / skill / 'SKILL.md').is_file())
            with self.assertRaises(ValueError):
                Workspace(dest / 'research').init(task)
            with self.assertRaisesRegex(ValueError, 'already exists'):
                create_task(dest, 'another', 'human_object_transfer')

    def test_framework_cannot_be_used_as_output_workspace(self):
        with self.assertRaisesRegex(ValueError, 'outside'):
            create_task(ROOT / 'accidental_run', 'bad', 'reconstruction')

    def test_reconstruction_profile_rejects_physics_and_robot_work(self):
        policy = {'profile': 'reconstruction', 'target': {'dataset': 'clip', 'window_s': [0, 1]}}
        self.assertEqual(required_receipts(policy, 'observation'), [])
        for phase in ('physics_fit', 'mano_replay', 'manipulation'):
            with self.assertRaises(ValueError):
                required_receipts(policy, phase)

    def test_invalid_time_tolerance_cannot_hide_missing_coverage(self):
        policy = {'profile': 'reconstruction', 'target': {'dataset': 'clip', 'window_s': [0, 1]},
                  'boundary_tolerance_s': 1}
        with self.assertRaisesRegex(ValueError, 'tolerance'):
            required_receipts(policy, 'observation')
