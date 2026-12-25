"""Stage-boundary regressions; synthetic records do not establish physical success."""
from pathlib import Path
import unittest
from harness.io import atomic_json, digest, file_record, read_json
from harness.mano import EXECUTION, accepted_result, authorize_mano
from harness.physics_gate import authorize
from harness.runner import run_experiment
from harness.transfer_gate import required_receipts
from test_physics_gate import GateFixture


class Joint4DGateTests(GateFixture, unittest.TestCase):
    def test_missing_joint4d_blocks_launch_adoption_and_freeze(self):
        frozen_spec = self.candidate()
        (self.ws.root / 'prerequisites/target_4d.json').unlink()
        with self.assertRaisesRegex(ValueError, 'Missing accepted target_4d'):
            run_experiment(self.spec('physics_fit'), self.root / 'not_launched')
        self.assertFalse((self.root / 'not_launched').exists())
        for level in ('working', 'accepted', 'final'):
            with self.assertRaisesRegex(ValueError, 'Missing accepted target_4d'):
                self.ws.adopt('fit1', level)
        with self.assertRaisesRegex(ValueError, 'Missing accepted target_4d'):
            self.ws.freeze_physics(frozen_spec)
        self.assertIsNone(self.ws.read().get('frozen_physics'))

    def test_joint4d_is_accepted_before_a_physics_version_exists(self):
        self.policy()
        state = self.ws.read()
        self.assertIsNone(state.get('frozen_physics'))
        for name in ('calibration', 'target_4d'):
            p = self.ws.root / 'prerequisites' / (name + '.json')
            r = read_json(p)
            r.pop('physics_version', None)
            r.pop('discretization_digest', None)
            if name == 'target_4d':
                r['calibration_sha256'] = file_record(self.ws.root / 'prerequisites/calibration.json')['sha256']
                for event in r['fit_observations']:
                    event['calibration_sha256'] = r['calibration_sha256']
            atomic_json(p, r)
        authorize(self.spec('physics_fit'))

    def test_contact_checks_are_inside_joint4d_and_cannot_be_omitted(self):
        self.policy()
        path = self.ws.root / 'prerequisites/target_4d.json'
        r = read_json(path)
        r['checks'].pop('contact_material_regions')
        atomic_json(path, r)
        with self.assertRaisesRegex(ValueError, 'Incomplete checks for target_4d'):
            authorize(self.spec('physics_fit'))

    def test_no_separate_relation_or_fit_receipt_required(self):
        self.ready()
        self.assertFalse((self.ws.root / 'prerequisites/hand_object_relations.json').exists())
        self.assertFalse((self.ws.root / 'prerequisites/fit_observations.json').exists())
        authorize(self.spec('mano_replay'))
        authorize(self.spec())

    def test_fit_observation_windows_need_reviewed_boundary_and_matching_calibration(self):
        self.policy()
        path = self.ws.root / 'prerequisites/target_4d.json'
        original = read_json(path)
        for change in ('missing', 'unreviewed', 'wrong_calibration', 'no_boundary'):
            import copy
            r = copy.deepcopy(original)
            if change == 'missing':
                r['fit_observations'] = []
            elif change == 'unreviewed':
                r['fit_observations'][0]['status'] = 'INCOMPLETE'
            elif change == 'wrong_calibration':
                r['fit_observations'][0]['calibration_sha256'] = '0' * 64
            else:
                r['fit_observations'][0]['checks']['boundary_motion'] = False
            atomic_json(path, r)
            with self.assertRaisesRegex(ValueError, 'fit observations'):
                authorize(self.spec('physics_fit'))

    def test_freeze_binds_fit_evidence_to_exact_joint4d(self):
        spec = self.candidate()
        r = read_json(self.evidence)
        r['prerequisites']['target_4d'] = '0' * 64
        atomic_json(self.evidence, r)
        # Register a new candidate against the actual modified artifact; no hash-corruption shortcut.
        state = self.ws.read()
        state['candidates']['fit1']['artifacts'] = [file_record(x['path']) for x in state['candidates']['fit1']['artifacts']]
        atomic_json(self.ws.path, state)
        with self.assertRaisesRegex(ValueError, 'Fit evidence must bind'):
            self.ws.freeze_physics(spec)

    def test_new_joint4d_cannot_reuse_old_fit_candidate_or_frozen_model(self):
        spec = self.candidate()
        path = self.ws.root / 'prerequisites/target_4d.json'
        r = read_json(path); r['assessment'] = 'Revised geometry'; atomic_json(path, r)
        with self.assertRaisesRegex(ValueError, 'prerequisite hashes'):
            self.ws.adopt('fit1', 'working')
        with self.assertRaisesRegex(ValueError, 'prerequisite hashes'):
            self.ws.freeze_physics(spec)

    def test_successful_freeze_carries_observation_identity(self):
        frozen = self.ready()
        self.assertEqual(frozen['observation_prerequisites']['receipts'], self.spec('physics_fit')['prerequisites'])
        self.assertEqual(set(frozen['observation_prerequisites']['receipts']), {'calibration', 'target_4d'})


class ManoOptimizationTests(GateFixture, unittest.TestCase):
    def semantic_plan(self, metrics):
        self.ready()
        plan = read_json(self.mano_lock['plan']['path'])
        plan['metrics'] = metrics
        path = self.root / 'semantic_mano_plan.json'
        atomic_json(path, plan)
        return authorize_mano({**EXECUTION, 'mano_plan': file_record(path)}, self.ws.read(),
                              file_record(self.ws.root / 'prerequisites/target_4d.json'))

    def test_reference_distance_is_optional_while_registered_physical_metrics_still_gate(self):
        from mano_fixture import write_result
        lock = self.semantic_plan({'unintended_speed': {'maximum': 0.5, 'unit': 'm/s',
                                                       'rationale': 'Synthetic physical bound'}})
        record = write_result(self.root / 'semantic_validation', lock)
        report = read_json(record['path'])
        report['metrics'] = {'unintended_speed': 0.2, 'reference_deviation': 1.0}
        atomic_json(record['path'], report)
        accepted_result(file_record(record['path']), lock)
        report['metrics']['unintended_speed'] = 0.6
        atomic_json(record['path'], report)
        with self.assertRaisesRegex(ValueError, 'metric failed: unintended_speed'):
            accepted_result(file_record(record['path']), lock)

    def test_event_based_plan_requires_all_semantic_and_physical_checks_without_numeric_reference(self):
        from mano_fixture import write_result
        lock = self.semantic_plan({})
        record = write_result(self.root / 'event_validation', lock)
        report = read_json(record['path'])
        report['metrics'] = {}
        atomic_json(record['path'], report)
        accepted_result(file_record(record['path']), lock)
        for name in ('reference_deviation_acceptable', 'interaction_relations_preserved',
                     'native_hand_object_contact', 'stable_grasp', 'task_completed'):
            changed = {**report, 'checks': {**report['checks'], name: False}}
            atomic_json(record['path'], changed)
            with self.subTest(check=name), self.assertRaisesRegex(ValueError, 'lacks full interaction'):
                accepted_result(file_record(record['path']), lock)

    def test_full_physical_result_can_be_adopted(self):
        self.ready()
        record = file_record(self.root / 'synthetic_mano_validation/mano_result.json')
        candidate = self.ws.register_candidate({**self.spec('mano_replay'), 'id': 'mano_ok', 'mode': 'mano_replay',
            'identity': {k: 'fixture' for k in ('inputs', 'model', 'config', 'code')},
            'artifacts': [record], 'mano_result': record})
        self.ws.register_report({'id': 'verified', 'candidate_id': 'mano_ok', 'task_revision': 1,
            'artifact_digest': candidate['artifact_digest'], 'status': 'PASS', 'checked': ['synthetic full task'],
            'unknown': [], 'evidence': [record], 'claim': {'object_id': 'fixture', 'mode': 'mano_replay',
                'aspect': 'full_interaction', 'time_window_s': [2, 4]}})
        self.assertEqual(self.ws.adopt('mano_ok', 'accepted', ['verified'])['level'], 'accepted')

    def test_stable_grasp_and_reference_deviation_are_actual_acceptance_conditions(self):
        self.ready()
        p = self.root / 'synthetic_mano_validation/mano_result.json'
        original = p.read_bytes()
        report = read_json(p); report['checks']['stable_grasp'] = False; atomic_json(p, report)
        with self.assertRaisesRegex(ValueError, 'lacks full interaction'):
            accepted_result(file_record(p), self.mano_lock)
        p.write_bytes(original)
        report = read_json(p); report['metrics']['reference_deviation'] = 0.1; atomic_json(p, report)
        with self.assertRaisesRegex(ValueError, 'metric failed: reference_deviation'):
            accepted_result(file_record(p), self.mano_lock)

    def test_launch_rejects_kinematic_overwrites_attachments_and_unbounded_drives(self):
        self.ready()
        for key, wrong in [('physics_enabled', False), ('hand_actuation', 'kinematic'),
                           ('hand_state_overwrite', True), ('object_state_overwrite', True),
                           ('object_attachments', True), ('object_tracking_forces', True)]:
            with self.subTest(key=key):
                spec = self.spec('mano_replay'); spec[key] = wrong
                with self.assertRaisesRegex(ValueError, key):
                    authorize(spec)

    def test_finite_force_limits_required_before_launch(self):
        self.ready()
        limits = self.mano_lock['definition']['actuation_limits']
        atomic_json(limits['path'], {'actuators': [{'name': 'finger', 'force_range': [0, 0]}]})
        plan = read_json(self.mano_lock['plan']['path'])
        plan['actuation_limits'] = file_record(limits['path'])
        atomic_json(self.mano_lock['plan']['path'], plan)
        spec = self.spec('mano_replay'); spec['mano_plan'] = file_record(self.mano_lock['plan']['path'])
        with self.assertRaisesRegex(ValueError, 'finite force_range'):
            authorize(spec)

    def test_reference_trajectory_must_come_from_joint4d(self):
        self.ready()
        plan = read_json(self.mano_lock['plan']['path'])
        plan['reference_trajectory'] = file_record(self.worker)
        atomic_json(self.mano_lock['plan']['path'], plan)
        spec = self.spec('mano_replay'); spec['mano_plan'] = file_record(self.mano_lock['plan']['path'])
        with self.assertRaisesRegex(ValueError, 'artifacts of the accepted joint 4D'):
            authorize(spec)

    def test_runner_checks_effective_execution_and_full_validation_result(self):
        self.ready()
        result = run_experiment(self.spec('mano_replay'), self.root / 'mano_run')
        self.assertEqual(result['status'], 'completed', result['errors'])
        paths = {Path(x['path']).name for x in result['outputs']}
        self.assertTrue({'mano_usage.json', 'mano_result.json', 'controls.json', 'rollout.json', 'optimization_log.json'} <= paths)

    def test_missing_runtime_hand_attestation_is_not_success(self):
        self.ready()
        text = self.worker.read_text().replace(" record_mano_usage(ml['execution'], limits, 'final')", ' pass')
        self.worker.write_text(text)
        result = run_experiment(self.spec('mano_replay'), self.root / 'bad_usage')
        self.assertEqual(result['status'], 'invalid_output_or_identity')

    def test_effective_hand_actuation_override_fails(self):
        self.ready()
        text = self.worker.read_text().replace(" record_mano_usage(ml['execution'], limits, 'final')",
                                              " limits['actuators'][0]['force_range']=[-500, 500]\n record_mano_usage(ml['execution'], limits, 'final')")
        self.worker.write_text(text)
        result = run_experiment(self.spec('mano_replay'), self.root / 'bad_limits')
        self.assertEqual(result['status'], 'failed')

    def test_partial_task_cannot_be_used_for_robot_transfer(self):
        self.ready()
        p = self.ws.root / 'prerequisites/mano_replay.json'
        receipt = read_json(p)
        report = read_json(receipt['mano_result']['path'])
        report['source_window_s'] = [2, 3]
        atomic_json(receipt['mano_result']['path'], report)
        receipt['mano_result'] = file_record(receipt['mano_result']['path'])
        receipt['evidence'][-1] = receipt['mano_result']
        atomic_json(p, receipt)
        with self.assertRaisesRegex(ValueError, 'full target interval'):
            authorize(self.spec())

    def test_success_boolean_without_optimization_history_is_rejected(self):
        self.ready()
        r = self.root / 'synthetic_mano_validation/mano_result.json'
        report = read_json(r); report.pop('optimization_log'); atomic_json(r, report)
        with self.assertRaises(ValueError):
            accepted_result(file_record(r), self.mano_lock)

    def test_local_optimization_is_not_final_acceptance(self):
        self.ready()
        from mano_fixture import write_result
        record = write_result(self.root / 'local_trial', self.mano_lock, status='INCOMPLETE', attempt_kind='optimization')
        spec = self.spec('mano_replay')
        self.ws.register_candidate({**spec, 'id': 'mano_trial', 'mode': 'mano_replay',
            'identity': {k: 'fixture' for k in ('inputs', 'model', 'config', 'code')},
            'artifacts': [record], 'mano_result': record})
        with self.assertRaisesRegex(ValueError, 'Only full-task'):
            self.ws.adopt('mano_trial', 'accepted')

    def test_failed_trial_is_preserved_without_false_task_pass(self):
        self.ready()
        text = self.worker.read_text().replace('ml, write_usage=False)', "ml, status='FAIL', attempt_kind='optimization', write_usage=False)")
        self.worker.write_text(text)
        result = run_experiment(self.spec('mano_replay'), self.root / 'diagnostic_trial')
        self.assertEqual(result['status'], 'completed', result['errors'])
        report = read_json(self.root / 'diagnostic_trial/mano_result.json')
        self.assertEqual(report['status'], 'FAIL')
        with self.assertRaisesRegex(ValueError, 'Only full-task'):
            accepted_result(file_record(self.root / 'diagnostic_trial/mano_result.json'), self.mano_lock)
