"""Joint exploration is opt-in; evidence identity and final adoption stay strict."""
import unittest

from harness.context import decision_context
from harness.io import atomic_json, digest, file_record, read_json
from harness.physics_gate import authorize, candidate_physics, check_current
from harness.runner import run_experiment
from harness.transfer_gate import required_receipts, validate_pipeline
from test_physics_gate import GateFixture


class JointRobotTests(GateFixture, unittest.TestCase):
    def setUp(self):
        super().setUp()
        state = self.ws.read()
        state['task']['pipeline'].update(physics_workflow='joint_robot', require_mano_physics=False,
                                         fit_datasets=[])
        atomic_json(self.ws.path, state)
        self.install_receipts()
        (self.ws.root / 'prerequisites/mano_replay.json').unlink()
        records = [file_record(p) for p in (self.params, self.discretization, self.mesh, self.model)]
        self.ws.register_candidate(dict(id='prior1', mode='physics_fit', question='Explicit prior, not a fitted material',
            task_revision=1, identity={k: 'fixture' for k in ('model', 'inputs', 'code', 'config')},
            prerequisites={k: file_record(self.ws.root / 'prerequisites' / (k + '.json'))['sha256']
                           for k in ('calibration', 'target_4d')}, artifacts=records,
            physics_model=dict(parameters=records[0], discretization=records[1], model_files=[records[3]])))

    def trial(self):
        return dict(self.spec(), physics_candidate_id='prior1', physics_version='candidate:prior1')

    def robot_candidate(self):
        return self.ws.register_candidate(dict(self.trial(), id='robot1', mode='interaction_transfer',
            identity={k: 'fixture' for k in ('model', 'inputs', 'code', 'config')},
            artifacts=[file_record(self.worker)]))

    def test_no_fit_policy_freeze_or_mano_needed_for_exploration(self):
        gate = authorize(self.trial())
        self.assertNotIn('frozen_physics', gate)
        self.assertEqual(gate['physics_candidate']['status'], 'EXPLORATORY_NOT_FIT_ACCEPTED')
        receipt = run_experiment(self.trial(), self.root / 'trial')
        self.assertEqual(receipt['status'], 'completed', receipt['errors'])
        self.assertEqual(read_json(self.root / 'trial/physics_usage.json')['version'], 'candidate:prior1')
        self.assertIsNone(self.ws.read().get('physics_policy'))
        self.assertIsNone(self.ws.read().get('frozen_physics'))

    def test_working_allowed_but_exploration_cannot_be_accepted_or_final(self):
        self.robot_candidate()
        self.ws.adopt('robot1', 'working')
        for level in ('accepted', 'final'):
            with self.assertRaisesRegex(ValueError, 'Exploratory physics'):
                self.ws.adopt('robot1', level)

    def test_hand_joint4d_and_setup_checks_remain_required(self):
        path = self.ws.root / 'prerequisites/target_4d.json'
        value = read_json(path)
        value['checks']['hand_object_alignment'] = False
        atomic_json(path, value)
        with self.assertRaisesRegex(ValueError, 'Incomplete checks'):
            authorize(self.trial())

    def test_changed_parameter_mesh_or_builder_invalidates_trial_and_context(self):
        self.robot_candidate()
        gate = authorize(self.trial())
        self.assertEqual(decision_context(self.ws.root, candidate_id='robot1')['candidates'][0]['validity'], 'current_valid')
        self.model.write_text('# modified builder\n')
        with self.assertRaises(ValueError):
            authorize(self.trial())
        self.assertEqual(decision_context(self.ws.root, candidate_id='robot1')['candidates'][0]['validity'], 'unavailable')
        atomic_json(self.params, {'different': True})
        with self.assertRaises(ValueError):
            check_current(self.trial(), gate)

    def test_wrong_candidate_version_and_unbound_dependencies_rejected(self):
        with self.assertRaisesRegex(ValueError, 'candidate version'):
            authorize(dict(self.trial(), physics_version='candidate:other'))
        state = self.ws.read()
        state['candidates']['prior1']['physics_model']['model_files'] = [file_record(self.worker)]
        with self.assertRaisesRegex(ValueError, 'dependencies'):
            candidate_physics(state, 'prior1')

    def test_legacy_policy_does_not_silently_gain_joint_permissions(self):
        policy = self.ws.read()['task']['pipeline']
        policy.pop('physics_workflow'); policy.pop('require_mano_physics')
        policy['fit_datasets'] = ['fit_clip']
        self.assertIn('mano_replay', required_receipts(policy, 'manipulation'))
        validate_pipeline(policy)

    def test_target_video_can_supply_identification_evidence(self):
        self.policy()
        spec = dict(self.spec('physics_fit'), source_datasets=['target_clip'])
        authorize(spec)
        with self.assertRaisesRegex(ValueError, 'allowed source'):
            authorize(dict(spec, source_datasets=['unrelated_video']))

    def test_invalid_policy_options_fail_closed(self):
        policy = self.ws.read()['task']['pipeline']
        for patch in ({'require_mano_physics': 'false'}, {'physics_workflow': 'typo'},
                      {'require_mano_physics': True}):
            with self.assertRaises(ValueError):
                validate_pipeline(dict(policy, **patch))

    def test_selected_model_can_freeze_then_complete_formal_robot_path(self):
        # Final selection reuses the existing acceptance interface; no separate
        # fit video or mandatory MANO execution is needed.
        policy=self.policy()
        observations=self.ws.read()['candidates']['prior1']['prerequisites']
        atomic_json(self.evidence,dict(candidate_id='selected',policy_sha256=policy['sha256'],
            prerequisites=observations,parameters_sha256=file_record(self.params)['sha256'],
            discretization_sha256=file_record(self.discretization)['sha256'],mesh_sha256=file_record(self.mesh)['sha256'],
            coverage=['target_clip observed response'],limitations=['synthetic, not unique material identification'],
            checks=dict(finite_stable_dynamics=True,valid_geometry=True,valid_boundary=True),metrics={'shape_error':.005}))
        self.ws.register_candidate(dict(id='selected',mode='physics_fit',question='Select jointly explored parameters',
            task_revision=1,prerequisites=observations,source_datasets=['target_clip'],
            identity={k:'fixture' for k in ('model','inputs','code','config')},
            artifacts=[file_record(p) for p in (self.params,self.discretization,self.mesh,self.model,self.evidence)]))
        self.ws.freeze_physics(dict(candidate_id='selected',task_revision=1,version='selected-physics',
            parameters_path=str(self.params),discretization_path=str(self.discretization),
            evidence_path=str(self.evidence),model_files=[file_record(self.model)]))
        spec=dict(self.spec(),physics_version='selected-physics')
        receipt=run_experiment(spec,self.root/'final_validation')
        self.assertEqual(receipt['status'],'completed',receipt['errors'])
        with self.assertRaisesRegex(ValueError,'frozen'):
            authorize(self.trial())
