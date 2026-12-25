import copy
import io
import json
import os
import unittest
from contextlib import redirect_stdout
from pathlib import Path

from harness.__main__ import main
from harness.context import decision_context
from harness.event_commands import log_proposal, prepare_input
from harness.event_log import materialize_events
from harness.io import atomic_json, read_json
from harness.workspace import Workspace
import test_event_log


class EventIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.fixture = test_event_log.EventLogTests()
        self.fixture.setUp()
        self.root, self.packet, self.proposal = (self.fixture.root, self.fixture.packet,
                                                self.fixture.proposal)
        self.ws = Workspace(self.root / 'research')
        self.ws.init(dict(object_id=self.packet['object_id'], mode='manipulation',
                          objective='Synthetic offline event test', deliverable_claims=[]))
        self.input = self.root / 'observation.json'
        self.answer = self.root / 'proposal.json'
        self.analysis = self.root / 'analysis'
        atomic_json(self.input, self.packet)
        atomic_json(self.answer, self.proposal)

    def tearDown(self):
        self.fixture.tearDown()

    def test_cli_round_trip_and_idempotent_recovery(self):
        with redirect_stdout(io.StringIO()):
            self.assertEqual(main(['event-input', str(self.input), str(self.analysis)]), 0)
            self.assertEqual(main(['event-log', str(self.analysis), str(self.answer),
                                   '--workspace', str(self.ws.root), '--task-revision', '1']), 0)
        receipt = read_json(self.analysis / 'receipt.json')
        self.assertEqual(receipt['status'], 'registered')
        self.assertEqual(len(self.ws.read()['events']), 1)
        again = log_proposal(self.analysis, self.answer, self.ws.root, 1)
        self.assertEqual(again['registration']['events'][0]['status'], 'already_registered')
        self.assertEqual(len(self.ws.read()['events']), 1)
        self.assertNotIn('observation', self.ws.read()['events'][0])

    def test_zero_events_is_reviewed_not_unrun(self):
        prepare_input(self.input, self.analysis)
        self.proposal['events'] = []
        atomic_json(self.answer, self.proposal)
        receipt = log_proposal(self.analysis, self.answer, self.ws.root, 1)
        self.assertEqual(receipt['status'], 'reviewed_no_events')
        self.assertEqual(self.ws.read()['events'], [])
        self.assertEqual(receipt['event_count'], 0)

    def test_bad_or_tampered_input_never_becomes_empty_success(self):
        prepare_input(self.input, self.analysis)
        self.proposal['events'][0]['end_index'] = 999
        atomic_json(self.answer, self.proposal)
        with self.assertRaises(ValueError):
            log_proposal(self.analysis, self.answer, self.ws.root, 1)
        self.assertFalse((self.analysis / 'receipt.json').exists())
        self.assertEqual(self.ws.read()['events'], [])
        (self.analysis / 'observation.json').write_text('{}')
        with self.assertRaises(ValueError):
            log_proposal(self.analysis, self.answer, self.ws.root, 1)

    def test_batch_is_atomic_and_rejects_stale_or_other_object(self):
        event = materialize_events(self.packet, self.proposal)[0]
        with self.assertRaises(ValueError):
            self.ws.register_events([event], 2)
        other = copy.deepcopy(self.packet)
        other['object_id'] = 'different-specimen'
        other_event = materialize_events(other, self.proposal)[0]
        with self.assertRaises(ValueError):
            self.ws.register_events([event, other_event], 1)
        self.assertEqual(self.ws.read()['events'], [])
        self.ws.register_event(event)
        changed = copy.deepcopy(event)
        changed['missing_data'].append('different recording')
        with self.assertRaises(ValueError):
            self.ws.register_events([changed], 1, allow_existing=True)

    def test_legacy_registration_remains_supported(self):
        event = dict(id='legacy', time_window_s=[1, 2], participants=['tool'],
                     material_regions=['surface'], relations=['contact'],
                     source='fixture', epistemic='inferred')
        self.ws.register_event(event)
        with self.assertRaises(ValueError):
            self.ws.register_event(event)
        self.assertEqual(self.ws.read()['events'][0]['id'], 'legacy')

    def test_mutated_saved_log_is_not_accepted_as_identical(self):
        prepare_input(self.input, self.analysis)
        receipt = log_proposal(self.analysis, self.answer, self.ws.root, 1)
        path = Path(receipt['events'][0]['path'])
        original = read_json(path)
        changed = copy.deepcopy(original)
        channel = next(iter(changed['physics']['channels'].values()))
        channel['values'][0] = float(channel['values'][0])
        if channel['values'][0] == 1:
            channel['values'][0] = True
        else:
            channel['values'][0] = 999.0
        atomic_json(path, changed)
        with self.assertRaises(ValueError):
            log_proposal(self.analysis, self.answer, self.ws.root, 1)

    def test_relative_sources_are_frozen_for_other_working_directories(self):
        previous = Path.cwd()
        try:
            os.chdir(self.root)
            for source in self.packet['provenance']['sources']:
                source['path'] = os.path.relpath(Path(source['path']).resolve(), self.root.resolve())
            atomic_json(self.input, self.packet)
            prepare_input(self.input, self.analysis)
            os.chdir(self.analysis)
            log_proposal(self.analysis, self.answer, self.ws.root, 1)
            self.assertTrue(all(Path(s['path']).is_absolute() for s in
                                read_json(self.analysis / 'observation.json')['provenance']['sources']))
        finally:
            os.chdir(previous)

    def test_context_uses_explicit_links_without_copying_physical_arrays(self):
        event = materialize_events(self.packet, self.proposal)[0]
        self.ws.register_events([event], 1)
        artifact = self.root / 'candidate.json'
        atomic_json(artifact, {'synthetic': True})
        self.ws.register_candidate(dict(id='candidate', mode='manipulation', question='fixture',
            task_revision=1, identity=dict(model='m', inputs='i', code='c', config='x'),
            artifacts=[dict(path=str(artifact))], event_ids=[event['id']]))
        view = decision_context(self.ws.root, candidate_id='candidate')
        returned = view['events'][0]
        self.assertTrue(returned['summary_only'])
        self.assertEqual(returned['match_basis'], 'explicit_id')
        self.assertNotIn('physics', returned)
        self.assertNotIn('values', json.dumps(returned))
        self.assertTrue(returned['ref'].endswith('#/events/0'))
        candidate = self.ws.register_candidate(dict(id='unlinked', mode='manipulation', question='fixture',
            task_revision=1, identity=dict(model='m', inputs='i', code='c', config='x'),
            artifacts=[dict(path=str(artifact))], time_window_s=event['time_window_s']))
        self.ws.register_report(dict(id='unlinked-report', candidate_id='unlinked',
            task_revision=1, artifact_digest=candidate['artifact_digest'],
            claim=dict(object_id=self.packet['object_id'], mode='manipulation',
                       aspect='contact', time_window_s=event['time_window_s']),
            status='INCOMPLETE', checked=['synthetic inspection'], unknown=['task outcome'],
            evidence=[dict(path=str(artifact))]))
        unlinked = decision_context(self.ws.root, candidate_id='unlinked')
        self.assertEqual(len(unlinked['reports']), 1)
        self.assertEqual(unlinked['events'], [])


if __name__ == '__main__':
    unittest.main()
