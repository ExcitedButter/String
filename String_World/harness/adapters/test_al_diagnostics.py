"""Analytic protocol regressions; native CUDA parity is measured separately."""
import copy
import tempfile
from pathlib import Path
import unittest
import numpy as np

from String_World.harness.adapters.al_contact import contact_packet, bundle_contacts
from String_World.harness.measurements.loads import contact_distribution
import test_offline_backend as offline_fixture
from harness.io import read_json, atomic_json
from harness.runner import run_experiment


class ALContactTests(unittest.TestCase):
    def fixture(self):
        positions=[[0,0,.1],[0,0,0],[1,0,0],[0,1,0]]
        gradients=[[0,0,1],[0,0,-.25],[0,0,-.25],[0,0,-.5]]
        row=dict(kind=0,pair_index=0,vertex_ids=[0,1,2,3],positions_m=positions,
                 previous_positions_m=copy.deepcopy(positions),gap_m=-.1,lambda_scaled=0,
                 coefficient_scaled=2,distance_gradients=gradients)
        raw=dict(schema_version=1,status='complete',dt_s=.1,mu_scaled=2,eps_displacement_m=.005,
                 force_derivation='negative_incremental_potential_gradient_divided_by_dt_squared',
                 normal=[row],friction=[])
        native={'bodies':[{'name':'object','vertex_ids':[0]},{'name':'support','vertex_ids':[1,2,3]}]}
        roles={'object':{'entity':'object'},'support':{'entity':'support'}}
        return raw,native,roles

    def packet(self,raw,native,roles):
        return contact_packet(raw,native,roles,'world',{'model':'analytic'},.1)

    def test_scaled_energy_gradient_and_nodal_moments(self):
        raw,native,roles=self.fixture()
        packet=self.packet(raw,native,roles)
        obj=contact_distribution(packet,'object'); support=contact_distribution(packet,'support')
        np.testing.assert_allclose(obj['resultant_force_query_N'],[0,0,20])
        np.testing.assert_allclose(support['resultant_force_query_N'],[0,0,-20])
        expected=np.einsum('ni,nj->ij',np.array(raw['normal'][0]['positions_m'])[1:],
                           np.array([[0,0,-5],[0,0,-5],[0,0,-10]]))
        np.testing.assert_allclose(support['first_spatial_force_moment_query_Nm'],expected)
        points=np.array(raw['normal'][0]['positions_m'])[1:]
        np.testing.assert_allclose(support['second_spatial_force_moment_query_Nm2'],
            np.einsum('ni,nj,nk->ijk',points,points,np.array([[0,0,-5],[0,0,-5],[0,0,-10]])))
        self.assertEqual(support['pressure']['status'],'unavailable')
        eps=1e-6
        energy=lambda z:.5*2*(z-.2)**2
        derivative=-(energy(.1+eps)-energy(.1-eps))/(2*eps)/.1**2
        self.assertAlmostEqual(obj['resultant_force_query_N'][2],derivative,places=7)

    def test_lagged_friction_opposes_relative_motion(self):
        raw,native,roles=self.fixture()
        fr=copy.deepcopy(raw['normal'][0]); fr.update(weights=[1,-.25,-.25,-.5],
            basis=[[1,0,0],[0,1,0]],friction_scale_scaled=.1)
        fr['positions_m'][0][0]=.01
        raw['normal']=[]; raw['friction']=[fr]
        result=contact_distribution(self.packet(raw,native,roles),'object')
        np.testing.assert_allclose(result['resultant_force_query_N'],[-10,0,0])
        self.assertEqual(result['normal_load_distribution']['normal_load_N'],0)

    def test_last_solve_scalar_is_used_instead_of_updated_multiplier(self):
        raw,native,roles=self.fixture()
        raw['evaluation_stage']='last_subproblem_before_multiplier_update'
        raw['normal'][0]['gradient_scalar_scaled']=-.05
        force=contact_distribution(self.packet(raw,native,roles),'object')['resultant_force_query_N']
        np.testing.assert_allclose(force,[0,0,5])

    def test_incomplete_export_cannot_become_zero_load(self):
        raw,native,roles=self.fixture(); raw.update(status='unavailable',reason='contact_export_budget')
        packet=self.packet(raw,native,roles)
        self.assertEqual(packet['status'],'unavailable')
        self.assertEqual(contact_distribution(packet,'object')['status'],'unavailable')

    def test_edge_edge_distribution_preserves_both_nodal_sides(self):
        raw,native,roles=self.fixture()
        native['bodies'][0]['vertex_ids']=[0,1];native['bodies'][1]['vertex_ids']=[2,3]
        row=raw['normal'][0];row.update(kind=1,distance_gradients=[[.5,0,0],[.5,0,0],[-.25,0,0],[-.75,0,0]])
        packet=self.packet(raw,native,roles)
        self.assertEqual(len(packet['contacts']),4)
        np.testing.assert_allclose(contact_distribution(packet,'object')['resultant_force_query_N'],[20,0,0])
        np.testing.assert_allclose(contact_distribution(packet,'support')['resultant_force_query_N'],[-20,0,0])

    def test_unvalidated_analytic_sphere_does_not_produce_a_force_claim(self):
        raw,native,roles=self.fixture()
        raw['normal'][0].update(kind=3,vertex_ids=[0,0,-1,-1],
            distance_gradients=[[0,0,1],[0,0,0],[0,0,0],[0,0,0]])
        self.assertEqual(self.packet(raw,native,roles)['status'],'unavailable')

    def test_missing_sample_keeps_valid_packets_without_claiming_full_coverage(self):
        raw,native,roles=self.fixture()
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'contacts').mkdir()
            atomic_json(root/'contacts/contact_1.json',raw)
            atomic_json(root/'contacts/contact_2.json',{'status':'unavailable','reason':'state_mismatch'})
            result=bundle_contacts(dict(request={'contact_stride':1},native=native,roles=roles,world_frame='world',
                parameters={'fixture':True},discretization={'fixture':True},window=[0,.2],origin=0,dt=.1,steps=2),root)
            self.assertEqual(result['status'],'partial')
            self.assertEqual(result['sample_count'],1)
            self.assertEqual(result['missing_sample_count'],1)


class ALDiagnosticReturnTests(unittest.TestCase):
    setUp=offline_fixture.OfflineTests.setUp
    tearDown=offline_fixture.OfflineTests.tearDown
    fixture=offline_fixture.OfflineTests.fixture
    # Reuses a CLI fixture only for the worker -> runner -> Main return path.
    def test_runner_returns_bounded_diagnostics_and_failure_keeps_statistics(self):
        _,spec=self.fixture()
        receipt=run_experiment(spec,self.root/'diagnostic_run',poll_s=.02)
        self.assertEqual(receipt['status'],'completed',receipt['errors'])
        returned=receipt['diagnostics'][0]
        self.assertEqual(returned['summary']['contact_loads']['status'],'unavailable')
        self.assertIn('statistics',returned['summary'])
        self.assertTrue(read_json(self.root/'diagnostic_run/diagnostics.json')['steps_observed']==3)

    def test_failed_result_returns_diagnostics_without_promoting_run(self):
        _,spec=self.fixture('cap')
        receipt=run_experiment(spec,self.root/'failed_diagnostic_run',poll_s=.02)
        self.assertNotEqual(receipt['status'],'completed')
        self.assertEqual(receipt['diagnostics'][0]['summary']['statistics']['hit_cap']['value'],1)
        self.assertIn('not task acceptance',receipt['diagnostics'][0]['scope'])
