from pathlib import Path
import os
import sys
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
import mujoco
from harness.io import atomic_json, read_json, file_record, digest
from String_World.harness.adapters.offline_motion import bake_surface, export_mujoco_motion, validate_transforms
from Rendering.harness.replay.offline_contact import OfflineReplay
from String_World.harness.adapters.al_contact import StatsReader, prepare
from harness.runner import run_experiment
from harness.physics_gate import authorize
from harness.transfer_gate import required_receipts
from harness.workspace import MODES
from test_physics_gate import GateFixture


class OfflineTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(prefix='h4d-offline-'); self.root=Path(self.tmp.name)
    def tearDown(self): self.tmp.cleanup()

    def fixture(self,case='ok'):
        obj=self.root/'object.obj'; pad=self.root/'pad.obj'
        obj.write_text('v 0 0 .1\nv .1 0 .1\nv 0 .1 .1\nf 1 2 3\n')
        pad.write_text('v 0 0 0\nv .1 0 0\nv 0 .1 0\nf 1 2 3\n')
        vertices=[[0,0,.1],[.1,0,.1],[0,.1,.1],[0,0,0],[.1,0,0],[0,.1,0]]
        config={'simulation':{'dt':.01,'gravity':[0,0,-9.81],'frames':3,'restart':None},
            'materials':{'cloth':{'E':1000}},'contact':{'enable':True},'newton':{},'linear_solver':{},
            'bodies':[{'name':'object','file':str(obj),'type':'cloth','dirichlet':[]}],
            'colliders':[{'name':'pad','file':str(pad),'motion':{'type':'none'}}],'logging':{}}
        description={'schema_version':1,'backend':'al_contact','n_vertices':6,'n_free':3,
            'reference_vertices_m':vertices,'surface_faces':[[0,1,2],[3,4,5]],'surface_face_body':[0,1],
            'bodies':[{'name':'object','kind':'deformable','vertex_ids':[0,1,2],'element_count':1,'free_vertex_count':3},
                      {'name':'pad','kind':'collider','vertex_ids':[3,4,5],'element_count':0,'free_vertex_count':0}],
            'resolved_config':config}
        atomic_json(self.root/'scene.json',description)
        atomic_json(self.root/'model.json',{'backend':'al_contact','length_unit':'m','world_frame':'world',
            'solver_scene_path':'scene.json','reference_mesh_path':'object.obj',
            'roles':{'object':{'entity':'object'},'pad':{'entity':'pad'}}})
        transforms=np.tile(np.eye(4),(4,1,1)); transforms[:,0,3]=np.arange(4)*.01
        np.save(self.root/'motion.npy',transforms)
        atomic_json(self.root/'motion.json',{'length_unit':'m','world_frame':'world','time_origin_s':0,'sample_dt_s':.01,
            'actors':[{'name':'pad','representation':'rigid_transforms','path':'motion.npy'}]})
        helper=self.root/'describe'; helper.write_text('#!'+sys.executable+'\nimport json,sys\n'
            'open(sys.argv[2],"w").write(open(sys.argv[1]).read())\n'); helper.chmod(0o755)
        solver=self.root/'solver'
        solver.write_text('#!'+sys.executable+'\nimport json,sys,time\nimport numpy as np\nfrom pathlib import Path\n'
            'c=json.load(open(sys.argv[1])); p=Path(c["simulation"]["output_dir"]); p.mkdir()\n'
            'json.dump(c,open(p/"resolved_config.json","w"))\nnp.save(p/"surface_faces.npy",[[0,1,2],[3,4,5]])\n'
            'x=np.array('+repr(vertices)+',dtype=np.float32)\n'
            'for i in range(4):\n x[0,2]=.1-i*.001; np.save(p/("x_"+str(i)+".npy"),x)\n'
            'f=open(p/"stats.csv","w"); f.write("frame,hit_cap,prescribed_hits,time_ms\\n"); f.flush()\n'
            'for i in range(3):\n f.write(str(i)+",'+('1' if case=='cap' else '0')+',0,1\\n"); f.flush(); time.sleep(.01)\n'
            +('raise SystemExit(7)\n' if case=='nonzero' else ''))
        solver.chmod(0o755)
        request={'execution_mode':'offline_prescribed_motion','object_model_manifest':str(self.root/'model.json'),
            'motion_manifest':str(self.root/'motion.json'),'describe_binary':str(helper),'solver_binary':str(solver),
            'evaluation_window_s':[.01,.03],'wall_timeout_s':10,'stall_timeout_s':5}
        atomic_json(self.root/'request.json',request)
        spec={'question':'Synthetic CLI contract, not real physics','phase':'infrastructure','task_revision':1,
            'identity':{'model':'fake_cli_fixture'},'cwd':str(Path(__file__).resolve().parents[1]),
            'argv':[sys.executable,'-B','-m','String_World.harness.adapters.al_contact',str(self.root/'request.json')],
            'files':[{'path':str(self.root/'request.json')}],
            'expected_outputs':[{'path':'result.json','format':'json','required_values':{'status':'PASS','robot_feedback':False}}],
            'progress_file':'progress.json','min_progress_step':3,'wall_timeout_s':15,'stall_timeout_s':10}
        return request,spec

    def test_worker_bundle_and_visual_skin_have_no_dynamic_dofs(self):
        request,spec=self.fixture()
        receipt=run_experiment(spec,self.root/'run',poll_s=.02)
        self.assertEqual(receipt['status'],'completed',receipt)
        replay=OfflineReplay(self.root/'run/replay_manifest.json')
        self.assertEqual((replay.model.nq,replay.model.nv,replay.model.nflex),(0,0,0))
        scene=mujoco.MjvScene(replay.model,maxgeom=20)
        mujoco.mjv_updateScene(replay.model,replay.data,mujoco.MjvOption(),None,mujoco.MjvCamera(),mujoco.mjtCatBit.mjCAT_ALL,scene)
        replay.update_scene(scene,3)
        np.testing.assert_allclose(scene.skinvert.reshape(-1,3)[:3],replay.arrays['vertices'][3,:3])
        self.assertEqual(replay.manifest['simulated_window_s'],[0,.03])
        self.assertEqual(replay.manifest['evaluation_window_s'],[.01,.03])
        self.assertFalse((self.root/'run/solver/x_0.npy').exists())
        self.assertEqual(read_json(self.root/'run/result.json')['task_success'],'not_assessed')

    def test_cap_and_nonzero_are_failures_even_with_complete_arrays(self):
        for case in ('cap','nonzero'):
            with self.subTest(case=case):
                # Distinct fixture directories preserve failed runs.
                previous=self.root; self.root=previous/case; self.root.mkdir()
                try:
                    _,spec=self.fixture(case)
                    receipt=run_experiment(spec,self.root/'run',poll_s=.02)
                    self.assertNotEqual(receipt['status'],'completed')
                    self.assertEqual(read_json(self.root/'run/result.json')['status'],'FAIL')
                finally: self.root=previous

    def test_shape_units_coverage_and_prescribed_object_are_rejected(self):
        request,_=self.fixture()
        variants=[('unit',lambda m:m.update(length_unit='cm')),
                  ('pin',lambda m:None)]
        original=read_json(self.root/'model.json')
        for name,mutate in variants:
            root=self.root/name; root.mkdir(); atomic_json(root/'spec.json',{'phase':'offline_evaluation'})
            value=dict(original); mutate(value); atomic_json(self.root/'model.json',value)
            if name=='pin':
                native=read_json(self.root/'scene.json'); native['resolved_config']['bodies'][0]['dirichlet']=[{'select':'all'}]
                atomic_json(self.root/'scene.json',native)
            with self.assertRaises(ValueError): prepare(request,root)

    def test_native_effective_values_must_match_frozen_parameters(self):
        request,_=self.fixture(); root=self.root/'prepare'; root.mkdir()
        atomic_json(root/'spec.json',{'phase':'offline_evaluation'})
        lock=self.root/'lock.json'; atomic_json(lock,{'parameters_digest':digest({'wrong':True}),
            'discretization_digest':'wrong','version':'frozen'})
        with patch.dict(os.environ,{'H4D_PHYSICS_LOCK':str(lock),'H4D_RUN_DIR':str(root)}):
            with self.assertRaisesRegex(ValueError,'parameters differ'): prepare(request,root)

    def test_motion_baking_and_fk_do_not_change_live_state(self):
        model=mujoco.MjModel.from_xml_string('<mujoco><worldbody><body name="finger"><joint type="slide" axis="1 0 0"/><geom size=".01"/></body></worldbody></mujoco>')
        live=mujoco.MjData(model); live.qpos[0]=.7; mujoco.mj_forward(model,live)
        manifest=export_mujoco_motion(model,[[0],[.1],[.2]],[0,.01,.02],{'pad':'finger'},self.root/'fk',model_identity='fixture')
        np.testing.assert_array_equal(live.qpos,[.7])
        baked=self.root/'baked.npy'
        bake_surface([[1,0,0]],manifest['actors'][0],baked,3)
        np.testing.assert_allclose(np.load(baked)[:,0,0],[1,1.1,1.2])
        invalid=np.tile(np.eye(4),(2,1,1)); invalid[0,0,0]=2
        with self.assertRaises(ValueError): validate_transforms(invalid)
        with self.assertRaises(ValueError): bake_surface([[1,0,0]],manifest['actors'][0],self.root/'short.npy',4)

    def test_stats_partial_row_is_not_progress_and_regression_is_rejected(self):
        file=self.root/'stats.csv'; file.write_bytes(b'frame,hit_cap,prescribed_hits\n0,0')
        reader=StatsReader(); self.assertEqual(reader.read(file),[])
        with file.open('ab') as out: out.write(b',0\n')
        self.assertEqual(len(reader.read(file)),1)
        with file.open('ab') as out: out.write(b'0,0,0\n')
        with self.assertRaises(ValueError): reader.read(file)

    def test_offline_evidence_cannot_bypass_freeze_or_be_an_execution_candidate(self):
        state={'revision':1,'frozen_physics':None}
        with patch('harness.workspace.Workspace') as workspace:
            workspace.return_value.read.return_value=state
            with self.assertRaisesRegex(ValueError,'frozen model'):
                authorize({'phase':'offline_evaluation','workspace':'unused','task_revision':1,
                           'claim_scope':'prescribed_motion_softbody','actor_kind':'mano',
                           'execution_mode':'offline_prescribed_motion'})
        self.assertNotIn('offline_evaluation',MODES)
        self.assertEqual(required_receipts({'profile':'physical_identification','fit_datasets':['fit']},'offline_evaluation'),
                         ['calibration','target_4d'])


class OfflineGateTests(GateFixture, unittest.TestCase):
    def offline_spec(self,actor):
        spec=self.spec('offline_evaluation')
        spec.update(claim_scope='prescribed_motion_softbody',actor_kind=actor,
                    execution_mode='offline_prescribed_motion')
        if actor=='robot':
            spec['prerequisites']['robot_setup']=file_record(self.ws.root/'prerequisites/robot_setup.json')['sha256']
        return spec

    def test_offline_evaluation_uses_frozen_physics_without_mano_execution_receipt(self):
        self.ready()
        (self.ws.root/'prerequisites/mano_replay.json').unlink()
        spec=self.offline_spec('mano')
        receipt=run_experiment(spec,self.root/'offline')
        self.assertEqual(receipt['status'],'completed',receipt['errors'])
        self.assertNotIn('mano',receipt['physics_gate']['transfer_prerequisites'])
        usage=read_json(self.root/'offline/physics_usage.json')
        self.assertEqual(usage['initial'],usage['final'])
        with self.assertRaisesRegex(ValueError,'prescribed-motion'):
            authorize(dict(spec,execution_mode='native_contact'))

    def test_robot_offline_requires_the_exact_setup(self):
        self.ready()
        spec=self.offline_spec('robot')
        authorize(spec)
        with self.assertRaisesRegex(ValueError,'setup digest'):
            authorize(dict(spec,robot_setup_digest='b'*64))
        (self.ws.root/'prerequisites/robot_setup.json').unlink()
        with self.assertRaisesRegex(ValueError,'Missing accepted robot_setup'):
            authorize(spec)


if __name__=='__main__': unittest.main()
