import copy,json,tempfile,unittest
from pathlib import Path
from harness.io import atomic_json
from harness.schema_commands import prepare_schema_input,save_schema_response
from harness.schema_store import load_schema_collection

class SchemaCommandsTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)
  self.event={'id':'e1','run_id':'trial','object_id':'synthetic','physics':{'sample_indices_inclusive':[4,6],'channels':{'load':{'values':[1,None,3]}}}}
  self.ep=self.root/'event.json';atomic_json(self.ep,self.event)
  self.response={'schemas':[{'id':'s1','name':'candidate','status':'candidate_experience','physical_context':{'interaction':'synthetic','roles':[],'physical_conditions':[]},'diagnostic_requirements':[{'quantity':'load','why_it_matters':'synthetic','evidence_ids':['support']}],'experience':[{'statement':'synthetic','epistemic':'observed_relation','evidence_ids':['support']}],'use_guidance':[{'purpose':'diagnose','guidance':'synthetic','when_insufficient':'synthetic'}],'evidence':[{'id':'support','role':'support','observation':'synthetic','numeric_refs':[{'event_id':'e1','channel':'load','start_index':4,'end_index':4,'statistic':'first','value':1}],'fact_refs':[]}],'boundaries':{'observed_scope':'synthetic','transfer_hypothesis':'unverified','unknowns':[]}}],'unassigned_events':[],'updates':[],'method_note':'synthetic only'}
  self.rp=self.root/'response.json';atomic_json(self.rp,self.response);self.analysis=self.root/'analysis';prepare_schema_input([self.ep],self.analysis)
 def tearDown(self):self.tmp.cleanup()
 def test_round_trip_in_asset_and_repeat(self):
  for _ in range(2):
   r=save_schema_response(self.analysis,self.rp,self.root/'asset');self.assertEqual(r['status'],'saved_candidate_experience');self.assertFalse(r['semantic_adoption'])
  self.assertEqual(json.loads((self.root/'asset/experience/events/e1.json').read_text()),self.event)
  output=self.root/'asset/experience'
  self.assertFalse((output/'schemas.json').exists())
  self.assertEqual(json.loads((output/'schemas/s1.json').read_text()),self.response['schemas'][0])
  self.assertEqual(load_schema_collection(output/'schemas'),self.response)
 def test_tampered_source_is_rejected(self):
  self.ep.write_text('{}')
  with self.assertRaises(ValueError):save_schema_response(self.analysis,self.rp,self.root/'asset')
  self.assertFalse((self.root/'asset').exists())
 def test_null_evidence_and_bad_number_rejected_before_write(self):
  for changes in [{'start_index':5,'end_index':5,'value':0},{'value':7},{'start_index':3}]:
   d=copy.deepcopy(self.response);d['schemas'][0]['evidence'][0]['numeric_refs'][0].update(changes);atomic_json(self.rp,d)
   with self.assertRaises(ValueError):save_schema_response(self.analysis,self.rp,self.root/'asset')
  self.assertFalse((self.root/'asset').exists())
 def test_invalid_fact_link_and_unknown_field_rejected(self):
  d=copy.deepcopy(self.response);d['schemas'][0]['evidence'][0]['fact_refs']=['missing'];atomic_json(self.rp,d)
  with self.assertRaises(ValueError):save_schema_response(self.analysis,self.rp,self.root/'asset')
  d=copy.deepcopy(self.response);d['adopted']=True;atomic_json(self.rp,d)
  with self.assertRaises(ValueError):save_schema_response(self.analysis,self.rp,self.root/'asset')
 def test_no_overwriting_existing_candidate(self):
  save_schema_response(self.analysis,self.rp,self.root/'asset');d=copy.deepcopy(self.response);d['method_note']='different';atomic_json(self.rp,d)
  with self.assertRaises(ValueError):save_schema_response(self.analysis,self.rp,self.root/'asset')

 def test_unknown_role_binding_is_rejected(self):
  d=copy.deepcopy(self.response);d['schemas'][0]['physical_context']['roles']=[{'role':'gripper','meaning':'synthetic','bindings':[{'run_id':'another','participant':'unknown'}]}];atomic_json(self.rp,d)
  with self.assertRaises(ValueError):save_schema_response(self.analysis,self.rp,self.root/'asset')
  self.assertFalse((self.root/'asset').exists())

 def test_directory_prior_freezes_every_schema(self):
  save_schema_response(self.analysis,self.rp,self.root/'asset')
  prior=self.root/'asset/experience/schemas';other=self.root/'second'
  prepare_schema_input([self.ep],other,prior_path=prior)
  self.assertEqual(json.loads((other/'input.json').read_text())['prior_schemas'],self.response['schemas'])
  schema=prior/'s1.json';schema.write_text('{}')
  with self.assertRaises(ValueError):save_schema_response(other,self.rp,self.root/'next-asset')

 def test_one_schema_file_can_be_prior_input(self):
  save_schema_response(self.analysis,self.rp,self.root/'asset')
  other=self.root/'second';prepare_schema_input([self.ep],other,prior_path=self.root/'asset/experience/schemas/s1.json')
  self.assertEqual(json.loads((other/'input.json').read_text())['prior_schemas'],self.response['schemas'])
