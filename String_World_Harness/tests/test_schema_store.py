import copy,json,tempfile,unittest
from pathlib import Path
from h4d.io import atomic_json
from h4d.schema_store import load_schema_collection,write_schema_collection
from h4d.experience_report import write_experience_report

class SchemaStoreTests(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
  self.response={'schemas':[{'id':'first','name':'One','evidence':[]},{'id':'second','name':'Two','evidence':[]}], 'method_note':'unchanged note','unassigned_events':[], 'updates':[]}
 def tearDown(self):self.temp.cleanup()
 def test_separate_files_preserve_collection_and_generate_links(self):
  index=write_schema_collection(self.root,self.response)
  self.assertEqual(load_schema_collection(index),self.response)
  self.assertEqual(len(list((self.root/'schemas').glob('*.json'))),2)
  self.assertFalse((self.root/'schemas.json').exists())
  self.assertNotIn('schemas',json.loads((self.root/'schema-notes.json').read_text()))
  page=Path(write_experience_report(self.root)['path']).read_text()
  self.assertIn('href="schemas/first.json"',page);self.assertIn('href="schemas/second.json"',page)
 def test_invalid_schema_id_is_rejected(self):
  index=write_schema_collection(self.root,self.response);(self.root/'schemas/first.json').write_text('{}')
  with self.assertRaises(ValueError):load_schema_collection(index)
 def test_conflicting_file_does_not_publish_partial_collection(self):
  atomic_json(self.root/'schemas/second.json',{'id':'second','name':'edit'})
  with self.assertRaises(ValueError):write_schema_collection(self.root,self.response)
  self.assertFalse((self.root/'schemas/first.json').exists());self.assertFalse((self.root/'schemas.json').exists())
 def test_unsafe_and_duplicate_ids_rejected_before_write(self):
  for sid in ['../escape','/absolute','with/slash','back\\slash']:
   response=copy.deepcopy(self.response);response['schemas'][1]['id']=sid
   with self.assertRaises(ValueError):write_schema_collection(self.root,response)
  response=copy.deepcopy(self.response);response['schemas'][1]['id']='first'
  with self.assertRaises(ValueError):write_schema_collection(self.root,response)
  self.assertFalse((self.root/'schemas').exists())
 def test_legacy_aggregate_migrates_without_changing_values(self):
  atomic_json(self.root/'schemas.json',self.response)
  write_schema_collection(self.root,self.response)
  self.assertEqual(load_schema_collection(self.root/'schemas'),self.response)
 def test_empty_collection_round_trip(self):
  response={**self.response,'schemas':[]}
  self.assertEqual(load_schema_collection(write_schema_collection(self.root,response)),response)
