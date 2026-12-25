import re,tempfile,json,unittest
from pathlib import Path
from Rendering.harness.experience.report import write_experience_report

class ExperienceLinksTests(unittest.TestCase):
 def test_numeric_references_resolve_to_existing_html_anchor(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);(p/'events').mkdir();(p/'events/e.json').write_text(json.dumps({'id':'e','run_id':'r','physics':{'channels':{'x':{'values':[0,1],'definition':{}}}}}))
   (p/'schemas.json').write_text(json.dumps({'schemas':[{'id':'s','name':'s','evidence':[{'numeric_refs':[{'event_id':'e','channel':'x','start_index':0,'end_index':1,'statistic':'delta','value':1}]}]}]}))
   s=Path(write_experience_report(p)['path']).read_text();ids=set(re.findall('id="([^"]+)"',s))
   self.assertTrue(all(x in ids for x in re.findall('href="#([^"]+)"',s)))
 def test_schema_links(self):
  from harness.schema_store import write_schema_collection
  response={'schemas':[{'id':'first','name':'One','evidence':[]},{'id':'second','name':'Two','evidence':[]}], 'method_note':'unchanged note','unassigned_events':[], 'updates':[]}
  with tempfile.TemporaryDirectory() as tmp:
   write_schema_collection(Path(tmp),response)
   page=Path(write_experience_report(Path(tmp))['path']).read_text()
   self.assertIn('href="schemas/first.json"',page)
   self.assertIn('href="schemas/second.json"',page)
