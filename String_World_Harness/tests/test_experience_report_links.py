import re,tempfile,json,unittest
from pathlib import Path
from h4d.experience_report import write_experience_report

class ExperienceLinksTests(unittest.TestCase):
 def test_numeric_references_resolve_to_existing_html_anchor(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);(p/'events').mkdir();(p/'events/e.json').write_text(json.dumps({'id':'e','run_id':'r','physics':{'channels':{'x':{'values':[0,1],'definition':{}}}}}))
   (p/'schemas.json').write_text(json.dumps({'schemas':[{'id':'s','name':'s','evidence':[{'numeric_refs':[{'event_id':'e','channel':'x','start_index':0,'end_index':1,'statistic':'delta','value':1}]}]}]}))
   s=Path(write_experience_report(p)['path']).read_text();ids=set(re.findall('id="([^"]+)"',s))
   self.assertTrue(all(x in ids for x in re.findall('href="#([^"]+)"',s)))
