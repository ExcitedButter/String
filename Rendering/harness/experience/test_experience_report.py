import json,tempfile,unittest
from pathlib import Path
from Rendering.harness.experience.report import write_experience_report

class ExperienceReportTests(unittest.TestCase):
 def test_report_preserves_log_and_handles_nulls_and_html(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);(p/'events').mkdir();ep=p/'events/e1.json'
   ep.write_text(json.dumps({'id':'e1','run_id':'<script>','physics':{'sample_indices_inclusive':[0,3],'channels':{'force':{'values':[1,None,4,2],'definition':{'unit':'N','meaning':'actual <load>'}}}}}))
   before=ep.read_bytes();result=write_experience_report(p);s=Path(result['path']).read_text()
   self.assertEqual(ep.read_bytes(),before);self.assertIn('&lt;script&gt;',s);self.assertNotIn('<script>',s)
   self.assertIn('<svg',s);self.assertIn('3/4 finite samples',s);self.assertNotIn('href="schemas.json"',s)
 def test_schema_evidence_links_point_to_channel_plot(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);(p/'events').mkdir();(p/'events/e1.json').write_text(json.dumps({'id':'e1','run_id':'r','physics':{'channels':{'load':{'values':[3],'definition':{'unit':'N'}}}}}))
   (p/'schemas.json').write_text(json.dumps({'schemas':[{'id':'s','name':'Example','evidence':[{'numeric_refs':[{'event_id':'e1','channel':'load','start_index':0,'end_index':0,'statistic':'first','value':3}]}]}]}))
   result=write_experience_report(p);s=Path(result['path']).read_text();self.assertEqual(result['schemas'],1);self.assertIn('first = 3',s)
