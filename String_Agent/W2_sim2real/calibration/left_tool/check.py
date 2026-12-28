"""Run with local Python and NumPy. Uses synthetic geometry and a historical read-only snapshot."""
import sys,unittest
from pathlib import Path
from copy import deepcopy
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from envelope import custom,shapes,analyze
from run import collect
def example():
    return dict(side='left',frame='flange',unit='mm',assembly_id='fixture-test',
        measurement_source='SYNTHETIC',full_travel_including_accessories=True,
        components=[dict(part='box1',min_mm=[-2,-3,-1],max_mm=[1,3,2]),
                    dict(part='box2',min_mm=[1,-1,1],max_mm=[4,1,6])])

class TestEnvelope(unittest.TestCase):
    def test_asymmetric_and_negative_z(self):
        a=shapes(custom(example(),'fixture-test'))
        np.testing.assert_equal(a['cuboid']['lengths_mm'],[6,6,7])
        np.testing.assert_equal(a['cuboid']['geometric_center_mm'],[1,0,2.5])
        self.assertAlmostEqual(a['z_axis_cylinder']['radius_mm'],np.sqrt(17))
        self.assertEqual(a['z_axis_cylinder']['z_interval_mm'],[-1,6])
        self.assertIsNone(a['controller_offset'])
        self.assertFalse(a['clearance_verified'])
    def test_incomplete(self):
        self.assertIsNone(custom(dict(example(),components=[]),None))
    def test_identity_units_and_scope(self):
        for k,v in [('side','right'),('assembly_id','other'),('frame','image'),('unit','m'),
                    ('measurement_source',''),('full_travel_including_accessories',False)]:
            with self.subTest(field=k),self.assertRaises(ValueError):
                custom(dict(example(),**{k:v}),'fixture-test')
    def test_bad_bounds(self):
        for lim in [[0,0,0],[np.nan,0,4],[1,float('inf'),2],[3,0,False],[2,3],[1,0,5]]:
            data=example()
            data['components'][1]['max_mm']=lim
            with self.subTest(limit=lim),self.assertRaises(ValueError):custom(data,'fixture-test')
        data=example()
        data['components'][1]['part']='box1'
        with self.assertRaises(ValueError):custom(data,'fixture-test')
    def test_translation_and_rotation(self):
        pts=custom(example(),'fixture-test')
        step=np.eye(4)
        step[:3,3]=[3,4,0]
        t=analyze(pts,[np.eye(4),step],[dict(step=1,phase='test')])
        self.assertAlmostEqual(t['peak_shift_mm'],5)
        t=analyze(pts,[np.eye(4),np.diag([-1,-1,1,1])],[dict(step=1,phase='test')])
        self.assertAlmostEqual(t['peak_shift_mm'],2*np.sqrt(17))
        with self.assertRaises(ValueError):
            analyze(pts,[np.diag([1,1,-1,1])],[dict(step=0,phase='test')])
    def test_no_promotion(self):
        r=collect()
        self.assertEqual(r['official_ros2_mesh_simulation_only']['sim_samples'],156)
        self.assertEqual(r['payload_history']['count'],25)
        self.assertIsNone(r['payload_history']['mass_kg'])
        self.assertIsNone(r['image_review']['metric_envelope_mm'])
        self.assertFalse(r['deployment_approved'] or r['motion_sent'] or r['settings_changed'])
        self.assertEqual(r['test_cases']['recorded_gaps']['stop_reason'],'stale')
if __name__=='__main__':unittest.main()
