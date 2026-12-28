from pathlib import Path
import sys,unittest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from review import decide, arm_summary
from vision import rack_box, recurring
import numpy as np

class TestReview(unittest.TestCase):
    def test_rack(self):
        frame=np.zeros((800,1280,3),np.uint8)
        frame[:60,100:268,2]=220
        self.assertIsNone(rack_box(frame,'a'))
        frame[330:390,635:803,2]=220
        self.assertEqual(rack_box(frame,'a'),[635,330,168,60])
        self.assertIsNone(rack_box(frame,'b'))

    def test_single_contrast_or_few_frames(self):
        single=[[10,10,6,4,105]]
        combo=single+[[11,10,7,4,130]]
        self.assertEqual(recurring([single]*12),[])
        self.assertEqual(recurring([combo]*2+[[]]*8),[])
        self.assertEqual(recurring([combo]*9+[[]])[0]['repeat_frames'],9)

    def test_never_infer_tube_or_actuation(self):
        arms={k:dict(last={'mode':0},issues=[]) for k in ['left','right']}
        scene={'rack_regions':{},'main_view_loops':[]}
        self.assertEqual(decide(scene,arms,{})['next_evidence'],'recheck_rack_views')
        scene['rack_regions']={c:{'total':10,'detections':10} for c in 'abd'}
        self.assertEqual(decide(scene,arms,{})['next_evidence'],'obtain_more_detail')
        scene['main_view_loops']=[{'repeat_frames':10}]
        result=decide(scene,arms,{})
        self.assertEqual(result['next_evidence'],'review_individual_tube_identity')
        self.assertIsNone(result['selected_tube'])
        self.assertFalse(result['hardware_commands'] or result['deployment_approved'])

    def test_reject_incomplete_or_active_report(self):
        for active,ids in [(False,['left']),(True,['left','right'])]:
            with self.assertRaises(ValueError):
                arm_summary(dict(hardware_commands=active,port=30002,arms={k:[] for k in ids}))

if __name__=='__main__': unittest.main()
