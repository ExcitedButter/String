import copy, math, struct, sys, unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parent))
import left_feedback as lf

class Feedback(unittest.TestCase):
    def setUp(self):
        row=dict(robot_type=9,axes=6,firmware='v2.7.1',state=2,mode=1,joints_rad=[.1]*6,
                 diagnostics=dict(report_bytes=574))
        self.data=dict(source_ip=lf.EXPECTED['ip'],port=30002,hardware_commands=False,
                       reports_per_arm=3,arms={'left':[copy.deepcopy(row) for _ in range(3)]})
        self.meta=dict(host=lf.EXPECTED['ip'],port=30000,tcp_application_bytes_sent=0,
                       observed_sizes=[784]*3,started_at='synthetic')
        self.raw=bytearray(784*3)
        for i in range(3):
            struct.pack_into('>IQB',self.raw,784*i,784,1000000+i*4000,0x12)
            struct.pack_into('<6f',self.raw,784*i+116,*[.1]*6)
    def check(self):
        return lf.interpret(self.data,self.meta,self.raw)
    def test_headers_only(self):
        result=lf.interpret(self.data,self.meta)
        self.assertEqual(result['device_fields'],'payload_not_saved')
        self.assertFalse(result['meets_documented_30000_version'])
    def test_empty_data(self):
        r=self.check()
        self.assertEqual(r['device_fields'],'no_device_reported')
        self.assertIsNone(r['physical_gap_mm'])
        self.assertEqual(r['controller_median_step_us'],4000)
    def test_data_is_not_grip_confirmation(self):
        for i in range(3):
            struct.pack_into('>BBhhh',self.raw,784*i+736,1,2,42,-15,200)
        r=self.check()
        self.assertEqual(r['last_raw']['speed'],-15)
        self.assertIsNone(r['contact_confirmed'])
        self.assertIsNone(r['physical_gap_mm'])
        self.assertFalse(r['configuration_written'] or r['motion_sent'])
    def test_bad_size_and_clock(self):
        for off,value in [(0,785),(784+4,0)]:
            b=self.raw.copy()
            struct.pack_into('>I' if off==0 else '>Q',b,off,value)
            with self.assertRaises(ValueError): lf.interpret(self.data,self.meta,b)
        with self.assertRaises(ValueError):lf.interpret(self.data,self.meta,self.raw[:-1])
    def test_invalid_joints(self):
        struct.pack_into('<f',self.raw,116,math.nan)
        with self.assertRaises(ValueError):self.check()
    def test_conflicting_data(self):
        struct.pack_into('<f',self.raw,116,1.2)
        self.assertEqual(self.check()['device_fields'],'inconsistent_stationary_comparison')
    def test_wrong_machine(self):
        self.meta['host']='192.0.2.14'
        with self.assertRaises(ValueError):self.check()
    def test_version_threshold(self):
        for row in self.data['arms']['left']:row['firmware']='v2.7.101'
        self.assertTrue(self.check()['meets_documented_30000_version'])
    def test_no_network_over_tunnel(self):
        with patch.object(lf.subprocess,'run') as run,patch.object(lf.socket,'create_connection') as connect:
            run.return_value.stdout='interface: utun8\n'
            with self.assertRaises(ValueError):lf.direct_route()
            connect.assert_not_called()
if __name__=='__main__':unittest.main()
