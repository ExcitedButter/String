"""Synthetic local tests only. No device or real recording access."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import inspect_vk_mcap as audit
from mcap.writer import Writer,CompressionType
import capnp

schema = capnp.load(str(audit.SCHEMA), imports=[str(audit.SCHEMA.parent), str(Path(capnp.__file__).resolve().parent.parent)])


def image(fx=None, idx=2, stream='test', zero_ds=False, extrinsic=None):
    m = schema.Image.new_message(width=640, height=480, sensorIdx=idx, streamName=stream)
    if fx is not None:
        intr=m.init('intrinsic')
        intr.rectified=True
        intr.lastModified=12
        for key, coefficients in audit.OPTICS.items():
            model = intr.init(key)
            base = model.init('pinhole') if coefficients else model
            if zero_ds and key == 'ds':
                continue
            base.fx,base.fy,base.cx,base.cy=fx,410,319.5,241
            for name in coefficients:
                setattr(model,name,0.125)
    if extrinsic is not None:
        ext = m.init('extrinsic')
        ext.lastModified = 12345678
        for key, (x, w) in extrinsic.items():
            frame = ext.init(key)
            frame.init('position').x = x
            frame.init('orientation').w = w
    return m.to_bytes()


class Synthetic(unittest.TestCase):
    def review(self, samples, mode=CompressionType.ZSTD, name='Image', codec='capnproto', broken=False,
               topic='test/optic', profile=''):
        with TemporaryDirectory() as temp:
            path=Path(temp)/'test.mcap'
            with path.open('wb') as file:
                w=Writer(file,compression=mode,enable_data_crcs=True)
                w.start(profile=profile)
                sid=w.register_schema(name,codec,b'') if name else 0
                ch=w.register_channel(topic,codec,sid)
                other=w.register_channel('test/no_messages', 'misc',0)
                w.add_message(other,0,b'hidden_unique_placeholder',0)
                for i,value in enumerate(samples):
                    w.add_message(ch,i,value,i)
                w.finish()
            if broken:
                path.write_bytes(path.read_bytes()[:-3])
            r=audit.inspect(path)
            self.assertNotIn('hidden_unique_placeholder',json.dumps(r))
            self.assertFalse(r['deployment_approved'] or r['hardware_commands'])
            self.assertEqual(r['messages'],1+len(samples))
            return r,next(x for x in r['channels'] if x['topic']==topic)

    def test_ok(self):
        for mode in (CompressionType.NONE,CompressionType.ZSTD,CompressionType.LZ4):
            with self.subTest(mode=mode):
                r,c=self.review([image(400)]*2,mode)
                self.assertEqual(r['status'],'needs_review')
                self.assertEqual(c['channel_evidence'],'declared_schema')
                self.assertTrue(c['consistent_across_frames'])
                m=c['variants'][0]['metadata']
                self.assertEqual(m['models']['ds']['pinhole']['fx'],400)
                self.assertEqual(set(m['models']),set(audit.OPTICS))
                self.assertEqual((m['sensorIdx'],m['streamName'],m['rectified']),(2,'test',True))

    def test_no_schema_visualkit(self):
        msg = image(400, zero_ds=True, extrinsic={'bodyFrame':(0.01, 1), 'imuFrame':(-0.02, -1)})
        for topic in ('S0/cama','S0/camb','S0/camc','S0/camd'):
            with self.subTest(topic=topic):
                r,c = self.review([msg]*2, profile='VisualKit', name=None,
                                  codec='capnp::Image', topic=topic)
                self.assertEqual(r['profile'],'VisualKit')
                self.assertEqual(c['channel_evidence'],'visualkit_profile_topic_encoding')
                self.assertFalse(c['declared_capnp_image'])
                self.assertEqual(r['candidate_channel_ids'], [c['channel_id']])
                m = c['variants'][0]['metadata']
                self.assertEqual(m['model_issues'],{'ds':'all_zero'})
                self.assertEqual(set(m['models']),{'pinhole', 'kb4'})
                self.assertEqual(m['calibration_timestamp_ns'],12)
                ext = m['camera_internal_extrinsic']
                self.assertEqual(ext['calibration_timestamp_ns'],12345678)
                self.assertEqual(ext['bodyFrame']['position']['x'],0.01)
                self.assertEqual(ext['imuFrame']['orientation']['w'],-1)
                self.assertFalse(ext['issues'])

    def test_no_schema_strict(self):
        options = dict(profile='VisualKit', topic='S0/cama', codec='capnp::Image', name=None)
        for change in [dict(profile='visualkit'),dict(profile=''),dict(topic='S0/came'),
                       dict(topic='S1/cama'),dict(topic='/S0/cama'),dict(codec='capnp::image'),
                       dict(codec='capnp'),dict(name='Image')]:
            with self.subTest(**change):
                r,c = self.review([image(400)]*2, **(options | change))
                self.assertIsNone(c['channel_evidence'])
                self.assertFalse(c['variants'])
                self.assertFalse(r['candidate_channel_ids'])

    def test_internal_frames_filtered(self):
        for pose,issue in [((0, 0),'nonunit_quaternion'), ((0, float('nan')),'nonfinite_value'),
                           ((1e8, 1),'position_outside_report_limit')]:
            msg=image(400,extrinsic={'imuFrame':pose})
            r,c=self.review([msg]*2)
            json.dumps(r,allow_nan=False)
            ext=c['variants'][0]['metadata']['camera_internal_extrinsic']
            self.assertEqual(ext['issues'], dict(bodyFrame='absent',imuFrame=issue))
            self.assertIsNone(ext['imuFrame'])
            self.assertTrue(r['candidate_channel_ids'])

    def test_reject_unsafe(self):
        for name,codec in [('ObstacleImage','capnproto'),('Image','json')]:
            r,c=self.review([image(400)]*2, name=name,codec=codec)
            self.assertEqual(r['status'],'incomplete')
            self.assertFalse(c['declared_capnp_image'])
            self.assertFalse(c['variants'])

    def test_incomplete(self):
        for samples in [[],[image(400)],[image()]*2,[image(400),image(419)],
                        [image(400),image(400,idx=1)],[image(float('inf'))]*2,
                        [image(400),b'bad'], [image(400,stream='')]*3]:
            r,_=self.review(samples)
            self.assertEqual(r['candidate_channel_ids'],[])
    def test_truncated(self):
        with self.assertRaises(ValueError):
            self.review([image()],broken=True)


if __name__=='__main__':
    unittest.main()
