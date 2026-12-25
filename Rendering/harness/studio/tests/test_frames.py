"""Check local frame plans, collision prevention, integrity and exact resume counts."""
import json
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
import zlib
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import frames

def chunk(name, value):
    return struct.pack('>I',len(value)) + name + value + struct.pack('>I',zlib.crc32(name+value))

def black():
    header = struct.pack('>IIBBBBB',18,16,8,2,0,0,0)
    return (b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',header)+chunk(b'IDAT',zlib.compress(bytes(16*55)))+chunk(b'IEND',b''))

class FrameTests(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder=Path(temp.name)
        self.scene=self.folder/'test.blend'
        self.scene.write_bytes(b'illustration')
        self.out=self.folder/'frames'
        self.out.mkdir()
        self.file=self.out/'main_0005.png'
        self.config=self.folder/'test.json'
        self.marker=self.folder/'progress.json'
        self.spec=dict(version=1,scene=self.scene.name,task='.',output='frames',
                       workers=[dict(threads=1)],views=[dict(camera='main',width=18,height=16,
                                                            samples=2,first=5,last=5)])

    def export(self,**flags):
        self.config.write_text(json.dumps(self.spec))
        return frames.export(self.config,self.folder,'disabled',**flags)

    def test_read(self):
        result=self.export(verify_only=True)
        self.assertEqual(result['frames'],1)
        self.assertFalse(self.marker.exists())
        self.assertEqual(list(self.out.iterdir()),[])

    def test_crc(self):
        data=black()
        self.file.write_bytes(data)
        self.assertTrue(frames.complete(self.file,18,16))
        self.assertFalse(frames.complete(self.file,16,16))
        self.assertFalse(frames.complete(self.file,18,15))
        for invalid in (data[:-2],data[5:],data[:42]+bytes([data[42]^1])+data[43:],data+b'tail'):
            self.file.write_bytes(invalid)
            self.assertFalse(frames.complete(self.file,18,16))

    def test_range(self):
        for change in ({'camera':'../escape'},{'frames':[2,2]},{'samples':0},{'last':4},{'width':True}):
            before=self.spec['views'][0].copy()
            self.spec['views'][0].update(change)
            with self.assertRaises(ValueError):self.export(verify_only=True)
            self.spec['views'][0]=before

    def test_version(self):
        for key in list(self.spec):
            val=self.spec.pop(key)
            with self.assertRaises(ValueError):self.export(verify_only=True)
            self.spec[key]=val

    def test_workers(self):
        for worker in ({'threads':1,'cpus':[-1]},{'threads':0},{'threads':1,'nice':21},{'threads':1,'idle':'no'}):
            self.spec['workers']=[worker]
            with self.assertRaises(ValueError):self.export(verify_only=True)

    def test_paths(self):
        for change in ({'scene':'../test.blend'},{'output':'..'},{'marker':'test.json'},{'marker':'../progress.json'}):
            before=self.spec.copy()
            self.spec.update(change)
            with self.assertRaises(ValueError):self.export(verify_only=True)
            self.spec=before
        self.file.symlink_to(self.scene)
        with self.assertRaises(ValueError):self.export(adopt=True)

    def test_adopt(self):
        self.file.write_bytes(black())
        with self.assertRaises(ValueError):self.export()
        self.assertEqual(self.export(adopt=True)['reused'],1)
        self.assertEqual(self.export()['done'],1)
        self.assertFalse(self.marker.exists())
        self.scene.write_bytes(b'an edit')
        with self.assertRaises(ValueError):self.export(adopt=True)

    def test_cache_invalidates(self):
        cache=self.folder/'points.pc2'
        cache.write_bytes(b'one')
        self.spec.update(caches=[cache.name])
        self.file.write_bytes(black())
        self.export(adopt=True)
        cache.write_bytes(b'two')
        with self.assertRaises(ValueError):self.export(adopt=True)

    def test_active(self):
        self.marker.write_text(json.dumps({'pid':os.getpid()}))
        with self.assertRaises(ValueError):self.export()
        self.assertEqual(json.loads(self.marker.read_text())['pid'],os.getpid())

    def test_errors(self):
        with patch.object(frames.sp,'Popen',side_effect=OSError('failed to start')):
            with self.assertRaises(OSError):self.export()
        self.assertFalse(self.marker.exists())

    def test_lock(self):
        with frames.exclusive(self.out/'.studio.lock'):
            with self.assertRaises(ValueError):self.export()

if __name__=='__main__':
    unittest.main()
