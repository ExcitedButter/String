"""Exercise GPU leases, visibility, fallbacks and cancellation without using a driver."""
from contextlib import redirect_stderr, redirect_stdout
from io import BytesIO, StringIO
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from Rendering.harness.studio import cycles_device, devices


def sample(index, load=0, used=20, free=80000):
    uid = f'GPU-{index:08x}-1234-5678-aabb-123456789abc'
    return f'{index}, {uid}, 00000000:{index+10:02X}:00.0, NVIDIA H100, {load}, {used}, {free}\n'


class Devices(unittest.TestCase):
    def setUp(self):
        self.log = StringIO()
        self.enterContext(redirect_stderr(self.log))
        root = self.enterContext(tempfile.TemporaryDirectory())
        self.home = Path(root)
        self.enterContext(patch.dict(os.environ))
        for k in ('STUDIO_DEVICE', 'CUDA_VISIBLE_DEVICES', 'STUDIO_RENDER_BACKEND', 'STUDIO_RENDER_PCI'):
            os.environ.pop(k, None)
        self.query = self.enterContext(patch.object(devices, '_query', return_value=sample(0)+sample(1)+sample(2)))

    def reserve(self, mode=None, count=1, cancel=None):
        return devices.reserve(mode, count=count, home=self.home, cancel=cancel)

    def test_visibility(self):
        cards = devices.parse_cards(self.query.return_value)
        self.assertEqual(cards[0].pci, '0000:0a:00')
        self.assertEqual(devices.allowed(cards, None), cards)
        self.assertEqual(devices.allowed(cards, '2,0'), [cards[2],cards[0]])
        self.assertEqual(devices.allowed(cards, cards[1].uuid[:15]), [cards[1]])
        self.assertEqual(devices.allowed(cards, 'GPU-0000'), [])
        for key in ('', '-1', '99', 'MIG-1234', '0,0,2', '2,-1,0'):
            with self.subTest(mask=key):
                result = devices.allowed(cards, key)
                self.assertLessEqual(len(result), 1)
                if result:self.assertEqual(result[0].index, int(key[0]))
        for malformed in ('', 'unsupported', sample(0)+sample(0), sample(1,'N/A')):
            with self.assertRaises(ValueError):
                devices.parse_cards(malformed)

    def test_child_environment(self):
        before = dict(CUDA_VISIBLE_DEVICES='1',LD_LIBRARY_PATH='/lib:/work/cpu_only:/x')
        os.environ.update(before)
        with self.reserve('gpu', 4) as targets:
            target, = targets
            self.assertEqual(target.card.index, 1)
            child = target.environment(before)
            self.assertEqual(child['CUDA_VISIBLE_DEVICES'], target.card.uuid)
            self.assertEqual(child['STUDIO_RENDER_BACKEND'], 'CUDA')
            self.assertEqual(child['STUDIO_RENDER_PCI'], '0000:0b:00')
            self.assertEqual(child['LD_LIBRARY_PATH'],'/lib:/x')
            self.assertEqual(os.environ['CUDA_VISIBLE_DEVICES'], '1')
            self.assertEqual(before['CUDA_VISIBLE_DEVICES'],'1')
            cpu = devices.Target('CPU').environment(child)
            self.assertNotIn('STUDIO_RENDER_PCI',cpu)
            self.assertEqual(cpu['CUDA_VISIBLE_DEVICES'],'')

    def test_cpu_blender_only_skips_driver_probe(self):
        data=self.home/'Studio'
        cpu=devices.Target('CPU')
        base={'LD_LIBRARY_PATH':'/lib:/x','CUDA_VISIBLE_DEVICES':'0'}
        self.assertEqual(cpu.environment(base,blender_data=data)['LD_LIBRARY_PATH'],'/lib:/x')
        stub=data/'string/virtual13/feature/cpu_only'
        stub.mkdir(parents=True)
        (stub/'libcuda.so.1').touch()
        child=cpu.environment(base,blender_data=data)
        self.assertEqual(child['LD_LIBRARY_PATH'],str(stub)+':/lib:/x')
        self.assertEqual(child['CUDA_VISIBLE_DEVICES'],'')
        self.assertEqual(cpu.environment(child,blender_data=data),child)
        self.assertEqual(cpu.environment(base)['LD_LIBRARY_PATH'],'/lib:/x')
        self.assertEqual(base['CUDA_VISIBLE_DEVICES'],'0')
        with self.reserve('CUDA') as selected:
            gpu=selected[0].environment(child,blender_data=data)
            self.assertEqual(gpu['LD_LIBRARY_PATH'],'/lib:/x')
            self.assertEqual(gpu['CUDA_VISIBLE_DEVICES'],selected[0].card.uuid)

    def test_separate_leases_and_shared_inventory(self):
        with self.reserve('AUTO',1) as first:
            with self.reserve('OPTIX',10) as second:
                self.assertTrue(all(t.backend=='OPTIX' for t in second))
                self.assertEqual(len({t.card.index for t in first+second}),3)
                self.assertFalse(set(first)&set(second))
            with self.reserve('CUDA',1) as another:
                self.assertEqual(another[0].card,second[0].card)
        with self.reserve('CUDA',10) as many:
            self.assertEqual(many[0].card, first[0].card)
            self.assertEqual(len(many),2)
        self.query.assert_called_once_with()

    def test_stale_cache_and_filtered_choice(self):
        self.query.return_value=sample(0,12)+sample(1,used=2000)+sample(2,free=3000)+sample(3,2)
        with self.reserve() as selected:
            self.assertEqual([t.card.index for t in selected],[3])
        cache=self.home/'.cache/string-studio/devices'/socket.gethostname()/'query.lock'
        os.utime(cache,(1,1))
        self.query.return_value=sample(2)
        with self.reserve() as selected:
            self.assertEqual(selected[0].card.index,2)
        self.assertEqual(self.query.call_count,2)

    def test_no_probe_when_disabled(self):
        for mask in ('','-1'):
            os.environ['CUDA_VISIBLE_DEVICES']=mask
            with self.reserve(count=2) as selected:
                self.assertEqual([t.backend for t in selected],['CPU','CPU'])
            for mode in ('CUDA','GPU','OPTIX'):
                with self.assertRaises(RuntimeError),self.reserve(mode):pass
        del os.environ['CUDA_VISIBLE_DEVICES']
        with self.reserve('CPU') as selected:self.assertIsNone(selected[0].card)
        self.query.assert_not_called()
        with self.assertRaises(ValueError),self.reserve('unknown'):pass

    def test_probe_failure_is_cached_and_explicit_device_stays_strict(self):
        self.query.side_effect=subprocess.TimeoutExpired('nvidia-smi',360)
        with self.reserve('AUTO') as targets:
            self.assertEqual(targets[0].backend,'CPU')
        with self.assertRaises(RuntimeError),self.reserve('CUDA'):pass
        self.assertEqual(self.query.call_count,1)

    def test_cancel_wait_no_background_thread(self):
        self.query.return_value=sample(0,95)
        event=threading.Event()
        with patch.object(event,'wait',side_effect=lambda n:event.set()):
            with self.assertRaises(InterruptedError),self.reserve(cancel=event):pass
        self.assertIn('waiting for a free GPU',self.log.getvalue())

    def test_retry_only_explicit_gpu_error_on_resumable_auto(self):
        code=('import os,sys; print("CUDA error: device lost"); '
              'sys.exit(6 if os.environ.get("CUDA_VISIBLE_DEVICES") else 0)')
        with redirect_stdout(SimpleNamespace(buffer=BytesIO())):
            def run(cmd,mode='AUTO'):
                return devices.run_command([sys.executable,'-B','-c',cmd],mode,home=self.home,resumable_blender=True)
            self.assertEqual(run(code),0)
            self.assertEqual(run(code,'CUDA'),6)
            self.assertEqual(run(code.replace('CUDA error: device lost','output path is missing')),6)
        self.assertEqual(self.log.getvalue().count('retrying remaining frames'),1)

    def test_cycles_pci_binding(self):
        card,=devices.parse_cards(sample(0))
        def entry(kind,bus):
            return SimpleNamespace(type=kind,id=kind+'_NVIDIA_'+bus,name='H100',use=True)
        pool=[entry('CPU','cpu'),entry('CUDA',card.pci),entry('CUDA','0000:99:00'),entry('OPTIX',card.pci)]
        prefs=SimpleNamespace(devices=pool,get_devices_for_type=lambda t:pool)
        context=SimpleNamespace(preferences=SimpleNamespace(addons={'cycles':SimpleNamespace(preferences=prefs)}))
        scene=SimpleNamespace(render=SimpleNamespace(),cycles=SimpleNamespace(denoising_use_gpu=True))
        with patch.dict(sys.modules,{'bpy':SimpleNamespace(context=context)}),redirect_stdout(StringIO()):
            for backend in ('CUDA','OPTIX'):
                self.assertEqual(cycles_device.configure(scene,backend,card.pci),backend)
                self.assertEqual([x.type for x in pool if x.use],[backend])
                self.assertEqual(scene.cycles.device,'GPU')
            with self.assertRaises(RuntimeError):cycles_device.configure(scene,'CUDA','0000:ee:00')
            pool.append(entry('CUDA',card.pci))
            with self.assertRaises(RuntimeError):cycles_device.configure(scene,'CUDA',card.pci)
            cycles_device.configure(scene,'CPU')
            self.assertFalse(scene.cycles.denoising_use_gpu)
            self.assertEqual(scene.cycles.device,'CPU')


if __name__ == '__main__':
    unittest.main()
