"""Select a free NVIDIA device for a finite job. No background service."""
from __future__ import annotations

import csv
from contextlib import contextmanager, ExitStack
from dataclasses import dataclass
import fcntl
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import threading
import time

POLICIES = ('AUTO', 'CPU', 'CUDA', 'OPTIX', 'GPU')
QUERY = 'index,uuid,pci.bus_id,name,utilization.gpu,memory.used,memory.free'
FRESH_SECONDS = 30


def policy(value=None):
    mode = os.environ.get('STUDIO_DEVICE', 'AUTO') if value is None else value
    if not isinstance(mode, str) or mode.upper() not in POLICIES:
        raise ValueError('Expected AUTO, CPU, CUDA, OPTIX or GPU')
    return mode.upper()


@dataclass(frozen=True)
class Card:
    index: int
    uuid: str
    pci: str
    name: str
    busy: int
    used: int
    free: int


@dataclass(frozen=True)
class Target:
    backend: str
    card: Card | None = None
    reason: str = ''

    def describe(self):
        out = dict(backend=self.backend)
        if self.card:
            out.update(index=self.card.index, name=self.card.name, pci=self.card.pci)
        if self.reason:
            out['reason'] = self.reason
        return out

    def environment(self, base, *, blender_data=None):
        """Set one child visibility mask without changing the parent or other tasks."""
        env = dict(base, DEVICE=self.backend, STUDIO_RENDER_BACKEND=self.backend)
        env.pop('STUDIO_RENDER_PCI', None)
        if not self.card:
            env['CUDA_VISIBLE_DEVICES'] = ''
            # Blender may still initialise the NVIDIA driver before reading
            # scene settings. Reuse Studio's optional toolkit stubs only for
            # an already-selected CPU render. Leave generic commands alone.
            if self.backend=='CPU' and blender_data is not None:
                stub=Path(blender_data)/'string/virtual13/feature/cpu_only'
                search=env.get('LD_LIBRARY_PATH','').split(os.pathsep)
                if ((stub/'libcuda.so.1').is_file() and
                        not any(Path(d).name=='cpu_only' for d in search if d)):
                    env['LD_LIBRARY_PATH']=os.pathsep.join([str(stub),*(d for d in search if d)])
        else:
            # An ordinal alone can mean a different board inside CUDA.
            env.update(CUDA_DEVICE_ORDER='PCI_BUS_ID', CUDA_VISIBLE_DEVICES=self.card.uuid,
                       STUDIO_RENDER_PCI=self.card.pci)
            if 'LD_LIBRARY_PATH' in env:
                libs = env['LD_LIBRARY_PATH'].split(os.pathsep)
                env['LD_LIBRARY_PATH'] = os.pathsep.join(
                    d for d in libs if d and Path(d).name != 'cpu_only')
        return env


def parse_cards(raw):
    cards = []
    for row in csv.reader(raw.splitlines(), skipinitialspace=True):
        if len(row) != 7:
            continue
        index, uid, pci, name, busy, used, free = (s.strip() for s in row)
        if not re.fullmatch(r'GPU-[0-9a-fA-F-]{36}', uid):
            continue
        m = re.fullmatch(r'(?:0000)?([0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2})\.[0-7]', pci.lower())
        if not m or not all(t.isdecimal() for t in (index, busy, used, free)):
            continue
        cards.append(Card(int(index), uid, m[1], name, int(busy), int(used), int(free)))
    if not cards or len({c.uuid for c in cards}) != len(cards) or len({c.index for c in cards}) != len(cards):
        raise ValueError('No unambiguous GPU readings')
    return cards


def allowed(cards, mask):
    if mask is None:
        return cards
    result = []
    for token in mask.split(','):
        token = token.strip()
        if token.isdecimal():
            matches = [c for c in cards if str(c.index) == token]
        elif token.startswith('GPU-') and len(token) > 4:
            matches = [c for c in cards if c.uuid.startswith(token)]
        else:
            break
        if len(matches) != 1 or matches[0] in result:
            break
        result.append(matches[0])
    return result


def _open(path):
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    return os.fdopen(fd, 'r+')


def _lock(stream):
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        return False
    return True


def _query():
    proc = subprocess.run(['nvidia-smi', '--query-gpu='+QUERY, '--format=csv,noheader,nounits'],
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, stdin=subprocess.DEVNULL,
                          check=True, text=True, timeout=360)
    return proc.stdout


def inventory(root, cancel):
    """Share a recent reading across concurrent jobs, including slow driver startup."""
    with _open(root/'query.lock') as stream:
        while not _lock(stream):
            if cancel.wait(.25):
                raise InterruptedError('Cancelled while waiting for GPU telemetry')
        if cancel.is_set():
            raise InterruptedError('Cancelled before GPU telemetry')
        raw = stream.read()
        if raw and 0 <= time.time() - os.fstat(stream.fileno()).st_mtime < FRESH_SECONDS:
            return parse_cards(raw)
        try:
            raw = _query()
            return parse_cards(raw)
        except (OSError, subprocess.SubprocessError, ValueError):
            raw = 'unavailable'
            raise
        finally:
            stream.seek(0)
            stream.truncate()
            stream.write(raw)
            stream.flush()


def _cpu(mode, reason):
    if mode not in ('AUTO', 'CPU'):
        raise RuntimeError(f'{mode} required. {reason}')
    print(f'Studio CPU ({reason})', file=sys.stderr, flush=True)
    return Target('CPU', reason=reason)


def default_home():
    return Path(os.getenv('STUDIO_WORKSPACE') or Path(__file__).resolve().parents[4]).resolve()


@contextmanager
def reserve(mode=None, count=1, *, home=None, cancel=None):
    """At most one worker per free board. Wait if eligible boards are busy."""
    mode = policy(mode)
    mask = os.environ.get('CUDA_VISIBLE_DEVICES')
    cancel = cancel or threading.Event()
    if mode == 'CPU' or (mask is not None and mask.strip() in ('', '-1')):
        yield [_cpu(mode, 'explicit CPU mode' if mode == 'CPU' else 'GPU visibility disabled')] * count
        return
    home = Path(home or default_home()).resolve()
    folder = home/'.cache'/'string-studio'/'devices'/socket.gethostname()
    if not folder.resolve().is_relative_to(home):
        raise ValueError('GPU locks must stay in the workspace')
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    if folder.stat().st_uid != os.getuid():
        raise ValueError('Use a private GPU lock directory')
    with ExitStack() as locks:
        while not cancel.is_set():
            try:
                cards = inventory(folder, cancel)
            except InterruptedError:
                raise
            except (OSError, subprocess.SubprocessError, ValueError) as exc:
                yield [_cpu(mode, f'NVIDIA query unavailable ({type(exc).__name__})')] * count
                return
            choices = allowed(cards, mask)
            if not choices:
                yield [_cpu(mode, 'no usable GPU in the inherited visibility mask')] * count
                return
            selected = []
            for card in sorted(choices, key=lambda c: (c.busy, c.used, -c.free)):
                if card.busy > 10 or card.used > 1024 or card.free < 4096:
                    continue
                lease = _open(folder/(card.uuid+'.lock'))
                if not _lock(lease):
                    lease.close()
                    continue
                locks.enter_context(lease)
                selected.append(Target('OPTIX' if mode == 'OPTIX' else 'CUDA', card))
                if len(selected) >= min(count, max(1, len(cards)-1)):
                    break
            if selected:
                for target in selected:
                    print(f'Studio {target.backend} on GPU {target.card.index} ({target.card.name})',
                          file=sys.stderr, flush=True)
                yield selected
                return
            print('Studio waiting for a free GPU', file=sys.stderr, flush=True)
            cancel.wait(FRESH_SECONDS)
        raise InterruptedError('Cancelled while waiting for a GPU')


def gpu_error(text):
    """A failed scene or output write must remain a visible failure."""
    return any(s in text.lower() for s in (
        '@studio device error', 'cuda error', 'cuda_error_', 'cuda out of memory',
        'cuda kernel error', 'failed to load kernels', 'failed to load cuda', 'optix error',
        'optix_error_', 'no device of type', 'out of gpu memory', 'gpu out of memory',
        'failed to create cuda context', 'failed to initialize cuda', 'no cuda-capable device',
        'device lost', 'failed to allocate device memory', 'system is out of gpu memory'))


def run_command(argv, mode=None, *, home=None, resumable_blender=False):
    """Run one GPU-capable command. Only retry a known resumable Blender exporter."""
    import signal
    if not argv:
        raise ValueError('Expected a command after --')
    mode = policy(mode)
    stop = threading.Event()
    proc = None

    def forward(signum, _frame):
        stop.set()
        if proc is not None and proc.poll() is None:
            proc.send_signal(signum)

    def attempt(target):
        nonlocal proc
        data = Path(home or default_home())/'Studio' if resumable_blender else None
        env = target.environment(os.environ, blender_data=data)
        if resumable_blender:
            env['STUDIO_MANAGED_CYCLES'] = '1'
        else:
            # Leave application-specific backend arguments and program output intact.
            for key in ('DEVICE', 'STUDIO_RENDER_BACKEND', 'STUDIO_RENDER_PCI'):
                if key in os.environ:
                    env[key] = os.environ[key]
                else:
                    env.pop(key, None)
        if stop.is_set():
            raise InterruptedError('Cancelled before launching command')
        options = dict(stdout=subprocess.PIPE, stderr=subprocess.STDOUT) if resumable_blender else {}
        bad_device = False
        with subprocess.Popen(argv, env=env, **options) as proc:
            try:
                if resumable_blender:
                    for line in proc.stdout:
                        bad_device |= gpu_error(line.decode('utf8', 'replace'))
                        sys.stdout.buffer.write(line)
                        sys.stdout.buffer.flush()
                return proc.wait(), bad_device
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait()

    old = {s: signal.signal(s, forward) for s in (signal.SIGTERM, signal.SIGINT)}
    try:
        with reserve(mode, home=home, cancel=stop) as targets:
            code, bad = attempt(targets[0])
            if code and bad and mode == 'AUTO' and targets[0].card and not stop.is_set():
                print('Studio retrying remaining frames on CPU after device failure', file=sys.stderr, flush=True)
                code, _ = attempt(Target('CPU', reason='GPU render failed'))
            return code if code >= 0 else 128-code
    finally:
        for s, previous in old.items():
            signal.signal(s, previous)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', type=str.upper, choices=POLICIES)
    parser.add_argument('--resumable-blender', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    cmd = args.command[1:] if args.command[:1] == ['--'] else args.command
    sys.exit(run_command(cmd, args.device, resumable_blender=args.resumable_blender))
