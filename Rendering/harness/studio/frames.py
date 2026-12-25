"""Finite Cycles jobs. Each worker keeps a loaded scene across frames."""
from __future__ import annotations
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import fcntl
import hashlib
import json
import os
import re
import struct
import zlib
import sys
import signal
from contextlib import contextmanager
import subprocess as sp
import threading
import time
if __package__:
    from . import devices
else:
    import devices


class DeviceError(RuntimeError):
    pass


def integer(x, minimum, maximum, label):
    if type(x) is not int or x < minimum or x > maximum:
        raise ValueError(f'{label} must be in {minimum}..{maximum}')
    return x


def under(home, directory, name):
    dest = (directory / name).resolve()
    if not dest.is_relative_to(home.resolve()):
        raise ValueError('Keep render data in the workspace')
    return dest


def digest(path):
    sha = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(2**20), b''):
            sha.update(chunk)
    return sha.hexdigest()


def valid_chunks(f):
    f.seek(8)
    found=False
    while True:
        header=f.read(8)
        if len(header)!=8:
            return False
        size, tag=struct.unpack('>I4s',header)
        if size>2**27:
            return False
        data=f.read(size)
        if len(data)!=size or f.read(4)!=struct.pack('>I',zlib.crc32(data,zlib.crc32(tag))):
            return False
        if tag==b'IDAT':
            found=True
        if tag==b'IEND':
            return size==0 and found and not f.read(1)


def complete(path, w, h, *, verify=True):
    try:
        if path.is_symlink():
            return False
        with path.open('rb') as f:
            head=f.read(29)
            if len(head)!=29 or head[:16]!=b'\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR':
                return False
            if struct.unpack('>IIBB',head[16:26]) != (w,h,8,2):
                return False
            f.seek(-12,2)
            return f.read()==b'\0\0\0\0IEND\xaeB\x60\x82' and (not verify or valid_chunks(f))
    except (OSError,ValueError):
        return False


def read_plan(config, home):
    try:
        return _parse(config, home)
    except (KeyError, TypeError, AttributeError) as exc:
        raise ValueError(f'Invalid Studio frame job field {exc}') from None


def _parse(config, home):
    spec=json.loads(config.read_text())
    if not isinstance(spec,dict) or type(spec.get('version')) is not int or spec['version']!=1:
        raise ValueError('Choose a Studio v1 frame job')
    def resolve(name):return under(home,config.parent,name)
    blend=resolve(spec['scene'])
    target=resolve(spec['output'])
    root=resolve(spec['task'])
    marker=resolve(spec['marker']) if spec.get('marker') else target.parent/'progress.json'
    if blend.suffix!='.blend' or not blend.is_file() or not root.is_dir():
        raise ValueError('Expected an existing task directory and a .blend scene')
    if marker.name not in {'progress.json','.progress.json'} or not marker.parent.is_dir():
        raise ValueError('Provide a progress.json path in an existing directory')
    if not marker.is_relative_to(home.resolve()) or marker.is_symlink() or marker==config:
        raise ValueError('Keep a dedicated progress path within the workspace')
    workers=[]
    cpus=set(os.sched_getaffinity(0))
    for w in spec['workers']:
        affinity=w.get('cpus',sorted(cpus))
        if not isinstance(affinity,list) or not affinity or any(type(i)is not int for i in affinity) or not set(affinity)<=cpus or type(w.get('idle',False)) is not bool:
            raise ValueError('Requested processor set unavailable')
        count=integer(w['threads'],1,len(set(affinity)),'threads')
        workers.append(dict(threads=count,cpus=sorted(set(affinity)),nice=integer(w.get('nice',15),0,19,'nice'),idle=bool(w.get('idle',False))))
    if not 1<=len(workers)<=len(cpus):
        raise ValueError('Specify one or more worker slots')
    rows=[];ids=set()
    cameras=set()
    for v in spec['views']:
        name=v['camera']
        if not re.fullmatch('[A-Za-z0-9_-]+',name):
            raise ValueError('Use alphanumeric camera names, underscores and hyphens')
        if name in cameras:raise ValueError('Only one entry per camera')
        cameras.add(name)
        w=integer(v['width'],16,16384,'width')
        h=integer(v['height'],16,16384,'height')
        samples=integer(v['samples'],1,65536,'samples')
        if 'frames' in v:
            seq=v['frames']
        else:
            seq=range(integer(v['first'],1,10**6,'first'),integer(v['last'],1,10**6,'last')+1)
        if not seq or len(seq)>1_000_000:
            raise ValueError('Empty or excessive frame range')
        group=[]
        for value in seq:
            frame=integer(value,1,10**6,'frame')
            output=f'{name}_{frame:04d}.png'
            if output in ids:
                raise ValueError('Duplicate camera and frame')
            ids.add(output)
            group.append(dict(camera=name,frame=frame,width=w,height=h,samples=samples,file=output))
        rows.append(group)
    if not rows:
        raise ValueError('Add a camera view')
    sources={str(f):digest(f) for f in [blend]+[resolve(p)for p in spec.get('caches',[])]}
    signature=hashlib.sha256(json.dumps([sources,sorted((v['camera'],v['width'],v['height'],v['samples'])for v in spec['views'])],sort_keys=True).encode()).hexdigest()
    return blend,target,root,marker,workers,rows,signature,sources


def save_json(path,data):
    pending=path.with_name('.'+path.name+'.'+str(os.getpid())+'.partial')
    with pending.open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False)
    pending.replace(path)


@contextmanager
def exclusive(path):
    if path.is_symlink():raise ValueError('Invalid path for a Studio lock')
    with path.open('a') as anchor:
        try:
            fcntl.flock(anchor,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('A frame job already owns this path') from None
        yield


@contextmanager
def stop_on_signal(cancel):
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    def stop(signum, frame):
        cancel.set()
    handlers={sig:signal.signal(sig,stop)for sig in (signal.SIGTERM,signal.SIGINT)}
    try:
        yield
    finally:
        for sig,handler in handlers.items():
            signal.signal(sig,handler)


def export(config,home,blender,verify_only=False,adopt=False,device=None):
    scene,out,task,marker,slots,groups,sig,sources=read_plan(config,home)
    mode=devices.policy(device if device is not None else json.loads(config.read_text()).get('device'))
    job_count=sum(map(len,groups))
    result=dict(file=str(out),frames=job_count,workers=len(slots),threads=sum(w['threads']for w in slots),
                signature=sig,device=mode)
    if verify_only:
        return result
    out.mkdir(parents=True,exist_ok=True)
    lockfile=out/'.studio.lock'
    with exclusive(lockfile),exclusive(marker.with_name('.'+marker.name+'.lock')):
        stamp=out/'.studio.json'
        if stamp.is_symlink() or (out/'.render').is_symlink():
            raise ValueError('Invalid job journal path')
        if stamp.exists():
            if json.loads(stamp.read_text())['signature']!=sig:
                raise ValueError('Scene or render settings changed. Select a new frame directory.')
        elif not adopt and any((out/j['file']).exists() for g in groups for j in g):
            raise ValueError('Existing pictures have no Studio provenance. Use a fresh folder or adopt verified pictures explicitly.')
        if marker.exists():
            pid=json.loads(marker.read_text()).get('pid')
            if isinstance(pid,int) and Path('/proc',str(pid)).exists():
                raise ValueError('An active job uses this progress path')

        pending=[deque()for _ in groups]
        for i,g in enumerate(groups):
            for j in g:
                path=out/j['file']
                if path.is_symlink():raise ValueError('Frame path is a symbolic link')
                if not complete(path,j['width'],j['height']):pending[i].append(j)
        if not stamp.exists():save_json(stamp,result)
        result['reused']=done=job_count-sum(map(len,pending))
        start=time.monotonic()
        guard=threading.Lock()
        cancel=threading.Event()
        logdir=out/'.render'
        logdir.mkdir(exist_ok=True)
        last=-1e9
        allocating=mode!='CPU' and done<job_count and os.getenv('CUDA_VISIBLE_DEVICES','*').strip() not in ('','-1')
        def tell(force=False):
            nonlocal last
            if not force and time.monotonic()-last<6:
                return
            last=time.monotonic()
            progress=dict(pid=os.getpid(),phase='渲染',done=done,total=job_count,unit='帧')
            if allocating:progress['waiting']='gpu'
            save_json(marker,progress)
            print(time.strftime('%F %T'),done,'/',job_count,'rendered in',round(last-start,1),'s',flush=True,file=sys.stderr)
        def reserve(index):
            # Prefer the current camera until it is exhausted, then help the next view.
            with guard:
                if cancel.is_set():return None
                for k in range(len(pending)):
                    q=pending[(index+k)%len(pending)]
                    if q:return q.popleft()
        def waitfor(p,expected,log):
            failed_device=False
            for line in p.stdout:
                if line.strip()==expected:return
                if devices.gpu_error(line):
                    failed_device=True
                    log.write(line)
                elif any(a in line for a in ('@Studio device','Using precompiled kernel','Path tracing on',
                                            'Error','Warning:','Traceback','Exception','Failed',' File ','Invalid ','No such','Unable','not found')):
                    log.write(line)
            if failed_device:
                raise DeviceError(f'GPU failed before {expected}. Check {log.name}')
            raise RuntimeError(f'Blender stopped before {expected}. Check {log.name}')
        def work(index,w,target):
            nonlocal done
            job=reserve(index)
            if not job:return
            arg=['taskset','--cpu-list',','.join(map(str,w['cpus']))]
            if w['idle']:arg+=['chrt','--idle','0']
            arg+=['nice','-n',str(w['nice']),str(blender),'--background','--factory-startup','--disable-autoexec','-t',str(w['threads']),'-noaudio','--python-exit-code','1',str(scene),'-P',str(Path(__file__).with_name('frame_worker.py'))]
            env=target.environment(dict(os.environ,OMP_NUM_THREADS=str(w['threads']),OPENBLAS_NUM_THREADS='1',
                       OIDN_DEVICE_CUDA='0',OIDN_DEVICE_CPU='1',SW_OUT=str(task),
                       STUDIO_WORKER_THREADS=str(w['threads']),STUDIO_FRAME_ROOT=str(out)),blender_data=home/'Studio')
            if target.card:
                arg.insert(arg.index('--disable-autoexec'),'--debug-cycles')
            arg.extend(['--','--cycles-device',target.backend])
            env.pop('PYTHONPATH',None)
            with (logdir/f'{index}.log').open('a',buffering=1)as log:
                log.write(json.dumps(target.describe())+'\n')
                p=sp.Popen(arg,stdin=sp.PIPE,stdout=sp.PIPE,stderr=sp.STDOUT,text=True,env=env,cwd=out,bufsize=1)
                try:
                    waitfor(p,'@Studio ready',log)
                    while job:
                        dest=out/job['file']
                        tmp=out/('.'+dest.stem+'.'+str(p.pid)+'.part.png')
                        if tmp.exists() or tmp.is_symlink():raise ValueError('Temporary frame already exists')
                        before=time.monotonic()
                        p.stdin.write(json.dumps(dict(job,file=tmp.name))+'\n')
                        p.stdin.flush()
                        waitfor(p,'@Studio rendered',log)
                        if not complete(tmp,job['width'],job['height']):
                            raise RuntimeError('Blender emitted an incomplete frame')
                        tmp.replace(dest)
                        log.write(f"{dest.name} {time.monotonic()-before:.3f} s {target.backend}\n")
                        with guard:
                            done+=1
                            counts[target.backend]=counts.get(target.backend,0)+1
                            tell()
                        job=reserve(index)
                    p.stdin.close()
                    for line in p.stdout:
                        if 'Error' in line:log.write(line)
                    if p.wait()!=0:raise RuntimeError('Blender failed to close cleanly')
                except BaseException as exc:
                    if p.poll()is None:
                        p.terminate()
                        try:p.wait(timeout=20)
                        except sp.TimeoutExpired:
                            p.kill();p.wait()
                    if isinstance(exc,DeviceError) and job and target.card and mode=='AUTO' and not cancel.is_set():
                        with guard:
                            pending[index%len(pending)].appendleft(job)
                    raise
                finally:
                    p.stdout.close()
                    if not p.stdin.closed:p.stdin.close()
        def guarded(index,w,target):
            try:
                try:
                    return work(index,w,target)
                except DeviceError as exc:
                    if mode!='AUTO' or not target.card or cancel.is_set():raise
                    print(f'{exc} Retrying unfinished frames on CPU.',file=sys.stderr,flush=True)
                    with guard:
                        result['fallbacks'].append(dict(worker=index,reason=str(exc)))
                    return work(index,w,devices.Target('CPU',reason='GPU worker failed'))
            except BaseException:
                cancel.set()
                raise
        counts={}
        result.update(devices=[],rendered=counts,fallbacks=[])
        def pool_run(targets):
            nonlocal allocating
            allocating=False
            tell(True)
            result['devices']=[target.describe() for target in targets]
            with ThreadPoolExecutor(max_workers=len(targets))as pool:
                jobs=[pool.submit(guarded,i,slots[i],target)for i,target in enumerate(targets)]
                while not all(j.done()for j in jobs):
                    from concurrent.futures import wait
                    wait([j for j in jobs if not j.done()],timeout=20)
                    with guard:tell()
                for job in jobs:job.result()
        @contextmanager
        def telemetry():
            if not allocating:
                yield
                return
            # Even one driver query can take minutes. Keep the progress
            # owner live during this phase and stop immediately on exit.
            finished=threading.Event()
            errors=[]
            def pulse():
                try:
                    while not finished.wait(20):
                        with guard:
                            if not allocating:return
                            tell()
                except Exception as exc:
                    errors.append(exc)
                    cancel.set()
            watcher=threading.Thread(target=pulse,name='studio-progress')
            watcher.start()
            try:
                yield
            finally:
                finished.set()
                watcher.join()
            if errors:raise errors[0]
        tell(True)
        try:
            if done!=job_count:
                with stop_on_signal(cancel),telemetry(),devices.reserve(mode,min(len(slots),job_count-done),
                                                           home=home,cancel=cancel) as targets:
                    pool_run(targets)
            if done!=job_count:raise RuntimeError('Missing frames at completion')
            for path,sha in sources.items():
                if digest(Path(path))!=sha:
                    raise RuntimeError('Render input changed during this job. Inspect the scene and use a fresh output directory.')
            result.update(done=done,elapsed=round(time.monotonic()-start,2))
            tell(True)
            return result
        finally:
            if marker.is_file() and json.loads(marker.read_text()).get('pid')==os.getpid():marker.unlink()
