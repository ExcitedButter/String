from pathlib import Path
import subprocess,shlex,json,time
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114'
R='/data/hymanzzs/codex/lab_six_refine_20261114';UUID='GPU-a2c124c4-e87e-331c-b19b-6707f28b56c8'
code='ROOT='+repr(R)+'\nUUID='+repr(UUID)+'\n'+r'''from pathlib import Path
import os,json,time,subprocess,hashlib,fcntl
r=Path(ROOT);lock=(r/'gpu-expansion.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
assert not(r/'gpu-expansion.json').exists(),'GPU expansion already recorded; inspect instead of duplicating'
review=json.loads((r/'camera-review.json').read_text());assert review['passed_for_full_render']
for rel,digest in review['frozen_files_sha256'].items():assert hashlib.sha256((r/rel).read_bytes()).hexdigest()==digest,rel
query=subprocess.check_output(['nvidia-smi','--id='+UUID,'--query-gpu=index,uuid,memory.used,memory.free,utilization.gpu','--format=csv,noheader,nounits'],text=True).strip();fields=[s.strip()for s in query.split(',')];assert fields[0]=='1'and fields[1]==UUID and int(fields[3])>=10000,query
service=Path('/proc/2233795/cmdline').read_bytes().replace(b'\0',b' ').decode();assert 'VLLM::Worker_TP0'in service,service
env=os.environ.copy();env['MATCH_APPROVED_GPU']=UUID
log=(r/'full-controller-8-gpu.log').open('w');p=subprocess.Popen(['python3','-u',str(r/'remote_render.py'),'8'],env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
record=dict(at=time.time(),worker=8,pid=p.pid,device='GPU',threads=4,gpu_uuid=UUID,gpu_index=1,sharing_authorized=True,user_authorization='允许共享 1 号 H200',preflight=query,preserved_service_pid=2233795,preserved_service_command=service,frozen_hashes_verified=True,queue_reused=True,additional_gpu_render_processes=1)
(r/'gpu-expansion.json').write_text(json.dumps(record,ensure_ascii=False,indent=2));launch=json.loads((r/'full-launch.json').read_text());assert not any(x['worker']==8 for x in launch['workers']);launch['workers'].append({k:record[k]for k in ['worker','pid','device','threads','gpu_uuid']});launch['gpu_processes_started']=1;(r/'full-launch.json').write_text(json.dumps(launch,indent=2));print(json.dumps(dict(expansion=record,launch=launch),ensure_ascii=False))
'''
p=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=10','maui','python3 -c '+shlex.quote(code)],capture_output=True,text=True);assert p.returncode==0,p.stderr
report=json.loads(p.stdout);(O/'gpu-expansion.json').write_text(json.dumps(report['expansion'],ensure_ascii=False,indent=2));(O/'full-launch.json').write_text(json.dumps(report['launch'],indent=2))
plan=json.loads((O/'plan.json').read_text());plan.update(phase='rendering_cpu_and_approved_shared_gpu',workers=9,gpu_workers=1,gpu_uuid=UUID,gpu_sharing_authorized=True);(O/'plan.json').write_text(json.dumps(plan,indent=2))
f=W/'work/lab_six_refine_20261114/continue.json';d=json.loads(f.read_text());d.update(updated=time.time(),phase=plan['phase'],render_workers=9,gpu_uuid=UUID,gpu_question_pending=False,gpu_sharing_authorized=True,gpu_worker_pid=report['expansion']['pid'],gpu_model_service_pid=2233795);d['remaining'][1]='One approved shared GPU worker8 is active. Never add another GPU renderer or duplicate CPU workers; existing queue/PNG retained.';f.write_text(json.dumps(d,indent=2));print(json.dumps(report,ensure_ascii=False,indent=2))
