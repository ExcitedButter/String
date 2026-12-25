import subprocess,shlex
SSH=['ssh','-S','/Users/zhaozesen/.ssh/cm-gl-box-correct-1115','-o','BatchMode=yes','-o','ConnectTimeout=12','hymanzzs@gl-login2.arc-ts.umich.edu']
PY='/nfs/turbo/coe-zmao/hymanzzs/.conda/envs/deform360-maui-migration/bin/python'
def command(code):
 return SSH+[shlex.join(['srun','--jobid=66030580','--overlap','--exact','--gres=none','--ntasks=1','--cpus-per-task=1','--mem=4G',PY,'-c',code])]
def read(code,timeout=240):
 p=subprocess.run(command(code),capture_output=True,timeout=timeout)
 if p.returncode:raise RuntimeError(p.stderr.decode(errors='replace')[-4000:])
 return p.stdout
