"""Extract unmodified camera JPEGs for an offline check of multi-view overlap."""
import sys,hashlib,json,subprocess,tempfile
from pathlib import Path
HERE=Path(__file__).resolve().parent
V=HERE.parent/'vkl'
sys.path.insert(0,str(V))
import capnp
from mcap.reader import NonSeekingReader
import inspect_vk_mcap as vk
src=V/'recording.mcap'

assert hashlib.sha256(src.read_bytes()).hexdigest()==json.loads((V.parent/'inputs'/'vkl.json').read_text())['sha256']
mod=capnp.load(str(vk.SCHEMA), imports=[str(vk.SCHEMA.parent),str(Path(capnp.__file__).resolve().parent.parent)])
img={}
with src.open('rb') as f:
 for _,ch,m in NonSeekingReader(f,validate_crcs=True).iter_messages(log_time_order=False):
    if ch.topic in ('S0/cama','S0/camb','S0/camc','S0/camd'):
        with mod.Image.from_bytes(m.data) as im:
            if im.header.seq in (137057,137075,137093):
                img[(im.header.seq,ch.topic[-1])]=(im.header.stamp,im.data)
assert len(img)==12 and all(len({img[(seq,c)][0] for c in 'abcd'})==1 for seq in (137057,137075,137093))
with tempfile.TemporaryDirectory() as temp:
    frames=Path(temp)
    for (seq,cam),(stamp,buf) in img.items():
        if not buf.startswith(b'\xff\xd8'): raise ValueError('JPEG expected')
        (frames/(str(seq)+cam+'.jpg')).write_bytes(buf)
    cmd=[sys.executable,'-I','-B',str(HERE/'camera_check.py'),str(V),str(V.parent/'inputs/vkl.json'),str(frames)]
    result=subprocess.run(cmd,check=True,stdout=subprocess.PIPE,timeout=45)
review=json.loads(result.stdout)
if review!=json.loads((HERE/'views.json').read_text()):
    raise ValueError('Reproduction differs. Check the raw recording, OpenCV version and camera metadata.')
print('Camera archive reproduced, 3 times and 2 pairs. No dimensions inferred.')
