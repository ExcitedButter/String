import sys,capnp,subprocess,struct,hashlib,json
from pathlib import Path
from mcap.reader import NonSeekingReader
import inspect_vk_mcap as vk
src=Path(sys.argv[1]).resolve(strict=True)
assert hashlib.sha256(src.read_bytes()).hexdigest()==json.loads(Path(sys.argv[2]).read_text())['sha256']
mod=capnp.load(str(vk.SCHEMA), imports=[str(vk.SCHEMA.parent),str(Path(capnp.__file__).resolve().parent.parent)])
images={}
with src.open('rb') as f:
 for _,ch,m in NonSeekingReader(f,validate_crcs=True).iter_messages(log_time_order=False):
    if ch.topic in ('S0/cama','S0/camb','S0/camd'):
        with mod.Image.from_bytes(m.data) as im:
            if im.header.seq in (137057,137075,137093):
                images[(im.header.seq,ch.topic[-1])]=(im.header.stamp,im.data)
assert len(images)==9 and len({i[0] for i in images.values()})==3
data=b''.join(struct.pack('>cI',c.encode(),len(payload))+payload for (i,c),(_,payload) in sorted(images.items()))
x=subprocess.run([sys.executable,'-I','-B',str(Path(__file__).with_name('vkl_pairs.py')),sys.argv[2]],check=True,timeout=60,input=data,stdout=subprocess.PIPE)
print(x.stdout.decode(),end='')
