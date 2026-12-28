"""One offline audit of a four-channel VisualKit MCAP. Never controls equipment.

Pass the path of the recording and a fresh folder. The saved files are calibration
text and metadata only. Uses the adjacent inspect_vk_mcap.py and trusted schema.
"""
import sys, argparse, hashlib, json, os, statistics, struct, subprocess
from pathlib import Path
import capnp
import inspect_vk_mcap as vk
from mcap.reader import NonSeekingReader

def require(ok):
    if not ok:
        raise ValueError('Expected a stable four-camera VKL 1280x800 JPEG recording')

def audit(src, vision):
    report=vk.inspect(src)
    channels={c["topic"]:c for c in report["channels"] if c["messages"]}
    require(report["profile"]=="VisualKit" and set(channels)==vk.VISUALKIT_TOPICS
            and len(report['candidate_channel_ids'])==4
            and sum(c['messages'] for c in channels.values())==report['messages']<=1200)
    module=capnp.load(str(vk.SCHEMA),imports=[str(vk.SCHEMA.parent),str(Path(capnp.__file__).resolve().parent.parent)])
    rows={topic:[] for topic in channels}
    fields={}
    with subprocess.Popen([vision,"-I","-B",str(Path(__file__).with_name("vkl_pixels.py"))],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE) as child,src.open("rb") as f:
        require(hashlib.file_digest(f,"sha256").hexdigest()==report["sha256"])
        f.seek(0)
        for schema,ch,m in NonSeekingReader(f,validate_crcs=True,record_size_limit=vk.MAX_RECORD).iter_messages(log_time_order=False):
            topic=ch.topic
            row=channels[topic]
            require(row['channel_id']==ch.id and ch.id in report['candidate_channel_ids']
                    and vk._evidence(report["profile"],schema,ch) and len(row['variants'])==1)
            with module.Image.from_bytes(m.data,traversal_limit_in_words=vk.MAX_FRAME//8,nesting_limit=16) as im:
                require(str(im.encoding)=='jpeg' and (im.width,im.height)==(1280,800)
                        and im.mipMapLevels==0 and not im.intrinsic.rectified
                        and str(im.header.clockDomain)=='monotonic' and im.header.stamp>0
                        and im.streamName==topic[3:]+'_encoded' and im.sensorIdx=='abcd'.index(topic[-1]))
                data=im.data
                require(len(data)<6000000)
                child.stdin.write(struct.pack('>I',len(data))+data)
                child.stdin.flush()
                stats=json.loads(child.stdout.readline())
                rows[topic].append((im.header.seq,im.header.stamp,stats,hashlib.sha256(data).hexdigest()))
                fields.setdefault(topic, f'Camera: {topic}\nIntrinsic: {im.intrinsic}\nExtrinsic: {im.extrinsic}')
        child.stdin.close()
        require(child.wait(timeout=15)==0)
    times=[]
    for topic,items in rows.items():
        items.sort()
        seq,stamps,metrics,hashes=zip(*items)
        require(len(set(seq))==len(seq)==channels[topic]['messages'] and len(set(stamps))==len(stamps))
        dt=[(q-p)/1e6 for p,q in zip(stamps,stamps[1:])]
        require(min(dt)>0)
        times.append(set(zip(seq,stamps)))
        orange=[m['orange_pixels'] for m in metrics]
        candidate=[m['rect'] for m in metrics if m['orange_pixels']>=102]
        channels[topic]['image_check']=dict(decoded_jpeg=len(items),unique_jpeg=len(set(hashes)),
            std_gray_min=min(m['gray_std'] for m in metrics),capture_clock='monotonic',
            step_ms_median=statistics.median(dt),step_ms_max=max(dt),
            sequence_gaps=sum(q-p-1 for p,q in zip(seq,seq[1:])),
            max_charuco_corners=max(m['board_corners'] for m in metrics),
            largest_orange_area_px_median=statistics.median(orange),largest_orange_area_px_max=max(orange),
            orange_102px_frames=len(candidate),median_region_xywh=[statistics.median(x) for x in zip(*candidate)] or None)
    report['synchrony']=dict(same_seq_and_monotonic_stamp_across_four=len(set.intersection(*times)),
        physically_verified=False,arm_time_sync=False)
    report['visual_scope']='Image dimensions checked by decoding each JPEG. Orange is a color cue only, not a rack or tube identification. Boxes are pixels from upper left. No target selection.'
    report['camera_extrinsic_to_arms']=None
    report['target_pose']=None
    report['schema_commit']='f72a161c7cec6c30305025d30e1549d34ebe11de'
    report['timestamp_note']='lastModified values are raw values only. Their absolute time is unverified.'
    text=''.join('='*27+'\n'+fields[key]+'\n'+'='*27+'\n\n' for key in sorted(fields))
    report['export_sha256']=hashlib.sha256(text.encode()).hexdigest()
    return report,text

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("recording",type=Path)
    p.add_argument("new_folder",type=Path)
    p.add_argument("--vision-python",default=sys.executable)
    args=p.parse_args()
    if args.new_folder.exists():p.error("Use a fresh folder")
    report,text=audit(args.recording,args.vision_python)
    encoded=json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n'
    args.new_folder.mkdir(mode=0o700)
    (args.new_folder/'vkl.json').write_text(encoded)
    (args.new_folder/'camera_calibration.txt').write_text(text)
    print(report['messages'],report['synchrony'])
