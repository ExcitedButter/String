"""Scan every rendered simulation frame; write samples for actual visual review."""
from pathlib import Path
import json,cv2,numpy as np
from PIL import Image,ImageDraw,ImageFont
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';D=O/'final-review';D.mkdir(exist_ok=True);CASES=['rope','cloth','shuffle','bread','pipette','shoelace'];font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial.ttf',14)
def sample(p,n):
    cap=cv2.VideoCapture(str(p));cap.set(cv2.CAP_PROP_POS_FRAMES,int(n));ok,im=cap.read();cap.release();assert ok,(p,n);return im
reports=[]
for c in CASES:
    cap=cv2.VideoCapture(str(O/'clips'/f'{c}-sim.mp4'));thumbs=[]
    while True:
        ok,im=cap.read()
        if not ok:break
        thumbs.append(cv2.resize(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY),(160,90)))
    cap.release();a=np.array(thumbs);assert a.shape==(900,90,160);delta=np.r_[0,np.abs(np.diff(a.astype(np.int16),axis=0)).mean((1,2))];brightness=a.mean((1,2));native=np.load(O/'mappings'/f'{c}.npz')['native_render_state'];contract=json.loads((O/'staging'/c/'camera.json').read_text());profile=[]
    for fi in native:
        name=contract['profiles'][0]['name']
        for p in contract['profiles']:
            if fi>=p['native_start']:name=p['name']
        profile.append(name)
    expected=[i for i in range(1,900)if profile[i]!=profile[i-1]]
    candidates=[int(i)for i in np.argsort(delta)[::-1]if i>0 and i not in expected][:8];spikes=[]
    for i in candidates:
        neighbors=np.r_[delta[max(1,i-8):max(1,i-1)],delta[min(899,i+2):min(900,i+9)]];ref=float(np.median(neighbors))if len(neighbors)else 1
        if delta[i]>max(6,3*ref):spikes.append(i)
    picks=sorted(set([0,60,210,450,690,840,899]+[v for n in candidates[:4]+spikes for v in range(max(0,n-1),min(900,n+2))]))
    np.savez_compressed(D/f'{c}-temporal.npz',thumbnails=a,adjacent_mad=delta,brightness=brightness,native=native,expected_profile_boundaries=np.array(expected))
    # Every row shows the same display instant in unchanged Real and new Sim.
    for page,start in enumerate(range(0,len(picks),6)):
        selected=picks[start:start+6];sheet=Image.new('RGB',(960,len(selected)*208),'white');draw=ImageDraw.Draw(sheet)
        for row,n in enumerate(selected):
            draw.text((8,row*208+3),f'{c} frame {n} / source {native[n]} / delta {delta[n]:.2f} | REAL left; SIM right',font=font,fill='black')
            for col,role in enumerate(['real','sim']):
                im=sample(O/'clips'/f'{c}-{role}.mp4',n);sheet.paste(Image.fromarray(cv2.cvtColor(im,cv2.COLOR_BGR2RGB)).resize((480,180)),(col*480,row*208+24))
        sheet.save(D/f'{c}-motion-{page:02d}.jpg',quality=94)
    reports.append(dict(case=c,all_frames_scanned=900,max_adjacent_mad=float(delta.max()),brightness_min=float(brightness.min()),brightness_max=float(brightness.max()),known_recording_framing_changes=expected,largest_motion_transitions=candidates,isolated_spike_candidates=spikes,visual_review_frames=picks,manual_review_pending=True))
(O/'temporal-review.json').write_text(json.dumps(dict(scope='all six simulation streams, every decoded frame; numerical scan plus separate image inspection',reports=reports,manual_review_pending=True),indent=2))
print('Scanned 5400 displayed frames; motion sheets require visual review')
