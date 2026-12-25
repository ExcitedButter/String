"""Publish the seven reviewed comparison videos; retain the previous delivery."""
from pathlib import Path
import json,hashlib,shutil,time,cv2,sys,urllib.request
W=Path(__file__).resolve().parents[2];O=W/'outputs/lab_six_refine_20261114';DESK=Path('/Users/zhaozesen/Desktop/Rendered-Videos-Lab')
CASES=['rope','cloth','shuffle','bread','pipette','shoelace'];TITLES=['Knot the rope','Fold the T-shirt','Shuffle the cards','Cut and serve the bread','Pipette transfer','Tie the shoelace']
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def page():
 assert json.loads((O/'verification.json').read_text())['passed']
 for c in CASES:
  cap=cv2.VideoCapture(str(O/f'{c.capitalize()}-Human-Simulation-Real.mp4'));cap.set(1,450);ok,im=cap.read();cap.release();assert ok;cv2.imwrite(str(O/f'{c}-poster.jpg'),im)
 def video(name,poster,ident=''):
  return f'<video {ident} controls playsinline preload="metadata" poster="{poster}" src="{name}?v={sha(O/name)[:12]}"></video>'
 overview='Human-Simulation-Real-6Cases.mp4'
 cards=''.join(f'<article><h2>{t}</h2>'+video(f'{c.capitalize()}-Human-Simulation-Real.mp4',f'{c}-poster.jpg')+f'<a download href="{c.capitalize()}-Human-Simulation-Real.mp4">下载单项</a></article>'for c,t in zip(CASES,TITLES))
 html='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Human → Simulation → Real robot</title><style>*{box-sizing:border-box}body{margin:0;background:#f4f6fa;color:#111b2b;font-family:system-ui,-apple-system,sans-serif}main{max-width:1600px;margin:32px auto;padding:0 24px}h1{font-size:26px}p{color:#526177;line-height:1.65}video{display:block;width:100%;background:#111;border-radius:8px}a{color:#245e9a;text-decoration:none;display:inline-block;margin-top:12px}#grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:22px;margin-top:28px}article{background:white;border:1px solid #e1e6ef;border-radius:12px;padding:16px}h2{font-size:18px}article video{max-height:650px}.note{font-size:13px}@media(max-width:900px){#grid{grid-template-columns:repeat(2,minmax(0,1fr))}}@media(max-width:600px){#grid{grid-template-columns:1fr}}</style><main><h1>Human → Simulation → Real robot</h1><p>上排人类，中排仿真，下排真机。六项各 30 秒；移液器包含最后的大管倒水动作，真机采用新版去人录像。</p>'''+video(overview,'poster.jpg','id="overview"')+f'<a download href="{overview}">下载六项总览</a><section id="grid">'+cards+'''</section><p class="note">仿真采用统一的桌面和幕布边界，依据真实 Head Cam 估计配准。人类画面采用固定裁剪和透视校正；移液器调整展示节奏，其余五组保持原倍速。这是画面对齐，不是硬件手眼标定。</p></main></html>'''
 (O/'index.html').write_text(html)
def publish():
 assert json.loads((O/'verification.json').read_text())['passed']
 review=json.loads((O/'visual-review.json').read_text());assert review['passed']and review['scope']=='all_final_streams'
 assert json.loads((O/'browser-review.json').read_text())['passed']
 baseline=json.loads((O/'desktop-before.json').read_text());backup=O/'previous';backup.mkdir(exist_ok=True)
 targets=[(O/'Human-Simulation-Real-6Cases.mp4',DESK/'Human-Simulation-Real-6Cases.mp4')]+[(O/f'{c.capitalize()}-Human-Simulation-Real.mp4',DESK/'Human-Simulation-Real'/f'{c.capitalize()}-Human-Simulation-Real.mp4')for c in CASES]
 report=[]
 for src,dst in targets:
  current=sha(dst);new=sha(src);assert current in [baseline[str(dst)],new],dst
  if current!=new:
   saved=backup/dst.name
   if not saved.exists():shutil.copy2(dst,saved)
   assert sha(saved)==baseline[str(dst)]
   tmp=dst.with_suffix('.installing.mp4');shutil.copy2(src,tmp);tmp.replace(dst)
  assert sha(dst)==new;report.append(dict(source=str(src),desktop=str(dst),sha256=new))
 for name in ['human_sim_real_20261113','lab_real_headcam_fix_20261113']:
  old=W/'outputs'/name/'index.html';saved=backup/f'{name}-index.html'
  if not saved.exists():shutil.copy2(old,saved)
  old.write_text('<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0;url=../lab_six_refine_20261114/index.html?v=straight-table-bomex-pour-20261115"><a href="../lab_six_refine_20261114/index.html">最新六项对照</a>')
 (O/'delivery.json').write_text(json.dumps(dict(at=time.time(),files=report,page='http://127.0.0.1:8766/outputs/lab_six_refine_20261114/index.html',old_web_entries_redirected=True,previous_desktop_files_recoverable=str(backup),original_sources_preserved=True),indent=2))
 print('Published seven reviewed files')
def verify_delivery():
 delivery=json.loads((O/'delivery.json').read_text());rows=[]
 for row in delivery['files']:
  assert sha(row['source'])==sha(row['desktop'])==row['sha256']
  url='http://127.0.0.1:8766/outputs/lab_six_refine_20261114/'+Path(row['source']).name
  with urllib.request.urlopen(url,timeout=20)as res:
   assert res.status==200 and int(res.headers['Content-Length'])==Path(row['source']).stat().st_size
  rows.append(dict(**row,http=True))
 (O/'delivery-verification.json').write_text(json.dumps(dict(at=time.time(),passed=True,files=rows),indent=2));print('Seven desktop hashes and HTTP responses verified')
if __name__=='__main__':
 {'page':page,'publish':publish,'verify':verify_delivery}[sys.argv[1]]()
