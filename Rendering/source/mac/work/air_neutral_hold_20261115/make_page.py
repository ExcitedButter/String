from pathlib import Path
import json,html
W=Path(__file__).resolve().parents[2];O=W/'outputs/air_neutral_hold_20261115'
v=json.loads((O/'verification.json').read_text())
cards=[]
for r,label in zip(v['videos'],['0.5×','1×']):
    src=html.escape(r['file'])+'?v='+r['sha256'][:16]
    cards.append(f'<article><h2>{label}</h2><video controls muted playsinline preload="auto" src="{src}"></video></article>')
(O/'index.html').write_text('<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Paper plane</title><style>body{margin:24px auto;max-width:1200px;padding:0 18px;background:#f4f2ed;color:#252728;font:18px system-ui}h1{font-size:28px}h2{font-size:20px}video{display:block;width:100%;border-radius:12px;background:#1b1b1b}article{margin-bottom:28px}a{color:#275c92}</style><h1>Paper plane</h1>'+''.join(cards)+'<p><a href="/outputs/lab_seven_20261115/index.html">Seven cases</a> · <a href="/outputs/lab_seven_20261115/pretty-index.html">Pretty renders</a></p></html>')
print(O/'index.html')
