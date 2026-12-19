"""Offline film exercise readout built only from recorded trial artifacts."""
import base64
import io
import json
import wave

import numpy as np

from .film import problem


def response(path):
    """Drive each measured unit-impulse response with its chain's left reaction."""
    p = problem()
    pieces = []
    with np.load(path, allow_pickle=False) as z:
        for i, case in enumerate(p["cases"]):
            x = z[f"chain{i}"][:, 0, 0, 1]
            count = len(x)-1
            # x[1] is proportional to the reaction at the fixed left endpoint.
            # Integrate over every 48 kHz bin instead of downsampling pointwise.
            cumulative = np.r_[0., np.cumsum(.5*(x[1:]+x[:-1]))] / count
            edges = np.linspace(0, count, round(p["rate"]*case["H"])+1)
            impulses = np.diff(np.interp(edges, np.arange(count+1), cumulative))
            ring = z[f"body{i}"][:, 0]
            trace = np.convolve(impulses, ring)[:p["audio_frames"]]
            trace[-240:] *= np.linspace(1, 0, 240)
            peak = np.max(np.abs(trace))
            if not np.isfinite(peak) or peak <= 0:
                raise ValueError("Expected an audible finite modal response")
            pieces.extend((trace/peak, np.zeros(p["rate"]//10)))
    pcm = np.rint(np.concatenate(pieces)*26000).astype("<i2")
    buf = io.BytesIO()
    with wave.open(buf, "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(p["rate"])
        out.writeframes(pcm.tobytes())
    return buf.getvalue()


def verify_audio(work, result):
    output = work / "response.wav"
    if result["audio"]:
        ref = response(work / result["best"]["folder"] / "run/chains.npz")
        if output.is_symlink() or output.read_bytes() != ref:
            raise ValueError("Changed response audio")
    elif output.exists() or output.is_symlink():
        raise ValueError("Unexpected response before the chains pass")


def publish(work, settings, history, exact, result):
    rows, audio = [], ""
    for item in history:
        folder = work / item["folder"]
        plots = []
        if not item["error"]:
            with np.load(folder / "run/chains.npz", allow_pickle=False) as z:
                for i in range(len(exact)):
                    q = z[f"chain{i}"][:, 0, 0]
                    idx = np.linspace(0, len(q)-1, min(101, len(q))).round().astype(int)
                    plots.append(dict(index=idx.tolist(), x=q[idx].round(8).tolist()))
        rows.append(dict(item, plots=plots, code=(folder / "solver.py").read_text(),
                         diff=(folder / "change.diff").read_text()))
    if result["audio"]:
        data = response(work / result["best"]["folder"] / "run/chains.npz")
        with (work / "response.wav").open("xb") as out:
            out.write(data)
        audio = base64.b64encode(data).decode()
    payload = json.dumps(dict(rows=rows, problem=settings["problem"], audio=audio),
                         allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    (work / "report.html").write_text(PAGE.replace("/* DATA */", payload), encoding="utf8")


PAGE = r'''<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>STRING Agent · Four string chains</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f6f6;font:15px/1.5 system-ui;color:#152934}
main{max-width:1160px;width:93%;margin:25px auto 38px}
h1{font-size:clamp(26px,4vw,42px);letter-spacing:-.04em;line-height:1.18;margin:.25em 0}
h2{margin:0;font-size:19px;font-weight:620}p{margin:6px 0 14px}
header,nav,.bar,.scrub{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap}
header{color:#196159;font-weight:650;font-size:13px;letter-spacing:.05em}a{color:#11685f}
nav{justify-content:flex-start;margin:18px 0 12px}
button{font:inherit;font-size:14px;background:#fff;color:inherit;padding:9px 13px;border:1px solid #becfd1;border-radius:8px;cursor:pointer}
button[aria-pressed=true]{background:#164e4b;color:white;border-color:#164e4b}
button:focus-visible,button:hover{outline:2px solid #43998f}
article{padding:20px;border:1px solid #d4dfdf;background:white;border-radius:13px;margin:12px 0}
#outcome{color:#a0431c;font-weight:600}#outcome.good{color:#13725c}
.grid{display:grid;grid-template-columns:1.05fr 1fr;gap:20px;align-items:center}
p,small{color:#485f68}#reason,#outcome{overflow-wrap:anywhere}
table{border-collapse:collapse;font-size:14px;width:100%;font-variant-numeric:tabular-nums}td,th{padding:8px 4px;text-align:right;border-bottom:1px solid #e2e9ec}
td:first-child,th:first-child{text-align:left}th{font-size:12px;font-weight:560;color:#516970}
td button{padding:4px 9px;font-family:monospace}figure{margin:0;min-width:0}
svg{display:block;width:100%;background:#f4f7f8;border-radius:9px}input{accent-color:#136860;flex:1;min-width:55px}
.scrub{margin:9px 0}.scrub output{font:12px monospace}#metric{font:13px/1.7 ui-monospace,monospace}
#sound audio{max-width:100%;display:block}#sound{margin-top:14px;padding-top:14px;border-top:1px solid #d9e5e6}
pre{overflow:auto;padding:16px;color:#d9eeeb;background:#162b34;border-radius:8px;line-height:1.5;font-size:13px}
#source button{font-size:13px;padding:6px 10px}footer{font-size:13px;color:#506773}
@media(max-width:820px){.grid{grid-template-columns:1fr}article{padding:14px}nav button{flex:auto}article{margin:8px 0}h2{font-size:17px}th{font-size:11px}td{font-size:12px}}
@media(max-width:380px){td,th{padding:7px 2px}article{padding:10px}td button{padding:4px}}
</style>
<main>
<header>STRING AGENT &nbsp; / &nbsp; SOLVER LAB <a href="https://excitedbutter.github.io/STRING_web/?chapter=self-evolution" target="_blank" rel="noopener">Film chapter ↗</a></header>
<h1>From moving ends to stable strings</h1>
<p>Inspect each candidate on the same four chains. Select a chain to see its measured first mode and the code that produced it.</p>
<nav id="rounds" aria-label="Solver rounds"></nav>
<article>
<h2 id="label"></h2><p id="reason"></p><p id="outcome"></p>
<div class="grid" id="measures">
 <div><table><thead><tr><th>Intervals</th><th>Steps</th><th>End drift</th><th>hω max</th><th>Check</th></tr></thead><tbody id="cases"></tbody></table>
 <p id="metric"></p>
 <small>Both supports must stay fixed and hω max must be below 2. A rejected coarse step stops after one update.</small></div>
 <figure>
  <svg viewBox="0 0 510 225" aria-label="Vertical displacement of the string, rescaled to the largest displacement of this frame" role="img">
   <path stroke="#c1cecf" d="M26 112H484"/><path d="M26 20V204M484 20V204" stroke="#849ea7" stroke-dasharray="3 4"/>
   <path id="rest" fill="none" stroke="#9ab1bb" stroke-width="2" stroke-dasharray="5 4"/>
   <path id="shape" fill="none" stroke="#09796f" stroke-width="3"/>
   <g id="nodes" fill="#09796f"></g>
  </svg>
  <div class="scrub"><input type="range" id="sample" min="0" step="1" aria-label="Recorded step"><output id="at"></output></div>
  <small id="scale"></small>
 </figure>
</div>
<section id="sound" hidden>
<div class="bar"><h2>Four responses at 48 kHz</h2><audio id="audio" controls preload="metadata"></audio></div>
<small>220, 440, 660 and 880 Hz. Each 2 ms support reaction drives one damped mode. Each half-second excerpt is peak-normalized for listening.</small>
</section>
</article>
<article id="source">
  <div class="bar"><h2>What changed</h2><div><button id="patch">Diff</button> <button id="module">solver.py</button></div></div>
  <pre><code id="code"></code></pre>
</article>
<footer>Teaching model with scaled velocities and unit mass. The checks use the full saved traces. The plot shows up to 101 snapshots per trial. These results do not validate a complete instrument or a robot task.</footer>
</main>
<script>
"use strict";
const data=/* DATA */;
const el=id=>document.getElementById(id), put=(id,text)=>el(id).textContent=text;
const rows=data.rows, fmt=x=>x===undefined?"—":x===0?"0":Math.abs(x)>=100||Math.abs(x)<.001?x.toExponential(2):x.toFixed(5);
const names={ends:"Moving ends",step:"Step too large",operator:"Update failed",body:"Mode failed",none:"Passed"};
let row, chain=0, format="diff";
const select=(button,value)=>button.setAttribute("aria-pressed",String(value));
function showCode(v){
  format=v;
  select(el("patch"),v==="diff");select(el("module"),v==="code");put("code",row[v]);
}
function draw(){
  const p=row.plots[chain],i=+el("sample").value,q=p.x[i];
  const s=Math.max(1,...q.map(Math.abs));
  const xy=(x,j)=>[26+458*j/(q.length-1),112-89*x/s];
  const path=a=>a.map((x,j)=>(j?"L":"M")+xy(x,j).join(",")).join(" ");
  el("shape").setAttribute("d",path(q));el("rest").setAttribute("d",path(p.x[0]));
  const nodes=el("nodes");nodes.replaceChildren();
  q.forEach((x,j)=>{
    const c=document.createElementNS("http://www.w3.org/2000/svg","circle");
    const [x0,y0]=xy(x,j);c.setAttribute("cx",x0);c.setAttribute("cy",y0);c.setAttribute("r",3.6);
    if((j===0||j===q.length-1)&&Math.abs(x)>1e-9)c.setAttribute("fill","#c44c2a");
    nodes.append(c);
  });
  put("at","Step "+p.index[i]+" / "+row.check[chain].substeps);
  put("scale","Dashed line shows the initial state. Vertical scale ±"+fmt(s)+" in chain units.");
}
function choose(i){
  chain=i;const r=row.check[i],p=row.plots[i];
  Array.from(el("cases").querySelectorAll("button")).forEach((b,j)=>select(b,i===j));
  el("sample").max=p.index.length-1;el("sample").value=p.index.length-1;
  put("metric","Invariant error "+fmt(r.defect)+" · Loss residual "+fmt(r.lossError)+" · Energy at sample 256 "+fmt(r.modeEnergyRatio));
  draw();
}
function view(index){
  row=rows[index];Array.from(el("rounds").children).forEach((b,j)=>select(b,j===index));
  put("label","Round "+(index+1)+" · "+(row.error?"Failed":names[row.fail]));
  put("reason",row.reason);put("outcome",row.error||row.feedback);
  el("outcome").className=row.passed?"good":"";
  el("measures").style.display=row.error?"none":"grid";
  el("sound").hidden=!row.passed;
  if(!row.passed)el("audio").pause();
  el("cases").replaceChildren();
  if(!row.error){
    row.check.forEach((r,i)=>{
      const tr=el("cases").insertRow(),b=document.createElement("button");
      b.textContent=data.problem.cases[i].intervals;b.onclick=()=>choose(i);tr.insertCell().append(b);
      for(const value of [r.substeps,fmt(r.ends),fmt(r.step),r.failure==="none"?"Pass":r.failure])tr.insertCell().textContent=value;
    });
    choose(chain);
  }
  showCode(format);
}
rows.forEach((r,i)=>{
  const b=document.createElement("button");b.textContent=(i+1)+" · "+(r.error?"Error":names[r.fail]);
  b.onclick=()=>view(i);el("rounds").append(b);
});
el("sample").oninput=draw;
el("patch").onclick=()=>showCode("diff");el("module").onclick=()=>showCode("code");
if(data.audio)el("audio").src="data:audio/wav;base64,"+data.audio;
view(rows.length-1);
</script>
</html>'''
