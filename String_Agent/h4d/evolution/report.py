"""Self-contained, offline comparison of measured displacement and code changes."""
from html import escape
import json

import numpy as np


def publish(work, settings, history, exact, result):
    rows = []
    frames = []
    for index, item in enumerate(history):
        folder = work / item["folder"]
        method = {"backward_euler": "Backward Euler", "velocity_first": "Velocity first",
                  "custom": "Custom"}[item["method"]]
        if item["error"]:
            label, score, control = "Failed", "—", "—"
            frames.append(None)
        else:
            label = "Passed" if item["passed"] else ("Improved" if item["improved"] else "Rejected")
            score = f'{item["rms_um"]:.6f}'
            control = f'{item["control_rms_um"]:.6f}'
            values = np.load(folder / "run/traces.npy", allow_pickle=False)[0]
            frames.append((values * 1000).round(10).tolist())
        code = (folder / "solver.py").read_text()
        diff = (folder / "change.diff").read_text()
        rows.append(f'''<tr>
<td><button type="button" data-index="{index}">Round {index+1}</button></td>
<td>{escape(method)}</td><td>{item['substeps'] or '—'}<span class="unit">{' step' if item['substeps'] == 1 else ' steps' if item['substeps'] else ''}</span></td><td>{score}</td>
<td>{control}</td><td>{label}</td></tr>
<template id="details{index}">
<p>{escape(item["reason"])}</p>
<p class="error">{escape(item["error"] or "")}</p>
<details open><summary>Changes from the best previous solver</summary><pre>{escape(diff)}</pre></details>
<details><summary>Complete solver</summary><pre>{escape(code)}</pre></details>
</template>''')
    p = settings["problem"]
    subtitle = (f'{escape(p["note"])} · {p["nodes"]} nodes · 1 mm release at node {p["pluck_node"]} '
                f'· target below {settings["target_um"]:.6g} µm RMS')
    best = result["best"]
    verdict = "Target met" if result["solver"] else "Target still open"
    best_score = f'{best["score_um"]:.6f} µm' if best else "No valid trace"
    rule = ("The larger of the two RMS errors determines the decision." if settings["require_control"]
            else "Only the primary RMS determines the decision.")
    html = PAGE.replace("{{data}}", json.dumps([frames, (exact[0] * 1000).round(10).tolist()],
                                               allow_nan=False, separators=(",", ":")))
    html = html.replace("{{status}}", verdict).replace("{{best}}", best_score).replace("{{rule}}", rule)
    html = html.replace("{{subtitle}}", subtitle).replace("{{rows}}", "\n".join(rows))
    (work / "report.html").write_text(html, encoding="utf-8")


PAGE = """<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>STRING · Solver evolution</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f4f5f2;color:#112934;font:16px/1.55 system-ui,sans-serif}
main{width:min(1040px,94vw);margin:3rem auto}header{display:flex;justify-content:space-between;gap:2rem;flex-wrap:wrap}
h1{font:500 clamp(2rem,5vw,3.2rem)/1.1 Georgia,serif;margin:.45rem 0}h2{font-weight:600;font-size:1.16rem}
small{color:#48616a;letter-spacing:.09em;font-size:.78rem}strong{display:block;font-size:1.8rem;color:#006b57}
table{border-collapse:collapse;white-space:nowrap;width:100%;font-variant-numeric:tabular-nums}
th,td{text-align:left;border-bottom:1px solid #dae0df;padding:10px}th{font-size:.81rem;color:#48616a}
button{color:#125da0;font:inherit;background:transparent;border:0;text-decoration:underline;cursor:pointer}
section{background:white;padding:clamp(12px,3vw,28px);margin:1.35rem 0;overflow:auto;border-radius:12px}
tr.active{background:#e6f4f0}svg{width:100%;background:#f8fafb}path{fill:none;stroke-width:2.6}
label{display:flex;align-items:center;gap:1rem}input{width:min(52%,25rem);accent-color:#006b57}
summary{cursor:pointer;font-weight:600}pre{overflow:auto;font:13px/1.5 monospace;background:#112934;color:#e9f1f3;padding:16px}
details{margin:.75rem 0}.error{color:#a43114}.key{font-size:.85rem}footer{max-width:85ch;color:#48616a}
.unit{display:none}
@media(max-width:760px){
main{margin:1.4rem auto}header{gap:.5rem}section{margin:1rem 0}table,tbody{display:block}
thead{position:absolute;clip-path:inset(50%);width:1px;height:1px;overflow:hidden}
tr{display:grid;grid-template-columns:1fr 1fr 1fr;gap:.35rem;border-top:1px solid #dae0df;padding:9px 3px}
td{padding:0 3px;border:none;font-size:13px}td:nth-child(2){grid-column:2/4;text-align:right}
.unit{display:inline}td:nth-child(3){grid-row:2;color:#48616a}
td:nth-child(4)::before{content:"RMS "}td:nth-child(5)::before{content:"Control "}
td:nth-child(4),td:nth-child(5){font-size:12px;text-align:right}
td:nth-child(5){grid-column:2/4;grid-row:3}td:nth-child(4){grid-column:2/4;grid-row:2}
td:nth-child(6){grid-column:1;grid-row:3;font-weight:600}button{padding:0;font-weight:600}
}
</style>
<main>
<header><div><small>STRING AGENT  /  NUMERICAL EXPERIMENT</small>
<h1>Writing a string solver</h1><p>{{subtitle}}</p></div>
<div><small>{{status}}</small><strong>{{best}}</strong>Best RMS error</div></header>
<section><table><thead><tr><th>Trial</th><th>Integrator</th><th>Substeps</th><th>RMS (µm)</th>
<th>Control (µm)</th><th>Decision</th></tr></thead><tbody>{{rows}}</tbody></table></section>
<section><h2 id="heading"></h2>
<div id="plot"><p class="key"><b style="color:#007464">— Analytical reference</b> &nbsp;
<b style="color:#be5125">– – Solver</b> &nbsp; Displacement in mm</p>
<svg viewBox="0 0 900 250" role="img" aria-label="Displacement of each string node">
<g stroke="#d3dedf"><line x1="64" x2="874" y1="125" y2="125"/>
<line x1="64" x2="64" y1="25" y2="225"/></g>
<g fill="#48616a" font-size="17"><text x="9" y="34" id="hi"></text><text x="28" y="130">0</text>
<text x="4" y="226" id="lo"></text></g>
<path id="ref" stroke="#007464"/><path id="solver" stroke="#be5125" stroke-dasharray="6 5"/></svg>
<label>Sample time <input id="time" type="range" min="0" max="10" step="1" value="1"><output id="ms"></output></label>
<p id="residual" class="key"></p></div><div id="detail"></div></section>
<footer>The score compares ten post-release samples on the interior nodes. The control
moves the pluck and halves its height. {{rule}}
Both tests use one linear, fixed-end model. No recording or robot trial is inferred.</footer>
</main>
<script>
const [traces, reference] = {{data}};
const el = id => document.getElementById(id);
const buttons = [...document.querySelectorAll("button[data-index]")];
let round;
function draw(){
  const i = Number(el("time").value), v = traces[round];
  el("plot").hidden = !v;
  if (!v) return;
  const a = reference[i], b = v[i];
  const extent = Math.max(1,...a.map(Math.abs),...b.map(Math.abs));
  const line = array => array.map((y,x)=>(x?"L":"M")+(64+810*x/(a.length-1))+","+(125-96*y/extent)).join(" ");
  el("ref").setAttribute("d",line(a));
  el("solver").setAttribute("d",line(b));
  el("hi").textContent = extent.toFixed(2);
  el("lo").textContent = "−"+extent.toFixed(2);
  el("ms").textContent = i*2+" ms";
  const delta = Math.max(...a.map((q,x)=>Math.abs(q-b[x])))*1000;
  el("residual").textContent = "Largest displacement error at this sample is "+delta.toFixed(6)+" µm.";
}
function select(i){
  round=i;
  buttons.forEach((b,k)=>{b.closest("tr").classList.toggle("active",i===k);b.setAttribute("aria-pressed",String(i===k))});
  el("heading").textContent = "Round "+(i+1);
  el("detail").replaceChildren(el("details"+i).content.cloneNode(true));
  draw();
}
buttons.forEach((b,i)=>b.addEventListener("click",()=>select(i)));
el("time").addEventListener("input",draw);
select(buttons.length-1);
</script></html>
"""
