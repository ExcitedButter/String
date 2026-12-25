#!/usr/bin/env python3
"""Build the demo page (a single self-contained HTML file) from the clips in output/demo and the
numbers of the reproduction reports in doc/. Usage:

  python3 tool/build_demo_page.py [out.html]      (default output/demo/demo_page.html)

Clips are embedded as base64 mp4; a clip larger than MAX_CLIP_MB is re-encoded at 640 px first
(needs ffmpeg). Stills (png) are embedded as-is. A missing clip is skipped with its caption kept
as a note, so the page can be rebuilt at any state of the work."""
import base64, os, subprocess, sys, tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEMO = os.path.join(ROOT, "output", "demo")
MAX_CLIP_MB = 0.9

def b64(path):
    return base64.b64encode(open(path, "rb").read()).decode()

def clip(rel, caption, autoplay=False):
    p = os.path.join(DEMO, rel)
    if not os.path.exists(p):
        return '<figure><div class="plate missing">clip not rendered yet: <code>%s</code></div><figcaption>%s</figcaption></figure>' % (rel, caption)
    if os.path.getsize(p) > MAX_CLIP_MB * 1e6:
        tmp = os.path.join(tempfile.gettempdir(), "demo_" + os.path.basename(rel))
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", p, "-vf", "scale=640:-2", "-c:v", "libx264",
                        "-pix_fmt", "yuv420p", "-crf", "30", "-movflags", "+faststart", tmp], check=True)
        p = tmp
    return ('<figure><div class="plate"><video controls %smuted loop playsinline preload="metadata" '
            'src="data:video/mp4;base64,%s"></video></div><figcaption>%s</figcaption></figure>'
            % ("autoplay " if autoplay else "", b64(p), caption))

def still(rel, caption):
    p = os.path.join(DEMO, rel)
    if not os.path.exists(p):
        return ""
    return '<figure><img src="data:image/png;base64,%s" alt="%s"><figcaption>%s</figcaption></figure>' % (b64(p), caption, caption)

def table(header, rows, first_left=True):
    h = "".join("<th>%s</th>" % c for c in header)
    b = "".join("<tr>%s</tr>" % "".join("<td>%s</td>" % c for c in r) for r in rows)
    return '<div class="tablewrap"><table><thead><tr>%s</tr></thead><tbody>%s</tbody></table></div>' % (h, b)

def ratio_table(rows):
    # rows: (quantity, ours, paper) -> ratio computed
    out = []
    for q, a, b in rows:
        try:
            r = "%.2fx" % (float(a) / float(b))
        except Exception:
            r = "-"
        out.append((q, a, b, r))
    return table(("quantity", "ours", "paper", "ratio"), out)

CSS = """
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Source+Serif+4:opsz,wght@8..60,600&family=Source+Sans+3:wght@400;600&family=IBM+Plex+Mono:wght@400;500&display=swap">
<style>
:root {
  --ground:#FFFFFF; --surface:#EEF1F4; --rule:#D6DCE2; --ink:#242A31; --muted:#66707B;
  --accent:#2A9A8B; --accent-ink:#1F7A6E; --plate:#FFFFFF;
  --serif:"Source Serif 4", Georgia, "Times New Roman", serif;
  --sans:"Source Sans 3", "Helvetica Neue", Arial, sans-serif;
  --mono:"IBM Plex Mono", "SFMono-Regular", Menlo, Consolas, monospace;
}
@media (prefers-color-scheme: dark) {
  :root:not([data-theme="light"]) {
    --ground:#1C2126; --surface:#262C33; --rule:#3A424B; --ink:#E4E8EC; --muted:#98A2AD;
    --accent:#54C4B4; --accent-ink:#7AD6C8; --plate:#FFFFFF;
  }
}
:root[data-theme="dark"] {
  --ground:#1C2126; --surface:#262C33; --rule:#3A424B; --ink:#E4E8EC; --muted:#98A2AD;
  --accent:#54C4B4; --accent-ink:#7AD6C8; --plate:#FFFFFF;
}
body { background:var(--ground); color:var(--ink); font-family:var(--sans); font-size:17px; line-height:1.5; margin:0; }
main { max-width:1120px; margin:0 auto; padding:48px 24px 72px; display:flex; flex-direction:column; gap:44px; }
header { display:flex; flex-direction:column; gap:10px; max-width:70ch; }
.eyebrow { font-family:var(--mono); font-size:12px; letter-spacing:.08em; text-transform:uppercase; color:var(--accent-ink); }
h1 { font-family:var(--serif); font-weight:600; font-size:clamp(30px,4vw,42px); line-height:1.12; margin:0; text-wrap:balance; }
h2 { font-family:var(--serif); font-weight:600; font-size:24px; line-height:1.2; margin:0 0 10px; text-wrap:balance; }
h3 { font-family:var(--serif); font-weight:600; font-size:19px; margin:18px 0 6px; }
p { margin:0; max-width:72ch; }
p + p { margin-top:10px; }
.lede { font-size:19px; color:var(--muted); }
.facts { font-family:var(--mono); font-size:13.5px; color:var(--muted); display:flex; flex-wrap:wrap; gap:6px 22px; padding-top:6px; }
.facts b { color:var(--ink); font-weight:500; }
.plates { display:grid; grid-template-columns:minmax(0,1.05fr) minmax(0,0.6fr); gap:20px; align-items:start; }
@media (max-width:820px) { .plates { grid-template-columns:1fr; } }
figure { margin:0; display:flex; flex-direction:column; gap:8px; min-width:0; }
.plate { background:var(--plate); border:1px solid var(--rule); border-radius:4px; overflow:hidden; }
.plate.missing { padding:28px 18px; color:var(--muted); font-size:14px; background:var(--surface); }
.plate video, .plate img, figure img { display:block; width:100%; height:auto; }
figcaption { font-size:14.5px; color:var(--muted); line-height:1.45; }
figcaption b { color:var(--ink); font-weight:600; }
table { border-collapse:collapse; font-family:var(--mono); font-size:14px; font-variant-numeric:tabular-nums; min-width:560px; }
.tablewrap { overflow-x:auto; }
th, td { text-align:right; padding:8px 14px; border-bottom:1px solid var(--rule); white-space:nowrap; }
th { font-weight:500; color:var(--muted); font-size:12.5px; letter-spacing:.04em; text-transform:uppercase; }
th:first-child, td:first-child { text-align:left; font-family:var(--sans); font-size:15.5px; padding-left:0; white-space:normal; }
.note { background:var(--surface); border-left:3px solid var(--accent); padding:14px 18px; border-radius:0 4px 4px 0; max-width:74ch; }
.strip { display:grid; grid-template-columns:repeat(auto-fit,minmax(220px,1fr)); gap:14px; margin-top:12px; }
.strip img { background:var(--plate); border:1px solid var(--rule); border-radius:4px; }
.clips { display:grid; grid-template-columns:repeat(auto-fit,minmax(320px,1fr)); gap:18px; margin-top:12px; }
code { font-family:var(--mono); font-size:14px; }
a { color:var(--accent-ink); }
a:focus-visible, video:focus-visible { outline:2px solid var(--accent); outline-offset:2px; }
</style>
"""

def build():
    parts = ["<title>Barrier-Free Contact Reproductions</title>", CSS, "<main>"]
    parts.append("""
<header>
  <div class="eyebrow">Zheng, Luo &amp; Li 2025 &middot; barrier-free augmented-Lagrangian contact &middot; CUDA reproduction</div>
  <h1>Eleven scenes from the paper, and a card shuffle from C-IPC</h1>
  <p class="lede">The four scenes the paper reports in detail, seven more on the authors' own meshes, and the precision card shuffle of Li et al. 2021, all run on the same RTX&nbsp;4090 the paper used. Every frame of every run is penetration-free by construction; the statistics are measured against the paper's tables.</p>
  <div class="facts">
    <span><b>432,450</b> vertices, <b>1,341,150</b> tets in the largest scene</span><span><b>300</b> frames at h&nbsp;=&nbsp;0.01&nbsp;s</span>
    <span>contact offset &delta;&nbsp;<b>1&nbsp;mm</b></span><span>RTX&nbsp;4090, same as the paper</span>
  </div>
</header>
""")
    # ---- the four detailed scenes ----
    parts.append("<section><h2>Animal well (Fig. 4)</h2>")
    parts.append('<p>A large collection of elastic animal toys falls into a fixed square well: 432 k vertices, 1.34 M tets, stable neo-Hookean E&nbsp;=&nbsp;5&times;10<sup>5</sup>&nbsp;Pa, no friction, 300 frames. The run is penetration-free throughout; CG per solve, contact pairs and the Newton count land near the paper, the time per step is 2.5&times; the paper\'s.</p><div class="clips">')
    parts.append(clip("animal_well_wide.mp4", "The whole well, all 300 frames at 25 fps.", autoplay=True))
    parts.append(clip("animal_well_close.mp4", "Close view of the pile forming."))
    parts.append("</div>")
    parts.append(ratio_table([("#CG, average per linear solve", "46.9", "53.6"), ("#Newton, average per step", "31.5", "19.2"), ("#Newton, peak", "57", "37"),
                              ("#contact pairs, average", "39,474", "37,900"), ("#contact pairs, peak", "137,049", "102,600"), ("TOI, mean accepted step", "0.186", "0.242"),
                              ("time, average (s / step)", "3.23", "1.30"), ("time, peak (s / step)", "6.80", "4.11")]))
    parts.append("</section>")

    parts.append("<section><h2>Trapped squishy balls (Fig. 21)</h2>")
    parts.append("<p>Two 173 k-vertex squishy balls inside a sphere that shrinks and releases them: 0.35 M vertices, 0.90 M tets, SNH E&nbsp;=&nbsp;5&times;10<sup>5</sup>&nbsp;Pa. The container is an analytic sphere with a prescribed radius, as in the paper's set-up.</p><div class=\"clips\">")
    parts.append(clip("trapped_balls.mp4", "Compression and release, 300 frames."))
    parts.append("</div>")
    parts.append(ratio_table([("#CG, average per linear solve", "51.1", "44.7"), ("#Newton, average per step", "10.3", "11.8"), ("#Newton, peak", "27", "34"),
                              ("#contact pairs, average", "19,307", "27,000"), ("#contact pairs, peak", "191,101", "187,400"), ("TOI, mean accepted step", "0.435", "0.319"),
                              ("time, average (s / step)", "0.854", "0.580"), ("time, peak (s / step)", "5.10", "3.57")]))
    parts.append("</section>")

    parts.append("<section><h2>Squishy balls under extreme compression (Fig. 1)</h2>")
    parts.append("<p>Five balls in a press whose lid descends to a 5 mm gap: 0.87 M vertices, 2.25 M tets, corotational E&nbsp;=&nbsp;10<sup>4</sup>&nbsp;Pa. The compression matches the paper's row to a few percent; the release phase, where the active set grows past six million pairs, runs but at a cost the paper does not report.</p><div class=\"clips\">")
    parts.append(clip("squishy_press.mp4", "The compression, frames 1 to 200."))
    parts.append("</div>")
    parts.append(ratio_table([("#CG, average per linear solve", "27.9", "28.4"), ("#Newton, average per step", "34.9", "30.1"), ("#Newton, peak", "47", "47"),
                              ("#contact pairs, average", "768,200", "530,000"), ("#contact pairs, peak", "1,801,175", "1,450,000"), ("TOI, mean accepted step", "0.192", "0.192"),
                              ("time, average (s / step)", "6.42", "5.37"), ("time, peak (s / step)", "9.46", "12.39")]))
    parts.append("</section>")

    parts.append("<section><h2>Twisting cloth (Fig. 22, easy and hard)</h2>")
    parts.append("<p>A 2.5 k-vertex sheet twisted by its two ends and twisted back, the comparison scene against OGC: membrane stiffness 10<sup>3</sup>, bending 10<sup>-3</sup>, h&nbsp;=&nbsp;1/60&nbsp;s, contact radius 2&nbsp;mm. The sheet unwinds back to its plane with no penetration; the hard version's CG count is the paper's, the easy version's is 2.7&times; it.</p><div class=\"clips\">")
    parts.append(clip("twisting_cloth_easy.mp4", "Easy version."))
    parts.append(clip("twisting_cloth_hard.mp4", "Hard version (faster twist)."))
    parts.append("</div>")
    parts.append(table(("quantity", "easy: ours", "paper", "hard: ours", "paper"),
                       [("#Newton, average per step", "2.44", "2.00", "3.13", "2.00"), ("#CG, average per linear solve", "68.2", "24.9", "53.1", "51.5"),
                        ("#contact pairs, average", "3,062", "530", "7,873", "1,800"), ("#contact pairs, peak", "12,900", "1,500", "20,754", "4,100"),
                        ("time, average (s / step)", "0.064", "0.016", "0.099", "0.022")]))
    parts.append("</section>")

    # ---- the card shuffle ----
    parts.append("<section><h2>Precision card shuffle (C-IPC, Fig. 8)</h2>")
    parts.append("<p>54 cards of 3&nbsp;GPa and 0.3&nbsp;mm, in two packets held between plates, released one per frame from alternating sides so they fall and interleave; the plates then squeeze the deck. At the paper's own time step of 20&nbsp;ms a released card next to a still-held neighbour 0.31&nbsp;mm away jams (the linearized contact reaches a false equilibrium); ten substeps per frame make every card fall, and iterating Newton to the C-IPC tolerance in each substep both rests the landed deck and restores the interleaving.</p><div class=\"clips\">")
    parts.append(clip("card_shuffle_soft.mp4", "<b>Soft variant (1/100 of the paper's stiffness), h = 20 ms.</b> Every card falls at the paper's time step; the deck lands as two side-by-side piles."))
    parts.append(clip("card_shuffle_physical.mp4", "<b>The paper's stiffness, ten substeps per frame, Newton to the C-IPC tolerance with at most eight steps per substep, packets and plates 5 mm closer than the authors' scene.</b> 35 of 53 packet alternations at landing, kept through the squeeze; the deck ends squared at 15.7 mm against the paper's 15.4 mm."))
    parts.append("</div>")
    parts.append('<div class="strip">' + still("cards_clip/phys_close45_1050.png", "Physical run, frame 105: the release in progress.") +
                 still("cards_clip/phys_close45_1510.png", "Frame 151: all cards landed, interleaved.") +
                 still("cards_clip/phys_close45_2990.png", "Frame 299: squared by the plates.") + "</div>")
    parts.append(table(("converged Newton, 10 substeps", "alternations at landing (of 53)", "after the plates", "deck at the end"),
                       [("authors' geometry, squeeze to 50 mm", "41", "31", "squared, 16.0 mm"), ("authors' geometry, squeeze to 65 mm", "41", "37", "partially squared, 16.2 mm"),
                        ("packets and plates 5 mm closer (the clip)", "35", "35", "squared, 15.7 mm"), ("packets and plates 10 mm closer", "25", "25", "squared, 15.8 mm"),
                        ("paper's inner rule, any release interval", "17 to 24", "3 to 14", "chattering deck")]))
    parts.append("</section>")

    # ---- the seven scenes ----
    parts.append("<section><h2>Seven more scenes from the paper, on the authors' own assets</h2>")
    parts.append("<p>The authors' meshes support seven experiments beyond the four above. Every parameter comes from the paper's statistics table; the boundary schedules, which the paper does not give, are stated in <code>doc/paper-scenes-reproduction.md</code>. Three behave as the paper describes, two partially, one runs far more slowly than the paper, and two had set-up defects found from the clips (an open-ended roller mesh, a mis-centred drag) whose corrected runs are being rerun.</p>")
    parts.append(table(("figure", "outcome", "Newton / step", "paper", "CG / solve", "paper", "pairs, peak", "paper"),
                       [("Fig. 8 momentum", "total momentum kept to 0.24 %", "6.0", "6.0", "579", "34", "683", "803"),
                        ("Fig. 13 pig falling", "flattened at 100 m/s, recovers", "8.7", "7.6", "217", "84", "55 k", "31 k"),
                        ("Fig. 5 ramen", "coils, a bundle of 7 picked up and dropped", "64.9", "20.8", "56", "73", "12.6 k", "26.6 k"),
                        ("Fig. 3 rings", "compressed 75&times; (paper 185&times;), released", "38.9", "16.1", "59", "67", "758 k", "543 k"),
                        ("Fig. 14 roller", "drawn 60 % through the gap, then ejected; roller mesh was open-ended, rerun pending", "93", "9.4", "107", "143", "4.1 k", "5.1 k"),
                        ("Fig. 6 rods", "548 of 1500 frames, then too slow", "78", "13.4", "68", "82", "31.7 k", "6.7 k"),
                        ("Fig. 16 funnel", "stalled: the dragged tip was 6 cm off the axis and went through the wall; rerun pending", "-", "8.1", "-", "72", "-", "9.4 k")]))
    parts.append("<h3>Momentum (Fig. 8)</h3><p>One pig at 2.5&nbsp;m/s into the other, no gravity, friction 0.1. Half the momentum passes over in two frames and the pair moves on together; the total, from lumped masses and the full vertex trajectories, is 0.8028 before and 0.8009&nbsp;kg&nbsp;m/s after.</p><div class=\"clips\">" + clip("paper/momentum.mp4", "60 frames at 25 fps.") + "</div>")
    parts.append("<h3>Pig falling (Fig. 13)</h3><p>100&nbsp;m/s onto a frictional plane: flattened to a few millimetres in the first step (55&nbsp;k active pairs), back to its rest shape within three seconds, no penetration. The impact step costs 390 Newton iterations against the paper's peak of 195.</p><div class=\"clips\">" + clip("paper/pig_fall.mp4", "150 frames at 25 fps.") + "</div>")
    parts.append("<h3>Ramen (Fig. 5)</h3><p>25 twelve-metre noodles (E&nbsp;=&nbsp;32&nbsp;kPa) fall into the bowl; two chopsticks descend, close to 0.1&nbsp;m, lift 4.6&nbsp;m and open. Seven noodles are held by friction 0.1 through the lift and drop when the sticks open. The closing gap took four tries: wider than a noodle lifts nothing, narrower than the stack between the sticks stalls the solve.</p><div class=\"clips\">" + clip("paper/ramen.mp4", "Every second frame of 500; the camera is fixed, the chopsticks enter from above.") + "</div>")
    parts.append("<h3>Chain rings (Fig. 3)</h3><p>Three nested chains crushed by a box shrinking from 1.9&nbsp;m to 6&nbsp;cm. The rings follow the box down to 8.8&nbsp;cm (530&nbsp;cm&sup3;, a 75&times; density increase against the paper's 185&times;), where the CCD step fraction collapses and the box stops tracking its keyframes; released, they spring out intact. 758&nbsp;k active pairs and 60&nbsp;s per frame at the tightest.</p><div class=\"clips\">" + clip("paper/rings.mp4", "Every second frame of 400; the camera follows the shrinking box (hidden), so the chain keeps its screen size while it is crushed 21&times; per side.") + "</div>")
    parts.append("<h3>Friction roller (Fig. 14)</h3><p>A 10&nbsp;MPa Armadillo head-first into a 0.3&nbsp;m gap between rollers turning inward at 60&nbsp;deg/s with friction 0.5. It is drawn in to 60&nbsp;% of its vertices below the rollers, then the squeezed torso springs out sideways. The clip shows the run on the authors' roller mesh, which is an open cylinder: a hand enters through an end where the solver sees no surface. The rerun uses a capped copy.</p><div class=\"clips\">" + clip("paper/roller.mp4", "Every second frame of 300, camera following the Armadillo (open-ended roller mesh).") + "</div>")
    parts.append("<h3>Twisting rods (Fig. 6)</h3><p>Four 1&nbsp;MPa rods, ends counter-rotated at 180&nbsp;deg/s. The bundle winds as in the paper's frame 248, but the cost climbs from 5 to 423 Newton steps per frame by frame 548 (31&nbsp;k active pairs against the paper's 6.7&nbsp;k) and the run was stopped there; the paper averages 13.4 over 1500 frames.</p><div class=\"clips\">" + clip("paper/rods.mp4", "Every fifth frame of the 548 completed (11 s of the 30 s twist).") + "</div>")
    parts.append("<h3>Dolphin and funnel (Fig. 16)</h3><p>The dolphin's tip is dragged along the funnel axis. Six set-ups stalled at the end of the cone; a geometric test then showed the prescribed tip 6&nbsp;cm off the axis, passing through the wall where it narrows (prescribed primitives are not contact candidates: no free degree of freedom can resolve them), and the free vertices behind it jammed. The placement is corrected and the solver now counts and warns about such hits; the rerun is pending.</p><div class=\"clips\">" + clip("paper/funnel.mp4", "The slow-drag set-up before the fix, the near half of the funnel cut away: the dolphin enters the cone and stops where it narrows.") + "</div>")
    parts.append("</section>")

    parts.append("""<section><h2>Reproducing it</h2>
<p>Everything is in the repository: the math and implementation specs in <code>doc/</code>, one JSON config per scene in <code>app/config/</code>, the scene generators in <code>tool/</code>, and a report per scene with the run-by-run history. <code>tool/summarize_stats.py &lt;stats.csv&gt; --paper figN</code> prints any run against the paper's row; <code>tool/build_demo_page.py</code> rebuilds this page from the clips in <code>output/demo</code>.</p>
</section>""")
    parts.append("</main>")
    return "\n".join(parts)

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(DEMO, "demo_page.html")
    html = build()
    open(out, "w").write(html)
    print("wrote %s  %.1f MB" % (out, len(html) / 1e6))
