# S4 final whole-branch review — `s4-scene` ad87e43..3a100e6 (2026-10-07)

**Scope and method.** The brief (final-review-brief.md), the package (49 first-parent commits, the diff over S4's paths and
the two src/ exceptions), the ledger (progress.md), the plan, the spec, the write-up (doc/aero-s4-teaser.md §0, §2.1–§2.3, §3,
§3.4, §4, §5), README's S4 rows and regeneration section, the task reviews and re-reviews, and the kept round-3 outputs
(output/s4/teaser_r3: ledger.csv, air_ledger.csv, stats.csv, aero_run.log, run.txt, resolved_config.json, the 401 bgeo frames,
the 101 dumps, check_teaser.txt/.json) and output/s4/video. Read-only on the repository (`git status` clean before and after;
HEAD 3a100e6). Run: the CPU tools (pytest tool/plane: 237 passed; the scene generator into a temp directory; python over the
CSVs, the bgeo frames and the dumps; aero_video.py), and the viewer briefly (3 frames of the README's side-view command into a
temp directory). Not run: anything that simulates (the relaxation, the IK, the bake, the two runs), as instructed.

**Summary.** The deliverable is honest: every number in §5 that I recomputed from the kept files holds to the last digit, the
three rounds are recorded as what they are, the committed teaser.json is the generator's bare output byte for byte and the
run's (e9944b1, unchanged since), the shell-only and free-fall scenes are byte-identical to Task 4's, and the two src/
changes are small, tested, baseline-identical and documented in S3's spec and the schema doc. What remains is one false
universal in the exit table's "carried" row (the dye's reach "in every dump" — not at the jet's start-up; the conclusion
holds), a handful of stale sentences the five fix rounds left behind (the spec's status header and two defaults, F2's h0,
"the one change under src/", two test counts, one uncited sample), three small guards in the check tools and one `set -o
pipefail`. One fix dispatch covers all of it; no run, no C++ change.

**Verdict: ready to tag `s4-teaser` after ONE fix dispatch** (14 fix-now items below, then a scoped re-review of its diff
and a pytest rerun). Findings: 0 Critical, 1 Important, 16 Minor.

---

## 1. Cross-cutting findings (severity, file:line)

### Critical
None.

### Important

**I1 — The exit table's "carried" row states a universal that the dumps contradict** (doc/aero-s4-teaser.md:2162; also
:2171–2172). The row says "the dye fades within 0.27 m of the outlet in every dump, whatever the plane does". I scanned all
101 dumps with air_reach.py's own selection (dye ≥ 0.05): the dye reaches 0.399 m past the outlet at frame 28 and more than
0.30 m at frames 24–40 (the jet's start-up); over frames 120–400 it reaches 0.220–0.282 m (the doc's "0.23 to 0.27" is the
seven sampled dumps). The conclusion stands — after the release (frames ≥ 192) the dye ends at x ≤ 0.957 m and the plane is
at x ≥ 1.094 m — but the sentence as written is false, in the row the whole review is for. The same bullet (:2171–2172) gives
the jet "10.1–10.8 m/s at x 1.0 m and 6.3–7.1 m/s at x 1.3 m over frames 208–216": those are the two sampled dumps 208 and
216; dump 212 gives 9.51 and 7.89 m/s (my recomputation; the Task 6 re-review's N1 found the same). Fix: "in the dumps after
the jet's start-up (frames 120–400: 0.22–0.28 m)" and "at frames 208, 212 and 216: 9.5–10.8 and 6.3–7.9 m/s" (or scan every
dump in air_reach.py and quote its ranges).

### Minor

**M1 — The summary sentences keep the "push the sheet is denied" reading that §3.4.3 withdrew.** §3.4.3 (:1914–1922) concludes
the air-side +0.02–0.04 N along x is the staircase's tangential mismatch (`mom_tan`), "not a push the sheet is denied". The
overview (:58, "the walls' push along x does not reach the sheet"), the §5 row's parenthesis (:2162, "the air pushes +0.02 to
+0.04 N forward on the walls … while the sheet feels −0.000 to −0.005 N"), the §5 bullets (:2170–2176, "On the walls the air
pushes it forward with +0.02 to +0.04 N") and README.md:86–88 ("The jet reaches the released plane and pushes its walls
forward, but the coupling transfers pressure only") all carry the earlier framing (Task 5 re-review M-n1). The verdict (FAIL)
is the same either way; the reasoning should be one reading: the air-side budget registers an artifact, the sheet's J·n is
about zero along x for a sheet lying along the flow, and the lift never reaches the weight.

**M2 — F2's statement cites the superseded coupled step.** doc/aero-s4-teaser.md:605 "the coupled teaser steps at the air's
CFL step (h0 4.9e-5 s), far below it" and doc/aero-s4-implementation-plan.md:78 "because its step is the air's CFL step h0 =
4.9e-5 s": the teaser's step is 1.95e-4 s (12.8 × below the 2.5 ms; the strip moves 0.04 mesh edges per step). The reason
for the shell-only throw's 2.5 ms is stated (:36–41, :74, :592–605, plan:78); only the number is stale.

**M3 — "the one change under src/ S4 makes"** (doc/aero-s4-teaser.md:620): there are two (F1 and `air_triangles`, plan
Global Constraints :15).

**M4 — The spec's header and three defaults are pre-build.** doc/aero-s4-spec.md:3 "Status: v0.1, 2026-10-04, written while
S2 is being built; parameters … marked (from S2/S3) and fixed when those land" (S2's spec got its "built" header in its final
review; S4's is cited everywhere "with its as-built amendments"); :16 "(from S3 §6: 1.7–45 h)" (as built 1.39 h); :29
"`layer_gap`, default 4 mm" and :33 "the default is the card's convention `k_bend = D/2`" (gen_paper_plane.py:36–37, :348–362:
the defaults are 6 mm and 10 × D/2 since 140deb9; the plan's Global Constraints say so); :29 "(within the contact `d_hat`: a
rest contact pair, not a penetration …)" about the flap's wing crease 0.68 mm under the wing — at `d_hat` 1e-4 and ξ 1e-4 the
pair target is 0.2 mm, so 0.68 mm is no rest contact pair (the pairs at V that were inside the offset were opened by the
relaxation, :251–253); the parenthesis dates from the spec's ~1 mm `d_hat`.

**M5 — Stale test counts.** doc/aero-s4-teaser.md:91 "`test_gen_teaser_scene.py` (41 tests)" — 55 collected; :1278
"`test_check_teaser.py` (10 tests, no GPU)" — 16 collected (pytest --collect-only; the suite's 237 = 41+20+18+16+16+41+55+7+8+15).

**M6 — An uncited sample.** doc/aero-s4-teaser.md:2084 "(the review's sample of that dump agrees within 0.3 m/s)" cites
numbers in no kept file (Task 6 re-review N3). Delete the clause.

**M7 — Three landing-cell nits.** :1983 "on the floor to the end" while check_teaser.json says `on_floor_at_end` false (0.42 mm
above at frame 400; §5 :2164 has it right: "in contact at 60 of the 111 frames after"); :1780 "for 20 ms (0.965–0.970 s)" —
the frames show +0.029/+0.030/+0.031/+0.019 m/s at 0.960–0.975 s (M-n3); :2155 "lands 68 ms after the no-air throw" uses
frame 290's 1.45 s while :2164 and :1945 give the step's first pair at 1.4475 s (65 ms) — say which.

**M8 — check_teaser.py's exit status ignores the sweep's reports.** tool/plane/check_teaser.py:1355–1357: `ok` is mom_err,
nonfinite, hand, self_intersections, floor_never_below and leak; `sweep_reports` is printed (:971) and in the JSON but not
judged. README.md:181–184 now calls the log "the coupled run's penetration evidence", so a run whose log reports violations
exits 0. One term (`v["sweep_reports"] == 0`) and a test on a log with one violation line.

**M9 — `--watch` ignores `--log`.** check_teaser.py:1259–1263 and :1282 read `<run>/aero_run.log`; main passes `a.log` to
`analyse` only (:1344–1347). The refusal's own advice ("or name it with --log") does not work for `--watch`.

**M10 — check_throw.py treats a missing log as no violations.** tool/plane/check_throw.py:121–126 returns `{}` for an absent
file; :313 always builds `<run>.log`. Its JSON feeds `--baseline`; the README's `tee` makes the log exist, but a reader who
runs cs_run without it gets a silent "0 violations". Mirror check_teaser's `require_log` (refuse when the scene's sweep is on
and the log is absent).

**M11 — The README's `tee` lines lose the runs' exit status.** README.md:195, :199: without `set -o pipefail` a crashed
`cs_run`/`aero_run` returns `tee`'s 0; the checks never judge completeness. One line at the top of the block.

**M12 — The bare-run SHA chain is not pinned.** test_relax_plane.py:45–46's `generated` fixture runs the generator with
`--layer-gap 6 --k-bend-factor 10` explicitly; test_gen_paper_plane.py:41 runs it bare but checks k_bend and the mesh, not the
OBJ's SHA against `relaxation.input_obj_sha256`. The README (:179–180) rests on "the generators' defaults are the committed
recipe". Drop the two flags in the fixture (one line); if it then fails, that is a finding.

**M13 — F1 is not carried by the solver's own specs.** doc/al-ipc-math-spec.md:224–231 (§3.7 Bending) writes the energy as
k_b |ē|/h̄ (θ − θ̄)² with no wrap; doc/al-ipc-implementation-spec.md:614–621 (6.4b) likewise; doc/aero-s3-spec.md has no
mention. src/fem/bending.cu:44–54 (`wrap_pi`), :84 and :107 now take θ − θ_rest to (−π, π]. The S4 docs (teaser §2.3, plan
:15) and the commit record it; one sentence in MS §3.7 ("the difference wrapped to (−π, π]; S3 follow-up F1, 8b61726") keeps
the inherited spec true. (If the controller prefers S3's stream to own it at the merge, record it there instead.)

**M14 — The ledger's round-2 stop time.** progress.md:94–95 say round 2 was stopped "at t = 1.147 s (frame 229)" and "11,217 s
wall for 1.147 s"; output/s4/teaser_r2/ledger.csv's last step is t = 1.15407 s (23,774 steps), as the write-up says (:1762–1763,
"to t = 1.1541 s, frames 0–230"). The controller's reading at the stop; the doc is right.

**M15 — The Task 2, 3 and 4 review and re-review files are not in .superpowers/sdd/aero-s4-implementation-plan/** (the
directory has task-1-review.md and the Task 5–7 files; the ledger's lines 41, 48, 70, 74 summarize the missing ones and the
brief lists their parked minors). Traceability only.

**M16 — The viewer's fixed colour range has no automated test.** test_aero_view_cli.py's 20 tests cover `--view-box` and the
parse-time `--camera` check; the range fixed over the selected dumps is exercised by the recording and logged
(output/s4/video/range_scan.log:4 "the colour range, fixed over the 101 dumps … speed 0 to 13.48 m/s"; side.log) — a GUI
binary and a run are needed, so a CPU test is not available. Known limitation.

---

## 2. The adjudication table

Every item of the brief's list, plus this review's findings. "Fix now" = in the ONE fix dispatch; "KL" = known limitation
(stated where named, no change); "drop" = no action.

| # | item (source) | adjudication | reasoning |
| --- | --- | --- | --- |
| 1 | Task 1 parked minor 9: three point–segment routines (gen_paper_plane.py:47, panel_mesh.py:44/:253, crease_pattern.py:303), two convex-inside tests (panel_mesh.py:53, crease_pattern.py:104), generate() 194 lines (gen_paper_plane.py:132–326) | drop | a refactor is not a release item; the outputs are pinned byte for byte (test_relax_plane's SHA chain), so it can be done later with a safety net |
| 2 | Task 3 minor 4: three quarters of the 200 Hz keys checked for rigidity only | drop | the keys were re-derived by the Task 3 reviewer to 4.4e-16 against independent profiles; the test's strength is not what the tag rests on |
| 3 | Task 3 minor 5: link assignment unchecked against the source meshes | drop | the collider's links were verified by the reviewer; a test would re-read the STL assets for no new evidence |
| 4 | Task 3 minor 7: bake() 238 lines | drop | code size only |
| 5 | Task 3 minor 8: the collider's topology (697 non-manifold edges, 462 pieces) unbounded in tests | drop | a tri collider for contact needs no manifoldness; the number is a property of per-link decimation, recorded in the Task 3 review |
| 6 | Task 4 residual: relax_plane's temporaries on a failed write (relax_plane.py:444–456) | drop | the JSON-then-OBJ `os.replace` order is right; a stray `.tmp` beside the asset after a crash is visible and harmless |
| 7 | Task 4 residual: the record's `criteria` lists fewer checks than the tool now makes (plane_a4.json `relaxation.criteria`) | KL | stated at doc:251–253; rewriting the record means a GPU rerun of the relaxation for a cosmetic field |
| 8 | Task 4 residual: generate()'s own defaults (0.004, k_bend_factor None; gen_paper_plane.py:132) differ from the CLI's (6 mm, 10) | drop | the CLI is the documented entry and its defaults are tested (test_gen_paper_plane.py:41, :312); programmatic callers pass arguments |
| 9 | Task 4 residual: crease/bend/disp measured before the strip snap | KL | the committed plane's strip moved 0 (doc:251), so the recorded numbers are unaffected |
| 10 | Task 4 residual: no test pins "bare run == committed recipe" (M12) | fix now | one line in test_relax_plane.py:45–46 pins the README's claim at the SHA level |
| 11 | Task 7 re-review nit: test_scene_build.cpp:402–407's section-7 header not extended for the in-code non-range refusal | drop | a comment; nothing false |
| 12 | Task 6 residual: check_teaser.py's exit code ignores sweep reports (M8) | fix now | the README calls the log the penetration evidence; one term and one test |
| 13 | Task 6 residual: README's `tee` lines without `set -o pipefail` (M11) | fix now | one line; a crashed run must not read as a passing check |
| 14 | Task 6 residual: check_throw.py treats a missing log as no violations (M10) | fix now | the same guard as check_teaser's `require_log`; its JSON feeds `--baseline` |
| 15 | Task 6 residual: the dye's fading cause unmeasured | KL | stated at doc:2085–2090 (a grid channel advected every step; the cause not measured); the exit row no longer leans on the dye |
| 16 | Task 6 re-review N1: ranges quoted over more dumps than sampled; "in every dump" (I1) | fix now | a false universal in the exit row; the conclusion holds and the wording is one sentence |
| 17 | N2: `--watch` ignores `--log` (M9) | fix now | pass `a.log` to `watch` |
| 18 | N3: doc:2084 "the review's sample" (M6) | fix now | delete the clause |
| 19 | N4: doc:1278 "10 tests" (M5) | fix now | with doc:91 |
| 20 | Task 5 M-n1: the overview's old M5(b) reading (M1) | fix now | one reading of the +x on the walls, in four places |
| 21 | M-n2: test counts in the doc (M5) | fix now | — |
| 22 | M-n3: the interval label at :1780 (M7) | fix now | a number in a verdict cell |
| 23 | M-n4: the tool's verdict-line parenthesis | drop | cosmetic; the JSON carries the booleans |
| 24 | M-n5: three behaviours unpinned by the new tests | drop | the verdicts were recomputed by hand in two reviews and here; test strength only |
| 25 | M-n6: "on the floor to the end" at :1983 (M7) | fix now | the tool says otherwise (0.42 mm above at frame 400) |
| 26 | M-n7: 2855268's subject vs its body | drop | history |
| 27 | M-n8: no pointer to `--baseline … --frames A:B` in the doc's tool paragraph | drop | the tool's docstring documents it; the kept tables are regenerable |
| 28 | S3 follow-up F2: the teaser's step cannot hit it, the shell-only throw runs at 2.5 ms for that reason — stated? (M2) | fix now | stated (doc:36–41, :74, :592–605; plan:78), but with h0 4.9e-5 for the teaser; it is 1.95e-4 |
| 29 | The limitations once, in one place: the flaps and the second keel layer uncoupled; the jet 5 cells across; the splitting error 4×; the pocket mechanism (S3's known limitation, S4's mask the mitigation); the drooped tips; 10 × D/2 | KL (stated) | doc §5 :2179–2186 is the place; README:89–92 and spec §3 :55 mirror it; the pockets at :2188–2189 and README:81–83 |
| 30 | The 0.68 mm rest contact at V | drop from the limitations; fix the parenthesis (M4) | after the relaxation no pair sits inside the offset; the far end's 0.68 mm is outside ξ + d_hat = 0.2 mm |
| 31 | F1 not in the solver's specs (M13) | fix now | one sentence in doc/al-ipc-math-spec.md §3.7 (or recorded for S3's merge, the controller's choice) |
| 32 | The spec's stale header, markers and defaults (M4) | fix now | the spec is cited "with its as-built amendments" |
| 33 | "the one change under src/" (M3) | fix now | one phrase |
| 34 | The ledger's 1.147 s (M14) | controller's note | one number in progress.md:94–95 |
| 35 | The Task 2/3/4 review files absent (M15) | drop | the ledger's summaries stand in |
| 36 | The viewer's fixed range untested (M16) | KL | needs the GUI binary and a run; the recording's log is the evidence |

**Fix-now items: 14** (I1, M1–M13), all in one dispatch: 10 are wording or number corrections in doc/aero-s4-teaser.md, the
spec, the plan, README.md and MS §3.7 (none changes a verdict); 3 are small guards in check_teaser.py/check_throw.py with a
test each; 1 is a test fixture line; 1 is `set -o pipefail`. No run, no C++ change; pytest reruns after it.

---

## 3. Document inconsistencies (where | what it says | the fact)

| where | says | fact |
| --- | --- | --- |
| doc/aero-s4-teaser.md:2162 | the dye fades within 0.27 m "in every dump" | 0.399 m at frame 28; 0.220–0.282 m over frames 120–400 (all 101 dumps scanned) |
| doc/aero-s4-teaser.md:2171–2172 | the jet 10.1–10.8 / 6.3–7.1 m/s "over frames 208–216" | dumps 208 and 216; dump 212: 9.51 / 7.89 m/s |
| doc/aero-s4-teaser.md:58, :2162, :2170–2176; README.md:86–88 | the walls' push along x "does not reach the sheet" | §3.4.3 :1917–1919: the air-side +x is the staircase's tangential artifact, not a push the sheet is denied |
| doc/aero-s4-teaser.md:605; doc/aero-s4-implementation-plan.md:78 | the coupled teaser steps at h0 4.9e-5 s | 1.95e-4 s (teaser.json, resolved_config.json, ledger.csv: 9,600 steps at 1.95e-4) |
| doc/aero-s4-teaser.md:620 | "the one change under src/ S4 makes" | two: 8b61726 (F1) and fa2e45e (+ c626aa5's comment) |
| doc/aero-s4-spec.md:3 | v0.1 "written while S2 is being built; parameters … fixed when those land" | as built, 2026-10-07 |
| doc/aero-s4-spec.md:16 | the run "(from S3 §6: 1.7–45 h)" | 1.39 h (run.txt: 4,994 s) |
| doc/aero-s4-spec.md:29 | `layer_gap` "default 4 mm" | 6 mm (gen_paper_plane.py:36; plan :18) |
| doc/aero-s4-spec.md:33 | "the default is the card's convention `k_bend = D/2`" | 10 × D/2 (gen_paper_plane.py:37, :362; plane_a4.json k_bend 9.1575e-4) |
| doc/aero-s4-spec.md:29 | the 0.68 mm clearance "within the contact `d_hat`: a rest contact pair" | ξ + d_hat = 0.2 mm; no pair inside the offset after the relaxation (doc:253) |
| doc/aero-s4-spec.md:41 | retract "(0.95–1.4 s: the hand opens … and the arm pulls back and down)" | as built a 0.05 s follow-through then the retract 1.0–1.4 s (plan :19, hand_meta.json `release`); the plan has it, the spec's phase list does not (minor) |
| doc/aero-s4-teaser.md:91 | test_gen_teaser_scene.py "(41 tests)" | 55 |
| doc/aero-s4-teaser.md:1278 | test_check_teaser.py "(10 tests, no GPU)" | 16 |
| doc/aero-s4-teaser.md:2084 | "the review's sample of that dump agrees within 0.3 m/s" | no kept file |
| doc/aero-s4-teaser.md:1983 | the landing "on the floor to the end" | check_teaser.json `on_floor_at_end` false (0.42 mm above at frame 400); §5 :2164 is right |
| doc/aero-s4-teaser.md:1780 | v_x above the no-air throw "for 20 ms (0.965–0.970 s)" | 0.960–0.975 s, the peak at 0.965–0.970 s |
| doc/aero-s4-teaser.md:2155 vs :2164, :1945 | "68 ms after the no-air throw" vs "first contact at 1.4475 s" | 1.45 − 1.3825 = 67.5 ms (the frame); 1.4475 − 1.3825 = 65 ms (the step) |
| doc/al-ipc-math-spec.md:224–231 | U_bend with θ − θ̄ unwrapped | wrapped to (−π, π] since 8b61726 |
| progress.md:94–95 | round 2 stopped at t = 1.147 s | 1.15407 s (teaser_r2/ledger.csv, 23,774 steps); the doc :1762 says 1.1541 s |

Consistent (checked, no issue): the configuration's provenance in spec §3 :53, plan :20 and README :80–84 (L_b 4, K_min 2,
rel_tol 1e-4 the user's ruling; h0 1.95e-4 = 0.5 × 0.0078125 / 20 rounded down to three digits; the mask 4,158 of 5,718); the
build presets (README:167–168, :178 and app/aero_view/README.md:18: preset `win-release-gui-double`, directory
`build/win-release-gui`, as CMakePresets.json); `uv sync --group robot` (pyproject's `[dependency-groups] robot`); the S3 spec
§5 :484–489 and doc/al-ipc-implementation-spec.md:315 carry `air_triangles`; the §4 frame-260 jet numbers equal
air_reach.log; the §4 media sizes equal `git cat-file -s`; the §3.4.5 cost table equals the ledger.

---

## 4. What the final logs show, and whether they suffice

- **output/s4/final/ctest_s4.txt**: `ctest -R "test_scene|test_couple|test_bending" -j 1` on build/win-release-double, tree
  3a100e6 (tree.txt): 12/12 passed in 42 s — test_bending, test_bending_device (F1's across-the-cut hinge lives there),
  test_couple_facade_smoke, _operators, _oracles, _redo, _scalar, _sweeps (section (l): the masked sheet through the driver —
  WallOps counts the coupled triangles' walls only, N^T J exactly 0 on a vertex only the masked triangle has),
  test_scene_buffers, _build (section 7: the mask's order against a scrambled OBJ, the range's upper end, the in-code
  refusals), _config (parse, the five refusals, the round trip), _time.
- **output/s4/final/pytest_plane.txt**: 237 passed in 58 s on 3a100e6 (2 third-party deprecation warnings). My rerun on the
  same tree: 237 passed, 58 s; none skipped, so test_aero_view_cli's 20 ran against the GUI binary.
- **Sufficient for the tag.** The runner's last source change is c626aa5 (a comment in wall_ops.h); the run's binary was built
  from fa2e45e's sources (run.txt: e9944b1 clean; doc:1824–1825), and `git log --first-parent -- src app test` shows no other
  S4 change under src/ after it (app/aero_view in 899d3f1 is the viewer, built separately and covered by its CLI tests and the
  recording). src/cirrus: no S4 commit touches it. No TU mixes contact_solver and Cirrus headers (test_couple_sweeps.cu:60–85,
  aero_simulator.cu:2–21, scene_desc.cpp:8–22 include couple/, scene/, contact/, fem/, core/ only).
- **After the fix dispatch**: rerun `python -m pytest tool/plane` (check_teaser.py, check_throw.py and test_relax_plane.py
  change); no ctest (no C++ change expected). If M13 is done as a doc sentence, nothing else.
- **Not covered, and acceptable**: test_air_* (S2's, untouched); the GPU steps of the regeneration (the relaxation, the IK,
  the bake, the two runs) — their byte-identity claims rest on the task reports and on the tests that pin the generators'
  outputs (test_relax_plane's SHA chain to the committed OBJ, test_bake_hand's rerun test, test_gen_teaser_scene's
  committed-file checks, test_throw_motion on the committed npz).

---

## 5. What I verified, number by number (the brief asked for five)

From output/s4/teaser_r3's raw files, independently of check_teaser.py:
1. **The steps** (ledger.csv): 10,400 rows; 9,600 at h = 1.95e-4 s, 800 at 1.6e-4 s (the frame-end halves), none other;
   K_min 2, rel_tol 1e-4, increment_velocity_tol 3e-6, air_phase 0 in every row.
2. **The ledger's checks**: capped 28 (at 1.012, 1.199 s and 26 from 1.4475 s on), redo 0, flagged 0; sweeps mean 4.611,
   max 8, histogram 35/287/1,591/2,433/4,035/1,551/389/79; `mom_err/mom_err_bound` on the 10,372 converged steps max 0.0026
   (step 5513, t 1.060 s), p99 0.0016, median 0.00049, 0 above 1; pockets 0 and components 1 at every step; `leak_sum_m3`
   0 at every step; walls 855 at t = 0, 767–1,300, 894 at the end; J/h median 0.076 N, max 0.520 N at 1.5066 s; mom_tan/h max
   0.084 N; no non-finite cell.
3. **The cost**: total_ms mean 479.5 (median 460.2), shell 314.9, air 75.1, Robin 69.8, commit 17.9; the steps sum to 4,986 s
   against run.txt's 4,994 s wall; the phases (held 4,940 steps, 4.33 sweeps, 397.1/408.0 ms; the flight 2,600, 5.55,
   498.8/499.8; the floor 2,860, 4.24, 604.1/563.9) equal §3.4.5's table.
4. **Contact and the Newton loop** (stats.csv joined to the ledger's t): the first pair at step 7527, t = 1.4475 s; at most
   9 vertex–triangle, 30 edge–edge, 28 half-space pairs; `max_penetration` 0 at every step (S3's F3: uninformative, as the doc
   says); `hit_cap` 0; steps whose sums force a capped inner loop (N > 7·O) 138, the first at 1.4475 s, none before — the
   corrected wording of §3.4.4 holds.
5. **Penetration**: resolved_config.json `logging.debug_check_penetration` true; the stepper's report is
   `frame {}: {} pairs violate the minimum separation` at log error level (src/solver/stepper.cu:561–564); aero_run.log (13.2 MB)
   has 0 lines matching "violate" or "penetrat" and 0 `[error]`/`[warn` lines.
6. **The release and the flight** (the bgeo frames, area-weighted centre of mass over the 5,718 plane triangles): CoM at frame
   190 (1.2221, 0.9997, 1.0165) m; v_x 1.5027 m/s (central difference; the tool's backward difference 1.5034), |v| 1.5056
   (1.5048); the plane's area 0.062370 m² (A4).
7. **The landing**: the lowest plane vertex over all 401 frames is z = 0.0625524 m at frame 343 (t 1.715 s): the gap less the
   5e-5 offset is 0.0024 mm, never below — §5's "never below the floor's offset" and §3.4.4's "≥ 0.0024 mm".
8. **The hand**: brute-force vertex–face distances (plane vertices to the 4,526 hand triangles and back) at frame 22: 1.7653 mm
   (gap 1.7153) and at frame 190: 2.1398 mm (gap 2.0898) — §5's "≥ 1.715 mm over the run, ≥ 2.09 mm from t_r".
9. **The run's provenance**: run.txt `git: e9944b1` clean, exit 0, 4,994 s; `git diff e9944b1..HEAD -- app/config/aero/teaser.json`
   empty; `gen_teaser_scene.py --all --out-dir <temp>`: the three scenes byte-identical to the committed ones; `git diff
   140deb9..HEAD` on teaser_shell_only.json and plane_freefall.json empty (Task 4's); the committed values: teaser K_min 2,
   d_hat 1e-4, rel_tol 1e-4, h0 1.95e-4, dt 0.005 × 400, fine_level 4, flowmap_stride 1, dump_stride 4, air_triangles
   [[0, 2367], [3435, 1791]] (keel_right [0, 576] + wing_right [576, 1791] merged; wing_left [3435, 1791]; 4,158), thickness
   5e-5, the sweep on; shell-only K_min 6, rel_tol 1e-8, dt 0.0025 × 800, no key; free fall K_min 6, rel_tol 1e-8, dt 0.005 × 100.
10. **The dumps and the dye**: 101 dumps; the dye ≥ 0.05 past the outlet 0.399 m at frame 28, 0.220–0.282 m over frames
    120–400, ≤ x 0.957 m after frame 192; the jet at x 1.0 / 1.3 m: 10.12 / 7.06 (208), 9.51 / 7.89 (212), 10.78 / 6.27 (216).
11. **The two src/ baselines**: output/s4/f1/cmp_all.txt — 485 files, 0 differ, stats 0 cells over 24 columns, five scenes;
    output/s4/task7_baseline before/after ledger.csv — 309 rows × 44 columns, 12,051 cells equal, exactly the five wall-clock
    columns differ (my cell-by-cell comparison).
12. **The video and the README's commands**: doc/media/{teaser_side,teaser_3q,teaser_side_slow2x}.mp4 and teaser_frames.png
    398,525 / 563,870 / 515,609 / 846,020 bytes (all < 25 MB), byte-identical to output/demo/; the README's `aero_view … --record
    … --camera side --field speed --range 0:12 --view-box … --extra-mesh … --box … --cylinder … --plane z=0.0625` runs as
    written (3 frames into a temp directory, 0.3 s); `aero_video.py … --strip-frames 40,120,172,192,208,232,260,292
    --strip-cols 4 --size 960x540 --strip-out` on the kept PNGs reproduces doc/media/teaser_frames.png byte for byte; the MP4
    command runs (3 frames, H.264 crf 18, read back).
13. **Process**: all 47 non-merge first-parent commits carry `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`;
    `git ls-files output build .superpowers` is empty; the S4 commits under src/app/test are exactly 4cb5e9f (aero_run --check),
    8b61726 (F1), fa2e45e, c626aa5 (air_triangles), eaa76cf/899d3f1 (the viewer).

**The three rounds as recorded.** §3.2: round 1 "stopped by the controller at t = 0.9976 s … not carried, stopped by the
pockets' spurious force", its verdict table failing the carry, the thrust creases and the leak; §3.3: round 2 "stopped at
t = 1.154 s", a clean release, "a touch, not a catch", pockets in the keel's slot, the landing "not reached"; §3.4: round 3
complete, "released, tumbles, lands". §5 judges round 3 only and says so (:2145). The exit items: leaves the hand PASS,
carried FAIL, glides FAIL, lands without penetration PASS, the video shows it PASS, the write-up records the checks PASS —
each with its numbers, each of which I found in the kept files (above). README:84–88 states the same six verdicts in the
spec's terms.

**The two src/ changes as one story with S3.** `air_triangles`: the scene key parsed after the type with five refusals and the
JSON path (scene_desc.cpp:578–608), the writer emitting it only when non-empty (:1083–1087), the upper end checked where the
mesh is known (scene.cpp build_scene), the mask in `cloth_triangles()`' order by counting each body's faces as `surf_tris`
holds them (scene.cpp `cloth_triangle_air_mask`), the driver filtering `tris` and `sigma_tri` before `tris_flat`, the
`SheetMesh`, `WallOps` and the added-mass carry are built (aero_simulator.cu:248–265), `--check` and the log printing
"4158 of 5718 cloth triangles coupled" (teaser_r3_check_start.log), the generator's ranges merged and sorted; S3 spec §5
:484–489 and the schema doc :315 carry it. F1: `wrap_pi` at the two places the difference is formed (bending.cu:84, :107;
no other `rest[` use), the test across the cut, the five baselines and the plane's free fall byte-identical. The gap is M13
(the inherited solver specs), one sentence.

---

## 6. Verdict

**Ready to tag `s4-teaser` after ONE fix dispatch.** The dispatch: I1 and M1–M13 (14 items; 10 doc/README/spec corrections
that change no verdict, 3 tool guards with tests, 1 test fixture line, `set -o pipefail`), then a scoped re-review of its diff
and `python -m pytest tool/plane`. No fourth run; no C++ change; the known limitations (items 7, 9, 15, 29, 36) stay as
stated; the controller corrects progress.md:94–95 (M14).
