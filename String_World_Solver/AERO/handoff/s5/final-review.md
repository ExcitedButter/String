# S5 final whole-branch review: `s5-glide`, dev 2f4c63b → HEAD 66f81e9 (34 commits, 136 files)

Reviewer: the final whole-branch reviewer (fable), 2026-10-11. Worktree `E:\Github\aero_solver\.worktrees\s5-glide`, HEAD 66f81e9, `git status` clean before and after.
Read-only: nothing edited or committed, no simulation, no subagent. Run here (CPU only): git over the range, python (numpy) over the kept
files (`output/s5/...`, the s5-plane worktree's `output/s5/launch/E1..E3`, the committed `plane_held_glide*_kf.npy`, `plane_a4.obj` and the
scenes), `pytest --collect-only` of the viewer's CLI tests. Not run: `gen_teaser_scene.py --check` (the auto-mode classifier refused the
call; T1's and T5's reviewers ran it and found it writes nothing and prints the S string character for character), anything that needs the GPU.
The brief: `final-review-brief.md`. The rubric's six items are answered in §1–§6; the deliverables the brief asks for are §A (findings),
§B (the adjudication table), §C (document inconsistencies), §D (the final logs and the recomputed numbers), §E (the verdict and the fix list).

**Verdict: READY TO TAG `s5-glide` AFTER ONE FIX DISPATCH** (doc-heavy; three small viewer items; no change under `src/`).
**Counts: Critical 0 / Important 2 / Minor 5 new** (and 39 parked minors adjudicated below: 30 fix now, 4 known limitation, 6 drop, 5 already done).

---

## A. Findings

### Critical

None. The deliverable run (`output/s5/t4c/glide3`) is what §6.6 and §6.4.3 say it is; every number I recomputed from the kept files stands
(§D.2); the verdicts are the criterion's, applied as written; the three failed or marginal results (E1, E3, the first and second staged runs)
are kept as records; the one `src/` change is bit-neutral without its key (485 of 485 on the final tree); every commit carries the trailer;
nothing under `output/`, `build/`, `.superpowers/` is tracked; `src/cirrus` is untouched; no touched translation unit includes a Cirrus header.

### Important

**I1. S4's committed scenes carry the stage since Task 1, and no committed text says what that changes for S4's recorded results.**
- Where: `app/config/aero/teaser.json` and `teaser_shell_only.json` (T1, 47317c1: the colliders `hand_left`, `dryer`, `table` added after
  the right hand; the `_comment` names them). `README.md:287–296`, "Regenerating the teaser (S4)": runs HEAD's `teaser_shell_only.json`
  "and its check (§2.1)" (:288–290), `aero_run teaser.json --check` "(4158 of 5718 triangles coupled, 855 walls)" (:291–292), and the 2 s
  run with "the write-up's §3.4 checks" (:293–295). `doc/aero-s4-teaser.md:13–14` (§0's description of the two scenes: the hand collider
  only) and `:45–49` (the `--check` print: 5,046 vertices, 2,963 free, 2,120 known). `doc/aero-s4-teaser.md:2251–2255` (§6.1.1): "`aero_run
  app/config/aero/teaser.json --check` prints S4's counts unchanged (5,046 vertices, 2,963 free, 2,120 known at t = h; ...)".
- What is wrong: §0–§5 of the write-up were not touched by the branch (1,781 insertions, 0 deletions), so they describe `teaser.json` as
  S4 had it; the §6.1.1 sentence is true of the s5-plane tree at 23c2ec4 (before T1's stage was merged at 247f65d) and false of HEAD's
  file, whose vertex count is 8,393 (2,963 + 2,083 + 3,075 + 264 + 8; T1's review) with 5,430 prescribed — the walls (855) and the coupled
  triangles (4,158 of 5,718) are unchanged. T1's review measured the consequence for S4's throw: on the stage the no-air 1.5 m/s plane is
  bit-identical to S4's to frame 516 and from frame 517 (t = 1.2925 s) its tail meets the table's far edge (x = 1.7 m), rests there and
  slides off to the floor at 1.62 s, where S4's §2.1 landed on the floor at 1.3825 s. So the README's S4 block no longer regenerates §2.1's
  landing, S4's exact scenes are recoverable only from git (`git show 2f4c63b:app/config/aero/teaser.json`), and nothing committed says so
  (`grep -n "far edge\|1.29 s\|since S5\|S5 Task 1"` over README.md and the write-up finds only the S5 sections). The plan asked for the
  stage in these scenes (Task 1 Step 4), so the change itself is right; the record is what is missing.
- What right looks like: (a) one paragraph in `README.md` at the head of the S4 regeneration block: "Since S5 Task 1 (d938173, 47317c1)
  `teaser.json` and `teaser_shell_only.json` carry the stage (three static colliders: the left hand, the dryer, the table's top). S4's results
  (§2.1, §3.4) were made without it: `git show 2f4c63b:app/config/aero/teaser.json`. On the stage the no-air throw's tail meets the table's far
  edge at 1.29 s and slides off at 1.62 s (T1's shell-only run); the walls and the coupled triangles are the same (855; 4,158 of 5,718),
  `--check` counts 8,393 vertices."; (b) the same in the write-up, as a short **§6.0 "The stage (Task 1)"** before §6.1 (see new Minor M5:
  the stage has no section of its own), and the §6.1.1 sentence at :2253 qualified: "on the s5-plane tree at 23c2ec4, before Task 1's stage
  was merged (on the merged tree the stage adds 3,347 collider vertices; the walls and the coupled triangles are unchanged)"; (c) a footnote
  at `doc/aero-s4-teaser.md:13` pointing to §6.0. No run is needed: every number is in T1's review (`task-1-review.md`, "Step 5") and in
  `output/s4/teaser_shell_only`'s check on the s4-scene worktree.

**I2. The plan's §Rulings stops at the four rulings of 2026-10-07; the rulings that produced the deliverable are recorded only in the
uncommitted ledger and in the write-up's prose.**
- Where: `doc/aero-s5-glide-plan.md:9` ("Spec: doc/aero-s4-spec.md (S4) and this plan's §Rulings"), `:22–27` (Rulings 1–4; Ruling 3 carries
  its two amendments, the criterion and the 7 m box), `:63–65` (Task 4: "in the 7 × 2 × 2 m box (Ruling 3 as amended); 2.4 s ... the write-up
  §6.3 and §6.4"), `:67–69` (Task 5: "both cameras framed on the longer flight ... the MP4s under doc/media/ if ≤ 25 MB"). The ledger's rulings
  are `progress.md:13` (T3/T4 from E3: the release 10 cm above the axis, the keep-out 0.10 m), `:29` (E4 before a next round), `:38` (T4b:
  variant C on a 0.15 m block, the release along the nose from z 1.25, the keep-out accepted at 0.09 m), `:43/:45` (T4c: the glide beside
  the jet, +0.5 m in y, the 7 × 3 × 2 m box), `:51` (the keep-out 0.05 m picture-only), `:57–59` (T5's three accepted deviations).
- What is wrong: the deliverable run is `teaser_glide3.json` in a 7 × 3 × 2 m box with a throw (`glide3`) and a stage element (the block)
  the committed plan never names; Ruling 2 still says "the release on the jet's axis" and Task 4 still says the 7 × 2 × 2 m box. The write-up
  says "the controller's ruling after §6.5" (§6.6:3507) and "the controller accepted it" (§6.5.1:3192), which is honest but is prose in a
  measurements document, and `.superpowers/` is not committed. The brief's item 4 asks for the keep-out ruling "stated": it is stated in
  §6.5.1/§6.6.1 and nowhere in the spec that the plan names as the spec. The T4c re-review noted the box (its note 4) and left it to the
  controller.
- What right looks like: append to `doc/aero-s5-glide-plan.md` §Rulings, in the existing form (date, the ruling, why, cost if wrong):
  5 (2026-10-08 10:45, from E3: the staged release 10 cm above the axis; the keep-out relaxed to 0.10 m, the arm being no air solid);
  6 (2026-10-08 22:50: E4 before any next staged round); 7 (2026-10-10: T4b, variant C — the release along the nose from (1.35, 1.0, 1.25)
  on a 0.15 m block, the keep-out accepted at 0.09 m); 8 (2026-10-10 19:40: T4c — the same throw 0.5 m to the +y side, the 7 × 3 × 2 m box,
  the keep-out 0.05 m picture-only, the left-arm rule); 9 (2026-10-11: T5's following camera as a camera file 15° above the horizontal, the
  three-quarter video over the whole run framed on the release region, the frameless recording window). Amend Task 4's line (three staged runs,
  §6.3/§6.5/§6.6, the last in 7 × 3 × 2 m) and Task 5's line. Doc only.

### Minor (new)

**M1. `README.md:133–134`: "(its final review and the merge into `dev` follow)".** Left for the final fix by T5's ruling 5. Right: "reviewed
2026-10-11 (the final review, `.superpowers/sdd/aero-s5-glide-plan/final-review.md`); merged into `dev` as tag `s5-glide`" — the controller
fills the merge date when it merges.

**M2. `doc/aero-s4-teaser.md:3107` and `:3125` (§6.4.1 and §6.4.2, the video rows): "Task 5's: no video is part of this round ... not judged
here".** After T5 the honest row is "not rendered: §6.7 renders the third run only (neither of these glided)". T5's review listed it as a note.

**M3. The dryer's nozzle is a 21.7 × 7.2 mm slot 3.45 mm inside the air's 40 mm outlet disc, and no committed document says so.** The brief
lists "the dryer's nozzle 22 mm vs the air's 40 mm" among the limitations to state once; T1's review measured it (M4 b). `grep "22 mm\|21.7"`
over README.md, the write-up, `asset/aero/README.md` and the plan finds nothing. Right: one sentence in `asset/aero/README.md:38–44` (the
dryer's conversion paragraph): "the model's nozzle opening is a slot of 21.7 × 7.2 mm whose tip ring sits 3.45 mm inside the outlet plane; the
air's outlet is the 40 mm disc of the cylinder, so the jet leaves the disc, not the mesh's slot (visible only in a close-up of the dye)", and
one clause in §6.7's "what the pictures leave out" (`doc/aero-s4-teaser.md:3972–3979`).

**M4. `doc/aero-s4-teaser.md:2252–2253` (§6.1.1) cites the baseline comparison as `output/s5/baseline/cmp.txt`, which is the s5-plane
worktree's output; the final tree's rerun (`output/s5/final_baseline/cmp.txt`, 485 of 485 on the s5-glide tree) is cited nowhere.** Right:
"... (`output/s5/baseline/cmp.txt` in the s5-plane worktree; rerun on the merged tree before the tag: `output/s5/final_baseline/cmp.txt`,
485 of 485, the binary built after the last `src/` commit 30915a9)".

**M5. §6 has no section for Task 1's measurements.** `doc/aero-s4-teaser.md:2215–2219` lists §6.1–§6.7 for Tasks 2–5; the stage's numbers
(the table's top at 0.4063 m and its 1.4 m footprint; the dryer's scale 0.8087 and its box 3.45 mm off the cylinder on every face; the left
arm's base (0.45, 1.45, 0.4), yaw −70.15°, joint margins ≥ 70°; the left hand 0.58 mm from the handle; S4's throw on the stage, bit-identical
to frame 516 and then the table's edge) live in `asset/aero/README.md`, `dryer.json`, `dryer_arm_report.json`, `hand_meta.json` and the
uncommitted `task-1-report.md`/`task-1-review.md`. Right: the §6.0 of I1 (ten lines and a small table), which also carries I1's sentence.

---

## B. The adjudication table (every parked minor, deviation and limitation)

Status = what the tree at 66f81e9 shows; ruling = fix now (in the one dispatch) / known limitation (state once; stated where) / drop / done.

| ID | Item (source) | Status at 66f81e9 | Ruling | The fix, where |
| --- | --- | --- | --- | --- |
| T1-M1 | `check_throw.analyse`'s static-collider and table-landing branches have no test | `analyse` is called by tests only on its refusal paths (`tool/plane/test_check_tools.py:169–171`); the branches run on every kept S5 run and reproduce (T3, T4b, T4c reviews) | known limitation (no fix; the deliverable lands on the floor) | — |
| T1-M2 | `check_teaser.py` blind to the table | done in df41351 (`tool/plane/check_teaser.py:20–24`: table-aware, the docstring says so) | done | — |
| T1-M3 | `bake_hand.py:45` "8 cm" | done ("14 cm") | done | — |
| T1-M4 | grasp and nozzle fidelity | the grasp (ring/pinky PIP at the 2.9° margin) and the slot nozzle are accepted limits; the nozzle is stated nowhere | known limitation + fix now (new M3) | `asset/aero/README.md:38–44`, §6.7 limits |
| T1-M5 | the machine-wide `taskkill` | process; the ledger records it (`progress.md:5`) | drop | — |
| T2-N-1 | `test_run_guard` under PowerShell | fixed, 553901b | done | — |
| T2-N-2 | two phrases of the old E3 narrative | `doc:2548` "one damped swing" and `:2667` "the front that ended E3's glide" still there | fix now | `:2548` "−4° at 0.95 s, on its way to −26°"; `:2667` "the front that preceded E3's loss of glide" |
| T2-N-3 | four slips | (a) `doc:2550` "8.6" (1.3913/0.1606 = 8.66); (b) `:2638` "from 5.8 to 3.15 over 0.6–0.9 s" (5.8 is the 0.1–0.2 s window); (c) the report only; (d) `:2370, :2811, :3181, :3527` and `tool/plane/run_guard.py:10` "within 0.1 m of a y or z side" while the code (`run_guard.py:39`) stops for z only above `z_max − 0.1` (the floor is no stop) | fix now (a, b, d); drop (c) | the lines named; "within 0.1 m of a y side or of the top" |
| T2-N-4 | the guard stops only `aero_run.exe` while `AERO_RUN` accepts another binary | `run_guard.py:76` `Name='aero_run.exe'`; `run_guarded.sh:14` offers `AERO_RUN` | fix now (one sentence) | `run_guarded.sh:14`: "AERO_RUN names another binary ... (the guard's stop rule still looks for an `aero_run.exe` process)" |
| T3-M-1 | §6.2.2's 2.5 ms failure statements | `doc:2753–2754` still "in the staged shell-only run and in plane-only thrust tests ... trapezoid one (peak 8.9 m/s²)"; the kept 2.5 ms runs are the two plane-only ones (q0, tz1; tz1 8.84 m/s² in x, 9.93 in 3D) | fix now | `doc:2753–2754`: "in two plane-only thrust tests, q0 and tz1 (`output/s5/t3/tests/`; tz1's trapezoid peak 8.8 m/s² in x, 9.9 in 3D)" |
| T3-M-2 | "from x = 1.0 the arm reaches x = 1.16" | `doc:2730` and `tool/plane/gen_throw_motion.py:246–248` (the GLIDE comment's base bullet) still say 1.16; the committed code tracks to pinch x = 1.267 and fails from frame 52 | fix now | "reaches x = 1.27 (exact to frame 51, t = 1.02 s; the release is at 1.35)" in both |
| T3-M-3 | the home offset and t_end unexplained | GLIDE's comment (`gen_throw_motion.py:238–251`) has no home/t_end bullet; §6.2.1's table (`doc:2726–2733`) none | fix now (one bullet, one row) | home (0, 0, −0.10): 10 cm under the hold, because S4's (−0.10, 0, −0.20) puts the tail in the barrel; t_end 1.5: t_r 0.95 → 1.05 with the 0.4 s retract kept |
| T3-M-4 | no `mkdir -p output/s5/t3` in §6.2's block | `doc:2715–2722` still without it (`tee` fails on a fresh tree) | fix now | add the line before the `cs_run` line (:2719) |
| T3-M-5 | the gates/branches tested only by passing data | partly addressed: `gtm.check` is tested (`test_throw_glide2.py:597–604`, `test_throw_glide3.py:183, 234–235`); `reuse_grip`'s SystemExit, the bake's five refusals, `table_flight` are not | known limitation (no fix) | — |
| T3-M-6 | the keys' release speed and peak acceleration computed twice | still twice (`bake_hand.py:1188`, `check_throw.py:188`), the two agree (2.7995 m/s, 12.0606 m/s²: recomputed here) | drop | — |
| T3-M-7 | stale/loose details | `gen_teaser_scene.py:170–171` "the shell-only validation 2 s of 2.5 ms" (it is 1 ms: `GLIDE_SHELL_ONLY_DT`, :179) — stale; `check_throw.py`'s dead `SPEED` — gone (done); `Throw.__post_init__`, the `--dt 0.0025` warning — not done | fix now (:171, one word); drop (the rest) | `gen_teaser_scene.py:171` "2 s of 1 ms" |
| T3-M-8 | the elbow-up soft term 1.1 cm short at the hold (one_sided_violation_mm 11.06) | §6.2.1 says nothing (`grep elbow` finds S4's §2 and §6.6.1 only) | fix now (one sentence) | `doc:2735` after "The IK is exact on all 76 frames": "the elbow-up term (≥ 5 cm above the shoulder–wrist line) is short by 1.1 cm at the hold (3.9 cm; S4's minimum 11.9 cm); the elbow stays above the line on every frame" |
| T4-N1 | a causal sentence at §6.3.10 | fixed, 2a02011 | done | — |
| T4-N2 | §6.3.5's lead does not name its metric | `doc:2964–2966` as reviewed | fix now | "on the axis line to about 0.2 s, by the in-disc maximum to 0.3 s" |
| T4-N3 | the quasi-steady estimate cannot be rebuilt | `doc:2975–2977`: the model (F = ½ ρ V² S C_Lα α, ρ 1.2, α in rad) and "at 0.11 s" for the probe numbers are not stated | fix now (one clause) | `doc:2975` |
| T4-N4 | 2.622 vs 2.652 m half explained | `doc:2931–2932` "another definition" without the mean-vertex-x part | fix now | "and its centre is the vertices' mean x (52 % from the nose), 36 mm behind the clip plane's centre of mass" |
| T4-N5 | rounding | `doc:2968` "0.9–1.6 m/s behind the tail" (1.00–1.56 → 1.0–1.6); `:2980` "within 3° of the path's slope at 0.31 s" (3.3°) | fix now | the two numbers |
| T4-N6 | `noair_check_glide.txt`'s stale header | an output file, not committed | drop | — |
| T4b-I1 | the E4 cross-reference | closed by e612b3e (§6.1.12 exists; §6.5 points at it) | done | — |
| T4b-M1 | "the path equals E4's for 0.4 s, while the air at the plane is at rest" | `doc:3467` unchanged; the air is at rest to 0.2 s, in the plume's edge from 0.31 s (§6.5.6's own table) | fix now | reword as the review says (the release reproduces E4's; the moments part at 0.3 s with the first forward air) |
| T4b-M2 | "109 mm short" attributed to the stroke | `doc:3190`, `tool/plane/bake_hand.py:987`, `gen_throw_motion.py:271–274`, `asset/aero/hand_meta_glide2.json:2115`, `hand_meta_glide3.json:2115`: the IK study's 109 mm is the whole-throw figure (the retract binds); the stroke to the release is 27–34 mm short | fix now | "27–34 mm short for the stroke up to the release, 109 mm over the whole throw (the retract binding)" in the doc and the two sources; regenerate the two JSONs with `bake_hand.py --throw glide2/glide3` (CPU, deterministic: `test_glide2/3_rerun_reproduces_the_committed_files` compare them) — or, if the regeneration is kept out of the round, the doc and the comments only and the record's string left as "the IK study's whole-throw figure" |
| T4b-M3 | "at z = 1.15 m it moves at 0.4 m/s at most" | `doc:3376` unchanged (0.86 m/s at frame 312 beside the plane) | fix now | "0.9 m/s at most (0.86 at 1.56 s beside the plane; 0.4 or less elsewhere)" |
| T4b-M4 | "the sum of \|J\|/h equal to the ledger's to every digit" | `doc:3380–3381` unchanged (frame 292: 0.1643 against 0.1635 N) | fix now | "to four digits at six of the seven dumps (0.1643 against 0.1635 N at frame 292)" |
| T4b-M5 | the unhedged "cost of a shared GPU" | `doc:3441` unchanged | fix now | "probably the cost of a shared GPU" |
| T4b-M6 | the `"air" not in cfg` condition tested only through the pure functions | reproduced on the kept runs by the reviewer | drop | — |
| T4b-M7 | `landing_verdict`'s "ends in contact" clause vs the doc's PASS | stated at `doc:3405` and `:3784–3785`, README:320–321 | known limitation (stated) | — |
| T4b-M8 | five one-line slips | (a) `doc:3122` "released 0.268 m above the axis" (0.266 at t_r); (b) `:3403` "down again at 2.325 s" (frame 464, 2.320 s); (c) `:3349` "15 mm higher" (15.6); (d) `:3395` "so the bank is the plane's own" (hedge); (e) `:3500–3502` the kept list omits `view_test/` (the directory exists) | fix now | the lines named |
| T4c | all eight findings | addressed (31d16e7, 0ddd80d); re-review: none open | done | — |
| T5-M1 | "(the plan's Task 5)" misattributes the three-quarter framing | `doc:3978` unchanged (the plan's :69 says both cameras on the longer flight) | fix now | "a ruling of this task; the plan's line said both cameras on the longer flight, and the wide view carries the whole flight" |
| T5-M2 | "the Global Constraints' 25 MB" | `doc:3883` unchanged (the S5 plan's constraints hold no size limit; Task 5's line does) | fix now | "far below the plan's 25 MB (Task 5)" |
| T5-M3 | "94 px at frame 320" | `doc:3924`, `:3978` (94.56 px; the paragraph rounds 67.56 to 68) | fix now | "95 px" |
| T5-M4 | "§6.3, released on its axis" | `README.md:149` unchanged (0.116 m above the axis, §6.3:2794) | fix now | "released 0.116 m above its axis" |
| T5-M5 | §6.6.12's flight-box advice stale | `doc:3862–3863` unchanged (the box leaves the landing 203 px outside the picture, §6.7:3913–3917) | fix now | append the §6.7 pointer |
| T5-M6 | the dye's short reach not among the pictures' limits | `doc:3972–3979` unchanged | fix now | the bullet the review words (0.26–0.30 m is the dye's fade, not the jet's reach) |
| T5-M7 | the README row and the two captions | `README.md:137`, `:139–143`, `doc:3886` unchanged | fix now | "the touchdown frame" in the captions; one clause on the three-quarter framing and the raised following camera |
| T5-M8 | `--follow plane` follows the whole surface silently when the scene cannot be rebuilt | `app/aero_view/run_data.cpp:286–321` (a failed rebuild leaves every `collider[]` 0, `shell_ = part(0)` is the whole surface, :345) and `main.cpp:443–447` (checks `run.shell().empty()` only) | fix now | `Run` exposes whether the split succeeded (a bool beside `split_note_`); `main.cpp:443` refuses `--follow` when it did not, status 1 before the window; one pytest case on a scratch run whose `resolved_config.json` names a missing asset |
| T5-M9 | `test_the_camera_is_fixed_by_default` does not test the camera | `tool/plane/test_aero_view_cli.py:101–107` | fix now | rename `test_without_follow_the_shell_check_is_not_made` |
| T5-M10 | glfw used directly, not named | `app/CMakeLists.txt:24` links `polyscope stb`; `app/aero_view/main.cpp:27` includes `<GLFW/glfw3.h>` (and `render.cpp:4` `<glm/...>`) | fix now | add `glfw` (and `glm` if polyscope exports the target) to `target_link_libraries(aero_view PRIVATE ...)`; rebuild `aero_view` |
| T5-dev-1 | the following camera is a camera file 1.3 m from the plane, 15° above the horizontal | recorded: §6.7:3910, :3918–3922; viewer README:117–119, :265 | accepted (keep) | — |
| T5-dev-2 | the three-quarter video over the whole run, framed on the release region | recorded: §6.7:3879, :3911, :3923–3925 (the attribution is T5-M1) | accepted (keep) | — |
| T5-dev-3 | the frameless recording window | recorded: §6.7:3893–3895; viewer README:129 | accepted (keep) | — |
| dev-clip | the clip zone: the front 40 mm of every panel, not the plan's recipe | declared with the reason and both zones' numbers, §6.1.2:2281–2286 | accepted (keep) | — |
| dev-v0 | the launch velocity along the nose | declared, §6.1.4:2322–2329 (the controller's ruling: no rerun) | accepted (keep) | — |
| dev-base | the IK's base move (+0.25 x, +0.07 y) and the 0.15 m block | declared, §6.2.1:2730, §6.5.1:3190–3191 | accepted (keep); the ruling into the plan (I2) | — |
| dev-tiles | `--domain-tiles` and the glide scene's 7 m default | declared, §6.3:2801 | accepted (keep) | — |
| lim-1 | the glide's lateral drift and slow turn | stated: README:154, §6.6.5:3658, §6.6.11 | stated | — |
| lim-2 | the plume's effect unseparated from the release angle (the first staged run) | stated: §6.3.10:3058–3060, §6.4.1:3113 | stated | — |
| lim-3 | one run per configuration at L_b 5 | stated: README:153, §6.6.11:3835 | stated | — |
| lim-4 | the clip as a mass scale, no clip body | stated: README:155, §6.1.2:2285–2286 | stated | — |
| lim-5 | the dryer's nozzle 22 mm vs the air's 40 mm | not stated | fix now (new M3) | `asset/aero/README.md`, §6.7 |
| lim-6 | the elbow 5.6 cm from the jet axis in the glide3 thrust | stated: README:157, §6.6.1:3538, §6.6.11:3841, §6.7:3975 | stated | — |
| lim-7 | the touchdown 40 ms before the run's end | stated: README:154, §6.6.7:3784, §6.6.11:3839 | stated | — |
| lim-8 | the slow left turn, 0.8 m over 4 m | stated: README:154, §6.6.5:3657–3658 | stated | — |

Tally of the 39 parked minors (T1 5, T2 3 carried + 1 done, T3 8, T4 5 carried + 1 done, T4b 8 + I1 done, T5 10): fix now 30, known limitation 4
(T1-M1, T1-M4's fidelity, T3-M-5, T4b-M7), drop 6 (T1-M5, T2-N-3c, T3-M-6, T3-M-7's rest, T4-N6, T4b-M6), done 5 (T1-M2, T1-M3, T2-N-1, T4-N1, T4b-I1).

---

## C. Document inconsistencies

1. `README.md:287–296` (the S4 regeneration block) and `doc/aero-s4-teaser.md:13–14, :45–49, :2253` against the committed `teaser.json`:
   the scenes carry the stage, the texts describe them without it, and the S4 no-air throw on the stage meets the table's edge (I1).
2. `doc/aero-s5-glide-plan.md:25–26, :63–65, :67–69` against §6.5, §6.6 and §6.7: Ruling 2's "release on the jet's axis", Task 4's
   "7 × 2 × 2 m" and Task 5's "both cameras ... the longer flight" against the as-built release along the nose 25 cm above and 0.5 m beside the
   axis, the 7 × 3 × 2 m box and the three-quarter view on the release region (I2; T5-M1).
3. `README.md:149` "§6.3, released on its axis" against §6.3:2794 (0.116 m above the axis) (T5-M4).
4. `README.md:133` "its final review and the merge into dev follow" against the state after this review (M1).
5. §6.4.1:3107 and §6.4.2:3125 "no video is part of this round ... not judged here" against §6.7 (the third run rendered) (M2).
6. §6.7:3883 "the Global Constraints' 25 MB" against the plan's constraints (:11–21, no size limit; the limit is Task 5's line :69) (T5-M2).
7. §6.6.12:3862–3863 (the flight box x 1.1–5.9 m) against §6.7:3913–3917 (that box leaves the landing out of the picture) (T5-M5).
8. §6.5.1:3190, `bake_hand.py:987`, `gen_throw_motion.py:271–274`, `hand_meta_glide2.json:2115`, `hand_meta_glide3.json:2115` ("109 mm short of
   the stroke") against `ik-feasibility-report.md` (27–34 mm for the stroke to the release; 109 mm over the whole throw) (T4b-M2).
9. §6.1.4:2322–2329 says the launches were "run as written here and not repeated" — consistent with `progress.md:17`; the commit message of
   55e6a45 ("it recovers, then dives") and of 398d0fb ("0.218 m") carry superseded numbers; history not rewritten, accepted (`progress.md:18`,
   `task-4c-re-review.md` §6).
10. §6 intro `doc:2220–2221` states one build (win-release-double in the s5-plane worktree, 23c2ec4) for the whole section; §6.2–§6.7 each
    restate theirs (247f65d, 3a9dbd5's binary, c28df93's tree, f530c8b's viewer). Consistent, but the intro reads as if it covered §6.3–§6.7;
    a clause "(§6.1; the later sections name their own builds)" would help. Not a finding.
11. The four "within 0.1 m of a y or z side" sentences (`doc:2370, :2811, :3181, :3527`; `run_guard.py:10`) against `run_guard.py:39` (the
    floor is no stop) (T2-N-3d).
12. §6.1.1:2252–2253 cites the s5-plane worktree's `output/s5/baseline/cmp.txt`; the final tree's `output/s5/final_baseline/cmp.txt` is cited
    nowhere (M4).
13. Numbers that agree across the documents (checked): the README's S5 row against §6.6/§6.4.3 (3.589; 4.18/1.17 m; 1.31 s; 2.36 s; −10.9…+5.1°
    and 16°; 0.79 m of drift; +27° of yaw; 5.17 h; 744 ms; 2.15 h per simulated second; two capped steps; 4,158 of 5,718; 6.93 g; 40 % from
    52 %; E2's 35 ms and 5 %; E3's 12 %; the elbow's 0.056 m); §6.4.3's six rows against §6.6.5–§6.6.10; the plan's Ruling 3 text against
    §6.1.5 and `check_glide.py`'s verdict (the horizontal distance in the plane, stated as such at §6.6.5:3657 after T4c's fix round).

---

## D. What the final logs show, and the numbers recomputed

### D.1 The final suites (read, not rerun)

- **The uncoupled baseline** `output/s5/final_baseline/cmp.txt` (6 lines): `card_shuffle_20` 21/21, `card_shuffle_probe2` 61/61, `cube_on_slope`
  151/151, `sphere_in_sphere` 151/151, `two_cubes_momentum` 101/101; "TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing".
  `run.log`: header "tree 398d0fb (7 modified), Sun Oct 11 03:08:32 MDT 2026" — the 7 modified files were T5's uncommitted `app/aero_view`
  edits of that hour (`progress.md:57`), none under `src/`; the five runs end "exit 0 <scene>" (lines 84, 157, 160, 163, 271). The solver's
  sources are unchanged from 30915a9 to 66f81e9 (`git log 30915a9..HEAD -- src/ test/ app/aero_run app/CMakeLists.txt CMakeLists.txt cmake/`
  is empty), so the comparison holds for HEAD by composition, as the ledger says (`progress.md:53`).
- **pytest tool/plane** `output/s5/final_suites/pytest_66f81e9.txt`: "522 passed, 2 warnings in 307.75s", "exit 0"; the two warnings are
  imageio's third-party deprecations. `tool/plane/test_aero_view_cli.py` collects 31 tests here (`pytest --collect-only -q`: 10 functions,
  parametrized; the base commit's file has 4 functions / 20 tests), so "31, 11 new" is right.
- **ctest** `output/s5/final_suites/ctest_66f81e9.txt`: "tree 66f81e9 Sun Oct 11 07:25:10 MDT 2026", the incremental build "build exit 0",
  "100% tests passed, 0 tests failed out of 12", 39.91 s, "ctest exit 0" (test_couple_scalar, test_couple_sweeps 7.71 s, test_scene_buffers,
  test_scene_build, test_scene_config, test_scene_time among the 12).
- **The deliverable run's checks** (`output/s5/t4c/`): `check_glide.txt` exit 0, `check_creases.txt` exit 0, `check_teaser.txt` exit 0,
  `check_throw.txt` exit 1 — the landing clause alone, as §6.6.7:3784–3785 and README:320–321 say.

### D.2 The numbers, recomputed from the kept files (my script over json/csv/npy/obj; no tool of the branch used)

| # | Claim (where) | Recomputed | From |
| --- | --- | --- | --- |
| 1 | the clip: 1.94 g on 302 of 5,718 triangles in 60 ranges, factor 8.55821; the zone 32.08 cm², 0.2567 g; mass 4.9896 → 6.9296 g; the centre of mass 52.05 % → 39.99 % of the 297.0 mm length from the nose (§6.1.2:2266–2271; README:144) | 60 ranges, 302 faces, factor 8.55821; 32.08 cm², 0.2567 g, +1.9400 g; 4.9896 → 6.9296 g; CoM x 142.419 → 178.223 mm; 52.05 % → 39.99 % from x = 0.297 (the nose) | `asset/aero/plane_a4.obj` + `teaser_glide3.json`'s `mass_scale` and material (800 × 1e-4 = 0.08 kg/m²); lumped masses as `shell_lumped_masses` builds them |
| 2 | E1: ratio 0.809 = 0.685/0.846 m, flight 1.415 s to the landing, the pitch out of the band at 0.450 s, deviation 90° (§6.1.6:2452; §6.1.9) | 0.8090 = 0.6846/0.8462; 1.415 s "landing"; exit 0.45 s at +35.1°; dev 90.1°; end (1.676, 0.891, 0.154) | s5-plane `output/s5/launch/E1/check_glide.json` and `sheet.csv` (t 0 → 1.415) |
| 3 | E2: 3.846 = 2.786/0.724 m, 0.935 s by the box, pitch −10.2…+5.0°, deviation 15.2° (§6.1.7:2525–2526) | 3.8461 = 2.7855/0.7242; 0.935 s "box"; −10.23…+5.00°; 15.23°; end (3.811, 1.244, 0.276) | `.../E2/` |
| 4 | E3: 2.645 = 2.300/0.870 m, 1.355 s to the landing, out at 1.340 s (−25.2°), deviation 31.4° (§6.1.8:2610–2612) | 2.6446 = 2.3000/0.8697; 1.355 s "landing"; exit 1.34 s at −25.19°; 31.40°; end (3.309, 1.348, 0.131) | `.../E3/` |
| 5 | E4: 3.137 = 3.589/1.144 m, 1.095 s to the landing at (4.585, 1.535, 0.107), pitch −14.8…+5.0°, deviation 19.8° (§6.1.12:2684–2686) | 3.1375 = 3.5895/1.1441; 1.095 s "landing"; (4.585, 1.535, 0.107); −14.80…+5.00°; 19.80°; release z 1.2507 | `output/s5/e4/analysis/check_glide.json`, `e4/sheet.csv` |
| 6 | the throws' keys: release 2.7995 m/s and peak acceleration 12.06 m/s² at 0.86 s (glide, §6.2.1:2740–2741); 2.7995 m/s along 5.007°, 12.10 m/s² (glide2, glide3; §6.5.1:3201–3203, §6.6.1:3548–3550) | glide: 2.7995 m/s (keys 209→210), elevation 0.01°, peak 12.061 m/s² at key 172 (0.860 s), 12.030 in x; glide2 and glide3: 2.7995 m/s at 5.007°, 12.101 m/s² at 0.860 s (11.997 x, 3.422 z) | `asset/aero/plane_held_glide*_kf.npy` (481 keys × 37 vertices, 200 Hz), the centroid's backward difference and second differences |
| 7 | staged 1: 2.092 = 2.037/0.974 m, 0.670 s, landing at 1.72 s, out of the band at 0.375 s (−25.0°), −37.6…+5.2°, deviation 42.7° (§6.3.4:2904–2906) | 2.0920 = 2.0369/0.9736 (dx 2.0366, dy −0.0324); 0.670 s; end t 1.72 "landing"; exit 0.375 s at −25.00°; −37.57…+5.17°; 42.66°; release (1.3780, 1.0000, 1.1162) | `output/s5/t4/check_glide.json`, `t4/glide/sheet.csv` (t 1.05 → 1.72) |
| 8 | staged 2: 2.593 = 2.950/1.138 m, 0.965 s, landing at 2.015 s at (4.323, 1.178), out at 0.665 s (−25.2°), −30.9…+5.1°, deviation 36.0° (§6.5.5:3302–3303) | 2.5933 = 2.9504/1.1377 (dx 2.9450, dy 0.1781; over x alone 2.589); 0.965 s; 2.015 "landing"; exit 0.665 s at −25.22°; −30.93…+5.07°; 36.00°; end (4.3230, 1.1781, 0.1285) | `output/s5/t4b/` |
| 9 | staged 3 (the deliverable): 3.589 = 4.183/1.166 m (4.107 m in x, 0.794 m in y; over x alone 3.52), 1.310 s, landing at 2.360 s at (5.485, 2.294), pitch −10.9…+5.1°, deviation 16.0°, never out (§6.6.5:3657–3659; §6.4.3:3142; README:148) | 3.5887 = 4.1830/1.1656 (dx 4.1070, dy 0.7939; x-only 3.524); 1.310 s; 2.36 "landing"; pitch_exit null; −10.86…+5.09°; 15.95°; release (1.3780, 1.5000, 1.2662), end (5.4850, 2.2939, 0.1007) | `output/s5/t4c/check_glide.json`, `t4c/glide3/sheet.csv` (t 1.05 → 2.36) |
| 10 | the deliverable's health and cost: 24,960 steps, 2 capped (0.195 s and the first floor contact 2.3599 s), 0 pockets/redo/flagged/leak; 743.9 ms per step, 5.158 h of steps, 2.15 h per simulated second; wall 18,599 s = 5.17 h (§6.6.8–§6.6.9; README:146–147) | 24,960 rows; capped 2 at steps 2027 (t 0.19495 s) and 24542 (t 2.3599 s); pockets max 0, redo 0, flagged 0, leak 0; mean 743.9 ms (median 816.6), 5.158 h, 2.149 h/s; `run.txt`: git c28df93, 21:09:45 → 02:19:45 MDT, exit 0, wall_s 18599 | `output/s5/t4c/glide3/ledger.csv`, `run.txt` |
| 11 | the air coupled to 4,158 of 5,718 triangles (README:145) | `air_triangles` [[0, 2367], [3435, 1791]] → 4,158 of 5,718 | `teaser_glide3.json` |

The pitch, roll and yaw values are `check_glide.json`'s (a rigid fit of the OBJ); the T4b and T4c reviewers recomputed them by Kabsch over the
bgeo frames and agree. The air's largest speed (14.57 m/s in the ledger, 14.39 by the viewer's scan) was verified by T5's reviewer; not repeated here.

### D.3 The rubric's six items

1. **Honesty.** §6.4.3:3138–3150 states the six items with pass/fail from the kept files (leaves PASS, carried FAIL, glides PASS, lands PASS, the
   video PASS, the ledger PASS). The criterion is Ruling 3 as amended (§6.1.5:2338–2344), applied as written: the ratio is the horizontal distance
   in the plane (said so at :3657 after T4c's I1), the pitch band at every frame, the flight ≥ 0.9 s, the end's cause named; the superseded letter
   is kept as `verdict_letter` on every run. E1, E3, the first and the second staged runs are kept as records with their own sections and exits
   (§6.4.1, §6.4.2). Every number I checked traces to a kept file (D.2).
2. **The one `src/` change.** `src/scene/scene_desc.{h,cpp}` (the key, 12 parse refusals — counted in `test_scene_config.cpp`'s additions — the
   round-trip writer), `src/scene/scene.{h,cpp}` (`face_mass_factors`, the build-time refusals incl. overlap for a `SceneDesc` built in code,
   `cloth_triangle_areal_density` with the per-body face index, `scene_summary`), `src/geometry/mesh.{h,cpp}` (`shell_lumped_masses(..., face_scale)`;
   `density * thickness * 1.0` keeps the bits: `(density*thickness)*area/3` as before), `src/couple/beta.h` (the comment). One source for both
   the mass and σ_s: `face_mass_factors`. Tests: `test_scene_build.cpp` (0.44 vs 0.32 kg, the vertex masses, CoM (9/11, 17/33, 0), σ 0.32/0.08/0.02,
   a factor 1 bit-neutral, a second body untouched), `test_couple_sweeps.cu` (m_f = σ × factor × area, β = m_f). The schema docs carry it:
   `doc/aero-s3-spec.md:505–507`, `doc/al-ipc-implementation-spec.md:315–316`, `doc/aero-s3-code-facts-shell.md:154`. The baseline 485/485 on
   the final tree. "S4's scenes byte-identical": true of the key (a scene without it is bit-identical) and of the generator at HEAD (the committed
   scenes regenerate byte for byte); but S4's scenes themselves changed in T1 (I1).
3. **Provenance.** The left URDF and 25 meshes: `asset/aero/robot/README.md` (the demo's commit 442f7ef, MIT for the YAM meshes, the Sharpa
   "redistributed for rendering only" terms; T1's review verified SHA-256 against the demo). The dryer: `asset/aero/README.md:26–44` and
   `asset/aero/dryer.json` (title, author, author URL, page URL, download URL, retrieved 2026-10-08, CC0 1.0, SHA-256, scale 0.8087, the placement
   rule, the barrel box 3.45 mm off the cylinder per face against the 5 mm bound). The table and the block: colliders `table_top.obj`,
   `block_glide3.obj`; the legs drawn by `--box` (README:337; §6.7:3934). The viewer's arguments printed by `--check`: verified by T1's and T5's
   reviewers (character for character against README, §6.7 and the viewer README).
4. **The throws.** Release and peak acceleration recomputed from the keys (D.2 #6). Clearances tested (`test_throw_glide*.py`; the exact mesh
   distances in §6.2.1, §6.5.1, §6.6.1). The keep-out 0.15 → 0.10 (T3) → 0.09 (T4b, "the controller accepted it", §6.5.1:3192) → 0.05 (T4c,
   picture-only, §6.6.1:3538): stated in the write-up, not in the plan (I2). S4's throw and motion bit-identical after the `Throw` refactor
   (T3's review regenerated them; `test_throw_glide2.py:573` pins the dataclass diff). The shell-only validations at 1 ms with F2 at 2.5 ms stated
   (§6.2.2:2752–2756; the wording slip T3-M-1).
5. **The parked minors and the deviations**: §B.
6. **The suites**: §D.1.

### D.4 Global constraints

Every one of the 34 commits ends with `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` (checked over `git rev-list`); `git ls-files
output build .superpowers` is empty; `git diff --stat 2f4c63b..HEAD -- src/cirrus` is empty; the touched `src/` files and
`test/test_couple_sweeps.cu` include no Cirrus header. The glide runs' settings (L_b 5, h0 9.8e-5, K_min 2, rel_tol 1e-4, stride 1, the skin
mask) are in each run's `resolved_config.json` (T4b's and T5's reviewers checked them key by key; `check_glide.json`'s `box.source` records
fine_level 5 and band_cells 2 for the deliverable).

---

## E. Verdict

**READY TO TAG `s5-glide` AFTER ONE FIX DISPATCH.** Nothing found changes a verdict, a number of the deliverable, or the solver. The dispatch is
documentation (I1, I2, the parked wording minors), three small viewer items (T5-M8, M9, M10), one asset string (T4b-M2) and one shell header
line (T2-N-4). No file under `src/` is touched, so the baseline and ctest stand by composition; the affected suites are rerun as listed.

### The one fix dispatch must do

Documents (no run needed; every number is in this review, the task reviews or the kept files):
1. **I1**: the S4-scene note in `README.md` at the head of the S4 regeneration block (:287) and as a new **§6.0 "The stage (Task 1)"** in
   `doc/aero-s4-teaser.md` before §6.1 (the stage's numbers from `asset/aero/README.md`, `dryer.json`, `dryer_arm_report.json`, `hand_meta.json` and
   `task-1-review.md`: the table, the dryer's 3.45 mm, the left arm's pose, the clearances, S4's no-air throw on the stage bit-identical to frame
   516 then the table's edge at 1.29 s, off at 1.62 s); qualify §6.1.1:2253 ("on the s5-plane tree at 23c2ec4, before the stage"); a pointer at
   `doc:13`; the §6 intro (:2215) lists §6.0.
2. **I2**: Rulings 5–9 appended to `doc/aero-s5-glide-plan.md` §Rulings (dates and wording from `progress.md:13, 29, 38, 43–45, 51, 59`);
   Task 4's and Task 5's lines amended to the as-built (three staged runs, 7 × 3 × 2 m for the third; T5's framing).
3. **M1** README:133 (the review and the tag); **M2** doc:3107, :3125 ("not rendered: §6.7"); **M3** the nozzle slot in `asset/aero/README.md:38–44`
   and §6.7's limits; **M4** doc:2252–2253 (the final baseline's path).
4. T5-M1…M7 (doc:3978, :3883, :3924, :3978, :3862–3863, :3972–3979, :3886; README:137, :139–143, :149).
5. T4b-M1, M3, M4, M5, M8a–e (doc:3467, :3376, :3380–3381, :3441, :3122, :3403, :3349, :3395, :3500–3502).
6. T4-N2…N5 (doc:2964–2966, :2975–2977, :2931–2932, :2968, :2980).
7. T2-N-2, N-3a/b/d (doc:2548, :2667, :2550, :2638, :2370, :2811, :3181, :3527; `tool/plane/run_guard.py:10`); T2-N-4 one sentence in
   `tool/plane/run_guarded.sh:14`.
8. T3-M-1, M-2, M-3, M-4, M-8 (doc:2753–2754, :2730, :2726–2733 + `gen_throw_motion.py:238–251`, :2719, :2735); T3-M-7 `gen_teaser_scene.py:171`
   ("1 ms").
9. **T4b-M2**: the "109 mm" sentence in doc:3190, `tool/plane/bake_hand.py:987`, `tool/plane/gen_throw_motion.py:271–274`; regenerate
   `asset/aero/hand_meta_glide2.json` and `hand_meta_glide3.json` with `bake_hand.py --throw glide2` / `--throw glide3` (CPU, about a minute each;
   deterministic) and confirm `test_throw_glide2.py` / `test_throw_glide3.py` pass and the other bake files are byte-identical (`git status`
   shows only the two JSONs). If the controller keeps assets out of the round: the doc and the two comments only, and the record's string read as
   "the IK study's whole-throw figure".

The viewer (`app/aero_view`, GUI preset only):
10. **T5-M10** `app/CMakeLists.txt:24`: add `glfw` to `target_link_libraries(aero_view PRIVATE ...)`.
11. **T5-M8** `app/aero_view/run_data.{h,cpp}`: a `bool split_ok() const` beside `split_note_`; `main.cpp:443–447`: refuse `--follow plane` when
    the scene could not be rebuilt ("the plane cannot be told from the colliders"), status 1 before the window; one pytest case in
    `tool/plane/test_aero_view_cli.py` on a scratch run whose `resolved_config.json` names a missing asset; the option's row in
    `app/aero_view/README.md:48` and §6.7:3890–3892 say so.
12. **T5-M9** rename `test_the_camera_is_fixed_by_default` → `test_without_follow_the_shell_check_is_not_made` (`test_aero_view_cli.py:101`).

Verification after the dispatch (the controller): `cmake --build build/win-release-gui --config Release --target aero_view` exit 0;
`uv run --frozen --project tool/plane python -m pytest tool/plane -q` (expect 523 passed: 522 + the M8 case); `git diff --check` clean; the
committed scenes regenerate byte for byte (`gen_teaser_scene.py --all`, `--glide --all`, `--glide2 --all`, `--glide3 --all` into a scratch
directory); the two regenerated `hand_meta_glide*.json` are the only asset changes. No `src/` change → `output/s5/final_baseline` and
`ctest_66f81e9.txt` remain the final suites (the ledger's composition rule, `progress.md:53`); an incremental build of `win-release-double`
should rebuild nothing (CS_ENABLE_GUI is off there, so `app/CMakeLists.txt`'s viewer line does not reach it). Then tag `s5-glide` and merge.

### What I could not verify

`gen_teaser_scene.py --glide3 --check` (refused by the classifier; T1's and T5's reviewers ran it); `aero_run teaser.json --check` on HEAD's scene
(GPU; the 8,393 is by construction); the pitch histories independently (taken from `check_glide.json`, recomputed by the task reviewers); the
air's largest speed (T5's reviewer); the MP4s' content (T5's reviewer decoded them: 121 frames each, 0.22/1.33/0.29 MB, the strip 3840 × 1080).
