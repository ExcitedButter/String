# S5 final re-review (scoped): the fix dispatch 66f81e9..78c2a49

Reviewer: the scoped re-reviewer of the final fix dispatch (sonnet 5.5), 2026-10-11. Worktree `E:\Github\aero_solver\.worktrees\s5-glide`,
HEAD 78c2a49, `git status` clean before and after. Inputs: `final-review.md` (A-E), `final-fix-report.md`, `review-66f81e9..78c2a49.diff`
(cited as `diff:N`; `file:N` is the line at HEAD), `progress.md`, the controller notes (task-3/4/4b/4c/5), `task-1-report.md`, `task-1-review.md`,
`task-2-re-review.md`, `task-3-review.md`, `ik-feasibility-report.md`, the committed assets and the kept runs under `output/`.

**Verdict: All findings addressed.**
**New findings: 4** (0 Critical, 0 Important, 4 Minor; F1-F4 below; none changes a verdict, a number of the deliverable or the solver, none blocks the tag).

## 0. What I ran, and what I could not

Read-only: nothing edited or committed (this file apart), no simulation, no subagent. CPU only:

- git: `diff --stat`, `diff --check` (clean), `ls-files --eol` (index LF for all 17 files), `show 2f4c63b:app/config/aero/teaser*.json`
  (one collider, `hand_right`), `git ls-files output build .superpowers` (empty), `git diff --stat -- src` (empty), trailers (all three commits carry
  `Co-Authored-By: Claude Fable 5.1`).
- python over the committed OBJs, `hand_meta.json`, `dryer.json`, `dryer_arm_report.json`, `teaser.json`; the kept `output/s4/teaser_shell_only/check_throw.json`
  (the T1 stage run) against S4's kept `check_throw.json` (read by absolute path, no cd); `output/s5/t4b|t4c|e4` `check_glide.json`, `output/s5/t4b/compare_tables.md`.
- the viewer binary (`build/win-release-gui/Release/aero_view.exe`, built 08:37 by the implementer) on two scratch run directories in the session
  scratchpad (the test's helpers imported, not edited): the refusal output is quoted in section 4.
- pytest, single files: `test_aero_view_cli.py` 32 passed; `test_bake_hand.py -k "glide2_rerun or glide3_rerun"` 2 passed (the committed JSONs equal the bake);
  `test_run_guard.py` + `test_gen_teaser_scene.py` 103 passed; `test_throw_glide2.py` + `test_throw_glide3.py` 51 passed.

Not done: the viewer on the deliverable run `output/s5/t4c/glide3` (the auto-mode classifier declined the call; not pursued; the argument that the refusal cannot fire there is in
section 4); `aero_run --check` (GPU: 855 walls and 8,393 vertices rest on T1's measurement and on construction, as in the final review); the full
`tool/plane` suite (the report's 523 passed is not re-run here; the files the diff touches are covered above); the cmake builds (the report's three green builds are consistent with the
binary I ran: it prints the new message). The report numbers six concerns (the brief said seven); all six are answered in section 7.

## 1. The 12 items

Status: addressed / partly / not. Line numbers are HEAD's, "diff:" is the package's.

| # | review item | sub-item | status | where, and what the hunk carries |
| --- | --- | --- | --- | --- |
| 1 | I1 | README note at the head of the S4 regeneration block | addressed | `README.md:260-264` (diff:88-93) + the comment line `:294` (diff:115). Carries d938173/47317c1, `git show 2f4c63b:app/config/aero/teaser.json`, 1.29 s / 1.62 s, 855, 4,158 of 5,718, 8,393 instead of 5,046; adds S4's landing at 1.3825 s (true: doc:564) |
| 1 | I1 | new §6.0 "The stage (Task 1)" before §6.1 | addressed | `doc/aero-s4-teaser.md:2230-2263` (diff:465-498): the S4-scenes paragraph, the S4/since-Task-1 table, the stage's table, the no-air throw on the stage. Every number checked in section 3 |
| 1 | I1 | §6.1.1 sentence qualified | addressed | `doc:2293-2297` (diff:521-526): "on the s5-plane tree at 23c2ec4, before Task 1's stage was merged (on the merged tree the stage adds 3,347 collider vertices; the walls and the coupled triangles are unchanged, §6.0)" - the review's wording |
| 1 | I1 | pointer "at doc:13" | addressed, relocated | `doc:85-87` (diff:427-429), an italic note after §0's scene table. The review's `doc:13-14`/`:45-49` are the preamble's fix-round prose; the two scene rows are doc:81-82 and the `--check` print doc:121-125, so the implementer's move is right and the note names the 5,046 print as S4's |
| 1 | I1 | §6 intro lists §6.0 | addressed | `doc:2219` (diff:453) + the build clause "(§6.1; the later sections name their own builds)" `doc:2226` (diff:461) (C.10) |
| 2 | I2 | Rulings 5-9 appended | addressed | `doc/aero-s5-glide-plan.md:22` (heading), `:29` (preamble), `:31-35` (diff:1160-1176); content against the ledger in section 2 |
| 2 | I2 | Task 4's and Task 5's lines amended | addressed | `:73`, `:77` (diff:1199-1205): three staged runs (§6.3/§6.5/§6.6, the last 7 x 3 x 2 m), the exits §6.4.1-§6.4.3; Task 5 as built (Ruling 9) |
| 2 | I2 | (extra) Rulings 2 and 3 cross-referenced | addressed | `:25` "(Rulings 5, 7 and 8 moved it)", `:26` "(The third staged run's box is 7 x 3 x 2 m, Ruling 8.)" - the contradictions C.2 named |
| 3 | M1 | README:133 | addressed (see N1) | `README.md:133-134` (diff:44-47): "is done on the branch ... (the final review of that day and its one fix dispatch; tagged `s5-glide` and merged into `dev`)". Leaves out the ignored `.superpowers` path and the merge date, deliberately |
| 3 | M2 | §6.4.1/§6.4.2 video rows | addressed | `doc:3152`, `:3170` (diff:794, 814): "not rendered: §6.7 renders the third run only (neither of these glided; ...)" |
| 3 | M3 | the nozzle slot | addressed (number: F3) | `asset/aero/README.md:44-46` (diff:349-351); `doc:2253` (§6.0's dryer row); `doc:4029-4030` (diff:1141-1142, §6.7 limits) |
| 3 | M4 | the final baseline cited | addressed | `doc:2293-2294` (diff:522-523): the review's wording (`output/s5/final_baseline/cmp.txt`, 485 of 485, binary after 30915a9) |
| 4 | T5-M1 | "(the plan's Task 5)" | addressed | `doc:4031` (diff:1143): "a ruling of this task; the plan's line said both cameras on the longer flight, and the wide view carries the whole flight" - the review's wording |
| 4 | T5-M2 | "Global Constraints' 25 MB" | addressed | `doc:3929` (diff:1072-1073) "the plan's 25 MB (Task 5)"; S4's own sentence `doc:2050` stays (S4's plan) |
| 4 | T5-M3 | "94 px" | addressed | `doc:3973` (diff:1115-1116) and `doc:4031`: "95 px"; no "94 px" left anywhere |
| 4 | T5-M4 | README "released on its axis" | addressed | `README.md:150` (diff:65-66) "released 0.116 m above its axis" |
| 4 | T5-M5 | §6.6.12's flight-box advice | addressed | `doc:3909` (diff:1051-1052): the §6.7 pointer, with the true numbers (landing 203 px outside; the wide view x 0.1-6.5 m) |
| 4 | T5-M6 | the dye's short reach | addressed | `doc:4027-4028` (diff:1139-1140): the dye's fade, not the jet's reach; 0.26-0.30 m is §6.6.6's 0.261-0.300 (doc:3813) and "the speed slice shows (§4)" is S4's doc:2107 |
| 4 | T5-M7 | row and captions | addressed | `README.md:137` (diff:50-51), `:139-141` (diff:53-56: one clause on the three-quarter framing and the raised follower), `doc:3932` (diff:1076-1077) "the touchdown frame" |
| 5 | T4b-M1 | "equals E4's ... while the air is at rest" | addressed | `doc:3512-3514` (diff:969-973); the new numbers hold: -431 uN m over 0.3-0.4 s against E4's -29 (`output/s5/t4b/compare_tables.md` lines 32 and 50) |
| 5 | T4b-M3 | "0.4 m/s at most" | addressed | `doc:3421` (diff:892-893): "0.9 m/s at most (0.86 m/s at 1.56 s beside the plane, 0.4 m/s or less elsewhere)" |
| 5 | T4b-M4 | "to every digit" | addressed | `doc:3425-3426` (diff:898-899): "to four digits at six of the seven dumps, 0.1643 against 0.1635 N at frame 292" |
| 5 | T4b-M5 | unhedged "shared GPU" | addressed | `doc:3486` (diff:946-947) "probably the cost of a shared GPU" |
| 5 | T4b-M8a | 0.268 -> 0.266 | addressed | `doc:3167` (diff:809-810) and the same slip at `doc:3441` (diff:914-916); the remaining 0.268 are the 0.01 s values (frame 212), correct |
| 5 | T4b-M8b | 2.325 s -> 2.320 s | addressed | `doc:3448` (diff:923-924) and the frames-of-interest row `doc:3539` (diff:995-996) |
| 5 | T4b-M8c | "15 mm higher" | addressed (digit: F4) | `doc:3394` (diff:869-870) "15.6 mm higher" (1.2662536 - 1.2506660 = 15.59 mm) |
| 5 | T4b-M8d | "so the bank is the plane's own" | addressed | `doc:3440` (diff:913-915) hedged: "probably ... though their u_x alone does not exclude an asymmetric force" |
| 5 | T4b-M8e | `view_test/` in the kept list | addressed | `doc:3548` (diff:1005-1006); the described content (frames 120, 212, 272, 312, 332, 404; 19:26) is what `output/s5/t4b/view_test/` holds |
| 6 | T4-N2 | §6.3.5's metric | addressed | `doc:3009` (diff:750-751) "on the axis line to about 0.2 s, by the in-disc maximum to 0.3 s" - exact |
| 6 | T4-N3 | the quasi-steady model, "at 0.11 s" | addressed | `doc:3020`, `:3022` (diff:763-767): F = 1/2 rho V^2 S C_Lalpha alpha, alpha in rad, rho 1.2. I reproduced the three numbers with S C_Lalpha 0.061 m^2/rad: 50.8, 21.5, 10.4 mN (text: about 51, 22, 10) |
| 6 | T4-N4 | 2.622 vs 2.652 m | addressed | `doc:2977` (diff:727-728): the review's wording (mean vertex x, 52 % from the nose, 36 mm behind the clip plane's centre of mass) |
| 6 | T4-N5 | two roundings | addressed | `doc:3013` (diff:755-756) "1.0-1.6 m/s"; `doc:3025` (diff:770-771) "within 3.3 deg" |
| 7 | T2-N-2 | two E3 phrases | addressed | `doc:2590` (diff:569-570) "(-4 deg at 0.95 s, on its way to -26 deg)"; `doc:2709` (diff:618-619) "the front that preceded E3's loss of glide" - exact |
| 7 | T2-N-3a | 8.6 | addressed | `doc:2592` (diff:572-573) "8.7" (1.3913/0.1606 = 8.66) |
| 7 | T2-N-3b | "5.8 to 3.15 over 0.6-0.9 s" | addressed | `doc:2680` (diff:595-596) "over 0.1-0.9 s" (5.8 is the 0.1-0.2 s window, 3.15 the 0.8-0.9 s one) |
| 7 | T2-N-3d | "y or z side" x4 + `run_guard.py:10` | addressed | `doc:2412`, `:2856`, `:3226`, `:3573` (diff:546-547, 704-705, 836-837, 1027-1029); `run_guard.py:10` (diff:1341-1342) and the same slip in the comment `:39` (diff:1364-1365). Matches the code (`run_guard.py:192`: y within 0.1 m of a side, z above top - 0.1, no floor stop); no "y or z side" is left in the repository |
| 7 | T2-N-4 | the guard and `AERO_RUN` | addressed | `run_guarded.sh:14-15` (diff:1391-1393) |
| 8 | T3-M-1 | 2.5 ms failure statements | addressed | `doc:2799` (diff:680-682): q0 (quintic) and tz1 (trapezoid, 8.8 in x, 9.9 in 3D) |
| 8 | T3-M-2 | "reaches x = 1.16" | addressed | `doc:2773` (diff:653-654) and `gen_throw_motion.py:249-251` (diff:1286-1288): x = 1.27, exact to frame 51 (t = 1.02 s), release at 1.35 |
| 8 | T3-M-3 | home offset and t_end | addressed | `doc:2776` (diff:657, a table row; S4's home (-0.10, 0, -0.20), t_end 1.4, t_r 0.95 checked against `gen_throw_motion.py:121-125`) and `gen_throw_motion.py:246-248` (diff:1282-1284) |
| 8 | T3-M-4 | `mkdir -p output/s5/t3` | addressed | `doc:2761` (diff:641) |
| 8 | T3-M-8 | the elbow-up term | addressed | `doc:2779-2780` (diff:661-662); "frame 25" is in task-3-review.md:87-88 |
| 8 | T3-M-7 | "2 s of 2.5 ms" | addressed | `gen_teaser_scene.py:171` (diff:1255-1256) "2 s of 1 ms" |
| 9 | T4b-M2 | the "109 mm" sentence in the doc and the two sources | addressed | `doc:3235` (diff:846-847), `bake_hand.py:986-989` (diff:1225-1229), `gen_throw_motion.py:275-278` (diff:1310-1316): "27-34 mm short for the stroke up to the release ... 109 mm short over the whole throw, the retract binding" = `ik-feasibility-report.md:19, 126` |
| 9 | T4b-M2 | the two JSONs regenerated | addressed (the main path) | `asset/aero/hand_meta_glide2.json:2115`, `hand_meta_glide3.json:2115` (diff:373-374, 400-401). `git diff 66f81e9..78c2a49 --stat -- asset` shows exactly `asset/aero/README.md` (3+/1-) and the two JSONs (1+/1- each); both rerun tests pass |
| 10 | T5-M10 | glfw named | addressed | `app/CMakeLists.txt:24-26` (diff:141-144): `glfw glm::glm` added inside `if(CS_ENABLE_GUI)`; the generated `aero_view.vcxproj` links `glfw3.lib`. The comment is right: polyscope links glfw PRIVATE (`polyscope-src/src/CMakeLists.txt:375`), glm PUBLIC (:374) |
| 11 | T5-M8 | `Run::split_ok()` beside `split_note_` | addressed | `run_data.h:106-109` + member `:132` (diff:302-305, 327); set only in the success branch `run_data.cpp:317` (diff:276); false for no surface, a failed rebuild and a rebuild that does not match |
| 11 | T5-M8 | the refusal, status 1, before the window | addressed | `main.cpp:447-449` (diff:248-250) + header comment `:15-16`; in the same try block as the existing check, before `glfwInit()` (:483) and `polyscope::init()` (:486); the catch returns 1 (:529-531). Output in section 4 |
| 11 | T5-M8 | one pytest case on a scratch run naming a missing asset | addressed | `test_aero_view_cli.py:111-135` (diff:1450-1475); asserts exit 1, the new message, "the plane cannot be told from the colliders", `no_such_plane.obj`, no `[polyscope]`, no usage. Section 4 |
| 11 | T5-M8 | the README row and §6.7 sentence | addressed | `app/aero_view/README.md:48` (diff:170-171) and the tests paragraph `:170-174` (diff:191-198); `doc:3938-3939` (diff:1083-1085) and `:3943-3946` (diff:1089-1093) |
| 12 | T5-M9 | the rename | addressed | `test_aero_view_cli.py:102` (diff:1439) `test_without_follow_the_shell_check_is_not_made`; the assertion had to change (the tmp directory is named after the test and holds "follow"): now `"the run has no shell" not in out and "--follow" not in out`, still true and still discriminating |

## 2. Rulings 5-9 against the ledger (item 2)

Sources: `progress.md:13, 21, 29, 36-38, 43-45, 51, 59`, `task-4-controller-notes.md` (ruling 2 and the 13:00 amendments), `task-4b-controller-notes.md`, `task-4c-controller-notes.md`,
`task-5-controller-notes.md`, `task-2-re-review.md` (controller note 1). No invented content and no misdated ruling found. Details:

| ruling (plan line) | date | the what | the why | the cost | flags |
| --- | --- | --- | --- | --- | --- |
| 5 (`:31`) | "2026-10-08 10:45" - right: task-4-controller-notes.md ruling 2 "DECIDED from E3 (2026-10-08 10:45)"; task-2-re-review.md note 1 "written 10:45" (line 13 itself carries no time) | z 1.10, 5 deg nose-up, dryer 12 m/s, 1.47 x weight and 22 deg (also the doc's E3 table, 0.1-0.2 s, +1.47) = line 13; keep-out 0.10 m = line 21 (T3 hand-back, "accepted (the hand is no air solid)") | "the front's kick is softened" = line 13; the later correction (after the front E3 does not glide again; staged jet developed, no front) = task-2-re-review.md note 1 and doc §6.1.8/§6.1.11 | line 13's cost, verbatim, + "(the first staged run dived, §6.3)" (a hindsight fact) | the 10:45 stamp also sits on the keep-out clause, which was accepted at the T3 hand-back (13:00 amendments / line 21); the preamble "the keep-out with Task 3" says so. Info only |
| 6 (`:32`) | "2026-10-08 22:50" = line 29 | E4 along the nose, 2.8 m/s from (1.0, 1.0, 1.25), dryer on, 7 m box, 1.5 s; the fork "if it glides ... if not ..."; T5 waits = line 29 | the video would show a dive = line 29 | line 29's "that round's video is made later anyway" + "one launch experiment" (the implementer's; no number) | "(§6.1.12)" is E4's section in the doc (the notes call it §6.1.5) |
| 7 (`:33`) | "2026-10-10, after E4 and the IK feasibility study" - E4 verdict 03:50 on 10-10 (line 37), study lines 36/38, notes file 05:28 | variant C, 0.15 m block, base (1.25, 0.62, 0.55), release (1.35, 1.0, 1.25), keep-out 0.09 m = line 38; "0.2 x 0.2 x 0.15 m ... static collider" = task-4b-controller-notes ruling 1 | "keeps the dryer, the jet and the left arm unchanged and reproduces E4's release geometry exactly" = line 38 | "link5 passes 9.7 cm ... one 7 h run" = line 38, "it took 5.1 h" = line 44 (5.13 h) | none |
| 8 (`:34`) | "2026-10-10 19:40" - line 43 "the clock is 19:38 MDT", notes file 19:39, T4c dispatched in line 45 | +0.5 m in y, hold (0.85, 1.5, 1.15), release (1.35, 1.5, 1.25), base (1.25, 1.12, 0.55), 7 x 3 x 2 m, never enters the plume = line 43 and the 4c notes; left-arm rule and "y 1.4 before anything else" = 4c notes ruling 1; 0.245 m / 0.333 m = line 51 | "a glide through the dryer's jet was not obtained in the two staged runs that crossed it" = the T4c review's M5 wording (not the notes' "is not available"); E2's +0.24 m drift = 4c notes | none given, none invented (the ledger has none) | "Accepted with the hand-back: ... 0.05 m ... 40 ms before the end" is line 51 (2026-10-11 hand-back), labelled as such inside a 10-10 ruling; the final review put the 0.05 m under the 19:40 date, the implementer separated it |
| 9 (`:35`) | "2026-10-11, Task 5" = line 59 (07:25 MDT) | third run only (task-5-controller-notes: the first two "are NOT rendered"); camera file 1.3 m, 15 deg, "a level follower would end 0.14 m under the floor"; whole-run 3Q on the release region, 68-192 px; frameless window, 1920 x 1080 vs 1061 rows = line 59 (1)-(3) | as line 59 | none given, none invented | none |

Task 4's and Task 5's amended lines (`:73`, `:77`) say what the doc says (§6.3 FAIL, §6.5 FAIL, §6.6 PASS in 7 x 3 x 2 m; the four files of §6.7).

## 3. Item 1: the numbers, each against its source

| claim (README / §6.0) | value found | from |
| --- | --- | --- |
| 8,393 vertices = 2,963 + 2,083 + 3,075 + 264 + 8; 5,430 prescribed; S4's 5,046; the stage adds 3,347 | 2,963 (`plane_a4.obj`), 2,083 (`hand_right.obj`, `hand_meta.json` hand.n_vertices), 3,075 (`hand_left.obj`, left.hand.n_vertices), 264 (`dryer.obj`, `dryer.json` conversion.vertices), 8 (`table_top.obj`): total 8,393; 8,393 - 2,963 = 5,430; 2,963 + 2,083 = 5,046; 3,075 + 264 + 8 = 3,347. The `--check` print's own words are "(N free, M known at t = h: 37 held, K prescribed)" (doc:121-125), so "2,963 free, 5,430 prescribed" is its form | OBJ vertex counts |
| 4,158 of 5,718 triangles | `teaser.json` air_triangles [[0, 2367], [3435, 1791]] = 4,158; `plane_a4.obj` 5,718 faces | |
| 855 walls (unchanged) | not recomputable (GPU). Pre-existing in README and §6.1.1; T1's implementer measured it on the stage tree (progress.md:5); the air's sheet is the plane's coupled triangles only | |
| the scenes gained `hand_left`, `dryer`, `table` after the right hand, tri / thickness 0 / friction 0.5 / no motion | `teaser.json`, `teaser_shell_only.json` colliders: hand_right, hand_left, dryer, table; S4's (`2f4c63b`): hand_right only. Wrong detail: "a one-key .npy of each" (F1) | |
| the no-air throw bit-identical to S4's to frame 516; contact at 517 (t = 1.2925 s) | the stage run's per-frame centre of mass equals S4's exactly (float compare) for frames 0-516 and first differs at 517; table first contact frame 517, t = 1.2925 | the two kept `check_throw.json` |
| centre of mass x 1.736, z 0.436 at 517 | (1.73599, 1.0, 0.43604) | per_frame |
| gaps 13.7 / 5.4 / 0.1 mm at 515 / 516 / 517; "about 3.2 m/s" | 13.73 / 5.396 / 0.099 mm; v_z -3.24 (frame 512) to -3.31 (515) | |
| min distance 0.149 mm, gap 0.0987 mm, 0 crossings, strip 8.98e-8 m, release 1.5002 m/s, gaps 1.716 / 1.752 / 1.751 / 2.090 / 3.652 mm | 0.1487 / 0.0987 mm / 0; 8.980e-8; 1.50022; 1.7162 / 1.7518 / 1.7510 / 2.0898 / 3.6517 | `check_throw.json` |
| slides off at about 1.45 s; floor at 1.62 s (frame 648); S4's 1.3825 s (553); "0.24 s after" | table gap 0.6 mm at 1.4125 s, 2.9 at 1.4275, 5.6 at 1.4425, 7.8 at 1.4575, lowest vertex off the footprint by 1.5175 s (T1 report: "until about t = 1.45 s, slides off"); landing frame 648, t = 1.62; S4 553, 1.3825 (doc:564); 1.62 - 1.3825 = 0.2375 | per_frame; task-1-report.md:99-102 |
| the table: top 0.4063 m, x and y 0.3-1.7 m, 0.02 m thick, four 4 x 4 cm legs from 0.0625 m, 8 vertices / 12 triangles, not an air solid, left base x 0.347-0.553, y 1.386-1.514 | top_z 0.40630, box 0.3-1.7, 0.02, leg_m 0.04, 8 / 12, air_solid False, left_base_xy 0.34686-0.55314 / 1.38593-1.51407 | `hand_meta.json` table |
| the dryer: 480 triangles, 264 vertices (980), scale 0.8087, face errors -3.45/-3.45, +3.45/+3.39, +3.42/+3.42 mm, 107.1 deg, tip x = 0.6715 against 0.675 m | 480; 264 (980); 0.80869; -3.452/-3.452, +3.452/+3.385, +3.419/+3.419; 107.104; 0.67155 / 0.675; nozzle_tip_inside_outlet 3.452 mm | `dryer.json` |
| the nozzle is a slot of 21.7 x 7.2 mm; the air's outlet is the 40 mm disc | the 12 tip-ring vertices of `dryer.obj` span 21.72 x 7.28 mm (F3); cylinder radius 0.02 m = 40 mm | `dryer.obj`, `dryer.json` |
| left arm: base (0.45, 1.45, 0.4), yaw -70.15, joints 0.0 / 94.9 / 109.7 / -17.8 / 10.3 / 3.7, margin 70.3 (arm3), elbow 0.154 m, ring and pinky PIP 97.1 of 100 (2.9) | 0.0014 / 94.907 / 109.684 / -17.752 / 10.272 / 3.672; 70.316 arm3; elbow_rise 0.15443; PIP 97.125 / 97.126; joint_margin 2.865; fingers_on_handle 3 | `dryer_arm_report.json` |
| `hand_left.obj` 3,075 / 6,973 at 6 mm; `arm_left.obj` 966 / 1,989 | same | `hand_meta.json`, OBJ counts |
| hand 0.58 mm from the dryer, arm >= 0.05 m; largest x 0.614 m, 6 cm behind the outlet; swept path >= 0.15 m (pair 0.265 m at t = 0, 0.1 m required); plane to release >= 0.141 m | 0.57983 mm; arm 0.05 (capped); max_x 0.61446 (0.675 - 0.61446 = 0.0605); 0.15 capped, pair 0.26484 at t = 0, required 0.1; 0.14102 | `hand_meta.json` left.clearance |
| upstream: the hand 23 mm from the axis line, the arm's links 0.100 m | T1's review only (Step 3); `hand_meta.json` has downstream_min_m null (N2) | task-1-review.md |
| 1.29 s and 1.62 s in the README | 1.2925 s and 1.62 s | as above |

## 4. Item 11 (T5-M8)

- The refusal is in the same `try` as the existing "no shell" check (`main.cpp:444-451`), before `glfwInit()` (:483) and `polyscope::init()` (:486); the `catch` logs and returns 1 (:529-531). The flag
  is set only where the note "the scene rebuilt from resolved_config.json: N triangles of the bodies, M of the colliders" is produced (`run_data.cpp:317`), so every run that rebuilt before (the T5 logs
  for the deliverable run print exactly that note: `output/s5/video/side_follow.log` line 1, 5,718 + 12,003) still passes `--follow plane`. The call I could not make was only the live confirmation.
- I ran the helpers of the new test (scratch directory in the session scratchpad) with the rebuilt binary; the output:

  ```
  [info] aero_view: ...\moved_assets_run: dt 0.005 s, 1 surfaces, 0 dumps, the scene could not be rebuilt from resolved_config.json (build_scene: bodies[0] 'plane': mesh load: E:\...\asset\aero\no_such_plane.obj: cannot open file): the whole surface is drawn as the shell
  [error] aero_view: --follow plane: the scene could not be rebuilt from resolved_config.json as the run had it, so the plane cannot be told from the colliders (the reason is in the line above)
  ```
  exit 1, no `[polyscope]` line (no window).
- The test's assertions cannot be met by a temporary path: "--follow plane: the scene could not be rebuilt", "the plane cannot be told from the colliders" and "no_such_plane.obj" are not in
  `.../test_follow_refuses_a_run_whose_0/moved_assets_run`. They discriminate: the pre-fix binary prints none of the first two (the report's sensitivity run: it followed the 3 vertices and exited 0 under `--record`; without
  `--record` it would open a window until `timeout=60` kills it, so the test fails against it, not passes). The report's remark about the tmp name concerns the renamed test (`test_without_follow_the_shell_0`), where `"--follow" not in out`
  survives the path and `"follow" not in out` did not. (The report's numbered concern 5 is the CRLF note; the tmp-path point is the sixth "beyond the letter" bullet.)
- README row (`app/aero_view/README.md:48`) and §6.7 (`doc:3938-3939`) say it: "a run whose scene cannot be rebuilt from its `resolved_config.json` (the assets it names have moved): the plane could not be told from the colliders".

## 5. Item 9

`git diff 66f81e9..78c2a49 --stat -- asset`: `asset/aero/README.md | 4 +++-` (3+/1-: the M3 sentence), `hand_meta_glide2.json | 2 +-`, `hand_meta_glide3.json | 2 +-`; each JSON's change is line 2115, the `block.rule` string, and equals
`bake_hand.py:986-989` (the rerun tests compare the committed JSON with a fresh bake: both pass). No other asset file changed. The figures are the IK study's (27-34 mm to the release, 109 mm over the whole throw, the retract binding at t 1.12-1.14 s).

## 6. New findings

| id | severity | where | what | fix |
| --- | --- | --- | --- | --- |
| F1 | Minor | `doc/aero-s4-teaser.md:2238` (diff:472-473), §6.0 | "(each `tri`, `thickness` 0, `friction` 0.5, no `motion`: the OBJ is the collider, and a one-key `.npy` of each is the viewer's)". Of the three colliders only `hand_left_kf.npy` and `dryer_kf.npy` exist (and `arm_left_kf.npy`, the arm's, which is not a collider); the table has no `.npy` (`asset/aero/` lists `table_top.obj` alone; task-1-report.md:135-137 says the one-key files are for `--extra-mesh`) | "and a one-key `.npy` of the left hand and of the dryer is the viewer's" (or drop the clause) |
| F2 | Minor | `app/aero_view/main.cpp:449` (diff:250) | "(the reason is in the line above)": on a run with an air section (every teaser and glide run: the dryer cylinder) `main.cpp:433-441` prints "the box scene has a cylinder solid ..." between the summary line that carries `split_note()` and the error (the real sequence is in `output/s5/video/side_follow.log`: summary, cylinder, then the next line), so on the runs `--follow` is used for, the line above is the cylinder's and the reason is two lines up. The new test's scratch run has no air solids and cannot see it | append `run.split_note()` to the thrown message and drop "in the line above" (the test's `no_such_plane.obj` assertion then holds on the error line itself) |
| F3 | Minor | `asset/aero/README.md:45` (diff:350), `doc:2253` (§6.0), `doc:4029` (diff:1141) | "21.7 x 7.2 mm": the 12 tip-ring vertices of the committed `dryer.obj` span 21.72 mm in y and 7.28 mm in z, so 21.7 x 7.3 mm; the T1 review's "7.2" is twice the rounded half-extent (+-3.6), carried into three committed places | "7.3" in the three places |
| F4 | Minor | `doc:3394` (diff:870) | "15.6 mm higher (z 1.2662 m against E4's 1.2507 m)": the second staged run's release z is 1.26625 (`output/s5/t4b/check_glide.json`: 1.2662536), which rounds to 1.2663; the printed pair subtracts to 15.5 mm. 15.6 is right (15.59) | "z 1.2663 m" |

## 7. Notes (not findings) and the implementer's concerns

- N1 (concern 1) `README.md:133-134` says "tagged `s5-glide` and merged into `dev`" before the controller has done either; it is true on `dev` after the merge and it is what the final review asked for (it also asked for the merge date, which does not exist yet).
  Leaving the ignored `.superpowers` path out of a committed document is right.
- N2 (concern 3) §6.0's lead says its numbers are "the committed assets' and their records'" and one shell-only throw; the 23 mm / 0.100 m upstream approaches and the nozzle slot's size are T1-review measurements with no committed record
  (`hand_meta.json` left.clearance.jet_axis.downstream_min_m is null; `dryer.json` has no slot). The sentence is slightly broader than the sources; the numbers themselves are T1's, recomputed there from the OBJs. The swept-path/plane clearances in §6.0 are S4's throw's (`hand_meta.json` is S4's), unlabelled.
- N3 `app/aero_view/README.md:48` and `doc:3938` describe the refusal as "the assets it names have moved"; the code also refuses a scene that rebuilds but does not match the first surface (`run_data.cpp:305-307`, flag false). The message ("could not be rebuilt ... as the run had it") covers both; the two texts name one cause.
- N4 (concern 2) Rulings 5-9: see section 2. Two clauses are the implementer's: Ruling 5's single timestamp over a clause accepted at the T3 hand-back; Ruling 6's "one launch experiment" cost (the ledger's cost is the video). "Cost if wrong" is absent for 8 and 9 because the ledger has none; honest.
- N5 If the refusal ever regressed, `test_follow_refuses_a_run_whose_scene_cannot_be_rebuilt` (no `--record`) would open a polyscope window on the desktop until the 60 s timeout. Acceptable for a failure path; `--record` with a throwaway directory would avoid it but would change the exit-1 assertion's meaning.
- Concern 4: agreed. `app/CMakeLists.txt` changed, inside `if(CS_ENABLE_GUI)`; `build/win-release-double/CMakeCache.txt:291` has `CS_ENABLE_GUI:BOOL=OFF`, so that tree only reconfigures. The controller's incremental build remains the check.
- Concern 5: verified, the index is LF for all 17 files, `git diff --check` clean over the range. Concern 6: `from test_check_tools import write_bgeo` works under the tests' import mode (the test passes); a rename of that module would take the viewer test with it, as the report says.
- The three commits carry the trailer, add files by name, touch nothing under `src/`, `output/`, `build/`, `.superpowers/`; no "known limitation" or "drop" row of the final review was touched.

Verdict: **All findings addressed.** New findings: 4 (Minor: F1-F4).
