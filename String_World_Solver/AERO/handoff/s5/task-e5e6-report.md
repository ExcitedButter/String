# Report: E5/E6, the S6 probe (branch `s6-jet`, worktree `E:\Github\aero_solver\.worktrees\s5-glide`)

**Status: DONE_WITH_CONCERNS** (the concerns are at the end; the work asked for is done and committed).

## Commits (on `s6-jet`, from dev 83a5db6; nothing on dev; every one ends with the Fable 5.1 trailer)
- `1ea2aca` plane: --launch-speed and --launch-yaw; the launch scenes E5/E6 (S6 probe) -- the unheld first version; its two scenes were superseded by the next commit.
- `4a26cad` plane: --launch-hold; E5/E6 held at rest in the jet, released at 0.5 s (S6 probe) -- the coordinator's ruling after my message: `--launch-hold S`, launch_e5/e6.json amended in place, 15 new tests.
- `52cbf0f` plane: E5/E6 -- the plane at rest in the jet; §6.8 (S6 probe) -- doc/aero-s4-teaser.md §6.8 (283 lines: 6.8.1-6.8.9), a paragraph at the top and a line in §6's intro.
pytest tool/plane: **538 passed** (523 before; 15 new in tool/plane/test_launch.py). launch_e1..e4.json are byte for byte what they were. `aero_run --check` passes on both held scenes ("2963 vertices (2963 free, 37 known at t = h: 37 held, 0 prescribed)").

## What happened, in order
1. Generator: `--launch-speed` (0 = at rest), `--launch-yaw` (rotation [0, -5, yaw], R = Rz Ry, the nose 5 deg up at any heading), `--launch --check` (builds, checks, prints the placement, writes nothing). Scenes E5/E6 (the notes' unheld ones), `aero_run --check`, commit 1.
2. Before any result I saw that the launch kind starts the jet and the plane together at t = 0: from E4's dumps the starting jet's front reaches E5's tail at 0.14 s and E6's nose at 0.22 s, the jet is ~10 cm wide (u_x >= 1 m/s within z 0.95-1.05 m at both stations), and a plane released at rest falls 8.5-9.6 cm (E5) / 18-24 cm (E6) by then. E5 had just been started as specified (05:05:34 MDT, quiet GPU); I messaged the coordinator at once. The ruling arrived at ~05:07: cancel, add `--launch-hold`, E5 on the axis. I stopped my own wrapper family by exact PIDs (verified by command line: run_guarded.sh, aero_run, the guard, the keeper, nvidia-smi, my monitor; nothing else touched). The cancelled run (frame 8, t = 0.04 s, no pocket) is kept as output/s6/e5_unheld_cancelled/.
3. `--launch-hold` (dirichlet entry on plane_a4.json's held_strip = the 37 keel-grip vertices the teaser's hand holds; translation, zero velocity, frames 0..100; release_frame 100; 400 frames), tests, scenes amended in place, commit 2 (tree clean).
4. E5 then E6 under `tool/plane/run_guarded.sh ... --wait-max 15`; E6 started by `output/s6/scripts/chain_e6.sh` the minute E5 ended with exit 0. Analysis, §6.8, commit 3.

## The runs (facts)
| | E5 (0.6 m behind the outlet, nose away, on the axis) | E6 (1.0 m, nose toward the dryer, on the axis) |
| --- | --- | --- |
| command | `tool/plane/run_guarded.sh app/config/aero/launch_e5.json s6/e5 --wait-max 15` | `... launch_e6.json s6/e6 --wait-max 15` |
| start - end (MDT), wall | 05:21:03 - 10:00:34, 16,770 s (4.66 h, shared) | 10:07:21 - 12:58:36, 10,275 s (2.85 h, shared) |
| commit / tree | 4a26cad, clean | 4a26cad, clean |
| exit; guard | 0; no stop | 0; no stop |
| coupled steps; frames; dumps | 20,800 (20,000 at h0, 800 half steps); 400; 101 (3.48 GB) | 20,800; 400; 101 (3.57 GB) |
| pockets / redo / flagged / leak / penetration reports / non-finite | 0 / 0 / 0 / 0 / 0 / none | the same |
| capped steps | 88 (1.029-1.464 s, after the touchdown) | 83 (1.506-1.760 s, after the touchdown) |
| mom_err / bound (converged), sweeps/step | <= 0.0022; 4.29 (max 8) | <= 0.0022; 4.22 (max 8) |
| Sum \|J\|/h: median; largest | 0.081 N; 0.864 N at 1.035 s (touchdown); 0.16-0.20 N per 0.1 s in the hold | 0.076 N; 0.614 N at 1.400 s (touchdown); 0.09-0.18 N in the hold |
| ms/step (mean), GPU | 805 (the user's cs_run on the GPU for stretches) | 493 (the same) |
| air leaf cells; fastest cell | 0.71-1.45 M; 14.73 m/s | 0.72-1.47 M; 14.61 m/s |
No machine sleep, no restart of any run or of the guard during a run (guard.log polls every 30 s without a gap; the keeper's single entry in E6's guard.out is at 12:58:48, five seconds after the run ended).

## The two one-line summaries
**E5:** not pushed (horizontal speed 0.34 m/s at most before the contact; 3.2 cm downstream in 0.53 s), pitched +9.1° at +0.085 s then -88.8° (straight down) by +0.425 s, tumbled by the 90° rule (turned 91° from its release attitude at +0.40 s, upside down from +0.435 s: a nose-first dive, not a spin), carried 3.3 cm in 0.53 s while it fell 0.83 m, landed nose first at (1.343, 1.010) m at 1.030 s, came to rest on its back at (1.433, 1.071) m by 1.67 s.
**E6:** not pushed back by the jet (it flew the other way, along its nose: 0.5 m/s toward the dryer at +0.41 s, 1.83 m/s at +0.89 s), pitched +5.2° to -23.4° by +0.895 s, did not tumble (turned 36° at most, never upside down), carried 0.60 m toward the dryer (0.585 m in x, 0.147 m in -y) in 0.90 s while it fell 0.875 m, landed nose first at (1.054, 0.853) m at 1.400 s, came to rest upright at (0.689, 0.701) m by 1.86 s.
(+t is from the release at 0.5 s; "pushed" = horizontal speed >= 0.5 m/s, up to the last frame 1 cm above the floor.)

## What the runs show (the full tables are in doc §6.8 and output/s6/{e5,e6}/analysis/tables.md)
- **Held plane (0.30-0.50 s, rebuilt from the dumps, one coupled step each):** E5 (+5.7, -5.1, -60.9) mN = 0.08 of the weight along the jet and **0.90 of the weight DOWN** (a transient of -1.9 W at the front, 0.14-0.16 s); E6 (+4.8, +0.4, +56.5) mN = 0.07 along and **0.83 of the weight UP** (1.09 W over 0.40-0.50 s). The 5° nose-up tilt decides the sign: air from behind meets the sheet's UPPER side (the notes said "underside": it is the upper), air from the front meets the lower side.
- **Release:** E5's plane falls out of the jet's lower edge in 0.12 s (nearest vertex 5 cm from the axis) with a lift of one weight and a nose-down moment of -3.3 mN m for 0.1 s, then dives; E6's is held up ~0.1 s (0.74 W), leaves the jet in ~0.2 s without a kick and glides toward the dryer. Neither is carried: the jet is ~10 cm wide, the plane falls out of it in 0.12-0.2 s.
- The expectation ("E5 pushed and tumbles; E6 may lift and hover") is half borne out: E5 tumbles (a dive) but is not pushed; E6 lifts but does not hover and does not drift back.

## Concerns
1. **Model limit that bears on E5 first:** the coupling is pressure-only (no skin friction), so E5's 0.08 W push along the jet is the model's push on a nearly flat sheet, a lower bound on a real paper plane's; §6.8.7/6.8.9 say so. The conclusion "the jet does not carry the plane" is the model's.
2. **Short interaction by geometry:** a 10 cm jet and a 17 cm span; both planes fall out of it within 0.12-0.2 s of the release. A staged round that wants the plane to stay in the jet longer than that is not supported by these two runs (no variant was run, as ruled).
3. **Not measured:** a thrown plane (E6 releases at rest); an off-axis hold; the hand's own release over several frames; an L_b 6 check. One run each.
4. **"Tumbled" is by my 90° rule** (turned > 90° from the release attitude before touchdown); E5's is a nose-first dive to -88.8° and then a flip on landing, not a spin. The definitions are in §6.8.3; the numbers behind them are in the tables.
5. `check_glide.py --from-release` reads `release_time`, the amended scenes carry `release_frame` (as ruled); I used `--from-t 0.5`. Its glide verdict (FAIL for both) is not the question and is not quoted.
6. `--launch --check` now builds, checks, prints and writes nothing (before, `--launch` wrote the file whatever `--check` said); noted in commit 1. No test relied on the old behaviour.
7. **Disk:** D: (the junction target of output/s5 and output/s6) is **100 % full: 3.8 GB free** after the two runs (E5 3.4 GB, E6 3.5 GB). Nothing was deleted (the cancelled first E5 is kept, 60 MB). The user may want to move dumps (as the S5 notes did to C:).
8. The analysis scripts, drafts and the kept analysis are under output/s6 (not committed); §6.8 lists them. Nothing under output/, build/, .superpowers/ or src/ is committed; no C++ file changed; the build was not touched.
9. My process hygiene: the only processes I stopped were my own (the cancelled E5's wrapper family, by PID, after checking each command line; my monitor scripts). The user's `cs_run` jobs came and went on the GPU during both runs and were not touched.
