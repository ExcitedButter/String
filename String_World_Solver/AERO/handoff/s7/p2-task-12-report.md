# S7 phase 2 Task 12 report: the fidelity gate of phase 2

Implementer: opus, worktree `.worktrees/s7-p2-t12` (branch `s7-p2-t12` from b086a98, Task 11's merge). The brief:
`output/s7/briefs/p2/task-12.md`; the plan's Task 12 (`doc/aero-s7-phase2-plan.md:4938-5160`). Nothing under `src/` or `test/` changed.
The gate's numbers are in `doc/aero-s7-measurements.md` §3.4 (the parts (a)–(f)) and §3.6 (the item gates). This report adds the
runs' record, the night, the rulings and the findings for the controller.

**Verdict: DONE_WITH_CONCERNS.**
- **(a) PASS** — §3.1, the demo configs.
- **(b) PASS** — the glide. The repeat rule gives 18 pass, 0 findings, 0 fail. The two limits of C = 0.5: the touchdown is within the
  tolerance on both runs (−50 and −60 ms, margins 10 and 0 ms). The landing's capped steps fell from 10.1 / 13.8 % to 0.80 / 0.85 %.
- **(c) PASS** — the invariants. The flight caps nothing, and the teaser's capped steps are 0.325 %, within 0.5 % again. A15 is within
  at equal exposure.
- **(d) PASS** — ctest 92 of 92; the heavy test passed; the oracle is the baseline's distribution; pytest as ruled.
- **(e) FAIL on V5's 2.5 card's regime**, and V6(a)'s plateau is missed in its last 10 ms (marginal). Every V4 row, the splitting,
  the new-step order test, V6(b) and V6(c)'s onset pass. **The attribution (Step 10, §5):**
  - F1: the 2.5 card flutters in all four runs, 83a5db6's algorithms on this binary included — the machine and the run-to-run spread,
    not phase 2's keys (ruling G).
  - F2: V6(a)'s plateau is the same to the digit with `sweep_start=cold` and in a bitwise repeat, and the legacy profile dips the same
    (0.5382 / 0.5312 / 0.5344 m/s) — not phase 2's: the machine's or the letter's (ruling H).
- **(f) PASS** — 485 of 485; 7,006 of 7,006; the coupled V4 legacy check IDENTICAL and EQUAL.
- **Item gates** (E4's window decides): sweeps missed, Poisson met, Newton missed. The glide whole is beside and reads the same way.
- **One cost finding: the factor path after a landing.**

## 1. Steps 1–3: the tools and the scripts

- **Step 1 (a), `split` under a phase-2 tag.** I wrote the test first: `test_split_writer_and_reader_share_one_convention` gained
  `split_tag("p2/gate") == "p2/gate"` and `split_run("p2/gate", 2.5e-4, 8) == "p2/gate/v4split/h250_k8"`. It failed as expected
  (`'p1/p2/gate/v4split/h250_k8'`). Then the code change in `tool/aero_s7.py`:
  - `split_phase_root(tag)`: a tag whose head is `p<digits>` other than `p1` names its own root;
  - `split_run` writes `<tag>/v4split/h<us>_k<k>` for such a tag, and phase 1's `p1/<tag>/v4split/…` otherwise;
  - `split_tag`'s docstring, the module docstring's `split` line and `SPLIT_ROOT`'s comment say so.

  Results: `test_aero_s7.py` 76 passed (phase 1's `p1/gate`, `gate` and `t3` forms unchanged); `pytest tool/plane` 587 passed, 32
  skipped, 6 failed (the six ruled asset-regeneration tests). The gate's order test wrote its six runs under `p2/gate/v4split`.
- **Step 1 (b), the Poisson rule.** Task 3's rule is in place (`aero_s7.py` `check_invariants`, the robin_tol_max reading:
  `poisson_resid_max ≤ max(robin_tol_max, 1e-6)(1 + 1e-9)` at every step, and "MGPCG did not converge" absent from the log).
  `test_invariants_read_the_robin_tolerance` passes. I changed nothing there.
- **Steps 2–3, the scripts (not committed)** under `output/s7/scripts/p2/`:
  - `t12_gate.sh`: the queue, with Task 13's windows first;
  - `t12_analyse.sh`: the analyses;
  - `t12_tables.py`: the parts `runs`, `capped` (with the teaser's split), `a15` (with the landing-aligned reading), `gates2`, `limits`,
    `factor` and `oracle`;
  - `t12/owner_state.py` and `t12/watch_owner.py`: the owner rule in Python with ctypes (GetLastInputInfo, a ToolHelp snapshot with
    parents and creation times, `taskkill /PID … /T /F` only on a descendant of the queue's own shell; never `/IM`, no PowerShell).

  Checks: `bash -n` on both scripts. The tables ran against phase 1's `p1/gate` and the empty `p2/gate`: they reproduced §2.4's teaser
  table and the oracle's 2/7/1 against 1/7/2. The watcher was tested on dummy jobs: a stop by the simulation's PID, a stop of the step's
  tree before a launch, the quiet wait, and an exit 7 after repeated stops.

## 2. The night: the queue, the owner, the runs

The queue was `output/s7/scripts/p2/t12_gate.sh`, launched 2026-10-28 18:18:14. Its log is beside it, and it printed "T12 GATE DONE" at
2026-10-29 10:53:45.
- **HEAD:** the queue read 3468ec9 at its start (`head_start.txt`). Every run's `run.json` names **f65c1d1**, the controller's
  launch-ledger commit made after the start (`git diff b086a98 f65c1d1` is the ledger file alone, so the tree is b086a98's). The order
  test's six runs name b086a98, the worktree's HEAD (ruling 3).
- **The binaries:**
  - aero_run 6a71b082…, cs_run e9523b8a… and air_run 1ad0bec8… equal `p2/t11merge/binaries.txt`;
  - `binaries_start.txt` was unchanged after the timed part (03:19:36), after the untimed part (10:27:26) and at the end (10:53:43).
- **(T), the timed part:** 18:18:47–03:19:35 (9.0 h, of it about 3.6 h of owner waits and stopped runs).
- **(U), the untimed part:** 03:20:08–10:27:25 (7.1 h).
- **(H), the hold round:** `HOLD.t12` from 10:27:57 to 10:45:29.
- **(C), the CPU part:** 10:45:29–10:53:43.
- **The later rounds** for runs the canary refused were not needed: no exit 3, 6 or 7.

**The owner's activity** (`t12_gate.log`, `t12/watch_owner.log`; `watch_owner.err` empty).

The watcher stopped four runs, each by its own simulation process's PID: the tool recorded the exit, ran its canary after and removed
the marker. None of the four is counted:
- the teaser at 21:21:23 (PID 1028), 21:44:04 (PID 37356) and 00:24:28 (PID 38980), kept as `p2/gate/teaser_old1`–`3` (238.6, 465.1
  and 1,524.1 s);
- V5's card_1 at 05:37:41 (PID 27176), kept as `p2/gate/v5/card_1_old1` (166.5 s).

The quiet-desktop waits:

| wait | from | to | the reason |
| --- | --- | --- | --- |
| 645 s | 21:24:01 | 21:34:14 | owner input |
| 7,848 s | 21:46:41 | 23:56:58 | owner input; the GPU at 94–96 % (8.4–8.6 GB) from 22:47 to 23:18, the owner's own GPU load, not Style3D.exe |
| 1,742 s | 00:27:04 | 00:55:35 | owner input |
| 826 s | 04:53:27 | 05:06:42 | owner input, between `sigma_300_tol` and `sigma_1000_k0`; no run stopped |
| 642 s | 05:38:12 | 05:48:23 | owner input |

Style3D.exe was never running. About 243 GPU-minutes were lost to the owner: the stopped runs about 48 min and the waits about 195 min.
Nothing but the runs' own PIDs was touched.

**Every run** (directory under `output/s7/`; verdict at the time and re-judged; exit; wall time):

| run | verdict (re-judged) | exit | wall (s) | notes |
| --- | --- | --- | --- | --- |
| `p2/cost/e4_40f` (Task 13) | idle | 0 | 173.6 | attempt 1 |
| `p2/cost/glide3_40f` (Task 13) | idle | 0 | 146.1 | attempt 1 |
| `p2/cost/teaser_40f` (Task 13) | idle | 0 | 67.8 | attempt 1 |
| `p2/gate/glide3_s7_1` | idle (idle under the final rules) | 0 | 2,663.4 | 18,720 steps, 480 frames |
| `p2/gate/glide3_s7_2` | idle (idle) | 0 | 2,761.9 | 18,720, 480 |
| `p2/gate/glide3_legacy_step` | idle (idle) | 0 | 3,083.4 | 24,960, 480 (h0 9.8e-5 s, phase 2's keys at their s7 defaults) |
| `p2/gate/teaser` | idle (idle) | 0 | 1,837.5 | 8,000, 400; the fourth attempt (three stopped for the owner) |
| `p2/gate/launch_e4` | **shared** (shared): the in-run window check, the whole-run fit, from step 10,000; no other process in 1,167 polls | 1 | 6,184.7 | 11,156 steps, 286 of 300 frames, the known y+ stop |
| `p2/gate/uncoupled/*` (cs_run) | — | 0 | 10 | 485 of 485 |
| `p2/gate/demos/*` (cs_run) | — | 0 ×6 | 3,579 | 7,006 of 7,006 |
| `p2/gate/v4_55_k8_legacy` | untimed | 0 | 65.2 | IDENTICAL, EQUAL |
| `p2/gate/v4/sigma_{10,30,55}_k0` | untimed | 1, 1, 1 | 7.0, 5.2, 50.2 | the k0 blow-ups, as phase 1's exits |
| the other 21 `p2/gate/v4/sigma_*` | untimed | 0 | 35.8–126.2 | `t12_tables.md` `runs` |
| `p2/gate/v4/split_sigma_30_h{100,50,25}_{k1,k8}` | untimed | 0 ×6 | 52.3–437.9 | |
| `p2/gate/v4split/h{128.206,64.1026,32.0513}_k{1,8}` | untimed | 0 ×6 | 6.4–48.4 | the order test: PASS |
| `p2/gate/v5/card_1`, `card_1p6`, `card_2p5` | untimed | 0 ×3 | 964.5, 1,008.6, 1,056.0 | 10,300 steps each |
| `p2/gate/v6/a_landing`, `a_landing_nowarm` | untimed | 0, 0 | 2,064.4, 2,539.6 | 14,420 steps each |
| `p2/gate/v6/b_folded_jet` | untimed | 0 | 7,476.5 | 10,300 steps |
| `p2/gate/v6/c_stack` | untimed | 1 | 1,135.2 | 2,182 steps; the runaway, ended by the clock guard |
| `p2/cost/e4_40f_counts`, `p2/gate/glide3_counts` | untimed | 0, 0 | 8.0, 40.5 | the counting runs |
| `p2/gate/oracle_{1..10}`, `oracle_base_{1..10}` | — | 0 ×20 | about 10 each | under `HOLD.t12` |
| ctest whole, ctest heavy | — | 0, 0 | 405, 402 | 92 of 92; `test_air_open_sides` passed at 1,669 MiB in use |
| pytest `tool/plane`, `tool` | — | 1, 5 | 423, — | 587 passed, 32 skipped, 6 failed (ruled); no test collected |

All timed runs ran on the gate's binary (6a71b082) at head b086a98 (`t12_tables.md`'s `runs`; the order test's runs through the
worktree's tool, the same head).

## 3. The gate, part by part (the details in §3.4)

- **(a)** Both s7 glides: 480 frames at 39 steps a frame, exit 0, `check_glide` PASS (ratios 3.495, 3.477; flights 1.270, 1.260 s).
  The teaser: 400 frames at 20, exit 0, `check_teaser` exit 0. It landed on the table at 1.335 s (phase 1: the floor at 1.72 s), the
  hand–plane gap at least 1.715 mm (phase 1: 0.044 mm). E4 reached its known stop: exit 1 at the y+ open layer 0.365 s after the
  landing, 286 of 300 frames against phase 1's 280. `check_glide` PASS with ratio 3.069 (S4T 3.137, phase 1 3.279). The six demos:
  7,006 identical.
- **(b)** The repeat rule over the two s7 glides against B1 (`p2/gate/glide3_compare.txt`): 18 pass. The touchdowns are 2.320 and
  2.310 s against B1's 2.370 s; run 2 is at the tolerance's edge (12 frames).
  - The diagnostic (2.380 s) is within every tolerance of B1.
  - Run 2 against the diagnostic is outside on the touchdown (70 ms) and the centre at touchdown (0.217 m): the step's share,
    information.
  - Against phase 1's gate glides, every quantity is within (the touchdowns 0–20 ms apart).
- **The two limits (P2-RC15; the bounds unrounded):** tolerance = max(0.06, 2 × 0.0100) = 0.06 s.
  - The touchdown: Δ −0.050 and −0.060 s, margins +0.010 and −0.000 (0.06000000000000005 by the double, within by `compare_glide`'s
    1e-12 allowance) — **within on both runs**. Not both are beyond 55 ms (run 1 is at 50 ms), so it is recorded, not a finding, by
    P2-RC15's letter.
  - Phase 2's three samples, with Task 9's untimed whole glide (2.310 s, `p2/gate/info_t9_glide/check_glide.json`), land 50, 60 and
    60 ms early. Phase 1's landed 40, 60 and 55.
  - The landing's capped steps: 5 of 624 (0.80 %) and 6 of 702 (0.85 %) against phase 1's 55 of 546 (10.1 %) and 97 of 702 (13.8 %).
    None over the flight. The diagnostic 0 of 208 (phase 1's legacy step 3.2 %). **No rise; a fall by an order of magnitude.**
- **(c)** Every invariant holds on the glides, the teaser and the diagnostic.
  - E4 reads "NO" on the tool's whole-run capped bound (89 of 11,156 = 0.798 % against 0.1 %). Over its flight it caps 0 of 8,307;
    after its touchdown 89 of 2,849 (3.1 %; phase 1 15.7 %). As ruled, it holds.
  - The teaser's 26 capped steps are all on the table after the landing; the release window 0.979–1.0145 s has 0 of 142 (phase 1: 63).
  - A15: `particles_erased_outside` is 4.77× and 4.46× over the whole glide. That is the floor's exposure (80–90 ms against the
    diagnostic's 20). At equal exposure it is 0.82× and 0.77× to the touchdown + 20 ms (1.13 / 0.99 and 1.05 / 0.90 in the first
    10 / 20 ms): within.
  - The other four counters are within 1.2× (0.80–1.017).
- **(d)** ctest 92 of 92 (the two skips the default build's); the heavy test passed (401.9 s; phase 1's did not complete).
  - The oracle (`p2/gate/oracle_distribution.json`): this tree 4 / 4 / 2 in clusters I / II / III, 83a5db6 5 / 4 / 1, phase 1's tree
    2 / 7 / 1. Frame 0 is identical in 30 of 30, and the clusters' ratios are the baseline's: no regression.
  - pytest as ruled.
- **(e)** V4, k0: the blow-ups at step 7, 16, 79 and none from 100 on; the alternation 1.088–1.129 of m_a/m.
  - k1 and k8 are stable, k8's fall to the digit (0.1727 … 0.9462).
  - `tol`'s mean sweeps are 1.454, 1.342, 1.181, 1.078, 1.028, 1.025 against S3M's + 0.02 (1.586 … 1.035), capped 0 everywhere;
    mom_err is within its bound.
  - The splitting orders are 0.96–1.23 (dv) and 1.02–1.15 (dx), the differences within −10.0 to +0.6 % of S3M §2.8's. The new-step
    order test (`v4split.txt`) passes, orders 0.976–1.307.
  - V5's release ratios are 0.8827 / 0.8572 / 0.8388 (±0.005: pass). **V5's regimes: FAIL on the 2.5 card** (§5 F1).
  - V6(a): the first floor pair at 0.56372 s, the leak 1.5e-12 / 4.0e-12 m³, no penetration, both `resolve_warm` runs. **The plateau's
    last 10 ms are below the band** (§5 F2).
  - V6(b): 97.1 % of the pocket steps from 0.1 s capped (7,987 of 8,225), no penetration, within its bound.
  - V6(c): the runaway from 0.0817 s, ended at 0.0838 s **by the runner's clock guard** (§5 F3).
- **(f)** 485 of 485 identical, stats 0 cells; the demos 7,006; the coupled V4 σ_s 55 k8 under `--profile legacy` against
  `p2/ref/v4_55_k8_legacy`: **V4 VERDICT IDENTICAL, AIR LEDGER VERDICT EQUAL** (no Task 10 tolerance needed).

## 4. The item gates (§4.6's phase-2 row; P2-RC11: E4's window decides, the glide whole beside; `t12_tables.md` `gates2`)

| gate | E4's window `p2/cost/e4_40f` (idle) against `p2/ref/e4_40f` | the glide whole: mean of `p2/gate/glide3_s7_{1,2}` against the mean of `p1/gate/glide3_s7_{1,2}` |
| --- | --- | --- |
| mean sweeps ≤ 0.75 × | 4.0519 against ≤ 3.53942 (0.75 × 4.71923): **missed**, 0.8586× | 3.8448 against ≤ 3.31817 (0.75 × 4.42423): missed, 0.8690× |
| Poisson iterations a Robin solve ≤ 0.6 × | 6.0047 against ≤ 13.9112 (0.6 × 23.1853): **met**, 0.2590× | 5.2599 against ≤ 14.5738 (0.6 × 24.2897): met, 0.2165× |
| Newton steps a shell solve ≤ 0.6 × | 3.1683 against ≤ 3.00000 (0.6 × 5.00000): **missed**, 0.6337× | 3.5410 against ≤ 3.41005 (0.6 × 5.68342): missed, 0.6230× (3.21 in flight; 12.5 / 14.3 after the landing) |

The windows beside, for information: the glide window K 3.1513 (0.9312×), Poisson 5.0543 (0.2149×), Newton 3.1424 ≤ 3.41024; the teaser
K 3.3262 (0.8719×), Poisson 5.4638 (0.2899×), Newton 3.4632 ≤ 3.82134. None of the readings holds the merge (§4.6 (3)). The reasons are
in §3.6: Task 2's sweeps, Task 1's sweep-0 floor with Task 9's 3.17, and the landing's solves on the glide whole.

**The factor path's numbers on the gate's glides** (§3.6; `t12_tables.md` `factor`):
- nnz(L) 1,571,061 (ND; AMD 1,369,569);
- the worker's job 107.7 / 107.4 ms median (max 125.2 / 129.4); the factorize 95.7 / 95.5 ms median (88.7–117.2);
- 113 jobs a glide, 0 failures, 0 waits; swaps every 194.4 / 197.7 steps over the flight;
- Newton steps on a fresh / stale / absent factor 97.73 / 2.26 / 0.01 % and 97.46 / 2.54 / 0.01 %;
- PCG iterations a Newton step on the factor: 2.77 / 2.66 in flight, 41.5 / 40.8 after the landing.

The decision stands for the flight; the landing is finding F4. The Robin and multigrid tables are §3.1.2–§3.1.3's, referenced and not
re-measured.

## 5. Findings (for the controller; nothing fixed here)

**F1 — V5's 2.5 card does not tumble (a FAIL of §3.5's letter); attributed to the machine and the run-to-run spread (Step 10,
ruling G).**

| card | phase 2 | S3M's single sample |
| --- | --- | --- |
| 5 × 12.5 cm (2.5) | flutters: pitch −12.6 to +10.0°, net +17.4°, 2 drift reversals | tumbled −266° |
| 5 × 8 cm (1.6) | tumbles +268° | fluttered |
| 5 × 5 cm (1) | tumbles +276° | swung to 67° and was turning over at 0.5 s |

The first 0.1 s matches (the release ratios within 0.0003). Both of APW05's regimes still appear, so S3M's own two-regime verdict
holds. The per-card letter fails on the 2.5 card; the 1.6 card meets its letter (2 reversals) and the square card meets its letter
(past 45°). The motion is chaotic and its air carries particles (a run is one sample). Phase 1 ran no V5, so nothing separates the
run-to-run spread, the s7 keys and this machine. **Attribution runs** (written, not run; about 17 min each, on a quiet desktop under
the owner rule):

```
S7="uv run --frozen --project tool/plane python tool/aero_s7.py"; B=build/win-release-double/Release/aero_run.exe; S=app/config/aero/v5_card_2p5.json
$S7 run p2/gate/attr/v5_card_2p5_rep --scene $S --binary $B --set acceleration.step_policy=legacy --untimed        # the spread: the same s7 run again
$S7 run p2/gate/attr/v5_card_2p5_legacy --scene $S --binary $B --profile legacy --untimed                          # 83a5db6's algorithms on this machine
$S7 run p2/gate/attr/v5_card_2p5_p1keys --scene $S --binary $B --set acceleration.step_policy=legacy \
    --set acceleration.sweep_start=cold --set acceleration.relax=1 --set acceleration.anderson=0 --set acceleration.robin_tol=1e-6 \
    --set acceleration.robin_warm=false --set acceleration.mg_level_iters=1 --set acceleration.mg_cycle=V \
    --set acceleration.mg_coarsest_iters=10 --set acceleration.probe_tol=1e-6 --set acceleration.probe_stream=false \
    --set acceleration.shell_preconditioner=block_jacobi --untimed                                                  # P2-RC16's all-keys form
```

How to read them:
- If the legacy or all-keys run tumbles and a second s7 run does not, P2-RC16's groups follow, one at a time (sweep_start;
  relax/anderson; robin_tol/robin_warm; shell_preconditioner).
- If the legacy run flutters too, the reading is the scene's sensitivity on this machine, a spec-row matter (Task 14).

**Step 10's outcome** (the controller's ruling of 2026-10-29 11:56). The queue was `output/s7/scripts/p2/t12_attr.sh`, its log
`t12_attr.log` beside it. It ran 12:04:16–14:53:05, untimed, on the gate's binaries (checked at its start and end), and wrote the report
`p2/gate/attr/attr_report.md` (`t12_attr_report.py`: `aero_v6.py`'s own `run_summary`, `v5` and `v6a` on each run's directory, since its
`report` keys runs by the configs' `output_dir`).

| run (`output/s7/p2/gate/…`) | exit | wall (s) | regime | net turn | pitch min, max | drift reversals | sweeps, capped |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `v5/card_2p5` (the gate's s7 run) | 0 | 1,056.0 | flutter | +17.4° | −12.6, +10.0° | 2 | 3.487, 0 |
| `attr/v5_card_2p5_rep` (the s7 run again) | 0 | 1,064.2 | flutter | −28.6° | −64.4, +10.5° | 2 | 3.391, 0 |
| `attr/v5_card_2p5_legacy` (`--profile legacy`: 83a5db6's algorithms) | 0 | 2,494.5 | flutter | +25.1° | −38.6, +15.1° | 2 | 3.923, 23 |
| `attr/v5_card_2p5_p1keys` (every phase-2 key at its phase-1 value) | 0 | 2,191.0 | flutter | +17.8° | −22.1, +8.6° | 2 | 4.009, 7 |

Every release ratio is 0.8388. **The reading (the controller's ruling G): the machine and the run-to-run spread, not phase 2's
keys.** The s7 repeat follows the gate's run for its first 0.175 s, then another trajectory (net −28.6° against +17.4°, a swing to
−64°): every run is one sample, as the oracle's clusters show for the air. 83a5db6's algorithms on this binary flutter too, and
restoring every phase-2 key does not bring S3M's tumble back. **P2-RC16's groups did not run** (the queue's condition: the all-keys run
would have to tumble while the repeat does not), and no key is reverted — P2-RC16's last sentence does not apply. No s7 default, scene
or config changed. The FAIL on the letter stands as a gate finding. The letter's wording ("2.5 turns past −180°" against S3M's single
sample of the old machine, net −266° with 3 reversals) and the regime's re-measurement on this machine go to Task 14's pointer and the
owner.

The attribution runs' `run.json` heads differ: f65c1d1 for the first run, 84c14b3 for the rest. The controller's two ledger and
review commits (c857b9b, 84c14b3; `git diff f65c1d1 84c14b3` is `handoff/s7/phase2-ledger.md` and `p2-task-12-review.md` alone)
landed on the main checkout during the queue. Every run names the gate's binary (6a71b082…), and the queue checked the binaries at
its start and end.
**F2 — V6(a)'s plateau eases below the band in its last 10 ms (marginal); not phase 2's (Step 10, ruling H).** The descent every 5 ms from `v6/a_landing/sheet.csv` is
0.5464–0.5625 m/s from 0.28 to 0.345 s, then 0.5378, 0.5305 and 0.5342 m/s at 0.350, 0.355 and 0.360 s. That is up to 9.5 mm/s below
0.55 − 0.01. The peak, 0.5654 at 0.319 s, is S3M's 0.566 at 0.32 s, and the first floor pair is at S3M's time. S3M's own run is not on
this machine, so its frames at 0.35 s cannot be compared. By the ledger's Task 1 hand-back ruling (2026-10-26) **the first attribution
pair is `sweep_start=cold` alone** (about 35 min each):

```
$S7 run p2/gate/attr/v6a_landing_cold --scene app/config/aero/v6a_landing.json --binary $B --set acceleration.step_policy=legacy \
    --set acceleration.sweep_start=cold --untimed
$S7 run p2/gate/attr/v6a_landing_rep --scene app/config/aero/v6a_landing.json --binary $B --set acceleration.step_policy=legacy --untimed
```

Before the first floor pair `resolve_warm` makes no difference: the two V6(a) runs are identical to step 11,611.

**Step 10's outcome** (`t12_attr.sh`, `attr_report.md`; the legacy run added by the controller's ruling H and run by the re-launched
queue, its first log kept as `t12_attr_1.log`):

| run (`output/s7/p2/gate/…`) | exit | wall (s) | first floor pair | peak descent | 0.350 / 0.355 / 0.360 s | leak max |
| --- | --- | --- | --- | --- | --- | --- |
| `v6/a_landing` (the gate's) | 0 | 2,064.4 | 0.56372 s | 0.5654 m/s at 0.319 s | 0.5378 / 0.5305 / 0.5342 m/s | 1.46e-12 m³ |
| `attr/v6a_landing_cold` (`sweep_start=cold` alone) | 0 | 2,120.3 | 0.56382 s | 0.5655 m/s at 0.319 s | 0.5378 / 0.5305 / 0.5342 m/s | 5.34e-12 m³ |
| `attr/v6a_landing_rep` (the s7 run again) | 0 | 2,064.1 | 0.56372 s | 0.5654 m/s at 0.319 s | 0.5378 / 0.5305 / 0.5342 m/s | 1.46e-12 m³ |
| `attr/v6a_landing_legacy` (`--profile legacy`: 83a5db6's algorithms) | 0 | 3,957.4 | 0.56412 s | 0.5656 m/s at 0.319 s | **0.5382 / 0.5312 / 0.5344 m/s** | 2.81e-11 m³ |

The repeat's `sheet.csv` is byte-identical to the gate's: the scene is deterministic, so the spread is nil here. The cold start gives the
same samples to the digit. **The reading (the controller's ruling H): the dip is not phase 2's.** 83a5db6's own algorithms on this
binary ease the same way, to within 0.7 mm/s. It is the machine's or the letter's: the band is S3M's reading of its own run on the old
machine, and the legacy run's leak, 2.81e-11 m³, is S3M's 2.8e-11. No further pair or group runs in phase 2. The reading goes to
Task 14's pointer and §3.7. No default changes.

**Step 10's night** (both F1 and F2):
- six runs: 9,934 s in the first queue (12:04:16–14:53:05) and 3,957 s for the legacy V6(a) run (14:57:57–16:03:56) — about 232
  GPU-minutes of runs, 235 minutes from the first start to the last end;
- one quiet wait of 92 s before the cold V6(a) run (the GPU at 6 % on one look; the owner idle, 29,044 s);
- no owner stop; `watch_owner.err` empty;
- the binaries the gate's at both queues' starts and ends;
- the runs' heads: f65c1d1 for `v5_card_2p5_rep`, 84c14b3 for the other five (see F1).

**F3 — V6(c)'s ending rule (a wording amendment, not a run failure).** The onset is S3M's: the air's speed grows more than 1 % a step
from step 1,682, t = 0.081715 s. The run ends at t = 0.0838153 s, step 2,182, by the clock guard ("t + h == t", h = 6.8e-18 s). S3's
final review added that guard (fec9eb6), and S3M §7 already says it "would have ended the run at step 2180". S3M's run predates it and
ended on the Robin solve's NaN. The spec's §3.5 line "ended by the non-finite rule" should read "ended by the runner's clock guard (S3M
§7)": a pointer for Task 14.

**F4 — The factor path costs more than block-Jacobi after a landing (cost; Task 9's area and Task 13's table).** In flight the factor
holds its decision: 2.66–2.77 PCG iterations a Newton step, the shell 26.7–27.2 ms a step against phase 1's 174.4–174.7. After the
touchdown its iterations rise to 40.8–41.5 on the glides (E4: 57.1), each costing about 13× block-Jacobi's (§3.1.4: 315 against
24 µs). The glides' shell takes 722 / 807 ms a step over their last 80–90 ms against phase 1's 390 / 466.

On E4, read as information because the run is shared: 1,724 against 465 ms a step after the landing, and the whole run 6,184.7 s
against phase 1's 4,401.6 s, slower than phase 1. The teaser swaps factors 577 times (1,346 iterations-rule requests, 28 % of its Newton
steps on a stale factor).

This is not a gate item, and §4.6 (3) holds no merge on it. It matters for Task 13's cost table (split the flight from the landing)
and for the factor path's owner: a fall-back to block-Jacobi when the factor's iterations a Newton step pass the paired break-even,
about bj iterations / 13, is the obvious candidate. A rule change is the controller's to dispatch.

**F5 — The touchdown remains the thinnest point.** It is within on both runs, but run 2 and Task 9's untimed glide land exactly
12 frames early. A second gate pair could straddle. This is recorded for the owner, as at phase 1; P2-RC15 makes it no finding.

**F6 — E4 whole is shared by the in-run window check from step 10,000** (re-judged shared; no sharer). Phase 1's E4 was shared the
same way from step 9,000. The landing's work mix (F4) moves the per-iteration fit. Its trajectory and counts are quoted; its times are
not protocol times. Task 13 should not take E4 whole as a cost row without saying so.

## 6. Rulings

1. Ruling: `split_phase_root` reads any `p<digits>/` head but `p1/` as its own root — why: the plan's letter ("`p2/` (or any
   `p<digit>/` other than `p1/`)") and phase 3's tags — cost if wrong: none (phase 1's forms pinned by the test).
2. Ruling (accepted by the controller at launch): the three cost windows are up to 3 completed `--repeats 0` attempts, and an owner stop
   is not one of them — why: the tool's own repeat would start without the quiet wait and the watcher — cost if wrong: none (all three
   idle at attempt 1).
3. Ruling (accepted): the order test runs through the worktree's tool (Step 1's `split`, uncommitted until Step 9) with the main
   checkout's absolute `aero_run.exe` — why: the main checkout's `split` would write under `p1/p2/gate` — cost if wrong: the six runs'
   run.json name the worktree's HEAD, the same b086a98.
4. Ruling: the watcher stops a run's simulation alone, by the PID in its procs.log, the controller's form; before a launch it stops the
   step's own tree (the tool waiting or in its canary gate); after the simulation ended it stops nothing — why: the brief's two
   formulations reconciled, the canary after a stopped run being the tool's own — cost if wrong: about 3 min of canary on the GPU per
   stop with the owner active (four stops).
5. Ruling: the queue stops if aero_run, cs_run or air_run differ from `p2/t11merge/binaries.txt` — why: the gate must measure the merged
   tree's build — cost if wrong: none (they matched).
6. Ruling: in `t12_tables.py` `factor`, "stale" is a factor step within the lag's 3 steps before a swap, read from the ledger. It equals
   `factorcheck`'s classes on Task 9's `e4_xcheck_1` exactly.
   - The swap detection was fixed after the queue's analysis: the diagnostic's frame-split steps run without the factor (age −1), and
     the first version counted the age's return as a swap (595 against the log's 133 jobs). The interval mean was also truncated to an
     integer.
   - The tables were regenerated (CPU only, no marker); the queue's original output is kept as `p2/gate/t12_tables_queue.md`.
   - Cost if wrong: none for the other parts, whose numbers are unchanged.
7. Ruling: E4 whole's trajectory, invariants and counts are quoted although its verdict is shared; its times are information only —
   why: sharing moves clocks, not arithmetic, and no other process ran (1,167 polls); phase 1's E4 was quoted the same way — cost if
   wrong: none for the gate; F4's E4 ms are marked as information.
8. Ruling: V5's 2.5 card is a FAIL of §3.5's letter, reported with attribution commands and not run — why: the brief (fix nothing, a GPU
   run only on the controller's word) and one chaotic sample — cost if wrong: the cause stays open until the controller dispatches the
   runs.
9. Ruling: V6(a)'s plateau is read every 5 ms from `sheet.csv` (S3M quoted frame values) against 0.55–0.56 ± 0.01 m/s — why: §3.5's row
   — cost if wrong: a per-step reading dips to 0.530 at 0.36 s too; the finding stands either way.
10. Ruling: the teaser's release window is phase 1's fixed 0.979–1.0145 s — why: comparability with §2.4 (c)'s four samples — cost if
    wrong: none (phase 2 caps none from the release to the landing).
11. Ruling: Task 9's untimed whole glide (`p2/t9/glide3_factor_whole`) is a third touchdown sample for information, its `check_glide`
    written into `p2/gate/info_t9_glide/` — why: the same arithmetic (Tasks 10b and 11 are bitwise neutral) — cost if wrong: none (not
    in the verdict).
12. Ruling: the report is committed in its own commit after the plan's commit of the three files — why: Task 18's form (4f01bef) —
    cost if wrong: one more commit.
13. Ruling (Step 10): the 2.5 card's regime is decided by `aero_v6.py`'s rule ("tumble" at a net turn of 180° or more either way;
    "flutter" at two or more turning points with a reversal), and the groups' condition is read literally — run them only if the
    all-keys run tumbles, the repeat does not and the legacy run does not flutter. Why: the controller's wording and S3M's own
    classifier. Cost if wrong: none here (no run turned past ±180°).
14. Ruling (Step 10): the attribution report reads each run with `aero_v6.py`'s functions on its own directory
    (`t12_attr_report.py`), not its `report` command, which finds runs by the configs' `output_dir`. Why: the runs' names are the
    report's, as the controller asked. Cost if wrong: none (the same functions, the gate's runs reproduced beside).

## 7. Concerns

- **F1 and F2 are attributed (Step 10).** F1 is the machine's and the spread's (ruling G): §3.5's per-card V5 row wants the spec's
  amendment (Task 14). F2 is not phase 2's (ruling H: 83a5db6's algorithms dip the same): the machine's or the letter's, recorded for
  Task 14 and §3.7. No default, scene or config changed.
- **The review's four Minors are fixed in the third commit:**
  - (1) `split_errors`' docstring names both roots;
  - (2) the runs' head f65c1d1 named in §2, and `t12_tables.md`'s `factor` part says its swaps are the ledger's (the logs' jobs one more
    at an in-flight end; the diagnostic's 133 swap lines against 131);
  - (3) §3.6 names the glide-whole references' shared and undetermined verdicts (counts, which the clock does not move) and pins the E4
    window to its whole 1,560 steps (the review's 10-step check beside);
  - (4) §3.4 (e)'s V6(a) cell reads a marginal miss on the last 10 ms, with the attribution beside it.
- **F4 (the factor path after a landing)** makes E4 whole slower than phase 1's, and the glide's last 80–90 ms 1.7–1.9× phase 1's shell.
  It bears on the phase's cost target (Task 13) and on the factor path's adoption, which was measured on E4's first 0.2 s (P2-RA14).
- The touchdown sits at the tolerance's edge on 2 of 3 phase-2 samples (F5).
- `aero_s7.py invariants` still reads the capped bound over the whole run, so E4 shows "NO" against the amended reading. Its A15 floor
  is 1e-4 of the summed particle-steps and decides nothing. Both stand since phase 1; the Minors below.
- The analyses' first pass (`analyse.log`) carries the misread swap count of the diagnostic (ruling 6); `t12_tables.md` is the corrected
  one.

**Minors I would fold to Task 13** (the tool and the document):
- (M1) `aero_s7.py invariants`: a flight reading of the capped bound (release to touchdown from `check_glide.json`, the landing
  recorded), as §3.3's amendment reads it, instead of the whole-run share that reads E4 "NO".
- (M2) `aero_s7.py invariants`: the A15 floor as §3.3's amendment (1e-4 of the run's mean particle count per simulated second, the NFM
  ones per sample), not of the summed particle-steps.
- (M3) Task 13's cost table: the glide whole and E4 split at the touchdown (flight / landing), so F4's landing cost is visible beside
  the flight's.
- (M4) `rejudge` on Task 13's three windows: the gate rejudged only the five whole runs.

## 8. Process

- No GPU work of mine outside the queue.
- After the launch nothing of mine ran on the machine until the controller's DONE message. After it: CPU reads, the tables regenerated,
  three small analysis scripts in the scratchpad (`<scratchpad>/t12/`), no marker standing.
- No build; nothing under `src/`, `test/` or `app/config` touched.
- git only with `-C` on the worktree.
- Step 10: the attribution queue was the only GPU work: `t12_attr.sh`, launched 12:03:44, "T12 ATTR DONE" 14:53:09; re-launched
  14:57:23 for the legacy V6(a) run, "T12 ATTR DONE" 16:04:01. The queue and its report script, `t12_attr_report.py`, stay under
  `output/s7/scripts/p2/`, not committed, as the gate's scripts. While it ran, CPU edits only; `t12_tables.md` was regenerated after
  its first DONE line.
- No permission refused; no PowerShell used.
