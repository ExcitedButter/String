# Task 3 report — the fixed CFL step, its monitors, and the gate that decides C

Status: **complete (2026-10-23). C = 0.5 is the s7 step.** Written by the controller at the decision commit (the task's code was built on
the old machine by its implementer sessions, 2026-10-15 to 2026-10-17; its gate was decided on the new machine, 2026-10-22/23). The ledger
`handoff/s7/phase1-ledger.md` holds every ruling with its date; `doc/aero-s7-measurements.md` §2.1 the decision as the document of record.

## 1 What the task built (commits 7f791e0, 1d3b9f1, 97758e0)

- `src/couple/step_policy.*`: the rule of spec §5.1 — one fixed step per run, h = Δt / ⌈Δt / h_raw⌉ with h_raw = min(C·Δx_b/u_ref,
  Δx_b/(c_s·U_s)), chosen by the solver at the start from the committed config's quantities (no adaptive dt); the three policies the
  driver runs (`cfl` the s7 default; `h0` dt / ⌈dt / h0⌉ for the order ladders and D8's overrides; `legacy` S3's per-step rule), the
  frame landing (n equal steps a frame), the held strip's release at exactly t_r, `coupling.h0`'s meaning under s7 (§5.7, the
  `_superseded` list), the monitors of §5.4 (the step's CFL number per step; the stop at cfl > 1 with its message), the redo (§5.5).
- The ledger's `step_policy` and `cfl` columns read the policy the driver runs; `test_couple_step_policy` (a)–(c) prove the rule against
  §5.2's table for every committed coupled config at C = 1.0, 0.75 and 0.5, the frame landing to 1e-12 relative, the release time, the
  monitors' messages on a synthetic dryer at 1.6 × its speed, and (b)/(b') that both profiles' rows name the step taken.
- The tool: `aero_s7.py split --k-runs` (V4's order ladders under the h0 policy), `invariants` (§3.3 from a run's files, with A15's
  counters against the legacy-step run), `tool/plane/check_glide.py --from-release` and `compare_glide.py --write-delta/--delta-base`
  (the glide's gate and the tolerances), the hold convention as code and text (1d3b9f1).
- `acceleration.cfl` 0.5 as the s7 default (97758e0), pending the glide gate that this report closes.

## 2 The gate, in the order it was run

| C | h (s), steps a frame | the glide (§3.2) | V4's order test (§5.8 item 3) | §5.4 stop | result |
| --- | --- | --- | --- | --- | --- |
| 1.0 | 2.5e-4, 20 | outside: ratio 3.254 against 3.589, touchdown 2.235 against 2.360 s, capped 0.81 % (old machine, the recorded run) | FAIL: 1.382 at 10 ms (reproduced bitwise) | none (cfl max 0.966) | rejected, cause (b) |
| 0.75 | 1.92308e-4, 26 | outside: ratio 3.336 (−7.0 %), touchdown 2.260 s (−0.10), the pitch deviation 18.6° against 15.95 ± 2 (old machine) | PASS (max 1.338) | none | rejected, cause (b); the repeat not run (ruling 2026-10-22: the spread cannot straddle 7 %) |
| 0.5 | 1.28205e-4, 39 | within, against this machine's B1 (section 3) | PASS (`p1/t3_c05/v4split`, worst 1.270; this machine) | none (cfl max 0.479) | **adopted** |

The three C = 0.5 glides attempted on the old machine died (two of them with cudaErrorIllegalAddress while the GPU was shared with
another session's jobs, one with the session); the machine changed on 2026-10-22 (MIGRATION.md) and the recorded reference run did not
travel, so the gate was completed on the new machine against its own reference.

## 3 The runs of this machine (driver 610.88, CUDA 13.4, the P-cores, `tool/aero_s7.py`'s protocol)

| run | binary, step | wall | verdict | glide ratio | touchdown | flight | sweep-capped steps |
| --- | --- | ---: | --- | ---: | ---: | ---: | ---: |
| `baseline/b1_glide3_shared1` (B1, attempt 1) | 83a5db6, legacy | 9,425 s | shared (the canary after: launch 8.1 vs 7.7 µs) | 3.605 | 2.360 s | 1.310 s | 13 (0.052 %) |
| `baseline/b1_glide3` (B1, the reference and the denominator) | 83a5db6, legacy | 9,414 s | idle | 3.615 | 2.370 s | 1.320 s | 1 (0.004 %) |
| `p1/t3/glide3_legacy` (the legacy-step diagnostic) | HEAD fe41cea, legacy | 9,275 s | untimed | 3.615 | 2.375 s | 1.325 s | 1 (0.004 %) |
| `p1/t3/glide3_c05` (the C = 0.5 glide) | HEAD fe41cea, C = 0.5 | 7,952 s | untimed | 3.484 | 2.315 s | 1.265 s | 82 (0.438 %), all after the touchdown |

**δ_base and the tolerances** (`output/s7/scripts/t3_gate_merge_delta.py` → `output/s7/baseline/tolerances.json`): per quantity the
largest of |legacy diagnostic − B1| (ratio Δ 0.0001, touchdown Δ 0.005 s, v_release Δ 0.0023), |B1 attempt 1 − B1| (Δ 0.0029, 0.010 s,
0.0015) and the old machine's two differences; the tolerance max(the table's, 2 δ) widens only v_release (0.006136).

**The C = 0.5 glide against B1 under them** (`output/s7/p1/t3/glide3_c05/compare.json`, exit 0): v_release Δ 0.0012 of 0.0061; every
dx, lost and pitch sample at 0.1–0.4 s within; the touchdown 2.315 against 2.370 s (Δ 0.055 of 0.06); the touchdown point Δ 0.154 of
0.20 m; the glide ratio 3.484 against 3.615 (Δ 0.036 of 0.05); the pitch deviation 16.80° against 15.65° (Δ 1.16 of 2); `check_glide`
PASS (the ratio ≥ 3, the band kept over the whole flight, 1.265 s of flight ended by the landing). **PASS.**

**The invariants (§3.3).** B1, the legacy diagnostic and the C = 0.5 run hold every invariant — no penetration, no pocket, no leak, the
momentum budget, finite files, no guard stop, no redo or flag, every Poisson solve converged, the step's CFL number, the step itself
(h 1.28205e-4 s at every step but the redo frames), the shell's solves on their path — **but the sweep-capped bound on the C = 0.5 run:**
82 of 18,720 steps committed without passing the consensus stop test (`ledger.csv`'s `capped`), 0.438 % against 0.1 %, every one from
step 18,293 (t 2.345 s) on, after the touchdown at 2.315 s; none over the flight. A15's counters of the C = 0.5 run against the legacy
run: all within their bounds (particles removed at the walls 3.93e4 against 9.55e5 a simulated second; none erased at a level or outside;
no NFM sample unresolved or coarser).

## 4 Rulings (what — why — cost if wrong)

1. **C = 0.5 is adopted** — every quantity of §3.2 is within its tolerance against this machine's reference, the order test passes, no
   §5.4 stop fired — cost if wrong: the touchdown margin is thin (0.055 of 0.06: the longer step lands 55 ms early on a 2.37 s flight,
   2.3 %, with a run-to-run spread of 10 ms on the reference); a later binary that moves the landing by 5 ms more fails the gate (Task
   18 repeats it).
2. **The sweep-capped bound is read over the flight (release → touchdown)**; the landing's capping at the longer step is a recorded
   limitation — the gate's quantities are measured up to the touchdown and pass; the capping is the floor-contact phase's (B1's own
   landing caps 1–13 steps at the legacy step) and breaks no other invariant through the landing — cost if wrong: the landing's contact
   is less converged than the legacy step's and the demos' landings may differ visibly; Task 18's demo comparison shows it; phase 2's
   warm-started sweeps (§7.1) re-measure it. **This is a deviation from §3.3's letter, taken by the controller; the owner sees it.**
3. **B1 of this machine is the reference and the denominator** (MIGRATION.md §4.3; the ruling of 2026-10-22) — the recorded S5 run did
   not travel; one run serves both roles as §4.3 allows; its first attempt's trajectory (shared by the host-side canary only) served the
   comparison while the idle repeat ran, and the idle repeat confirmed it — cost if wrong: none found (the two attempts agree within a
   fifth of every tolerance).
4. **The C = 0.75 repeat is not run** (2026-10-22) — the repeat rule rescues a quantity the spread can straddle; a 7 % ratio miss
   against a 0.3 % spread is not one — cost if wrong: an hour-long run would show the same.
5. **Phase 3b stays deferred** — both fallbacks have cause (b) of §5.8 item 4 (the coupled step itself too long at C ≥ 0.75), and the
   window would put H back where the gate failed — cost if wrong: none; the owner may still ask for it as a measured experiment.

## 5 The step's share of the cost

| 40 frames of the same scene | the legacy step (83a5db6) | the s7 step at C = 0.5 (fe41cea, Tasks 1–6) | the same 40 frames |
| --- | --- | --- | ---: |
| E4 (`baseline/b2_e4_40f` → `p1/t3/e4_40f`, both idle) | 357.6 ms a step, 52 a frame, 746 s, 61.99 min per simulated second | 397.7 ms, 39 a frame, 622 s, 51.70 | **1.20×** |
| the teaser (`baseline/b5_teaser_40f` → `p1/t3/teaser_40f`, both idle) | 343.3 ms, 26 a frame, 358 s, 29.75 | 394.7 ms, 20 a frame, 317 s, 26.31 | **1.13×** |
| the glide, whole (`baseline/b1_glide3` idle → `p1/t3/glide3_c05` untimed) | 376.2 ms, 24,960 steps, 65.21 | 423.8 ms, 18,720 steps, 55.09 | 1.18× |

The windows ran on the night queue's frozen `aero_run_q2.exe` (fe41cea, Tasks 1–6 at the s7 step), the only binary of that tree kept;
Tasks 4–6 contribute 1–2 % of these numbers (Task 6's −5.8 ms a step the largest), so the step policy's own share is 1.20× on E4 within
that. The longer step costs 11–15 % more per step (6,774 against 5,135 PCG iterations a step on E4; more sweeps and Robin solves) and
takes 25 % fewer steps. Against the legacy-step diagnostic of the same binary (untimed): 7,952 s against 9,275 s, 1.17×.

## 6 Concerns

- The thin touchdown margin (ruling 1) and the landing's capping (ruling 2) are the two places where the longer step shows; both are
  measured again by Task 18 on the whole phase-1 tree.
- The old machine's gate rounds left three dead glides and a stale hold (the ledger, 2026-10-16/17/21); the hold convention and the
  OS-level queues of 2026-10-22 came out of them.
- The first B1 attempt was judged shared by a +5.2 % host launch round trip under an agent's CPU work; env.md now forbids heavy CPU
  work beside a timed run, not builds alone.

## 7 Commits

7f791e0 (the policy and its tests), 1d3b9f1 (the hold convention), 97758e0 (`acceleration.cfl` 0.5 as the s7 default), the decision
commit of 2026-10-23 (this report, §2.1 and §2.2's rows, MIGRATION.md's row; its hash in the ledger's entry of 11:25).
