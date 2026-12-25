# S7 phase 2, Task 2 report - the consensus over-relaxed, and Anderson acceleration measured (spec §7.4)

**Status:** DONE_WITH_CONCERNS (branch `s7-p2-t2` from s7-perf 0b103e4, Task 1's merge; the code and the matrix tool 799595a, the decision's s7 defaults 357eaba, the one-sided launch band after a run 719053a (the controller's ruling of 2026-10-27 04:15), the measurements and this report in the commit after it).

## What changed (file:line at 799595a)

- **The keys** `acceleration.relax` (a number in (0, 2) exclusive, P2-RC5) and `acceleration.anderson` (an integer 0–3):
  `src/scene/scene_desc.h:281-282` (`AccelerationDesc`), `src/scene/scene_desc.cpp:865-870` (read with `as_number` / `as_int`,
  then "must be in (0, 2)" / "must be 0, 1, 2 or 3"), `:1303-1304` (written as given); `src/scene/acceleration.h:28-32` (the table's
  rows), `:65-69` (`AccelerationSettings::relax`, `anderson`); `src/scene/acceleration.cpp:56-62` (resolved: the key when given, absent
  relax s7 1.5 / legacy 1.0, anderson 0 at 799595a; at 357eaba, the decision, relax 1.0 under both and anderson s7 3 / legacy 0; a value
  outside the ranges refused as the parser does), `:86` (the JSON block), `:105-109` (the
  banner's `, relax %g, anderson %d` after `sweep_start`).
- **The relaxed datum** (P2-RC1): `src/couple/admm_device.cu:27-35` `k_sigma_relaxed` (ξ = ν + α (N v − ν), σ̃ = ξ − J/β, each
  operation `__d*_rn`: exact at N v = ν), `:216-220` `launch_sigma_relaxed`; `src/couple/aero_simulator.cu:1393-1396`: relax exactly 1.0
  launches phase 1's `k_sigma` (its bits), any other value the relaxed kernel with ν = ν^k (before the swaps). Sweep 0 is never relaxed.
  The stop test's r_p stays max |N v^k − ν^{k+1}| (`launch_residual_maxima` on `d_Nv`, unchanged), the β rule, the commit and
  J_felt unchanged.
- **Anderson on the device** (P2-RC2–P2-RC4): `src/couple/anderson_device.cuh` (new: `AndersonState`, `aa_solve_small` — LDLᵀ with the
  pivot test d_i > 1e-12 H_ii, the oldest column dropped on a failed pivot or a non-finite θ, its operations one rounding each on the host
  and the device alike — and `AndersonDevice`), `src/couple/anderson_device.cu` (new: `k_aa_reset`, `k_aa_stage`, `k_aa_solve`,
  `k_aa_mix` in the plan's exact form; the legacy default stream, `#error` otherwise). The driver: `aero_simulator.cu:478-484` (the
  constructor checks relax and anderson and `aa.init`), `:1244` (`aa.reset()` at every attempt), `:1286` (`aa.ensure`), `:1413-1417`
  (`aa.step` after a failed stop test of a sweep k < k_max, on (ν_in, J_in) the iterate the shell was given and (ν, J) its output; the
  mixed iterate overwrites ν, J, so the next sweep's ν̂, its datum and the commit's (J_in, ν_in) are the iterate the shell was given),
  `:1506` (`row.anderson_accepted`); `src/couple/step_readback.h:30-32` (`LedgerSums::anderson_accepted, pad_aa`, zeroed by
  `k_step_reset`); `src/couple/ledger.h:38-40` (the columns' comment).
- **The ledger's relax** `aero_simulator.cu:873` (`row.relax = acc.relax`); **the reference algebra's refusal** (P2-RC6)
  `:1649-1652` (`std::logic_error` naming relax and anderson).
- **The sweep log** (P2-RC10): `aero_simulator.h:121-125` `SweepStat`, `:199-202` `last_sweep_stats()`; `aero_simulator.cu:355`
  (Impl's vector), cleared at `:929` and `:1236`, pushed at `:1057`, `:1084` (the reference) and `:1376`, `:1408` (the device: sweep 0
  only when it was read); `src/couple/coupled_run.cu:173-178` (`CS_SWEEP_LOG` → `sweeps.csv`: step, k, r_p, r_d, dv, tol =
  eps_a + eps_r dv), `:216` (flushed with the other CSVs), `:266-268` (the rows after the sheet's).
- **The tool** `tool/aero_s7.py:651-861` (`MATRIX_RE`, `S3M_SWEEPS`, `matrix_row`, `matrix_cells_of`, `matrix_decision`,
  `matrix_text`, `cmd_matrix`), the parser's `matrix` and the docstring's line; `tool/plane/test_aero_s7.py` (the three matrix tests).
- **The tests** (below).

## The tests (test first)

Step 1's two tests failed to compile first (`test_scene_config.cpp(472)`: `'relax': is not a member of 'cs::AccelerationDesc'`;
`test_aero_run_options.cpp(122)`: `'relax': is not a member of 'cs::AccelerationSettings'`), built alone with
`-p:BuildProjectReferences=false` (20:45–20:46). The consensus's tests were then built against the driver before its wiring (the keys
and the headers in, `aero_simulator.cu` unchanged) and run under `HOLD.p2t2` 21:01:15–21:01:48: each failed at its new assertion —
`test_couple_scalar.cu, line 241` (`worst <= 1e-10`: the ratio at relax 1.3 is the unrelaxed one), `test_couple_oracles.cu, line 354`
(`R.replay_max_first3 <= 1e-9 && R.anderson_accepted >= 1`: nothing mixed), `test_couple_sweeps.cu, line 532` (`row.relax == 1.5`).
`test_couple_anderson` was written beside its implementation; its drop-rule assertion was shown failing under a local mutation
(`k_aa_solve`'s `cur > prev` disabled: `Assertion failed: inf_norm(g) > g_prev && st.mixed == 0 && st.count == 0, ... line 326`,
`HOLD.p2t2` 21:17:38–21:18:09; reverted, rebuilt, passing again at 21:19). The tool's three tests failed first (`invalid choice:
'matrix'`), then passed.

The lines (`output/s7/p2/t2/tests/*.txt`, the run under `HOLD.p2t2` 21:02:57–21:03:33; ctest's runs below):

- `test_couple_scalar` (d), (e): every signed per-sweep ratio within 1.1e-14 of ρ = 1 − αγ (tolerance 1e-10; no floor needed at α = 1):
  β = 0.3 a, γ 0.416446: ρ 0.583554 / 0.458621 / 0.375332 / 0.292042 at α 1.0 / 1.3 / 1.5 / 1.7 (|q − ρ| ≤ 4.4e-16, 6.7e-16, 2.3e-15,
  5.2e-15); β = 3 a, γ 0.329832: 0.670168 / 0.571218 / 0.505252 / 0.439286 (≤ 5.1e-15, 2.7e-15, 3.7e-15, 3.7e-15); the stiff mode
  (b_air 1e-3 kg, β = 0.1 a), γ 0.825363: 0.174637 / −0.072972 / −0.238045 / −0.403117 (≤ 1.7e-15, 1.1e-14, 2.2e-15, 8.3e-16) — the
  sign alternates from α = 1.3 on (§7.4's risk, measured: |ρ| 0.40 at α 1.7 against 0.17 at α 1); every regular sweep's r_p equal to
  |N v^k − ν^{k+1}| of its record bit for bit; the ledger's relax.
- `test_couple_oracles` (c), case (a)'s air, k_max 50, eps 1e-10 — sweeps to converge (all converged, none capped), against the KKT
  solution (last J, J_c, velocities; tolerance 1e-8), against the relaxed host replay (tolerance 1e-9; with Anderson over sweeps 0–2):
  (1.0, 0) 38 sweeps, 2.5e-10 / 4.2e-11 / 6.9e-11, 2.4e-14; (1.3, 0) 27, 1.3e-10 / 2.9e-11 / 4.7e-11, 2.4e-14; (1.5, 0) 22, 7.5e-11 /
  2.1e-11 / 3.3e-11, 2.4e-14; (1.7, 0) 18, 3.8e-11 / 1.4e-11 / 2.2e-11, 2.4e-14; (1.0, 3) 11 sweeps, 9 mixed, 1.9e-10 / 2.6e-11 /
  3.2e-11, 1.4e-14; (1.3, 3) 11, 9 mixed; (1.5, 3) 11, 9 mixed; (1.7, 3) 10, 8 mixed (all within 1e-8 of KKT, sweeps 0–2 within
  2.1e-14 of the replay); every m = 3 cell's second simulator gives every sweep's J bit for bit; the s7 profile's resolved cell
  after the decision is (1.0, 3): 11 sweeps, the KKT check as the (1.0, 3) cell's (the run at 03:29 under `HOLD.p2t2`).
- `test_couple_sweeps` (q): relax 1.5, anderson 0: 20 steps, 23 sweeps, every step converged, mom_err / mom_err_bound up to 8.1e-3,
  J_felt recomputed from the record within 0.000e+00 relative, bit for bit (`output/s7/p2/t2/tests/test_couple_sweeps_q.txt`) (tolerance 1e-12); anderson 3: 22 sweeps, 1 mixed, mom_err / bound up to 4.3e-3;
  `anderson_accepted` ≤ max(0, sweeps − 2) on every row; `set_reference_algebra(true)` refused on a relaxed and on an Anderson
  simulator, naming both. (o) unchanged (the device algebra bit for bit the reference's under both β rules).
- `test_couple_anderson`: (a) 20 random SPD systems within 1e-12 of Eigen's LDLT; rank 2 (the oldest column twice the newest): 2 used,
  θ = the newest two's 2 × 2 solution (0.354745, −0.0914989), θ[2] 0; a zero Gram, a NaN diagonal and a NaN right side: 0 used.
  (b) n = 3,500, m = 3, 8 sweeps: 7 mixed; the device's history (T(z^k), g^k, the dF and dG columns) the host replay's bit for bit; the
  device's Gram and dGᵀg within 1.6e-16 of the host's compensated sums (tolerance 1e-12, each relative to its Cauchy–Schwarz scale);
  θ within 7.7e-14, the mixed z within 1.3e-14 (tolerance 1e-10); |g|∞ after 8 sweeps 1.785e-2 mixed against 1.952e-1 plain; the
  sequence twice, every z bit for bit. (c) |g|∞ 0.99991, 0.89139, 0.69284, then 3.5670 at the D = 1.5 I sweep: count 0, mixed 0; the
  fifth sweep (|g| 1.1023) count 1, mixed 1. (d) after `reset()` the first sweep mixes nothing; `*accepted` 12 = the 12 mixed sweeps
  counted over three attempts; `init(4)` refused with the contract's message.
- `test_scene_config`: the round trip with relax 1.3, anderson 3; the six refusals; `nfm_pass` an unknown key. `test_aero_run_options`:
  OK (the defaults, the banner both ways, the keys over each profile, relax 2.5 refused, the resolved block and its re-parse).

## The checks (Step 7)

The worktree's Release build (CMAKE_CUDA_ARCHITECTURES 89), `aero_run.exe` f6b49ea5… (21:02) for the first round; the committed build
799595a (21:14, `aero_run.exe` 064a1a85a81b7cb5dd590a44a3c0148ef618a9620c4945cad07bf277d81f9a20, frozen as the main checkout's
`build/win-release-double/Release/aero_run_p2t2.exe`, the same bytes) for the second (`output/s7/p2/t2/checks/`):

- `ctest -j 1` whole under `HOLD.p2t2` (21:05:46–21:10:27): **82 of 82 passed** (81 + `test_couple_anderson`; `test_air_open_sides`
  skipped as always), 281.1 s; on 799595a `ctest -R "test_couple|test_aero|test_scene"` 15 of 15 (21:15).
- `pytest tool/plane`: 575 passed, 32 skipped, the six ruled asset tests failed (as ruled).
- `aero_s7.py uncoupled --tag p2/t2`: `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`.
- The coupled V4 σ_s 55 k8, 3 frames, on the frozen runner (untimed, `binary_sha256` 064a1a85… in each `run.json`):
  `p2/t2/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy` **IDENTICAL** (4 of 4 bgeo, stats.csv 0 cells, sheet.csv identical, the
  ledger's 309 rows' non-clock columns none differing); `p2/t2/v4_55_k8_s7_relax1` (`--set acceleration.relax=1`) against Task 1's
  `p2/t1/v4_55_k8_s7` **IDENTICAL** (30 rows; P2-RC1's α = 1 path); `p2/t2/v4_55_k8_s7_p1keys` (relax 1, anderson 0, sweep_start cold)
  against `p1/final/v4_55_k8_s7` **IDENTICAL** (phase 1's bits at the phase-1 value of every phase-2 key). The same three on the first
  round's binary (21:10–21:12) identical too.

## The matrix and the decision (Steps 9-11; measurements section 3.1.1)

The queue `output/s7/scripts/p2/t2_matrix.sh` (log beside it) ran untimed with `CS_SWEEP_LOG=1` on the frozen
`aero_run_p2t2.exe` (064a1a85..., 799595a). It ran 2026-10-26 21:39-22:12, was paused by the controller while the owner used the
machine, and ran again 2026-10-27 02:20-03:28. The cell interrupted at the pause, `e4_a1.5_m3`, was re-run; its partial run is kept
as `_old1`, outside the decision. All 34 runs exited 0. `aero_s7.py matrix --tag p2/t2/matrix` exited 0 with
`adopted: relax 1, anderson 3` (`output/s7/p2/t2/matrix/matrix.txt`, `matrix.json`; the per-run readings in `t2_analyse.txt`).

| (alpha, m) | K on E4 | E4 capped | V4 capped 10/55/300 | V4 sweeps 10/55/300 | q median / p90 (E4) | admissible |
| --- | ---: | ---: | --- | --- | --- | --- |
| (1.0, 0) | 4.7163 (4.7160, 4.7167) | 0 | 2/0/3 | 1.5864/1.2146/1.0427 | 0.232/0.350 | yes |
| **(1.0, 3)** | **4.0615** | 0 | 0/0/0 | 1.4534/1.1806/1.0282 | 0.134/0.170 | **adopted** |
| (1.3, 0) | 5.9019 | 0 | 0/0/0 | 1.6990/1.2563/1.0388 | 0.257/0.291 | no (v) at 10, 55 |
| (1.3, 3) | 4.2519 | 0 | 0/0/0 | 1.4825/1.1796/1.0282 | 0.149/0.253 | yes |
| (1.5, 0) | 7.9635 | 1309 | 93/26/1 | 1.9922/1.3981/1.0427 | 0.447/0.489 | no (ii), (i), (v) |
| (1.5, 3) | 4.7346 | 0 | 0/0/0 | 1.5427/1.1825/1.0282 | 0.150/0.425 | yes |
| (1.7, 0) | 8.0000 | 1558 | 120/60/4 | 2.1796/1.4155/1.0485 | 0.635/0.684 | no (ii), (i), (v) |
| (1.7, 3) | 4.8942 | 0 | 0/0/0 | 1.6078/1.1932/1.0291 | 0.147/0.611 | no (v) at 10 |

- **The reference pair:** delta_K = |4.71603 - 4.71667| = 0.00064, floored at 0.005, so a tie is within 0.015.
- **The decision:** the least admissible K is (1.0, 3)'s 4.0615. The next admissible cell, (1.3, 3) at 4.2519, is 0.190 above it, so
  there is no tie and no repeat. The incumbent (1.5, 0) is inadmissible (E4 capped 1309 > 0). R12's fallback gives alpha 1.0, the
  measured best, and Anderson m = 3.
- **The clauses for (1.0, 3):** (i) V4 capped 0/0/0 <= 2/0/3; (ii) E4 capped 0 <= 0; (iii) no momentum violation in any run;
  (iv) `test_couple_oracles` (c) passes at every cell; (v) V4 sweeps 1.4534 <= 1.6014, 1.1806 <= 1.2296, 1.0282 <= 1.0577 (each the
  smaller of (1.0, 0)'s + 0.015 and S3M's + 0.02).
- **The control cell** (1.5, 0) with sweep_start cold: K 7.96474 against 7.96346 warm, +0.0013, within 3 delta_K. The warm sweeps
  leave the contraction alone.
- **V4's (1.0, 0) beside S3M's:** 1.5864/1.2146/1.0427 against 1.586/1.215/1.043, capped 2/0/3 against 2/0/3. The legacy step
  reproduces S3's runs.
- **The oscillation risk, measured:**
  - At alpha 1 the median per-sweep contraction on E4 is 0.232, not the rigid mode's 0.5 that section 7.4's [E] assumed.
  - alpha > 1 brings out stiff modes with gamma about 0.96-0.97: q median 0.257 / 0.447 / 0.635 at alpha 1.3 / 1.5 / 1.7, each
    |1 - alpha gamma| of such a mode. At 1.5 and 1.7 that leaves more than k_max 8 sweeps to the stop tolerance, hence the capped
    steps.
  - No sweep's q reached 1 on E4; on V4 at most 0.5 % of the sweeps did, at alpha 1.7.
  - The scalar model's stiff case shows the same mechanism (`test_couple_scalar` (e): rho -0.238 at 1.5, -0.403 at 1.7, the sign
    alternating).
- **Anderson m = 3** mixes after 0.51 of E4's regular sweeps at alpha 1, with q median 0.13-0.15 at every alpha. On V4 it removes
  every capped step.
- **Section 7.4's expectation not met:** the spec expected K 4.16 -> 2.0-2.6 at alpha 1.5; the measurement went the other way. The
  item's own reading on the matrix's E4 run is K 4.0615 against 0.75 x 4.7192 = 3.539: above it.
- **The second commit 357eaba:** the s7 defaults relax 1.0 and anderson 3 (legacy 1.0, 0), `test_aero_run_options` (e) and (f) to
  them. On that build, under `HOLD.p2t2` 03:29:23-03:30:23: `ctest -R "test_couple|test_aero|test_scene"` 15 of 15, and
  `test_couple_oracles` (c)'s s7 cell (1.0, 3) converged in 11 sweeps. The frozen runner is `aero_run_p2t2b.exe`,
  1824bdd3520f311ae9c7c1210f9baf622ec23df6978b1c7f94db4e2c4a69cb4c.
- **The next task's s7 V4 reference** `p2/t2/v4_55_k8_s7` (untimed, 03:31): against `p2/t1/v4_55_k8_s7` not identical by design
  (Anderson mixes; 3 of 4 bgeo frames differ, stats.csv 120 cells, the sweeps column the same). The legacy V4 on this runner,
  `p2/t2/v4_55_k8_legacy_decision`, is IDENTICAL to `p2/ref`.


## The windows (Step 12; measurements section 3.2)

The three 40-frame windows ran timed on the decision's frozen runner `aero_run_p2t2b.exe` (1824bdd3..., 357eaba). The queue was
`output/s7/scripts/p2/t2_windows.sh`; its first pass's log is `t2_windows_run1.log`, its second pass's `t2_windows.log`. Each scene
also had its 2-frame counting run (untimed). Then `items --task 2 ... --before p2/t1/<w>_40f`:

| scene | times row | counts row |
| --- | --- | --- |
| E4 (idle, 04:57; † the fast-mode note) | 2, idle, 225.2, 94.9, 50.1, 58.4, 20.4, 1.3, 228, 2057, 20, 0.09, 1.07x | 2, idle, 4.059, 0, 5.059, 3.47, 194.4, 23.19, 30.32, 1.000, 2.06, 1e-06, 0.00, 0.00, 0.861x K, 1.034x Newton, 1.000x Poisson |
| glide window (idle, 05:11; †) | 2, idle, 180.5, 69.4, 44.6, 47.0, 18.3, 1.2, 198, 1754, 15, 1.68, 1.02x | 2, idle, 3.154, 0, 4.154, 3.40, 168.8, 23.56, 27.93, 1.000, 1.21, 1e-06, 0.00, 0.00, 0.934x K, 1.025x Newton, 0.999x Poisson |
| teaser (idle, 04:40) | 2, idle, 214.4, 139.3, 35.8, 28.0, 10.2, 1.2, 184, 1504, 13, 0.33, 1.06x | 2, idle, 3.326, 0, 4.326, 3.91, 317.5, 18.86, 22.93, 1.000, 1.36, 1e-06, 0.00, 0.00, 0.873x K, 1.035x Newton, 1.001x Poisson |

**The sweeps before -> after** (`output/s7/p2/{t1,t2}/<w>_40f/ledger.csv`, sums over the window): E4 4.7115 -> **4.0590**, the glide
window 3.3769 -> 3.1545, the teaser 3.8112 -> 3.3262. No step was capped. Anderson's iterate was taken after 0.507 / 0.385 / 0.409 of
the regular sweeps.

**The step:** 240.44 -> 225.18, 184.95 -> 180.51 and 227.65 -> 214.42 ms (1.07x, 1.02x, 1.06x). The Robin solves (ms a step) fell
-11.4 / -5.1 / -10.1 % and the shell -7.8 / -2.8 / -6.8 %. Newton steps a shell solve rose 3.3588 -> 3.4730 on E4 (+3.4 %).

**The gate's two readings (P2-RC11):**
- E4's window, the deciding one: mean sweeps 4.0590 against <= 3.539 (0.75 x 4.7192): **missed** (0.860x).
- Beside it: the glide window 3.1545 (0.932x Task 0's 3.3840). The glide whole's <= 3.318 is Task 12's reading.
- Neither holds the merge (section 4.6 (3)).

**The canary episode (the controller's ruling of 2026-10-27 04:15; measurements section 1.9's amendment).** The first pass
(03:32-04:45) judged E4 and the glide window shared three times each on the canary after alone. Each time the launch read 5.4-5.9 µs
against the idle 8.1, -28 to -33 %, while the canary before was in band (medians 8.3-8.5) and the PCG and air step were in band before
and after. The teaser was idle at its first attempt. The attempts' own times agree within 0.4 % (E4 225.09 / 224.66 / 225.55, the glide
181.04 / 180.62 / 180.60 ms a step). The components Task 2 does not touch reproduce Task 1's windows within 0.7 % (E4's air 50.20 /
49.95 / 50.13 against 49.87). The glide and teaser attempts under the old rule ran to the end as the ruling asked: they show the same
mode on every window.

After the ruling the tool's after-canary band on the launch was made one-sided (719053a; its pytest fails on the old tool and passes
on the new). The queue was relaunched at 04:47. The before-gate refused E4 twice (5.6, 5.5 µs at 04:49, 04:53: the fast mode after the
teaser's run) and the glide once (5.5 at 05:07), each passing on a later try. E4 and the glide window were then idle with the verdict
note "the launch after 5.5 µs [5.9 µs] against the idle 8.1, -32 % [-27 %]: the fast mode after a run, passed by the ruling of
2026-10-27". The refused attempts stay as `e4_40f_shared1..3` and `glide3_40f_shared1..3`, not re-judged.


## Rulings

- Ruling: `AndersonState` carries the last solve's sums (`gram[9]`: the Gram's six entries and dGᵀg's three) beyond the plan's
  contract — why: test (b) compares "each sweep's Gram and dGᵀg" with the host's sums, and the device's sums exist nowhere else; thread
  0 writes nine doubles a mixing sweep — cost if wrong: 72 bytes of state.
- Ruling: `aa_solve_small`'s operations are rounded once each on the host and on the device alike (`aa_mul`, `aa_sub`, `aa_div`:
  `__d*_rn` on the device, plain operators on the host), so the host's and the device's solves of one system agree bit for bit, where
  the plan allowed 1e-10 — why: no contraction on the device, and a test that can say "the same" — cost if wrong: none (the device
  keeps its run-to-run determinism either way).
- Ruling: `AndersonDevice` exposes its history read-only for the tests (`d_f_prev`, `d_g_prev`, `d_dF`, `d_dG`, `m()`) and `step`
  refuses a call before `ensure` (std::logic_error) — why: test (b)'s "the history, downloaded from a test copy" — cost if wrong: none.
- Ruling: the host's reference sums in test (b) are compensated (Neumaier) double sums, not `long double` — why: MSVC's `long double` is
  a double; the compensated sum's error is about one rounding of the result — cost if wrong: none (the tolerance 1e-12 holds by four
  orders: 1.6e-16 measured).
- Ruling: the drop rule's test (c) switches T to D = 1.5 I at the fourth sweep only and back at the fifth — why: with D = 1.5 I kept,
  g grows by 1.5 every sweep and the fifth sweep drops again (no history to observe) — cost if wrong: none.
- Ruling: in the reference algebra `sweep_stats` gets sweep 0's row under the device algebra's condition (no regular sweep follows, or
  `set_record_sweeps`) — why: the same rows both ways — cost if wrong: none (test-only path).
- Ruling: the AeroSimulator constructor checks relax ∈ (0, 2) and anderson ∈ 0–3 too (a settings built in code, as the tests' are,
  bypasses `resolve_acceleration`'s check) — cost if wrong: none.
- Ruling: the frozen runner is named `aero_run_p2t2.exe` (the plan's `aero_run_t2.exe`), as Task 1's `aero_run_p2t1.exe` — why: the
  phase-1 names `aero_run_t<N>` are taken by phase 1's tasks' runners — cost if wrong: a name.
- Ruling: the matrix queue (`output/s7/scripts/p2/t2_matrix.sh`) runs the worktree's `aero_s7.py` (its `matrix` and `binary_sha256`)
  from the worktree's root, and waits for the post-merge queue's DONE line before its first run (the brief's rule) — cost if wrong: none.
- Ruling: the matrix tool is committed with the code (799595a), not with the decision — why: the decision is then reproducible from a
  committed tool on the committed runner — cost if wrong: one commit's scope.
- Ruling: the windows' "before" is Task 1's `p2/t1/` (the plan's chain), and the gate reads E4's window (P2-RC11) - as the plan
  rules; recorded because K's fall (0.861x) comes from Anderson alone, not from relax.
- Ruling: R12's fallback read literally - the incumbent (1.5, 0) inadmissible, the adopted cell (1.0, 3) the least admissible K, so
  the s7 relax default is 1.0 and anderson 3 (the plan's "If the adopted cell is (1.0, 0)" case generalised to alpha 1.0 with m 3).
  Why: P2-RC9's arithmetic decides both keys together. Cost if wrong: none (the measurement leaves no admissible alpha > 1 with
  fewer sweeps; (1.3, 3) is 0.19 above).
- Ruling: the second commit holds only the defaults and their test (357eaba); the measurements document and this report come in the
  commit after the windows, as Task 1 split code and measurements; the one-sided band is its own commit (719053a) as the controller
  asked. Cost if wrong: commit granularity.
- Ruling: the measurements commit carries section 1.9's amendment staged alone in 719053a (the working copy's other sections came in
  the next commit). Cost if wrong: none.


## Holds and runs

- `HOLD.p2t2`: 21:01:15-21:01:48 (failing-first), 21:02:57-21:03:33 (the new tests), 21:05:15-21:11:55 (ctest whole, the 485
  files, the V4 checks), 21:14:30-21:16:50 (the committed build's checks), 21:17:38-21:18:09 (the mutation), 21:18:43-21:19:14 (after
  the revert), 2026-10-27 03:29:23-03:30:23 (the decision's tests), 05:18:53-05:19:27 (test_couple_sweeps's (q) lines).
- Untimed runs:
  - the matrix 2026-10-26 21:39-22:12 and 2026-10-27 02:20-03:28 (paused by the controller in between);
  - the decision's V4 runs 03:30-03:32;
  - the counting runs 04:10, 04:38, 04:45.
- Timed windows (the marker raised by `aero_s7.py run` itself):
  - first pass 03:32-04:45 (E4 and the glide window shared three times each on the canary after; the teaser idle);
  - second pass 04:47-05:18 (E4 and the glide window idle under the one-sided band).
- No build ran while the marker stood: my last build was 03:23-03:25.
- The owner's use of the machine paused the stream 22:12-02:20; the controller stopped my matrix queue then. It was relaunched by the
  controller.
- The concerns:
  - the item gate missed (mean sweeps 4.0590 against <= 3.539);
  - section 7.4's over-relaxation measured worse at every alpha > 1;
  - Newton steps a solve +3.4 % under Anderson.

