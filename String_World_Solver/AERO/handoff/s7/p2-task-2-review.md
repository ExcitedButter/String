# Review of S7 phase 2, Task 2 (the consensus over-relaxed, Anderson acceleration measured) - reviewer rp2t2

Worktree `.worktrees/s7-r-p2t2` at ce63b13 (Release, CMAKE_CUDA_ARCHITECTURES 89). Commits 799595a, 357eaba, 719053a, ce63b13 read whole.

**Spec: ✅**
**Quality: Approved** (no Critical, no Important; five Minor)

## Findings

No Critical. No Important.

**Minor 1 - the Gram's summation order is not pinned by any test.** `test/test_couple_anderson.cu:279` (tolerances 1e-12 / 1e-10) and the
"twice, bit for bit" check pass when `k_aa_solve`'s per-thread loop (`src/couple/anderson_device.cu`, the `for (size_t i = threadIdx.x; ...)`
stride loop) is run in reverse order: I mutated it, the whole of `test_couple_anderson` and `test_couple_oracles` passed (theta error went
from 7.7e-14 to 7.3e-15, so the order did change the bits). The code is deterministic (one block, fixed stride, fixed tree), but a later
change of the order would pass the suite. Fix: add a golden-bits check of one Gram (or pin the tree's order against a host replay of the
same stride and tree).

**Minor 2 - the driver-level Anderson tests do not discriminate the mixing.** With the mixing coefficients forced to 0 (`k_aa_mix` returning
the plain T(z)), `test_couple_oracles` (c) (including its "9 mixed" cells) and `test_couple_sweeps` (q) both still PASS; only
`test_couple_anderson` (b) fails (`line 279`: `gram_worst <= 1e-12 && theta_worst <= 1e-10 && z_worst <= 1e-10 && mixed >= 5`).
`test_couple_sweeps` (q) at anderson 3 mixes once in 22 sweeps. Fix: assert in the oracle cell that the Anderson cell converges in fewer
sweeps than the plain cell at the same relax (11 against 38), and make (q)'s anderson-3 case mix more than once.

**Minor 3 - §3.2's explanation of the Newton rise is asserted, not measured.** `doc/aero-s7-measurements.md` ("Newton steps a later solve
rose 3-4 %: a mixed iterate moves the targets further between sweeps than the plain one") is a reading; no run isolates it (the numbers
are right: E4 3.3588 -> 3.4730, +3.4 %, recomputed). Say "probably" or measure with a warm-start-cold control under Anderson.

**Minor 4 - no bound on |theta|, no feasibility argument beyond the affine one.** `aa_solve_small` accepts any finite theta whose pivots
pass d_i > 1e-12 H_ii (condition up to ~1e6 in dG); the mixed iterate is affine in T outputs (so the momentum identity holds, P2-RC3) but
a large |theta| would amplify the Robin inexactness. Every cell shows 0 momentum violations (recomputed), so this is a residual risk, not a
defect. A cap on |theta| (fall back to the plain step) would close it.

**Minor 5 - spec §9.3's key rows (lines 1550-1551) still read "1.5 until measured" / "0 until measured"**; `doc/aero-s7-measurements.md`'s table
was updated (relax 1.0, anderson 3) but the spec was not. Update the spec at the merge (controller's step), or note it in the report.

Observation (not a finding): the brief's reading "the glide window 3.1545 against <= 3.318" compares unlike things. 3.318 is 0.75 x 4.4243,
the glide *whole*; the window's own baseline is 3.3769 (Task 1) / 3.3840 (Task 0), so the window's ratio is 0.934 / 0.932, i.e. it also
misses 0.75x (the window would need <= 2.538). The report and §3.2 keep the two apart correctly and defer the whole to Task 12.

## Spec compliance (item by item)

- ✅ Keys `acceleration.relax` (0,2 exclusive) and `acceleration.anderson` (0-3): `scene_desc.cpp` parse and refusals, `acceleration.cpp` resolve: s7 1.0 and 3, legacy 1.0 and 0 (357eaba); 799595a carried 1.5 / 0 (diff read). Round trip, banner `, relax 1, anderson 3` seen in the test run.
- ✅ Relaxed datum `k_sigma_relaxed` (`admm_device.cu`): xi = nu + alpha (Nv - nu), sigma = xi - J/beta, each op `__d*_rn`; sweep 0 never relaxed; applied to regular sweeps only (`aero_simulator.cu` ~1393-1396); the stop test's r_p still from `d_Nv` vs nu_next (unchanged `launch_residual_maxima`).
- ✅ alpha == 1 bit for bit: the driver branches `if (acc.relax == 1.0) launch_sigma(...)` - phase 1's kernel itself, not a multiply by 1.0. Verdict files: `checks/v4_55_k8_s7_relax1_compare.txt` IDENTICAL to `p2/t1/v4_55_k8_s7` (30 rows), `checks/v4_55_k8_s7_p1keys_compare.txt` IDENTICAL to `p1/final/v4_55_k8_s7`.
- ✅ Anderson type II on z = (nu, J/beta), m <= 3, drop rule = restart (`cur > prev` clears count/head, plain T taken), `aa.reset()` at every attempt (`:1244`), small solve on one thread, Gram by one block with fixed stride and fixed tree (deterministic regardless of grid). `test_couple_oracles` second simulator: every sweep's J bit for bit for all m = 3 cells (seen: "the second simulator: every sweep's J bit for bit"); `test_couple_anderson` (b): the sequence twice, every z bit for bit. No pair of coupled runs repeats an Anderson cell (E4 has particles); the evidence is the unit/oracle level.
- ✅ Reference algebra refuses both keys (`set_reference_algebra`, `std::logic_error` naming relax and anderson); ledger `relax` and `anderson_accepted` columns; `CS_SWEEP_LOG` gates `sweeps.csv` (`coupled_run.cu`, `getenv`, file opened only when set; the `SweepStat` vector push on the production path is a few doubles a sweep).
- ✅ No `src/cirrus/` change (`git diff --stat -- src/cirrus` empty; no IMPORT.md row). `anderson_device.cuh` includes only `core/device_buffer.cuh`: no TU mixes a contact_solver C++20 and a Cirrus C++17 header.
- ✅ `git diff 0b103e4..ce63b13 --stat -- app/config` empty; nothing under `output/` or `build/` committed; the Co-Authored-By trailer is on all four commits.

## Correctness

- Mixing is z^{k+1} = T(z^k) - sum theta_j dF_j on both parts; `k_aa_stage` forms f = (nu, J/beta), g = f - (nu_in, J_in/beta) with the same beta, which is fixed within the attempt; `k_aa_mix` writes nu = z_nu, J = beta z_J. Consistent with ν and J/β scaling.
- Slot arithmetic checked by hand (stage slot `(head+1)%m` or 0 at count 0; solve commits head/count; column order `(head - c + 1 + j + m) % m`); first mixed iterate feeds sweep 3 (P2-RC3), `anderson_accepted <= sweeps - 2` holds.
- The drop rule compares |g|_inf of consecutive sweeps (atomicMax on the bits of non-negative doubles; a NaN g element is skipped, so NaN is caught downstream): `aa_solve_small` requires finite H_ii > 0, finite pivot and finite theta, else drops columns down to 0 used (mixed 0). A NaN or inf in the history therefore cannot reach the iterate; tests (a) cover zero Gram, NaN diagonal, NaN right side.
- Capped step: mixing is skipped at k == k_max, so the capped fallback and the commit take the last shell-given/output pair (J_in, nu_in) unchanged. Converged step: break precedes the mix. The commit's (J_in, nu_in) are the iterate the last shell solve was given (including a mixed one), as spec §7.4 requires; 0 momentum violations in every matrix cell and 0 in the windows (my recount: mom_err > mom_err_bound in no row of any of the 33 matrix cells).
- Stream ordering: all new launches on the legacy default stream (`#error` guard in the .cu), no synchronisation, `*accepted` incremented by one thread; the Newton graph's capture code untouched (no diff in the capture path).
- Newton steps a shell solve rose 3.4 % (recomputed 3.3588 -> 3.4730 E4; 3.3156 -> 3.3989 glide; 3.7763 -> 3.9081 teaser); recorded in §3.2 with an untested explanation (Minor 3).
- Legacy bit identity: `checks/v4_55_k8_legacy_compare.txt` IDENTICAL to `p2/ref/v4_55_k8_legacy` on `aero_run_p2t2.exe`, `checks/v4_55_k8_legacy_decision_compare.txt` IDENTICAL on `aero_run_p2t2b.exe`; `checks/uncoupled.txt` 485/485 identical.
- Matrix admissibility vs P2-RC9 / §3.5: `matrix_decision` in `tool/aero_s7.py` implements (i) V4 capped <= (1.0,0)'s, (ii) E4 capped <= (1.0,0)'s, (iii) momentum on converged steps, (iv) oracles flag, (v) V4 K <= (1.0,0)'s + max(3 dK, 0.015) and <= S3M + 0.02; dK floored 0.005; tie rule max(3 dK, 0.015); incumbent, then smaller m, then smaller alpha; the control cell and `_old1` fall out by the name regex. Matches the plan text line by line.
- Canary amendment (719053a), `git diff 357eaba..719053a -- tool/aero_v7.py tool/aero_s7.py` read whole: `canary_in_band` is one-sided only for `launch_us` and only `when == "after"` (above idle by > 10 % still shared); PCG and air step symmetric after; all three symmetric before; `rejudge` and `run_one` use it; the verdict note names it. Nothing else of the judgement changed. `run.json` of `e4_40f` and `glide3_40f` carry the note ("5.5 µs ... -32 %" and "5.9 µs ... -27 %: the fast mode after a run, passed by the ruling of 2026-10-27").

## The evidence (recomputed)

- Matrix table recomputed from the 33 cells' `ledger.csv`: every K, capped count, V4 mean sweeps and zero momentum violations equals `matrix.txt` (e.g. E4 (1.0,0) 4.7160/4.7167, (1.0,3) 4.0615, (1.5,0) 7.9635 with 1309 capped, (1.7,0) 8.0000 with 1558; V4 (1.0,3) 1.4534 / 1.1806 / 1.0282, capped 0/0/0; V4 (1.0,0) caps 2/0/3). `aero_s7.py matrix --tag p2/t2/matrix --json <scratch>` re-run: exit 0, output byte-identical to `matrix.txt` (`adopted: relax 1, anderson 3`).
- Adoption under P2-RC9: admissible (1.0,0), (1.0,3), (1.3,3), (1.5,3); least K (1.0,3) 4.0615; next (1.3,3) 4.2519 is 0.190 above the 0.015 tie window: no repeat needed; (1.5,0) inadmissible on 1309 caps, so R12's fallback applies. Sound. Control cell `e4_a1.5_m0_cold` K 7.9647 vs 7.9635 warm (+0.0013, within 3 dK).
- Windows recomputed from ledgers (t1 -> t2): sweeps E4 4.7115 -> 4.0590, glide 3.3769 -> 3.1545, teaser 3.8112 -> 3.3262; ms a step 240.44 -> 225.18, 184.95 -> 180.51, 227.65 -> 214.42; Robin solves a step 5.712 -> 5.059, 4.377 -> 4.154, 4.811 -> 4.326; shell ms 102.97 -> 94.92, 71.38 -> 69.40, 149.39 -> 139.30; mixed share of the regular sweeps 0.507 / 0.385 / 0.409 (derived from the `anderson_accepted` sums). All equal the report and §3.2.
- **The gate's reading:** E4's window 4.0590 against <= 3.539 (0.75 x 4.7192): **missed**, 0.860x (0.8616x of Task 1's own 4.7115). The glide window 3.1545 is 0.932x Task 0's 3.3840 (the whole's 3.318 is not comparable, see the observation): also not at 0.75x. Neither holds the merge.
- Refused attempts (ms a step, ledgers): E4 shared1..3 225.09 / 224.66 / 225.55 against the accepted 225.18; glide shared1..3 181.04 / 180.62 / 180.60 against 180.51; air 50.20 / 49.95 / 50.13 against 50.13 and 44.71 / 44.60 / 44.59 against 44.58 - consistent with §1.9's amendment (a fast host launch, not a sharer).
- Runner hashes in each `run.json`: matrix cells and the first-round checks on 064a1a85 (`aero_run_p2t2.exe`), windows, counting runs, `v4_55_k8_s7` and `v4_55_k8_legacy_decision` on 1824bdd3 (`aero_run_p2t2b.exe`); the `_old1` runs on f6b49ea5 (not evidence). No cell or window on the wrong runner. All 33 matrix `run.json` exit 0.
- `checks/v4_55_k8_s7_vs_t1.txt` is NOT IDENTICAL by design (Anderson mixes), reported as such.

## The rulings (fourteen)

All sound. Notable: the gram[9] in `AndersonState` (72 bytes, needed by test (b)); single-rounding host/device ops in `aa_solve_small` (good: enables bitwise host replay); the compensated host sums (MSVC `long double` is double); R12's fallback read literally to (1.0, 3) (correct under P2-RC9, the arithmetic is shown); frozen-runner naming; the constructor re-checking ranges; reference sweep_stats rows; splitting 357eaba and 719053a out as commits. The only ruling-like weakness is the unmeasured Newton explanation (Minor 3).

## What I ran

- Configured and built (preset win-release-double, `-m:8`): `test_couple_anderson`, `test_couple_oracles`, `test_couple_scalar`, `test_couple_sweeps`, `test_aero_run_options`, `test_scene_config`; cache `CMAKE_CUDA_ARCHITECTURES:STRING=89`.
- `ctest -j 1 -R "test_couple_anderson|test_couple_oracles|test_couple_scalar|test_couple_sweeps|test_aero_run_options|test_scene_config"` under `HOLD.rp2t2` (05:39:50-05:40:12): `100% tests passed, 0 tests failed out of 6` (4.89 s). Lines: (a) rank 2 `theta 0.354745 -0.0914989`; (b) Gram within 1.598e-16, theta 7.661e-14, z 1.323e-14, `|g|_inf 1.785e-02 mixed against 1.952e-01 plain`; (c) sweep 4 `count 0, mixed 0`, sweep 5 `count 1, mixed 1`; (d) `*accepted 12 = 12`; oracles (c) (1.0,0) 38 sweeps KKT 2.532e-10, (1.0,3) 11 sweeps 9 mixed KKT 1.947e-10 (worst of all cells 2.5e-10), (1.7,3) 10 sweeps; scalar (d),(e) `|q - rho|` up to 1.067e-14.
- Mutation 1 (Gram's per-thread loop reversed, `anderson_device.cu`): `test_couple_anderson` OK and `test_couple_oracles` PASS (not detected; Minor 1). Mutation 2 (mix coefficient forced to 0): `test_couple_anderson` fails at `test_couple_anderson.cu, line 279` (`gram_worst <= 1e-12 && theta_worst <= 1e-10 && z_worst <= 1e-10 && mixed >= 5`), `test_couple_oracles` PASS and `test_couple_sweeps` PASS (Minor 2). Under `HOLD.rp2t2` 05:40:3x and 05:41:0x. Both reverted (`cp` of the saved original; `git status` clean).
- Mutation 3 (the launch band applied symmetric after a run, `aero_v7.py`): `test_the_launch_band_after_a_run_is_one_sided` fails at `tool\plane\test_aero_s7.py:1339` (`assert (False)`); reverted with `git checkout`; unmutated, `pytest -k "launch_band or matrix"` 4 passed.
- Python recomputation of the matrix, windows and shared attempts from ledgers; `aero_s7.py matrix` re-run (identical).
- Not done: no timed run, no whole `pytest tool/plane`, no whole ctest, no `cs_run` byte check. No permission prompt refused. Holds only around GPU tests, released right after. No commit, nothing fixed.

C/I/M = 0/0/5
