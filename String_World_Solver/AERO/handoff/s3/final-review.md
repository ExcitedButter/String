# S3 final whole-branch review — s3-shell at 15cb498 (cb7c8a6..15cb498, 29 first-parent commits)

Reviewer: fable, 2026-10-07. Read-only on the repository (this file apart); nothing built, nothing run on the GPU. Read: the brief, the
package (the commit list, the stat and the diff over S3's paths), the ledger, S3 spec v0.2 as amended, CM §5, §6, §7.6–§7.7, §9, §10,
§14, the plan, measurements §1–§6, the README, `src/air/air_facade.h` and `air_types.h`, all of `src/couple/`, the shell-side code
(`stepper.h/.cu`, `wall_term.cu/.cuh`, `wall_spmv_view.cuh`, `scene.h/.cpp`, `scene_desc.h/.cpp`'s diff, `bending.cu`'s diff), the runner
and `cs_run`, the tests' case lists and key assertions, the Task 9/10 re-reviews, the suite log `output/s3/final/ctest_s3_8fc910e.txt`.
Recomputed from the kept CSVs with python (no tool imported): V7's four runs, V6(c)'s clock and sheet record, V6(a)'s `stats.csv`.

**Verdict: ready to tag `s3-done` after ONE fix dispatch** (§5). Findings: 0 Critical, 1 Important, 9 Minor; 13 fix-now items, all small,
all in that one dispatch (one `src/couple` fix of two guards, one one-line `src/couple` fix (F3), one runner warning, one new doc section,
the rest text and tool nits).

---

## 1. Cross-cutting findings

### 1.1 The driver's step as ONE sequence against CM §5.1–§5.8 and S3 §4.2 — verified

`src/couple/aero_simulator.cu`, `AeroSimulator::Impl::step` (:327-396), `step_size` (:422-449), `take_snapshot` (:399-420), `run_step`
(:458-725). Every line of CM §5.8's pseudo-code and S3 §4.2's nine steps has its counterpart, in order, with the as-built rulings:

| CM §5.8 / S3 §4.2 | as built | where |
| --- | --- | --- |
| step 1: h = min(h0, h_cfl, Δx_b/(c_s max_𝓘prev\|vⁿ\|)), capped by the frame | `min(cfg.h0, h_cfl)`; the sheet bound from the second step on (dx_band_prev > 0) over the previous step's interface set (all free vertices without one); the frame cap with the Driver's halving rule and the 1e-6 landing (Task 6's ruling); h must be > 0 and finite | :426-447 |
| the snapshot (S3 §4.6) | `always`, `when_needed` (c_s h v_max > Δx_b,prev/2; 0 before the first step so any motion fires), `never`; none before the ring is full (`step_index < ring_steps`, ring = `scene.flowmap_stride` + 1, default 6); a refusal caught and logged once | :174-181, :399-420 |
| step 2: x = xⁿ, v = vⁿ on free, (x*(tⁿ+h) − xⁿ)/h on known = prescribed ∪ held_mask_at(tⁿ+h) (P6) | `evaluate_targets_at(t_end)`, `held_mask_at(t_end)`, `k_sheet_state` | :483-495, :38-51 |
| step 3: begin_step, walls, the probe when due | `begin_step(t_n, h, state)`, `walls()`, `flowmap_phase()`; probe at the first step, every `probe_stride`, after a release; a due probe without walls stays pending | :499-534 |
| step 4: N, Nᵀ, 𝒦_t by CSR gathers; β by the rule; m_f = σ_s A_f max(\|τ\|, τ_min); the m_f fallback without an estimate (Task 5's ruling) | `WallOps::build` (count, scan, fill, sort rows: `wall_ops.cu:317-363`), `wall_sheet_mass`, `carry.fold/spread` (has-value flags), `wall_beta`, `assemble_K` | :517-552; `beta.cu:33-98` |
| step 5: J⁰ = (h/h_prev) warm_start_J (S3 §8's amendment of CM §5.6) | `x *= h / hp`, hp the last committed step's h (the first attempt's at step 0: a redo halves it, J⁰ = 0 there with the real air) | :554-561, :336-338 |
| step 6: sweep 0 under NᵀJ⁰, no wall term; σ̃⁰ = Nv⁰ − J⁰/β; Robin → (J¹, ν¹) | `set_impulse(NᵀJ⁰)`, `wall.enable(false)`, `solve`, `set_impulse(nullptr)`, `sweep_velocity` ((x_solved − xⁿ)/h, the scripted v on known), `robin`; r_p = max\|Nv⁰ − ν¹\| for k_max 0 (S3 §4.3) | :563-595 |
| step 7: k = 1..k_max: ν̂ = ν + J/β; set_walls once, set_targets(𝓰_t), enable(true); vᵏ; σ̃ = Nvᵏ − Jᵏ/β; Robin → (Jᵏ⁺¹, νᵏ⁺¹); r_p = max\|Nvᵏ − νᵏ⁺¹\|, r_d = max\|νᵏ⁺¹ − νᵏ\|; Δv = max(max_𝓘\|vᵏ − vⁿ\|, h\|g\|); stop when both ≤ ε_a + ε_r Δv and k ≥ min_sweeps | exactly so; `J_in`/`nu_in` keep Jᴷ, νᴷ (what the last solve was driven by) | :597-625 |
| step 8: the wall check max_𝓘\|xᴷ − xⁿ\|_∞ ≤ Δx_b; on failure with a snapshot: discard both, h/2, from step 2 (no new snapshot, step 1 not re-run), ≤ n_redo; else commit and flag | `move` from the last `sweep_velocity`'s `scratch_b`; `return nullopt` when `may_redo` (= snap && redo < n_redo); the caller `stepper->discard(); air->discard(); put_back(); h *= 0.5; set_step(h)`; `put_back` restores the probe schedule and the whole `AddedMassCarry` (values + flags) | :627-633, :355-370, :341-352 |
| step 9: vⁿ⁺¹ = vᴷ read **before** the shell commits; w_c = τ Nvⁿ⁺¹; shell commit; air.commit(w_c) → J_c, leak; dt_cfl checked | `Nv` is the last solve's; `stepper->commit()` then `air->commit(w_c, J_c)`; `check_dt_cfl` (> 0 or +inf) | :635-649 |
| ledger (CM §10, S3 §4.7): J_felt = Jᴷ − β(Nvᴷ − νᴷ) (J⁰ when K = 0); mom_err = ‖Nᵀ(J_felt − J_c)‖; bound 2 Σ_f (β_f + m̂_a,f)(ε_a + ε_r Δv) with m̂_a only where the wall has an estimate; mom_tan = \|Σ J_c n_f − Σ (J_c/τ_f) e_axis\| with \|τ\| clamped | exactly so; host sums in double | :636-641, :651-706 |

The facade contract (`src/air/air_facade.h:12-19`) is honoured: `snapshot()` only before `begin_step` and only once the ring is full
(the driver waits `ring_steps`, and catches the refusal); `warm_start_J` and `probe` (≤ 1) only inside the step; exactly one
`commit` or `discard`; after a discard the walls are rebuilt by the redo's `begin_step`. The mock pins the same rules
(`mock_air.cu:205-246`) and `test_couple_redo` cases (e)/(f) exercise the ring (`test_couple_redo.cu:343-391`), the real air in its last
case. The exception path (:371-395) discards the shell's open step, clears the impulse, and discards the air only when a snapshot exists
and the shell has not committed — the Task 7 ruling (an exception from the air's commit after the shell's cannot be rolled back; the
runner ends the run) — correct and documented in `aero_simulator.h:34-41`.

The shell side: `Stepper::solve/commit/discard` (`stepper.cu:535-608`): the first solve saves after `estimate_mu` (:716-722), a later
solve restores d̂, the stall count and μ and keeps the set under `resolve_warm` (:654-658, :716), `begin_step(..., take_snapshot = !later)`
(:728), `commit` runs `k_finish` and advances the frame and the clock (:722-754), `discard` restores and relinearizes (:577-608).
`set_impulse` (:790-800) and `k_predict`'s `(h/m) I` on free, not held vertices with m > 0 (:47). The time machinery: `time_based =
scene.time_based()` by default (:215), `step()` follows the flag (:708-712, :853-856), the frame-path guard (:822-826), targets and the
held mask at t + h (:675-678, :694-700), the sphere radii at (t, t + h) on the time path and (frame·h, (frame + 1)·h) on the frame path
(:857-868, equal at integer times — Task 4's parked minor 5 verified by inspection again), `held_mask_at`'s 1e-9 relative tolerance
(`scene.cpp:243-250`), `release_frame·dt` and the frame windows converted in `make_region` (`scene.cpp:647-659`). The wall term
(`wall_term.cu`): the energy unscaled by h² in `combine_positional` (`stepper.cu:470-477`), the gradient after contact's (:512), the
fused view (:147), the diagonal blocks (:349), excluded from `estimate_mu` (:686-692), the CSR built count/scan/fill/sort (:132-182).

**The adapter's mirror.** `facade_air.cu:16-41`: `sizeof` equality and structured bindings on every pair (SheetMesh 3, SheetState 3,
Wall 8, WallList 2, Component 6, SolveInfo 3, StepInfo 13, CommitInfo 4), the copies member by member (:43-117), every `air::Air`
method forwarded (:129-176). `git log 2820c3a..HEAD -- src/air/air_facade.h src/air/air_types.h` is empty: nothing in the facade's
headers changed after the first merge (the second merge's S2 Tasks 15 and 17 touched neither), so there is nothing the adapter does not
mirror. `air::ProbeInfo` (`air_types.h:90-95`) is not part of `air::Air`'s API and needs no mirror.

**Determinism.** Every `atomicAdd` under `src/couple` and in `wall_term.cu` is an integer count or fill (`wall_ops.cu:37, 45, 116, 128,
139`; `wall_term.cu:142, 146, 157`); every row sorted after the fill; the per-wall and per-vertex sums are gathers with double
accumulators; the reductions single-block fixed-order (`aero_simulator.cu:109-120`, `wall_term.cu:119-130`); the host sums (J_norm,
mom_tan, bound_mass, the carry) in double.

**C++17/C++20 isolation.** `facade_air.cu:4` is the only `#include "air/..."` under `src/couple` and `app/aero_run`, `app/cs_run`; no
Cirrus header anywhere under `src/couple`; no contact_solver header under `src/air`; `aero_couple` links `air_facade` PRIVATE
(`src/couple/CMakeLists.txt:9`). `test_couple_facade_smoke.cu` includes `air/air_facade.h` for its pass-through case — a C++20 TU including
the Cirrus-free facade, which DS §7 allows and `test_air_facade_cxx20` certifies. No row needed in `src/cirrus/IMPORT.md` (no commit
under `src/cirrus/`). Nothing under `output/`, `build/`, `.superpowers/` is tracked.

### 1.2 Findings

**Critical: none.**

**I1 (Important). The driver takes steps that cannot advance the clock, and the runner's non-finite stop is gated by `--stop-speed`.**
`aero_simulator.cu:435-437` refuses h only when it is not > 0 or not finite; when the air's CFL step collapses below the clock's
resolution the driver goes on taking full coupled steps at a frozen time. V6(c) (`output/s3/v6/c_stack/ledger.csv`): 409 of its 2589
steps have t + h == t in double (the first at step 2180; the smallest h 1.2e-27 s), each a full step of shell solves and Robin solves
at t = 0.0838134 s, through which the air's runaway (1.7e24 m/s) was carried into the sheet (1.46e18 m/s, still finite; `sheet.csv`'s
`finite` 1 throughout) until the Robin solve's NaN ended the run. A parameter-free guard — refuse the step when `t_n + h == t_n` (the step
size is below the clock's resolution: a std::runtime_error naming the step and h, like `check_dt_cfl`) — ends such a run 409 steps
earlier at no cost and cannot fire on a sane step (h0 = 4.9e-5 s against an ulp of 4.4e-16 s at t = 2 s; the frame cap's landing step is
rest > 1e-12 t_stop). Separately, `coupled_run.cu:245-247` `stops_run` returns false for a record that is not finite when `stop_speed`
is 0 (the default), and `test_couple_facade_smoke.cu:694` pins that (`!couple::stops_run(s, 0.0)` for a NaN velocity): a run whose sheet
has gone NaN continues, with every later step's shell solve on NaN positions, until something throws. A non-finite record should stop
the run whatever `--stop-speed` is; the speed threshold stays the scene's choice (the brief's "exploding but finite" state is not
decidable without a scale; `--stop-speed` is that rule, V4 used it at 50 m/s and V5–V7 did not). Fix now (§5, items 1–2).

**M1 (Minor). F3.** `aero_simulator.cu:318` copies each solve's `StepStats` into `shell_sum` (`add_shell_stats`, :149 `max_penetration`);
the debug sweep writes `stats.max_penetration` in `Stepper::commit` (`stepper.cu:739-743`), after the last copy; :642-644 add only the
commit's time. `stats.csv`'s `max_penetration` is 0 at every step of every coupled run (checked: `output/s3/v6/a_landing/stats.csv`, one
value, 0). One line after `stepper->commit()`: `shell_sum.max_penetration = stepper->last_stats().max_penetration;` (note the value is
−1e30 on a step without a candidate pair, `contact_system.cu:1568-1570` — `cs_run`'s stats have the same convention). Fix now.

**M2 (Minor). `k_max` 0 runs without a warning.** The default is 8 (`scene_desc.h:234`); the parser admits 0 with `min_sweeps` 0
(`scene_desc.cpp`, parse_coupling) for V4's ablation, so the blow-up above m_a/m ≈ 0.89 is only documented (README, measurements §2.9),
not enforced. Keep it admitted (the ablation needs it); the runner should say so once at the start of a run (`coupled_run.cu:116`:
one `log().warn` when `coupling.k_max == 0`). Fix now (one line); the limitation recorded.

**M3 (Minor). The spec's as-built gaps** (§3 below, items D1–D4): §4.6 does not say that no snapshot (hence no redo) is possible before
the flow-map ring is full and that a refusal is caught; §4.2 step 1 says the sheet bound at step 0 runs over "all free vertices" where as
built it does not run at step 0 at all (Δx_b unknown) while the snapshot's bound fires for any motion; the frame cap's halving and
landing rule (Task 6's ruling) is absent from §4.2 step 1; §4.7 says the CSV *header* names the inner tolerances, as built they are
columns (`air_phase`, `increment_velocity_tol`, `rel_tol`, `K_min`, `ledger.h:32-33`). Fix now (text).

**M4 (Minor). The measurements doc has no closing "Known limitations" section** (§6, the ledger, is the last heading); the README's S3
paragraph carries the list. The brief's (b) items go there (§2). Fix now.

**M5 (Minor). Task 10's two cosmetic minors stand:** README.md:83-84 ("On the level S2 recommended L_b 5: at S3's defaults ... L_b 5
costs") reads as a fragment; `tool/aero_v7.py:26-29` and `tool/plane/test_aero_v7.py:1-7` do not mention the report's last ("prose")
section, `report.json`'s `prose` key and the stderr notes. Fix now.

**M6 (Minor). Task 9's nits:** N1 (doc:1002-1006: the growth rates are per step and the two runs' steps differ; one clause), N3
(doc:1052: F4's remedies "a d̂ scaled with h, or pairs admitted by proximity" differ from the ledger's ruling "a rest-contact
initialisation or a velocity-limited projection", progress.md:101; name the ruling's, the others as alternatives), N5
(`tool/aero_v6.py:1522`: with `--no-dumps` the V6(b) section prints "the 0 pockets of the dumps by class", which reads as a finding; skip
the block), N6 (doc:814: "0.48 to 0.28 chord" should read 0.49). Fix now. N2 (the 0.14 % PCG-iteration difference of the on/off twins)
dropped: the doc already says the states differ in the last bits and the effect is below the timing noise. N4 dropped: it concerns
`task-9-report.md`, a workspace file.

**M7 (Minor). The README's runner line** (README.md:160) lists `[--frames N] [--output DIR] [--stop-speed V]` and omits `--tets`,
`--quiet` and `--check`, which `app/aero_run/main.cpp:126` prints. Fix now (with M5).

**M8 (Minor). The merge commit 2820c3a** ("Merge branch 'dev' into s3-shell") is the one first-parent commit without the
`Co-Authored-By: Claude Fable 5.1` trailer (the other 28, the merge 09d0174 included, have it). Dropped: amending it rewrites the
branch's history for a trailer on an auto-generated merge message.

**M9 (Minor). The uncoupled baseline was not rerun on the final merged tree.** The 485-file byte-identity (S3-R5) was checked after each
of Tasks 1–4 on s3-shell and after F1 (8b61726) on s4-scene, never once on the tree that holds both (09d0174 onward). It holds by
composition — the two change disjoint files, and `wrap_pi` returns a difference already in (−π, π] untouched, bit for bit
(`bending.cu:44-55`, its uses :84 and :107) — but the claim in the README ("every existing scene bit-identical") rests on two separate checks. Not a fix: a
verification the fix dispatch should run once (`cs_run` on `output/s3/baseline/card_shuffle_20.json` and the four contact scenes,
`cmp` against `output/s3/baseline/`), about 20 minutes, before the tag.

What is **not** a finding, checked: the warm start's rescale after a landing step is bounded (the halving rule keeps h/h_prev ≤ 2);
`sweep_velocity` and `k_finish` use the same 1/h, so vⁿ⁺¹ = vᴷ bit for bit; a step without walls is the shell's own step with the wall term
off and no Robin solve; a redo's first solve re-estimates μ and retakes the friction snapshot (`stepper.cu:716, 728` after `discard`);
`held_prev`, `h_prev`, `h_cfl`, `dx_band_prev`, `step_index` change only once the step commits (:720-723); `resolve_warm` is the
default and the ledger's `shell_solves` = `sweeps` + 1 at every step of V7's four runs (recomputed).

---

## 2. Adjudication

(a) fix now in the ONE dispatch; (b) known limitation, recorded in measurements' new closing section "Known limitations" and the README's
S3 row; (c) drop.

| # | item | ruling | reasoning |
| --- | --- | --- | --- |
| 1 | Task 4 parked minor 5: sphere colliders' radius keyframes on the time branch | (c) drop | `stepper.cu:857-868`: t0/t1 = (time(), time() + h) on the time path, (frame·h, (frame + 1)·h) on the frame path, through the same `sphere_radius`; equal at integer times; no coupled scene has a sphere; no hook for a test short of exposing the radii. |
| 2 | Task 6 minor 4: cs_run's writers copied into `coupled_run.cu` | (c) drop | ~30 duplicated lines; sharing them means editing `src/solver/run.cu` on the uncoupled path for no behaviour change. |
| 3 | Task 7 minor 6: `run_step` ~265 lines | (c) drop | one sequence, commented step by step against S3 §4.2; splitting it adds hand-offs of the per-step state for no gain. |
| 4 | Task 7 minor 7: `take_snapshot` swallows every `logic_error` after the first | (c) drop | the driver calls `snapshot()` only before `begin_step` (`:340`), so the only `logic_error` it can get is the ring refusal, which is logged once and counted (`snapshot_refusals`). |
| 5 | Task 7 minor 8: a test nit | (c) drop | cosmetic. |
| 6 | F1, the bending angle wrap (8b61726, merged at 09d0174) | done — verified | `wrap_pi` in `k_energy` and `k_grad_scalar` (`bending.cu:44-55, :84, :107`); the branch-cut case in `test_bending_device.cu:128-222` (rest +175°, θ −175°, the energy c/2(φ − 175°)² and the gradient through the cut); test 26 passes in the final suite; the baseline identity holds by construction (the difference in (−π, π] is returned untouched) and the s4-scene ledger records 485/485 (its progress.md:59); see M9 for the joint rerun. |
| 7 | F2: a held region displaced ~1.1 edges in one 5 ms shell step collapses a near-flat crease | (b) known limitation; the shell does not refuse | the trigger is a prescribed displacement the scene chose; a refusal threshold (so many edges a step) would be arbitrary and would break S4's shell-only validations, which run such steps at 2.5 ms; the coupled runs at h0 move a held region by ≤ 1e-4 of it. The write-up states the trigger, that the coupled step cannot hit it, the workaround (substeps: 2.5 ms deforms nothing) and the candidate cause (the bending Gauss–Newton Hessian under a large prescribed displacement) as a later task. |
| 8 | F3: `stats.csv`'s `max_penetration` 0 in coupled runs | (a) fix now | one line (M1) and one assertion in `test_couple_facade_smoke` (`shell_stats().max_penetration == stepper().last_stats().max_penetration` after a step with `logging.debug_check_penetration` on). |
| 9 | V4: the staggered scheme blows up above m_a/m ≈ 0.89 — is `k_max` ≥ 1 enforced? | (b) known limitation + (a) one warning line | the default is 8 and the parser admits 0 only with `min_sweeps` 0 (the V4 ablation, which must stay runnable); the runner warns once at the start of a `k_max` 0 run (M2). |
| 10 | The discrete layer jump's first-order coupling error at layer changes | (b) known limitation | S2's "Not covered"; V4 §2.8 measured it (first order until the first layer change, not at 0.1 s); a pocket/layer-aware wall model is CM-level work. |
| 11 | S4 round 1's sealed pockets lock the consensus and leak momentum — the pocket model's limitation; a "capped steps with many pockets" warning? | (b) known limitation; no warning | the statement: a sealed pocket between a body's own closing or shearing layers keeps its volume through the commit's correction, so its walls' normal speeds cannot all follow the sheet's: there is no consensus for β = m_f to reach, the sweeps cap and the impulse can grow until the layers touch (V6(b) §4.3, S4 round 1); S4's `air_triangles` mask is the mitigation. No driver warning: the ledger has `n_pockets` and `capped` at every step and the frame line prints `capped`; a warning would fire at 99.5 % of the steps of such a run. |
| 12 | V6(b): with every panel coupled the step stalls wherever a pocket is sealed | (b) known limitation (already ruled; in the README) | the same mechanism as 11; recorded in the new section with the numbers (99.85 % of the pocket steps capped from 0.1 s; the 1918 N runaway ending in the layers' collision without penetration). |
| 13 | V6(c) FAILED and unmeasured: the d̂/h ejection (F4) and the air's runaway behind the intake 6 cm from an open side; the coupled step carried it into the cards — should the driver stop? | (b) known limitation + (a) the two guards of I1 | the stack blown by the jet stays unmeasured (both causes are outside S3: F4 is the shell's contact initialisation, the intake's placement is the scene's and the open side's behaviour S2's); the driver gains the clock guard, the runner stops on a non-finite record unconditionally; `--stop-speed` stays the blow-up rule for a finite runaway and the write-up says V5–V7 ran without it. |
| 14 | F4: a rest contact resolved within one coupled step imparts d̂/h (2 m/s at h0) | (b) known limitation | the ledger's ruling (progress.md:101); the doc's remedy wording aligned to it (M6, N3). |
| 15 | `resolve_warm` true caps 23 steps vs 0 off in the landing (S3-R3's aging) | (b) known limitation | the default stays true: a third fewer PCG iterations through the floor pairs, fewer pairs at a step's end, no penetration in either mode; the 23 capped steps converge in the cold mode, so a landing-critical scene may set `resolve_warm` false. |
| 16 | Task 9's six nits (task-9-re-review.md) | N1, N3, N5, N6 (a); N2, N4 (c) | M6. |
| 17 | Task 10: the sweeps, not the solves, drive the cost; in the teaser's settings 35 % of the pocket-free steps miss the stop test (K_min 2 / rel_tol 1e-4 / the 4× step not separated) | (b) known limitation | a measured fact with its cause unseparated; separating the three settings is three more timed runs, S4's or later; the mitigation list of S3 §6 stands. |
| 18 | The air's level changes the plane's flight within 0.2 s (7.9/6.8/3.1 cm at L_b 4/5/6, rising at L_b 6) | (b) known limitation | state it: the coupled solution is not grid-converged at these levels; S4's L_b 4 is a cost choice and its flight is L_b 4's; a convergence study (V7's twins to 0.5 s with the dumps) is a later item. |
| 19 | The runner's two half steps per 5 ms frame (20,600 / 5,200 steps a second against 20,408 / 5,128) | (c) drop | by design (Task 6's ruling, no sliver steps); stated in spec §6 and measurements §5.1; both rates are quoted everywhere. |
| 20 | No ledger records the divergence in open cells (the Poisson residual ≤ 1e-6 stands in) | (b) known limitation | the facade exposes the solves' relative residuals, not a divergence field; the dumps hold it at their frames; an `AirModel`/facade extension, S2-side. |
| 21 | The snapshot's cost tracks the level | (c) drop | 1.3 / 3.2 / 8.0 ms at L_b 4/5/6 (§5.8), taken at 0 of V7's steps: no constraint. |
| 22 | The spec's status header said nothing is built | (c) drop — done | fixed at 15cb498 (Task 10 M2): "Built on `s3-shell`, 2026-10-07; measured in ...". |
| 23 | The per-solve figures corrected in Task 9's fix round (shell 34.5 ms, Robin 20.3 ms) vs V7's | (c) drop | each section names its statistic: §4.3 a median step's `shell_ms` over the mean solves (34.5), §5.4 Σ `shell_ms` / Σ solves (31.7–32.2 without contact, 71.4 with V6(b)'s pairs); consistent as stated. |
| 24 | Task 10's two cosmetic minors (README:83-84; the tool/test docstrings) | (a) fix now | M5. |
| 25 | The M3 spec gaps; the README's runner line | (a) fix now | M3, M7. |
| 26 | The merge commit's missing trailer | (c) drop | M8. |

---

## 3. Document inconsistencies

Spot-checked "as built" sentences (the brief's five): **§3.4 time** — matches `scene.cpp` and `stepper.cu` in every clause (the names,
the scene-derived mode, `step()` following the flag, the frame-path refusal, the 1e-9 release tolerance, the keyframe windows, the
resolved config). **§4.6 snapshot policy** — matches `take_snapshot` for the three policies and the bound, but see D1. **§4.7 the bound**
— matches `:656-675` (β_f + m̂_a,f where `has_m_a`, β alone otherwise) and `ledger.h:18-20`. **§5 the schema** — every key and check
of `parse_coupling` (`min_sweeps ≤ k_max`, 0 only with `k_max` 0, the enums, the ranges) and of `parse_air` (the two forms, `sheets`
refused); the smoke scene `sheet_in_box.json` carries the defaults verbatim and `increment_velocity_tol` 3e-6, `rel_tol` 1e-8, `K_min` 6.
**§6** — 1/h0 = 20,408 at both levels; the measured table's rows equal `output/s3/v7/*/ledger.csv` (recomputed: 541.2 / 416.7 / 531.0 /
835.7 ms a step; 0.782 / 2.385 / 3.038 / 4.782 h per simulated second at the runs' own 5,200 / 20,600 steps; 451 / 2042 / 2293 / 2721
capped; no redo, no flagged step; mom_err/bound on converged steps ≤ 0.00762 / 0.0053 / 0.00468 / 0.00574).

Inconsistencies (all minor, all text; D1–D4 in the fix dispatch):

- **D1** S3 §4.6 (:433-440) omits two as-built rules: no snapshot, hence no redo, before the facade's flow-map ring is full
  (`scene.flowmap_stride` + 1 steps: a failing wall check there is committed and flagged), and a refusal caught and logged once
  (`aero_simulator.cu:170-181, :407-419`, Task 7's review). One sentence.
- **D2** S3 §4.2 intro and step 1 (:350-358): "step 1 therefore uses the previous step's 𝓘 (all free vertices at step 0)" — as built the
  sheet bound Δx_b/(c_s max|vⁿ|) is not applied at step 0 (Δx_b is unknown before the first `begin_step`); from the second step on it
  runs over the previous interface set (all free vertices after a step without walls). The `when_needed` bound at step 0 fires for any
  motion (Δx_b,prev = 0). One clause each.
- **D3** S3 §4.2 step 1: "capped by the frame boundary" — the as-built rule (Task 6's ruling: land when the rest is ≤ h(1 + 1e-6), else
  halve what is left when 2h ≥ rest) lives in `aero_simulator.h:106-111` and measurements §5.1, not in the spec. One sentence.
- **D4** S3 §4.7 (:458-459): "The CSV header names the inner tolerances in force" — they are columns of every row
  (`increment_velocity_tol`, `rel_tol`, `K_min`, with `air_phase`), `ledger.h:32-33`. One clause.
- **D5** README.md:83-84: the fragment (Task 10 N1); README.md:160: the runner's usage line without `--tets`, `--quiet`, `--check`.
- **D6** measurements §4.4 (:1052): F4's remedies vs the ledger's ruling (Task 9 N3); :1002-1006 the per-step rates (N1); :814 the chord
  figure (N6).
- **D7** The measurements doc's closing section "Known limitations" does not exist (the README's S3 row has the list); the brief's (b)
  rulings and the new ones (§2: 7, 9–15, 17, 18, 20) go there, and the README's row gains the two new items (18: the level-dependent
  flight; 13/I1: `--stop-speed` as the blow-up rule, the clock guard and the non-finite stop).
- The README's S3 paragraph and the measurements' criteria and verdicts are otherwise consistent with the kept CSVs and the tools' output
  (the Task 9 and 10 re-reviews regenerated the reports byte for byte; the V7 rows recomputed here; V6(c)'s "clock stands still" and
  1.46e18 m/s recomputed: the sheet finite, 409 frozen-clock steps); no verdict was re-tuned (V5 "pass (qualitative)", V6(c) "fail",
  V6(b) "does not converge while a pocket is sealed" are stated as found). The ledger's rulings that change the spec are in it (Task 4's
  mode and tolerance, Task 5's m_f fallback and bound, the corrected §6), except D1–D3.

---

## 4. The final logs

`output/s3/final/ctest_s3_8fc910e.txt`: **100 % passed, 62 of 62**, 309.5 s, `ctest -j 1` on the build of this worktree at 8fc910e
(`build_8fc910e.log`, exit 0), `test_air_open_sides` excluded; the couple tests 6/6 (`facade_smoke` 5.6 s, `operators`, `oracles`,
`redo` 4.1 s on the real air for its last case, `scalar`, `sweeps`), `test_scene_time`, `test_bending_device` (F1's branch-cut case),
`test_wall_term`, `test_stepper_solve_commit`, `test_stepper_impulse`, the 20 air tests and the 30 contact_solver tests. 15cb498 touched
README.md, the measurements, the spec, `tool/aero_v7.py` and `tool/plane/test_aero_v7.py` only (`git show --stat`), so the log stands for
HEAD; the tool's 42 pytest cases passed in the Task 10 re-review on 15cb498.

It suffices for the C++ side and for the ruled measurements. Two gaps: (1) the uncoupled baseline's byte-identity was never checked on
the merged tree (M9: by composition it holds; one `cs_run` rerun before the tag closes it); (2) the fix dispatch changes `src/couple`
and a test, so it must rebuild `aero_couple`, `aero_run`, `cs_run` and the couple tests and rerun `ctest -R "test_couple|test_scene_time"
-j 1` (the global constraint's baseline rule does not apply to `src/couple`-only changes). Nothing else needs the GPU: the doc and
tool changes regenerate with `python tool/aero_v6.py report --no-dumps` and `python tool/aero_v7.py report --json` (their outputs must
stay byte-identical to the kept `output/s3/task9/report.md` and `output/s3/v7/report.md`, as the re-reviews established) and
`python -m pytest tool/plane/test_aero_v7.py` and `python -m pyflakes tool/aero_v6.py tool/aero_v7.py`.

---

## 5. Verdict

**Ready to tag `s3-done` after ONE fix dispatch.** No Critical; the one Important is a robustness guard with a reproduced case and a
parameter-free fix; everything else is text, one line of code, or a recorded limitation. The branch implements CM §5's step as one
sequence, honours the facade's contract, keeps the C++17/C++20 isolation and the determinism rules, and its documents say what the kept
runs show.

The fix dispatch (13 items; `src/couple` and tests, docs, tools; no change under `src/` outside `src/couple`; the commit with the trailer):

1. `aero_simulator.cu` `step_size`: refuse a step whose h cannot advance the clock (`t_n + h == t_n` → std::runtime_error naming the
   step, h and t, as `check_dt_cfl` does); a `test_couple_sweeps` case through `MockAirConfig::dt_cfl_by_step` (a commit returning
   1e-30 s makes the next `step()` throw before the snapshot and before `begin_step`; the shell's step not open afterwards). Update
   `aero_simulator.h`'s header comment (step 1).
2. `coupled_run.cu` `stops_run`: `return !s.finite || (stop_speed > 0.0 && s.speed_max > stop_speed);`, the header comment in
   `coupled_run.h:33-37, :57-58` and `aero_run`'s usage text; `test_couple_facade_smoke.cu:689-702` case (h) updated (a non-finite
   record stops at stop speed 0 too).
3. F3: `aero_simulator.cu` after `stepper->commit()`: `shell_sum.max_penetration = stepper->last_stats().max_penetration;`; one assertion
   in `test_couple_facade_smoke` (a step with `logging.debug_check_penetration` true).
4. `coupled_run.cu` (after :116): warn once when `coupling.k_max == 0` ("the staggered scheme: the sweeps cannot converge and the scheme
   blows up above an added-mass ratio of about 0.9; V4's ablation").
5. measurements: the closing section "## 7. Known limitations" (after §6) with §2's (b) items (7, 9–15, 17, 18, 20), one bullet each
   with its section reference, the pocket-model statement of item 11 verbatim, and `--stop-speed` named as the blow-up rule (V5–V7 ran
   without it; the clock guard and the non-finite stop of this dispatch); the README's S3 row gains items 18 and 13.
6. spec D1 (§4.6 the ring rule and the refusal), 7. D2 (§4.2 step 0's bounds), 8. D3 (§4.2 the frame cap's rule), 9. D4 (§4.7 columns, not
   header).
10. README:83-84 reworded (Task 10 N1), README:160 the full usage line (M7).
11. `tool/aero_v7.py:26-29` and `tool/plane/test_aero_v7.py:1-7` docstrings (Task 10 N2).
12. measurements: Task 9's N1 (:1002-1006 one clause: the rates are per step, alike per second), N3 (:1052 the ledger's remedies first),
    N6 (:814 "0.49 to 0.28 chord").
13. `tool/aero_v6.py:1522`: skip the pocket-class block under `--no-dumps` (Task 9 N5); `pyflakes` clean; the report's output with dumps
    unchanged.

Before the tag (the controller, not the dispatch): the baseline rerun of M9 on the final tree; the couple and scene-time tests on the
fixed tree; `git diff --check`; nothing under `output/`, `build/`, `.superpowers/` staged.
