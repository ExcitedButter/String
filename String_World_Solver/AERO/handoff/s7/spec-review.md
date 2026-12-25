# S7 performance specification v0.2 (3826fa0) — design review

Reviewer: Fable (read-only; no edits to the spec, no builds, no runs). 2026-10-13.
Object: `doc/aero-s7-performance-spec.md` v0.2, 1,566 lines, at HEAD 3826fa0 of `s7-perf`.
Read: the controller's notes; the spec in full; `output/perf_explore_report.md` (R); CM §2.3, §3.1, §5, §6.3, §7.1, §9–§11,
App. A–B; S3 §4.2–§4.7, §6, §7; S2 §4.3, §6; AR (the C++17 rule, Components, the Robin solve and the commit, Snapshot, Known
limitations, lines 618–632 and 1536–1550); IO §1.4–§1.6 and its header; IS §6.6, §12.4; S3M §2.2, §2.8, §4.1, §5.1, §5.4,
§5.10; S4T and S5P at the lines §3.2 draws on; and the code at every `file:line` the spec cites for a design claim (the list in
§E below).

Line numbers below are the spec's.

---

## Verdict

**READY FOR PLANNING AFTER ONE FIX DISPATCH.** The spec's physics and numerics are sound where they are derived (the fixed step's
arithmetic, the over-relaxation rate, the window's momentum identity, the staged pass's exactness condition, the factor path's
criterion), its citations are accurate (26 spot-checked, 26 correct to the line; two descriptions slightly off, M1 and I9), and its
budget adds up. What blocks planning is one test that would reject the step policy for the wrong reason (C1), one contradiction a
phase-2 plan writer cannot resolve alone (I1), a phase-3 cut that builds a no-op (I2), and a test table that does not cover every
item (I5). All are spec edits; none needs a measurement first. The dispatch list is at the end.

Counts: **Critical 1, Important 10, Minor 17** (28 findings).

---

## Findings

### Critical

**C1. §5.8 item 3 and §3.5's row "V4 splitting at the new step" (lines 670–672, 414): the ±25 % gate is not attainable by a correct
solver, and it decides C.** The gate extrapolates S3M §2.8's least-squares line through h = 100, 50, 25 µs by 2.5× to 250 µs and asks
the k1-against-k8 differences at 1, 2.5, 5, 10 ms to lie within ±25 % of it. S3M §2.8's own data say the error is not linear over
that range: its fit "e = a h + b h² through the 50 and 25 µs differences has b h/a = −0.27 to −0.35 at 100 µs", and the neighbour
orders at 5 and 10 ms read 1.14–1.21 (a second-order part of the other sign, ≈ +0.37 a at 100 µs). At 250 µs the second-order part is
70–90 % of the linear one; the quadratic model's prediction departs from the linear extrapolation by ≈ 50 % at 10 ms. So the gate
fails whatever the solver does, and §5.8 item 4 then falls back to C = 0.75 (and, the same way, to 0.5), losing the step's 2.6× —
half of phase 1's gain — for a reason that has nothing to do with the accelerated solver.
*Fix:* make item 3 an order test at the new step, not a magnitude prediction: run `v4_split_sigma_30` k1 against k8 at h = 2.5e-4,
1.25e-4 and 6.25e-5 s (20, 40, 80 steps a frame; all divide 5 ms exactly; `step_policy=h0` with the three `coupling.h0`), and
require the neighbour orders of |Δx_c| and |Δv_c| at 1, 2.5, 5, 10 ms in [0.85, 1.35] (the band §3.5 already uses) with the
6.25e-5 point within ±20 % of S3M's line (inside the measured first-order range); report the magnitude at 2.5e-4 beside the
glide's trajectory tolerances, which are the accuracy gate proper. Carry the same change into §3.5's row and §11.1 R1.

### Important

**I1. "Every PCG solve fused" contradicts the factor path (§3.3 line 374; §4.6 line 534; §10 line 1433 against §7.2 lines
1000–1003 and §9.3 line 1386).** §7.2 runs the factor-preconditioned PCG on the graph path, "not the fused kernel", and §9.3 makes
it the s7 default once its gate passes; §3.3 then fails every phase-2 glide run on its "every PCG solve fused" invariant, which §10
also names as the residency check. *Fix:* the invariant is "every solve on its intended path: fused under block-Jacobi, the graph
path under the factor; `pcg_unfused_solves` counts solves that fell off their intended path (the occupancy check failing, the
factor absent when expected)".

**I2. The multi-rate window is a no-op on every committed config at C = 1.0 and its fallback remedy is cause-blind (§8.1.6 lines
1198–1213; §2.3 line 223; §2.5 line 271; §5.8 item 4 lines 673–677).** The spec's own rule gives N_sub = 1 on both demos and on
every committed coupled config (1.33 and 1.60 against the threshold 2); the window engages only at a fallback C or in an uncommitted
scene. Building it is most of §8.1 (the carried load and its telescoping, the interpolated wall rebuilds, the per-triangle carry,
the window's redo, `test_couple_multirate`, V4's order tests, three CM/S3 amendments) for a demonstrated zero gain on the demos.
And §8.1.6's "where it recovers the coupled side of the fallback" does not follow: §5.8 falls back when the glide's trajectory gate
or the splitting gate fails, i.e. when the coupled step at H = 2.5e-4 s is not accurate enough; at C = 0.5 the window puts H back at
2.5e-4 s and adds a lag error, re-creating the failing step. The window helps only when the fallback was forced by §5.4's stop
(cfl > 1: the air's limit, not the coupling's). *Fix:* (a) re-cut phase 3 into 3a — the device-resident air step (§8.2) and the
NFM rewrite (§8.2.1), the measured gains — and 3b — the window — with 3b planned only if phase 1 adopts C < 1 on a demo because of
a §5.4 stop, and otherwise deferred beyond S7 with the reason recorded; tell the user (their scope ruling named the multi-rate; the
spec's own rule makes it a no-op at C = 1.0 — their call). (b) §5.8 item 4 distinguishes the failure cause: a cfl > 1 stop lowers
the air's h and may keep H (the window's case); a trajectory or splitting failure lowers H (the window does not apply).

**I3. The inexact-ADMM condition is asserted, not derived (§7.3(ii) lines 1038–1051).** "ε_k ≈ tol_k S_σ" takes the Robin solve's
error in ν as the relative tolerance times the datum's scale. The tolerance is relative to ‖b‖ (GMGSolver.cu:542), where b is the
whole divergence, D u* included — at a jet far larger than the walls' part — and the residual reaches ν through
(L + Cβ⁻¹Cᵀ)⁻¹'s conditioning, which the spec does not bound. "The sweeps contract at ϱ + η" therefore rests on an unmeasured proxy;
the calibration (lines 1052–1056) is the real safeguard but measures sweeps and J_c, not the error it reasons from. *Fix:* state the
rule as a hypothesis the calibration tests, and add to the calibration a direct measurement of ε_k / r^{k−1}: on each calibrated
sweep solve the same Robin problem at 1e-6 too and record max_f |ν_inexact − ν_1e-6| over r^{k−1}; adopt the rule only if that ratio
stays ≤ η on E4's first 0.2 s and V4's σ_s 10, 55, 300, else the fixed tolerance that satisfies it. (The algebra that keeps
ν^{k+1} − σ̃^k = β⁻¹J^{k+1} exact under an inexact solve, CM App. A.3, is right and already cited.)

**I4. §3.4's §7.1 tolerance "within 4 h · increment_velocity_tol in |·|∞" (line 393) is not derivable from the Newton stop.** The
stop (stepper.cu:498–503) is an RMS over the free vertices of the *last accepted increment*, not a distance to the minimizer; with
PCG at `rel_tol` 1e-4 the Newton floor is well above 3e-9 m, and two Newton paths ending under the same RMS stop can differ in
|·|∞ by far more than 4 h vtol (the ∞-norm of 2,963 vertices against an RMS alone allows √2963 ≈ 54×). A correct implementation
would fail. *Fix:* derive the tolerance from a measurement, as §3.2 does: the cold solve's own spread δ_cold (the same solve with
`inner_max_iters` + 1, and with the PCG started from a perturbed zero) sets it to max(4 h vtol, 3 δ_cold) in |·|∞, with the warm
solve's final energy within the line search's `energy_tolerance` of the cold one.

**I5. §3.4's table (lines 379–399) does not cover every item (against G5, line 206, and the controller's gate item 3).** Missing:
S4 (the occupancy cache), S7 (the targets once a step), S9 (thrust temporaries on the arena), D6 (the sheet record on the device),
D7 (event timing), §7.5 (the probe at 1e-4 and on a second stream). D6 replaces coupled_run.cu:227–248's host loop (a sequential
sum) by a device sum of another order with no stated tolerance; §7.5's criterion exists only inline (line 1111). *Fix:* add rows —
S4, S7, S9: bitwise in both profiles (S1's row); D6: `sheet.csv`'s centre and velocity within 1e-12 relative of the host record,
`finite` and `speed_max` exact; D7: the event columns' sum within 5 % of `total_ms` on B2; §7.5: m_a within 1e-4 relative,
`mom_err_bound` within 1e-4, and the second-stream probe's m_a bitwise equal to the single-stream probe's.

**I6. The limit the step rule rests on has no monitor (§5.3 lines 603–622, §5.4 lines 624–637).** C = 1.0 is adopted because "the
flow map's stencil is valid to about one cell a step (R §2: derived, untested)", and the monitors watch the CFL number only. The
mechanism is silent in the code: `KernelIntpVelocityAndJacobianMAC2` (FlowMap.cu:186–196) returns zero velocity and a zero
Jacobian when no level resolves a sample and `RK4ForwardPositionAndF` (:430–471) ignores the flag; particles the advection
invalidates (FMParticles.cu:1512–1521 on a level mismatch; `MarkParticlesOutsideFluidRegionAsInvalid` :325) are erased without a
per-reason count (`particles_removed_at_walls` is the only one). At CFL 0.93 the margin to the derived limit is 7 %, and nothing in
the run would say whether it bites. *Fix:* phase 1 adds two air-ledger counters — particles erased a step by reason (level
mismatch, outside the fluid region, walls) and NFM samples that resolved at no level or at a level coarser than the face's —
reported by §5.4 beside `cfl`, and §3.3 requires them at the legacy-step diagnostic run's levels (±20 %).

**I7. The factor path's budget assumes a device triangular solve the spec itself does not promise (§2.5 lines 267–269 against §7.2
lines 993–999).** §2.5's Newton step "3–8 iterations of 0.15–0.3 ms" needs ≤ 0.15 ms a triangular solve; §7.2's (b1) gives
"0.1–1 ms a solve", two solves an iteration, so 0.2–2 ms an iteration and 2–16 ms a Newton step at its upper half — above the
0.67 gate (5–6.6 ms). The factor column (7–14× for phases 1+2, 2.2–5.9 min at phase 3) is thus conditional on (b2) or the low end
of (b1), which §2.5 does not say. The same row's low end (6 ms a step) also omits the CCD (two passes a solve at ≈ 0.8 ms,
≈ 5 ms a step at 3.0–3.6 solves) and the per-solve fixed work (μ, the LBVH refit, `save_step_start`). *Fix:* state the
per-iteration assumption and its source in §2.5; add the CCD and the fixed part to both shell rows (the block-Jacobi row too);
optionally a third shell cell "(b1) at 0.5 ms a solve".

**I8. The snapshot the longer step fires is material to phase 3's budget and could be made cheap (§5.3 lines 617–621; §2.5).** At
the glide's h the `when_needed` snapshot fires whenever the previous step's largest vertex speed exceeds 3.9 m/s (verified against
`take_snapshot`, aero_simulator.cu:419: c_s h v_max > Δx_band/2); the glide's largest is 4.83 m/s, so a sizeable share of the
flight's steps pay ≈ 4.4 ms (the PCIe copy 2.9 ms of it, AR:971–972): 5–13 % of §2.5's phase-3 step, kept "outside §2.5's
table". *Fix:* a snapshot row in §2.5 (count × 4.4 ms, the count from phase 1), and a phase-2/3 item: a device-resident snapshot
(the particles gathered into a persistent device buffer, 38 MB at 562 k particles, no PCIe copy; the host values as now; restore
from the device buffer) — AR's gather alone is 0.18 ms; test: `test_air_snapshot`'s cases.

**I9. S2's "launch configurations are fixed within a step" is false when the contact set changes (§6.2 lines 835–848).** The fused
kernel's grid (pcg_fused.cu:250–256: `work = max(kLanes·n, n_pairs, n_fr, bending.n, wall.n)`) and the pair-side kernels size on
the pair counts, which the CCD and the active-set union change at every outer iteration and, at the landing, within a solve. A
per-step Newton graph would replay stale grids. *Fix:* capture per outer iteration (or `cudaGraphExecUpdate` on the pair counts),
under P4's generation rule; say so.

**I10. No hand-off list from phase 1 to phase 2 (§2.5 lines 239–243 names three unknowns; nothing says what phase 2's plan waits
for).** *Fix:* a §2.7 "what phase 1 settles before phase 2's plan is written": (1) the adopted C and the step counts; (2) the
measured PCG iterations a Newton step, Newton steps a solve and sweeps a step at the s7 step — the factor gate's denominator (§7.2)
and §7.4's baseline K; (3) nsys's Poisson-iteration GPU-busy fraction, which decides whether §7.3(iii)'s cycle variants or the
remaining latency are worth the measurement; (4) the capture results: the WHILE node, the cooperative launch inside a capture,
`cudaGraphExecUpdate` on a graph holding a conditional node (else re-instantiation and its measured cost per generation); (5) the
snapshot count (I8); (6) I6's counters; (7) ncu's table of the NFM pass, P2G and the advection (§8.2.1's design input). Phase 3's
plan waits for phase 2's measured step the same way.

### Minor

**M1. A4 (lines 745–752) and §3.4's A4 row (382).** "The tail ... touches z, p and γ only": the recentring also writes r
(`ReCenterLeafVoxels` on `r_channel`, GMGSolver.cu:610) when a group is flagged, so r after the solve differs from the loop's (the
returned residual and x do not); and the NaN case differs by design (the loop's `residual_norm2 < threshold_norm2` is false on NaN
and it runs to `max_iters`; the graph stops after one iteration). *Fix:* state both exceptions in the row (r is not compared; the
NaN case is §11.2 mode 2's).

**M2. §7.3(i) lines 1028–1037.** "times h/h_prev, at `flowmap_stride` 1 and at the phases above 0 of a stride > 1": at phases > 0
x is the cycle's cumulative gauge, not proportional to h — the rescale is wrong there (harmless at a fixed h, wrong after a redo).
Also say that at stride 1 every step is phase 0 (AR:618) and its x is one step's impulse, which is why the previous commit's x is
the right start there while a stride > 1's phase 0 restarts from 0.

**M3. §3.4 D1–D5 (line 391).** "within 1e-14 relative" for fixed-order device sums against host loops over ≈ 3.4 k walls: two
orders can differ by up to n·ε ≈ 4e-13, and `mom_err` is a difference of nearly equal impulses. *Fix:* 1e-12 relative to `J_norm`.

**M4. §3.4 §7.3 row (line 395).** "J_c and u^{n+1} within the commit's 1e-6 of the reference run's ... E4's first 0.2 s": E4 has
particles (P2G's float atomics, AR:1546), so a 1e-6 comparison is noise after a few steps, and "within 1e-6" names no norm. *Fix:*
the 1e-6 criterion (relative, in the ∞-norm per wall over `J_norm`/n) on the deterministic V4 scene only; on E4 the calibration's
criteria (J_c within 1 % of `J_norm`, sweeps within +0.05).

**M5. §3.2 repeat rule (lines 351–355).** δ_base from B1 against the recorded run is a single difference, not a spread. Say so, and
that 2 δ_base is a stand-in for a 2σ the project cannot afford to measure.

**M6. §3.2 line 353 cites §4.6 for "runs the glide twice"; §4.6 does not say it.** Add it to §4.6 with its cost (two whole glides a
phase end: 0.7–2.3 h at phase 1's budget).

**M7. §3.4 S2 row (line 389).** "bitwise when the device reproduces the host's operation order, else within one ulp (the test says
which)" leaves the criterion to the test writer. The host order is fixed and known (`combine_positional`, stepper.cu:292–299):
require bitwise for the energies and the acceptance, one ulp only for `sqrt(reduce_sum_sq(...)/n)/h`.

**M8. §7.2 lines 974–980.** P includes K_wall, which sweep 0's operator lacks (the wall term is off for sweep 0,
aero_simulator.cu's `wall.enable(false)`) and which every step rebuilds (β, 𝒦_t). Say that the factor matches the regular sweeps,
that sweep 0 sees a mismatch of K_wall ≈ M on the interface rows (a preconditioned spectrum in [½, 1] on those modes: a few more
iterations, never accuracy), or keep two factors from one symbolic analysis.

**M9. §7.2 lines 983–986.** The host thread's upload of L (8–32 MB) on the legacy default stream stalls the step (the stream is
blocking). Specify a non-blocking stream and an event the first consuming Newton step waits on.

**M10. A4 lines 754–756, R22.** `cudaGraphExecUpdate` on a graph that holds a conditional node may not be supported by this
toolkit and driver; the plan's first air task should test the update path as well, with re-instantiation per generation as the
fallback and its cost measured (the spec's ≈ 0.5–1 ms a step [E]).

**M11. P4 and A7 (lines 701–705, 782–789).** The pool's growth moves tiles, so every hash table's pointers, every graph and the
reducer's storage are invalid at once: say that growth is a generation bump plus a full upload (A6's dirty path cannot serve it).

**M12. §4.6 phase 1 (line 534).** "kernel launch calls a step ≤ 3,000 (≈ 16,000 before [E])" against §1.5's "about 12,000 from the
projections alone": give the 16,000's composition (12,000 + ≈ 30 a Newton step × 28.6 + the air's host-orchestrated stages).

**M13. A4 line 746 and R6 line 1473 say conditional nodes need "CUDA ≥ 12.3"; IS §6.6 (al-ipc-implementation-spec.md:698) says
"≥ 12.4".** nvcc 12.6 satisfies both; align the two documents.

**M14. §5.8 items 1–3 and §3.5 depend on `--set`, which `aero_run` does not have (app/aero_run/main.cpp:1: `--frames`, `--output`,
`--tets`, `--quiet`, `--stop-speed`, `--check`).** It appears only in §9.3 (line 1396). Make `--set`, `--profile`, `--canary` and
`--api-counts` an explicit phase-1 item (the step policy's tests cannot run without `--set`).

**M15. §8.1.4 lines 1175–1181.** The telescoping identity Σ(Iⁿ − Aⁿ) = −Aⁿ holds for a constant N_sub; with the rate rescale at a
change of N_sub a residual of one window's rescaled difference remains. State it, so that `test_couple_multirate`'s "to round-off
over 100 windows" (line 1565) is read as a constant-N_sub test.

**M16. §8.2.1 box condition (lines 1279–1282).** "every tile at L over the staged box is a leaf or a non-leaf ... and none at
L + 1 is": a NONLEAF at L has children at L + 1 by construction, so the condition reduces to "all 27 tiles at L exist as leaves
(no ghost, none missing) and no tile at L + 1 overlaps the box"; write it that way. Also say explicitly that a sample whose stencil
leaves the box takes the probing path, so the pass's exactness never depends on the CFL (only its staged share does); the test
then needs no CFL assumption.

**M17. §2.4 (lines 228–235).** A reader of §2.4 alone takes phase 3's "30–60 s" as plausible; §2.5–§2.6 show the spec's own floor
(54–66 s of air work before any coupling) makes it the target's upper end at best. Put one sentence of that in §2.4.

---

## A. Physical and numerical soundness — what was checked and found sound

- **The fixed step (§5).** The rule's arithmetic verified on every §5.2 row (the glide 2.604e-4 → 20 steps → 2.5e-4 s, CFL 0.933 at
  14.57 m/s; `teaser.json` 10 → 5e-4, 0.87; the fallbacks 26/39 and 13/20 with their CFL numbers; E1/E2 15 → 3.333e-4 on the sheet
  bound; V4 8 and 10; v6b 20). The band dilation is 3 cells at the new h as today (`air_solver.cu:357` verified); the wall check's
  0.113 → 0.29 cell; the snapshot trigger 3.9 m/s (verified against `take_snapshot`); the redo's two shortened steps follow from
  the landing rule as coded (`step_size`, aero_simulator.cu:453–462). The gauge's half-cell clamps are stride > 1 only (AR:618,
  :754: nothing traced at phase 0), so the demos at stride 1 are untouched. The energy bound U_s is conservative and the a-priori
  sheet bound at U_s plus the a-posteriori wall check with the snapshot's redo form a sound safety net. Open points: C1 (the gate),
  I2(b) (the fallback's cause), I6 (the limit's monitor), I8 (the snapshot's cost).
- **Over-relaxation (§7.4).** Rederived in CM App. B's model with ξ = αv + (1−α)ν in the datum: after one sweep the state lies on
  J = b(s − ν), and dν'/dν = 1 − αβ(a+b)/((a+β)(b+β)), which at α = 1 is CM §5.3's (ab + β²)/((a+β)(b+β)). The per-mode values
  (½ → ¼ on the rigid mode, 0.889 → 0.833 pinned at b = 8β, 1 − α on a stiff air-free mode) and the bound |ϱ| ≤ max(1 − 1.5γ_min,
  0.5) follow. The dual identity J^{k+1} = Cᵀq^{k+1} survives ξ (A.3's algebra with σ̃ = ξ − J/β). The caveat the spec inherits from
  CM §5.3 — the per-mode argument is for the linearized, exactly solved problem — is covered by the measured fallback (R12). Sound.
- **The factor preconditioner (§7.2).** The criterion in the block-Jacobi norm (one block multiply and one more reduction an
  iteration on the graph path) keeps `rel_tol`'s meaning; a stale SPD factor costs iterations, never accuracy; the held-row
  projection keeps P SPD on the free subspace; the refactor rule and the 8 M cap are sensible; the fill and flop estimates are
  plausible for a 2,963-vertex shell graph. The factorization's latency does not enter the 0.67 gate (it runs off the critical
  path; only the share of Newton steps on a stale or absent factor does — the `factor_age` column should be reported with the gate).
  Open: I7 (the budget's per-iteration assumption), M8, M9.
- **The window (§8.1).** The momentum identity N_0ᵀJ_felt + Iⁿ − Σ N_mᵀJ_c,m = N_0ᵀ(J_felt − J_c,0) + (Iⁿ − Aⁿ) and its
  telescoping to −Aⁿ at constant N_sub are right; the N_sub rule's numbers are right; the split "added mass implicit at H (𝔸 is
  step-independent, CM §2.3), the dynamic impulse of sub-steps 1 … N_sub − 1 lagged a window" is a defensible first-order scheme,
  and the lagged load's stability margin (H c_D ρ |v| A / m ≪ 2) is right in order of magnitude. The problem is not the scheme but
  that it engages nowhere on the committed configs at C = 1.0 and that its fallback role is cause-blind: I2.
- **The staged NFM pass (§8.2.1).** The exactness claim holds: the probe order is finest-first (`KernelIntpVelocityAndJacobianMAC2`,
  FlowMap.cu:186–196, a loop from `fine_level` down), so when all 27 neighbour tiles at L are leaves and none at L + 1 overlaps the
  box every in-box sample resolves at L exactly as the probe would, and identical arithmetic on identical floats is bitwise; samples
  outside the box take the probing path. M16 is wording.
- **A4's bitwise claim.** The loop tests rr before its recentring (GMGSolver.cu:600–609 against :610) as the spec says, so x and the
  count match; M1 names the two exceptions.

## B. Feasibility claims without a measurement — the spec's plan and its adequacy

| claim | the spec's plan to settle it | adequate? |
| --- | --- | --- |
| A conditional WHILE node under WDDM (A4, A10, §10) | the plan's first air task: a minimal WHILE node (count to 100), then A4's test; the fallback a captured block of 4 iterations with a host read between blocks (1e-6 instead of bitwise) | yes; add the `cudaGraphExecUpdate` question (M10) and the per-generation capture cost to the same task |
| the cooperative fused PCG inside a capture (S2) | the plan's first task tests it; else two graphs around the launch | yes; the two-graph fallback keeps most of the gain (the readbacks go either way) |
| the hash tables' dirty upload (A6) | `test_air_adapt_pool`: the device tables byte-equal to the host's after every sync, 20 steps of v6b | yes for correctness; the gain (17–29 ms) is computed from 54.5 MB × 4–7 syncs (verified: `syncHostAndDevice` re-assigns every level's table, HAGrid.h:515–520; 851,968 slots × 64 B) and is measured by phase 1's cost table — fine |
| Eigen's host-thread factorization against the 0.67 gate (§7.2) | the gate measured on E4's first 0.2 s; the symbolic phase prints nnz(L) and flops | adequate for the decision; add the factorization's wall time and the share of Newton steps run on a stale or absent factor (`factor_age`), and M9's stream |
| cuSPARSE `SpSV`'s time (b1) and the supernodal kernel (b2) | the gate; (b2) only if (b1) misses | adequate; I7 asks the budget to say which it assumes |
| the staged pass at 5–8 ms (§8.2.1) | ncu before, the A/B against the reference pass (ratio ≥ 3.8), the reference pass kept as the fallback | yes |
| the probe on a second stream (§7.5) | adopted only if it removes half of the probe's time on a probed step | yes |
| the device decisions reproducing the host's bits (S2) | `__dadd_rn`/`__dmul_rn` in the host's order | sound (MSVC does not contract under /fp:precise; nvcc does unless told) — M7 fixes the test's wording |

## C. The fidelity gate (§3)

- **Derivable as claimed.** §3.2's release tolerances (1.5× the whole air effect; 3× the flex's pitch offset), the early-flight
  10 mm/1.5° (E4's and the second staged run's agreement with 3 mm and 0.3° left), and the landing tolerances scaled by 0.29 from
  the E4–glide3 pair are arithmetic on S4T §6.6's numbers (the ones I could grep — 3.589, (5.485, 2.294), 2.360 s, 1.310 s, 16.0°,
  E4's 1.095 s / 3.137 / 19.8°, the shell-only (2.7891, 0, 0.2420), the keys' 5.007°, 8.9e-8 m — all check). The landing scaling is
  a heuristic from one pair of runs, which the spec says; acceptable with the repeat rule (M5).
- **Testable.** Everything in §3.3 is a ledger or log read. Not testable as written: §3.4's §7.3 row on E4 at 1e-6 (M4); §3.4's
  §7.1 tolerance (I4, a correct solver would fail it); C1 (a correct solver would fail it, and it decides C).
- **Coverage.** §3.4 lacks S4, S7, S9, D6, D7, §7.5 (I5). Everything else has a row and a named test; §3.5's V4/V5/V6 reruns under
  the legacy step are the right way to compare with S3M at the same h (R19).

## D. The budget (§2.5)

Arithmetic verified: every column sums (318.5–433; 64.5–129 / 103.5–203; 33.5–89 / 72.5–163), the minutes per simulated second at
4,000 steps (21.2–28.9; 4.3–8.6 / 6.9–13.5; 2.2–5.9 / 4.8–10.9), the factors (endpoint to endpoint: 2.1–2.8×; 3.4–4.9× /
2.1–3.1×; 1.4–1.9× / 1.2–1.4×; over the baseline 7.0–14× / 4.4–8.7× and 10–27× / 5.5–12.5×), the glide's 5.4–14 / 12–26 min, and
§2.6's floor (13.5–16.5 ms → 54–66 s; 39 ms → 2.6 min). The rows' bases reproduce: phase 1's shell 106.1 × 2.55–2.9 × 0.75–0.85 +
28.8 × 0.4–0.6 = 214–279; the air's 90.8 decomposes exactly into R §1.3C's items; the Robin 119.6 iterations × 0.38–0.58 = 45–69.
Consistent with §1 (347.1 fast-mode baseline) and with §5.2's 4,000 steps everywhere. The defects are assumptions, not sums: I7
(the factor path's per-iteration time and the CCD), I8 (the snapshot outside the table), and the unstated "Newton steps and sweeps
as the baseline's at a 2.55× step" that §2.5 does flag as measured at phase 1's end.

## E. The document

- **Placeholders:** none (grep for TODO/TBD/??/placeholder: empty).
- **Contradictions:** I1 (the fused invariant against the factor path); §3.2 ↔ §4.6 on the two glide runs (M6); §5.8 item 3's
  gate against S3M's own data (C1); "launch configurations fixed within a step" against the pair counts (I9).
- **Ambiguities a plan writer must guess:** the §7.1 tolerance's basis (I4); D6's tolerance (I5); the S2 row's criterion (M7); the
  §7.3 row's norm (M4); whether `--set` is phase 1's (M14); the window's conditionality (I2); the factor's per-iteration assumption
  (I7).
- **Citations spot-checked, 26, all correct to the line:** aero_simulator.cu:419 (the snapshot bound), :437–474 (step_size and
  the landing), :370–385 (the redo), :588–650 and :645–649 (the sweeps and the stop test), :652–658 (the wall check), :676–677
  (dt_cfl); stepper.cu:701–711 (resolve_from_iterate / k_start_at), :785 and :814 (the β decay and the exit), :498–503 (the velocity
  test), :426/:428/:441–470 (E0, the acceptance, the batched trials), :538 and :566 (the per-solve and commit syncs), :830–845;
  pcg_fused.cu:137/:158/:193/:219 (the four barriers), :297–300 (one launch, one readback), :257–262 (the occupancy query);
  pcg.cuh:43–48 and :66–69; pcg.cu:341 and :409–421; GMGSolver.cu:520–656 with :526, :535–540, :542, :545, :600–609, :610 (the
  loop and its test before the recentring), :474–479 and :501–517 (LeafAbsMax and the power-of-two scaling); PoissonGrid.cu:217–228
  (Dot's malloc/free) and :470–481; FluidEuler.h:289–296 (CFL_Time), :400–423 with :412–413 (1e-6, sync_stride 1), the eight
  stage syncs, :714–794 (the pass, LEAF, 4); FlowMap.cu:74–142, :162–196, :430–471, :615–626; FMParticles.cu:1501, :1635–1636,
  :1645, :1790–1791 (exact); FluidEuler.cu:175–191 and :197–225; HAGrid.h:387–431 and :491–561; HAAccessor.h:225–242;
  PoissonTile.h:177–199 (`__hostdev__ childTile`, 33,104 B); components.cu:443 and :509–522; robin.cu:668 (1e-6), :565–616,
  :838–852; air_solver.cu:357, :474–526, :598, :605, :643–696; contact_system.cu:1061, :1083–1121, :1375–1378, :1548–1571;
  wall_ops.cu:292–369 and its D2H/H2D lines; coupled_run.cu:102, :180–182, :195–197, :227–248; ledger.h:38–82 (44 columns);
  aero_v7.py:72–73 and :379–394; IS:706–708; IO:5–7, :75–77, :88–89, :111; AR:626, :1542–1545, :428 (47 µs), :971–972 (4.4 ms,
  13 GB/s), :1546 (P2G's atomics); S3M §2.8's orders and §5.4's 328 iterations; S3 §6:518; S2 §6's cap rule; CM §5.3, App. A.3,
  App. B, §9.1–§9.2, §10, §11. Two descriptions are inexact rather than wrong: A4's "touches z, p and γ only" (M1) and S2's
  "fixed within a step" (I9). One stale cross-document fact: IS's "we build on 13.0" against nvcc 12.6 (not the spec's error).
- **Phase ordering.** Phase 1's instrument comes before any design that depends on it (right); what is missing is the explicit
  hand-off list (I10). With I2's re-cut, phase 3a needs only phase 1's ncu table and phase 2's measured step; phase 3b waits for
  the adopted C.

---

## The one fix dispatch (what it must change, nothing else)

1. **C1:** rewrite §5.8 item 3 and §3.5's "V4 splitting at the new step" row as the three-step order test above; restate R1's gate
   sentence accordingly.
2. **I1:** replace "every PCG solve fused" in §3.3 (374), §4.6 (534) and §10 (1433) with the intended-path invariant and the
   meaning of `pcg_unfused_solves`.
3. **I2:** split phase 3 into 3a (§8.2, §8.2.1) and 3b (§8.1, conditional on a §5.4-caused fallback; else deferred and recorded) in
   §2.3, §2.5's column headings, §4.6's phase-3 gates, §9.3's `substeps` default and R14; add the failure-cause rule to §5.8 item 4;
   add one line for the controller to tell the user.
4. **I3:** reword §7.3(ii)'s condition as a hypothesis and add the ε_k / r^{k−1} measurement and its acceptance to the calibration
   and to §3.4's §7.3 row; R11 the same.
5. **I4:** replace §3.4's §7.1 tolerance with the measured-spread rule.
6. **I5:** add the six missing rows to §3.4.
7. **I6:** add the two counters to A-items of phase 1 (a new A15), to §5.4's monitors, to §3.3's invariants and to §9.4's air
   ledger columns.
8. **I7:** state the factor path's per-iteration assumption in §2.5 and add the CCD and per-solve fixed part to both shell rows.
9. **I8:** a snapshot row in §2.5 and a device-resident snapshot item (phase 2 or 3a) with its test.
10. **I9:** S2's capture granularity per outer iteration.
11. **I10:** add §2.7, the phase-1 → phase-2 hand-off list.
12. **M1–M17** as written (each a sentence or two; M14 adds `--set`/`--profile`/`--canary`/`--api-counts` to phase 1's items).

After this dispatch the spec is ready for `doc/aero-s7-phase1-plan.md`; no measurement is needed before planning phase 1.
