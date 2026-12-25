# Final review, S7 phase 1: shell solver and coupled driver (src/couple, solver, linsys, core, contact, scene)

Range 31eaf9e..3d540df, 50 files, +5,129 -427. Read-only: diffs, file reads, the pending s7-t16b worktree diff. Nothing built, nothing run.
Read in full: stepper.cu/.h, aero_simulator.cu/.h, newton_device.cu/.cuh, pcg_fused.cu (and the pcg.cu/.cuh, reduce, bsr diffs), contact_system.cu/.cuh,
active_set, device_arena.cu/.cuh, device_buffer/device_span/buffer2d, admm_device.cu, wall_ops.cu/.h, beta.cu, sheet_record_device.cu, step_policy.cu/.h,
air_model.cu/.h, facade_air.cu, mock_air.cu, coupled_run.cu/.h, ledger.cu/.h, scene/acceleration.cpp/.h, scene_desc.cpp/.h.

Verdict: no Critical, no confirmed correctness defect in the stream ordering, the graph-capture invariants, the Newton graph's key, the deferred checks or the
merges. Counts: 0 Critical, 1 Important (a fidelity/claim gap whose weight depends on how the legacy profile is used as a reference), 9 Minor.

## Findings

1. **Important (spec-accepted tolerance, so unconfirmed as a defect): `--profile legacy` is not 83a5db6's bytes for the coupled outputs.** Every acceleration
   key restores 83a5db6's algorithm under legacy, but the device ADMM algebra, the device sheet record and the one-readback step run under both profiles:
   `reference` (83a5db6's host algebra) defaults false and `set_reference_algebra` is test-only (aero_simulator.cu, `bool reference = false`; setter at the end of
   the file; no app calls it). Four ledger columns (J_norm, mom_tan, m_a_trace, mom_err_bound) come from `k_ledger_sums` (admm_device.cu, one 256-thread block plus
   a tree) and sheet.csv's x and v from `k_sheet_record` (sheet_record_device.cu:15-45, tree sums); both differ from the host's sequential sums at the n-eps level
   (aero_simulator.h:196 "within 1e-12 relative"; the T17 re-review measured 7e-15). So a legacy-profile coupled run cannot be compared byte for byte with an
   83a5db6 binary's sheet.csv and ledger.csv, only by tolerance. Spec 3.4 row D1-D5 allows it. Fix: nothing in code; say it where the legacy profile is
   described (acceleration.h header, README, final report), so that no gate reads "legacy = 83a5db6" as bitwise for those columns. If a bitwise legacy is wanted,
   `reference` must follow `acc.profile == Legacy` (cost: 83a5db6's synchronisations return under legacy).

2. **Minor, aero_simulator.cu:793 (also test_couple_step_policy.cu:351, app/aero_run/main.cpp:13, spec :715).** The exit-6 message says "rerun with --set
   acceleration.cfl=0.75 (then 0.5) or ... step_policy=legacy". The shipped default is C = 0.5 (acceleration.cpp:41, the fallback the gate adopted), so the advice
   sends the user to a larger, less safe step. Fix: name a smaller C (for example 0.25) in the message and in the four places that repeat it.

3. **Minor, scene/acceleration.h:44 and couple/step_policy.h:35.** `AccelerationSettings::cfl = 1.0` and `StepPolicyInputs::C = 1.0` are stale struct defaults
   against the resolved default 0.5. Unreachable today (every construction goes through `resolve_acceleration`), but a hand-built struct silently gets C = 1.0.
   Fix: 0.5 in both.

4. **Minor, stepper.cu:842 (`apply_newton_record`).** On the device path the PCG "no iterate" error is thrown after the line search has already changed `sb.x_hat`
   and `e_pos_cache`; the host path throws before. The comment calls it moot; it is benign because `AeroSimulator::step`'s catch discards, which restores x_hat
   (aero_simulator.cu:633-662). Fix: none; the comment is accurate.

5. **Minor, aero_simulator.cu:1352 (device algebra, deferred refusals).** `build_error_wall` and `sheet_mass_error_wall` are thrown after `stepper->commit_enqueue()`
   and `air->commit_device()`: the shell's time has advanced, the ledger row is not appended, `h_prev` and `step_index` do not advance. An exception between
   `commit_enqueue` and `commit_finish` (for instance `air->commit_device` throwing) leaves `Stepper::commit_pending_` true and skips that step's wall_bad and
   debug-sweep checks. `step()`'s catch treats it as "shell committed, nothing rolled back" (`shell_committed = time != t_n`, :640) and the runner ends the run, so
   nothing is reused; spec A2 accepts it. Untested for the commit_enqueue-then-air-throws window (test_couple_redo covers the two refusals' messages). Fix: none
   required; if a test ever continues after such a throw, clear `commit_pending_` in `Stepper::discard` or at the next `commit_enqueue`.

6. **Minor, stepper.cu:1016.** `commit_finish` throws `wall->throw_if_bad()` before `stats.energy`, the sweep line and `step_ms_` are written, so after that throw
   `last_stats().energy` is NaN and `step_time_ms()` stale. Same fatal-run reasoning as 5. Fix: write the stats first, then throw.

7. **Minor, contact/contact_system.cu:1670-1671 (and `scratch_r.resize` at :1367-1393).** `fr_h2.resize(3 n_fr)` and `fr_scalar.resize(n_fr)` are exact-size
   `DeviceArray::resize`, not `loose_resize`: every step whose friction count reaches a new maximum cudaMallocs again (two calls, noted by `note_growth`, so the
   gate's "logged growths only" holds, but a slowly rising n_fr produces a growth per step). The s7-t16b change fixes the four temporaries, not these two.
   Fix: `loose_resize` for both.

8. **Minor, linsys/pcg_fused.cu:508.** `static int per_sm_cache[4], sms_cache` is per process, not per device, and not thread-safe; a second device or host thread
   would reuse the first's occupancy. Single device and thread today. Fix: key by device id, or say so in the comment.

9. **Minor, couple/step_policy.cu:19.** `int(std::ceil(x * (1 - 1e-12)))` is undefined for x > 2^31 (h_raw tiny, dx_b near 0 passes the `> 0` checks). Fix: clamp
   or throw above a sane step count.

10. **Minor, stepper.cu `solve()`.** After S1, `last_stats().stage_ms` holds host enqueue times (TimerRegistry) in both profiles unless `logging.timing`
    synchronises; stats.csv's stage columns change meaning for coupled runs. The comment at the line says so; the final report should too.

Dead code and stale text beyond the above: none found (`kGraphAdaptation`, ledger.h:122, is reserved and never set, the air has no adaptation graph in phase 1).
`ContactSystem::debug_min_distance`, `Stepper::debug_sweep_now` and the `debug_*` hooks are test-only by design and tested (test_debug_sweep_async).
Float build (`CS_USE_DOUBLE=OFF`, one preset): `k_sheet_state` now reads the stepper's float target (aero_simulator.cu:62), so the float coupled build is no longer
83a5db6's bits; the double build is (comment accurate for it). Mention only.

## Verified sound (stream ordering, capture, deferred checks)

- Stream ordering: the PCG stream is `cudaStreamDefault` (blocking), every driver and shell launch is on legacy stream 0, the air runs on the per-thread default
  stream (also blocking), so legacy-stream work and the Newton step's stream-`s` work order after the air's writes and before later legacy work. The wait
  `cudaStreamSynchronize(s)` plus the pinned-record read is correct. `#error` guards in pcg.cu:23-28, aero_simulator.cu:28-30 and admm_device.cu:9-11 make a
  per-thread-default build a compile error. Every async device-to-host copy targets `cudaMallocHost` memory (`PinnedStepEnd`, `PinnedOne`, `pinned_step`,
  `pinned_sweep`, `pinned_record`, `h_counts`) and is read only after a `cudaStreamSynchronize(0)` or an event wait (`counts_host`).
- Capture invariants: `DeviceArray::reallocate` throws under `g_stream_capture_depth` (device_buffer.cuh), which `NewtonSequence::record` raises; no ScopedTimer in a
  recorder; every growth is forced into the direct first run by `NewtonCounts::within(sized_)`; `DeviceArena`/`DeviceCache` allocations occur in CCD/linearize/set_walls,
  outside the Newton graph. Generation key (`newton_generation`): outer_serial_, six counts, held_ptr, batched, cg_pipelined, bits of h, allocation epoch. I looked
  for a by-value argument that changes within an outer iteration (mu, d_hat, walls, wall enable, h2, tol, vtol, max_halvings) and found none: mu, d_hat and walls
  change only between `solve_subproblem` calls (serial++), the rest are constants of the run. Update path: `cudaGraphExecUpdate` success keeps the exec, failure
  re-instantiates; a refused capture degrades once to direct runs (`capture_refusals_`).
- Deferred checks: wall term (`wall_bad` in StepEnd), debug-sweep words, nu check (`SweepReadback.robin`), `build_error_wall`, `sheet_mass_error_wall`, with 83a5db6's
  messages; the redo path puts the run state back whether or not `air->discard()` throws (aero_simulator.cu:622-637, 650-660).
- `prepare_targets` key `(t+h or frame, h)` is reset by commit, set_step and set_time_based; discard keeps it correctly (same step re-solved); sphere radii are
  re-blended at every solve, outside the key.
- Events: `GpuEvent` pairs per solve (move-only, noexcept move, vector growth safe), `n_solve_events_` reset at a step's first solve; `StageEvents` reserved for
  k_max + 1 Robin pairs, `clear()` per attempt.
- Destruction order in `Stepper::Impl`: `arena_` (:223) before `contact`/`wall` (:227/:233), so it is destroyed after them; `seq_` (:399) before them.

## Pending change in .worktrees/s7-t16b (contact_system.cu, friction_snapshot)

Four per-step `DeviceArray` temporaries (keep, force, weight, basis) become members grown with `loose_resize`. Judged correct. `k_friction_snapshot` writes
keep, force and weight at every i < n_pairs and basis at 2i and 2i+1 (contact_system.cu:403-460), and `compact_friction` reads only those (active_set.cu:188-203),
so stale contents are never read. Memory held: about 92 B per peak pair. Growth is one cudaMalloc per new high water (x1.5), noted by `note_growth`, outside any
capture (friction_snapshot runs from linearize, not from a Newton recorder). One wart: `loose_resize` copies the dead old contents on growth (a D2D copy at each high
water only). No test pins "no allocation in friction_snapshot after warm-up"; the gate's ledger reading covers it indirectly. Recommend merging as is; the other
per-step growth sources are finding 7.

## Hand-resolved merges (git show --cc, restricted to the six directories)

| merge | hunks in the area | result |
| --- | --- | --- |
| 0f65a1e | none (auto-merged) | nothing to check |
| 0143277 | none | nothing to check |
| e3ee552 | none | nothing to check |
| 47dbf7b | none | nothing to check |
| 3286260 (Task 16 on Task 11) | aero_simulator.cu, air_model.h, facade_air.cu/.h | both intents kept: `add_step_limit(monitors, air->step_limit_counts())` appears once (:781, inside `commit_monitors`, so both algebras count a committed step once); `step_limit_counts` and `commit_device`/`finish_step` virtuals both present in air_model.h and the facade; the `add_step_limit` helper and `StageEvents` both present; no duplicate statement |
| 0c2314e (Task 15 on Tasks 13/14) | acceleration.cpp/.h, scene_desc.cpp/.h | `air_cg_graph`, `newton_on_device` and `cg` present in parse, to_json, resolve, banner, structs and the header table; none dropped or doubled; "six keys" wording replaced by "the block's keys" |
| b68c774 (Tasks 13/14 on Task 7) | aero_simulator.cu init_row, acceleration.*, scene_desc.* | `kGraphAirCg` and `kGraphNewton` both set once in `init_row`; the labelling bit once per algebra; every `air_cg_graph` and `newton_on_device` line present in parse, to_json, resolve, banner |

No lost include, dropped branch, duplicated statement or doubly registered monitor (grep: one `add_step_limit` call, one `set_newton_on_device`, one
`set_cg_pipelined`, one `log_monitors` pair in coupled_run).

## The `acceleration` section: keys, defaults, readers

Parser: scene_desc.cpp `parse_acceleration` (strict: an unknown key is refused by `r.finish()`); defaults: scene/acceleration.cpp `resolve_acceleration`;
`scene_desc_to_json` writes the section as given, `acceleration_to_json` the resolved block into resolved_config.json (bookkeeping keys start with `_`, skipped by
the parser, so the file re-parses).

| key | s7 default | legacy default | where read | legacy = 83a5db6? |
| --- | --- | --- | --- | --- |
| profile | "s7" (aero_run) | "legacy" (cs_run) | acceleration.cpp:27; aero_simulator.cu ctor `air->set_labelling_graph(profile == S7)` (the labelling graph follows the profile, there is no key for it) | yes: the labelling host loop |
| step_policy | cfl | legacy | acceleration.cpp:28; aero_simulator.cu ctor (fixed_h, banner), `init_row`, `step_size` (`fixed_h > 0`), `commit_monitors` | yes: `min(h0, h_cfl, dx_band/(c_s v_max))` kept in step_size |
| overshoot | 1.25 | 1.25 | step_policy.cu `policy_inputs` (cfl policy only) | n/a under legacy |
| cfl | 0.5 | 0.5 | step_policy.cu (cfl policy), `commit_monitors` (`steps_over_C`) | n/a; legacy steps at air.driver.cfl |
| substeps | 1 (parser refuses != 1) | 1 | step_policy.cu `policy_inputs` | n/a |
| air_cg_graph | true | false | aero_simulator.cu ctor `air->set_cg_graph`; `init_row` graphs bit 1 | yes: the air's loop CG |
| newton_on_device | true | false | aero_simulator.cu ctor `stepper->set_newton_on_device`; `Stepper::newton_step`; `init_row` graphs bit 4 | yes: host decisions on the legacy stream |
| cg | "classic" | "classic" | aero_simulator.cu ctor `stepper->set_cg_pipelined`; `PcgOptions::pipelined`; generation key | yes (classic under both; "pipelined" opt-in) |

Each key's default equals the legacy behaviour under Legacy and the s7 behaviour under S7; the two-argument `AeroSimulator` constructor resolves against Legacy (the
tests' MockAir runs keep S3's step). Not keys and not profile-gated (arithmetic-preserving or tolerance items, spec 3.6): S1 events and readback, S4-S9, the device
ADMM algebra, the device sheet record, buffered CSVs, NVTX, A14/A15 (finding 1 for the two with non-bitwise outputs). The R5 selectors (`linear_solver.graph`,
`fused`, `check_interval`, `fused_max_rows`) remain scene keys with 83a5db6's meaning. Stale: the struct default in finding 3.

## Spot-checks of "addressed" claims (final tree)

1. T13 re-review M-6 (`last_ranges_`, `chunk_counts` removed; hooks marked test-only): grep of src/ and test/ finds neither; `last_pt_ranges_`, `sync_counts_`,
   `pass_counts_[2]` are present (contact_system.cu:~1110-1124); the `debug_*` hooks carry "Test-only" in contact_system.cuh. Holds.
2. T13 re-review M-7 (violation line's step = `steps_committed_ - 1`): stepper.cu `commit_finish` computes `step = steps_committed_ - 1`, logs
   `frame {} (step {}): ...` and sets `last_violation_step_ = step`. Holds.
3. T14 review M-6 (a refused capture degrades, does not abort) and M-3 (`CS_PCG_VERIFY` not inert): newton_device.cu `run()` catch sets `capture_refusals_`,
   `enabled=false`, warns once, runs directly; `Pcg::prepare_async` returns false under CS_PCG_VERIFY or CS_PCG_CROSSCHECK (pcg_fused.cu:690-702). Holds.
4. T16 review M-4 (dead code removed): `wall_triangle_bound`, `d_wall_triangle_index` and `DeviceCache::cached_bytes` have no hit in src/couple, src/core or
   test/ (the one `cached_bytes` is the air's own); `robin.solve` is kept with the explanatory comment (step_readback.h:16-19). Holds.
5. T16 review M-2 and M-3 (bound_mass beyond 256 walls; deferred refusals and a throwing discard untested): test_couple_sweeps.cu:79,555 has case (p) calling
   `launch_ledger_sums`; test_couple_redo.cu carries the "crosses triangle"/"has m_f" cases and a throwing discard. Holds. (Also T15 M-3, the keyframes:
   test_stepper_device_newton.cu:96-121 `generate_keyframes`, test/CMakeLists.txt:88 `SKIP_RETURN_CODE 77`. Holds.)

## Code with no direct test (grep of test/)

`apply_overrides` has no unit test but is exercised through `parse_run_args` and `load_scene_desc` in test_aero_run_options.cpp; `AirModel`'s default
`walls_device`/`robin_solve_device` only through MockAir runs; `DeviceCache` (`temp_cache`) and `note_growth` have no unit test (test_air_growth_tally covers the
air's twin); `StageEvents` growth beyond k_max + 1; the pipelined kernel with held rows, wall term and pair-side passes only through stepper cases (e) and (f) of
test_stepper_device_newton (T15 M-4); the commit_enqueue-then-air-throws window (finding 5); `frame_steps` overflow (finding 9).
