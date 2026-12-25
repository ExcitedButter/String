# Task 0 re-review (fix round 1), 2baa3ad..da60fc7

Scoped re-reviewer; read-only, CPU only. Date 2026-10-15.

## Status of the 13 findings

| # | Status | Where in the diff (88feb36 tool, ac8a62b spec, da60fc7 measurements) |
|---|---|---|
| I-1 | Addressed | `tool/aero_s7.py` `canary_gate` (:1035-1052) and its use in `run_one` (:1078-1083): canary before the run, `canary_within(c, c, idle)` (a None canary fails), retry after `CANARY_RETRY_S` and `wait_for_gpu`, `CANARY_TRIES` 10, `return 6` with nothing launched and no output dir created. Tests `test_a_timed_run_starts_only_after_a_passing_canary`, `test_no_run_without_a_passing_canary`. |
| I-2 | Addressed | `cmd_canary` (:1172-1212): budget 15 (`--budget`), the first window of `repeats` consecutive repeats under 5 % on every measure is written, exit 5 only when none; `redo_610b.sh` retries the step (8 x, 600 s) and its `step()` returns the rc without exiting, so the queue goes on past any failed step. Tests `test_idle_values_from_the_first_window_that_agrees` (outlier: 7 tried, 5 kept, median 25.0), `test_no_idle_values_when_no_window_agrees`. |
| I-3 | Addressed | `api_name` (:624-628), regex stripping `_ptsz`/`_ptds` and `_v<N>`, used by `api_counts` (:560) and `api_kind` (:631). Test `test_api_names_of_the_per_thread_stream` (rows `cudaLaunchKernel_ptsz_v7000`, `cudaMemcpy_ptds`; sums 40 / 3 / 0.8 per step). |
| I-4 | Addressed | `doc/aero-s7-performance-spec.md` §4.1 item 2 (median of 7 steps after 6, 7 solves of 200 after 1, 2,000 after 200, longest first, per driver, 5 consecutive within 5 % of at most 15, `aero_canary.exe`), §4.4 command (`--trace=cuda,nvtx ... --cpuctxsw=none`, the four `nsys stats` reports, SQLite) and ruling R29, status line v0.5. Checked against the code (below): matches. |
| M-1 | Addressed | `gpu0` sampled before the first canary (:1175), stored as `"gpu"` (:1198); test asserts `rec["gpu"].startswith("0 %")`. |
| M-2 | Addressed | `run_one` :1058-1065 refuses idle values of another driver (`SystemExit`); a record without the field is logged and let through (acceptable: only the old 596.21 file, now `canary_idle_drv59621.json`). Test `test_idle_values_of_another_driver_are_refused`. |
| M-3 | Addressed | `tool/aero_v7.py` `window_check` (:184-190): a last window under `window // 2` joins the previous. Test `test_window_check_joins_a_stub_last_window` (2,080 steps: None; 2,600: still flags 2000). |
| M-4 | Addressed | `wait_for_gpu` (:989-1019): held time summed and excluded; `say()` logs on a state change or every `LOG_EVERY_S` 600 s. Tests `..._does_not_count_held_time` (held 3 h with wait_h 1), `..._logs_a_change_and_times_out`. |
| M-5 | Addressed | `run_one` :1070: kept only if `exit == 0`; a failed one is moved to `_old<k>` by the existing move. Test `test_a_failed_run_is_not_kept`. |
| M-6 | Addressed | New tests for `wait_for_gpu`, `cmd_canary` (both outcomes), `api_counts`, `theoretical_occupancy` (4 kernels), `items_row` / `ledger_counts`, `_csv_rows` / `ncu_row` / `source_share` (canned exports, honestly labelled "to be checked against real exports"). The `cost_ledger`/`write_ledger` helpers are sound; the expected `items_row` string passes. |
| M-7 | Addressed | `doc/aero-s7-measurements.md` §1.4 and §1.8 relabelled "whole process's totals over the window's steps (startup included) ... not a steady per-step value". |
| M-8 | Addressed | Spec §4.1 item 2 now names `aero_canary.exe` (Task 0) and `aero_run --canary` (Task 2); `app/CMakeLists.txt:17` ("aero_run --canary runs the same code from Task 2") is then accurate, no change needed. |
| M-9 | Addressed (outside the commits) | `.superpowers/sdd/aero-s7-phase1-plan/scripts/binaries_check.sh` (20:29) is the self-checking form; nothing in the diff, none needed. |

Counts: 13 of 13 addressed, 0 partly, 0 not.

## Tests

`uv run --frozen --project tool/plane python -m pytest tool/plane/test_aero_s7.py tool/plane/test_aero_v7.py tool/plane/test_compare_glide.py -q` gives **78 passed** (65 before, 13 added) in 0.89 s. The sandbox fixture patches `time.sleep`, so the 120 s retry does not stall the tests. No test asserts anything false that I could find (the held-time test is loose, `1 <= len(held) <= 20`, but sound).

## The two behaviours, by the code path

1. **No timed run without a passing canary.** `run_one`, per attempt: `wait_for_gpu`, then (if not untimed) `canary_gate`, and only then the old-dir move, `out.mkdir`, `cmd`, launch. `canary_gate` loops `tries` times: gpu_state, `canary_once()`, `v7.canary_within(c, c, idle)` (None gives False "no canary before the run"; any measure beyond 5 % gives False). On failure it logs "not started (try k of 10)", sleeps 120 s, waits for the start condition again. After 10 failures it logs and returns None, and `run_one` returns 6 before creating anything. The test confirms `started == []` and no `x/` dir. The post-run `canary_within(before, after, idle)` still decides shared/idle, using the gate's `before`.
2. **`--write-idle` and the outlier.** Each repeat after the first waits for the start condition; once `len(vals) >= n` the last `n` are tested with `canary_stats`; the first window with every spread below `CANARY_TOL` writes the medians of that window (`repeats` = those 5, `tried` = all) and returns 0; the budget is `max(n, 15)`; otherwise exit 5 with the message. The outlier case ([ok, outlier, ok x5]) writes the medians of repeats 3-7 (test: pcg median 25.0, `tried` 7). `redo_610b.sh` does not exit on a failed step: `step()` returns the rc, the canary step is retried up to 8 x with a 600 s pause, then every timed step is attempted (each refuses on its own without idle values: `run_one` `sys.exit` or exit 6) and `post.sh` runs; there is no `set -e`.

## Spec v0.5 against the tool

§4.1 item 2: 6 untimed + median of 7 steps (canary.cu:174), 1 untimed + 7 solves of 200 iterations (canary.cu:110-114), 200 untimed + 2,000 round trips (canary.cu:35-41), longest first, medians of 5 consecutive within 5 %, budget 15 (`CANARY_BUDGET`), driver recorded and compared, gate before every timed run, canary after also within 5 %: as built. §4.4: `--trace=cuda,nvtx` on Windows (code uses `cuda,nvtx,osrt` elsewhere, a harmless superset), `--cuda-graph-trace=node --sample=none --cpuctxsw=none`, reports `nvtx_sum,nvtx_kern_sum,cuda_gpu_kern_sum,cuda_api_sum` (aero_s7.py:816-826): match.

## New findings (3, all Minor or Nit; none blocks)

- **N-1 (Minor)** `tool/aero_s7.py:1043-1051` `canary_gate`: after the 10th failed canary it still sleeps 120 s and runs `wait_for_gpu` (up to 12 h) before logging "did not pass" and returning. When any `wait_for_gpu` inside the loop times out it returns None without a log line, so `run_one` reports exit 6 (documented as "canary never passed") where 3 ("GPU never free") is meant. Fix: sleep/wait only if `k < tries - 1`; log on the timeout path or return 3.
- **N-2 (Nit)** `tool/aero_s7.py:1093` `cmd =[str(binary), ...` (missing space; the line was reflowed by the fix).
- **N-3 (Nit)** `doc/aero-s7-measurements.md` status paragraph says "the queue runs again from 20:30", while `output/s7/baseline/driver5.log` (last line 20:30:00, pid 7852) shows the canary step held by `output/s7/HOLD`; true only once HOLD is lifted. Rephrase to "restarted at 20:30 (held by HOLD)". I touched neither HOLD nor the driver.

No regression found in the cost table, `trace_report`, `items_row`, `ledger_counts` or the profile path (only `api_counts`/`api_kind` changed there, and B3's plain names still count: the regex leaves them unchanged).

## Verdict

All findings addressed
