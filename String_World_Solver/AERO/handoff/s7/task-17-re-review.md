# Task 17 fix round 1: scoped re-review

Re-reviewer: a fresh agent (Sonnet), 2026-10-24 05:30-05:50 MDT, in `.worktrees/s7-r17` at 1f38d69 (on bb20c6a, d2ed736, 3e4657a).
Brief: `output/s7/briefs/rereview-17.md`. Judged: `git show 1f38d69` and the report's section 10, against `handoff/s7/task-17-review.md`.

**Verdict: Task 17: complete.** 0 Critical, 0 Important; 1 Minor and 3 Nits of the fix's own (section 4), none worth another round.

## 1. Per finding

| finding | verdict | where / evidence |
| --- | --- | --- |
| **I-1** a killed run leaves a torn last row | **addressed** | `src/io/mesh_io.cpp:143-197`, `mesh_io.h:24-50` (`pending_`; `row()` appends to it at `:187`; `flush()` `:190-198` is the only writer, besides the destructor `:143` and a re-open `:147-152`); `src/air/air_ledger.h:209-261` (`mPending`; `append` `:218`; `WritePending` `:247-258`, called from `flush()` `:222`, `close()` `:226` and the destructor `:212`) |
| M-1 stale comments, the exit flush's label | addressed | `step_readback.h:34-39` (the record's writer and reader named), `mesh_io.h:24-31`, `device_arena.cu:97` (one blank line), `coupled_run.cu:209,283,288` (`frames_done`, set only after a frame ended, so an `on_step` break labels the last frame ended) |
| M-2 the doc blamed the flushes; the kernel's 26 us unstated | addressed | `doc/aero-s7-measurements.md:450` (row), `:771-778` (paragraph: the flushes about 5 us a step, 6.3-6.7 against 1.2 us buffered; the removed work is the two 8,401-vertex downloads, the Eigen conversion and the host loop); the figures agree with the review's. The report's sections 1, 6 and 9 still say -0.12 and blame the flushes; section 10 says to read them with the correction (acceptable for an append-only report). The ledger's 04:40 line is the controller's dated record, and its 05:35 entry already names the kill-inside-a-flush gap |
| M-3 the kernel's cost | addressed (noted, no change asked) | `:774-778`: 26.0 us a step on E4, 70.6 us at 8,401, 162 us at 20,011, about 8 us per 1,000 vertices, net about -0.09 ms (-0.12 + 0.026), 0.04 % of the step, the two-level tree for later sheets |
| M-4 the committed test thin | addressed | `test/test_couple_sheet_record.cu:30-110` (`Arrays`, `host_record`, `compare`, `edge_cases`), called at `:157`: n_free 0, 1, 255, 256, 257, 513, 8,401, 20,011 with 37 NaN/inf vertices past n_free; NaN and -inf in x and v at the first, middle and last free vertex; a speed overflow; two launches bit for bit; the empty record. Run: largest relative difference **7.388e-15** (the review's own figure) |
| M-5 the `robin.solve` note only in the report | addressed | `step_readback.h:16-19`; checked against `admm_device.cu:90` (`d->robin.solve = w->solve`), `aero_simulator.cu:1098` (only `nu_bad_wall`/`nu_bad` read), `air_facade.cu:189` (`record_solves`), `couple/air_model.h:84` (the mirror of `air_types.h:77`) |

## 2. I-1 in detail

**Paths that could still write part of a row.**

- An exception in `row()` or `append()`: the line is built in a local string and appended to `pending_` / `mPending` as the last statement; the only throws before it are the argument-count check and (never, for a double in 64 bytes) the number formatting. `LedgerWriter::append` sets the header into `mPending` before the row is built, still whole lines.
- A line longer than a buffer: there is no stream buffer (`pubsetbuf(nullptr, 0)` after the open, `mesh_io.cpp:158`, `air_ledger.h:242`; the MSVC filebuf's `setbuf` is `setvbuf(_IONBF)`, which succeeds after the open, `__msvc_filebuf.hpp:607-621`); `xsputn` is one `fwrite` (`:544-571`). Nothing reaches the file between flushes (shown below).
- The destructor during unwinding: writes the pending whole lines, no throw (`ofstream::write` with the default exception mask; scratch run: a `LedgerWriter` destroyed by an exception left its row, 10 lines of 10).
- A path switch: `LedgerWriter::open` calls `close()` first, which writes the old path's pending rows to the old file and clears `mPending` (scratch run: a with 2 rows, b with 1; a non-empty b got only its own row). `CsvWriter::open` flushes then closes the previous file before clearing `pending_`.
- Two writers on one file: not a use in the tree (the runner opens one writer a file; `CsvWriter` truncates as before); no regression. The defaulted `CsvWriter::operator=(CsvWriter&&)` onto an *open* writer drops that writer's pending rows (nothing in the tree move-assigns one; Nit N-3).
- `flush()` never throws on `CsvWriter` (no throwing call in it); `LedgerWriter::flush` throws on a bad stream exactly as before and the runner's `flush_air_ledger` catches it. A failed write leaves the stream bad and `row()` / `append()` report it at the next row (`mesh_io.cpp:176`, `air_ledger.h:217`); the header's write is now checked too (`mesh_io.cpp:169`).
- cs_run (`src/solver/run.cu:100-101`) still calls `row()` then `flush()` every step: its bytes and cadence are as before.

**Do the two tests prove it without the destructor? Yes.** Both read the file while the writer is still alive (`new` ... read ... `delete`: `test_mesh_io.cpp:240-275`, `test_air_step_errors.cu:101-137`); the stream has no buffer, so the OS file is what a killed process leaves; the destructor's flush runs only after the read. I also checked that they have teeth: the same test logic compiled (scratch harnesses) against the pre-fix classes from bb20c6a fails, against the fixed ones passes:

```
bb20c6a CsvWriter, test_mesh_io's logic:  crash image 51,455 bytes, 43 lines, no final newline, a row with 3 of 63 fields -> TORN
1f38d69 CsvWriter, the same:              crash image 6,362 bytes, 6 lines, 5 whole rows                                -> WHOLE (45 after the flush)
bb20c6a LedgerWriter, (c')'s logic:       crash image 5,327 bytes (expected 1,231), no final newline                    -> TORN
1f38d69 LedgerWriter, the same:           crash image 1,231 bytes = AppendLedgerRow's after 3 rows                      -> WHOLE (all 43 after the flush)
```

**The reader.** `tool/aero_s7.py:274-286` drops a last line without its newline, with the warning, and reads the rest (the temp copy keeps the file name). On the review's own torn file `output/s7/p1/t17_review/kill_legacy/ledger.csv`: `aero_s7: ...: the last row is cut short (16 bytes without a newline): dropped`, **214 rows read** (the other three CSVs of that kill and all four of `kill_s7`: whole, no warning). A CRLF file cut short reads its whole rows; a file with no newline at all still raises "no header" (the right outcome; N-4). Its pytest `tool/plane/test_aero_s7.py:30-38` passes.

**The bytes.** My V4 sigma_s 55 k8, 3 frames, s7 profile (`aero_run.exe` of this clean-rebuilt tree, `output/s7/p1/rr17/v4_55_k8_s7`): `sheet.csv` **byte for byte** equal to `p1/t17/v4_55_k8_s7` (the implementer's d2ed736 run), to `p1/t17_review/v4_55_k8_a` (the reviewer's d2ed736 run) and to `p1/t17f1/v4_55_k8_s7`; the 4 surfaces identical to each; `compare_run_dirs`: `ref_files 4, identical 4, differ 0, missing 0, stats_cells_differ 0`; `ledger.csv` and `air_ledger.csv` 30 rows each, no non-timing column differs. Not run: the 485-file uncoupled check (the implementer's 485 of 485 is read, not reproduced; V4's `stats.csv` cells, written by the same `CsvWriter` text path, are all equal).

## 3. Scope and the C++17/C++20 boundary

The diff (`git diff 3e4657a 1f38d69` less the review and ledger commit) touches the two writers, the reader, the tests, comments (`step_readback.h`, `coupled_run.cu`'s label, one blank line in `device_arena.cu`), the doc and the report: **no arithmetic moved**, nothing under `src/cirrus/` (no IMPORT.md row due), the trailer present. `air_ledger.h` is included on the C++17 side only (`air_solver.h` and the air's tests; `AirSolver` sits behind the pimpl `air_facade`); `mesh_io.h` on the C++20 side only (`couple/ledger.h`, `run.cu`, `coupled_run.cu`, `mesh_io.cpp`, three tests); no translation unit includes both (grep). The layouts of `std::string` and `std::ofstream` do not depend on the language standard in the MSVC STL, and the library objects were all rebuilt: no ABI consequence.

## 4. New findings

**Minor**

- **N-1. "one unbuffered write" is not true of `CsvWriter` on MSVC.** The file is opened in text mode (`mesh_io.cpp:155`, as before, for the same bytes), and the UCRT translates LF to CRLF through a 5 KB buffer and calls `WriteFile` once per buffer (`ucrt/lowio/write.cpp`, `BUF_SIZE = 5 * 1024`). Measured with a poll thread on a 48 MB `CsvWriter::flush()`: 2,410 distinct intermediate file sizes seen; on the binary-mode `LedgerWriter` (22 MB): 2 (one `WriteFile`). So a kill *inside* a `CsvWriter` flush (a frame's 13-20 KB of rows is 3-4 chunks, tens of microseconds a frame) can still cut a row at a 5 KB boundary. This is the residual the report's Ruling already accepts ("a crash inside a flush ... can still cut the last line, which `read_csv` drops") and the reader handles it; only the wording overstates: `mesh_io.h:26`, `mesh_io.cpp:157` and the report ("in one write") for `CsvWriter`. The ledger writer's comment (`air_ledger.h:242`, "one write a flush") is exact. No code change needed; reword when the file is next touched.

**Nits**

- N-2. `pubsetbuf`'s return is unchecked (`mesh_io.cpp:158`, `air_ledger.h:242`). On MSVC it succeeds; on a runtime that ignores it after the open (libstdc++) the writers still write whole lines at the flush, only the "no stream buffer" half of the comment would be untrue.
- N-3. `CsvWriter(CsvWriter&&)` and `operator=(CsvWriter&&)` are defaulted (`mesh_io.h:38-39`): move-assigning onto an open writer would drop its pending rows instead of flushing them. No caller does it.
- N-4. `aero_s7.read_csv` on a file with no newline at all raises `ValueError: <temp dir>\name.csv: no header`, naming the temp copy's directory. Cosmetic.

## 5. What I ran, and the hold protocol

- Build: `cmake --build --preset win-release-double --target clean`, then the targets `test_mesh_io test_air_step_errors test_couple_sheet_record test_couple_sweeps test_aero_run_options aero_run cs_run` (05:35:15-05:40:42, exit 0, their dependency libraries rebuilt from clean; `CMAKE_CUDA_ARCHITECTURES:STRING=89` in the cache). No `TIMED_RUN_IN_PROGRESS` marker at any look. `aero_run.exe` and `cs_run.exe` without arguments: exit 2 (no 126).
- **HOLD.rr17 05:41:02-05:42:25** (taken with `aero_s7.py hold rr17 --poll-s 5`; `tasklist` empty for aero_run / cs_run / air_run at 05:41:07 and 05:41:38; no marker; released with `aero_s7.py release rr17`):

```
ctest -R "test_mesh_io|test_air_step_errors|test_couple_sheet_record|test_couple_sweeps|test_aero_run_options" -j 1
  1/5 test_aero_run_options Passed 1.25 sec    2/5 test_air_step_errors Passed 2.01 sec    3/5 test_couple_sheet_record Passed 2.00 sec
  4/5 test_couple_sweeps Passed 3.45 sec       5/5 test_mesh_io Passed 0.02 sec
  100% tests passed, 0 tests failed out of 5
test_couple_sheet_record: the edge cases (...): the largest relative difference 7.388e-15
test_couple_sheet_record: 20 steps, the largest relative difference 5.941e-15: OK
(c') the crash image: the header and 3 whole rows (1231 bytes) after 40 unflushed rows; the flush: all 43, 6024 bytes
  crash image: 5 whole rows after 40 unflushed ones of 1218 bytes each; 45 after the flush
aero_run V4 sigma_s 55 k8, --frames 3 --profile s7 (7 s): exit 0
```

- Outside the hold (CPU only): `uv run --frozen --project tool/plane python -m pytest tool/plane/test_aero_s7.py -q -p no:cacheprovider`: **43 passed in 0.53s**; `test_mesh_io` once before the hold (CPU only, OK); the scratch harnesses (compiled with `cl`, no GPU) and the reader checks.
- Scratch: `<scratchpad>/rr17/` (harness.cpp, harness2.cpp, harness3.cpp, readtorn.py, cmpv4.py); my run's output `output/s7/p1/rr17/` (untracked, ignored). Nothing edited, committed or touched in the main checkout or the other worktrees; the only file written outside the scratchpad and `output/` is this one.
