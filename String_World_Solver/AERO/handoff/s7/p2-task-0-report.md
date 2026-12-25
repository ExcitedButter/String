# S7 phase 2, Task 0 report - the phase's start

**Done** (Steps 2-6; Step 1 read, not re-run).

**The queue's runs** (`output/s7/scripts/p2/p2_ref.log`, 2026-10-26): `p2/ref/e4_40f` 501.8 s, `glide3_40f` 376.6 s, `teaser_40f` 266.8 s,
each idle, exit 0 (first attempt); `e4_2f_counts` 19 s, `glide3_2f_counts` 14 s, `teaser_2f_counts` 8 s, untimed, exit 0. Idle values
re-taken: launch 8.1 us, PCG 21.9958 us, air step 57.7848 ms (old: 7.7, 21.7702, 57.4487; kept at `p2/ref/canary_idle_before_phase2.json`).

**Step 2.** `p2/ref/v4_55_k8_legacy`: `--profile legacy --untimed`, the main checkout's Release `aero_run.exe` (479020eb...), exit 0, 67 s,
verdict untimed, 309 ledger rows; no other simulation process and no hold at the start. `output/s7/scripts/p2/p2_v4_compare.py` (not
committed) against itself: ref_files 4, identical 4, sheet.csv identical, `V4 VERDICT: IDENTICAL`, exit 0.

**Step 3.** Placeholders on e4_40f / glide3_40f / teaser_40f (1560 / 1560 / 800 rows): relax [1.0], anderson_accepted [0.0],
robin_tol_max [1e-06], poisson_warm [0.0], factor_age [-1.0] - as expected.

**Step 4.** `items_counts_row` in `tool/aero_s7.py`, `test_items_counts_row` written first (AttributeError before, passes after);
`cmd_items` prints it under the times row; the docstring's `items` line extended. `pytest tool/plane/test_aero_s7.py`: 61 passed.

**The three reference rows against phase 1's cost windows** (reading: within +-3 % - ms a step -0.7, -1.1, -0.9 %; counts within 0.3 %):

| scene | times row | counts row |
| --- | --- | --- |
| E4 | 0, idle, 320.6, 182.6, 50.1, 66.2, 20.4, 1.4, 241, 2130, 30, 0.09, 1.01x | 0, idle, 4.719, 0, 5.719, 5.00, 237.4, 23.19, 30.32, 1.000, 0.00, 1e-06, 0.00, 0.00, 1.001x K, 1.000x Newton, 1.000x Poisson |
| glide | 0, idle, 240.5, 126.5, 44.7, 49.7, 18.3, 1.2, 202, 1770, 20, 1.56, 1.01x | 0, idle, 3.384, 0, 4.384, 5.68, 181.1, 23.52, 27.92, 1.000, 0.00, 1e-06, 0.00, 0.00, 1.000x K, 1.000x Newton, 0.997x Poisson |
| teaser | 0, idle, 332.4, 253.9, 35.8, 31.2, 10.2, 1.2, 187, 1520, 17, 0.33, 1.01x | 0, idle, 3.815, 0, 4.815, 6.37, 321.7, 18.85, 22.89, 1.000, 0.00, 1e-06, 0.00, 0.00, 1.002x K, 1.000x Newton, 1.002x Poisson |

**Step 5.** `doc/aero-s7-measurements.md` section 3 opened after 2.7 (3.0 (a)-(g), the empty 3.1-3.7 headers with 3.1.1-3.1.5 and the two
empty 3.2 tables), the opening paragraph gained its sentence. Gates' denominators (E4 window decides; glide whole beside): sweeps
4.7192 -> <= 3.539 (glide 4.4243 -> <= 3.318); Poisson a Robin solve 23.185 -> <= 13.91 (24.29 -> <= 14.574); Newton a shell solve 5.0000
-> <= 3.000 (5.684 -> <= 3.410).

Rulings:
- Ruling: the "against the baseline" column of 3.0 (b) divides by each scene's own baseline (B2 61.99, B1w 49.13, B5 29.75: 1.49x, 1.57x,
  1.34x), the tool's own B2-for-all values (1.49x, 1.98x, 2.80x) noted beside - the plan says "each scene's own baseline beside" - a
  reader taking the tool's column for the glide and teaser would overstate the speed-up.
- Ruling: the glide whole's N, K, P recomputed from `p1/gate/glide3_s7_{1,2}` and quoted unrounded as the plan's table has them (they
  agree) - cost if wrong: none, the figures match the plan's.
