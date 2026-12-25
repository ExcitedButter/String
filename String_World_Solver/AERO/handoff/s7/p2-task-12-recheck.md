# Re-check of S7 phase 2 Task 12's third commit 5beb888 (diff 1696284..5beb888)

Worktree `.worktrees/s7-r-p2t12`, detached at 5beb888. CPU only; no commit. It is judged apart from the review of 1696284.

**Verdict: Approved. C/I/M = 0/0/0.**

## (1) The four Minors, each fixed and nothing weakened

1. `tool/aero_s7.py` `split_errors` docstring: it now names both roots (`p1/<tag>/...` and `<tag>/...` for a later phase). It is the only tool
   change, a docstring.
2. The runs' head: the report names f65c1d1 as the runs' head and 3468ec9 as the start reading (`head_start.txt`). The regenerated
   `t12_tables.md` carries the factor header "swaps seen in the ledger, not the logs' jobs", with 113 jobs against 113 and 112 swaps.
3. §3.6: the glide-whole references are marked "shared at the time, re-judged undetermined: counts". The E4 window is pinned to all 1,560
   steps, with the review's 4.0606 / 3.1701 / 5.9834 quoted as giving the same three readings.
4. The V6(a) cell reads "miss on the plateau's last 10 ms (marginal)", 3 of the 16 samples. The gate's verdict line says "missed". The
   facts are kept; the cell is stricter than before.

## (2) The attribution against the runs

My script `<scratchpad>/r12/attr.py` recomputed the V5 pitch from the bgeo frames (the chord of the mesh's end rows, unwrapped) and the
V6(a) samples from `sheet.csv`.

- **V5 2.5 card, net turn:** gate run +17.4, repeat -28.6, legacy +25.1, all-keys +17.8 deg. Pitch min / max: -12.6 / 10.0, -64.4 / 10.5,
  -38.6 / 15.1, -22.1 / 8.6. All four are far from |net| ≥ 180, so none tumbles. The drift reversals are 2 in every run. The release ratio
  is the same in every run (0.8391 at my index, the report's 0.8388 at its own). The report's flutter rows hold, and ruling G's reading
  follows: the regime is the machine's and the run-to-run spread's. No group ran (the queue's rule), no key was reverted, and the FAIL
  on the letter stands as a finding.
- **V6(a):**
  - Samples at 0.350 / 0.355 / 0.360 s: gate, cold and repeat 0.5378 / 0.5305 / 0.5342; legacy 0.5382 / 0.5312 / 0.5344.
  - Peak descent: 0.56539 (gate and repeat), 0.56548 (cold), 0.56556 (legacy), all at 0.3188 s.
  - `cmp` confirms the repeat's `sheet.csv` is byte-identical to the gate's.
  - The reading of ruling H holds: the dip is the same under 83a5db6's algorithms, so it is not phase 2's.
- **Heads and binaries:** `run.json` heads are f65c1d1 for `v5_card_2p5_rep` and 84c14b3 for the other five. `git diff f65c1d1 84c14b3`
  touches only `handoff/` (the controller's ledger and review commits). Every `run.json` has binary sha256 6a71b082.... The report says so (lines 242, 282).
- **GPU minutes and owner:** the six walls sum to 231.5 min (the report's "about 232"). Both attribution logs show DONE (14:53:09 and
  16:04:01) and no STOPPED line, so there was no owner stop. The re-launched queue skipped the five finished runs ("done before").
  All six exit 0.

## (3) The commit's shape

Three files only: `doc/aero-s7-measurements.md`, `handoff/s7/p2-task-12-report.md`, `tool/aero_s7.py`. Nothing under `src/`, `test/`,
`app/config`, `output/` or `build/`. The Co-Authored-By trailer is present.

C/I/M = 0/0/0. One-line verdict: the third commit is sound, and the recomputed regimes, plateau samples, heads, GPU minutes and no-owner-stop
claim all agree with its text.
