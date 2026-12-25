# Re-check of S7 phase 2 Task 14's fix commit 9f169a6 (after 101235e)

Diff 101235e..9f169a6: `MIGRATION.md` and `doc/aero-s7-performance-spec.md` only; trailer present; no number re-measured; the report untouched.

1. R31 (18): rulings G (V5) and H (V6(a)) named with 2026-10-29; "no P2-RC16 group run" matches the ledger (the groups ran only if the all-keys run tumbled while the repeat fluttered; it did not). The teaser's release window 0.979-1.0145 s, 0 of 142 against 63 of 142: §3.4 lines 1231, 1245. E4 whole shared by the in-run window check from step 10,000: §3.4 line 3417; phase 1's from step 9,000: `output/s7/p1/gate/launch_e4/run.json` line 110 ("the window from step 9000"). OK.
2. R31 (8): the 63 of 580 is Task 1's count (ledger 2026-10-26 Task 1 hand-back ruling; absent from §3.4), the gate judged the landing's plateau. OK.
3. MIGRATION row 14 "Complete (2026-10-29, af10e27, fix round after its review; merge pending)": sound ruling; the commit stands in for the merge until it exists and the claim is marked pending. OK.
4. R31 (15) and row 9: 580 us the contract's first (b2) kernel on the plane (§3.1.4 line 2297), 249 us as built, 3,285 us the (b1) pair on the same L, 13.2x (b2)'s (line 2318). Labelled and consistent. OK.

C/I/M = 0/0/0. Verdict: Approved, the four Minors closed.
