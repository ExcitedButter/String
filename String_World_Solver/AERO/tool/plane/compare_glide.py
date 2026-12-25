#!/usr/bin/env python
"""S7's trajectory gate (doc/aero-s7-performance-spec.md section 3.2): a staged glide run against the recorded run, quantity by
quantity, each against its tolerance (the table's, or 2 delta_base where the baseline's own difference is larger), and the verdict:
PASS when check_glide's verdict passes and every quantity is within its tolerance.

    uv run --frozen --project tool/plane python tool/plane/compare_glide.py RUN --ref REF [--second RUN2] [--delta-base F]
        [--write-delta F] [--json F]

Both runs are judged by check_glide.analyse from their release (--from-release: the frame at t_r, release_time_of). --write-delta
writes |RUN - REF| per quantity as JSON (S7's delta_base: RUN = B1, REF = the recorded output/s5/t4c/glide3). --second RUN2 (section
3.2's repeat rule over the accelerated build's two glides) compares RUN2 with REF too and decides each quantity by repeat_rule: the
table gains both runs' columns and the outcome ("pass", "finding" or "fail"), the JSON the second run's comparison under "second"
and the outcomes under "repeat"; the verdict is FAIL when any outcome is "fail" or either run's check_glide verdict fails or leaves
the pitch band; --write-delta with --second writes RUN's differences only (RUN2's are in the JSON's "second"). A difference equal to
its tolerance is within, up to the doubles' round-off (ROUNDOFF). Exit 0 PASS, 1 FAIL, 2 a missing input.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_glide  # noqa: E402

TIMES = (0.1, 0.2, 0.3, 0.4)            # s of flight
TOL = {"v_release": 0.005, "pitch_release": 0.25, "dx": 0.010, "lost": 0.010, "pitch": 1.5, "touchdown_t": 0.06,
       "touchdown_xy": 0.20, "glide_ratio": 0.05, "pitch_dev_max": 2.0}      # section 3.2's table (the ratio's is relative)
ROUNDOFF = 1e-12                        # a difference equal to its tolerance but for the doubles' round-off is within (compare): the
                                        # touchdown's 12 frames read 0.06 (1 + 8e-16); 1e-12 leaves room for a few ulps, no more


def measures(res):
    """the section-3.2 quantities of a check_glide result: the release velocity (3 components) and pitch; x - x0, the height lost and
    the pitch at TIMES; the touchdown's run time and horizontal centre (None without a landing); the ratio; the pitch's largest
    deviation from the release attitude."""
    rel = res["release"]
    c0 = rel["com"]
    rows = {round(float(r["t"]), 6): r for r in res["trajectory"]}
    m = {"v_release": [float(x) for x in rel["v"]], "pitch_release": float(rel["pitch_deg"])}
    for t in TIMES:
        r = rows[round(t, 6)]
        m[f"dx@{t:g}"] = float(r["com"][0]) - float(c0[0])
        m[f"lost@{t:g}"] = float(c0[2]) - float(r["com"][2])
        m[f"pitch@{t:g}"] = float(r["pitch"])
    landed = res["end_reason"] == "landing"
    m["touchdown_t"] = float(res["t_from"]) + float(res["end_t"]) if landed else None
    m["touchdown_xy"] = [float(res["end"]["com"][0]), float(res["end"]["com"][1])] if landed else None
    m["glide_ratio"] = res["glide_ratio"]
    m["pitch_dev_max"] = float(res["pitch_dev_max_deg"])
    return m


def _tol_key(q):
    return q.split("@")[0]


def difference(q, a, b):
    """|a - b| for quantity q: the largest component for the velocity, the horizontal distance for the touchdown's centre, the
    relative difference for the ratio; inf when either is missing."""
    if a is None or b is None:
        return math.inf
    if q == "v_release":
        return max(abs(x - y) for x, y in zip(a, b))
    if q == "touchdown_xy":
        return math.hypot(a[0] - b[0], a[1] - b[1])
    if q == "glide_ratio":
        return abs(a / b - 1.0)
    return abs(a - b)


def compare(run, ref, delta):
    """rows {quantity, run, ref, diff, tolerance, ok} and the verdict; delta (quantity -> delta_base) widens a tolerance to 2 delta
    where that is larger (the ratio's delta is relative, as its difference)."""
    a, b = measures(run), measures(ref)
    rows = []
    for q in a:
        tol = TOL[_tol_key(q)]
        if delta and q in delta and delta[q] is not None and math.isfinite(delta[q]):
            tol = max(tol, 2.0 * float(delta[q]))
        d = difference(q, a[q], b[q])
        # within: d <= tol up to round-off (ROUNDOFF relative): the touchdown is a whole number of frames, and 12 frames of 5 ms
        # (2.31 against 2.37 s) read 0.06000000000000005 against the table's 0.06 (S7 phase 1 Task 18's glide)
        rows.append(dict(quantity=q, run=a[q], ref=b[q], diff=d, tolerance=tol, ok=bool(d <= tol * (1.0 + ROUNDOFF))))
    band = bool(run.get("pitch_in_band", False))
    verdict = "PASS" if run.get("verdict") == "PASS" and band and all(r["ok"] for r in rows) else "FAIL"
    return dict(rows=rows, verdict=verdict, check_glide=run.get("verdict"), pitch_in_band=band)


def repeat_rule(a, b):
    """section 3.2's repeat rule over two compared runs: per quantity "pass" (both within), "finding" (outside, and the two runs
    straddle the recorded value by more than the tolerance between them), else "fail"."""
    out = {}
    rb = {r["quantity"]: r for r in b["rows"]}
    for ra in a["rows"]:
        q, r2 = ra["quantity"], rb[ra["quantity"]]
        if ra["ok"] and r2["ok"]:
            out[q] = "pass"
            continue
        sa, sb = _signed(q, ra), _signed(q, r2)
        spread = difference(q, ra["run"], r2["run"])
        out[q] = "finding" if sa is not None and sb is not None and sa * sb < 0 and spread > ra["tolerance"] else "fail"
    return out


def _signed(q, row):
    """the run's signed offset from the recorded value along the quantity's scalar (the velocity: the component that differs most;
    the touchdown's centre: x), None when missing"""
    a, b = row["run"], row["ref"]
    if a is None or b is None:
        return None
    if q == "v_release":
        k = max(range(3), key=lambda i: abs(a[i] - b[i]))
        return a[k] - b[k]
    if q == "touchdown_xy":
        return a[0] - b[0]
    return a - b


def analyse(run_dir):
    cfg = json.load(open(os.path.join(run_dir, "resolved_config.json"), encoding="utf-8"))
    return check_glide.analyse(run_dir, log=lambda *_: None, from_t=check_glide.release_time_of(cfg))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run")
    ap.add_argument("--ref", required=True)
    ap.add_argument("--second", default=None, help="the second accelerated run: section 3.2's repeat rule over the two")
    ap.add_argument("--delta-base", default=None)
    ap.add_argument("--write-delta", default=None)
    ap.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    try:
        run, ref = analyse(a.run), analyse(a.ref)
        run2 = analyse(a.second) if a.second else None
    except (OSError, check_glide.MissingInput) as e:
        print(f"compare_glide: {e}", file=sys.stderr)
        return 2
    delta = json.load(open(a.delta_base, encoding="utf-8")) if a.delta_base else None
    out = compare(run, ref, delta)
    if run2 is None:
        print(f"| quantity | run | recorded | difference | tolerance | within |\n| --- | --- | --- | --- | --- | --- |")
        for r in out["rows"]:
            print(f"| {r['quantity']} | {r['run']} | {r['ref']} | {r['diff']:.4g} | {r['tolerance']:.4g} | {'yes' if r['ok'] else 'NO'} |")
        print(f"check_glide {out['check_glide']}, pitch band {'kept' if out['pitch_in_band'] else 'LEFT'}: {out['verdict']}")
        verdict = out["verdict"]
    else:
        out2 = compare(run2, ref, delta)
        rep = repeat_rule(out, out2)
        rows2 = {r["quantity"]: r for r in out2["rows"]}
        print("| quantity | run 1 | run 2 | recorded | difference 1 | difference 2 | tolerance | outcome |\n"
              "| --- | --- | --- | --- | --- | --- | --- | --- |")
        for r in out["rows"]:
            r2 = rows2[r["quantity"]]
            print(f"| {r['quantity']} | {r['run']} | {r2['run']} | {r['ref']} | {r['diff']:.4g} | {r2['diff']:.4g} | "
                  f"{r['tolerance']:.4g} | {rep[r['quantity']]} |")
        glide_ok = all(o["check_glide"] == "PASS" and o["pitch_in_band"] for o in (out, out2))
        verdict = "PASS" if glide_ok and "fail" not in rep.values() else "FAIL"
        findings = sorted(q for q, v in rep.items() if v == "finding")
        print(f"check_glide {out['check_glide']} and {out2['check_glide']}, pitch band "
              f"{'kept' if out['pitch_in_band'] else 'LEFT'} and {'kept' if out2['pitch_in_band'] else 'LEFT'}; the repeat rule: "
              f"{sum(v == 'pass' for v in rep.values())} pass, {len(findings)} finding{'' if len(findings) == 1 else 's'}"
              f"{' (' + ', '.join(findings) + ')' if findings else ''}, {sum(v == 'fail' for v in rep.values())} fail: {verdict}")
        out = dict(out, second=out2, repeat=rep, repeat_verdict=verdict)
    if a.write_delta:
        with open(a.write_delta, "w", encoding="utf-8") as f:
            json.dump({r["quantity"]: r["diff"] for r in out["rows"]}, f, indent=1)
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1, default=str)
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
