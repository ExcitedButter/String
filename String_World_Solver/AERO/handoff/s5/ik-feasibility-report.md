# IK feasibility: release ALONG THE NOSE at 2.8 m/s from z 1.25 (S5, CPU-only study)

Study only: no tracked file edited, nothing committed, no simulation run. Scratch code (not in the repo):
`C:\Users\bird_\AppData\Local\Temp\claude\e--Github-aero-solver\a7482dda-83c8-443a-8409-928dc2d3c170\scratchpad\ikfeas\`
(`ikstudy.py` = the repo's `gen_throw_motion` IK/tracking/evaluate + a vertical-end-velocity schedule + 5 deg solver margin; `fulleval.py` = the
stage clearances of `bake_hand.py`; `scan*.py` = base scans). Reference: T3's committed motion reproduced (pinch frame to 4e-16 m, joints to 6e-10 deg) and
its clearances re-measured (dryer 0.1443 vs the bake's 0.1445, left arm 0.182, carried plane 0.0296 / 0.0867, table 0.0815, arm-to-axis 0.1045, 11.4 rad/s, 12.06 m/s^2).

## Answer

One line each (details below; "block" = the base raised on a block standing on the table, base z = 0.40 + block):
- **A** (hold z 1.00, 0.25 m rise, v = (2.789, 0, 0.244)): NOT feasible from the table (43 mm short); feasible from a 0.07 m block; 0.10 m: base (1.31, 0.62, 0.50), arm margin 15 deg,
  12.4 rad/s, tight window; 0.15 m: base (1.29, 0.54, 0.55), 23 deg, 11.1 rad/s; peak acceleration 14.15 m/s^2.
- **B** (hold z 1.15, 0.10 rise): NOT feasible from the table (109 mm short); feasible from a 0.085 m block; 0.15 m: base (1.25, 0.62, 0.55) = T3's x, y, 27.2 deg, 11.5 rad/s, 12.10 m/s^2;
  0.10 m: base (1.25, 0.70, 0.50), 19 deg but 17 rad/s and a straight elbow (not advised).
- **C** (T3's whole throw 0.15 m higher, tilt 5 deg) is B exactly.

1. **From a base on the table (z 0.40) none of A, B, C is reachable**, at any base x 0.3-1.7, y 0.3-1.7 (yaw and hold-x change nothing: the problem only translates).
   Best base: 27-34 mm short over the frames up to the release (hold, thrust), 43 mm (A) / 109 mm (B, C) over the whole motion (worst frame t 1.12-1.14 s, the follow-through/retract).
   The arm is at its reach: shoulder-to-wrist 0.60 m of 0.63 m, elbow (arm3) 166 deg of 180. Even the release pose alone is 3.6 mm short (best base (1.34, 0.86), 14 cm from the jet axis plane).
2. **A base block is needed**: base z 0.47 (block 0.07 m) for A, 0.485 (0.085 m) for B and C; a window of a few cm opens at 0.10 m, a comfortable one at 0.15 m.
3. **B and C are the same motion** (hold 1.15 + 0.10 rise = T3's whole throw 0.15 m higher, tilt 5 deg). A is different (hold on the axis as T3, 0.25 m rise).
4. Everything else holds in the four block designs below (IK exact, S4 pinch kept, 2.8 m/s along the nose to 0.005 deg, acceleration, dryer, left arm, table) except ONE
   criterion missed by 3.5 mm: the jet keep-out (0.0964-0.0974 m against T3's relaxed 0.10; 0.138 m at the release itself; section "Jet keep-out").
   The repo's own `gen_throw_motion.check()` (the glide Throw's rules: keep-out 0.10, peak acceleration 25, exact reach, pinch window, free-fall clearance, joint limits, floor, dryer)
   returns [] for T3 and exactly that one problem for B/C at (1.25, 0.62, 0.55) ("the arm comes within 0.097 m of the jet's axis") and for A at (1.29, 0.54, 0.55) ("... 0.096 m ...").
5. **Recommendation: C (= B) on a 0.15 m block, base (1.25, 0.62, 0.55)** = T3's base x, y; the arm motion is T3's shifted up (margin 27.2 deg, 11.5 rad/s, peak 12.10 m/s^2).
   A on a 0.15 m block at (1.29, 0.54, 0.55) is the fallback (23 deg, 11.1 rad/s, 14.15 m/s^2, narrower window). A 0.10 m block works for A only (15 deg, tight);
   for B/C at 0.10 m the arm is near-singular (17-20 rad/s, elbow 0.1 cm above the shoulder-wrist line): not advised.

## What was computed

T3's tool, unchanged except for what the new release needs (all in the scratch copy): `ArmKin("right")`, S4's grip via `reuse_grip` (only the arm is solved; fingertip
clearances 1.750/1.751 mm as S4/T3), frame-by-frame wrist tracking from the hold (`build_motion`), `evaluate` for the meshes. Differences from T3's run:
- Thrust: x quintic rest -> (0.5 m, 2.7893 m/s, 0) in 0.35 s (as T3); **z quintic rest -> (dz, 0.2440 m/s, 0)** (T3: rest to rest, v_z 0); pitch rest-to-rest 5 deg; so the
  release is p = (1.35, 1.0, 1.25), v = 2.8 (cos 5, 0, sin 5) = (2.7893, 0, 0.2440). Phases, 50 Hz, follow-through, retract (-0.2, -0.2), t_end 1.5 s: T3's.
  A: hold (0.85, 1.0, 1.00), dz 0.25, home = hold + (0, 0, -0.10). B/C: hold (0.85, 1.0, 1.15), dz 0.10, home = hold + (0, 0, -0.10).
- The solver margin is 5 deg (T3: 1.15 deg), so the arm margins below are >= 5 deg by construction; "exact" is T3's own test (wrist < 0.01 mm and 0.001 deg).
- The hold is solved from S4's joints, then T3's hold joints, then 24 random starts, taking the exact solution nearest T3's (the same arm branch, elbow up).
- Clearances: right arm + hand (render meshes clustered at 6 mm, vertices linear between the 50 Hz frames, sampled at 200 Hz, exact `Proximity`) against dryer.obj and
  hand_left.obj + arm_left.obj; the carried plane against both; the table top; the released plane's ballistic flight (no air) against the table box;
  `jet_axis_distance` on the full arm meshes. Joint speeds: finite differences of a 200 Hz re-track.

## Without a block (z 0.40)

| | A | B / C |
|---|---|---|
| best base for the whole motion (1 cm grid) | (1.28, 0.80): 42.7 mm, t 1.12 s | (1.15, 0.77): 109 mm, t 1.14 s |
| best base for the frames up to the release | (1.14, 0.78): 34.4 mm | (1.14, 0.82): 26.8 mm |
| same with T3's 1.15 deg margin | 36.8 mm (release), 42.3 mm | 32.6 mm (release), 128 mm (4 cm grid) |
| a shorter thrust (0.40 m / 0.35 s, 0.35 m / 0.25 s, peak 15.8 / 24.4 m/s^2) | still 44 mm; block need unchanged (0.44: 10 mm short, 0.48: exact) | not run |

The whole table was scanned at 5 cm (841 bases each: A best 61.7 mm at (1.25, 0.75), B 136.5 mm at (1.10, 0.80); 24 bases beyond the jet axis, y up to 1.15, are best 118 mm or worse)
and refined at 1 cm around the optima (the rows above). The 5 deg margin is not what blocks it. At z_b 0.44 A is 10.9 mm short, B 50.9 mm; at 0.46 A 1.9-4.2 mm (1 / 2 cm grid), B 22.8 mm.

Reserve option for comparison (IK only; the dryer and the left arm would have to be re-posed and their clearances re-measured): with the jet axis at z 0.75 and the release 25 cm above it at
z 1.00 along the nose, the right arm reaches from the table (z 0.40) without a block: hold 0.90 + 0.10 rise: 40 exact 2 cm cells, best margin 19.7 deg @ (1.21, 0.52) (edge of the range scanned);
hold on the axis 0.75 + 0.25 rise: 13 cells, 18.3 deg @ (1.31, 0.54).

## With a block (exact IK, margin >= 5 deg; 2 cm grid unless stated)

| block / base z | A: exact cells, best arm margin | B / C: exact cells, best arm margin |
|---|---|---|
| 0.07 / 0.470 | 1 (1 cm grid), 7.5 deg @ (1.32, 0.68) | none |
| 0.075 / 0.475 | 4, 11.7 deg @ (1.32, 0.66) | none |
| 0.085 / 0.485 | 9, 12.4 deg @ (1.32, 0.65) | 4, 13.4 deg @ (1.24, 0.73) |
| 0.10 / 0.50 | 6 of 208, 15.2 deg @ (1.31, 0.62) | 6 of 208, 18.9 deg @ (1.25, 0.70) |
| 0.15 / 0.55 | 13 of 208, 22.9 deg @ (1.29, 0.54) | 26 of 208, 27.2 deg @ (1.25, 0.62) |

(Rows 0.07-0.085 are 1 cm grids, 273 / 391 cells; rows 0.10 and 0.15 are 2 cm grids.) B without the tilt (horizontal v, i.e. T3 shifted up) is already feasible at z_b 0.48 (9 cells, 16 deg; the lowest tried; B needs 0.485):
the tilt costs at least 0.005 m of block and, at 0.50, more than halves the window (41 against 19 cells of 1 cm). Windows (arm margin >= 5 deg): A at 0.10 m x 1.27-1.33,
y 0.62-0.66 (a diagonal strip); A at 0.15 m x 1.25-1.33, y 0.54-0.64; B/C at 0.10 m x 1.23-1.25, y 0.70-0.74; B/C at 0.15 m x 1.17-1.29, y 0.60-0.72.

## The four designs, full evaluation (T3 for reference)

| | T3 (committed) | A, 0.10 m | A, 0.15 m | B/C, 0.10 m | B/C, 0.15 m |
|---|---|---|---|---|---|
| base x, y, z (move from T3's 1.25, 0.62, 0.40) | 1.25, 0.62, 0.40 | 1.31, 0.62, 0.50 (+0.06, 0, +0.10) | 1.29, 0.54, 0.55 (+0.04, -0.08, +0.15) | 1.25, 0.70, 0.50 (0, +0.08, +0.10) | 1.25, 0.62, 0.55 (0, 0, +0.15) |
| release point | (1.35, 1.0, 1.10) | (1.35, 1.0, 1.25) | same | same | same |
| release velocity achieved (m/s) | (2.800, 0, 0) | (2.7892, 0, 0.2443) | same | (2.7892, 0, 0.2441) | same |
| speed; elevation vs the nose axis (5.000 deg) | 2.800; - | 2.7999; 5.006 deg, 0.005 deg off | same | 2.7999; 5.002, 0.000 | same |
| IK wrist error max (mm; deg) | 5.9e-5; 4.3e-7 | 6.5e-5; 4.3e-7 | 6.8e-5; 4.2e-7 | 5.5e-5; 4.4e-7 | 5.9e-5; 4.3e-7 |
| contact points error max (mm) | 1.24e-3 | 1.25e-3 | 1.26e-3 | 1.23e-3 | 1.24e-3 |
| fingertips to strip faces (mm) / hand-plane / free-fall hand-plane | 1.750-1.751 / 1.750 / 2.24 | 1.750-1.751 / 1.750 / 2.24 | same | same | same |
| arm joint margin min (deg), where | 27.2 (arm4, home) | 15.2 (arm4, home); 27.8 from the hold | 22.9 (arm4, home); 32.8 | 18.9 (arm6, t 1.22) | 27.2 (arm4, home); 29.9 |
| joint speed max, 200 Hz (rad/s); per joint 1..6 | 11.6; 11.6 7.0 8.0 8.6 10.8 4.2 | 12.4; 11.7 6.9 11.6 12.4 10.9 4.3 | 11.1; 8.7 8.0 10.0 11.1 8.1 3.2 | 17.3; 17.3 8.9 9.4 11.8 16.2 6.4 | 11.5; 11.5 7.8 7.9 9.7 10.8 4.2 |
| joint acceleration max (rad/s^2) | 217 | 706 | 787 | 552 | 355 |
| peak thrust acceleration, 3D (m/s^2) | 12.06 | 14.15 (t 0.10 s) | 14.15 | 12.10 (t 0.16 s) | 12.10 |
| shoulder-wrist max (m of 0.63); elbow above the shoulder-wrist line (min) | 0.589; 3.9 cm | 0.588; 2.6 cm | 0.598; 2.7 cm | 0.592; -0.1 cm | 0.589; 3.9 cm |
| arm to jet axis, min over the motion / at the release (m) | 0.1045 / 0.1045 | 0.0964 / 0.1376 | 0.0964 / 0.1376 | 0.0966 / 0.1376 | 0.0966 / 0.1376 |
| right arm + hand to the dryer (m) | 0.1443 | 0.1443 | 0.1443 | 0.1224 | 0.1224 |
| right arm + hand to the left arm + hand (m) | 0.182 | 0.182 | 0.182 | 0.182 | 0.182 |
| carried plane to the dryer / to the left arm (m) | 0.0296 / 0.0867 | 0.0296 / 0.0867 | same | 0.0517 / 0.138 | same |
| arm beyond link1 above the table top (m); plane flight vs the table (m) | 0.082; 0.409 | 0.182; 0.563 | 0.232; 0.563 | 0.182; 0.563 | 0.232; 0.563 |
| base footprint (x, y; table 0.3-1.7) | 1.15-1.35, 0.585-0.655 | 1.21-1.41, 0.585-0.655 | 1.19-1.39, 0.505-0.575 | 1.15-1.35, 0.665-0.735 | 1.15-1.35, 0.585-0.655 |

Fingertip chord error between the 50 Hz keys (contact points, vertices interpolated linearly): 0.60-0.70 mm, 0.46 mm along the layers' normal (T3: 0.60 / 0.46; the bake's
window is 1.2-3.2 mm from the faces, nominal 1.75): the pinch survives the 50 Hz playback as in T3.

## Jet keep-out (the one miss)

Measured on the arm's faces downstream of the outlet (`jet_axis_distance`), per phase (m):
- T3: reach 0.154, hold 0.154, thrust/release 0.1045, follow-through 0.105, retract 0.109 (relaxed to 0.10).
- A: reach 0.154, hold 0.154 (as T3), **thrust 0.0964** (t 0.90 s, link5 crossing the axis height at y 0.84), follow-through 0.139, **retract 0.0975**; 0.1376 at the release.
- B/C: **reach 0.0966 (t 0.38 s), hold 0.097, thrust 0.097**, follow-through 0.139, **retract 0.0974**; 0.1376 at the release. The S4 rule (0.15) also fails in the hold.

It is link5 (the wrist link) passing the jet's axis height at about 0.157 m in y, fixed by the grip and the height; it does not depend on the base (A: 0.0964 for both bases).
A lateral approach (hold at y 0.97 / 0.95 / 0.92, rest-to-rest to y 1.0 at the release; B on a 0.15 m block) leaves exact windows (19 / 15 / 11 cells of 208) but only lifts
the minimum to 0.0974 because the retract then binds. To pass 0.10 everywhere the keep-out would be relaxed to 0.09 m (the arm is no air solid), or the retract changed too.

## Block, in practice

- The base mesh footprint is 0.20 x 0.07 m (x 1.15-1.35, y 0.585-0.655 for the recommended base), so a block of about 0.24 x 0.11 m, 0.15 m high (top at z 0.556 = base z + 0.006), stands on the table; it
  is not a collider (the arm stays >= 0.23 m above the table, the plane >= 0.56 m).
- `bake_hand.py` takes the table's top from the right base's underside (`pedestal.top_z_m`, lines 792, 931, 935, 1205): with a block it would put the table at 0.556 and refuse the left base;
  it needs a block/table-top option. `gen_throw_motion.py` needs the vertical end velocity (a ~10-line change of `Schedule.carry`, `thrust_acceleration` and a `Throw` field) and its own
  `GLIDE`-like Throw (hold z 1.15, thrust_dz 0.10, end_speed 2.8 cos 5, base (1.25, 0.62, 0.55)); `--base 1.25 0.62 0.55` already moves the base.
- Release x: the base x follows the hold/release x one for one (the study is translation invariant in x); the release x 1.2-1.5 window is thus free as far as the arm is concerned (table edge at 1.7).

## Not checked / limits

- No simulation: the shell-only validation of the new thrust profile (creases at 1 ms), the coupled run, and the plane's early exposure to the jet were not run. In A the plane is
  held on the axis (tail 3 cm from the nozzle) and rises 0.25 m through the plume's edge in the thrust; in B/C it is held 0.15 m above the axis and the carried plane is 5.2 cm from the dryer.
- The URDF's arm velocity entries (1 rad/s) are placeholders (S4 doc), so "within the arm's limits" cannot be tested against a real figure; the speeds are given against T3's accepted 11.4-11.6 rad/s
  (S4: 7.5). The hand's joint margin stays S4's grip (thumb_IP 1.15 deg); only the arm's six joints carry the >= 5 deg margin.
- The retract (T3's: 18.7 cm past the follow-through, then back) is what binds at t 1.12-1.14 s without a block; it is not the cause of the block (up to the release alone 27-34 mm short).
- Clearances use the render meshes against the baked left meshes, not the bake's decimated right collider (agreement with the bake on T3: 0.1443 vs 0.1445 m).
- The claude.ai Gmail / Google Calendar / Google Drive connectors need authorization (claude.ai connector settings); unrelated to this study.
