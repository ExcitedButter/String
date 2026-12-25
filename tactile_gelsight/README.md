# Tactile scenes with a handheld GelSight-type sensor: PushT, Rope, Motherboard

Three bimanual touch scenes after the tasks of the ACTS / React data (https://acts-anon.github.io/), simulated with the
String_World FEM solver. A Unitree G1 with the repository's Sharpa hands holds one handheld GelSight-type sensor in each
hand; the human hands of the original recordings are replaced by the robot's.

    ./run_all.sh pusht rope board      # scenes.py -> cs_run -> read_run.py, one scene after another (about 25 min in all)
    python make_clip.py pusht rope board          # render.py (four views) + the tactile images and forces -> out/<scene>/<scene>.mp4

Python: the solver's environment (`String_World_Solver/env`). Nothing under `String_World_Solver/` is changed. The robot
is drawn with `audio_signal/robot/g1viz.py`.

## Where the tactile reading comes from

Everything tactile is read from the solver's own state and the run's own parameters:

- **The gel pad is a body of the solver.** 18 x 18 x 3 mm, a shallow dome (0.5 mm), stable neo-Hookean, E 0.15 MPa,
  nu 0.45, 1050 kg/m3. Its back face is bonded to the sensor window: a Dirichlet set that follows the scripted sensor pose.
  Its face touches the object through the solver's contact with friction (gel 1.0, table 0.25).
- **The tactile image** is drawn from the solved positions of the pad's face nodes: their displacement along the pad
  normal is the indentation map. Its look is fitted to the real tactile frames on the ACTS page: the background is the
  real untouched-gel frame of each sensor (`ref/bg_L.png`, `ref/bg_R.png`, the median of one clip), and a slope of the
  indentation changes the colour the way it does there (falling away toward the lower left: red; right: green; top: blue;
  at most 90 of 255 levels, `gel.LIGHTS`, `AMP`, `SLOPE0`). The gains were set by eye against those frames.
- **The force** on the sensor window is the sum of the elastic nodal forces of the solved pad on its bonded nodes, with
  the solver's energy (`src/fem/elastic_models.cuh`, SNH) and the material read from the run's `resolved_config.json`.
  Normal and shear components both come out.

Force against indentation of this pad on a fixed flat plate (`scenes.py calib`; this run used the linear solver at `rel_tol` 1e-5 with `rigid_coarse` on, the scenes use 1e-4 and off):

| Press, mm | 0.1 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Normal force, N | 0.67 | 2.85 | 6.19 | 10.26 | 14.75 | 19.56 | 24.66 | 30.03 |
| Contact area, mm2 | 85 | 187 | 287 | 324 | 324 | 324 | 324 | 324 |

The press depths of the scenes were chosen from this curve to land in the 1 to 5 N range of the ACTS recordings.

## The scenes

| Scene | Object in the solver | What happens | Result |
| --- | --- | --- | --- |
| `pusht` | the T: a stiff tet body (88 g) on the table | both pads press on its top across its edges (0.32 mm; left over the inner corner of bar and stem, right half over the stem's edge) and carry it by friction to the outlined pose | T ends 54.2, 34.1 mm and 34.7 deg from its start (goal 55, 35 mm, 35 deg); normal force 3.3 / 3.7 N, shear up to 1.9 / 2.2 N; the T's edges cross both tactile images |
| `rope` | a twisted three-strand rope, 16 mm across, 300 mm long: a soft tet rod (E 3 MPa) | the left pad holds it down, the right pad presses near the other end and drags it forward in an arc | the rope turns about the held point, its right end moves 25 mm left and 101 mm forward; both pads keep contact to the end; the strands show as diagonal ridges; normal force 4.8 / 5.1 N, the right one falls to 0.5 N as the rope rolls under the pad |
| `board` | a fixed board (triangle collider) with parts | each pad visits three parts, presses, slides 4 mm on two of them, lifts | left: memory slot walls, heat-sink fins, capacitors; right: chip corner, 2 x 6 pin header, port frame; each is readable in the image; normal force 2.1 to 7.3 N |

Per scene `out/<scene>/`: `<scene>.mp4` (robot view, top view, two wrist cameras, two tactile images, force traces) and
`tactile.npz` (`t`, `height_L/R` [frames, nx+1, ny+1] m, `shear_L/R` in-plane displacement of the face nodes,
`force_L/R` [frames, 3] N in the pad frame with z the normal, object states). 50 frames per second.

## The sensor as drawn

`hardware.py`, a rough model after the device on the ACTS page: a sensor module (grey housing, white band, red LED ring,
black base with the gel at the tip) hung under a bar, a grip at one end of the bar, two tracking balls, a small wrist
camera on the bar looking past the module at the contact. It is not simulated; only the gel is. The hand wraps the grip
with `g1viz.plan_grasp` and follows it by inverse kinematics (largest distance of a hand from its grip over the three
clips: 3.4 mm, PushT left; 0 elsewhere).

## Limits

- The motions are scripted, open loop; there is no policy and the robot is not a body of the solver.
- The round rope rolls under a pad that drags it sideways, as a real one does; with a softer rope (0.6 MPa) or a slick
  table it rolled out from under the pads. The run shown uses a rope stiff enough in torsion to stay, so it pivots more
  than it bends.
- The force is not cross-checked against the solver's contact multipliers (they are not saved), and nothing is compared
  with a real GelSight. The image is fitted by eye to a few real frames, not a calibrated optical model; no markers.
- Solver settings that mattered: contact offset `d_hat` 10 um (at 200 um the pad's face nodes sat anywhere inside the
  offset band and the image showed it); the solver numbers prescribed vertices last (`gel.run_order` restores the order);
  two solver processes on one GPU slow each other about 20 times; a pad against a free body costs about 0.2 s a step
  (PushT and Rope use 0.5 and 0.4 mm pad cells, the board 0.3 mm).
- If a quantity cannot be had from the solver, the plan is to take its definition from Sharpa's MuJoCo model
  (pad `solref`, friction; see `tactile_mujoco/` on the `tactile` branch). Nothing of that was needed so far.

## Compared with the ACTS recordings

Read from three long clips and the force traces on https://acts-anon.github.io/ (the dataset is not released). The page in `page/` shows the clips one above the other; the ACTS clips are not kept in this repository.

| | ACTS / React (real) | Here |
| --- | --- | --- |
| Streams | scene, two wrist cameras, two tactile images, 15 fps | the same five, plus robot view and force plot, 25 fps |
| Tactile image, no contact | uneven: bright centre, yellow top edge, green right edge, specks | the real untouched-gel frame |
| Tactile image, in contact | faint lines and soft stripes | same colours and strength, fitted by eye; simpler shapes |
| PushT contact | the T's edge crosses the pad | the same: left pad over the inner corner, right pad over the stem's edge |
| Rope | thick rope, wider than the sensor, bends into curves | 16 mm rope, stays nearly straight and pivots |
| Motherboard | real, densely populated board | seven kinds of part on a flat board |
| Normal force | from the tactile image, 0 to 5.3 N, in steps | from the gel's stress, typically 2 to 5 N, one press at 7.3 N |
| Making contact | 0 to 2.6 N over about 0.4 s | 90% of the hold force within 0.04 to 0.12 s |
