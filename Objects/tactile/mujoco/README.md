> **Integrated paths:** task scenes/reports live here; `tm.py`, `tacmap.py`,
> `pinch.py`, sensor assets and verification live in
> `String_World_Solver/Tactile/mujoco/`. From this directory, source `env.sh`.
> Set `SW_SHARPA_WAVE` to the external `wave_01` package and `SW_PY` to a compatible
> Python before sourcing. New results go to `$SW_OUT/tactile/mujoco/out/`.
> `python report.py --archived` reads the committed historical summaries instead.
> The local `.venv` mentioned below describes the original author's environment.

# Tactile sensing for the Sharpa Wave hand in MuJoCo: ten force scenes

Ten short MuJoCo scenes in which the Sharpa Wave hand touches something and the contact force matters, each with the
fingertip tactile images a Tacmap sensor would give (Su et al., arXiv:2602.21625; Sharpa's own MuJoCo version of Tacmap
is described in the paper but not released, so this is an independent implementation). One clip per scene in
`out/<scene>/<scene>.mp4`.

    source env.sh                          # headless EGL rendering, thread limits, $PY
    $PY -I scenes.py all                   # or one scene name; about 8 min for all ten on a busy node
    $PY -I ../../../String_World_Solver/Tactile/mujoco/tests/verify.py                 # registration, press test, mj_ray cross-check, negative controls (about 3 min)
    $PY -I report.py                       # new results under $SW_OUT/tactile/mujoco/out/
    $PY -I report.py --archived            # committed results shown below

Own virtualenv in `.venv` (mujoco 4.0.1, numpy, scipy, matplotlib, imageio). Physics and rays run on the CPU; the GPU is
used only for off-screen rendering through EGL.

## Layout

| Path | Content |
| --- | --- |
| `String_World_Solver/Tactile/mujoco/tm.py` | the hand model, the Tacmap sensor for MuJoCo, contact-force readout, the recorder |
| `String_World_Solver/Tactile/mujoco/tacmap.py` | Sharpa's sensor maps, quantisation and blur (copied from the String_World tactile work) |
| `String_World_Solver/Tactile/mujoco/pinch.py` | thumb-index pinch poses by inverse kinematics |
| `scenes.py` | the ten scenes |
| `viz.py` | the clip compositor |
| `String_World_Solver/Tactile/mujoco/tests/verify.py` | the checks reported below; new validation output goes under `$SW_OUT/validation/tactile_mujoco/` |
| `String_World_Solver/Tactile/mujoco/assets/sharpa/` | Sharpa's sensor maps (Apache 2.0, licence included) |
| `out/<scene>/` | `<scene>.mp4`, `tacmap.npz`, `<scene>.xml` (the compiled scene), `summary.json` |
| `out/verify.log`, `out/verify.json`, `out/results_table.md` | test output and the table |

`tacmap.npz`: `deform` (steps, 5, 240, 240) uint8, `depth_mm`, `force_normal_N`, `force_tangential_N`,
`mj_penetration_mm`, `n_contacts` (all steps x 5 fingertips: thumb, index, middle, ring, pinky), `time_s`, `extra` (the
scene's own signal, e.g. cap angle), `valid`. Recorded at 50 Hz (button: 100 Hz).

## How the sensor works here

- **Hand**: Sharpa's official float-base right hand (`wave_01/sharpa_wave_float_base_urdf_usd`), 6 base and 22 finger
  position actuators, finger gains as shipped.
- **Pads**: the MJCF names the older pad meshes (`elastomer_HB1_*.STL`), which Sharpa's sensor maps do not lie on
  (0.83 mm median for the fingers, 1.2 mm for the thumb). The finger pads are replaced by `elastomer.STL`, which the map
  lies on. No mesh in Sharpa's repository matches the thumb map, so the thumb pad is the convex hull of the map itself,
  4 mm thick.
- **Rays**: at each recorded step, each pixel's point and normal are carried by the pad geom's world pose; a ray goes
  along the inward normal; the pixel reads the distance at which the ray leaves the object, and zero if it starts outside
  it. Objects are MuJoCo primitives (box, sphere, capsule, cylinder), intersected in closed form. Sharpa's quantisation
  and 9 x 9 blur follow.
- **Depth comes from MuJoCo's soft contact**: the pad's `solref="0.06 0.9"` (Sharpa's value) lets objects sink in.
- **Force** is read separately from `mj_contactForce` on each pad geom (normal and tangential), as the reference.

Changes to Sharpa's model, all in `tm.py`: the two pad meshes above; the base's three rotation actuators stiffened from
10 to 600 N m/rad (at 10 the hand tips over under a few newtons at a fingertip; the base stands in for an arm).

## The scenes

Hand motions are scripted keyframes, not a learned policy.

| Scene | What happens |
| --- | --- |
| [push_t_centred](#push_t_centred) | The index pad pushes the middle of the T's bar; it slides straight. The T moves in the plane against viscous resistance, as in the usual Push-T. |
| [push_t_off_centre](#push_t_off_centre) | The same push 34 mm off the middle; the T turns 55 degrees and the contact moves across the pad. |
| [cap_unscrew](#cap_unscrew) | The index pushes one wing of a seated cap. It holds 0.03 N m for the first 15 degrees, then runs free: the force peaks and drops. |
| [cap_tighten](#cap_tighten) | The cap runs on its thread until it seats at 34 degrees; the force on the pad jumps. |
| [pipette_first_stop](#pipette_first_stop) | The thumb presses a plunger against a soft spring (110 N/m) and stops at 9.8 mm, just before the first stop. |
| [pipette_second_stop](#pipette_second_stop) | The same press carried to 12.8 mm: at 10 mm a second spring (900 N/m) engages and the force triples. |
| [button_click](#button_click) | The index presses a key on a snap dome: resistance builds to 0.9 N, collapses to 0.3 N (the click), then the key bottoms out. |
| [lace_pull](#lace_pull) | Thumb and index take the free end of a lace and pull it up against a 110 N/m spring behind the eyelet; at about 1 N the lace slips out of the pinch. |
| [rope_twirl](#rope_twirl) | A rope with a 20 g bob, pinched at its top; the hand circles at 1.25 Hz and the rope swings out to 45 mm. |
| [pinch_slip](#pinch_slip) | A 100 g plate is pinched and lifted 28 mm, then the grip opens slowly until the plate slides out. |

## Individual task entries

Source: wx83's tactile/MuJoCo work. Each section below is a separate task entry
in the shared [scenes.py](scenes.py) dispatcher, with its exact `SCENES` ID.
The scene function constructs its configuration; `out/<id>/<id>.xml` records
the compiled historical scene, not a separate task implementation.

From the repository root, after setting `SW_PY` and `SW_SHARPA_WAVE` to available
dependencies, run one selected task with:

```sh
(
  cd Objects/tactile/mujoco
  source env.sh
  "$PY" -I scenes.py button_click  # replace with any ID below
  "$PY" -I report.py
)
```

The scene's new XML, `tacmap.npz`, `summary.json` and clip live under
`$SW_OUT/tactile/mujoco/out/<id>/`. All tasks share the sensor checks and
[model limits](#what-does-not-hold-and-limits) below. The observations in the
per-task entries specify what to inspect, not new pass/fail results. Scene
coordinates use metres, forces newtons, and angles radians in code.

### push_t_centred

Run `"$PY" -I scenes.py push_t_centred`. Source: `push_t()` with zero lateral
offset. Check straight sliding and contact staying near the centre of the pad
against T position/angle and the Tacmap. The planar viscous resistance is part
of the scripted scene model.

### push_t_off_centre

Run `"$PY" -I scenes.py push_t_off_centre`. Source: `push_t()` with 0.034 m
lateral offset. Compare T rotation and contact movement across the pad with the
centred task. The reported 55-degree turn is historical evidence.

### cap_unscrew

Run `"$PY" -I scenes.py cap_unscrew`. Source: `cap(tighten=False)` through its
dispatcher entry. Inspect the force peak and drop against cap angle as the wing
breaks free. The resistance is a scripted torque model and the cap is winged.

### cap_tighten

Run `"$PY" -I scenes.py cap_tighten`. Source: `cap(tighten=True)` through its
dispatcher entry. Inspect the force increase when the cap reaches its angular
seat. This is a position-driven finger motion, not a force-triggered controller.

### pipette_first_stop

Run `"$PY" -I scenes.py pipette_first_stop`. Source: `pipette()` with travel
0.0098 m. Inspect plunger travel and thumb force before the stiff second spring
engages. The task models plunger mechanics, not liquid transfer.

### pipette_second_stop

Run `"$PY" -I scenes.py pipette_second_stop`. Source: `pipette()` with travel
0.0128 m. Compare the force rise past 0.010 m with the first-stop task. The
additional spring is applied by the scene script, and stopping uses travel.

### button_click

Run `"$PY" -I scenes.py button_click`. Source: `button()`. Inspect key travel,
the force build-up/drop and the pad image around the modelled click. The snap
dome force is scripted; the historical Tacmap nearly saturates in this scene.

### lace_pull

Run `"$PY" -I scenes.py lace_pull`. Source: `lace()`. Inspect the lace motion,
thumb/index forces and slip as it is pulled against the spring. This task pulls
a lace tight; it does not tie a knot and uses an initial weld during grasp setup.

### rope_twirl

Run `"$PY" -I scenes.py rope_twirl`. Source: `rope()`. Inspect rope/bob motion
and thumb/index forces during the scripted circular hand trajectory. The setup
uses an initial weld and a weighted rope; early transient contact is retained.

### pinch_slip

Run `"$PY" -I scenes.py pinch_slip`. Source: `slip()`. Inspect the plate height,
normal/tangential forces and slip as the grip opens. Tacmap reports normal
indentation; it does not directly sense shear.

## Results

These are the imported branch's historical measurements; the directory migration
did not rerun the ten scenes or their physical checks.

| Scene | Fingertip | Peak normal force, N | Peak tangential, N | Peak Tacmap depth, mm | Peak level | Corr(depth, normal force) | Max abs(depth - MuJoCo penetration), mm | Frames: map without contact / contact without map |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| push_t_centred | index | 4.91 | 2.95 | 0.83 | 110 | 0.95 | 0.008 | 0 / 0 |
| push_t_off_centre | index | 2.93 | 1.74 | 0.83 | 110 | 0.94 | 0.008 | 0 / 6 (max 0.05 N) |
| cap_unscrew | index | 1.97 | 1.18 | 0.34 | 66 | 0.93 | 0.008 | 0 / 32 (max 0.38 N) |
| cap_tighten | index | 2.54 | 1.52 | 0.30 | 57 | 0.88 | 0.007 | 0 / 6 (max 0.33 N) |
| pipette_first_stop | thumb | 1.36 | 0.77 | 0.74 | 107 | 0.81 | 0.001 | 0 / 0 |
| pipette_second_stop | thumb | 4.08 | 2.88 | 0.97 | 115 | 0.95 | 0.001 | 0 / 0 |
| button_click | index | 0.83 | 0.10 | 5.10 | 252 | 0.97 | 0.015 | 0 / 0 |
| lace_pull | thumb | 0.71 | 0.58 | 0.48 | 94 | 0.51 | 0.002 | 0 / 0 |
| lace_pull | index | 0.83 | 0.83 | 0.42 | 81 | 0.81 | 0.003 | 0 / 0 |
| rope_twirl | thumb | 0.49 | 0.38 | 0.29 | 56 | 0.99 | 0.001 | 0 / 0 |
| rope_twirl | index | 0.58 | 0.40 | 1.07 | 118 | 0.85 | 0.004 | 0 / 2 (max 0.14 N) |
| pinch_slip | thumb | 2.90 | 2.57 | 0.83 | 110 | 0.90 | 0.004 | 0 / 0 |
| pinch_slip | index | 1.69 | 1.61 | 0.58 | 102 | 0.69 | 0.012 | 0 / 0 |

Reading the table:

- **Tacmap depth equals MuJoCo's contact penetration** in every scene, to 0.015 mm or better over all contact frames.
- **A non-zero map never occurs without a contact** on that pad (first number of the last column is 0 everywhere).
- **A contact sometimes occurs without a map** (cap scenes, 32 and 6 frames, up to 0.38 N): the object touches the pad's
  collision hull outside the area the sensor map covers, here the pad's edge on the cap's wing.
- **Depth follows force within a scene** (correlation 0.8 to 0.99 for eleven of thirteen rows). The two low ones are pinches
  in which the grip force is nearly constant while the load changes tangentially (lace thumb 0.51, slip index 0.69):
  Tacmap measures indentation along the normal and does not see shear.
- The rope's index peak of 1.07 mm is a transient in the first 0.1 s, while the rope still hangs from its hook; during the
  twirl it reads 0.25 to 0.33 mm.

## Verification (`tests/verify.py`, all 22 checks pass)

| Check | Result |
| --- | --- |
| Sensor map on the collision hull of its pad, hand bent and displaced | fingers: median 0.0014 mm, 95% under 0.015, max 0.035 mm; thumb: median 0.0000, max 0.003 mm |
| MuJoCo's own ray on the pad mesh, cast from 1 mm outside each pixel, returns 1.000 +- 0.02 mm | fingers 100% of sampled pixels, thumb 98.7% |
| Press test, 5 mm ball on the index pad, 0.1 to 2 N: contact force against commanded force | equal (0.000 N) |
| Same: Tacmap peak depth against MuJoCo penetration | largest difference 0.0003 mm over 0.33 to 3.37 mm |
| Same: depth against force | monotone: 0.33, 0.59, 0.87, 1.69, 2.53, 3.37 mm at 0.1, 0.25, 0.5, 1, 1.5, 2 N |
| Press test, 2 mm cylinder, 0.1 to 2 N | force equal within 0.007 N; depth within 0.001 mm of penetration; monotone 0.18 to 1.69 mm |
| Closed-form rays against `mj_ray` with Sharpa's two-pass inside test, every 5th pixel | 0.00000 mm |
| Pads with no contact; probe 1 mm clear of the pad | read zero |

For 73 to 78% of the pixels the pad is the first part of the hand along the pixel's ray; the others sit behind the rim
of the fingertip shell, which an object reaches first.

## What does not hold, and limits

- **Depth per newton is not a property of the pad in MuJoCo.** The soft contact is defined in acceleration space, so its
  stiffness scales with the effective mass of the bodies in contact. The same pad gives 0.17 mm/N pushing the T,
  1.7 mm/N against a 50 g probe and about 6 mm/N on the button. Depth tracks force within a scene and cannot be compared
  across scenes. Sharpa's Isaac Lab version uses a compliant-contact stiffness in N/m and does not have this property.
- **The pad is soft with Sharpa's setting**: a 5 mm ball is through it (4.6 mm) at about 2.7 N. The button scene nearly
  saturates the image (level 252 of 255) at 0.83 N.
- **Depth lags fast force changes.** The contact has a 60 ms time constant with strong damping; in an early version of
  Push-T with stick-slip on the table, force and depth were uncorrelated. Scenes are therefore slow, and moving parts are
  damped.
- **Per-scene modelling choices**: joint armature of 0.05 kg on the plunger and the key and 0.002 kg m2 on the cap
  (without it they are too light for the contact and the joint friction to act on); rope and lace links carry their own
  stiffer contact setting (`solref 0.012`, priority over the pad's), since a 1.5 g link sinks through the pad otherwise;
  pad friction lowered from 1.0 to 0.6 in the Push-T and cap scenes.
- **Substitution**: the cap is a winged cap pushed by one finger. Turning a round or square cap in a thumb-index pinch
  was tried first: with Sharpa's finger gains the index holds about 2 N, the pads slide round the cap and let go before
  it breaks loose.
- **Shoelace**: only pulling the lace tight. Tying a knot is beyond a scripted two-finger pinch and was not attempted.
- **Scripted helpers**: the cap's friction torque, the pipette's second spring and the button's dome force are applied by
  the scene script as functions of the joint position; the lace and rope ends are held by a weld until the fingers close.
  The pipette and button presses stop on the measured travel, not on touch.
- Only primitive geoms are sensed (no mesh objects). The thumb pad is a hull of the sensor map, not Sharpa's part.
- Not compared with Sharpa's Isaac Lab Tacmap or with real sensor data.
