# Tactile tasks

A tactile sensor measures touch. The [sensor models](../String_World/sensors/tactile/README.md)
share maps and geometric conventions. Each backend uses a different source of force.

- [FEM harp sensing](daily_life/harp/tactile/README.md) reconstructs elastic normal forces from a completed run.
- [Seven FEM string probes](daily_life/harp/tactile/probes/README.md) isolate tension, diameter, count, contact, vibration, loudness and slip.
- [Ten MuJoCo scenes](#the-scenes) use the Wave hand and direct contact-force readout.

## Run a MuJoCo task

Use Python 3.12 and `uv` from the checkout root. These commands install a
dedicated environment, check the solver and hand model, simulate a switch
press and compare its recording with the saved arrays.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py button_press --setup
python3 -B tasks/run.py button_press --check
python3 -B tasks/run.py button_press --exact
```

For `rope`, `shoelace` and `cell_culture` include `--variant tactile` in each
command. Use `--prepare` to test the hand registration and the sphere and
cylinder press fixtures. See [sensor verification](#verification).
The model [lock](../String_World/sensors/tactile/backends/mujoco/wave.json)
pins the required meshes and XML as well as the upstream notices. An existing
`SW_SHARPA_WAVE` must point to the matching `wave_01` tree.

Read `comparison.json` and `receipt.json` in the printed directory. For each
scene, `<task>/tactile/out/<scene>/` contains the sensor arrays, the numeric
summary, the XML, sampled joint and mocap states in `states.npz` and display
settings in `view.json`. The [diagnostic tools](../Rendering/harness/tactile/README.md)
work separately. The archived results retain their original files.

Each fresh scene also writes `timing.json`. `control_and_step` times each
controller call and MuJoCo step together. `sensing` measures one reading,
including the contact map, forces and state copies. `combined` sums the
steps in a sampling period and its reading. Compare `over_budget`,
`p99_ms` and `worst_ms` with `budget_ms` at the scene's actual sampling
rate. `rtf` divides simulated time by the total combined time and excludes
setup and serialization. Timing varies by machine and is independent of
the exact array comparison. Hardware and communication delays are outside
this measurement.

### Select individual scenes

After setup, these lower-level commands share an output directory. Use a
fresh `SW_OUT` when repeating a run. The launcher above handles this separation
and the historical comparison automatically.

```sh
export PY="$SW_OUT/envs/touch/bin/python"
export SW_SHARPA_WAVE="$SW_OUT/dependencies/sharpa-urdf-usd-xml/wave_01"
export SW_OUT="$SW_OUT/touch-experiment"
"$PY" -B tasks/tactile.py button_click
"$PY" -B String_World/sensors/tactile/backends/mujoco/tests/verify.py
```

Use `all` in place of `button_click` to run every scene. The three MuJoCo
versions used for replay, control and tactile tasks need separate environments.
For example, the peak normal force in a button comparison was 0.834 N with
MuJoCo 4.0.1 and 0.43 N with 3.7.0.

## Layout

| Source | Role |
| --- | --- |
| [tm.py](../String_World/sensors/tactile/backends/mujoco/tm.py) | Hand registration, MuJoCo contacts and numerical recorder |
| [tacmap.py](../String_World/sensors/tactile/tacmap.py) | Sensor maps, quantisation and blur |
| [pinch.py](../String_Agent/harness/manipulation/pinch.py) | Thumb and index inverse kinematics |
| [tactile.py](tactile.py) | Dispatch a scene owned by a task |
| [check_tactile.py](check_tactile.py) | Check clocks, active contacts and sample differences |
| [Shared Sharpa maps](../String_World/sensors/tactile/assets/sharpa/) | Sensor geometry and license |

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
  it. The scene objects are MuJoCo primitives (box, sphere, capsule, cylinder), intersected in closed form. Sharpa's quantisation
  and 9 x 9 blur follow.
- **Depth comes from MuJoCo's soft contact**: the pad's `solref="0.06 0.9"` (Sharpa's value) lets objects sink in.
- **Force** is read separately from `mj_contactForce` on each pad geom (normal and tangential), as the reference.

Changes to Sharpa's model, all in `tm.py`: the two pad meshes above; the base's three rotation actuators stiffened from
10 to 600 N m/rad (at 10 the hand tips over under a few newtons at a fingertip; the base stands in for an arm).

## The scenes

The [dispatcher](tactile.py) selects a scene by ID. Each section
links to its implementation. The hand follows scripted keyframes. Forces are
in newtons, distances in metres and angles in radians in the scene code.
Rebuild from the source with your local Wave model. The archived XML retains
the paths of the original run.

### push_t_centred

Run `"$PY" -B tasks/tactile.py push_t_centred`.
The [index finger](daily_life/tactile/push_t/tactile/scene.py) pushes the middle of
the T against planar viscous resistance. Check that the T slides straight
and that contact stays near the centre of the pad.

### push_t_off_centre

Run `"$PY" -B tasks/tactile.py push_t_off_centre`.
The [same push](daily_life/tactile/push_t/tactile/scene.py) is offset by 34 mm.
Compare the contact location and T orientation with the centred run. The
archived trajectory shows a 55-degree turn.

### cap_unscrew

Run `"$PY" -B tasks/tactile.py cap_unscrew`.
The [cap model](daily_life/tactile/screw_cap/tactile/scene.py) resists the index
finger with 0.03 N m through the first 15 degrees. Compare the force peak
and subsequent drop with the angle where the wing breaks free.

### cap_tighten

Run `"$PY" -B tasks/tactile.py cap_tighten`.
The [cap](daily_life/tactile/screw_cap/tactile/scene.py) seats at 34 degrees.
Inspect the force increase at the stop. The finger follows a position target.

### pipette_first_stop

Run `"$PY" -B tasks/tactile.py pipette_first_stop`.
The [plunger model](daily_life/cell_culture/tactile/scene.py) stops at 9.8 mm.
Compare thumb force with compression of the 110 N/m spring. Only the dry
mechanics of the hand and plunger are simulated here.

### pipette_second_stop

Run `"$PY" -B tasks/tactile.py pipette_second_stop`.
The [second trace](daily_life/cell_culture/tactile/scene.py) reaches 12.8 mm.
Compare it with the first trace where the second spring engages at 10 mm.

### button_click

Run `"$PY" -B tasks/tactile.py button_click`.
The [button](daily_life/tactile/button_press/tactile/scene.py) has a scripted snap
dome. Inspect the force dropping from 0.9 to 0.3 N at the click and the pad
image as the key bottoms out. The archived map almost saturates.

### lace_pull

Run `"$PY" -B tasks/tactile.py lace_pull`.
An initial weld sets up a [thumb and index grasp](daily_life/shoelace/tactile/scene.py).
The hand pulls against a 110 N/m spring. Watch the lace slip near 1 N.
The [shoelace task](daily_life/shoelace/README.md) has the separate tying replay.

### rope_twirl

Run `"$PY" -B tasks/tactile.py rope_twirl`.
The hand [swings a 20 g bob](daily_life/rope/tactile/scene.py) at 1.25 Hz.
Compare thumb and index forces with the 45 mm swing. The first frames include
the transient from the initial weld and hook.

### pinch_slip

Run `"$PY" -B tasks/tactile.py pinch_slip`.
The hand [lifts a 100 g plate](daily_life/tactile/pinch_slip/tactile/scene.py)
by 28 mm and opens. Compare height and normal and tangential forces as the
plate slips. The map measures indentation. Shear requires a separate readout.

## Results

The [archived results table](../Rendering/harness/tactile/results_table.md) covers ten scenes and
thirteen fingertip traces. To compare a fresh run at the table's precision,
use the environment above and a new external `SW_OUT` directory.

```sh
"$PY" -B tasks/tactile.py all
"$PY" -B Rendering/harness/tactile/report.py > "$SW_OUT/measured.md"
diff -u Rendering/harness/tactile/results_table.md "$SW_OUT/measured.md"
```

The table compares rounded summaries. The launcher also checks the sample clock,
data types, pad registration and every saved array. Use `--exact` to make any
sample difference fail the run. Without it, differences are recorded and shown.

With Python 3.12.3, MuJoCo 4.0.1, NumPy 2.5.2 and SciPy 1.18.1 on Linux,
all 10 scenes passed `--exact` across 2,730 frames. This checks the recorded
arrays at the saved timestamps. It does not calibrate the simulated forces
against hardware. Changes to IK, math libraries or processor may affect the
last bits, so recheck `--exact` on the destination host.

For comparison, with Python 3.11, MuJoCo 4.0.1, NumPy 2.4.6 and SciPy 1.17.1, nine
scenes matched the table at its displayed precision. Seven had matching
arrays throughout. The lace and rope maps differed by up to one level.
In the plate slip scene, the index finger reached 1.76 N normal and
1.76 N tangential, compared with 1.69 N and 1.61 N in the archive.
The maximum per-sample normal force differences were 0.00348 N for
`lace_pull`, 0.00469 N for `rope_twirl` and 1.58740 N for `pinch_slip`.
The latter compares individual times, which can differ more than the peak
forces. Keep the two traces separate when comparing slip timing.

The archived measurements show several effects.

- **Tacmap depth equals MuJoCo's contact penetration** in every scene, to 0.015 mm or better over all contact frames.
- **A non-zero map never occurs without a contact** on that pad (first number of the last column is 0 everywhere).
- **A contact sometimes occurs without a map** (cap scenes, 32 and 6 frames, up to 0.38 N): the object touches the pad's
  collision hull outside the area the sensor map covers, here the pad's edge on the cap's wing.
- **Depth follows force within a scene** (correlation 0.8 to 0.99 for eleven of thirteen rows). The two low ones are pinches
  in which the grip force is nearly constant while the load changes tangentially (lace thumb 0.51, slip index 0.69):
  Tacmap measures indentation along the normal and does not see shear.
- The rope's index peak of 1.07 mm is a transient in the first 0.1 s, while the rope still hangs from its hook; during the
  twirl it reads 0.25 to 0.33 mm.

## Verification

The [22 sensor checks](../String_World/sensors/tactile/backends/mujoco/tests/verify.py) have [archived measurements](../String_World/sensors/tactile/backends/mujoco/tests/reference/verify.json) and a [run log](../String_World/sensors/tactile/backends/mujoco/tests/reference/verify.log).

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
