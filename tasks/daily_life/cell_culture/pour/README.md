# pipette_pour: the pipette sequence's pour, re-simulated

**Task ID:** `pipette_pour` · **Maintainer:** ZiXuanVickyLu · **Backend:** Warp MPM
(`String_World/solvers/MPM`, pinned) with
[MPM extensions](../../../../String_World/solvers/MPM/extensions/README.md) (surface tension,
cup and cone colliders) · **Renderer:** [Rendering/harness/pipette](../../../../Rendering/harness/pipette/README.md)

The pipette object (`tasks/daily_life/cell_culture`, asset `bomex250_guided_release_v6`) is a
recorded 96.8 s robot run. Around 70 to 77 s the left hand tilts a 50 mL tube to
105 degrees over a BOMEX 250 mL beaker and pours about 39 mL of water. The tube then
knocks the beaker, which rocks by up to 16 degrees, and the hand withdraws. This task
re-simulates that water with surface tension and glass adhesion. It changes nothing
else: the bodies follow their recorded poses, the 900-frame display keeps its timing,
and the object's records and original water track (`replay/animation/o0024`) stay
as they are.

## Files

| Path | Role |
| --- | --- |
| `run_pipette.py` | Scene: the water in the tube, the three colliders (tube and beaker as cups, the tip as a cone) driven by the recorded poses, the aspiration sink, and the saving of particles and collider poses. |
| `mesh_pipette.py` | Water surfaces (splat, Gaussian, marching cubes at the volume-matched level) for the display frames the run covers, in a replay folder (`--root`) that links everything else to `tasks/daily_life/cell_culture/replay`. |
| `run.sh` | The stages `simulate` and `mesh` with the published settings. |
| `configs/pour.json` | The exact arguments of each stage and the recorded summary values. |
| `render_presets/closeup_16x9.json` | Camera, exposure, water colour, backdrop and frames of the close-up. |
| `out/run/` | The reference run's `run.json` (setup and summary) and `log.csv` (per source frame timing and counts), to compare a re-run with. |

## Inputs and frames

- `tasks/daily_life/cell_culture/replay` from the object payload (`python tasks/fetch_assets.py cell_culture`):
  `native_sources/scene.npz` and `scene.json` (body poses at 30 Hz of the native clock,
  collision geometry), `frames.json` (the 900-frame display and its source frames),
  `objects.json`, `materials.json`, `rendering/rig-*.blend` (Lab materials).
- The aspiration record, Event `edd4231d` in `../experience/events/`. Nothing is
  aspirated inside the pour window. The Event is read, not changed.
- Units are SI. Positions are in the replay's world frame (z up, the table at z = 0).
  Source frame `k` is `k / 30` s of the run clock. The run saves source frames 1829 to
  2489, which the display shows as frames 678 to 846; the pour itself is display frames
  726 to 840.

## Model

Water: `run_mpm.WATER` (Tait, K = 4e5 Pa, gamma 7, FLIP 0.8 from 62 s), 1.25 mm cells,
8 particles per cell, 160,344 particles (39.15 mL), dt = 20.8 us. Surface tension is
0.072 N/m. The beaker's contact angle is modelled as 50 degrees, which matches the
30 degree glass meniscus at this resolution (extension gate C5); the tube's is 90. The
run starts at 61 s with the water at rest in the upright tube (it stands still in its
rack until 62.5 s) and ends at 83 s. Every source frame is saved.

## Commands

From the repository root, with the MPM environment (`SW_PY`: Warp 1.16, PyTorch, SciPy,
scikit-image) and, for rendering, Blender 4.5:

```sh
source String_World/env.sh
python tasks/fetch_assets.py cell_culture              # the object's replay payload

# simulate (about 40 min on an RTX 5090), then mesh (under a minute with 12 jobs)
bash tasks/daily_life/cell_culture/pour/run.sh simulate mesh

# render the close-up of the pour (display frames 726 to 840, about 13 s per frame)
blender -b --factory-startup -P Rendering/harness/pipette/render_pipette_closeup.py -- \
    --root $SW_OUT/cell_culture/pour/root --frames 726:840 --width 1920 --height 1080 \
    --samples 256 --device GPU --water dyed --water-color 0.10,0.55,0.90 --exposure -2 \
    --backdrop 0.26,0.215,0.17 --camera=-0.09,-0.257,0.328 --target=-0.09,0.77,0.11 \
    --round-heel 1.2 --ground-drop 0.1 --output $SW_OUT/cell_culture/pour/closeup
```

Outputs go to `$SW_OUT/cell_culture/pour/` (`run/`, `root/`, `closeup/`). The root also
works with `Rendering/harness/replay/blender_replay.py cell_culture --root $SW_OUT/cell_culture/pour/root`
for the Lab view; render only display frames 678 to 846, the ones with rebuilt water.

The only inputs are the scene assets: the pipette replay payload and the aspiration
Event above. The run's particles (1.27 GB) are not kept; `simulate` regenerates them.

## Checks

The task launcher writes `comparison.json` with an independent
[container check](containment.py). It covers 661 native states for this
variant and 920 saves for [the robot pouring variant](../../water_pour/README.md#inspect-both-moving-containers).
Inspect the initial overlap and later maximum for each cup separately
from the number of particle exits below the rim. The original initialization
and the force calculation are unchanged.

- Solver extension gates: `python String_World/solvers/MPM/extensions/check_tension.py`
  (all PASS).
- Run: `out/run/run.json` summary. All 160,344 particles live, none removed, 39.12 mL in
  the beaker at 83 s, 0.03 mL elsewhere.
- Mesh: `run.sh mesh` on the reference run wrote 169 surfaces, all at 0.5 mm (`--max-cells` above the largest grid, so the look does not
  change between frames), each within 0.4 % of the particles' volume.
- Reproduction: a re-run is not bit-identical. The GPU's atomic sums change order from
  run to run, so after 0.5 s particles differ by up to 0.13 mm (99th percentile
  0.01 mm). That is the same for the original script run twice, and the splash's detail
  diverges further over the 22 s. Compare a re-run with `out/run/run.json` by its
  summary (water in the beaker, live particles), not particle by particle.

## Limits

- The bodies are kinematic. The recorded poses drive the colliders, and the water does
  not push back on the tube or the beaker. The knock and its slosh come from the
  recorded motion.
- No air phase. The 1.25 mm cells do not resolve the viscous layer of a thin film, so
  the film loses less energy than real water's, and the splash up the beaker wall
  (2 to 4.5 cm) may be somewhat high.
- At 1.25 mm cells the capillary length is about two cells. A falling sheet thinner
  than a cell tears into holes, and the run's walls hold the water about a cell off the
  glass, so a surface meshed from the particles shows a thin gap at the glass, and the
  level fitted per frame flickers slightly.
- The display steps 1 to 4 source frames per frame, as the original replay does; the
  water follows that timing.
- This is a visual re-simulation. Its acceptance is the gates above, not a comparison
  with measured water.
