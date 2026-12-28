<div align="center">

<a href="https://excitedbutter.github.io/STRING_web/"><img src="docs/media/readme/title-card.png" width="865" alt="STRING: A Schema-Thinking Robot Agent That Learns from Embodied Experience in a Multiphysics World. Zhi Cao, Zesen Zhao, Zixuan Lu, Yining Hong (equal contribution), Peihao Li, Yin Yang, Zhuoqing Mao, Chenfanfu Jiang, Li Fei-Fei, Jiajun Wu and Huang Huang (equal advising). University of Michigan, University of Utah, Stanford University, University of California Berkeley, University of Southern California, University of California Los Angeles."></a>

<a href="https://arxiv.org/abs/2611.39251"><img src="docs/media/readme/button-paper.png" height="40" alt="Paper"></a>&nbsp;
<a href="https://excitedbutter.github.io/STRING_web/"><img src="docs/media/readme/button-project.png" height="40" alt="Project page"></a>&nbsp;
<a href="https://excitedbutter.github.io/STRING_web/#film"><img src="docs/media/readme/button-video.png" height="40" alt="Video"></a>&nbsp;
<a href="#citation"><img src="docs/media/readme/button-bibtex.png" height="40" alt="BibTeX"></a>

[Quick start with agent](#quick-start-with-agent) · [Reproduce an example](#reproduce-an-example) · [Browse all 37 tasks](#browse-all-37-tasks) · [Real-time requirements](#real-time-requirements) · [Contribute a task](#how-to-contribute-a-task) · [License](#license-and-provenance) · [Citation](#citation)

</div>

## Overview

STRING watches one human demonstration, rehearses the task in simulation and uses the physical measurements to plan what the robot does.

| Part | What it does | Where to start |
| --- | --- | --- |
| **[STRING World](String_World/README.md)** | Simulates how robots interact with solids, cloth, fluids, grains, strings and air. | [Solvers](String_World/solvers/) · [Sensor models](String_World/sensors/README.md) |
| **[STRING Agent](String_Agent/README.md)** | Plans robot actions and checks the results using motion, contact forces and sensor readings from STRING World. | [Humanoids](String_Agent/harness/humanoid/) · [Robot arms](String_Agent/harness/robot_arm/) |
| **[Tasks](tasks/README.md)** | Explore 37 tasks and 65 variants in Daily Life, Biology and Olympics. | [Browse by category](#browse-all-37-tasks) · [Run status](tasks/README.md#task-directory) |
| **[Rendering](Rendering/README.md)** | Draws the simulated scenes in WebGL or Blender. | [Studio](Rendering/harness/studio/README.md) · [Film examples](Rendering/harness/film/README.md) |

<div align="center">

<table width="976">
<tr>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/air.webp" width="100%" alt="Two-way coupled air and thin-shell simulation: a robot hand holds a paper plane in a jet of air, which then carries the plane in flight."></a><br>
  <b>Air</b><br>
  <sub>Air on a grid + thin-shell FEM &middot; 1.10M air DOF</sub>
</td>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/liquid.webp" width="100%" alt="Particle-based liquid simulation: a robot hand pours water from a bottle into a beaker."></a><br>
  <b>Liquid</b><br>
  <sub>Weakly compressible MPM &middot; 161k particles</sub>
</td>
</tr>
<tr>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/cards.webp" width="100%" alt="Contact simulation without penetration: two robot hands bend and riffle a deck of 54 cards."></a><br>
  <b>Solids and shells</b><br>
  <sub>Thin-shell FEM &middot; 54 cards &middot; 5,670 vertices</sub>
</td>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/bread.webp" width="100%" alt="Phase-field fracture simulation: a robot arm draws a blade through a loaf and the crumb fractures."></a><br>
  <b>Fracturing solids</b><br>
  <sub>CD-MPM &middot; 903k particles</sub>
</td>
</tr>
<tr>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/snow.webp" width="100%" alt="Elastoplastic granular simulation: two robot hands press loose snow into a ball."></a><br>
  <b>Granular</b><br>
  <sub>Granular MPM &middot; 570k particles</sub>
</td>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/harp.webp" width="100%" alt="String audio simulation: a robot hand plucks a harp string and the string motion is turned into sound."></a><br>
  <b>Strings with audio</b><br>
  <sub>Prestressed strings &middot; 7,401 string nodes</sub>
</td>
</tr>
</table>

*Six STRING World scenes at their original resolutions.*

</div>

## Quick start with agent

<p align="center">
  <a href="https://cdn.jsdelivr.net/gh/ExcitedButter/String@3232aa70e4053f64b1dadab43a25727cf5466e27/docs/media/readme/quick-start.mp4" title="Watch the 46-second paper box demo">
    <img src="docs/media/readme/agent-demo.webp" width="800" alt="Two robot hands fold a paper box. A plot tracks the lid angle through the 900-frame recording. Click to play the full demo.">
  </a>
</p>

**When does the lid angle first fall below 10°?** In the [paper box replay](tasks/daily_life/box/README.md), it happens at **17.40 s**. The video recreates the agent interface and plots the [measured angle](tasks/daily_life/box/README.md#measure-the-lid-angle) alongside the recording.

## Reproduce an example

[Folding a paper box](tasks/daily_life/box/README.md) is one of 12 simulated tasks in the [STRING paper](https://arxiv.org/abs/2611.39251). Replay it on a CPU with Git, Python 3.11 and [uv](https://github.com/astral-sh/uv). [Watch the 30-second replay](https://excitedbutter.github.io/STRING_web/media/refresh/calibrated_box_sim_rigfix_20261119_cloth_edge.mp4).

**1. Get the repository.**

```sh
git clone --depth 1 https://github.com/ExcitedButter/String.git
cd String
```

**2. Set up the replay environment.**

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py box --setup
```

**3. Run the replay.** The first run downloads about 59 MB and verifies the recording.

```sh
python3 -B tasks/run.py box
```

Open `frames.json` in the printed run directory. A complete replay has **900 frames at 30 fps** and **169 objects**. The reader checks recorded surfaces and poses, so `dynamics_steps` is zero.

### Browse all 37 tasks

| Collection | Task guides |
| --- | --- |
| **[Daily Life](tasks/daily_life/README.md)**<br>35 tasks | **[Precise Force Control](tasks/daily_life/precise_force_control/README.md)** (11)<br>[Tie a knot](tasks/daily_life/rope/README.md) · [Tie a shoelace](tasks/daily_life/shoelace/README.md) · [Fold a shirt](tasks/daily_life/cloth/README.md) · [Fold and fly a paper plane](tasks/daily_life/paper_plane/README.md) · [Fold a paper box](tasks/daily_life/box/README.md) · [Handle a pipette](tasks/daily_life/cell_culture/README.md) · [Pour water](tasks/daily_life/water_pour/README.md) · [Shuffle cards](tasks/daily_life/shuffle/README.md) · [Cut bread](tasks/daily_life/bread/README.md) · [Shape a snowball](tasks/daily_life/snowball/README.md) · [Play a harp](tasks/daily_life/harp/README.md)<br><br>**[Tactile](tasks/daily_life/tactile/README.md)** (19)<br>[Press a switch](tasks/daily_life/tactile/button_press/README.md) · [Detect slip](tasks/daily_life/tactile/pinch_slip/README.md) · [Push a T-block](tasks/daily_life/tactile/push_t/README.md) · [Turn a cap](tasks/daily_life/tactile/screw_cap/README.md) · [Insert a battery](tasks/daily_life/tactile/battery/README.md) · [Open a buckle](tasks/daily_life/tactile/buckle/README.md) · [Fasten a button](tasks/daily_life/tactile/button/README.md) · [Balance cards](tasks/daily_life/tactile/cardtable/README.md) · [Cat’s cradle](tasks/daily_life/tactile/cats_cradle/README.md) · [Open a safety cap](tasks/daily_life/tactile/childcap/README.md) · [Fill an envelope](tasks/daily_life/tactile/envelope/README.md) · [Pull a block](tasks/daily_life/tactile/jenga/README.md) · [Turn a key](tasks/daily_life/tactile/keylock/README.md) · [Inspect a lock](tasks/daily_life/tactile/lockpick/README.md) · [Fasten a necklace](tasks/daily_life/tactile/necklace/README.md) · [Thread a nut](tasks/daily_life/tactile/nut/README.md) · [Lift one sheet](tasks/daily_life/tactile/onesheet/README.md) · [Turn a page](tasks/daily_life/tactile/pageturn/README.md) · [Sew a stitch](tasks/daily_life/tactile/sewing/README.md)<br><br>**[Additional repository demos](tasks/daily_life/README.md#additional-repository-demos)** (5)<br>[Locate a falling ball](tasks/daily_life/selfdrop/README.md) · [Locate a ball rolling off a table](tasks/daily_life/tabledrop/README.md) · [Identify what fell last](tasks/daily_life/clutter/README.md) · [Shake a box](tasks/daily_life/shakebox/README.md) · [Test a robot arm](tasks/daily_life/robot_arm_lab/README.md) |
| **[Biology](tasks/biology/README.md)**<br>1 task | [Robotic suturing](tasks/biology/surgery/README.md) |
| **[Olympics](tasks/Olympics/README.md)**<br>1 task | [Play basketball](tasks/Olympics/basketball/README.md) |

Run `python3 -B tasks/run.py --list` to see all **65 variants**. The [task directory](tasks/README.md#task-directory) lists 29 verified reruns and 23 earlier runs across 26 tasks. The [reproduction guide](REPRODUCIBILITY.md) covers GPU requirements and data downloads.

## Real-time requirements

**Two of six reduced scenes met 30 Hz with the original solvers.** Each run used one NVIDIA H100 80 GB. To pass, a run must satisfy the task checks and finish every measured interval within 1/30 s (33.33 ms). A partial final interval gets a proportional budget.

| Task · stock solver | 30 Hz | Grid or mesh resolution | Particles | Mean (ms) | Worst (ms) | Late intervals |
| --- | :---: | --- | ---: | ---: | ---: | ---: |
| [Bread tear](tasks/daily_life/bread/README.md) · MPM | **Pass** | 40³ · 25 mm cells | 1,018 | 24.22 | 28.03 | 0/334 |
| [Water pour](tasks/daily_life/water_pour/README.md) · MPM | Miss | 54³ · 7.5 mm cells | 736 | 315.20 | 328.20 | 659/659 |
| [Snowball](tasks/daily_life/snowball/README.md) · MPM | Miss | 84³ · 11.90 mm cells | 14,134 | 529 | 2,766 | 1,976/1,976 |
| [Harp](tasks/daily_life/harp/README.md) · FEM | **Pass** | 47 strings · 807 nodes | — | 18.05 | 28.15 | 0/676 |
| [Card shuffle](tasks/daily_life/shuffle/README.md) · FEM | Miss | 54 cards × 10 vertices = 540 · 432 triangles | — | 207.41 | 979.40 | 217/217 |
| [Paper plane](tasks/daily_life/paper_plane/README.md) · AERO | Miss | 168 shell vertices · 333,312–487,424 air cells | 20–27,167 | 4,903.97 | 12,040.85 | 72/72 |

MPM counts are fixed. The plane's air cells and particles vary across 4,800 coupled steps. The finest air cells are 15.625 mm wide. Harp and shuffle use mesh nodes or vertices.

These results use [reduced meshes, grids and time-step settings](String_World/solvers/realtime/README.md). Bread and snow include diagnostics and file output. Snow timings are approximate. Water, FEM and AERO use solver timers. All rows exclude setup, rendering and audio. MPM skips the first warm-up interval. [Run the stock measurements](String_World/harness/realtime/README.md) or see the [reference task timings](String_World/solvers/realtime/TIMING.md).

## How to contribute a task

1. **Create a task folder** at `tasks/<group>/<id>/` with a stable ID. Keep the scene, inputs, checks and variants together. Document the goal, dependencies, command, expected output and pass criteria in the task README. [Push-T](tasks/daily_life/tactile/push_t/README.md) is one example.
2. **Register the task.** Add the ID, variants and output checks to [the runner](tasks/run.py). Check the [folder mapping](String_World/paths.py), list the task in the [directory](tasks/README.md#task-directory) and update the category links and counts above. Distinguish simulations from replays.
3. **Test and submit.** Run your task and the checks below. Keep generated files under `SW_OUT`. Use a subject such as `feat(objects/tactile): add a grip test` and the [commit template](.gitmessage). Include your command, result and limitations in the pull request.

```sh
python3 -B tasks/run.py --list
python3 -B tasks/run.py surgery --variant recording --plan
git diff --check
```

## License and provenance

STRING is released under the [MIT License](LICENSE). The MIT License covers the work of the STRING authors. Third-party components and datasets keep their own license or notice, and material whose upstream states no license ([Cirrus](String_World/solvers/AERO/src/cirrus/IMPORT.md), houjson, the trapped-balls meshes) is not relicensed. See the [FEM license](String_World/solvers/FEM/LICENSE), [third-party notices](String_World/solvers/FEM/THIRD_PARTY_NOTICES.md) and [source provenance](String_World/README.md#source-boundary).

## Citation

```bibtex
@article{cao2026string,
  title   = {{STRING}: A Schema-Thinking Robot Agent That Learns from Embodied Experience in a Multiphysics World},
  author  = {Cao, Zhi and Zhao, Zesen and Lu, Zixuan and Hong, Yining and Li, Peihao and Yang, Yin and Mao, Zhuoqing and Jiang, Chenfanfu and Fei-Fei, Li and Wu, Jiajun and Huang, Huang},
  journal = {arXiv preprint arXiv:2611.39251},
  year    = {2026},
  url     = {https://arxiv.org/abs/2611.39251}
}
```

Machine-readable citation metadata is available in [CITATION.cff](CITATION.cff).
