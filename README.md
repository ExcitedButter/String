<div align="center">

<a href="https://excitedbutter.github.io/STRING_web/"><img src="docs/media/readme/title-card.png" width="865" alt="STRING: A Schema-Thinking Robot Agent That Learns from Embodied Experience in a Multiphysics World. Zhi Cao, Zesen Zhao, Zixuan Lu, Yining Hong (equal contribution), Peihao Li, Yin Yang, Zhuoqing Mao, Chenfanfu Jiang, Li Fei-Fei, Jiajun Wu and Huang Huang (equal advising). University of Michigan, University of Utah, Stanford University, University of California Berkeley, University of Southern California, University of California Los Angeles."></a>

<a href="https://arxiv.org/abs/2611.39251"><img src="docs/media/readme/button-paper.png" height="40" alt="Paper"></a>&nbsp;
<a href="https://excitedbutter.github.io/STRING_web/"><img src="docs/media/readme/button-project.png" height="40" alt="Project page"></a>&nbsp;
<a href="https://excitedbutter.github.io/STRING_web/#film"><img src="docs/media/readme/button-video.png" height="40" alt="Video"></a>&nbsp;
<a href="#citation"><img src="docs/media/readme/button-bibtex.png" height="40" alt="BibTeX"></a>

[Ask a coding agent](#ask-a-coding-agent) · [Reproduce an example](#reproduce-an-example) · [Real-time requirements](#real-time-requirements) · [Contribute a task](#how-to-contribute-a-task) · [License](#license-and-provenance) · [Citation](#citation)

</div>

## Overview

STRING watches one human demonstration, rehearses the task in simulation and uses the physical measurements to plan what the robot does.

| Part | What it does | Where to start |
| --- | --- | --- |
| **[STRING World](String_World/README.md)** | Simulates how robots interact with solids, cloth, fluids, grains, strings and air. | [Solvers](String_World/solvers/) · [Sensor models](String_World/sensors/README.md) |
| **[STRING Agent](String_Agent/README.md)** | Plans robot actions and checks the results using motion, contact forces and sensor readings from STRING World. | [Humanoids](String_Agent/harness/humanoid/) · [Robot arms](String_Agent/harness/robot_arm/) |
| **[Tasks](tasks/README.md)** | Explore 37 tasks and 65 variants across six categories. | [Browse by category](#browse-all-37-tasks) · [Run status](tasks/README.md#task-directory) |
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

## Ask a coding agent

Open this repository in your coding agent and try this prompt. The answer and plot below come from two [Push-T simulations](tasks/daily_life/tactile/push_t/README.md) on a CPU.

**You**

> How much does a T-shaped block turn if I push it 34 mm off centre? Run Push-T with a centred push for comparison, plot both runs and check the sensor data against the archive.

**Agent**

> The off-centre push turned the block **55.21° clockwise**. The centred push turned it just **0.02° counterclockwise**.
>
> I ran `python3 -B tasks/run.py push_t --exact` and plotted the angle at each of the 200 frames per run. Both runs matched the archived sensor arrays exactly.

![Top views of the initial and final block poses and measured rotation over four seconds](docs/media/readme/push-t.svg)

Dashed outlines show where the block started. The arrows mark the two push locations.

<details>
<summary>Inspect the measurements behind the answer</summary>

The run used Python 3.12.3 and MuJoCo 4.0.1. The [scene](tasks/daily_life/tactile/push_t/tactile/scene.py) records the block’s yaw in degrees in the `extra` array. The final values also agree with the joint angles in `states.npz`.

After [running the example](#reproduce-an-example), open the printed run directory and use the task’s Python environment to read the final yaw, frame count and comparison result.

```sh
"$SW_OUT/envs/touch/bin/python" - <<'PYTHON'
from pathlib import Path
import json
import numpy as np

root = Path("push_t/tactile/out")
for row in json.loads(Path("comparison.json").read_text()):
    scene = row["scene"]
    with np.load(root / scene / "tacmap.npz") as data:
        print(scene, f"{data['extra'][-1]:+.2f}°", row["frames"], row["arrays_equal"])
PYTHON
```

```text
push_t_centred +0.02° 200 True
push_t_off_centre -55.21° 200 True
```

</details>

## Reproduce an example

Run [Push-T](tasks/daily_life/tactile/push_t/README.md) on a CPU with Git, Python 3.12 and [uv](https://github.com/astral-sh/uv).

**1. Get the repository.**

```sh
git clone --depth 1 https://github.com/ExcitedButter/String.git
cd String
```

**2. Set up the task.** The runner installs the dependencies and hand model outside the checkout.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py push_t --setup
```

**3. Run both pushes and check the sensor data.**

```sh
python3 -B tasks/run.py push_t --exact
```

Open `comparison.json` in the printed run directory. Look for `"arrays_equal": true` in both entries. For a comparison that reports differences without requiring an exact match, omit `--exact`.

### Browse all 37 tasks

[Daily Life](tasks/daily_life/README.md) has 35 tasks. [Biology](tasks/biology/README.md) and [Olympics](tasks/Olympics/README.md) each have one. The six categories below group each task once by what it tests. Select a task for its inputs and commands.

| Category | Tasks | Task guides |
| --- | ---: | --- |
| Object manipulation | 7 | [Fold a box](tasks/daily_life/box/README.md) · [Cut bread](tasks/daily_life/bread/README.md) · [Handle a pipette](tasks/daily_life/cell_culture/README.md) · [Fold a shirt](tasks/daily_life/cloth/README.md) · [Tie a knot](tasks/daily_life/rope/README.md) · [Tie a shoelace](tasks/daily_life/shoelace/README.md) · [Shuffle cards](tasks/daily_life/shuffle/README.md) |
| Bimanual manipulation | 15 | [Insert a battery](tasks/daily_life/tactile/battery/README.md) · [Open a buckle](tasks/daily_life/tactile/buckle/README.md) · [Fasten a button](tasks/daily_life/tactile/button/README.md) · [Balance cards](tasks/daily_life/tactile/cardtable/README.md) · [Cat’s cradle](tasks/daily_life/tactile/cats_cradle/README.md) · [Open a safety cap](tasks/daily_life/tactile/childcap/README.md) · [Fill an envelope](tasks/daily_life/tactile/envelope/README.md) · [Pull a block](tasks/daily_life/tactile/jenga/README.md) · [Turn a key](tasks/daily_life/tactile/keylock/README.md) · [Inspect a lock](tasks/daily_life/tactile/lockpick/README.md) · [Fasten a necklace](tasks/daily_life/tactile/necklace/README.md) · [Thread a nut](tasks/daily_life/tactile/nut/README.md) · [Lift one sheet](tasks/daily_life/tactile/onesheet/README.md) · [Turn a page](tasks/daily_life/tactile/pageturn/README.md) · [Sew a stitch](tasks/daily_life/tactile/sewing/README.md) |
| Tactile sensing | 4 | [Press a switch](tasks/daily_life/tactile/button_press/README.md) · [Detect slip](tasks/daily_life/tactile/pinch_slip/README.md) · [Push a T-block](tasks/daily_life/tactile/push_t/README.md) · [Turn a cap](tasks/daily_life/tactile/screw_cap/README.md) |
| Sound | 5 | [Locate a falling ball](tasks/daily_life/selfdrop/README.md) · [Locate a ball rolling off a table](tasks/daily_life/tabledrop/README.md) · [Identify what fell last](tasks/daily_life/clutter/README.md) · [Shake a box](tasks/daily_life/shakebox/README.md) · [Play a harp](tasks/daily_life/harp/README.md) |
| Multiphysics | 3 | [Fly a paper plane](tasks/daily_life/paper_plane/README.md) · [Shape a snowball](tasks/daily_life/snowball/README.md) · [Pour water](tasks/daily_life/water_pour/README.md) |
| Robot control | 3 | [Play basketball](tasks/Olympics/basketball/README.md) · [Test a robot arm](tasks/daily_life/robot_arm_lab/README.md) · [Simulate suturing](tasks/biology/surgery/README.md) |

Run `python3 -B tasks/run.py --list` to see all **65 variants**. The [task directory](tasks/README.md#task-directory) lists 29 verified reruns and 23 earlier runs across 26 tasks. The [reproduction guide](REPRODUCIBILITY.md) covers GPU requirements and data downloads.

## Real-time requirements

At **30 Hz**, every measured frame must finish within **33.33 ms**. We timed physics on one **NVIDIA H100 80 GB** using [reduced settings](String_World/solvers/realtime/README.md). Shuffle and paper plane use [reduced CUDA models](String_World/harness/realtime/README.md) over three full runs each. Their [stock solvers](String_World/solvers/realtime/README.md#stock-solver-comparison) still exceed the budget. Timings exclude setup, the first MPM warm-up frame, rendering and audio.

| Scene | 30 Hz | Resolution | Particles | Mean (ms/frame) | Late frames |
| --- | :---: | --- | ---: | ---: | ---: |
| [Bread tear](tasks/daily_life/bread/README.md) | **Pass** | 48³ | 1,799 | 24.27 | 0/334 |
| [Water pour](tasks/daily_life/water_pour/README.md) | **Pass** | 50³ | 504 | 27.82 | 0/659 |
| [Snowball](tasks/daily_life/snowball/README.md) | **Pass** | 48³ | 2,652 | 23.25 | 0/1,976 |
| [Harp](tasks/daily_life/harp/README.md) | **Pass** | 690 string nodes | — | 16.90 | 0/676 |
| [Card shuffle](tasks/daily_life/shuffle/README.md) | **Pass** | 54 strips × 8 nodes | — | 10.72 | 0/651 |
| [Paper plane](tasks/daily_life/paper_plane/README.md) | **Pass** | 40 mm air cells · 2 bending modes | — | 10.11 | 0/216 |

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
