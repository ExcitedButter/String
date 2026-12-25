<div align="center">

<a href="https://excitedbutter.github.io/STRING_web/"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/title-dark.png"><img src="docs/media/readme/title-light.png" width="865" alt="STRING: A Schema-Thinking Robot Agent That Learns from Embodied Experience in a Multiphysics World. Zhi Cao, Zesen Zhao, Zixuan Lu, Yining Hong (equal contribution), Peihao Li, Yin Yang, Zhuoqing Mao, Chenfanfu Jiang, Li Fei-Fei, Jiajun Wu and Huang Huang (equal advising). University of Michigan, University of Utah, Stanford University, University of California Berkeley, University of Southern California, University of California Los Angeles."></picture></a>

<a href="https://arxiv.org/abs/2611.39251"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/btn1-dark.png"><img src="docs/media/readme/btn1-light.png" height="40" alt="Paper"></picture></a>&nbsp;
<a href="https://excitedbutter.github.io/STRING_web/"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/btn2-dark.png"><img src="docs/media/readme/btn2-light.png" height="40" alt="Project page"></picture></a>&nbsp;
<a href="https://excitedbutter.github.io/STRING_web/#film"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/btn3-dark.png"><img src="docs/media/readme/btn3-light.png" height="40" alt="Video"></picture></a>&nbsp;
<a href="https://github.com/ExcitedButter/String/releases/tag/objects-20261116"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/btn4-dark.png"><img src="docs/media/readme/btn4-light.png" height="40" alt="Replay data"></picture></a>&nbsp;
<a href="#citation"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/btn5-dark.png"><img src="docs/media/readme/btn5-light.png" height="40" alt="BibTeX"></picture></a>

</div>

## Overview

STRING watches one human demonstration, rehearses the task in simulation and uses the physical measurements to plan what the robot does.

| Part | What it does | Where to start |
| --- | --- | --- |
| **[STRING World](String_World/README.md)** | Simulates how robots interact with solids, cloth, fluids, grains, strings and air. | [Solvers](String_World/solvers/) · [Sensor models](String_World/sensors/README.md) |
| **[STRING Agent](String_Agent/README.md)** | Plans robot actions and checks the results using motion, contact forces and sensor readings from STRING World. | [Humanoids](String_Agent/harness/humanoid/) · [Robot arms](String_Agent/harness/robot_arm/) |
| **[Tasks](tasks/README.md)** | 37 runnable tasks, with recordings to replay and simulations to run. | [Task directory](tasks/README.md#task-directory) · [Replay libraries](tasks/README.md#object-replay-and-experience-libraries) |
| **[Rendering](Rendering/README.md)** | Draws the simulated scenes in WebGL or Blender. | [Studio](Rendering/harness/studio/README.md) · [Film examples](Rendering/harness/film/README.md) |

How to use this repository:

1. [Ask a coding agent](#1-ask-a-coding-agent) to turn a real-world video into a simulation.
2. [Reproduce an example](#2-reproduce-an-example) step by step without an agent, and [contribute](#how-to-contribute) your own.
3. [Measure real-time performance](#3-real-time-experiments) of the six STRING World scenes.

Also here: [replay data](#replay-data) · [license and provenance](#license-and-provenance) · [citation](#citation)

<div align="center">

<table width="976">
<tr>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/air.webp" width="100%" alt="Two-way coupled air and thin-shell simulation: a robot hand holds a paper plane in a jet of air, which then carries the plane in flight."></a><br>
  <b>Air</b><br>
  <sub>Air on a grid + thin-shell FEM &middot; 1.10M air DOF &middot; 102.7 ms per step</sub>
</td>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/liquid.webp" width="100%" alt="Particle-based liquid simulation: a robot hand pours water from a bottle into a beaker."></a><br>
  <b>Liquid</b><br>
  <sub>Weakly compressible MPM &middot; 161k particles &middot; 1.25 ms per step</sub>
</td>
</tr>
<tr>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/cards.webp" width="100%" alt="Contact simulation without penetration: two robot hands bend and riffle a deck of 54 cards."></a><br>
  <b>Solids and shells</b><br>
  <sub>Thin-shell FEM &middot; 54 cards &middot; 5,670 vertices &middot; 355 ms per step</sub>
</td>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/bread.webp" width="100%" alt="Phase-field fracture simulation: a robot arm draws a blade through a loaf and the crumb fractures."></a><br>
  <b>Fracturing solids</b><br>
  <sub>CD-MPM &middot; 903k particles &middot; 7.61 ms per step</sub>
</td>
</tr>
<tr>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/snow.webp" width="100%" alt="Elastoplastic granular simulation: two robot hands press loose snow into a ball."></a><br>
  <b>Granular</b><br>
  <sub>Granular MPM &middot; 570k particles &middot; 1.53 ms per step</sub>
</td>
<td width="50%" align="center">
  <a href="https://excitedbutter.github.io/STRING_web/#simulations"><img src="docs/media/world/harp.webp" width="100%" alt="String audio simulation: a robot hand plucks a harp string and the string motion is turned into sound."></a><br>
  <b>Strings with audio</b><br>
  <sub>Prestressed strings &middot; 7,401 string nodes &middot; 38.5 ms per step</sub>
</td>
</tr>
</table>

*Six material classes in **STRING World**, each with its own solver.*

</div>

## 1. Ask a coding agent

<div align="center">
<img src="docs/media/readme/agent-demo.webp" width="100%" alt="A prompt box with a real-world video of a hand cutting bread attached. The prompt is typed and sent, the coding agent answers, and the film cuts to the STRING simulation of the same task and to rendered STRING World scenes.">
</div>

Open the repository in a coding agent, attach a real-world video and send this prompt.

```text
Use the attached real-world video as the reference.
With the STRING solver as the physics engine and the STRING harness,
generate the simulated scene, the robot motion and a rendered video.
Follow the real-world video and the earlier renders in Rendering/.
```

## 2. Reproduce an example

### Run it step by step, without a coding agent

**Step 1. Get the code.** You need Git, Python 3.11 and `uv`.

```sh
git clone https://github.com/ExcitedButter/String.git
cd String
export SW_OUT="$HOME/string-runs"      # runs are written here, outside the checkout
```

**Step 2. Check the checkout.** No GPU and no downloads.

```sh
python3 -B tasks/validate_repository.py
python3 -B -m unittest discover -s tasks
```

**Step 3. Pick a task.** The paper box example replays 900 recorded frames on the CPU.

```sh
python3 -B tasks/run.py --list         # every task and its variants
python3 -B tasks/run.py box --plan     # what will run, without running it
```

**Step 4. Prepare it.**

```sh
python3 -B tasks/run.py box --setup    # environment and downloads
python3 -B tasks/run.py box --check    # inputs are complete
```

**Step 5. Run it.**

```sh
python3 -B tasks/run.py box
```

The command prints the run directory. Read `receipt.json`, the stage logs and `frames.json` there.

**Step 6. Run another task.** Replace `box` with any name from the [task directory](tasks/README.md#task-directory). Full simulations need the GPU and environments in the [reproduction guide](REPRODUCIBILITY.md).

| To do this | Read |
| --- | --- |
| Find the code and evidence behind each paper task | [Reproduction guide](REPRODUCIBILITY.md#paper-tasks) |
| Check a whole group of tasks at once | [Group commands](tasks/README.md#check-a-group-of-tasks) |
| See solver timing and the six shot comparisons | [Reproduction and safety report](SAFETY_CHECK.md) |

### How to contribute

**Step 1. Put the change in the right place.**

| You are adding | It goes in |
| --- | --- |
| A new task, scene, policy or camera preset | `tasks/<id>/`, with its own README and a line in the [task directory](tasks/README.md#task-directory) |
| Reusable physics, contact, materials or sensor models | [`String_World/`](String_World/README.md) |
| Agent workflow | [`String_Agent/`](String_Agent/README.md) |
| A shared renderer | [`Rendering/`](Rendering/README.md) |

**Step 2. Run the checks.** A change to numerical code also needs the physical checks of the solver it touches.

```sh
python3 -B tasks/validate_repository.py
python3 -B -m unittest discover -s tasks
git diff --check
```

**Step 3. Commit with this subject format.**

```text
<type>(<scope>): <specific imperative summary>

feat(objects/bimanual): add force-controlled button task
fix(solver/audio): resolve acoustic cache outside the checkout
```

Types are `feat`, `fix`, `refactor`, `docs`, `test` and `chore`. Scopes are `objects/<task>`, `solver/fem`, `solver/mpm`, `solver/aero`, `solver/tactile`, `solver/audio`, `rendering`, `harness` and `repo`. For code changes, the commit body states Changes, Validation, Limits and Data.

**Step 4. Open a pull request.** Say which commands you ran and what they printed. Do not commit run outputs, caches or environments. Coding agents follow the same rules in [AGENTS.md](AGENTS.md).

## 3. Real-time experiments

**Target: 30 Hz, at most 33.33 ms of computation per frame.** A scene runs in real time when one simulated second costs at most one second of computation.

There are **six scenes**, one for each solver. The table gives the resolution of each scene in the paper and what it costs on one RTX 5090. The last column is also the speed-up still needed to reach real time.

| Scene | Solver | Resolution | Cost per step | Seconds of computation per simulated second |
| --- | --- | --- | ---: | ---: |
| [Harp](tasks/harp/README.md) | Prestressed strings | 7,401 string nodes | 38.5 ms | 19.3 |
| [Snowball](tasks/snowball/README.md) | Granular MPM | 570k particles, 192³ grid | 1.53 ms | 31.2 |
| [Water pour](tasks/water_pour/README.md) | Weakly compressible MPM | 161k particles, 244 × 134 × 213 grid | 1.25 ms | 59.5 |
| [Card shuffle](tasks/shuffle/README.md) | Thin-shell FEM | 54 cards, 5,670 vertices | 355 ms | 177.5 |
| [Bread](tasks/bread/README.md) | CD-MPM | 903k particles | 7.61 ms | 217.4 |
| [Paper plane](tasks/paper_plane/README.md) | Air on a grid + thin-shell FEM | 1.10M air DOF | 102.7 ms | 802.3 |

No scene reaches real time at these resolutions yet, and fewer particles alone do not get there. In **eight further runs** on one H100, four for water and four for snow, the particle count was lowered while the grid stayed the same.

| Scene | Particles per cell axis | Particles | Seconds of computation per simulated second | Physical result |
| --- | ---: | ---: | ---: | --- |
| Water pour | 2 | 160,344 | 85.5–86.3 | 99.9% of the water lands in the beaker |
| Water pour | 1 | 20,020 | 60.3 | 99.9% lands in the beaker, but the pour differs by up to 19 points on the way |
| Snowball | 3 | 570,518 | 82.4–82.6 | The snow is carried in one of two runs |
| Snowball | 2 | 168,868 | 46.4 | The snow is carried |
| Snowball | 1 | 21,199 | 34.0 | The snow is not carried |

Run the same measurement on your GPU. Only water and snow accept `--per-cell`.

```sh
python3 -B tasks/run.py --realtime --list
python3 -B tasks/run.py water_pour --realtime --per-cell 1 --plan
python3 -B tasks/run.py water_pour --realtime --per-cell 1
```

Read the measured rate and the physical checks separately. [How the timings are measured](String_World/solvers/realtime/TIMING.md) explains the clocks and the limits of these numbers.

## Replay data

Source code, small configurations and evidence records live in Git. The recordings are in the [versioned download](https://github.com/ExcitedButter/String/releases/tag/objects-20261116), and `python3 -B tasks/run.py <task> --setup` fetches what a task needs.

## License and provenance

STRING is released under the [MIT License](LICENSE). The MIT License covers the work of the STRING authors. Third-party components and datasets keep their own license or notice, and material whose upstream states no license ([Cirrus](String_World/solvers/AERO/src/cirrus/IMPORT.md), houjson, the trapped-balls meshes) is not relicensed. See the [FEM license](String_World/solvers/FEM/LICENSE), [third-party notices](String_World/solvers/FEM/THIRD_PARTY_NOTICES.md) and [source provenance](String_World/README.md#source-boundary).

### Contributors

This table summarizes the authors recorded in the Git history. It does not assign authorship of imported upstream libraries to the person who integrated them.

| Contributor | Work recorded in this repository | Current locations |
| --- | --- | --- |
| [VVeiCao](https://github.com/VVeiCao) | 15 bimanual tasks, policies, task checks and 33 demonstration videos; compliant-finger extensions and solver patches | [tasks](tasks/BIMANUAL.md), [FEM extensions](String_World/solvers/FEM/extensions/bimanual/README.md), [Rendering/harness/bimanual](Rendering/harness/bimanual/) |
| [wx83](https://github.com/wx83) | Harp plucks and audio scenarios; physical acoustics and binaural models; FEM tactile reconstruction, string probes, ten MuJoCo tactile scenes and curated outputs | [Audio tasks](tasks/AUDIO.md), [Tactile tasks](tasks/TACTILE.md), [Audio](String_World/sensors/audio/README.md), [Tactile](String_World/sensors/tactile/README.md) |
| [ZiXuanVickyLu](https://github.com/ZiXuanVickyLu) | FEM vibrating strings, harp soundboard/cavity and plastic bending; MPM snowball, water pour, surface tension and the pipette pour re-simulation; AERO shell-air coupling import | [FEM](String_World/solvers/FEM/README.md), [MPM](String_World/solvers/MPM/README.md), [AERO](String_World/solvers/AERO/README.md) |
| [SenmiaoORZ](https://github.com/SenmiaoORZ) | Consolidation of Harness, solver, rendering and seven object asset libraries; individual physical Schema records | [Harness](String_Agent/README.md), [tasks](tasks/README.md), [Rendering](Rendering/README.md) |
| [Zhi Cao / ExcitedButter](https://github.com/ExcitedButter) (also recorded as Zhi) | Initial shared FEM/MPM repository, project rename, feature-branch integration, portable paths, repository architecture and contributor documentation | Repository setup, [migration manifest](tasks/layout-migration.json), [AGENTS.md](AGENTS.md) and shared path support |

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
