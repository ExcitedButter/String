<div align="center">

<a href="https://excitedbutter.github.io/STRING_web/"><img src="docs/media/readme/title.png" width="440" alt="STRING"></a>

**A Schema-Thinking Robot Agent That Learns<br>from Embodied Experience in a Multiphysics World**

[Zhi Cao](https://excitedbutter.github.io/)<sup>1,3,\*</sup> &nbsp;&nbsp; [Zesen Zhao](https://www.linkedin.com/in/zesen-zhao-b1b859244/)<sup>1,\*</sup> &nbsp;&nbsp; [Zixuan Lu](https://zixuanvickylu.github.io/)<sup>2,\*</sup> &nbsp;&nbsp; [Yining Hong](https://yininghong.com/)<sup>3,\*</sup> &nbsp;&nbsp; [Peihao Li](https://peihao.li/)<sup>4</sup> &nbsp;&nbsp; [Yin Yang](https://yangzzzy.github.io/)<sup>2</sup><br>
[Zhuoqing Mao](https://web.eecs.umich.edu/~zmao/)<sup>5</sup> &nbsp;&nbsp; [Chenfanfu Jiang](https://www.math.ucla.edu/~cffjiang/)<sup>6</sup> &nbsp;&nbsp; [Li Fei-Fei](https://profiles.stanford.edu/fei-fei-li)<sup>3</sup> &nbsp;&nbsp; [Jiajun Wu](https://jiajunwu.com/)<sup>3,†</sup> &nbsp;&nbsp; [Huang Huang](https://qingh097.github.io/)<sup>3,†</sup>

<sub><sup>1</sup>University of Michigan &nbsp;&nbsp; <sup>2</sup>University of Utah &nbsp;&nbsp; <sup>3</sup>Stanford University &nbsp;&nbsp; <sup>4</sup>University of California, Berkeley &nbsp;&nbsp; <sup>5</sup>University of Southern California &nbsp;&nbsp; <sup>6</sup>University of California, Los Angeles</sub>

<img src="docs/media/readme/logos.png" width="720" alt="University of Michigan, University of Utah, Stanford University, University of California Berkeley, University of Southern California, University of California Los Angeles">

<sub><sup>\*</sup>Equal contribution &nbsp;&nbsp; <sup>†</sup>Equal advising</sub>

<a href="https://arxiv.org/abs/2611.39251"><img src="https://img.shields.io/badge/Paper-arXiv%202611.39251-B31B1B?style=for-the-badge&logo=arxiv&logoColor=white" alt="Paper arXiv 2611.39251"></a>
<a href="https://excitedbutter.github.io/STRING_web/"><img src="https://img.shields.io/badge/Project-page-B5317F?style=for-the-badge" alt="Project page"></a>
<a href="https://excitedbutter.github.io/STRING_web/#film"><img src="https://img.shields.io/badge/Video-film-4457D8?style=for-the-badge" alt="Video film"></a>
<a href="https://github.com/ExcitedButter/String/releases/tag/objects-20261116"><img src="https://img.shields.io/badge/Replay%20data-download-111827?style=for-the-badge" alt="Replay data download"></a>
<a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-111827?style=for-the-badge" alt="License MIT"></a>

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
2. [Reproduce an example](#2-reproduce-an-example) from the paper, one command per step.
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
<img src="docs/media/readme/agent-demo.webp" width="880" alt="Illustration of the workflow: a real-world video of cutting bread and a prompt are given to a coding agent, which watches the video, builds the scene, simulates, measures and renders, and returns a STRING simulation next to the reference.">
<br>
<sub>Illustration of the workflow. Left: the human demonstration from the paper. Right: the STRING simulation of the same task.</sub>
</div>

**Step 1.** Clone the repository and open the folder in a coding agent such as Claude Code or Codex.

```sh
git clone https://github.com/ExcitedButter/String.git
cd String
```

**Step 2.** Attach a real-world video of the task you want to simulate.

**Step 3.** Paste this prompt.

```text
Use the attached real-world video as the reference.
With the STRING solver as the physics engine and the STRING harness,
generate the simulated scene, the robot motion and a rendered video.
Follow the real-world video and the earlier renders in Rendering/.
```

**Step 4.** Make the request specific. Each line below is optional and goes after the prompt.

| Add this | Example |
| --- | --- |
| The closest existing task | `Start from tasks/water_pour.` |
| What should match the video | `Match the tilt and timing of the pour.` |
| What should change | `Move the beaker 5 cm to the right.` |
| What to measure | `Measure how much water lands inside.` |
| What to report | `Report the run command and what you verified.` |

`python3 -B tasks/run.py --list` prints every task the agent can start from. Open [`docs/easy-start.html`](docs/easy-start.html) in a browser to preview your video and build the prompt. The video stays on your computer.

The agent follows [AGENTS.md](AGENTS.md). Replays run on a CPU. Full simulations need the GPU and environments in the [reproduction guide](REPRODUCIBILITY.md).

## 2. Reproduce an example

**Check the repository.** This needs Python 3.11 and Git, and no GPU or downloads.

```sh
python3 -B tasks/validate_repository.py
python3 -B -m unittest discover -s tasks
```

**Replay the paper box example.** This needs Python 3.11 and `uv`. It downloads the recording, checks every file and reads all 900 frames on the CPU.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py --list         # every task and its variants
python3 -B tasks/run.py box --plan     # what will run, without running it
python3 -B tasks/run.py box --setup    # environment and downloads
python3 -B tasks/run.py box --check    # inputs are complete
python3 -B tasks/run.py box            # run
```

The last command prints the run directory. Read `receipt.json`, the stage logs and `frames.json` there.

**Run another task.** Replace `box` with any name from the [task directory](tasks/README.md#task-directory). The same five steps apply.

| To do this | Read |
| --- | --- |
| Find the code and evidence behind each paper task | [Reproduction guide](REPRODUCIBILITY.md#paper-tasks) |
| Check a whole group of tasks at once | [Group commands](tasks/README.md#check-a-group-of-tasks) |
| See solver timing and the six shot comparisons | [Reproduction and safety report](SAFETY_CHECK.md) |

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

[Contributors and upstream sources](GUIDE.md#contributors-and-provenance) · [Contribution guide](AGENTS.md)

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
