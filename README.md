<div align="center">

# STRING

**A Schema-Thinking Robot Agent That Learns from Embodied Experience in a Multiphysics World**

[Zhi Cao](https://excitedbutter.github.io/)<sup>1,3,\*</sup> &nbsp;&nbsp; Zesen Zhao<sup>1,\*</sup> &nbsp;&nbsp; [Zixuan Lu](https://zixuanvickylu.github.io/)<sup>2,\*</sup> &nbsp;&nbsp; [Yining Hong](https://yininghong.com/)<sup>3,\*</sup> &nbsp;&nbsp; [Peihao Li](https://peihao.li/)<sup>4</sup> &nbsp;&nbsp; [Yin Yang](https://yangzzzy.github.io/)<sup>2</sup><br>
[Zhuoqing Mao](https://web.eecs.umich.edu/~zmao/)<sup>5</sup> &nbsp;&nbsp; [Chenfanfu Jiang](https://www.math.ucla.edu/~cffjiang/)<sup>6</sup> &nbsp;&nbsp; [Li Fei-Fei](https://profiles.stanford.edu/fei-fei-li)<sup>3</sup> &nbsp;&nbsp; [Jiajun Wu](https://jiajunwu.com/)<sup>3,†</sup> &nbsp;&nbsp; [Huang Huang](https://qingh097.github.io/)<sup>3,†</sup>

<sup>1</sup>University of Michigan &nbsp;&nbsp; <sup>2</sup>University of Utah &nbsp;&nbsp; <sup>3</sup>Stanford University &nbsp;&nbsp; <sup>4</sup>University of California, Berkeley<br>
<sup>5</sup>University of Southern California &nbsp;&nbsp; <sup>6</sup>University of California, Los Angeles

<sup>\*</sup>Equal contribution &nbsp;&nbsp; <sup>†</sup>Equal advising

[**Paper**](https://arxiv.org/abs/2611.39251) &nbsp; · &nbsp; [**Project**](https://excitedbutter.github.io/STRING_web/) &nbsp; · &nbsp; [**Video**](https://excitedbutter.github.io/STRING_web/#film) &nbsp; · &nbsp; [**Replay data**](https://github.com/ExcitedButter/String/releases/tag/objects-20261116) &nbsp; · &nbsp; [**Reproduction guide**](REPRODUCIBILITY.md) &nbsp; · &nbsp; [**Citation**](#citation)

<a href="https://excitedbutter.github.io/STRING_web/#agent">
  <img src="https://excitedbutter.github.io/STRING_web/media/v22/agent-gallery.gif" width="976" alt="A person cuts and serves bread, the robot rehearses in simulation, then two physical robot hands perform the task.">
</a>

*Cut and serve bread, shown at 4× speed. [Watch the three clips at full length.](https://excitedbutter.github.io/STRING_web/#agent)*

</div>

How does a robot know it can lift a slice of bread without crushing it? STRING watches one human demonstration, rehearses in simulation and uses the resulting physical measurements to plan its actions.

Two parts work together.

- **[STRING World](String_World/ARCHITECTURE.md)** simulates elastic solids, cloth, strings, liquids, granular materials, fracture and air. It exposes contact forces, motion, sound and tactile signals to the agent.
- **[STRING Agent](String_Agent/README.md)** records what happened during rehearsal and builds *physical schemas*. A schema describes which physical relations matter, when to check them and what evidence supports them. For bread, [completing the cut](tasks/bread/experience/schemas/bread_cut_not_sustained_carry.json) and [maintaining a grip without damage](tasks/bread/experience/schemas/bread_grip_damage_tradeoff.json) are separate questions.

In the [paper](https://arxiv.org/abs/2611.39251), STRING achieved **50.0% mean success across ten real-robot tasks**, compared with 2.5% for the best general-purpose agent given the same demonstration and simulator. [Watch the real-world trials](https://excitedbutter.github.io/STRING_web/#qualitative) or [find the code and evidence for each task](REPRODUCIBILITY.md#paper-tasks).

## Start here

Run the repository checks from a fresh Linux checkout with Python 3.11 and Git. They use the standard library and require no GPU or replay downloads.

```sh
git clone https://github.com/ExcitedButter/String.git
cd String
python3 -B tasks/validate_repository.py
python3 -B -m unittest discover -s tasks
```

The checks cover the source layout, the original solver snapshot and the evidence behind **105 Events and 41 candidate Schemas** in seven object libraries. Open [the bread records](tasks/bread/experience/README.md) to follow the evidence without installing a simulator.

### Replay a paper box

The smallest complete replay is about 59 MB. Public downloads work without a token. From the repository root, run

```sh
python3 -B tasks/fetch_assets.py box
python3 -B tasks/fetch_assets.py box --verify
```

To render the first, middle and final states, use a separate Python environment with a working OpenGL context. See [headless rendering](REPRODUCIBILITY.md#render-a-replay) for Linux servers.

```sh
export SW_OUT="$HOME/string-runs"
mkdir -p "$SW_OUT"
python3 -m venv "$SW_OUT/replay-env"
. "$SW_OUT/replay-env/bin/activate"
python -m pip install -r Rendering/replay/requirements.txt
python -B Rendering/replay/replay.py box --frames 0,450,899 --output "$SW_OUT/box.mp4"
```

This reads stored states and takes zero physics steps. For a continuous 30-second replay, omit `--frames 0,450,899`. For new simulation runs, use the [backend and task instructions](REPRODUCIBILITY.md#run-a-simulation).

## Watch the agent write a solver

Use the full checkout, Python 3.10 or newer and NumPy. The CPU example generates
Python code, tests each change against an independent solution and stops at the
requested error. It works offline.

```sh
export SW_OUT="$HOME/string-runs"
bash String_Agent/harness.sh evolve-solver "$SW_OUT/a4"
bash String_Agent/harness.sh evolve-solver "$SW_OUT/a4" --verify
```

Open `$SW_OUT/a4/report.html` to compare the motion, measurements and code edits.
To reproduce the [film's four chains](https://excitedbutter.github.io/STRING_web/?chapter=self-evolution),
run `bash String_Agent/harness.sh evolve-solver "$SW_OUT/chains" --film`.
Open the new report to hear each mode and inspect both failed attempts.
See the [solver guide](String_Agent/docs/SOLVER_EVOLUTION.md) to try another string,
test two plucks, or have your own coding agent propose the next change.

## Explore the release

| Directory | What you can do |
| --- | --- |
| [String_World](String_World/ARCHITECTURE.md) | Inspect the [FEM](String_World/FEM/README.md), [MPM](String_World/MPM/README.md) and [shell–air](String_World/AERO/README.md) solvers, [acoustics](String_World/Audio/README.md) and [touch](String_World/Tactile/README.md). |
| [String_Agent](String_Agent/README.md) | [Create a task](REPRODUCIBILITY.md#create-an-agent-workspace), inspect the [agent workflow](String_Agent/docs/PIPELINE.md) and trace [Events and Schemas](String_Agent/docs/EVENTS.md). |
| [tasks](tasks/README.md) | Start with [basketball](tasks/basketball/README.md), [B12 three-arm contact](tasks/B12/README.md) or [B13 transfer](tasks/B13/README.md). Browse the seven [replay libraries](tasks/README.md#object-replay-and-experience-libraries), [bimanual tasks](tasks/BIMANUAL.md), [audio](tasks/AUDIO.md), [tactile scenarios](tasks/TACTILE.md) and [humanoid examples](tasks/basketball/CONTROLS.md). |
| [Rendering](Rendering/README.md) | Explore [six film examples and seven Cycles profiles](Rendering/film/README.md), replay states in [MuJoCo or Blender](Rendering/replay/README.md) or inspect the [robot arm viewer](tasks/robot_arm_lab/README.md). |

Source code, small configurations and evidence records live in Git. The [versioned download](https://github.com/ExcitedButter/String/releases/tag/objects-20261116) holds 9.92 GB of replay archives. The [reproduction guide](REPRODUCIBILITY.md) distinguishes the seven replay packages, solver examples and ten reported hardware evaluations.

## Contributors and provenance

The [repository guide](GUIDE.md) covers the architecture, [contributors and upstream sources](GUIDE.md#contributors-and-provenance), task conventions and [commit protocol](GUIDE.md#commit-protocol-for-people-and-codex-agents). For changes, follow [AGENTS.md](AGENTS.md) and the instructions in the relevant module.

Licenses and attribution are recorded per component. See the [FEM license](String_World/FEM/LICENSE), [third-party notices](String_World/FEM/THIRD_PARTY_NOTICES.md) and [source provenance](String_World/ARCHITECTURE.md#source-boundary). This repository does not declare a single license covering every component and dataset.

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
