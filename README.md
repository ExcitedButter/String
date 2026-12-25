<div align="center">

# STRING

**A Schema-Thinking Robot Agent That Learns from Embodied Experience in a Multiphysics World**

[Zhi Cao](https://excitedbutter.github.io/)<sup>1,3,\*</sup> &nbsp;&nbsp; [Zesen Zhao](https://www.linkedin.com/in/zesen-zhao-b1b859244/)<sup>1,\*</sup> &nbsp;&nbsp; [Zixuan Lu](https://zixuanvickylu.github.io/)<sup>2,\*</sup> &nbsp;&nbsp; [Yining Hong](https://yininghong.com/)<sup>3,\*</sup> &nbsp;&nbsp; [Peihao Li](https://peihao.li/)<sup>4</sup> &nbsp;&nbsp; [Yin Yang](https://yangzzzy.github.io/)<sup>2</sup><br>
[Zhuoqing Mao](https://web.eecs.umich.edu/~zmao/)<sup>5</sup> &nbsp;&nbsp; [Chenfanfu Jiang](https://www.math.ucla.edu/~cffjiang/)<sup>6</sup> &nbsp;&nbsp; [Li Fei-Fei](https://profiles.stanford.edu/fei-fei-li)<sup>3</sup> &nbsp;&nbsp; [Jiajun Wu](https://jiajunwu.com/)<sup>3,†</sup> &nbsp;&nbsp; [Huang Huang](https://qingh097.github.io/)<sup>3,†</sup>

<sup>1</sup>University of Michigan &nbsp;&nbsp; <sup>2</sup>University of Utah &nbsp;&nbsp; <sup>3</sup>Stanford University &nbsp;&nbsp; <sup>4</sup>University of California, Berkeley<br>
<sup>5</sup>University of Southern California &nbsp;&nbsp; <sup>6</sup>University of California, Los Angeles

<sup>\*</sup>Equal contribution &nbsp;&nbsp; <sup>†</sup>Equal advising

[**Paper**](https://arxiv.org/abs/2611.39251) &nbsp; · &nbsp; [**Project**](https://excitedbutter.github.io/STRING_web/) &nbsp; · &nbsp; [**Video**](https://excitedbutter.github.io/STRING_web/#film) &nbsp; · &nbsp; [**Replay data**](https://github.com/ExcitedButter/String/releases/tag/objects-20261116) &nbsp; · &nbsp; [**Reproduction guide**](REPRODUCIBILITY.md) &nbsp; · &nbsp; [**Citation**](#citation)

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

- **[STRING World](String_World/README.md)** simulates how robots interact with solids, cloth, fluids, grains, strings and air.
- **[STRING Agent](String_Agent/README.md)** plans robot actions and checks the results using motion, contact forces and sensor readings from STRING World.

## Start here

Open this repository in your coding assistant. Attach a reference video and paste this prompt.

```text
Use the STRING solver and STRING harness to recreate this pour.
Start from tasks/water_pour. Match the tilt and timing in the video,
move the beaker 5 cm to the right, and measure how much water lands inside.
```

Open [`docs/easy-start.html`](docs/easy-start.html) locally to preview your video and build a prompt.

Run the checks with Python 3.11 and Git.

```sh
git clone https://github.com/ExcitedButter/String.git
cd String
python3 -B tasks/validate_repository.py
python3 -B -m unittest discover -s tasks
```

### Reproduce a task

[Choose a task](tasks/README.md#task-directory) or replay the paper box example with Python 3.11 and `uv`.

```sh
export SW_OUT="$HOME/string-runs"
python3 -B tasks/run.py --list
python3 -B tasks/run.py box --plan
python3 -B tasks/run.py box --setup
python3 -B tasks/run.py box --check
python3 -B tasks/run.py box
```

[Reproduction guide](REPRODUCIBILITY.md) · [Group commands](tasks/README.md#check-a-group-of-tasks) · [Reproduction and safety report](SAFETY_CHECK.md)

## Explore the release

| Directory | What you can do |
| --- | --- |
| [String_World](String_World/README.md) | Run [solvers](String_World/solvers/) and inspect [sensor models](String_World/sensors/README.md). |
| [String_Agent](String_Agent/README.md) | Plan actions for [humanoids](String_Agent/harness/humanoid/) and [robot arms](String_Agent/harness/robot_arm/). |
| [tasks](tasks/README.md) | Browse [task examples](tasks/README.md#task-directory) and [replay libraries](tasks/README.md#object-replay-and-experience-libraries). |
| [Rendering](Rendering/README.md) | Render scenes in [WebGL or Blender](Rendering/harness/studio/README.md). |

[Download replay data](https://github.com/ExcitedButter/String/releases/tag/objects-20261116)

## Contributors and provenance

[Contributors and upstream sources](GUIDE.md#contributors-and-provenance) · [Contribution guide](AGENTS.md)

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
