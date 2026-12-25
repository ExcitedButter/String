# Robot tools from the Sharpa hand demo

The kinematics and the robot bench of the YAM arm with the Sharpa Wave hand, copied from the hand demo for the
teaser's IK throw (`tool/plane/gen_throw_motion.py`, S4 §2) and its bake (Task 3).

- **Upstream:** the hand demo repository, <https://github.com/ZiXuanVickyLu/sharpa_hand_demo> (local clone
  `E:\Github\sharpa_hand_demo`), commit `442f7ef` (2026-09-30), copied on 2026-10-06.
- **Copied:**

  | Here | Upstream |
  | --- | --- |
  | `yam_kin.py` | `tool/ik/yam_kin.py` |
  | `robot_scene.py` | `tool/robot/robot_scene.py` |
  | `roborender_sim/__init__.py`, `roborender_sim/robots.py` | `tool/robot/roborender_sim/` |

  The robot description they load, the two arms' URDFs and the meshes they reference (the right arm's, S4; the left
  arm's, S5 Task 1, 2026-10-08), is in `asset/aero/robot/` (upstream's `asset/robot/yam_sharpa/`); its README carries the
  meshes' licenses.
- **Environment:** `uv sync --project tool/plane --group robot` (newton 1.6.1 and warp-lang 1.18.0, locked in
  `tool/plane/uv.lock`). The tools build the Newton model on the CPU.
- **Self-test:** `cd tool/robot`, then `uv run --project ../plane python yam_kin.py`: the numpy forward kinematics
  against Newton's over random poses, the analytic point Jacobian against finite differences, the FK time and
  the collision proxies. On Windows 11 (2026-10-06): FK max |diff| 1.84e-05 (centimetres and rotation entries;
  Newton's model is float32), Jacobian max |diff| 9.35e-06, 0.28 ms per FK, 301 proxy spheres. The Newton-backed
  `ArmKin` is therefore the IK path of the throw; the URDF-only fallback of S4-R5 was not needed. With the left
  arm's URDF added (S5 Task 1, 2026-10-08) the bench builds both arms (43 links and 28 joints each) and the self-test
  runs on both: 40 random poses, FK max |diff| 1.91e-05, Jacobian max |diff| 2.34e-05, 0.29 ms per FK, the hand mirror
  map all +1 (the same joint values give the mirrored posture), 301 proxy spheres per arm, at home a table clearance of
  9.3 cm and an arm-to-arm clearance of 32.7 cm. The right arm's forward kinematics in the two-arm bench reproduce the
  committed throw's link transforms exactly (max difference 0.0).

## Local deltas

| File | Change | Why |
| --- | --- | --- |
| `robot_scene.py` | `_robots.ASSETS_DIR` points at `asset/aero/robot` (upstream: `asset/robot`) | the robot description lives with the teaser's assets |
| `roborender_sim/robots.py` | `add_yam_sharpa` reads `ASSETS_DIR / f"yam_sharpa_{side}.urdf"` (upstream: `ASSETS_DIR / "yam_sharpa" / ...`) | `asset/aero/robot` holds the URDF itself: upstream's `yam_sharpa/` directory flattened, the URDF's relative `meshes/...` paths kept |
| `robot_scene.py` | `YamSharpaBench` builds only the arms whose URDF is present (an absent arm is `None`), and `active` falls back to the arm that exists | S4 had only the right arm; with the left arm's URDF (S5 Task 1) the bench builds both, and nothing else changed (the right arm's forward kinematics are bit for bit the committed throw's) |
| `yam_kin.py` | the self-test (`__main__`) runs its checks on the arms present, the two-arm ones (the hand mirror map, the arm-to-arm clearance) only when both are | as above; the library code (`ArmKin`, the IK terms, `Proxies`) is unchanged. With both arms the self-test also runs the two-arm checks: the hand mirror signs (all +1) and the arm-to-arm clearance at home |

The docstrings still name upstream's paths (`asset/robot/yam_sharpa`, `tool/ik`); the code above is what runs.

## License

The copied code is under the hand demo's MIT License:

```
MIT License

Copyright (c) 2026 Zixuan Lu

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

The robot meshes and the URDF are not covered by it: the I2RT YAM arm's meshes are MIT (copyright I2RT), the
Sharpa Wave hand's meshes are under Sharpa Robotics' terms (<https://github.com/sharpa-robotics/sharpa-urdf-usd-xml>),
redistributed for rendering only; see `asset/aero/robot/README.md`.
