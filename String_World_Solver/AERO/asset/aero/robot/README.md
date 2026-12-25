# The YAM arms with the Sharpa hands

Copied from the hand demo (<https://github.com/ZiXuanVickyLu/sharpa_hand_demo>, commit `442f7ef`,
`asset/robot/yam_sharpa/`), at the URDFs' relative paths. `tool/robot` loads them (see its README).

- The **right** arm, for the teaser's IK throw (`tool/plane/gen_throw_motion.py`) and its bake (S4): `yam_sharpa_right.urdf`
  and the 31 meshes it references (`meshes/yam/`: base, link1-link5; `meshes/right_hand/`: 25 files).
- The **left** arm, added in S5 Task 1 (2026-10-08) from the same commit with the same attribution, for the arm that holds
  the glide scene's dryer (`tool/plane/pose_dryer_arm.py`): `yam_sharpa_left.urdf` and the 25 files of
  `meshes/left_hand/` it references (the six YAM meshes of `meshes/yam/` are the right arm's: both URDFs name the same
  files). The demo's other files in `meshes/left_hand/` (the ones the URDF does not name) are not copied.

The demo's README follows verbatim.

---

# Robot description used by the render tool

* `yam_sharpa_left.urdf`, `yam_sharpa_right.urdf`: the two arm-plus-hand assemblies the renderer replays (assembled for this project).
* `meshes/yam/`: the meshes of the I2RT YAM arm, from https://github.com/i2rt-robotics/i2rt (MIT, copyright I2RT; license below).
* `meshes/left_hand/`, `meshes/right_hand/`: the meshes of the Sharpa Wave hand, from https://github.com/sharpa-robotics/sharpa-urdf-usd-xml; see that repository for its license terms (Sharpa Robotics).

These files are redistributed only so that the clips can be re-rendered; they are not covered by this project's MIT license.

## I2RT YAM license

MIT License

Copyright (c) I2RT Robotics

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the “Software”), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED “AS IS”, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
