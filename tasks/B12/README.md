# B12 · Three grippers and a flexible strand

[Watch the two-camera film](https://excitedbutter.github.io/STRING_web/real-world.html?lang=en&group=science#reel-b12) · [任务影片](https://excitedbutter.github.io/STRING_web/real-world.html?lang=zh&group=science#reel-b12)

The three arms manipulate a passive strand and a curved piece over a dry,
flexible insert. Inspect the captured motion, then restart the solver at the
last exposure to measure how the gap changes when the grippers open. Both
parts use the same three-arm scene. Run the commands from the repository root.

## Replay all 15,284 frames

Python 3.11 and NumPy are enough to verify the capture and export a frame.
The optional viewer runs offline in a browser with WebGL 2 and gzip
DecompressionStream support.

```sh
export SW_OUT="$HOME/string-results"
python3.11 -m venv "$SW_OUT/env-b12"
. "$SW_OUT/env-b12/bin/activate"
python -m pip install -r tasks/B12/requirements.txt
python -B tasks/B12/inspect_replay.py --viewer --frame 12839
python -B tasks/B12/test_replay.py
```

Open `$SW_OUT/B12/B12.html`. The initial frame shows a handoff. Pick a
chapter, click the tension plot, use the arrow keys or append `#f=15283`
to the file URL. Close-up and Workcell follow the two recorded cameras.
Drag to orbit. The plot and table show recorded loads in mN. Each pixel
column in the plot keeps the highest tension in its frame range.
`points-12839.csv` contains the 988 node positions in millimetres.

| Frame (zero-based) | What to inspect |
| ---: | --- |
| 0 | Identify the three arms in the wider camera. |
| 12839 | Compare left and right loads during the handoff. |
| 15283 | Inspect the three grippers before starting the release experiment. |

The original exposure clock is 24 fps with 60 nominal samples per frame.
Frame `f` is shown at `f / 24` seconds and uses the last sample of that frame.
The web film encodes the same 15,284 pictures at 60 fps. The site selects
playback rate 0.4 for real time and 1 for 2.5×. The capture covers 636.833 s.
The offline viewer uses simplified shading and the recorded mechanical
geometry. The film also contains presentation scenery and a static prop.

### Reading the data

The reader in [inspect_replay.py](inspect_replay.py) joins four text files.
Running it without options verifies the trace without writing files. One
JSON line in each motion file corresponds to one exposure.

| Input under `replay/` | Layout |
| --- | --- |
| `scene.json` | Camera and array layout, 243 mesh instances, 133 chapter markers, original trace and movie hashes. |
| `geometry.jsonl` | Byte offset and numeric values for each shared vertex/index array, the static camera, radii and insert topology. |
| `points.jsonl` | Signed int16 differences. A nested `[n]` skips n zero deltas. Accumulate with int16 wrap, then divide by 500 for mm. The parts contain 210 strand, 672 insert and 106 arc nodes. |
| `rig.jsonl` | Moving camera, left, right and auxiliary transforms, then 12 readings. `null` repeats the preceding block. The nine loads are grouped by body, then arm, followed by displacement, gap and peak tension. |

The reader checks the 113,854,336 reconstructed bytes against the original
SHA-256. Tests compare the final three poses with the restart and all node
coordinates to within the 0.001 mm half-step of the display quantization.
The viewer is generated from [the template](viewer.html.in) and the
[shared WebGL renderer](../../Rendering/mesh_view.js).

## Restart from frame 15,283

This independent continuation uses the full-precision state, including
velocities and friction history. Only the three gripper commands are prescribed.
[bench.py](bench.py) defines the fixture. The build adds contact observation
to a private copy of the [String World binding](../../String_World/FEM/extensions/filament_contact/)
in the output directory. The numerical headers remain unchanged.

Use Linux, Bash, a C++17 compiler, Python development headers and Eigen 3.4.
If needed set `EIGEN` to the directory containing `Eigen/Core`. The reference
environment used GCC 13.3, CPython 3.11, NumPy 1.26.4, SciPy 1.15.3 and
pybind11 3.1.0. Use the environment above and leave Python assertions enabled.

```sh
export PYTHON_EXE="$(command -v python)"
# Four common frames and one frame after the branch point
bash tasks/B12/replay.sh both 3 5 "$SW_OUT/b12-smoke"

# The full 5.5 seconds, including the three-second observation window
bash tasks/B12/replay.sh both 3 132
python -B tasks/B12/friction_study/analyse.py "$SW_OUT/B12"
```

Each run reconstructs and checks 23 arrays from `input/`, builds the extension,
runs 26 contact and guide tests, and saves `$SW_OUT/B12/runs/<case>.npz`.
Choose a fresh output directory for a repeat. The optional fourth argument
sets that directory directly. Full runs are checked against [expected.json](expected.json)
when a matching case and depth exist. The baseline runs 63,360 solver steps
and ends at 0.950221 mm. The comparison command writes `comparison.csv` and
`curves.csv` for full runs, including the common starting exposure.

To test sensitivity, run `bash tasks/B12/replay.sh insert 3 132` in the same
output directory and repeat the comparison. The first argument selects the
strand and insert friction coefficients in [CASES](friction_study/solve.py).
`both` uses (0.69, 0.244), `insert` uses (0, 0.244), `cord` uses (0.69, 0)
and `neither` uses (0, 0). All cases share the first 240 nominal samples.
The second argument selects a refinement depth of 2–6 after that point.
The third selects 5–132 frames. Keep short smoke tests in a separate directory.

### Interpretation

The 15,284-frame capture records the original run. Only the final 132-frame
release experiment is solved here. The gap averages the horizontal
separation of two specified node pairs. The unloaded statistic requires
4,320 clear endpoint samples and 72 clear guide frames. Continued contact
leaves that statistic empty. Endpoint sampling can miss contact between
samples. These observations describe the dry simulated fixture over this
window. They establish neither persistent locking nor performance on tissue.
