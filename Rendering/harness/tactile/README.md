# Tactile diagnostics

The [task guide](../../../tasks/TACTILE.md) covers sensor setup, scene IDs,
sample-level comparisons and physical limits. This harness consumes a completed
run. It does not run a contact simulation.

| Tool | Input and output |
| --- | --- |
| [report.py](report.py) | Print a Markdown table from scene summaries. Use `--archived` for the [reference table](results_table.md). |
| [diagnostics.py](diagnostics.py) and [viz.py](viz.py) | Display a recorded scene alongside contact maps and force traces. Use the task's MuJoCo 4.0.1 environment plus Matplotlib, Pillow and ImageIO with FFmpeg. |
| [fem.py](fem.py), [harp.py](harp.py), [probes.py](probes.py) | Present [FEM harp and string probe recordings](../../../tasks/daily_life/harp/tactile/README.md). |

The MuJoCo reader requires the saved XML, the matching Wave assets at their
recorded location, `states.npz`, `view.json` and `tacmap.npz`. Its pose display
uses forward kinematics at saved coordinates. It reads the force and depth
traces directly. Use `--output` with a new file outside the checkout.
