# Rendering harnesses

Select a harness by the result you want to inspect. Simulation, sensor
measurement and robot control can all run independently.

| Harness | Input | Responsibility |
| --- | --- | --- |
| [audio](audio/) | Sound and scene traces | Listening controls, synchronized views and harp playback |
| [bimanual](bimanual/README.md) | Saved FEM runs and task camera presets | Capture, geometry audit, Cycles and encoding |
| [experience](experience/) | Events and Schemas | Optional evidence reports |
| [film](film/README.md) | Material and field data | Lighting, scalar fields and camera profiles |
| [pipette](pipette/README.md) | Pour simulation | Close-up liquid views |
| [replay](replay/README.md) | Saved surfaces or recorded motion | MuJoCo and Blender replay, surgery and basketball views |
| [robot_arm](robot_arm/) | Arm description and solved state | Interactive arm controls and display |
| [self_evolution](self_evolution/) | Verified numerical trial history | Standalone comparison of code, scores and modes |
| [studio](studio/README.md) | GLB, Blender scenes and web chapters | WebGL and Cycles rendering, browser capture and frame scheduling |
| [tactile](tactile/README.md) | Sampled states and tactile traces | Sensor maps and force plots |
| [wet_lab](wet_lab/README.md) | Evaluated meshes and recorded camera views | Cycles lighting, prop replacement, rigid motion and color finishing |

The [viewer modules](../viewers/) are shared across displays. Historical
scripts in [source](../source/) retain their original paths for provenance.
