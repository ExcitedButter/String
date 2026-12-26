# Tactile sensing

Tactile means touch at the fingertip. [tacmap.py](tacmap.py) and
[raycast.py](raycast.py) map contact geometry onto sensor pixels.
[Sharpa assets](assets/sharpa/) contain the shared registration data.

| Adapter | Sensor input | Interpretation |
| --- | --- | --- |
| [backends/fem](backends/fem/) | Saved FEM meshes and hand motion | Reconstructs indentation and the elastic normal penalty. Missing velocities prevent recovery of damping and friction. |
| [backends/mujoco](backends/mujoco/) | MuJoCo hand state and contact forces | Computes geometric depth and reads normal and tangential forces from the solver. |

The two adapters use different contact models. Their maps share a sensor
convention. Both are simulations. [Finger control](../../../String_Agent/harness/manipulation/pinch.py)
belongs with the robot. The [scene guide](../../../tasks/TACTILE.md) covers the
ten MuJoCo recordings and the [harp probes](../../../tasks/daily_life/harp/tactile/README.md)
cover the FEM path. [Diagnostics](../../../Rendering/harness/tactile/) are optional.
