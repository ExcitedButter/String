# Reusable tactile simulation

`fem/` holds Tacmap maps, ray casting, registered hand geometry and the conversion
of saved FEM states to tactile images. Normal forces reconstruct the elastic
normal penalty only; unrecorded velocities cannot supply damping/friction.
This adapter does not change the original hand's kinematic dynamics.

`mujoco/` holds the MuJoCo hand/force/sensor adapter, sensor maps and pinch IK.
It is an independent Tacmap implementation and needs the external Sharpa Wave
hand assets (`SW_SHARPA_WAVE`). Backend tests remain with their implementations.

Scenes, generators, recorded outputs and their detailed physical limitations are
in [FEM tasks](../../Objects/tactile/fem/README.md) and
[MuJoCo tasks](../../Objects/tactile/mujoco/README.md). See the root README for
setup, directory ownership, provenance and commit rules.
