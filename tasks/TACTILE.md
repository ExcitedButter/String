# Tactile tasks

For the ten MuJoCo scenes, use the [4.0.1 environment and Wave assets](../Rendering/tactile/README.md).
The replay viewer and the basketball controller have separate dependency versions.

- [fem harp_sensing](harp/tactile/README.md#harp_sensing): saved-run harp sensing.
- [fem probe tasks](harp/tactile/probes/README.md): seven runnable IDs and eight presentation
  variants (vibration includes the mute clip), each with a named section.
- [mujoco scenes](../Rendering/tactile/README.md#the-scenes): ten force-dependent Sharpa-hand
  scenes, each with a named section and a `python -B tasks/tactile.py <id>` entry point.

Only scene definitions, task-specific visualization/evaluation, configurations
and curated results live here. Shared sensor/force code and implementation tests
are in [String_World/Tactile](../String_World/Tactile/README.md).
Use the root README for portable setup and task/commit conventions.
