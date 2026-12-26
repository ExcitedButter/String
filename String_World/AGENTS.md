# Simulator implementation

Follow the root README and AGENTS.md. Reusable physics/sensor/audio code and
solver-side tests belong here; task scenes, policies, evaluation and task data
belong in tasks. Do not import task implementations into a simulator module.

Keep the distributed AERO, FEM and MPM sources, manifests and licenses under
`solvers/` byte-for-byte. Add solver changes under the relevant extensions
or integrated backends. Keep sensor models under `sensors/`. Put adapters,
measurements, build tools and solver experiments under `harness/`. Use
`paths.py` and `env.sh` for portable paths.
Bimanual patches are explicit build variants, not an implicitly changed stock
FEM solver. Record backend/build/patch choices in the consuming task README.

For code changes, run targeted checks and state model/dependency limitations.
For numerical changes, syntax/import validation is insufficient: report relevant
physical regression evidence. Keep caches and run outputs under SW_OUT.
