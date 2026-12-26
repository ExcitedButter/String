# Robotics backend

This directory provides fixed-base articulated rigid-body simulation through the official MuJoCo bindings. The browser runtime is pinned to MuJoCo 3.7.0. The native importer and metrology checker use the matching Python package.

| Interface | Inputs and outputs |
| --- | --- |
| `session.mjs · compileScene` | Compiles MJCF and mesh bytes in a temporary WASM filesystem. A session owns its model, data, joint mapping, target ranges and TCP site. |
| `target / step / snapshot / restore` | Joint targets in radians go to position actuators. Step calls the physics engine at the XML time step. Snapshots round-trip `mjSTATE_INTEGRATION`. Simulation state includes actuation, controls, applied forces, constraint warm start and time. After restoring, forward evaluation refreshes derived geometry and sensors. |
| `import_urdf.py` | A fixed-base URDF, drive specification and optional ROS package directories produce an MJCF model, mesh files and an input manifest. URI resolution and original visual/collision geometry precede compilation. Each moving link requires positive mass and a physical inertia tensor. |
| `check_tcp.py` | Given a compiled MJCF and synchronized encoder/external TCP measurements in the same base frame, reports position RMS, P95, maximum and per-axis mean bias in mm. |

The current arm controls expect one position servo per directly driven hinge with unit gear. Speed limits from URDF are retained as metadata; emulation of the firmware trajectory generator, delays, torque-speed envelope, motor thermal limits and current loop remains model-specific. MJCF units are metres, kilograms, seconds and radians. Each external controller must supply its own internal state if it needs to resume from a past frame. The demonstration's controls use targets stored in the MuJoCo state. Camera view is independent of physics.

See the [design bench, setup and validation](../../../tasks/daily_life/robot_arm_lab/README.md). The solver has no dependency on the task, a robot vendor or a browser renderer.
