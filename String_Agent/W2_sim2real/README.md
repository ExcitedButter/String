# W2 sim-to-real review

This source snapshot contains the W2 arm and camera review tools for STRING Agent. The runnable example checks a wrist policy against synthetic feedback. It does not connect to a robot, camera or controller.

The [shared sim-to-real harness](../harness/sim2real/README.md) handles motion archives, calibration inputs and reports. This folder contains the W2-specific checks. It is separate from the simulation task directory and does not register a new simulator task.

## Run the offline example

From the repository root, with Python 3.11, use the standard library to test the state transitions.

```sh
(
  cd String_Agent/W2_sim2real/actions/left_agent
  python3 -B -c 'import rehearsal; print({case: result["state"] for case, result in rehearsal.suite().items()})'
)
```

Only the synthetic round trip should return `COMPLETE`. A mismatched controller mode, batched reports or a refused return should yield `HOLD`. A fault, delayed report, frozen position or unintended axis change should yield `UNKNOWN`. A mismatch raises an exception.

To save a run outside the checkout, use a Python 3.11 environment with the [numeric dependencies](environment/requirements.txt) installed. Run these commands from the repository root.

```sh
export SW_OUT="$(mktemp -d)"
python3 -I -B String_Agent/W2_sim2real/actions/left_agent/agentic.py simulate
```

The runner prints the directory containing `agent.json`. Check for `SIMULATION_ONLY` and eight cases. The result records simulated transitions only. It cannot validate a physical trajectory, gripper feedback or clearance.

## Source map

| Directory | Purpose |
| --- | --- |
| [actions/left_agent](actions/left_agent/) | Static checks, a synthetic plant, supervisory decisions and verification of an individual joint step |
| [actions/dual_agent](actions/dual_agent/) | Offline per-arm replay from recorded inputs, without cross-arm collision validation |
| [actions/tube_pick](actions/tube_pick/) | Review images of an empty practice rack and check measurement completeness. Unmeasured dimensions stay null in the [template](actions/tube_pick/measurements.json). |
| [calibration](calibration/) | Tool geometry reviews, input validation and offline camera archive readers |
| [real_robot](real_robot/) | Report parsing, comparison and station-specific diagnostic tools |
| [environment](environment/) | Dependency pins and a [fictional device inventory](environment/robot-station.example.json) |

## Offline tests

The left-arm tests use a fake planner and synthetic reports. The image checks also require NumPy and OpenCV. Run the two suites separately from the repository root.

```sh
export PYTHONPATH="$PWD/String_Agent"
python3 -B -m unittest discover -s String_Agent/W2_sim2real/actions/left_agent
python3 -B -m unittest discover -s String_Agent/W2_sim2real/actions/tube_pick
```

Camera archive tests additionally require the [MCAP and Cap’n Proto packages](calibration/vkl/requirements.txt) and the upstream [Vilota schema files](https://github.com/vilota-dev/ecal-common/tree/f72a161c7cec6c30305025d30e1549d34ebe11de/src/capnp). Supply that pinned `src/capnp` directory locally as `calibration/vkl/vk-schema`. The synthetic tests use temporary recordings.

```sh
python3 -I -B -m unittest discover -s String_Agent/W2_sim2real/calibration/vkl
```

## Local data and hardware boundary

This export uses documentation addresses, synthetic device identities and example poses. It excludes physical station registration, measured profiles, controller history, images, recordings, vendor meshes and Python environments. The example inventory is separate from the live configuration file. Required private file digests are unavailable by design. Historical reviews need their matching private archives and calibration inputs.

The live diagnostics and macOS launchers were written for a specific station. Some open controller connections. The separate `station_session.py` contains a hardware motion interface and requires site-specific checks and local operator interaction. It is not part of the offline example. No real-device motion, contact, grasp or deployment is certified by this snapshot. Do not use the sample pose, device inventory or tool constants as a physical calibration. Keep local inputs and run directories outside Git.
