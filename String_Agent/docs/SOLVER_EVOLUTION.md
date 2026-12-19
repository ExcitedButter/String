# Write and test a string solver

Choose a string and a tolerance. The harness writes a Python integrator, runs
it, measures displacement error and uses the measurement to choose the next
edit. The default writer has a small, deterministic set of methods. It runs
offline. To have a coding agent invent a different update, use the manual or
executable writer interface below.

From a full checkout on Linux, use Python 3.10 or newer with NumPy. No GPU,
API key, video or download of replay states is needed. Set `H4D_PYTHON` to
select a different interpreter. Choose a new directory outside the checkout.

## Reproduce the four chains

The [film chapter](https://excitedbutter.github.io/STRING_web/?chapter=self-evolution)
uses four small, dimensionless chains. Run the same search locally and listen
to the damped responses generated from the accepted states.

```sh
export SW_OUT="$HOME/string-runs"
bash String_Agent/harness.sh evolve-solver "$SW_OUT/chains" --film
bash String_Agent/harness.sh evolve-solver "$SW_OUT/chains" --verify
```

Open `$SW_OUT/chains/report.html` offline. Pick a round, choose a chain and
drag the slider. The plot uses measured samples of its first mode. Each round
records the proposed source, the diff from the best candidate and the checks.

| Candidate | Measurement | Next edit |
| --- | --- | --- |
| Free ends, one 2 ms step | The supports move | Pin both positions and velocities |
| Fixed ends, one 2 ms step | All four values of hωₘₐₓ exceed 2 | Subdivide the interval |
| Fixed ends, 1250, 1600, 2000 and 2500 steps | All four chains and damped modes pass | Export `solver.py` and `response.wav` |

The [worker](../h4d/evolution/chains.py) tests the first mode, the fastest
mode and a repeatable mixed state on each of 16, 20, 24 and 28 intervals.
It stops an unstable coarse trial after one update. The [judge](../h4d/evolution/film.py)
computes the largest frequency from the stiffness matrix. It checks both
supports to 10⁻⁹, hωₘₐₓ < 2, the relative change in the modified energy
below 10⁻⁹ and the discrete equations to 10⁻¹⁰. A stationary solver can
preserve energy but fails the equations.

For each chain the worker also integrates one damped mode at 48 kHz.
The judge checks the trapezoidal equations and energy balance to 10⁻¹⁰
over 24,000 samples and measures energy decay after the first 256.
The [audio example](../h4d/evolution/film_report.py) bins the left support
reaction over 2 ms and convolves it with that mode's impulse response.
Each half-second example is normalized separately, in order of increasing
frequency from 220 to 880 Hz. This tests discrete updates and illustrates
sound synthesis. It does not validate an instrument or a physical robot.

To edit a round, start with `--film --step` and use the same
[`--resume` workflow](#have-a-coding-agent-write-the-next-change) as below.
The chain candidate implements `substeps(case)`, `step(x, v, tau)` and
`body(q, u, dt, omega, zeta)`. The brief in `NEXT.md` defines the units,
array shapes and equations. The chain configurations are fixed. Note,
pluck, control and RMS options apply only to the separate A4 example.

## Compare the A4 string with its analytical solution

```sh
export SW_OUT="$HOME/string-runs"
bash String_Agent/harness.sh evolve-solver "$SW_OUT/a4"
bash String_Agent/harness.sh evolve-solver "$SW_OUT/a4" --verify
```

Open `report.html` in the experiment folder. Select a round and move the
time slider. The solid curve shows the analytical reference and the dashed
curve shows the candidate. Expand the code below the plot to see the exact
change. The trace, diff, solver, score and finite-run receipt stay together
in each `round-XX` folder. The root `solver.py` appears only after success.

### What the agent changes

The [harp geometry](../../String_World/FEM/asset/harp/harp_layout.json)
provides tension, mass per length, bending stiffness, damping and node spacing.
The A4 trial releases a 1 mm triangular displacement at node 82 from rest.
Nodes 0 and 123 stay fixed. There are 122 free nodes and ten samples from
2 to 20 ms, giving 1,220 displacement comparisons in metres before conversion
to micrometres. The default threshold is strictly below 1 µm RMS.

| Round | Single change | Substeps per 2 ms | Typical primary RMS in µm |
| --- | --- | ---: | ---: |
| 1 | Start with backward Euler | 1 | 385.221936 |
| 2 | Refine time at the same method | 504 | 82.019671 |
| 3 | Switch to a velocity-first update at the same step size | 504 | 3.332727 |
| 4 | Halve the step size | 1,008 | 1.474719 |
| 5 | Halve it again | 2,016 | 0.696196 |

The first refinement follows the film's clock. The writer tests the amplitude
ratio for excess damping and later refines time while the error improves.
Everything in the table is measured again on each run. A looser target can
stop early. To test another case, choose a note present in the harp layout
and an interior pluck node.

```sh
bash String_Agent/harness.sh evolve-solver "$SW_OUT/other" --note A4 --pluck-node 60 --target-um 4
bash String_Agent/harness.sh evolve-solver "$SW_OUT/two-plucks" --require-control
```

A second run within each trial moves the pluck and halves its height. Its
error is reported separately. At round 5 the second A4 pluck has about
1.671 µm RMS error. With `--require-control`, both must pass. Round 6 gives
about 0.339 and 0.664 µm. For this mode the larger RMS determines improvement.

## Have a coding agent write the next change

```sh
job="$SW_OUT/with-agent"
bash String_Agent/harness.sh evolve-solver "$job" --step --require-control
```

Give your coding agent the following request in the same workspace.

> Read NEXT.md and the last score. Write a new candidate.py that changes
> one part of the time integrator. Do not edit earlier trials or the reference.
> Explain the expected effect, then test the candidate on the same problem.
> If the error increases, compare it to the best previous solver before trying
> the next change.

Review the file before running it. Use a trusted writer and trusted Python
source. Candidate code runs with the current user's permissions. A supervised
process and time limit do not provide a security sandbox.

```sh
bash String_Agent/harness.sh evolve-solver "$job" --resume \
    --candidate "$job/candidate.py" --reason "Test a midpoint velocity update"
bash String_Agent/harness.sh evolve-solver "$job" --verify
```

For an unattended coding agent, provide an executable wrapper implementing
a text interface. It receives the brief, parameters, most recent feedback
and best source on standard input. It must return just Python source on
standard output, with diagnostics on standard error. A wrapper can call a local
model or a service you have chosen. Review what the wrapper sends before use.
No shell command is assembled from the text. The writer timeout is 180 seconds,
with 60 seconds per A4 trial and 90 seconds per four-chain trial.

```sh
bash String_Agent/harness.sh evolve-solver "$SW_OUT/writer" \
    --writer "$HOME/bin/my-solver-writer" --require-control --max-rounds 6
```

For a single harp string, implement `solve(problem)` with a float array of shape
`(problem["samples"] + 1, problem["nodes"])` in metres, including the
initial state and both endpoints. The runner calls it twice. Each call must
use the supplied inputs. The writer never needs the reference trace.

## Review and resume

- `--step` pauses after one trial. `--candidate` tests one file. Use `--resume`
  with the original directory to continue. The original target and physics
  stay fixed. `--max-rounds` counts all trials, including prior trials.
- If the budget ends, a candidate fails or a command returns nonzero, inspect
  `round-XX/score.json` and `round-XX/run/stderr.log`. Earlier trials remain.
  A solver that regresses does not replace the best solver.
- `--verify` checks inputs, worker and output identities and recomputes the
  scores and code diffs from the recorded trials. For the four chains it
  also checks the judge and regenerates the audio for byte comparison.
  Keep the checkout and its
  environment in place for this check. The HTML report can move independently.
- `bash String_Agent/harness.sh inspect-run "$job/round-01/run"` reads the
  standard experiment receipt. A completed process can still miss the target.

The [single-string reference](../../String_World/Audio/string_modes.py) solves each mode
of the same spatial grid analytically. The generated solver uses direct
nodal time integration. The [independent checks](../../String_World/Audio/test_string_modes.py)
compare the reference with single-mass motion and a matrix exponential.
The scope is a linear string under tension with fixed ends, including bending
and damping. A passing result does not establish accuracy with finger contact,
a soundboard, different spatial resolution or hardware. No task physics is
adopted, frozen or modified by this exercise.
