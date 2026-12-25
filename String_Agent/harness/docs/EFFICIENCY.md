# Efficient code, experiments and storage

Estimate compute, memory and output growth at task scale when designing an implementation. Remove redundant work before increasing resource use. Record performance and scientific or engineering acceptance separately. Throughput depends on the object and task.

The lead agent and `efficiency_auditor` share these rules. See [optional reviews](../subagents/README.md) for read-only scope, evidence, reports and scheduling.

## Design the execution loop

- Limit the hot loop to current control, integration and required failure checks. Keep per-step guards for force, penetration and finite values. Build dictionaries, lists, formatted output and full contact records only at sample points or on exceptions.
- Resolve model identity, name-to-ID maps, fixed arrays, topology and invariants during initialization. Reuse buffers and batch array operations. Keep model loading, large-file hashing, process launches and historical scans out of the step loop.
- Reuse native results. Check for duplicate forward, collision and constraint solves. Before reordering calls, verify control caches, force evaluation time and integration semantics. Controllers and diagnostics must read current data.
- Schedule rendering, full analysis, compression and large writes at the relevant stage. Select diagnostic resolution for the question. Persist anomalies and recovery checkpoints reliably.
- Identify the caller, protected invariant and stage of each checker. Check code, tests, schemas and documentation before retiring redundant or superseded entry points with no consumer or independent purpose. Keep failure detection, stage gates and numerical guards even when they rarely fire. Run expensive optional inspections on demand.

## Measure costs and choose experiments

Before a long run after a substantial change to frequent I/O, diagnostics, initialization or another expensive path, reuse a reliable baseline or measure elapsed time and artifact growth in a representative window. Include the affected contact and control conditions. Check the full event separately. A small edit need not trigger a full benchmark when a valid measurement already covers its implementation.

| Measure | Definition |
| --- | --- |
| Simulation cost ratio | End-to-end wall seconds divided by elapsed simulated seconds. Lower is faster. Declare startup, writing and validation costs included. Use elapsed time even for a nonzero starting clock. |
| Cost per step | `1000 * loop_wall_s / integration_steps` in ms per integration step. Declare the timed region. Solver iterations and optimizer iterations are separate counts. |
| Cost breakdown | Measure solving, control, guards and diagnostics, serialization and I/O, and rendering as needed. Identify nested measurements to prevent double counting. Line counts give no timing evidence. |
| Resources and files | Actual CPU and GPU use, peak memory where relevant, output bytes and growth. An allocated GPU may remain unused. |
| Experiment yield | Events passed, explanations ruled out and failures understood per elapsed time. Reuse existing event reports. Stable simulation time alone says little about progress. |

Record hardware, concurrent load, code and model identity, integration and solver settings, window and diagnostics. Compare under equivalent conditions. Treat shared-host variance and isolated short samples cautiously. Mark missing measurements unknown.

Estimate completion time and output size using comparable runs. Select windows and concurrent independent candidates within budget. If the forecast exceeds the plan or performance drops materially, distinguish solver work, duplicate calls, Python diagnostics, I/O and contention. Correct the implementation, narrow the discriminating test or change scheduling. Avoid duplicate launches on a saturated host.

Fix confirmed, behavior-preserving reductions in redundant work before the next affected run. Keep an active experiment's code and inputs intact through completion. Update cumulative telemetry with bounded summaries or new records, preserving sampling, final interfaces, anomalies and restart state. Avoid serializing or synchronizing the entire history each time. Reuse runner, progress and report measurements. Retain an expensive check until an equivalent replacement has been demonstrated.

See the [recommended fitting search](PHYSICAL_IDENTIFICATION.md#recommended-search). Optimize useful evaluations per wall second and total cost. Increase concurrency while resources permit and throughput improves. Reduce contention when it stops helping. Use ordinary Python for numerical loops and waiting. Involve the lead at batch completion, on exceptions or when a research decision is needed. Keep the existing timeouts, progress and recovery checks without adding agents or persistent managers.

Before adopting a speedup, compare the relevant trajectories, complete recoverable state, forces, contacts, alerts and failure decisions on identical inputs. Measure the performance gain in the same scope. Changes to materials, mesh, time step, integration or solver precision require a separately versioned physics or numerical experiment under the existing freeze and acceptance contracts.

## Artifact lifetime

Record sizes, consumers, dependencies and restart uses before cleanup. Retain the current best candidate, adoption chain, frozen assets, raw evidence, necessary rollback checkpoints, failure evidence and files referenced by acceptance. After checking for active writers, remove unreferenced previews, duplicate exports and reproducible caches within the authorized scope. Leave a concise record of paths, reasons and bytes freed.

Migrate or retire hashed or ledger-referenced files explicitly and update references first. If the current interface cannot do this safely, keep the files. Generate only what supports the claim, diagnosis and recovery. Use compact arrays and summary indexes. Avoid copying large arrays into JSON, text or model context.

Include cleanup and profiling in the plan. Reuse checkers and reports across runs. See the [runner](STATE_CONTRACT.md#runner) for timing, progress and timeout fields. Each task implements component profiling and the performance adoption decision. These rules do not imply an automated performance threshold.
