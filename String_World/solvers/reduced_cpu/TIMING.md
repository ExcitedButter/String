# Timing and physical checks

Tested on Linux x86-64 with one Intel Xeon Platinum 8480+ CPU thread,
GCC 13.3.0 with `-O3`, Python 3.11.14, no GPU and no rendering.
The native source digest printed by the benchmark was
`cffb66940ecad19cd1e3d52e256da1a1015ea5b1832fe18eefe243e9a6bfd3cf`.

## Balanced, no pacing

Each row covers three fresh 10-second simulations at 60 Hz. RTF is simulated
seconds divided by elapsed wall seconds, reported as the median of three runs.
The p99 column takes the largest per-run 99th percentile. Timing includes
Python calls, integration, constraints, validity checks, state readback and,
where enabled, audio synthesis and sample readback. It excludes compilation,
initialization, separate warmup, bulk field copies, report I/O, device playback
and external agents.

| Enabled | RTF | Worst p99, ms | Maximum, ms | Over 16.67 ms |
| --- | ---: | ---: | ---: | ---: |
| Air | 85.28× | 0.203 | 0.226 | 0 / 1,800 |
| Liquid | 13.67× | 1.554 | 4.219 | 0 / 1,800 |
| One rigid sphere | 1,176.99× | 0.017 | 0.023 | 0 / 1,800 |
| Soft body (cloth) | 12.51× | 1.344 | 1.459 | 0 / 1,800 |
| Elastic solid | 12.42× | 1.355 | 1.395 | 0 / 1,800 |
| Impact audio with its rigid source | 576.06× | 0.035 | 0.047 | 0 / 1,800 |
| Air, liquid, sphere and cloth | 5.88× | 3.183 | 3.263 | 0 / 1,800 |
| **All six** | **3.89×** | **4.633** | **4.769** | **0 / 1,800** |
| All six with rope in place of cloth | 5.37× | 3.473 | 3.596 | 0 / 1,800 |

During a separate **30-second paced run** of all six components, every one
of 1,800 scheduled updates completed before its deadline. The p99 including
wakeup was 8.217 ms and the maximum was 11.114 ms. Elapsed RTF with pacing
was 1.00×. Compute alone was 3.23×. Operating system scheduling, CPU load
and changes to the scene can all affect deadlines.

## Resolution sweep

Three six-second trials per preset with all six components gave the following
results. The density metric is the largest positive SPH density error relative
to the initial rest-lattice normalization. Run `--tune --seconds 6 --repeat 3`
to repeat the sweep.

| Preset | Median RTF | Worst p99, ms | Peak density error | Peak cloth strain | Minimum block volume ratio | Peak CFL |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Fast | 11.55× | 1.714 | 16.25% | 3.17% | 0.99959 | 0.272 |
| Balanced | 3.91× | 4.735 | 8.67% | 3.77% | 0.99983 | 0.234 |
| Fine | 1.41× | 12.765 | 22.87% | 4.19% | 0.99978 | 0.350 |

Fine has the densest spatial sampling. Balanced had the lowest peak
compression. Its liquid mass stayed at 17.496 kg. In ten seconds the sphere
contacted cloth and liquid, and the synthesizer emitted 480,000 samples
with a peak magnitude of 0.772. The suspended block moved under gravity
and drag without touching the sphere. [Tests](tests/test_realtime.py)
also cover impulse response, decay, volume preservation, momentum exchange,
settling, free flight, bounce, air divergence, fixed supports and controls.

## Comparing other scenes

For the 71-axis robot with two Sharpa hands, see the [native basketball
timings](../../../tasks/Olympics/basketball/README.md#benchmark-a-generated-trial). They
compare three integrations on the same commands, including missed deadlines
and trajectory drift. A 1 ms preview changed the walking dribble by metres.

Elapsed video duration alone gives no measure of solver throughput. For
example, the original [shell and air demonstration](../AERO/README.md#reproducing-the-h100-scene-s8)
records roughly 70 minutes for 2.4 s on an RTX 4090. The original
[MPM water demonstration](../MPM/README.md) records about 117 s for 3.6 s,
and the [harp](../FEM/README.md) about 8.6 minutes for 22.5 s on a 3090 Ti.
Those timings include each runner's own overhead. They come from earlier
runs with different physics, resolutions and hardware. Changing a playback
frame rate does not change these costs.
