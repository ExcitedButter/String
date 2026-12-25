# Reusable audio models

[string_modes.py](string_modes.py) gives the exact time response of a discrete
stiff string released from rest with both ends fixed. It solves each underdamped
mode analytically, independently of the agent's numerical integrator.
It excludes the harp body, contact and room response. Run
`python -B -m unittest String_World.sensors.audio.test_string_modes` with NumPy and SciPy
to compare against a single oscillator and a first-order matrix exponential.

The impact model in [physaudio.py](physaudio.py) combines elastic modes,
Hertz impacts, bending plates and room acoustics. The half-sine spectrum
uses its analytic limit at angular frequency times duration equal to ±π.
The [regression tests](test_physaudio.py) compare both signs against
time-domain quadrature, then check an actual FFT bin and impulse.
[binaural.py](binaural.py) provides spherical-head delay, shadow and resonators.

## Check physics and cost

Run these CPU checks from the checkout root in a fresh output directory.

```sh
export SW_OUT="$HOME/string-runs"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
uv venv --python 3.11 "$SW_OUT/envs/acoustics"
py="$SW_OUT/envs/acoustics/bin/python"
uv pip install --python "$py" -r String_World/sensors/audio/requirements.txt
"$py" -B -m unittest String_World.sensors.audio.test_string_modes String_World.sensors.audio.test_physaudio
"$py" -B -m String_World.sensors.audio.validate --out "$SW_OUT/acoustics/physics.json"
"$py" -B -m String_World.harness.measurements.acoustics --repeat 30 --out "$SW_OUT/acoustics/cost.json"
```

[validate.py](validate.py) reports the first sphere modes, Hertz contact
times, a plate frequency, pulse area, decay and direct path. The steel
test deliberately searches above 20 kHz to locate the torsional mode.
`solve_or_cache_s` includes reading a cache when one exists. A fractional
delay distributes a direct arrival across samples. Compare peak and norm
separately to the inverse distance. Room decay is an estimate, with no
assumption that it equals the requested value.

The [benchmark](../../harness/measurements/acoustics.py) measures one
second of a 48 kHz floor impact, two direct ear filters, a fresh room
response and convolution. It reports individual durations, the median
and the slowest batch after one warm-up. The cached total reuses the same
response. A one-second batch can finish quickly while missing a small
audio buffer deadline. Neither command generates media files.

### Repeating a room experiment

Use the pinned packages above. The modal solver now has a fixed initial
random state (2026). Its cache key includes the material values and a new
version so older unseeded files cannot supply the mode basis. Each process
publishes a complete cache file with an atomic rename.

`Room` seeds the ray tracer and the library's NumPy generator from 2026
and the signed 5 cm cell coordinates. A cell reuses its **first** source
position. Replay the same positions in the same order. Seeded tracing uses
one thread and restores the previous thread count. Pyroomacoustics random
state is process-wide. Use separate processes for other users of that
library, or pass `seed=None` to manage the random stream yourself. The lock
only coordinates callers of this wrapper.

Compare fresh caches and WAVs on the same platform first. Different linear
algebra builds may choose different bases for nearly degenerate modes.
Historical room recordings lack their original random states. The
[audio checks](../../../tasks/AUDIO.md#check-recorded-or-newly-generated-sound)
report exact WAV matches and signal quality independently.

Task runners, impact/trajectory interpretation, labels and ablations are in
[audio tasks](../../../tasks/AUDIO.md). Cache files go to
`$SW_OUT/cache/physaudio`. The physics and assumptions of the imported model are
recorded in the [original audio notes](../../../Rendering/harness/audio/physaudio/README.md).
