# Reusable audio models

[string_modes.py](string_modes.py) gives the exact time response of a discrete
stiff string released from rest with both ends fixed. It solves each underdamped
mode analytically, independently of the agent's numerical integrator.
It excludes the harp body, contact and room response. Run
`python -B -m unittest String_World.Audio.test_string_modes` with NumPy and SciPy
to compare against a single oscillator and a first-order matrix exponential.

- `physaudio.py`: modal FEM sound, Hertz impacts, plate response, room acoustics.
- `binaural.py`: spherical-head delay/shadow and resonator functions, extracted
  without changing their arithmetic.
- `validate.py`: the original model checks (requires the audio dependencies).

Task runners, impact/trajectory interpretation, labels and ablations are in
[audio tasks](../../tasks/AUDIO.md). Cache files go to
`$SW_OUT/cache/physaudio`. The physics and assumptions of the imported model are
recorded in the [original audio notes](../../Rendering/audio/physaudio/README.md).
