# Reusable audio models

- `physaudio.py`: modal FEM sound, Hertz impacts, plate response, room acoustics.
- `binaural.py`: spherical-head delay/shadow and resonator functions, extracted
  without changing their arithmetic.
- `validate.py`: the original model checks (requires the audio dependencies).

Task runners, impact/trajectory interpretation, labels and ablations are in
[Objects/audio_signal](../../Objects/audio_signal/README.md). Cache files go to
`$SW_OUT/cache/physaudio`. The physics and assumptions of the imported model are
recorded in the [original audio notes](../../Objects/audio_signal/physaudio/README.md).
