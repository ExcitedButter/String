# physaudio: physically based contact sound and a room

`String_World_Solver/Audio/physaudio.py` replaces the assumed mode values of the four scenes' sound scripts. Each script takes `--phys` and then
writes to `<scene>/out_phys/` (the original `out/` is left as it was).

| Stage | Model |
|---|---|
| Object modes | finite elements (10-node tetrahedra, scikit-fem) with the real material's stiffness and density; 64 lowest modes below 20 kHz |
| Damping | Rayleigh, per material |
| Impact | Hertz contact time from mass, contact radius, both materials and the simulated impact speed; half-sine force of the simulated impulse |
| Floor, table, box walls | thin plates with analytic bending modes, radiating as baffled plates |
| Rigid click | the object's own acceleration during contact, a dipole |
| Room | image sources (order 12) and ray tracing (pyroomacoustics) to two points at the ears, direct path removed; the direct path keeps the spherical-head model |

Run:

    source String_World_Solver/extensions_env.sh
    python String_World_Solver/Audio/validate.py        # requires numpy/scipy/scikit-fem/pyroomacoustics
    cd Objects/audio_signal
    (cd tabledrop  && python drop_sound.py --phys)
    (cd clutter    && python accident_sound.py --phys)
    (cd basketball && python dribble_sound.py bb --phys)
    (cd shakebox   && python impact_sound.py $SW_FEM_OUTPUT/shake_loose --config configs/shake_loose.json --out "$SW_AUDIO_OUT/shakebox/out_phys/shake_loose.wav" --phys)
    bash physaudio/mux_phys.sh                        # new audio under the existing videos, video stream copied
    python physaudio/compare.py                       # old against new

Dependencies (pyroomacoustics, scikit-fem) are in `../pydeps`, not in the solver's environment.

## Still assumed or missing

- The basketball's ring and slap and their mix against the floor thump (only the floor became a plate).
- The contact radius of a block's corner (5 mm), the loose board under the ramp, the 2 mm box wall, the room sizes and decay times.
- Sliding and rolling noise is not modelled.
- Reflections reach two bare points, not a head: no head shadow on the reverberation, no outer ear.
- Absolute levels are not calibrated; every set is normalised with one gain.
