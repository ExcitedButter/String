# MPM extensions: surface tension and cup/cone shell colliders

Reusable additions to the Warp MPM solver, kept apart from the pinned original
snapshot (`../`, byte-for-byte, see the [source boundary](../../../README.md#source-boundary)).
The first user is the pipette pour, [tasks/daily_life/cell_culture/pour](../../../../tasks/daily_life/cell_culture/pour/README.md).

| File | What it adds |
| --- | --- |
| `surface_tension.py` | `SurfaceTension`: water's surface energy as a capillary stress on the grid (continuum surface force in stress form) and the walls' adhesion by contact angle (Young/Dupre work of adhesion). Units SI, the solver's domain frame. |
| `rigid_shell_ext.py` | `ShellCollider` with two kinds the original `rigid_shell.py` lacks: `cup` (a flat-floored cylinder: a beaker, a flat-bottomed tube) with an optional held floor, and `cone` (a solid capped cone: a pipette tip). `box` and `tube` behave as in the original. |
| `check_tension.py` | Gates for `SurfaceTension` (drop oscillation, drop at rest, menisci in a glass cup; about a minute on one GPU). |

## Upstream base and delta

`rigid_shell_ext.py` starts from the pinned `MPM/rigid_shell.py`
(sha256 `d5d88ec42c592460d8374c572283bb8a545a7c4bf424b8dfadbe1240cc31b1aa`, solver
commit `7dd1aac`). The original stays untouched for the retained pour demo
(`run_mpm.py`, `render_pour.py`, `check_water.py`). Review the delta with

```sh
diff -u String_World/solvers/MPM/rigid_shell.py String_World/solvers/MPM/extensions/rigid_shell_ext.py
```

`surface_tension.py` imports its collider types from `rigid_shell_ext`; use the two
together. A script puts this folder and the solver on its path, this folder first:

```python
sys.path[:0] = [str(SOLVER / "MPM" / "extensions"), str(SOLVER / "MPM")]
from rigid_shell_ext import ShellCollider
from surface_tension import SurfaceTension
```

## Checks

From the repository root, with the MPM environment (Warp, PyTorch, CUDA):

```sh
python String_World/solvers/MPM/extensions/check_tension.py
```

It prints each gate as PASS/FAIL with its measured value and exits 1 on a FAIL:
S1, S2 (drop period and decay against Rayleigh), R1, R2 (spurious currents and
roundness at rest), C1 to C5 (stillness, the flat 90 degree contact, the meniscus
volume at 30 degrees, watertight walls, the 50 degree model meniscus against
Laplace-Young at 30 degrees). The gate bounds and the reason for each are in the
script's docstring.

## Limits

- At 1.25 mm cells the capillary length (2.7 mm) is about two cells. A film thinner
  than a cell costs too little surface energy, so glass's own 30 degrees lets a film
  climb about 6 mm; the pour uses a model angle of 50 degrees, which matches
  Laplace-Young's 30 degree meniscus 1 to 4 mm from the water's edge (C5). The
  cell next to the glass is not resolved.
- Explicit capillary time step: dt below sqrt(rho dx^3 / (2 pi gamma)), about 2 ms at
  1.25 mm, far above the water's acoustic step, so it adds no constraint there.
- The tension costs about 45 % more per solver step in the pour.
- The gates check the model against analytic laws at this resolution; they are not
  a validation against measured water.
