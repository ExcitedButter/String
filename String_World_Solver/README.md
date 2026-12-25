# String_World

Simulation demos of the dual YAM arm + Sharpa hand rig, sharing one environment.

| folder | what | solver |
| --- | --- | --- |
| `FEM/` | riffle-shuffling 54 playing cards; playing arpeggios on a concert harp | C++/CUDA barrier-free augmented-Lagrangian contact solver (cards are shells; the harp's strings are a fine-stepped vibrating-string module of their own) |
| `MPM/` | tearing a loaf of bread; making a snowball; pouring water from a test tube | Material Point Method in NVIDIA Warp (CD-MPM phase-field fracture; Stomakhin elastoplastic snow; Tait weakly compressible water with FLIP transfers) |

Each folder has its own README with the details. In the robot demos (cards, harp, bread, snowball), the hands replay
a precomputed trajectory and drive the simulated object one way (the object does not push back on the robot).
The water pour has no robot: the test tube is a scripted rigid shell.

`FEM/` is a copy of https://github.com/ZiXuanVickyLu/sharpa_hand_demo (commit 442f7ef plus that project's harp demo
and its plastic bending model, November 2026, MIT; third-party parts keep their own licenses, see `FEM/THIRD_PARTY_NOTICES.md`). `MPM/` is a copy of the `mpm-sim` project
(bread tear, snowball and water-pour demos, November 2026).

## Environment

One conda environment at `./env` holds the CUDA 13.0 toolkit and ninja (to build `FEM`) and the Python
packages of both projects. It is not in the repository; create it once:

```bash
conda create -y --prefix ./env -c nvidia -c conda-forge cuda-toolkit=13.0 ninja python=3.12
uv pip install --python env/bin/python -r requirements.txt --torch-backend cu130
```

Needs an NVIDIA driver that supports CUDA 13.0, CMake >= 3.24 and gcc 12 or 13 on the system.
`env.sh` activates it; edit the two absolute paths at its top if the checkout is not at `~/String_World`.

```bash
source env.sh
export CUDA_DEVICE_ORDER=PCI_BUS_ID      # make CUDA's GPU index match nvidia-smi
export CUDA_VISIBLE_DEVICES=5            # env.sh selects no GPU
export EGL_DEVICE=5                      # for the renderers, same index
```

Run the Python tools with `python`, not `uv run python`: `uv run` / `uv sync` would create a separate
`.venv` inside the project. Newton is pinned to 1.5.1 (required by `MPM`).

## FEM: card shuffle

```bash
cd FEM
CUDA_VISIBLE_DEVICES=0 cmake --preset release      # configure with the oldest GPU you want to run on visible
cmake --build --preset release -j
build/release/cs_run app/config/hand_shuffle_phys.json        # 3630 steps, about 15 min on an RTX A6000
build/release/cs_run app/config/hand_shuffle_mb.json          # 6660 steps, about 24 min
python tool/summarize_stats.py output/output/hand_shuffle_phys/stats.csv
python tool/render_hand_shuffle.py --run output/output/hand_shuffle_phys --config app/config/hand_shuffle_phys.json \
    --sim asset/hand_shuffle_phys/hand_shuffle_phys_sim.json --cams asset/hand_shuffle_phys/cams.json \
    --out output/video/hand_shuffle_phys.mp4 --isolated
```

## FEM: harp

The same build. A 47-string concert harp (the Camac Atlantide's measured string lengths, gauges and angles, in nylon, gut
and steel-wound wire) stands on the floor in front of the rig; the two hands roll arpeggios on it with index, middle and
ring fingers, every string is a simulated vibrating string, and the clip's sound is simulated too: a finite-element
soundboard and the soundbox's cavity, calibrated to the real instrument's measured body modes, driven by the simulated strings'
bridge forces and radiating to a microphone (`FEM/README.md`, "Playing the harp"; `FEM/doc/strings.md` section 7).

```bash
cd FEM
build/release/cs_run app/config/harp_play.json                 # 11270 steps, about 9 min on an RTX 3090 Ti
python tool/analyze_harp.py output/output/harp_play --notes output/ik/harp/notes.json --settle 0.3 --channel 0
EGL_DEVICE=0 python tool/render_harp.py --run output/output/harp_play --config app/config/harp_play.json \
    --sim asset/harp/harp_play_sim.json --out output/demo/harp_play.mp4 --isolated --audio
```

`output/ik/harp/notes.json` comes from the recording (`python tool/ik/gen_harp_motion.py --out output/ik/harp`, 7 min on the
CPU, reproduces the shipped motion bit for bit); regenerating the harp's frame needs Blender 4.5 (`python tool/gen_harp.py
--blender /path/to/blender`); without it the shipped `asset/harp/harp_frame.obj` is used as it is.

## MPM: bread tear

```bash
cd MPM
python run_tear.py --traj-file calib/tear_keyframes.npz \
    --loaf-y 0.300 --loaf-r 0.048 --loaf-hl 0.13 --settle-s 1.5 \
    --n-grid 128 --psi-cr 700 --damage-eta 0.02 --out outputs/tear_128
python render_triview.py outputs/tear_128 --isolated
```

`--n-grid 64` runs in under a minute; the reference run is `--n-grid 384 --dt 3.5e-5` (about 24 GB of GPU memory).

## MPM: snowball

```bash
cd MPM
python run_snowball.py --gesture hold --n-grid 192 --per-cell 3 \
    --motion assets/snowball/motion.npz --theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10 \
    --place-dx 0 --place-dy -0.10 --out outputs/snowball_192
python render_triview.py outputs/snowball_192 --out outputs/snowball_192/snowball_close.mp4 \
    --cams assets/snowball/cams_hold_close.json --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5
```

This is the reference run (192³ grid, 27 particles per cell, 570k particles, 1977 frames = 65.9 s of motion):
about 2 h and 18 GB of output on an RTX 3090 Ti. `--n-grid 64` is a quick check (about 50 min; it runs through but fails the S3c/S3d ball gates, whose clamps are tuned for 192³). The high-resolution variant is
the same command with `--per-cell 6` (8x the particles, 4.56 M; 6.2 h and about 19 GB of GPU memory on the
3090 Ti, 147 GB of output; it passes the same 15 gates with a rounder ball, see `MPM/README.md`). The run ends with its verdict table and exits 0 only on a full pass. The motion
was planned by `snow_plan.py`; `MPM/README.md` has the planner command, the stills and the ball close-up.

## MPM: water pour

```bash
cd MPM
python run_mpm.py pour --output outputs/pour                                # 144³, 343k particles, about 2 min
python render_pour.py outputs/pour --out outputs/pour/pour.mp4
python render_pour.py outputs/pour --frames 0,45,60,80,107 --png-dir outputs/pour/png
python run_mpm.py pour --n-grid 288 --dt 2.08333333e-5 --substeps 1600 --output outputs/pour_288   # 2.75M particles
python render_pour.py outputs/pour_288 --voxel 0.1 --out outputs/pour_288/pour.mp4
python check_water.py                                                      # 15 water gates, about 4 min
```

A test tube holding 6 cm of water tilts about its mouth and pours into an open 12 cm container holding 4.5 cm
of water. The scene is `pour` in `run_mpm.py`; it adds a water material (`water`, id 6, in `mpm_utils.py`: the
Tait equation of state p = K/γ (J^-γ − 1) with γ = 7, an artificial bulk modulus of 4e5 Pa, no tension, the
volume ratio J advanced by the velocity divergence, 80 % FLIP in the grid-to-particle update so the pool keeps its
waves) and thin-walled rigid colliders on the grid (`rigid_shell.py`: the container and the moving tube as
signed-distance walls with a particle push-out, so nothing leaks through or clings to them). The reference run
(144³ grid, 2.5 mm cells, 342,997 particles, 108 frames = 3.6 s) takes about 2 min and 428 MB on an RTX 3090 Ti
and ends with no particle outside the container. The high-resolution run doubles the grid and halves the time
step (288³, 1.25 mm cells, 2,754,732 particles): about 35 min and 3.4 GB; render it with `--voxel 0.1`. The time
step scales with the cell: dt = dx / 60 m/s, so `--substeps` keeps the 1/30 s frame. `MPM/README.md` has the
model, the collider bands, the pour choreography, the gate table and the measured results of both runs.
