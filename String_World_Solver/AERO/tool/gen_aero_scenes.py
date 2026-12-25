"""Generate S3's coupled scenes (app/config/aero/; doc/aero-s3-measurements.md).

usage: python tool/gen_aero_scenes.py v4|v5|v6          write the set's scenes (below) into app/config/aero/ (v5 and v6 also
                                                        their meshes into asset/aero/s3/)
       python tool/gen_aero_scenes.py v4|v5|v6 --check  write nothing; list the files that differ from what it would write
                                                        (exit 1 when one does)

V4, the mass-ratio sweep and the first-order splitting error (doc/aero-s3-spec.md section 7 test 9; doc/aero-s3-measurements.md
section 2). Every scene is app/config/aero/sheet_in_box.json's (S3 Task 6's smoke scene) with these changes:
  - the sheet: asset/air/plate_10x10.obj (10 x 10 cm, 441 vertices, 800 triangles, normal +z, at the centre of the air's box),
    paper of density 800 kg/m^3 at the thickness t = sigma_s / 800 for the areal density sigma_s, with the template's moduli:
    E = 3.5 GPa, nu 0.3, mu_mem = E t / (2 (1 + nu)) and k_bend = E t^3 / (24 (1 - nu^2)) (the card material's convention,
    doc/card-shuffle-reproduction.md; the template's numbers at t = 1e-4 m), falling from rest under gravity -z;
    sigma_s in {10, 30, 55, 100, 300, 1000} g/m^2 (m_a / m from 5.7 to 0.057 with the probe's m_a = 5.70e-4 kg at L_b 5);
    the body's contact thickness 1e-4 m, friction 0.3 and self_collision SELF_COLLISION (below);
  - the shell: simulation.dt 5 ms (the output frame), FRAMES frames, the template's inner tolerances (newton.
    increment_velocity_tol 3e-6, linear_solver.rel_tol 1e-8, contact.K_min 6), output_dir s3/v4/<the scene's name without
    v4_> (below <root>/output/), a surface per frame, logging at info;
  - the coupling: S3 section 5's defaults (h0 4.9e-5 s, sheet_mass, eps_r 1e-2, eps_a 1e-6, when_needed, n_redo 3, c_s 2,
    probe_stride 20, resolve_warm), with k_max and the stop test per variant:
        k0      k_max 0, min_sweeps 0: the staggered scheme (sweep 0 under the carried impulse only)
        k1      k_max 1: one Robin-Neumann pass
        k8      k_max 8 with eps_r 0 and eps_a 0: the stop test off, 8 regular sweeps every step ("converged")
        tol     k_max 8 with the default stop test: the sweeps to tolerance (beta rule sheet_mass, R0: m_f)
        tol_r2  the same with beta rule sum (R2: m_f + m_a,f)
        tol_r3  the same with beta rule geometric (R3: sqrt(m_f m_a,f))
        tol_r1a05, tol_r1a2   the same with beta rule scaled (R1: alpha m_f), alpha 0.5 and 2
        tol_r4  the same with beta rule contact_aware (R4: m_f on free walls, m_f + m_a,f on the walls of triangles with an
                active contact pair or a known vertex; this sheet has neither, so R4 is R0 here, which the run checks)
    and the air by path (the {"scene": path} form, resolved beside the scene file), one of:
        v4_air_still.json           the template's air: a 1 m box (domain_tiles [1, 1, 1]) with all six sides open, still air,
                                    rho 1.2, fine_level 5 (L_b 5, dx_b = 1/256 m), coarse_level 1, band_cells 2, flowmap_stride
                                    5, no particles (no seed or refine region), cfl 0.5, the air's ledger on, no dumps
                                    (dump_stride 0)
        v4_air_still_stride1.json   the same with flowmap_stride 1 (every step a flow-map reinitialisation, CM section 7.7)
        v4_air_still_l6.json        the same at fine_level 6 (L_b 6, dx_b = 1/512 m)
        v4_air_stream.json          the same with x- neumann and inflow_velocity [6, 0, 0]: a 6 m/s stream along x, the
                                    initial velocity everywhere (src/air/README.md, The box scene), along the sheet's plane
        v4_air_stream_stride1.json  the stream with flowmap_stride 1

The files:
  v4_sigma_<s>_<c>.json             s in the six sigma_s (g/m^2), c in k0, k1, k8, tol, tol_r2, tol_r3: still air, L_b 5
  v4_sigma_55_<c>.json              c in tol_r1a05, tol_r1a2, tol_r4: the other beta rules at sigma_s 55 g/m^2
  v4_sigma_<s>_<c>_stride1.json     s in 55, 300, c in k8, tol, k1: the converged cell, the sweeps to tolerance and the one-pass
                                    run at flowmap_stride 1 (the stride column)
  v4_sigma_55_k8_l6.json            the converged cell at sigma_s 55 g/m^2 at L_b 6
  v4_stream_sigma_<s>_<c>.json      s in STREAM_SIGMAS, c in k0, k1, k8, tol: the 6 m/s stream
  v4_stream_sigma_<s>_<c>_stride1.json   the stream at flowmap_stride 1: s in STREAM_SIGMAS with c = tol, and s = 300 with c in
                                    k1, k8 (the stride column in a stream, where S2 measured the flow-map phase's pattern)
  v4_split_sigma_<s>_h<h>_<c>.json  s = SPLIT_SIGMA, h in 100, 50, 25 (us), c in k1, k8: the splitting error at a fixed step,
                                    coupling.h0 = h (the cap at every step; the air's CFL step and the a-priori bound
                                    dx_b / (c_s max |v|) do not bind in this free fall, which the ledgers show) and simulation.dt
                                    5 ms, a whole number of steps, so that every frame ends without a halved step;
                                    SPLIT_FRAMES frames
  v4_air_*.json                     the five air scenes above

V5, the falling cards (doc/aero-s3-spec.md section 7 test 10; doc/aero-s3-measurements.md section 3), and V6, contact inside the
coupled step (test 11; section 4): L_b 5 with flowmap_stride 1 (S2's cost benchmark, doc/aero-s2-measurements.md section 6.7, and
V4's stride column, section 2.5, both recommend it), S3 section 5's coupling defaults (coupling('tol') above; resolve_warm as
named), the shell's inner tolerances (increment_velocity_tol 3e-6, rel_tol 1e-8, K_min 6), simulation.dt 5 ms (the output
frame; the coupled step is at most h0 = 4.9e-5 s), the durations of the controller's ruling 2 (half the brief's), the air
inline, the output_dir s3/v5/<...> or s3/v6/<...> below output/:
  v5_card_<a>.json                  a in 1, 1p6, 2p5: a card of chord 5 cm and span 5, 8 and 12.5 cm (aspect ratios 1, 1.6 and
                                    2.5; the brief's 5 x 8 cm card the middle one; the chord, APW05's length, kept), meshes
                                    asset/aero/s3/card_5x5.obj, card_5x8.obj and card_5x12p5.obj (2.5 mm quads), sigma_s 200
                                    g/m^2 (paper(200): density 800, thickness 0.25 mm, E 3.5 GPa in the card material's
                                    convention), released from rest turned by 10 degrees about its span (y) axis (its x+ edge
                                    down) at (1, 0.5, 1.5) m in a 2 x 1 x 2 m box of still air with six open sides (room for a
                                    glide of 0.9 m either way and a fall of 1.4 m; a free fall covers 1.23 m in the 0.5 s), the
                                    band seeded with 4 particles per cell (life 0.05 s, the teaser's), a dump every 10 frames;
                                    no dye (S2's only dye source is a dryer's outlet: a free card has none); V4's contact
                                    settings (the card meets nothing); 0.5 s
  v6a_landing.json, v6a_landing_nowarm.json
                                    an A4 sheet (asset/aero/s3/a4_flat.obj: 29.7 x 21 cm, 60 x 42 quads) of 80 g/m^2 (paper(80):
                                    S3's paper, k_bend D / 2 in the card material's convention, not S4's plane's 10 x D / 2)
                                    released level from rest 20 cm above the floor at the centre of a 1 m box whose z- side is
                                    `neumann` (the air's floor at z = 0.0625 m, the top of its NEUMANN layer) and the other five
                                    `open`, the shell's floor plane at the same height (friction 0.5); the sheet's offset 5e-5 m
                                    (half the paper's thickness: S4's convention), friction 0.3; the teaser's contact block
                                    (d_hat 1e-4); no particles, so that the two runs are deterministic and differ by
                                    resolve_warm alone (true, false); a dump every frame (the pressure under the sheet); the
                                    shell's debug penetration sweep on; 0.7 s, meant as the landing plus 0.2 s (a drag
                                    estimate put the landing at 0.36 s, for a terminal speed of 1.04 m/s at a drag
                                    coefficient of 1.2 and an added mass of 7.4 g; a first run at 0.6 s, stopped at 0.28 s,
                                    fell slower, 0.55 m/s there with 0.1 m to go, which projected 0.47 s; the squeeze film
                                    then slowed the last 3 cm: the first floor pair came at 0.564 s, 0.136 s before the end)
  v6b_folded_jet.json               S4's paper plane (asset/aero/plane_a4.obj with plane_a4.json's material, k_bend 10 x D / 2,
                                    and contact: friction 0.3, self-collision, the per-body offset half its contact thickness)
                                    at the teaser's hold pose (the pinch frame at (0.98, 1, 1) m, the plane unrotated: keel
                                    vertical, nose +x; the translation from hand_meta.json's pinch_in_plane_m, checked against
                                    plane_held_kf.npy's keys of the hold), free from t = 0 (no hand, no held strip) in the
                                    teaser's air (the 4 x 2 x 2 m box, the floor, the dryer at (0.6, 1, 1) ramping to 12 m/s over
                                    0.1 s with its dye, particles in the band and the nozzle, a dump every 4 frames) at
                                    flowmap_stride 1, with the teaser's floor plane and contact, Newton and PCG settings; the
                                    debug sweep on; 0.5 s
  v6c_stack.json                    5 cards of 5 x 8 cm (asset/aero/s3/card_5x8_5mm.obj, 5 mm quads; paper(200) as V5's) stacked
                                    level and aligned (as the card shuffle's deck) at the contact offset spacing: the per-body
                                    offset 5e-5 m (the card shuffle's cards, friction 0.02), the bottom card d_hat above its
                                    offset over the support, each next one the pair offset plus d_hat (0.2 mm) above the one
                                    below; their centre 30 cm downstream of the outlet of a dryer (the teaser's, at (0.2, 0.5,
                                    0.0925) m: its axis along +x 3 cm above the floor) in a 1 m box with the floor `neumann` and
                                    five open sides, particles in the band and the nozzle, a dump every 2 frames; the debug
                                    sweep on; 0.5 s. The stack rests on the shell's support plane 2.38 mm above the air's floor
                                    (v6c_support_z): a stack ON the air's floor lies within half a cell of it, where the air
                                    builds no wall (src/air/README.md, Walls; doc/aero-s2-measurements.md section 5.5), so the
                                    air never sees it; the support puts the whole stack between the centre of the first row of
                                    cells above the floor and that row's top face, whose walls then go to the top card (the
                                    crossing nearest the face's centre: doc/aero-s2-measurements.md section 4.2)
  v6c_stack_on_floor.json           the same stack on the air's floor (the brief's literal scene): aero_run --check counts 0
                                    walls; not run
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
AERO_DIR = ROOT / "app" / "config" / "aero"

SIGMAS = [10, 30, 55, 100, 300, 1000]   # g/m^2
STRIDE1_SIGMAS = [55, 300]
L6_SIGMA = 55
STREAM_SIGMAS = [30, 300]
SPLIT_SIGMA = 30
SPLIT_STEPS_US = [100, 50, 25]
FRAMES = 10            # 0.05 s at dt 5 ms: ruling 2's fallback, a converged cell exceeding 30 min on the shared GPU
                       # (doc/aero-s3-measurements.md section 2.1, the cost)
SPLIT_FRAMES = 20      # 0.1 s
DT = 0.005
SELF_COLLISION = True   # the template's (a flat falling sheet has no pair: the same bits and cost without it, section 2.1)

E_PAPER, NU_PAPER, RHO_PAPER = 3.5e9, 0.3, 800.0
H0 = 4.9e-5


def paper(sigma_g):
    """The sheet's material at sigma_s = sigma_g g/m^2: density 800, thickness sigma_s / 800, the template's moduli."""
    t = sigma_g / 1000.0 / RHO_PAPER
    return {
        "model": "cloth_stvk",
        "mu_mem": E_PAPER * t / (2.0 * (1.0 + NU_PAPER)),
        "nu": NU_PAPER,
        "density": RHO_PAPER,
        "thickness": t,
        "k_bend": E_PAPER * t ** 3 / (24.0 * (1.0 - NU_PAPER ** 2)),
    }


COUPLINGS = {
    "k0": {"k_max": 0, "min_sweeps": 0, "stop_test": True, "rule": "sheet_mass", "alpha": 1.0},
    "k1": {"k_max": 1, "min_sweeps": 1, "stop_test": True, "rule": "sheet_mass", "alpha": 1.0},
    "k8": {"k_max": 8, "min_sweeps": 1, "stop_test": False, "rule": "sheet_mass", "alpha": 1.0},
    "tol": {"k_max": 8, "min_sweeps": 1, "stop_test": True, "rule": "sheet_mass", "alpha": 1.0},
    "tol_r2": {"k_max": 8, "min_sweeps": 1, "stop_test": True, "rule": "sum", "alpha": 1.0},
    "tol_r3": {"k_max": 8, "min_sweeps": 1, "stop_test": True, "rule": "geometric", "alpha": 1.0},
    "tol_r1a05": {"k_max": 8, "min_sweeps": 1, "stop_test": True, "rule": "scaled", "alpha": 0.5},
    "tol_r1a2": {"k_max": 8, "min_sweeps": 1, "stop_test": True, "rule": "scaled", "alpha": 2.0},
    "tol_r4": {"k_max": 8, "min_sweeps": 1, "stop_test": True, "rule": "contact_aware", "alpha": 1.0},
}

COUPLING_TEXT = {
    "k0": "k_max 0, min_sweeps 0: the staggered scheme",
    "k1": "k_max 1: one Robin-Neumann pass",
    "k8": "k_max 8 with eps_r 0 and eps_a 0: the stop test off, 8 regular sweeps every step (converged)",
    "tol": "k_max 8 with the default stop test: the sweeps to tolerance, beta rule sheet_mass (R0)",
    "tol_r2": "k_max 8 with the default stop test: the sweeps to tolerance, beta rule sum (R2)",
    "tol_r3": "k_max 8 with the default stop test: the sweeps to tolerance, beta rule geometric (R3)",
    "tol_r1a05": "k_max 8 with the default stop test: the sweeps to tolerance, beta rule scaled (R1) with alpha 0.5",
    "tol_r1a2": "k_max 8 with the default stop test: the sweeps to tolerance, beta rule scaled (R1) with alpha 2",
    "tol_r4": "k_max 8 with the default stop test: the sweeps to tolerance, beta rule contact_aware (R4)",
}


def coupling(variant, h0=H0):
    c = COUPLINGS[variant]
    return {
        "h0": h0,
        "beta": {"rule": c["rule"], "alpha": c["alpha"]},
        "tau_min": 1e-3,
        "eps_r": 1e-2 if c["stop_test"] else 0.0,
        "eps_a": 1e-6 if c["stop_test"] else 0.0,
        "k_max": c["k_max"],
        "min_sweeps": c["min_sweeps"],
        "snapshot": "when_needed",
        "n_redo": 3,
        "c_s": 2.0,
        "probe_stride": 20,
        "resolve_warm": True,
        "resolve_from_iterate": False,
        "ledger_csv": "ledger.csv",
    }


AIRS = {
    "v4_air_still.json": {"fine_level": 5, "stride": 5, "stream": False},
    "v4_air_still_stride1.json": {"fine_level": 5, "stride": 1, "stream": False},
    "v4_air_still_l6.json": {"fine_level": 6, "stride": 5, "stream": False},
    "v4_air_stream.json": {"fine_level": 5, "stride": 5, "stream": True},
    "v4_air_stream_stride1.json": {"fine_level": 5, "stride": 1, "stream": True},
}


def air(fine_level, stride, stream):
    """S2's box scene (src/air/README.md, The box scene), the template's air but for the level, the stride and the stream."""
    boundary = {s: "open" for s in ("x-", "x+", "y-", "y+", "z-", "z+")}
    if stream:
        boundary["x-"] = "neumann"
    return {
        "simulator": "euler",
        "driver": {
            "cfl": 0.5,
            "first_frame": 0,
            "fps": 200,
            "last_frame": 20,
            "min_step_frame_fraction": 0.0,
            "output_base_dir": "output/s3/v4",
            "queue_size": 10,
            "snapshot_stride": 0,
        },
        "scene": {
            "test": "box",
            "coarse_level": 1,
            "fine_level": fine_level,
            "flowmap_stride": stride,
            "refine_threshold": 0.1,
            "gravity": 0.0,
            "particle_life": 0.5,
            "sdf_isovalue": 0.025,
            "reserve_particles_m": 1,
            "dump_stride": 0,
            "box": {
                "domain_tiles": [1, 1, 1],
                "boundary": boundary,
                "inflow_velocity": [6.0, 0.0, 0.0] if stream else [0.0, 0.0, 0.0],
                "rho": 1.2,
                "band_cells": 2,
                "dump_format": 2,
                "ledger": True,
            },
        },
    }


def scene(name, sigma_g, variant, air_file, frames, h0=H0, note=""):
    """One coupled scene: the sheet of sigma_g g/m^2 under the coupling variant, the air by path."""
    t = paper(sigma_g)["thickness"]
    m = sigma_g / 1000.0 * 0.01
    comment = (
        f"S3 Task 8, V4 (tool/gen_aero_scenes.py v4; doc/aero-s3-measurements.md section 2): the 10 x 10 cm sheet of "
        f"sheet_in_box.json at sigma_s = {sigma_g} g/m^2 (density 800, thickness {t:.6g} m, mass {m:.6g} kg; E 3.5 GPa) "
        f"falling from rest; coupling {COUPLING_TEXT[variant]}; h0 {h0:g} s; the air {air_file}; {frames} frames of {DT:g} s"
        + (f"; {note}" if note else "")
        + "."
    )
    return {
        "_comment": comment,
        "simulation": {
            "dt": DT,
            "frames": frames,
            "gravity": [0.0, 0.0, -9.81],
            "output_dir": "s3/v4/" + name[len("v4_"):],
            "save_bgeo": True,
            "save_every": 1,
        },
        "contact": {"K_min": 6},
        "newton": {"increment_velocity_tol": 3e-6},
        "linear_solver": {"rel_tol": 1e-8},
        "materials": {"paper": paper(sigma_g)},
        "bodies": [
            {
                "name": "sheet",
                "type": "cloth",
                "file": "asset/air/plate_10x10.obj",
                "material": "paper",
                "thickness": 1e-4,
                "friction": 0.3,
                "self_collision": SELF_COLLISION,
            }
        ],
        "logging": {"level": "info", "timing": False},
        "coupling": coupling(variant, h0),
        "air": {"scene": air_file},
    }


def v4_files():
    """{file name: JSON object} of every V4 scene."""
    files = {}
    for name, a in AIRS.items():
        files[name] = air(**a)
    for s in SIGMAS:
        for c in ("k0", "k1", "k8", "tol", "tol_r2", "tol_r3"):
            name = f"v4_sigma_{s}_{c}"
            files[name + ".json"] = scene(name, s, c, "v4_air_still.json", FRAMES)
    for c in ("tol_r1a05", "tol_r1a2", "tol_r4"):
        name = f"v4_sigma_55_{c}"
        files[name + ".json"] = scene(name, 55, c, "v4_air_still.json", FRAMES)
    for s in STRIDE1_SIGMAS:
        for c in ("k8", "tol", "k1"):
            name = f"v4_sigma_{s}_{c}_stride1"
            files[name + ".json"] = scene(name, s, c, "v4_air_still_stride1.json", FRAMES, note="flowmap_stride 1")
    name = f"v4_sigma_{L6_SIGMA}_k8_l6"
    files[name + ".json"] = scene(name, L6_SIGMA, "k8", "v4_air_still_l6.json", FRAMES, note="L_b 6")
    for s in STREAM_SIGMAS:
        for c in ("k0", "k1", "k8", "tol"):
            name = f"v4_stream_sigma_{s}_{c}"
            files[name + ".json"] = scene(name, s, c, "v4_air_stream.json", FRAMES, note="a 6 m/s stream along x")
        for c in ("tol",) + (("k1", "k8") if s == 300 else ()):
            name = f"v4_stream_sigma_{s}_{c}_stride1"
            files[name + ".json"] = scene(name, s, c, "v4_air_stream_stride1.json", FRAMES,
                                          note="a 6 m/s stream along x, flowmap_stride 1")
    for h_us in SPLIT_STEPS_US:
        h = h_us / 1e6   # the exact decimal (h_us * 1e-6 gives 9.999999999999999e-05 for 100: V4's kept runs used those)
        for c in ("k1", "k8"):
            name = f"v4_split_sigma_{SPLIT_SIGMA}_h{h_us}_{c}"
            files[name + ".json"] = scene(name, SPLIT_SIGMA, c, "v4_air_still.json", SPLIT_FRAMES, h0=h,
                                          note=f"the splitting error at the fixed step h = {h_us} us ({round(DT / h)} steps per frame)")
    return files


# ============================================================================================ V5 and V6 (S3 Task 9)
# doc/aero-s3-spec.md section 7 tests 10-11; doc/aero-s3-measurements.md sections 3-4; the module docstring (V5, V6) has the
# scenes in words. The controller's rulings for Task 9: L_b 5 everywhere, the durations halved, the scenes' choices.

ASSET_S3 = ROOT / "asset" / "aero" / "s3"            # V5's and V6's meshes (written by the v5 and v6 sets)
ASSET_S3_REF = "asset/aero/s3/"                       # as the scenes name them (src/scene/scene_desc.cpp resolve_file)
PLANE_JSON = ROOT / "asset" / "aero" / "plane_a4.json"
HAND_META = ROOT / "asset" / "aero" / "hand_meta.json"
HELD_KEYS = ROOT / "asset" / "aero" / "plane_held_kf.npy"
FINE_LEVEL = 5                       # L_b 5 (ruling 2)
STRIDE = 1                           # flowmap_stride 1: S2's benchmark (aero-s2-measurements.md 6.7) and V4 (section 2.5) agree
COARSE_LEVEL = 1
FLOOR_Z = 0.125 / 2 ** COARSE_LEVEL  # 0.0625 m: the air's floor (the top of its z- NEUMANN layer), the shell's floor plane
DX_B = 1.0 / 2 ** (3 + FINE_LEVEL)   # 1/256 m: a cell of L_b 5 (a level-0 tile is 1 m of 8 cells)
D_HAT = 1e-4                         # the teaser's contact d_hat (S4 ruling R13)
SIGMA_CARD = 200                     # g/m^2: V5's and V6(c)'s card
SIGMA_A4 = 80                        # g/m^2: V6(a)'s sheet
CARD_CHORD = 0.05                    # m: the card's 5 cm side
V5_CARDS = [("1", 0.05, "card_5x5.obj"), ("1p6", 0.08, "card_5x8.obj"), ("2p5", 0.125, "card_5x12p5.obj")]  # tag, span, mesh
V5_TILT_DEG = 10.0
V5_CENTRE = [1.0, 0.5, 1.5]          # in a 2 x 1 x 2 m box with six open sides
V5_FRAMES = 100                      # 0.5 s (ruling 2: half the brief's 1 s)
V6A_FRAMES = 140                     # 0.7 s: the first floor pair came at 0.564 s (the docstring), so 0.136 s after it
V6A_DROP = 0.2                       # m: the sheet's height above the floor at t = 0
V6A_THICKNESS = 5e-5                 # the sheet's per-body contact offset: half the paper's thickness (S4's convention)
V6B_FRAMES = 100                     # 0.5 s
V6B_HOLD_PINCH = [0.98, 1.0, 1.0]    # tool/plane/gen_throw_motion.py HOLD_P: the pinch frame in the teaser's hold pose
V6B_HOLD_KEYS = (100, 140)           # plane_held_kf.npy's keys of the hold phase (0.5 to 0.7 s at 200 Hz), checked
V6C_FRAMES = 100                     # 0.5 s
V6C_CARDS = 5
V6C_MESH = "card_5x8_5mm.obj"
V6C_THICKNESS = 5e-5                 # the cards' per-body contact offset (app/config/card_shuffle.json's cards)
V6C_FRICTION = 0.02                  # the card shuffle's cards
V6C_DRYER_CENTRE = [0.2, 0.5, FLOOR_Z + 0.03]   # the outlet at x = 0.275 m, the jet's axis 3 cm above the floor
V6C_STACK_X = 0.2 + 0.075 + 0.30     # the stack's centre 30 cm downstream of the outlet
# the teaser's shell and air numbers (tool/plane/gen_teaser_scene.py at 09d0174: CONTACT, NEWTON, LINEAR_SOLVER, DRYER and
# air_section), copied so that a later change of S4's does not move these scenes
TEASER_CONTACT = {
    "enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": 6, "max_outer_iters": 500, "decay_factor": 0.9,
    "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
    "inversion_free": "off", "self_collision_default": False,
    "friction": {"enable": True, "eps_v": 3.162e-05, "normal_force": "paper"},
    "drop_parallel_edge_pairs": False}
TEASER_NEWTON = {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12, "batched": True},
                 "early_accept_velocity_tol": 0.0, "increment_velocity_tol": 3e-6}
TEASER_LINEAR_SOLVER = {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-8, "max_iters": 10000,
                        "check_interval": 8, "graph": True, "fused": True, "fused_max_rows": 65536}
TEASER_DRYER = {"shape": "cylinder", "center": [0.6, 1.0, 1.0], "axis": [1.0, 0.0, 0.0], "radius": 0.02, "length": 0.15,
                "outlet": {"speed": 12.0, "ramp": 0.1}, "intake": True, "dye": True}
FLOOR_FRICTION = 0.5                 # the teaser's floor plane

# the meshes: file name -> (lx, ly, nx, ny), a flat lx x ly m rectangle of nx x ny quads
MESHES = {
    "card_5x5.obj": (CARD_CHORD, 0.05, 20, 20),
    "card_5x8.obj": (CARD_CHORD, 0.08, 20, 32),
    "card_5x12p5.obj": (CARD_CHORD, 0.125, 20, 50),
    V6C_MESH: (CARD_CHORD, 0.08, 10, 16),
    "a4_flat.obj": (0.297, 0.21, 60, 42),
}


def copy(obj):
    return json.loads(json.dumps(obj))


def rect_mesh(lx, ly, nx, ny):
    """A flat lx x ly m rectangle in the plane z = 0 centred at the origin, nx x ny quads, each split along its (i, j)-(i+1, j+1)
    diagonal as asset/air/plate_10x10.obj's: vertex i (ny + 1) + j at x = (2 i - nx) lx / (2 nx), y = (2 j - ny) ly / (2 ny)
    (symmetric about the origin, 0 exactly at the middle), the triangles counterclockwise seen from +z (normal +z)."""
    m = ny + 1
    verts = [((2 * i - nx) * lx / (2 * nx), (2 * j - ny) * ly / (2 * ny), 0.0) for i in range(nx + 1) for j in range(m)]
    tris = []
    for i in range(nx):
        for j in range(ny):
            a, b, c, d = i * m + j, (i + 1) * m + j, (i + 1) * m + j + 1, i * m + j + 1
            tris += [(a, b, c), (a, c, d)]
    return verts, tris


def mesh_text(name):
    """The OBJ file of MESHES[name]."""
    lx, ly, nx, ny = MESHES[name]
    verts, tris = rect_mesh(lx, ly, nx, ny)
    comment = (f"{name}: a flat {lx * 100:g} x {ly * 100:g} cm rectangle in the plane z = 0 centred at the origin, normal +z, "
               f"{nx} x {ny} quads of {lx / nx * 1e3:g} x {ly / ny * 1e3:g} mm split along (i, j)-(i+1, j+1); "
               f"{len(verts)} vertices, {len(tris)} triangles")
    lines = [f"# {comment}", "# written by tool/gen_aero_scenes.py (S3 Task 9: V5, V6)"]
    lines += ["v " + " ".join(repr(float(c)) for c in v) for v in verts]
    lines += ["f " + " ".join(str(k + 1) for k in t) for t in tris]
    return "\n".join(lines) + "\n"


def box_air(out_name, set_dir, domain, frames, floor, solids=None, seed=None, dump_stride=0, reserve_m=1):
    """S2's box scene (src/air/README.md, The box scene) at L_b 5 and flowmap_stride 1: still air, rho 1.2, band_cells 2,
    cfl 0.5, coarse_level 1; the z- side `neumann` (the floor) when floor, every other side `open`; the solids; particles in
    `seed` (4 per cell, life 0.05 s: the teaser's) or none (no seed key, no refine region: V4's air); the air's ledger on; a dump
    every dump_stride frames (0: none). No comment keys: the box scene's parser is strict."""
    boundary = {s: "open" for s in ("x-", "x+", "y-", "y+", "z-", "z+")}
    if floor:
        boundary["z-"] = "neumann"
    box = {"domain_tiles": domain, "boundary": boundary, "inflow_velocity": [0.0, 0.0, 0.0], "rho": 1.2, "band_cells": 2}
    if seed:
        box["particles_per_cell"] = 4
        box["seed"] = list(seed)
    if solids:
        box["solids"] = solids
    box["dump_format"] = 2
    box["ledger"] = True
    return {
        "simulator": "euler",
        "driver": {"cfl": 0.5, "first_frame": 0, "fps": 200, "last_frame": frames, "min_step_frame_fraction": 0.0,
                   "output_base_dir": f"output/s3/{set_dir}/{out_name}", "queue_size": 10, "snapshot_stride": 0},
        "scene": {"test": "box", "coarse_level": COARSE_LEVEL, "fine_level": FINE_LEVEL, "flowmap_stride": STRIDE,
                  "refine_threshold": 0.1, "gravity": 0.0, "particle_life": 0.05 if seed else 0.5, "sdf_isovalue": 0.025,
                  "reserve_particles_m": reserve_m, "dump_stride": dump_stride, "box": box},
    }


def coupled(comment, set_dir, out_name, frames, materials, bodies, air, contact, newton, linear_solver, planes=None,
            debug_penetration=False, resolve_warm=True):
    """A coupled scene with S3 section 5's coupling defaults (coupling('tol'): h0 4.9e-5 s, sheet_mass, eps_r 1e-2, eps_a 1e-6,
    k_max 8, min_sweeps 1, when_needed, n_redo 3, c_s 2, probe_stride 20, resolve_from_iterate false) and resolve_warm."""
    scene = {
        "_comment": comment,
        "simulation": {"dt": DT, "frames": frames, "gravity": [0.0, 0.0, -9.81], "output_dir": f"s3/{set_dir}/{out_name}",
                       "save_bgeo": True, "save_every": 1},
        "contact": contact,
        "newton": newton,
        "linear_solver": linear_solver,
        "materials": materials,
        "bodies": bodies,
    }
    if planes:
        scene["planes"] = planes
    scene["logging"] = {"level": "info", "stats_csv": "stats.csv", "timing": False,
                        "debug_check_penetration": debug_penetration}
    c = coupling("tol")
    c["resolve_warm"] = resolve_warm
    scene["coupling"] = c
    scene["air"] = air
    return scene


def floor_plane(z=FLOOR_Z):
    return [{"point": [0.0, 0.0, z], "normal": [0.0, 0.0, 1.0], "friction": FLOOR_FRICTION}]


def v5_files():
    """{file name: JSON object} of V5's three scenes."""
    files = {}
    for tag, span, mesh in V5_CARDS:
        out = "card_" + tag
        mat = paper(SIGMA_CARD)
        comment = (
            f"S3 Task 9, V5 (tool/gen_aero_scenes.py v5; doc/aero-s3-measurements.md section 3): a {CARD_CHORD * 100:g} x "
            f"{span * 100:g} cm card (aspect ratio {span / CARD_CHORD:g}; {mesh}, 2.5 mm quads) of sigma_s {SIGMA_CARD} g/m^2 "
            f"(density 800, thickness {mat['thickness']:g} m, E 3.5 GPa in the card material's convention) released from rest "
            f"at {V5_TILT_DEG:g} degrees about its span (y) axis, its centre at ({', '.join(f'{c:g}' for c in V5_CENTRE)}) m, "
            f"falling in still air in a 2 x 1 x 2 m box with six open sides (no floor; no dye: a free card has no dye source), "
            f"L_b 5, flowmap_stride 1, the band seeded with 4 particles per cell; S3 section 5's coupling; {V5_FRAMES} frames "
            f"of {DT:g} s.")
        body = {"name": "card", "type": "cloth", "file": ASSET_S3_REF + mesh, "material": "card", "move_to_origin": False,
                "rotation": [0.0, V5_TILT_DEG, 0.0], "translation": list(V5_CENTRE), "thickness": 1e-4, "friction": 0.3,
                "self_collision": True}
        files[f"v5_card_{tag}.json"] = coupled(
            comment, "v5", out, V5_FRAMES, {"card": mat}, [body],
            box_air(out, "v5", [2, 1, 2], V5_FRAMES, floor=False, seed=["band"], dump_stride=10),
            {"K_min": 6}, {"increment_velocity_tol": 3e-6}, {"rel_tol": 1e-8})
    return files


def plane_record():
    with open(PLANE_JSON) as f:
        return json.load(f)


def hold_translation(plane):
    """The plane body's translation in the teaser's hold pose: the pinch frame, unrotated in the hold, at V6B_HOLD_PINCH, so
    V6B_HOLD_PINCH - hand_meta.json's plane_pose_from_pinch.pinch_in_plane_m; checked against plane_held_kf.npy's keys of the
    hold (the held strip's rest positions moved by it, to 1e-9 m)."""
    import numpy as np
    with open(HAND_META) as f:
        pinch = json.load(f)["plane_pose_from_pinch"]["pinch_in_plane_m"]
    T = [V6B_HOLD_PINCH[k] - float(pinch[k]) for k in range(3)]
    with open(PLANE_JSON.parent / plane["obj"]) as f:
        V = np.array([[float(x) for x in line.split()[1:4]] for line in f if line.startswith("v ")])
    sel = np.asarray(plane["held_strip"]["vertices"])
    K = np.load(HELD_KEYS)
    for k in range(V6B_HOLD_KEYS[0], V6B_HOLD_KEYS[1] + 1):
        err = float(np.abs(K[k] - (V[sel] + np.asarray(T))).max())
        if err > 1e-9:
            raise SystemExit(f"gen_aero_scenes: plane_held_kf.npy key {k} is {err:.3e} m from the hold pose's strip")
    return T


def v6a_scene(resolve_warm):
    out = "a_landing" if resolve_warm else "a_landing_nowarm"
    mat = paper(SIGMA_A4)
    z0 = FLOOR_Z + V6A_DROP
    comment = (
        f"S3 Task 9, V6(a) (tool/gen_aero_scenes.py v6; doc/aero-s3-measurements.md section 4): a flat A4 sheet (29.7 x 21 cm, "
        f"a4_flat.obj, 60 x 42 quads) of {SIGMA_A4} g/m^2 (S3's paper: density 800, thickness 1e-4 m, E 3.5 GPa, k_bend = "
        f"E t^3 / (24 (1 - nu^2)) = D / 2, the card material's convention) released level from rest {V6A_DROP * 100:g} cm above "
        f"the floor (its plane at z = {z0:g} m, centred at x = y = 0.5 m) in a 1 m box: the floor is the air's z- NEUMANN layer "
        f"(top at z = {FLOOR_Z:g} m) and the shell's contact plane at the same height, the five other sides open; no particles "
        f"(a deterministic air); L_b 5, flowmap_stride 1, a dump every frame; the teaser's contact (d_hat 1e-4), the sheet's "
        f"offset 5e-5 m; S3 section 5's coupling with resolve_warm {'true' if resolve_warm else 'false'}; the shell's debug "
        f"penetration sweep on; {V6A_FRAMES} frames of {DT:g} s.")
    body = {"name": "sheet", "type": "cloth", "file": ASSET_S3_REF + "a4_flat.obj", "material": "paper",
            "move_to_origin": False, "rotation": [0.0, 0.0, 0.0], "translation": [0.5, 0.5, z0], "thickness": V6A_THICKNESS,
            "friction": 0.3, "self_collision": True}
    return coupled(comment, "v6", out, V6A_FRAMES, {"paper": mat}, [body],
                   box_air(out, "v6", [1, 1, 1], V6A_FRAMES, floor=True, dump_stride=1),
                   copy(TEASER_CONTACT), copy(TEASER_NEWTON), copy(TEASER_LINEAR_SOLVER), planes=floor_plane(),
                   debug_penetration=True, resolve_warm=resolve_warm)


def v6b_scene():
    plane = plane_record()
    T = hold_translation(plane)
    m = plane["material"]
    mat = {"model": m["model"], "mu_mem": float(m["mu_mem"]), "nu": float(m["nu"]), "density": float(m["density"]),
           "thickness": float(m["thickness"]), "k_bend": float(m["k_bend"])}
    con = plane["contact"]
    out = "b_folded_jet"
    comment = (
        f"S3 Task 9, V6(b) (tool/gen_aero_scenes.py v6; doc/aero-s3-measurements.md section 4): S4's paper plane "
        f"(asset/aero/plane_a4.obj, the pre-relaxed rest shape; plane_a4.json's material, k_bend 10 x D/2, and contact "
        f"friction, the per-body offset half its contact thickness, 5e-5 m) placed at the teaser's hold pose (the pinch frame "
        f"at ({', '.join(f'{c:g}' for c in V6B_HOLD_PINCH)}) m on the dryer's axis 30.5 cm past the outlet, keel vertical, "
        f"nose +x: plane_held_kf.npy's keys of the hold) with no hand and no held strip, free from t = 0, in the teaser's air "
        f"(the 4 x 2 x 2 m box, the floor z- NEUMANN, the dryer at (0.6, 1, 1) ramping to 12 m/s over 0.1 s with its dye, "
        f"particles in the band and the nozzle) at L_b 5 and flowmap_stride 1; the floor plane at z = {FLOOR_Z:g} m; the "
        f"teaser's contact; S3 section 5's coupling; the shell's debug penetration sweep on; {V6B_FRAMES} frames of {DT:g} s.")
    body = {"name": "plane", "type": "cloth", "file": "asset/aero/" + plane["obj"], "material": "paper",
            "move_to_origin": False, "rotation": [0.0, 0.0, 0.0], "translation": T, "initial_velocity": [0.0, 0.0, 0.0],
            "thickness": 0.5 * float(con["thickness"]), "friction": float(con["friction"]),
            "self_collision": bool(con["self_collision"])}
    return coupled(comment, "v6", out, V6B_FRAMES, {"paper": mat}, [body],
                   box_air(out, "v6", [4, 2, 2], V6B_FRAMES, floor=True, solids=[copy(TEASER_DRYER)],
                           seed=["band", "nozzle"], dump_stride=4, reserve_m=4),
                   copy(TEASER_CONTACT), copy(TEASER_NEWTON), copy(TEASER_LINEAR_SOLVER), planes=floor_plane(),
                   debug_penetration=True)


def v6c_support_z(on_floor):
    """The stack's support (the shell's floor plane under it). On the floor: FLOOR_Z, where the air cannot see the stack (a
    sheet within half a cell of the floor closes no face: src/air/README.md, Walls; aero-s2-measurements.md 5.5). Else the
    plane that puts the stack's middle halfway between the centre of the first row of L_b 5 cells above the floor and that
    row's top face, so that the whole stack crosses the segments from the first row's centres to the second's and the face
    between them goes to the top card, the crossing nearest the face's centre (aero-s2-measurements.md 4.2)."""
    if on_floor:
        return FLOOR_Z
    c1, f1 = FLOOR_Z + 0.5 * DX_B, FLOOR_Z + DX_B
    return 0.5 * (c1 + f1) - stack_offset(0.5 * (V6C_CARDS - 1))


def stack_offset(k):
    """Card k's mid-surface above the support: the bottom card at its offset plus d_hat (a vertex-plane pair at its activation
    distance), the next at the pair offset (twice the per-body offset) plus d_hat above it: the contact offset spacing."""
    return V6C_THICKNESS + D_HAT + k * (2 * V6C_THICKNESS + D_HAT)


def v6c_scene(on_floor):
    out = "c_stack_on_floor" if on_floor else "c_stack"
    mat = paper(SIGMA_CARD)
    zs = v6c_support_z(on_floor)
    dryer = copy(TEASER_DRYER)
    dryer["center"] = list(V6C_DRYER_CENTRE)
    where = (f"on the floor (the shell's plane at the air's floor z = {FLOOR_Z:g} m: the stack lies within half a cell of "
             f"it, where the air builds no wall, so the air never sees it; aero_run --check counts its walls; not run)"
             if on_floor else
             f"on the shell's support plane at z = {zs:.10g} m, {(zs - FLOOR_Z) * 1e3:.4g} mm above the air's floor (z = "
             f"{FLOOR_Z:g} m), which the air does not see: the stack lies in the first row of L_b 5 cells above its centre, the "
             f"faces above it going to the top card (V6(c)'s deviation: on the air's floor the stack is invisible to the air)")
    comment = (
        f"S3 Task 9, V6(c) (tool/gen_aero_scenes.py v6; doc/aero-s3-measurements.md section 4): {V6C_CARDS} cards of "
        f"{CARD_CHORD * 100:g} x 8 cm ({V6C_MESH}, 5 mm quads; V5's card material: sigma_s {SIGMA_CARD} g/m^2, k_bend "
        f"E t^3 / (24 (1 - nu^2))) stacked level at the contact offset spacing (per-body offset {V6C_THICKNESS:g} m, the "
        f"card shuffle's, friction {V6C_FRICTION:g}; pair offset plus d_hat apart), {where}; their centre 30 cm downstream of "
        f"the outlet of a dryer (the teaser's: radius 2 cm, length 15 cm, 12 m/s ramped over 0.1 s, its dye) whose axis lies "
        f"along +x 3 cm above the floor, at ({', '.join(f'{c:g}' for c in V6C_DRYER_CENTRE)}) m, in a 1 m box with the "
        f"floor z- NEUMANN and five open sides, particles in the band and the nozzle; L_b 5, flowmap_stride 1; the teaser's "
        f"contact; S3 section 5's coupling; the shell's debug penetration sweep on; {V6C_FRAMES} frames of {DT:g} s.")
    bodies = [{"name": f"card{k}", "type": "cloth", "file": ASSET_S3_REF + V6C_MESH, "material": "card",
               "move_to_origin": False, "rotation": [0.0, 0.0, 0.0],
               "translation": [V6C_STACK_X, 0.5, zs + stack_offset(k)], "thickness": V6C_THICKNESS,
               "friction": V6C_FRICTION, "self_collision": False} for k in range(V6C_CARDS)]
    return coupled(comment, "v6", out, V6C_FRAMES, {"card": mat}, bodies,
                   box_air(out, "v6", [1, 1, 1], V6C_FRAMES, floor=True, solids=[dryer], seed=["band", "nozzle"],
                           dump_stride=2),
                   copy(TEASER_CONTACT), copy(TEASER_NEWTON), copy(TEASER_LINEAR_SOLVER), planes=floor_plane(zs),
                   debug_penetration=True)


def v6_files():
    """{file name: JSON object} of V6's scenes."""
    return {
        "v6a_landing.json": v6a_scene(True),
        "v6a_landing_nowarm.json": v6a_scene(False),
        "v6b_folded_jet.json": v6b_scene(),
        "v6c_stack.json": v6c_scene(False),
        "v6c_stack_on_floor.json": v6c_scene(True),
    }


def mesh_files(set_name):
    """{file name: OBJ text} of the meshes a set's scenes name (asset/aero/s3/)."""
    names = [m for _, _, m in V5_CARDS] if set_name == "v5" else ["a4_flat.obj", V6C_MESH]
    return {n: mesh_text(n) for n in names}


LIST_OF_NUMBERS = re.compile(r"\[\s+([-0-9.e+,\s]+?)\s+\]")


def text(obj):
    """Two-space JSON with every list of numbers on one line, as the hand-written scenes have them."""
    body = json.dumps(obj, indent=2)
    body = LIST_OF_NUMBERS.sub(lambda m: "[" + ", ".join(x.strip() for x in m.group(1).split(",")) + "]", body)
    return body + "\n"


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("set", choices=["v4", "v5", "v6"])
    p.add_argument("--check", action="store_true", help="write nothing; exit 1 when a committed file differs")
    a = p.parse_args()
    files = {"v4": v4_files, "v5": v5_files, "v6": v6_files}[a.set]()
    targets = [(AERO_DIR / name, text(obj)) for name, obj in files.items()]
    if a.set in ("v5", "v6"):
        targets += [(ASSET_S3 / name, body) for name, body in mesh_files(a.set).items()]
    differ = []
    for path, body in targets:
        if a.check:
            # line endings aside: git's autocrlf checks the committed (LF) files out with CRLF on Windows
            if not path.exists() or path.read_bytes().decode("utf-8").replace("\r\n", "\n") != body:
                differ.append(path.relative_to(ROOT).as_posix())
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(body, encoding="utf-8", newline="\n")
    if a.check:
        for name in differ:
            print(f"differs: {name}")
        print(f"{len(targets)} files, {len(differ)} differ")
        return 1 if differ else 0
    print(f"wrote {len(targets)} files: {len(files)} scenes into {AERO_DIR.relative_to(ROOT).as_posix()}"
          + (f", {len(targets) - len(files)} meshes into {ASSET_S3.relative_to(ROOT).as_posix()}" if len(targets) > len(files) else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
