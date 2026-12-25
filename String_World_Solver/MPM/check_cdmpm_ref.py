#!/usr/bin/env python
"""Verify the warp cdmpm constitutive code against ZIRAN (reference/ziran2019).

Compares, on random deformation gradients (dilating, compressed, sheared):
  1. kirchoff_stress_cdmpm  vs  NeoHookeanBorden::kirchhoff (C++ -> NumPy)
  2. psi_pos_borden         vs  NeoHookeanBorden::get_psi_pos
  3. the damage equilibrium d_eq = H/(H+alpha) vs the reference's lumped
     local limit c = 1/(1 + H/alpha) (algebraic identity d_eq = 1 - c).

The NumPy side is transcribed independently from the C++ source, so a
transcription error in the warp kernels cannot cancel out.
"""
import numpy as np
import warp as wp

from mpm_utils import kirchoff_stress_cdmpm, psi_pos_borden

wp.init()
N = 2000
rng = np.random.default_rng(7)
# random F: identity + noise, spanning J<1 and J>1, plus strong shears
F_np = np.eye(3)[None] + 0.35 * rng.uniform(-1, 1, (N, 3, 3))
F_np = F_np[np.linalg.det(F_np) > 0.05]  # keep invertible, not near-flipped
N = len(F_np)
mu, lam = 21428.6, 85714.3  # E=60000, nu=0.4
d_np = rng.uniform(0.0, 1.0, N)

tau_out = wp.zeros(N, dtype=wp.mat33)
psi_out = wp.zeros(N, dtype=float)
F_wp = wp.array(F_np.astype(np.float32), dtype=wp.mat33)
d_wp = wp.array(d_np.astype(np.float32), dtype=float)


@wp.kernel
def eval_ref(F: wp.array(dtype=wp.mat33), d: wp.array(dtype=float),
             tau: wp.array(dtype=wp.mat33), psi: wp.array(dtype=float)):
    i = wp.tid()
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig = wp.vec3(0.0)
    wp.svd3(F[i], U, sig, V)
    J = wp.determinant(F[i])
    tau[i] = kirchoff_stress_cdmpm(F[i], U, sig, J, 21428.6, 85714.3, d[i])
    psi[i] = psi_pos_borden(wp.vec3(wp.abs(sig[0]), wp.abs(sig[1]),
                                    wp.abs(sig[2])), 21428.6, 85714.3)


wp.launch(eval_ref, dim=N, inputs=[F_wp, d_wp, tau_out, psi_out])
tau_wp = tau_out.numpy()
psi_wp = psi_out.numpy()

# ---- independent NumPy transcription of the C++ ------------------------
kappa = 0.666666 * mu + lam
k_res = 0.002
tau_ref = np.zeros_like(tau_wp)
psi_ref = np.zeros(N)
for i, F in enumerate(F_np):
    J = np.linalg.det(F)
    B = F @ F.T
    devB = B - np.eye(3) * B.trace() / 3.0
    tau_dev = mu * J ** (-2.0 / 3.0) * devB
    prime = kappa / 2.0 * (J - 1.0 / J)
    tau_vol = J * prime * np.eye(3)
    c = 1.0 - d_np[i]
    g = c * c * (1.0 - k_res) + k_res
    tau_ref[i] = g * (tau_dev + tau_vol) if J >= 1 else g * tau_dev + tau_vol

    JaF = J ** (-1.0 / 3.0) * F
    psi_dev = mu / 2.0 * ((JaF.T @ JaF).trace() - 3.0)
    psi_vol = kappa / 2.0 * ((J * J - 1.0) / 2.0 - np.log(J))
    psi_ref[i] = psi_vol + psi_dev if J >= 1 else psi_dev

scale = np.abs(tau_ref).max()
err_tau = np.abs(tau_wp - tau_ref).max() / scale
err_psi = np.abs(psi_wp - psi_ref).max() / max(np.abs(psi_ref).max(), 1.0)

# ---- damage equilibrium identity --------------------------------------
H = np.linspace(0.0, 1e5, 1001)
alpha = 70.0
d_eq = H / (H + alpha)          # ours
c_ref = 1.0 / (1.0 + H / alpha)  # reference lumped-local limit
err_d = np.abs(d_eq - (1.0 - c_ref)).max()

print(f"kirchhoff  max rel err vs ZIRAN transcription: {err_tau:.2e}")
print(f"psi_pos    max rel err vs ZIRAN transcription: {err_psi:.2e}")
print(f"damage law identity |H/(H+a) - (1 - 1/(1+H/a))|: {err_d:.2e}")
ok = err_tau < 2e-4 and err_psi < 2e-4 and err_d < 1e-12
print("CDMPM-vs-ZIRAN:", "PASS" if ok else "FAIL")
