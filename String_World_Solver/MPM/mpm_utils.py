import warp as wp
from warp_utils import *
import numpy as np
import math


# compute stress from F
@wp.func
def kirchoff_stress_FCR(
    F: wp.mat33, U: wp.mat33, V: wp.mat33, J: float, mu: float, lam: float
):
    # compute kirchoff stress for FCR model (remember tau = P F^T)
    R = U * wp.transpose(V)
    id = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    return 2.0 * mu * (F - R) * wp.transpose(F) + id * lam * J * (J - 1.0)

# Water (material 6): a weakly compressible Newtonian fluid,
#     sigma = -p I + 2 mu D,     p = (K / gamma) (J^-gamma - 1),     D = sym(grad v),
# the Tait equation of state (Monaghan 1994; Becker & Teschner 2007) with
# gamma = 7 for water. K is the bulk modulus at rest (dp/dJ = -K at J = 1) and
# the stiffness grows as J^-(gamma + 1) under compression, so the fluid resists
# being squeezed ever harder. K is an artificial stiffness chosen for the flow
# at hand, not water's 2.2 GPa: the density error is about rho v^2 / K and the
# sound speed sqrt(K / rho) sets the time step (dt < dx / (c + v)). With
# fluid_tension = 0 a stretched fluid (J > 1) carries no pressure, so free
# drops do not pull their neighbours back; that is what keeps a splash from
# clumping. D comes from the APIC affine velocity C (= grad v for the quadratic
# kernel). A fluid has no shear memory: g2p advances only the volume ratio,
# J <- J (1 + dt div v), and stores F = J^(1/3) I, so F stays isotropic and
# well conditioned however far the fluid flows (and the det form's spurious
# dt^2 w^2 inflation under rotation never enters). Returns the Kirchhoff
# stress J sigma, which p2g_apic_with_stress multiplies by the initial volume.
# `zeta` is an artificial bulk viscosity, zeta tr(D) I: with FLIP transfers
# the grid-scale acoustic ringing of the stiff equation of state is no longer
# filtered away each step and a resting pool never settles; a bulk viscosity
# damps those compressive modes and leaves the (nearly divergence-free)
# sloshing alone. It is set as zeta = alpha sqrt(K rho) dx, Monaghan's form,
# so the per-step damping of the grid-scale mode does not depend on dx.
@wp.func
def kirchoff_stress_water(J: float, bulk: float, gamma: float, viscosity: float,
                          zeta: float, C: wp.mat33, tension: int):
    p = bulk / gamma * (wp.pow(J, -gamma) - 1.0)
    if tension == 0:
        p = wp.max(p, 0.0)
    id = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    D = (C + wp.transpose(C)) * 0.5
    cauchy = id * (-p + zeta * wp.trace(D)) + D * (2.0 * viscosity)
    return J * cauchy

@wp.func
def kirchoff_stress_neoHookean(
    F: wp.mat33, U: wp.mat33, V: wp.mat33, J: float, sig: wp.vec3, mu: float, lam: float
):
    # compute kirchoff stress for FCR model (remember tau = P F^T)
    b = wp.vec3(sig[0] * sig[0], sig[1] * sig[1], sig[2] * sig[2])
    b_hat = b - wp.vec3(
        (b[0] + b[1] + b[2]) / 3.0,
        (b[0] + b[1] + b[2]) / 3.0,
        (b[0] + b[1] + b[2]) / 3.0,
    )
    tau = mu * J ** (-2.0 / 3.0) * b_hat + lam / 2.0 * (J * J - 1.0) * wp.vec3(
        1.0, 1.0, 1.0
    )
    return (
        U
        * wp.mat33(tau[0], 0.0, 0.0, 0.0, tau[1], 0.0, 0.0, 0.0, tau[2])
        * wp.transpose(V)
        * wp.transpose(F)
    )


@wp.func
def kirchoff_stress_StVK(
    F: wp.mat33, U: wp.mat33, V: wp.mat33, sig: wp.vec3, mu: float, lam: float
):
    sig = wp.vec3(
        wp.max(sig[0], 0.01), wp.max(sig[1], 0.01), wp.max(sig[2], 0.01)
    )  # add this to prevent NaN in extrem cases
    epsilon = wp.vec3(wp.log(sig[0]), wp.log(sig[1]), wp.log(sig[2]))
    log_sig_sum = wp.log(sig[0]) + wp.log(sig[1]) + wp.log(sig[2])
    ONE = wp.vec3(1.0, 1.0, 1.0)
    tau = 2.0 * mu * epsilon + lam * log_sig_sum * ONE
    return (
        U
        * wp.mat33(tau[0], 0.0, 0.0, 0.0, tau[1], 0.0, 0.0, 0.0, tau[2])
        * wp.transpose(V)
        * wp.transpose(F)
    )


@wp.func
def kirchoff_stress_drucker_prager(
    F: wp.mat33, U: wp.mat33, V: wp.mat33, sig: wp.vec3, mu: float, lam: float
):
    log_sig_sum = wp.log(sig[0]) + wp.log(sig[1]) + wp.log(sig[2])
    center00 = 2.0 * mu * wp.log(sig[0]) * (1.0 / sig[0]) + lam * log_sig_sum * (
        1.0 / sig[0]
    )
    center11 = 2.0 * mu * wp.log(sig[1]) * (1.0 / sig[1]) + lam * log_sig_sum * (
        1.0 / sig[1]
    )
    center22 = 2.0 * mu * wp.log(sig[2]) * (1.0 / sig[2]) + lam * log_sig_sum * (
        1.0 / sig[2]
    )
    center = wp.mat33(center00, 0.0, 0.0, 0.0, center11, 0.0, 0.0, 0.0, center22)
    return U * center * wp.transpose(V) * wp.transpose(F)


@wp.func
def von_mises_return_mapping(F_trial: wp.mat33, model: MPMModelStruct, p: int):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig_old = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig_old, V)

    sig = wp.vec3(
        wp.max(sig_old[0], 0.01), wp.max(sig_old[1], 0.01), wp.max(sig_old[2], 0.01)
    )  # add this to prevent NaN in extrem cases
    epsilon = wp.vec3(wp.log(sig[0]), wp.log(sig[1]), wp.log(sig[2]))
    temp = (epsilon[0] + epsilon[1] + epsilon[2]) / 3.0

    tau = 2.0 * model.mu[p] * epsilon + model.lam[p] * (
        epsilon[0] + epsilon[1] + epsilon[2]
    ) * wp.vec3(1.0, 1.0, 1.0)
    sum_tau = tau[0] + tau[1] + tau[2]
    cond = wp.vec3(
        tau[0] - sum_tau / 3.0, tau[1] - sum_tau / 3.0, tau[2] - sum_tau / 3.0
    )
    if wp.length(cond) > model.yield_stress[p]:
        epsilon_hat = epsilon - wp.vec3(temp, temp, temp)
        epsilon_hat_norm = wp.length(epsilon_hat) + 1e-6
        delta_gamma = epsilon_hat_norm - model.yield_stress[p] / (2.0 * model.mu[p])
        epsilon = epsilon - (delta_gamma / epsilon_hat_norm) * epsilon_hat
        sig_elastic = wp.mat33(
            wp.exp(epsilon[0]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[1]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[2]),
        )
        F_elastic = U * sig_elastic * wp.transpose(V)
        if model.hardening == 1:
            model.yield_stress[p] = (
                model.yield_stress[p] + 2.0 * model.mu[p] * model.xi * delta_gamma
            )
        return F_elastic
    else:
        return F_trial

@wp.func
def von_mises_return_mapping_with_damage(
    F_trial: wp.mat33, model: MPMModelStruct, p: int
):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig_old = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig_old, V)

    sig = wp.vec3(
        wp.max(sig_old[0], 0.01), wp.max(sig_old[1], 0.01), wp.max(sig_old[2], 0.01)
    )  # add this to prevent NaN in extrem cases
    epsilon = wp.vec3(wp.log(sig[0]), wp.log(sig[1]), wp.log(sig[2]))
    temp = (epsilon[0] + epsilon[1] + epsilon[2]) / 3.0

    tau = 2.0 * model.mu[p] * epsilon + model.lam[p] * (
        epsilon[0] + epsilon[1] + epsilon[2]
    ) * wp.vec3(1.0, 1.0, 1.0)
    sum_tau = tau[0] + tau[1] + tau[2]
    cond = wp.vec3(
        tau[0] - sum_tau / 3.0, tau[1] - sum_tau / 3.0, tau[2] - sum_tau / 3.0
    )
    if wp.length(cond) > model.yield_stress[p]:
        if model.yield_stress[p] <= 0:
            return F_trial
        epsilon_hat = epsilon - wp.vec3(temp, temp, temp)
        epsilon_hat_norm = wp.length(epsilon_hat) + 1e-6
        delta_gamma = epsilon_hat_norm - model.yield_stress[p] / (2.0 * model.mu[p])
        epsilon = epsilon - (delta_gamma / epsilon_hat_norm) * epsilon_hat
        model.yield_stress[p] = model.yield_stress[p] - model.softening * wp.length(
            (delta_gamma / epsilon_hat_norm) * epsilon_hat
        )
        if model.yield_stress[p] <= 0:
            model.mu[p] = 0.0
            model.lam[p] = 0.0
        sig_elastic = wp.mat33(
            wp.exp(epsilon[0]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[1]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[2]),
        )
        F_elastic = U * sig_elastic * wp.transpose(V)
        if model.hardening == 1:
            model.yield_stress[p] = (
                model.yield_stress[p] + 2.0 * model.mu[p] * model.xi * delta_gamma
            )
        return F_elastic
    else:
        return F_trial


# Bread crumb: von Mises plastic denting plus tensile continuum damage.
# The plastic flow keeps its yield stress (no hardening, no softening), so
# squeezing dissipates into a permanent dent instead of springing back. Damage
# D grows while the largest principal log strain of the trial state exceeds the
# particle's own fracture_strain (per-particle, so strength heterogeneity can
# seed cracks); the stress kernel scales stress by (1 - D), so a fully damaged
# particle carries nothing and a crack opens wherever the material is actually
# stretched past its limit -- no pre-scored path. Compression never damages.
@wp.func
def bread_return_mapping(
    F_trial: wp.mat33, model: MPMModelStruct, p: int, dt: float
):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig_old = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig_old, V)

    sig = wp.vec3(
        wp.max(sig_old[0], 0.01), wp.max(sig_old[1], 0.01), wp.max(sig_old[2], 0.01)
    )
    epsilon = wp.vec3(wp.log(sig[0]), wp.log(sig[1]), wp.log(sig[2]))

    # tensile damage, driven by the trial stretch of this substep. Gated on
    # positive volumetric strain: material that is being squeezed (a finger
    # indenting the loaf) shears and bulges but must not tear -- only actual
    # dilation (the pull opening a crack) grows damage.
    eps_max = wp.max(epsilon[0], wp.max(epsilon[1], epsilon[2]))
    overshoot = eps_max - model.fracture_strain[p]
    if overshoot > 0.0 and (epsilon[0] + epsilon[1] + epsilon[2]) > 0.0:
        model.particle_damage[p] = wp.min(
            model.particle_damage[p] + dt * model.damage_rate * overshoot, 1.0
        )

    # von Mises return mapping, yield stress held constant
    temp = (epsilon[0] + epsilon[1] + epsilon[2]) / 3.0
    tau = 2.0 * model.mu[p] * epsilon + model.lam[p] * (
        epsilon[0] + epsilon[1] + epsilon[2]
    ) * wp.vec3(1.0, 1.0, 1.0)
    sum_tau = tau[0] + tau[1] + tau[2]
    cond = wp.vec3(
        tau[0] - sum_tau / 3.0, tau[1] - sum_tau / 3.0, tau[2] - sum_tau / 3.0
    )
    if wp.length(cond) > model.yield_stress[p]:
        epsilon_hat = epsilon - wp.vec3(temp, temp, temp)
        epsilon_hat_norm = wp.length(epsilon_hat) + 1e-6
        delta_gamma = epsilon_hat_norm - model.yield_stress[p] / (2.0 * model.mu[p])
        epsilon = epsilon - (delta_gamma / epsilon_hat_norm) * epsilon_hat
        sig_elastic = wp.mat33(
            wp.exp(epsilon[0]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[1]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[2]),
        )
        return U * sig_elastic * wp.transpose(V)
    else:
        return F_trial


# Tensile part of the strain energy for cdmpm: NeoHookeanBorden volumetric-
# deviatoric split, transcribed from ZIRAN's NeoHookeanBorden::get_psi_pos
# (reference/ziran2019/.../NeoHookeanBorden.cpp), evaluated from the
# singular values of F. psi_dev = mu/2 (J^(-2/3) tr(F F^T) - 3) always;
# psi_vol = kappa/2 ((J^2-1)/2 - log J) joins psi+ only under dilation.
@wp.func
def psi_pos_borden(sig: wp.vec3, mu: float, lam: float):
    J1 = sig[0] * sig[1] * sig[2]
    kappa = 0.666666 * mu + lam
    tr_b = sig[0] * sig[0] + sig[1] * sig[1] + sig[2] * sig[2]
    psi_dev = 0.5 * mu * (wp.pow(J1, -2.0 / 3.0) * tr_b - 3.0)
    psi_vol = 0.5 * kappa * (0.5 * (J1 * J1 - 1.0) - wp.log(J1))
    if J1 >= 1.0:
        return psi_dev + psi_vol
    return psi_dev


# CD-MPM style phase-field fracture (Wolper et al., "CD-MPM", SIGGRAPH 2019;
# local Miehe-type variant, no Laplacian regularization). Per-particle damage
# d in [0,1) is driven by a history field H = max_t(psi+ - psi_cr): the
# largest tensile part of the strain energy ever seen past the threshold.
# Damage relaxes viscously toward its equilibrium d_eq = H / (H + alpha),
# so alpha sets how fast the material softens past the threshold and eta the
# time scale (brittleness). The stress kernel degrades ONLY the tensile
# principal stresses by g(d) = (1-d)^2: broken material still resists
# compression, so crumbs and crack faces keep their shape (bread, not mud).
# A constant-yield von Mises return gives mild plastic denting on top.
@wp.func
def cdmpm_return_mapping(
    F_trial: wp.mat33, model: MPMModelStruct, p: int, dt: float
):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig_old = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig_old, V)

    sig = wp.vec3(
        wp.max(sig_old[0], 0.01), wp.max(sig_old[1], 0.01), wp.max(sig_old[2], 0.01)
    )
    epsilon = wp.vec3(wp.log(sig[0]), wp.log(sig[1]), wp.log(sig[2]))

    eps_v = epsilon[0] + epsilon[1] + epsilon[2]
    J1 = sig[0] * sig[1] * sig[2]
    psi_plus = psi_pos_borden(sig, model.mu[p], model.lam[p])

    # crack-closure condition (our deviation from the reference, where
    # deviatoric energy drives damage in compression too): the history
    # field only grows while the material dilates. Their tongs pinch the
    # crust lightly; our hands indent the loaf 4 cm, and confined material
    # bulging around a finger must not fracture -- only genuine opening
    # (the pull) drives damage.
    h = psi_plus - model.psi_cr[p]
    if h > model.particle_H[p] and J1 >= 1.0:
        model.particle_H[p] = h
    if model.particle_H[p] > 0.0:
        d_eq = model.particle_H[p] / (model.particle_H[p] + model.damage_alpha)
        d = model.particle_damage[p]
        if d_eq > d:
            model.particle_damage[p] = wp.min(
                d + (dt / model.damage_eta) * (d_eq - d), 1.0
            )

    # von Mises return with damage-degraded yield: intact crumb only dents
    # mildly, but material in the damage process zone flows plastically at a
    # much lower yield -- it DRAWS into fibrous strands across the opening
    # crack (wire-drawing) instead of snapping clean. The floor keeps drawn
    # strands carrying a little tension so they stretch, thin, and only then
    # rupture.
    d2 = model.particle_damage[p]
    y_eff = model.yield_stress[p] * wp.max((1.0 - d2) * (1.0 - d2), 0.08)
    temp = eps_v / 3.0
    tau = 2.0 * model.mu[p] * epsilon + model.lam[p] * eps_v * wp.vec3(1.0, 1.0, 1.0)
    sum_tau = tau[0] + tau[1] + tau[2]
    cond = wp.vec3(
        tau[0] - sum_tau / 3.0, tau[1] - sum_tau / 3.0, tau[2] - sum_tau / 3.0
    )
    if wp.length(cond) > y_eff:
        epsilon_hat = epsilon - wp.vec3(temp, temp, temp)
        epsilon_hat_norm = wp.length(epsilon_hat) + 1e-6
        delta_gamma = epsilon_hat_norm - y_eff / (2.0 * model.mu[p])
        epsilon = epsilon - (delta_gamma / epsilon_hat_norm) * epsilon_hat
        sig_elastic = wp.mat33(
            wp.exp(epsilon[0]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[1]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon[2]),
        )
        return U * sig_elastic * wp.transpose(V)
    else:
        return F_trial


# Degraded Kirchhoff stress for cdmpm: NeoHookeanBorden, transcribed from
# ZIRAN's NeoHookeanBorden::kirchhoff (reference/ziran2019). g(d) degrades
# the deviatoric stress always and the volumetric stress only under
# dilation (J >= 1): broken material loses shear strength but still
# resists compression.
@wp.func
def kirchoff_stress_cdmpm(
    F: wp.mat33, U: wp.mat33, sig: wp.vec3, J: float,
    mu: float, lam: float, d: float
):
    k_res = 0.002  # residual_phase, as in the reference bread scene
    c = 1.0 - d
    g = c * c * (1.0 - k_res) + k_res
    kappa = 0.666666 * mu + lam
    B = F * wp.transpose(F)
    tr_b = B[0, 0] + B[1, 1] + B[2, 2]
    Js = wp.max(J, 0.001)
    tau_dev = mu * wp.pow(Js, -2.0 / 3.0) * (
        B - wp.mat33(tr_b / 3.0, 0.0, 0.0, 0.0, tr_b / 3.0, 0.0,
                     0.0, 0.0, tr_b / 3.0)
    )
    prime = 0.5 * kappa * (Js - 1.0 / Js)
    tau_vol = Js * prime * wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0,
                                    0.0, 0.0, 1.0)
    if Js >= 1.0:
        return g * (tau_dev + tau_vol)
    return g * tau_dev + tau_vol


# Snow (Stomakhin et al., "A material point method for snow simulation",
# SIGGRAPH 2013). Multiplicative split F = F_e F_p. The elastic singular
# values are clamped to [1 - theta_c, 1 + theta_s]; whatever is clamped away
# goes into the plastic part, tracked by its determinant Jp. Compaction
# (Jp < 1) hardens the material: mu, lam scale by exp(xi (1 - Jp)), capped
# at hardening_max. Loose powder (Jp ~ 1) therefore flows and crumbles,
# while snow squeezed into a ball stiffens and holds together -- the stress
# is the fixed-corotated model, which carries tension up to theta_s, so
# compacted particles cohere.
@wp.func
def snow_hardening(model: MPMModelStruct, Jp: float):
    return wp.clamp(wp.exp(model.xi * (1.0 - Jp)), model.hardening_min, model.hardening_max)


# Sintering: loose powder has almost no tensile strength (a handful parts
# from the drift), compacted snow has the paper's. The critical stretch
# ramps from theta_s_loose to theta_s over `sinter_dj` of compaction past
# `sinter_j0`, so a packed ball coheres while the drift it was taken from
# does not come along -- and snow only nudged a few percent stays powder
# (with j0 = 0 a 3 % compaction already gave 15x the loose cohesion and the
# loose snow under the lifted cup hung as a strand). With sinter_dj = 0
# this is the plain model.
@wp.func
def snow_theta_s(model: MPMModelStruct, Jp: float):
    if model.sinter_dj <= 0.0:
        return model.theta_s
    s = wp.clamp((1.0 - Jp - model.sinter_j0) / model.sinter_dj, 0.0, 1.0)
    return model.theta_s_loose + (model.theta_s - model.theta_s_loose) * s


@wp.func
def snow_return_mapping(
    F_trial: wp.mat33, state: MPMStateStruct, model: MPMModelStruct, p: int
):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig, V)
    lo = 1.0 - model.theta_c
    hi = 1.0 + snow_theta_s(model, state.particle_Jp[p])
    sig_c = wp.vec3(
        wp.clamp(sig[0], lo, hi), wp.clamp(sig[1], lo, hi), wp.clamp(sig[2], lo, hi)
    )
    # the clamped-away stretch is plastic: Jp_new = Jp * det(sig) / det(sig_c)
    J_trial = sig[0] * sig[1] * sig[2]
    J_e = sig_c[0] * sig_c[1] * sig_c[2]
    Jp = state.particle_Jp[p] * J_trial / J_e
    # keep Jp in a sane range: a flipped or collapsed trial F must not poison
    # the hardening for the rest of the run
    state.particle_Jp[p] = wp.clamp(Jp, 0.05, 20.0)
    return U * wp.diag(sig_c) * wp.transpose(V)


# Granular snow (snow_granular = 1): loose powder yields like a cohesive
# sand, packed snow like a sintered solid. In the log principal strains e of
# F_e: a compaction cap -- volumetric compression past 3 log(1 - theta_c) is
# plastic and lowers Jp, which stiffens the snow by snow_hardening as in the
# box model; a Drucker-Prager cone (Klar et al. 2016, friction from
# model.alpha) whose apex is moved into tension by a cohesion equal to the
# sintered critical stretch snow_theta_s(Jp), so loose powder barely coheres
# and packed snow holds together; and tension past the apex projects onto
# it -- the grains separate. The box clamps each stretch alone, so loose
# powder pulled apart draws out plastically without limit into strands and
# skirts (reads as sticky); here the separated volume goes back into Jp
# (dilation loosens, capped at the loose state).
@wp.func
def snow_granular_return_mapping(
    F_trial: wp.mat33, state: MPMStateStruct, model: MPMModelStruct, p: int
):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig, V)
    e = wp.vec3(
        wp.log(wp.max(sig[0], 1e-6)), wp.log(wp.max(sig[1], 1e-6)), wp.log(wp.max(sig[2], 1e-6))
    )
    Jp = state.particle_Jp[p]
    tr = e[0] + e[1] + e[2]
    cap = 3.0 * wp.log(1.0 - model.theta_c)
    if tr < cap:
        d = tr - cap
        e = e - wp.vec3(d / 3.0, d / 3.0, d / 3.0)
        Jp = Jp * wp.exp(d)
        tr = cap
    c = snow_theta_s(model, Jp)
    tr_c = tr - 3.0 * c
    if tr_c > 0.0:
        e = wp.vec3(c, c, c)
        Jp = wp.min(Jp * wp.exp(tr_c), wp.max(Jp, 1.0))
    else:
        e_hat = e - wp.vec3(tr / 3.0, tr / 3.0, tr / 3.0)
        n_hat = wp.length(e_hat)
        dg = n_hat + (3.0 * model.lam[p] + 2.0 * model.mu[p]) / (2.0 * model.mu[p]) * tr_c * model.alpha
        if dg > 0.0 and n_hat > 1e-12:
            e = e - e_hat * (dg / n_hat)
    state.particle_Jp[p] = wp.clamp(Jp, 0.05, 20.0)
    return U * wp.diag(wp.vec3(wp.exp(e[0]), wp.exp(e[1]), wp.exp(e[2]))) * wp.transpose(V)


@wp.func
def kirchoff_stress_snow(
    F: wp.mat33, U: wp.mat33, V: wp.mat33, J: float, mu: float, lam: float,
    h: float
):
    # fixed corotated with hardened Lame parameters
    R = U * wp.transpose(V)
    id = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    return 2.0 * h * mu * (F - R) * wp.transpose(F) + id * h * lam * J * (J - 1.0)


# for toothpaste
@wp.func
def viscoplasticity_return_mapping_with_StVK(
    F_trial: wp.mat33, model: MPMModelStruct, p: int, dt: float
):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig_old = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig_old, V)

    sig = wp.vec3(
        wp.max(sig_old[0], 0.01), wp.max(sig_old[1], 0.01), wp.max(sig_old[2], 0.01)
    )  # add this to prevent NaN in extrem cases
    b_trial = wp.vec3(sig[0] * sig[0], sig[1] * sig[1], sig[2] * sig[2])
    epsilon = wp.vec3(wp.log(sig[0]), wp.log(sig[1]), wp.log(sig[2]))
    trace_epsilon = epsilon[0] + epsilon[1] + epsilon[2]
    epsilon_hat = epsilon - wp.vec3(
        trace_epsilon / 3.0, trace_epsilon / 3.0, trace_epsilon / 3.0
    )
    s_trial = 2.0 * model.mu[p] * epsilon_hat
    s_trial_norm = wp.length(s_trial)
    y = s_trial_norm - wp.sqrt(2.0 / 3.0) * model.yield_stress[p]
    if y > 0:
        mu_hat = model.mu[p] * (b_trial[0] + b_trial[1] + b_trial[2]) / 3.0
        s_new_norm = s_trial_norm - y / (
            1.0 + model.plastic_viscosity / (2.0 * mu_hat * dt)
        )
        s_new = (s_new_norm / s_trial_norm) * s_trial
        epsilon_new = 1.0 / (2.0 * model.mu[p]) * s_new + wp.vec3(
            trace_epsilon / 3.0, trace_epsilon / 3.0, trace_epsilon / 3.0
        )
        sig_elastic = wp.mat33(
            wp.exp(epsilon_new[0]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon_new[1]),
            0.0,
            0.0,
            0.0,
            wp.exp(epsilon_new[2]),
        )
        F_elastic = U * sig_elastic * wp.transpose(V)
        return F_elastic
    else:
        return F_trial


@wp.func
def sand_return_mapping(
    F_trial: wp.mat33, state: MPMStateStruct, model: MPMModelStruct, p: int
):
    U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    sig = wp.vec3(0.0)
    wp.svd3(F_trial, U, sig, V)

    epsilon = wp.vec3(
        wp.log(wp.max(wp.abs(sig[0]), 1e-14)),
        wp.log(wp.max(wp.abs(sig[1]), 1e-14)),
        wp.log(wp.max(wp.abs(sig[2]), 1e-14)),
    )
    sigma_out = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    tr = epsilon[0] + epsilon[1] + epsilon[2]  # + state.particle_Jp[p]
    epsilon_hat = epsilon - wp.vec3(tr / 3.0, tr / 3.0, tr / 3.0)
    epsilon_hat_norm = wp.length(epsilon_hat)
    delta_gamma = (
        epsilon_hat_norm
        + (3.0 * model.lam[p] + 2.0 * model.mu[p])
        / (2.0 * model.mu[p])
        * tr
        * model.alpha
    )

    if delta_gamma <= 0:
        F_elastic = F_trial

    if delta_gamma > 0 and tr > 0:
        F_elastic = U * wp.transpose(V)

    if delta_gamma > 0 and tr <= 0:
        H = epsilon - epsilon_hat * (delta_gamma / epsilon_hat_norm)
        s_new = wp.vec3(wp.exp(H[0]), wp.exp(H[1]), wp.exp(H[2]))

        F_elastic = U * wp.diag(s_new) * wp.transpose(V)
    return F_elastic


@wp.kernel
def compute_mu_lam_from_E_nu(state: MPMStateStruct, model: MPMModelStruct):
    p = wp.tid()
    model.mu[p] = model.E[p] / (2.0 * (1.0 + model.nu[p]))
    model.lam[p] = model.E[p] * model.nu[p]  / ((1.0 + model.nu[p]) * (1.0 - 2.0 * model.nu[p]))

@wp.kernel
def compute_bulk(state:MPMStateStruct, model:MPMModelStruct):
    p = wp.tid()
    model.bulk[p] = model.lam[p] + 2./3. * model.mu[p]

@wp.kernel
def zero_grid(state: MPMStateStruct, model: MPMModelStruct):
    grid_x, grid_y, grid_z = wp.tid()
    state.grid_m[grid_x, grid_y, grid_z] = 0.0
    state.grid_v_in[grid_x, grid_y, grid_z] = wp.vec3(0.0, 0.0, 0.0)
    state.grid_v_out[grid_x, grid_y, grid_z] = wp.vec3(0.0, 0.0, 0.0)


@wp.func
def compute_dweight(
    model: MPMModelStruct, w: wp.mat33, dw: wp.mat33, i: int, j: int, k: int
):
    dweight = wp.vec3(
        dw[0, i] * w[1, j] * w[2, k],
        w[0, i] * dw[1, j] * w[2, k],
        w[0, i] * w[1, j] * dw[2, k],
    )
    return dweight * model.inv_dx


@wp.func
def update_cov(state: MPMStateStruct, p: int, grad_v: wp.mat33, dt: float):
    cov_n = wp.mat33(0.0)
    cov_n[0, 0] = state.particle_cov[p * 6]
    cov_n[0, 1] = state.particle_cov[p * 6 + 1]
    cov_n[0, 2] = state.particle_cov[p * 6 + 2]
    cov_n[1, 0] = state.particle_cov[p * 6 + 1]
    cov_n[1, 1] = state.particle_cov[p * 6 + 3]
    cov_n[1, 2] = state.particle_cov[p * 6 + 4]
    cov_n[2, 0] = state.particle_cov[p * 6 + 2]
    cov_n[2, 1] = state.particle_cov[p * 6 + 4]
    cov_n[2, 2] = state.particle_cov[p * 6 + 5]

    cov_np1 = cov_n + dt * (grad_v * cov_n + cov_n * wp.transpose(grad_v))

    state.particle_cov[p * 6] = cov_np1[0, 0]
    state.particle_cov[p * 6 + 1] = cov_np1[0, 1]
    state.particle_cov[p * 6 + 2] = cov_np1[0, 2]
    state.particle_cov[p * 6 + 3] = cov_np1[1, 1]
    state.particle_cov[p * 6 + 4] = cov_np1[1, 2]
    state.particle_cov[p * 6 + 5] = cov_np1[2, 2]


@wp.kernel
def p2g_apic_with_stress(state: MPMStateStruct, model: MPMModelStruct, dt: float):
    # input given to p2g:   particle_stress
    #                       particle_x
    #                       particle_v
    #                       particle_C
    p = wp.tid()
    if state.particle_selection[p] == 0:
        stress = state.particle_stress[p]
        grid_pos = state.particle_x[p] * model.inv_dx
        base_pos_x = wp.int(grid_pos[0] - 0.5)
        base_pos_y = wp.int(grid_pos[1] - 0.5)
        base_pos_z = wp.int(grid_pos[2] - 0.5)
        fx = grid_pos - wp.vec3(
            wp.float(base_pos_x), wp.float(base_pos_y), wp.float(base_pos_z)
        )
        wa = wp.vec3(1.5) - fx
        wb = fx - wp.vec3(1.0)
        wc = fx - wp.vec3(0.5)
        # columns are indexed by the node offset, rows by the spatial dimension
        w = wp.matrix_from_cols(
            wp.cw_mul(wa, wa) * 0.5,
            wp.vec3(0.0, 0.0, 0.0) - wp.cw_mul(wb, wb) + wp.vec3(0.75),
            wp.cw_mul(wc, wc) * 0.5,
        )
        dw = wp.matrix_from_cols(
            fx - wp.vec3(1.5), -2.0 * (fx - wp.vec3(1.0)), fx - wp.vec3(0.5)
        )

        for i in range(0, 3):
            for j in range(0, 3):
                for k in range(0, 3):
                    dpos = (
                        wp.vec3(wp.float(i), wp.float(j), wp.float(k)) - fx
                    ) * model.dx
                    ix = base_pos_x + i
                    iy = base_pos_y + j
                    iz = base_pos_z + k
                    weight = w[0, i] * w[1, j] * w[2, k]  # tricubic interpolation
                    dweight = compute_dweight(model, w, dw, i, j, k)
                    C = state.particle_C[p]
                    # if model.rpic = 0, standard apic
                    C = (1.0 - model.rpic_damping) * C + model.rpic_damping / 2.0 * (
                        C - wp.transpose(C)
                    )
                    if model.rpic_damping < -0.001:
                        # standard pic
                        C = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

                    elastic_force = -state.particle_vol[p] * stress * dweight
                    v_in_add = (
                        weight
                        * state.particle_mass[p]
                        * (state.particle_v[p] + C * dpos)
                        + dt * elastic_force
                    )
                    wp.atomic_add(state.grid_v_in, ix, iy, iz, v_in_add)
                    wp.atomic_add(
                        state.grid_m, ix, iy, iz, weight * state.particle_mass[p]
                    )


# add gravity
@wp.kernel
def grid_normalization_and_gravity(
    state: MPMStateStruct, model: MPMModelStruct, dt: float
):
    grid_x, grid_y, grid_z = wp.tid()
    if state.grid_m[grid_x, grid_y, grid_z] > 1e-15:
        v_out = state.grid_v_in[grid_x, grid_y, grid_z] * (
            1.0 / state.grid_m[grid_x, grid_y, grid_z]
        )
        # add gravity
        v_out = v_out + dt * model.gravitational_accelaration
        state.grid_v_out[grid_x, grid_y, grid_z] = v_out


@wp.kernel
def g2p(state: MPMStateStruct, model: MPMModelStruct, dt: float):
    p = wp.tid()
    if state.particle_selection[p] == 0:
        grid_pos = state.particle_x[p] * model.inv_dx
        base_pos_x = wp.int(grid_pos[0] - 0.5)
        base_pos_y = wp.int(grid_pos[1] - 0.5)
        base_pos_z = wp.int(grid_pos[2] - 0.5)
        fx = grid_pos - wp.vec3(
            wp.float(base_pos_x), wp.float(base_pos_y), wp.float(base_pos_z)
        )
        wa = wp.vec3(1.5) - fx
        wb = fx - wp.vec3(1.0)
        wc = fx - wp.vec3(0.5)
        # columns are indexed by the node offset, rows by the spatial dimension
        w = wp.matrix_from_cols(
            wp.cw_mul(wa, wa) * 0.5,
            wp.vec3(0.0, 0.0, 0.0) - wp.cw_mul(wb, wb) + wp.vec3(0.75),
            wp.cw_mul(wc, wc) * 0.5,
        )
        dw = wp.matrix_from_cols(
            fx - wp.vec3(1.5), -2.0 * (fx - wp.vec3(1.0)), fx - wp.vec3(0.5)
        )
        new_v = wp.vec3(0.0, 0.0, 0.0)
        dv = wp.vec3(0.0, 0.0, 0.0)  # FLIP: the grid velocity change over the step
        new_C = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        new_F = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        for i in range(0, 3):
            for j in range(0, 3):
                for k in range(0, 3):
                    ix = base_pos_x + i
                    iy = base_pos_y + j
                    iz = base_pos_z + k
                    dpos = wp.vec3(wp.float(i), wp.float(j), wp.float(k)) - fx
                    weight = w[0, i] * w[1, j] * w[2, k]  # tricubic interpolation
                    grid_v = state.grid_v_out[ix, iy, iz]
                    new_v = new_v + grid_v * weight
                    if model.flip > 0.0:
                        m_i = state.grid_m[ix, iy, iz]
                        if m_i > 1e-15:
                            # grid_v_in still holds the momentum gathered by p2g
                            dv = dv + (grid_v - state.grid_v_in[ix, iy, iz] / m_i) * weight
                    new_C = new_C + wp.outer(grid_v, dpos) * (
                        weight * model.inv_dx * 4.0
                    )
                    dweight = compute_dweight(model, w, dw, i, j, k)
                    new_F = new_F + wp.outer(grid_v, dweight)

        # the particle velocity: PIC (the grid's), or blended with FLIP (its own
        # plus the grid's change over the step, which carries far less numerical
        # dissipation; Stomakhin et al. 2013 use 0.95); positions always move
        # with the grid velocity, so FLIP's velocity noise stays out of them
        if model.flip > 0.0:
            state.particle_v[p] = new_v * (1.0 - model.flip) + (state.particle_v[p] + dv) * model.flip
        else:
            state.particle_v[p] = new_v
        state.particle_x[p] = state.particle_x[p] + dt * new_v
        state.particle_C[p] = new_C
        I33 = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        if model.material == 6:
            # fluid: carry only the volume ratio, J <- J (1 + dt div v). The
            # multiplicative update det(I + dt grad v) is 1 + dt^2 w^2 for a
            # rotation, so vortical noise inflates J a little every step, and
            # with no tension nothing ever pulls an expanded fluid back; the
            # trace form is exactly volume-preserving for rotation and shear.
            J_f = wp.determinant(state.particle_F[p]) * (1.0 + dt * wp.trace(new_F))
            s_f = wp.pow(wp.max(J_f, 1.0e-3), 1.0 / 3.0)
            state.particle_F_trial[p] = wp.mat33(s_f, 0.0, 0.0, 0.0, s_f, 0.0, 0.0, 0.0, s_f)
        else:
            F_tmp = (I33 + new_F * dt) * state.particle_F[p]
            state.particle_F_trial[p] = F_tmp

        if model.update_cov_with_F:
            update_cov(state, p, new_F, dt)


# compute (Kirchhoff) stress = stress(returnMap(F_trial))
@wp.kernel
def compute_stress_from_F_trial(
    state: MPMStateStruct, model: MPMModelStruct, dt: float
):
    p = wp.tid()
    if state.particle_selection[p] == 0:
        # apply return mapping
        if model.material == 1:  # metal
            state.particle_F[p] = von_mises_return_mapping(
                state.particle_F_trial[p], model, p
            )
        elif model.material == 2:  # sand
            state.particle_F[p] = sand_return_mapping(
                state.particle_F_trial[p], state, model, p
            )
        elif model.material == 3:  # visplas, with StVk+VM, no thickening
            state.particle_F[p] = viscoplasticity_return_mapping_with_StVK(
                state.particle_F_trial[p], model, p, dt
            )
        elif model.material == 4:  # snow
            if model.snow_granular == 1:
                state.particle_F[p] = snow_granular_return_mapping(
                    state.particle_F_trial[p], state, model, p
                )
            else:
                state.particle_F[p] = snow_return_mapping(
                    state.particle_F_trial[p], state, model, p
                )
        elif model.material == 5:
            state.particle_F[p] = von_mises_return_mapping_with_damage(
                state.particle_F_trial[p], model, p
            )
        elif model.material == 7:  # bread
            state.particle_F[p] = bread_return_mapping(
                state.particle_F_trial[p], model, p, dt
            )
        elif model.material == 8:  # cdmpm phase-field bread
            state.particle_F[p] = cdmpm_return_mapping(
                state.particle_F_trial[p], model, p, dt
            )
        elif model.material == 6:  # fluid: F_trial is already J^(1/3) I (see g2p)
            state.particle_F[p] = state.particle_F_trial[p]
        else:  # elastic
            state.particle_F[p] = state.particle_F_trial[p]

        # also compute stress here
        J = wp.determinant(state.particle_F[p])
        U = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        V = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        sig = wp.vec3(0.0)
        stress = wp.mat33(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        wp.svd3(state.particle_F[p], U, sig, V)
        if model.material == 0 or model.material == 5 or model.material == 7:
            stress = kirchoff_stress_FCR(
                state.particle_F[p], U, V, J, model.mu[p], model.lam[p]
            )
        if model.material == 7:
            stress = stress * (1.0 - model.particle_damage[p])
        if model.material == 8:
            stress = kirchoff_stress_cdmpm(
                state.particle_F[p], U, sig, J, model.mu[p], model.lam[p],
                model.particle_damage[p]
            )
        if model.material == 4:
            if model.snow_granular == 1:
                # the cone lives in Hencky strain: its stress, hardened
                stress = snow_hardening(model, state.particle_Jp[p]) * kirchoff_stress_drucker_prager(
                    state.particle_F[p], U, V, sig, model.mu[p], model.lam[p]
                )
            else:
                stress = kirchoff_stress_snow(
                    state.particle_F[p], U, V, J, model.mu[p], model.lam[p],
                    snow_hardening(model, state.particle_Jp[p])
                )
        if model.material == 1:
            stress = kirchoff_stress_StVK(
                state.particle_F[p], U, V, sig, model.mu[p], model.lam[p]
            )
        if model.material == 2:
            stress = kirchoff_stress_drucker_prager(
                state.particle_F[p], U, V, sig, model.mu[p], model.lam[p]
            )
        if model.material == 3:
            # temporarily use stvk, subject to change
            stress = kirchoff_stress_StVK(
                state.particle_F[p], U, V, sig, model.mu[p], model.lam[p]
            )
        if model.material == 6:  # fluid
            zeta = model.fluid_bulk_alpha * wp.sqrt(model.bulk[p] * state.particle_density[p]) * model.dx
            stress = kirchoff_stress_water(
                J, model.bulk[p], model.fluid_gamma, model.fluid_viscosity, zeta,
                state.particle_C[p], model.fluid_tension
            )

        stress = (stress + wp.transpose(stress)) / 2.0  # enfore symmetry
        state.particle_stress[p] = stress


@wp.kernel
def compute_cov_from_F(state: MPMStateStruct, model: MPMModelStruct):
    p = wp.tid()

    F = state.particle_F_trial[p]

    init_cov = wp.mat33(0.0)
    init_cov[0, 0] = state.particle_init_cov[p * 6]
    init_cov[0, 1] = state.particle_init_cov[p * 6 + 1]
    init_cov[0, 2] = state.particle_init_cov[p * 6 + 2]
    init_cov[1, 0] = state.particle_init_cov[p * 6 + 1]
    init_cov[1, 1] = state.particle_init_cov[p * 6 + 3]
    init_cov[1, 2] = state.particle_init_cov[p * 6 + 4]
    init_cov[2, 0] = state.particle_init_cov[p * 6 + 2]
    init_cov[2, 1] = state.particle_init_cov[p * 6 + 4]
    init_cov[2, 2] = state.particle_init_cov[p * 6 + 5]

    cov = F * init_cov * wp.transpose(F)

    state.particle_cov[p * 6] = cov[0, 0]
    state.particle_cov[p * 6 + 1] = cov[0, 1]
    state.particle_cov[p * 6 + 2] = cov[0, 2]
    state.particle_cov[p * 6 + 3] = cov[1, 1]
    state.particle_cov[p * 6 + 4] = cov[1, 2]
    state.particle_cov[p * 6 + 5] = cov[2, 2]


@wp.kernel
def compute_R_from_F(state: MPMStateStruct, model: MPMModelStruct):
    p = wp.tid()

    F = state.particle_F_trial[p]

    # polar svd decomposition
    U = wp.mat33(0.0)
    V = wp.mat33(0.0)
    sig = wp.vec3(0.0)
    wp.svd3(F, U, sig, V)

    if wp.determinant(U) < 0.0:
        U[0, 2] = -U[0, 2]
        U[1, 2] = -U[1, 2]
        U[2, 2] = -U[2, 2]

    if wp.determinant(V) < 0.0:
        V[0, 2] = -V[0, 2]
        V[1, 2] = -V[1, 2]
        V[2, 2] = -V[2, 2]

    # compute rotation matrix
    R = U * wp.transpose(V)
    state.particle_R[p] = wp.transpose(R)

@wp.kernel
def add_damping_via_grid(state: MPMStateStruct, scale: float):
    grid_x, grid_y, grid_z = wp.tid()
    state.grid_v_out[grid_x, grid_y, grid_z] = (
        state.grid_v_out[grid_x, grid_y, grid_z] * scale
    )


@wp.kernel
def apply_additional_params(
    state: MPMStateStruct,
    model: MPMModelStruct,
    params_modifier: MaterialParamsModifier,
):
    p = wp.tid()
    pos = state.particle_x[p]
    if (
        pos[0] > params_modifier.point[0] - params_modifier.size[0]
        and pos[0] < params_modifier.point[0] + params_modifier.size[0]
        and pos[1] > params_modifier.point[1] - params_modifier.size[1]
        and pos[1] < params_modifier.point[1] + params_modifier.size[1]
        and pos[2] > params_modifier.point[2] - params_modifier.size[2]
        and pos[2] < params_modifier.point[2] + params_modifier.size[2]
    ):
        model.E[p] = params_modifier.E
        model.nu[p] = params_modifier.nu
        state.particle_density[p] = params_modifier.density


@wp.kernel
def selection_add_impulse_on_particles(state: MPMStateStruct, impulse_modifier: Impulse_modifier):
    p = wp.tid()
    offset = state.particle_x[p] - impulse_modifier.point
    if (
        wp.abs(offset[0]) < impulse_modifier.size[0]
        and wp.abs(offset[1]) < impulse_modifier.size[1]
        and wp.abs(offset[2]) < impulse_modifier.size[2]
                ):
        impulse_modifier.mask[p] = 1 
    else:
        impulse_modifier.mask[p] = 0


@wp.kernel
def selection_enforce_particle_velocity_translation(state: MPMStateStruct, velocity_modifier: ParticleVelocityModifier):
    p = wp.tid()
    offset = state.particle_x[p] - velocity_modifier.point
    if (
        wp.abs(offset[0]) < velocity_modifier.size[0]
        and wp.abs(offset[1]) < velocity_modifier.size[1]
        and wp.abs(offset[2]) < velocity_modifier.size[2]
                ):
        velocity_modifier.mask[p] = 1 
    else:
        velocity_modifier.mask[p] = 0

        
@wp.kernel
def selection_enforce_particle_velocity_cylinder(state: MPMStateStruct, velocity_modifier: ParticleVelocityModifier):
    p = wp.tid()
    offset = state.particle_x[p] - velocity_modifier.point

    vertical_distance = wp.abs(wp.dot(offset, velocity_modifier.normal))

    horizontal_distance = wp.length(offset - wp.dot(offset, velocity_modifier.normal) * velocity_modifier.normal)
    if (
        vertical_distance < velocity_modifier.half_height_and_radius[0]
        and horizontal_distance < velocity_modifier.half_height_and_radius[1]
                ):
        velocity_modifier.mask[p] = 1 
    else:
        velocity_modifier.mask[p] = 0

        