import warp as wp
import torch


@wp.struct
class MPMModelStruct:
    ####### essential #######
    grid_lim: float
    n_particles: int
    n_grid: int
    dx: float
    inv_dx: float
    grid_dim_x: int
    grid_dim_y: int
    grid_dim_z: int
    mu: wp.array(dtype=float)
    lam: wp.array(dtype=float)
    E: wp.array(dtype=float)
    nu: wp.array(dtype=float)
    bulk: wp.array(dtype=float)
    material: int

    ######## for plasticity ####
    yield_stress: wp.array(dtype=float)
    friction_angle: float
    alpha: float
    gravitational_accelaration: wp.vec3
    hardening: float
    xi: float
    plastic_viscosity: float
    softening: float

    ######## for snow (Stomakhin et al. 2013) ####
    theta_c: float  # critical compression: singular values of F_e >= 1 - theta_c
    theta_s: float  # critical stretch:     singular values of F_e <= 1 + theta_s
    hardening_max: float  # cap on exp(xi (1 - Jp)), the compaction stiffening
    hardening_min: float  # floor on it: plastically stretched (torn) snow stays a soft powder, not stress-free dust
    theta_s_loose: float  # critical stretch of uncompacted powder (near-cohesionless)
    sinter_dj: float      # compaction (1 - Jp) over which theta_s ramps from loose to the full value
    sinter_j0: float      # compaction (1 - Jp) below which the powder does not sinter at all
    snow_granular: int    # 1: snow yields as a cohesive sand (Drucker-Prager cone + compaction cap), 0: the stretch box

    # water (material 6): a weakly compressible fluid, Tait equation of state
    fluid_gamma: float      # Tait exponent: 7 for water (Monaghan 1994); 1 is a linear p(J)
    fluid_viscosity: float  # dynamic viscosity mu (Pa s): deviatoric Cauchy stress 2 mu D
    fluid_tension: int      # 1: a stretched fluid (J > 1) carries negative pressure; 0: none
    fluid_bulk_alpha: float # artificial bulk viscosity zeta = alpha sqrt(K rho) dx on div v: damps acoustic ringing

    ######## for bread: tensile continuum damage ####
    fracture_strain: wp.array(dtype=float)  # per-particle max principal log strain
    particle_damage: wp.array(dtype=float)  # D in [0,1]; stress scaled by (1 - D)
    damage_rate: float  # 1/s: dD/dt = damage_rate * strain overshoot

    ######## for cdmpm: CD-MPM style phase-field damage (Wolper et al. 2019) ####
    psi_cr: wp.array(dtype=float)  # per-particle tensile energy threshold (J/m^3)
    particle_H: wp.array(dtype=float)  # history field: max_t (psi+ - psi_cr)
    damage_alpha: float  # energy scale of softening: d_eq = H / (H + alpha)
    damage_eta: float  # viscous relaxation time of damage growth (s)

    ####### for damping
    rpic_damping: float
    flip: float  # grid-to-particle velocity: (1 - flip) PIC + flip FLIP (v_p + grid change); 0 = APIC/PIC as before
    grid_v_damping_scale: float

    ####### for PhysGaussian: covariance
    update_cov_with_F: int


@wp.struct
class MPMStateStruct:
    ###### essential #####
    # particle
    particle_x: wp.array(dtype=wp.vec3)  # current position
    particle_v: wp.array(dtype=wp.vec3)  # particle velocity
    particle_F: wp.array(dtype=wp.mat33)  # particle elastic deformation gradient
    particle_init_cov: wp.array(dtype=float)  # initial covariance matrix
    particle_cov: wp.array(dtype=float)  # current covariance matrix
    particle_F_trial: wp.array(
        dtype=wp.mat33
    )  # apply return mapping on this to obtain elastic def grad
    particle_R: wp.array(dtype=wp.mat33)  # rotation matrix
    particle_stress: wp.array(dtype=wp.mat33)  # Kirchoff stress, elastic stress
    particle_C: wp.array(dtype=wp.mat33)
    particle_vol: wp.array(dtype=float)  # current volume
    particle_mass: wp.array(dtype=float)  # mass
    particle_density: wp.array(dtype=float)  # density
    particle_Jp: wp.array(dtype=float)

    particle_selection: wp.array(dtype=int) # only particle_selection[p] = 0 will be simulated

    # grid
    grid_m: wp.array(dtype=float, ndim=3)
    grid_v_in: wp.array(dtype=wp.vec3, ndim=3)  # grid node momentum/velocity
    grid_v_out: wp.array(
        dtype=wp.vec3, ndim=3
    )  # grid node momentum/velocity, after grid update


# for various boundary conditions
@wp.struct
class Dirichlet_collider:
    point: wp.vec3
    normal: wp.vec3
    direction: wp.vec3

    start_time: float
    end_time: float

    friction: float
    surface_type: int

    velocity: wp.vec3

    threshold: float
    reset: int
    index: int

    x_unit: wp.vec3
    y_unit: wp.vec3
    radius: float
    v_scale: float
    width: float
    height: float
    length: float
    R: float

    size: wp.vec3

    horizontal_axis_1: wp.vec3
    horizontal_axis_2: wp.vec3
    half_height_and_radius: wp.vec2
    


@wp.struct
class Impulse_modifier:
    # this needs to be changed for each different BC!
    point: wp.vec3
    normal: wp.vec3
    start_time: float
    end_time: float
    force: wp.vec3
    forceTimesDt: wp.vec3
    numsteps: int

    point: wp.vec3
    size: wp.vec3
    mask: wp.array(dtype=int)


@wp.struct
class MPMtailoredStruct:
    # this needs to be changed for each different BC!
    point: wp.vec3
    normal: wp.vec3
    start_time: float
    end_time: float
    friction: float
    surface_type: int
    velocity: wp.vec3
    threshold: float
    reset: int

    point_rotate: wp.vec3
    normal_rotate: wp.vec3
    x_unit: wp.vec3
    y_unit: wp.vec3
    radius: float
    v_scale: float
    width: float
    point_plane: wp.vec3
    normal_plane: wp.vec3
    velocity_plane: wp.vec3
    threshold_plane: float

@wp.struct
class MaterialParamsModifier:
    point: wp.vec3
    size: wp.vec3
    E: float
    nu: float
    density: float

@wp.struct
class ParticleVelocityModifier:
    point: wp.vec3
    normal: wp.vec3
    half_height_and_radius: wp.vec2
    rotation_scale: float
    translation_scale: float

    size: wp.vec3

    horizontal_axis_1: wp.vec3
    horizontal_axis_2: wp.vec3
    
    start_time: float

    end_time: float

    velocity: wp.vec3

    mask: wp.array(dtype=int)




@wp.kernel
def set_vec3_to_zero(target_array: wp.array(dtype=wp.vec3)):
    tid = wp.tid()
    target_array[tid] = wp.vec3(0.0, 0.0, 0.0)


@wp.kernel
def set_mat33_to_identity(target_array: wp.array(dtype=wp.mat33)):
    tid = wp.tid()
    target_array[tid] = wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)


@wp.kernel
def add_identity_to_mat33(target_array: wp.array(dtype=wp.mat33)):
    tid = wp.tid()
    target_array[tid] = wp.add(
        target_array[tid], wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    )


@wp.kernel
def subtract_identity_to_mat33(target_array: wp.array(dtype=wp.mat33)):
    tid = wp.tid()
    target_array[tid] = wp.sub(
        target_array[tid], wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    )


@wp.kernel
def add_vec3_to_vec3(
    first_array: wp.array(dtype=wp.vec3), second_array: wp.array(dtype=wp.vec3)
):
    tid = wp.tid()
    first_array[tid] = wp.add(first_array[tid], second_array[tid])


@wp.kernel
def set_value_to_float_array(target_array: wp.array(dtype=float), value: float):
    tid = wp.tid()
    target_array[tid] = value


@wp.kernel
def get_float_array_product(
    arrayA: wp.array(dtype=float),
    arrayB: wp.array(dtype=float),
    arrayC: wp.array(dtype=float),
):
    tid = wp.tid()
    arrayC[tid] = arrayA[tid] * arrayB[tid]


def _as_warp_array(t, dtype, dvc):
    """Alias a contiguous torch tensor as a warp array (no copy)."""
    if not t.is_contiguous():
        raise RuntimeError(
            "Error aliasing Torch tensor to Warp array. Torch tensor must be contiguous."
        )
    if t.dtype not in (torch.float32, torch.int32):
        raise RuntimeError(
            "Error aliasing Torch tensor to Warp array. Torch tensor must be float32 or int32 type"
        )
    if dvc is not None and torch.device(dvc) != t.device:
        t = t.to(dvc)
    # wp.from_torch keeps a reference to the tensor, so the storage stays alive.
    return wp.from_torch(t, dtype=dtype)


def torch2warp_quat(t, copy=False, dtype=wp.float32, dvc="cuda:0"):
    assert t.shape[1] == 4
    return _as_warp_array(t, wp.quat, dvc)


def torch2warp_float(t, copy=False, dtype=wp.float32, dvc="cuda:0"):
    return _as_warp_array(t, wp.float32, dvc)


def torch2warp_vec3(t, copy=False, dtype=wp.float32, dvc="cuda:0"):
    assert t.shape[1] == 3
    return _as_warp_array(t, wp.vec3, dvc)


def torch2warp_mat33(t, copy=False, dtype=wp.float32, dvc="cuda:0"):
    assert t.shape[1] == 3
    return _as_warp_array(t, wp.mat33, dvc)
