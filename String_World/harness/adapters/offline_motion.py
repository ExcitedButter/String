"""Prescribed surface motion. All public arrays use meters and one world clock."""
from pathlib import Path
import numpy as np
from harness.io import atomic_json, file_record


def array(path, shape_tail):
    value = np.load(path, mmap_mode="r", allow_pickle=False)
    if not isinstance(value, np.ndarray) or value.ndim != len(shape_tail)+1 or value.shape[1:] != tuple(shape_tail):
        raise ValueError("Wrong motion array shape: " + str(path))
    if not np.issubdtype(value.dtype, np.floating) or not np.isfinite(value).all():
        raise ValueError("Motion must contain finite floating-point values")
    return value


def validate_transforms(value):
    if value.shape[-2:] != (4,4) or not np.isfinite(value).all():
        raise ValueError("Expected finite rigid transforms [T,4,4]")
    if not np.allclose(value[:,3,:], [0,0,0,1], atol=1e-9, rtol=0):
        raise ValueError("Invalid homogeneous transform")
    rotation = value[:,:3,:3]
    if (not np.allclose(rotation.transpose(0,2,1) @ rotation, np.eye(3), atol=1e-6, rtol=0) or
            not np.allclose(np.linalg.det(rotation), 1, atol=1e-6, rtol=0)):
        raise ValueError("Transforms must be rigid and right-handed; scale separately into SI")


def bake_surface(reference, actor, destination, expected_frames):
    """Bake only the requested prefix; caller declares the solver interpolation.

    Rigid transforms act on the scene's placed reference vertices. Vertex tracks
    are absolute world positions with identical topology/order, suitable for MANO.
    """
    reference = np.asarray(reference, dtype=float)
    kind = actor["representation"]
    tail = (4,4) if kind == "rigid_transforms" else reference.shape if kind == "world_vertices" else None
    if tail is None:
        raise ValueError("Unknown surface motion representation")
    source = array(actor["path"], tail)
    if len(source) < expected_frames:
        raise ValueError("Motion does not cover the complete simulation prefix and endpoint")
    if kind == "rigid_transforms":
        validate_transforms(source)
    output = np.lib.format.open_memmap(destination, mode="w+", dtype=np.float64,
                                       shape=(expected_frames,len(reference),3))
    for start in range(0,expected_frames,64):
        stop = min(start+64,expected_frames)
        batch = source[start:stop]
        output[start:stop] = (np.einsum("tij,vj->tvi",batch[:,:3,:3],reference)+batch[:,:3,3,None].transpose(0,2,1)
                              if kind == "rigid_transforms" else batch)
    output.flush()
    first = np.asarray(output[0]).copy()
    del output
    return first


def export_mujoco_motion(model, qpos, times_s, body_names, directory, *, model_identity,
                         world_frame="world", reference_qpos=None):
    """FK on private MjData; never steps or changes the live robot simulation.

    The scene collision surfaces must be registered to the named bodies in the
    reference pose. This function cannot prove that geometry registration for you.
    """
    import mujoco
    qpos, times = np.asarray(qpos,dtype=float), np.asarray(times_s,dtype=float)
    if (qpos.ndim != 2 or qpos.shape != (len(times),model.nq) or len(times)<2 or
            not np.isfinite(qpos).all() or not np.isfinite(times).all() or
            not model_identity or not world_frame or not body_names):
        raise ValueError("Provide finite qpos, uniform times, body mapping and model identity")
    dt = np.diff(times)
    if dt[0]<=0 or not np.allclose(dt,dt[0],atol=1e-9,rtol=1e-7):
        raise ValueError("Uniform increasing motion timestamps required")
    data = mujoco.MjData(model)
    data.qpos[:] = model.qpos0 if reference_qpos is None else reference_qpos
    mujoco.mj_kinematics(model,data)
    ids, inverse = {}, {}
    def pose(i):
        result=np.eye(4); result[:3,:3]=data.xmat[i].reshape(3,3); result[:3,3]=data.xpos[i]; return result
    for actor,name in body_names.items():
        if not actor or Path(actor).name != actor:
            raise ValueError("Actor names must be plain filenames")
        i=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name)
        if i<0: raise ValueError("Unknown MuJoCo body: "+name)
        ids[actor]=i; inverse[actor]=np.linalg.inv(pose(i))
    destination=Path(directory).resolve()
    destination.mkdir(parents=True,exist_ok=False)
    buffers={name:np.lib.format.open_memmap(destination/(name+'.npy'),mode='w+',dtype=np.float64,
                                            shape=(len(times),4,4)) for name in ids}
    for k,state in enumerate(qpos):
        data.qpos[:]=state; mujoco.mj_kinematics(model,data)
        for name,i in ids.items(): buffers[name][k]=pose(i)@inverse[name]
    actors=[]
    for name,buffer in buffers.items():
        buffer.flush()
        actors.append({"name":name,"representation":"rigid_transforms", "path":str(destination/(name+'.npy')),
                       "source_body":body_names[name],"file":file_record(destination/(name+'.npy'))})
    manifest={"schema_version":1,"length_unit":"m","world_frame":world_frame,
              "time_origin_s":float(times[0]),"sample_dt_s":float(dt[0]),"actors":actors,
              "source":{"kind":"mujoco_forward_kinematics","model_identity":model_identity,
                        "registration":"caller_registers_scene_surfaces_to_reference_body_poses"}}
    atomic_json(destination/'motion.json',manifest)
    return manifest
