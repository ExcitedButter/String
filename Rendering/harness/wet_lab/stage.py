"""Blender to Embree scene bridge for changing objects in an existing beauty pass."""
from pathlib import Path
import ctypes as C
import numpy as np

def address(a):
    assert a.flags.c_contiguous
    return C.c_void_p(a.ctypes.data)

def read(seq, field, size, dtype):
    a=np.empty((len(seq),size),dtype=dtype)
    seq.foreach_get(field,a.ravel())
    return a

def surface(material):
    if material is None:
        return [.53,.56,.59,.38,0.,0.,0.]
    node=next((v for v in material.node_tree.nodes if v.type=='BSDF_PRINCIPLED'),None) if material.use_nodes else None
    def value(k,d):
        return node.inputs[k].default_value if node and k in node.inputs else d
    return [*value('Base Color',material.diffuse_color)[:3],value('Roughness',.4),value('Metallic',0.),
            min(.9,value('Transmission Weight',0.)), min(1.,value('Emission Strength',0.)) if sum(value('Emission Color',[0,0,0])[:3])>.05 else 0.]

def extract(o,graph):
    e=o.evaluated_get(graph)
    me=e.to_mesh()
    if not me or not me.polygons:
        e.to_mesh_clear()
        return None
    me.calc_loop_triangles()
    v=read(me.vertices,'co',3,'f4')
    f=read(me.loop_triangles,'vertices',3,'i4')
    loops=read(me.loop_triangles,'loops',3,'i4')
    norm=read(me.corner_normals,'vector',3,'f4')[loops]
    ix=read(me.loop_triangles,'material_index',1,'i4').ravel()
    mats=np.array([surface(m)for m in me.materials] or [surface(None)],dtype='f4')
    ix=np.minimum(ix,len(mats)-1)
    e.to_mesh_clear()
    return v,f,norm,ix,mats

def lens(obj,w,h):
    m=np.array(obj.matrix_world.normalized(),float)
    d=obj.data
    sx=d.sensor_width/float(d.lens)/max(w,h)
    dx=m[:3,0]*sx;dy=-m[:3,1]*sx
    center=-m[:3,2]+(d.shift_x*dx-d.shift_y*dy)*max(w,h)
    return np.array([m[:3,3],center+(.5-w/2)*dx+(.5-h/2)*dy,dx,dy],'f4'),d.clip_start

def look(eye,focus,w,h,scale):
    def normal(x):return x/np.linalg.norm(x)
    eye=np.asarray(eye)
    d=normal(np.asarray(focus)-eye)
    right=normal(np.cross(d,[0,0,1]))
    dx=right*scale/w;dy=np.cross(d,right)*scale/w
    return np.array([eye,d+(.5-w/2)*dx+(.5-h/2)*dy,dx,dy],'f4'),.001

class Layer:
    """One CPU scene per shared library. Matrices map object space into world space."""

    _open = set()

    def __init__(self, library, workers):
        if not isinstance(workers, int) or workers < 1:
            raise ValueError("Specify a positive worker count")
        self.lib = C.CDLL(str(Path(library).resolve()))
        self.handle = self.lib._handle
        if self.handle in self._open:
            raise RuntimeError("Close the current layer before opening another")
        self._open.add(self.handle)
        for name in ("start", "palette", "poses", "compose", "finish"):
            getattr(self.lib, name).restype = None
        self.lib.start(workers)
        self.parts = []
        self.materials = []
        self.coords = []
        self.mask = []
        self.committed = False
        self.closed = False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def add(self, data, mat, mask, name):
        if self.closed or self.committed:
            raise RuntimeError("Geometry has already been finalized")
        points, faces, normals, slots, palette = data
        v = np.ascontiguousarray(points, 'f4')
        n = np.ascontiguousarray(normals, 'f4')
        colors = np.asarray(palette, 'f4')
        f = np.asarray(faces)
        slots = np.asarray(slots)
        pose = np.asarray(mat, 'f4')[:3]
        if (v.ndim != 2 or v.shape[1] != 3 or f.ndim != 2 or f.shape[1] != 3
                or not f.size or n.size != f.size * 3 or pose.shape != (3, 4)
                or colors.ndim != 2 or colors.shape[1] != 7
                or slots.shape != (len(f),)):
            raise ValueError(f"Malformed mesh or pose for {name}")
        if (f.dtype.kind not in 'iu' or slots.dtype.kind not in 'iu'
                or f.min() < 0 or f.max() >= len(v)
                or slots.min() < 0 or slots.max() >= len(colors)):
            raise ValueError(f"Invalid vertex or material index for {name}")
        if not all(np.isfinite(a).all() for a in (v, n, colors, pose)):
            raise ValueError(f"Non-finite geometry for {name}")
        f = np.ascontiguousarray(f, 'i4')
        ids = np.ascontiguousarray(slots, 'i4') + len(self.materials)
        j = self.lib.part(len(v), address(v), len(f), address(f), address(n),
                          address(ids), int(mask))
        if j != len(self.parts):
            raise RuntimeError("The scene and material table are out of sync")
        self.materials.extend(colors)
        self.parts.append(name)
        self.mask.append(int(mask))
        self.coords.append(pose.copy())
        return j

    def commit(self):
        if self.closed or self.committed or not self.parts:
            raise RuntimeError("Commit a populated layer exactly once")
        a = np.ascontiguousarray(self.materials, 'f4')
        self.lib.palette(len(a), address(a))
        self.coords = np.ascontiguousarray(self.coords, 'f4')
        self.mask = np.ascontiguousarray(self.mask, 'u4')
        self.committed = True
        self.update(np.arange(len(self.parts), dtype='i4'))

    def update(self, idx):
        if not self.committed or self.closed:
            raise RuntimeError("Expected an active committed layer")
        idx = np.asarray(idx)
        if idx.ndim != 1 or idx.dtype.kind not in 'iu' or np.any(idx < 0) or np.any(idx >= len(self.parts)):
            raise ValueError("Expected a vector of valid instance indices")
        idx = np.ascontiguousarray(idx, 'i4')
        coords = self.coords[idx]
        if not np.isfinite(coords).all():
            raise ValueError("Non-finite pose")
        masks = self.mask[idx]
        self.lib.poses(len(idx), address(idx), address(coords), address(masks))

    def draw(self, pixels, cam, region=None, full=False, samples=1, plate=None):
        if not self.committed or self.closed:
            raise RuntimeError("Expected an active committed layer")
        h, w, channels = pixels.shape
        if (pixels.dtype != np.uint8 or channels != 3 or not pixels.flags.writeable
                or pixels.strides[1:] != (3, 1) or pixels.strides[0] < 3*w):
            raise ValueError("Expected writable interleaved RGB bytes")
        if plate is not None:
            if plate.shape != pixels.shape or plate.dtype != np.uint8:
                raise ValueError("Clean plate and output must have matching dimensions and dtype")
            plate = np.ascontiguousarray(plate)
        if full not in (0, 1, 2) or samples not in range(1, 9):
            raise ValueError("Unknown mode or sample count")
        a, clip = cam
        a = np.ascontiguousarray(a, 'f4')
        if a.shape != (4, 3) or not np.isfinite(a).all() or not np.isfinite(clip) or clip < 0:
            raise ValueError("Invalid camera")
        x, y, r, b = (0, 0, w, h) if region is None else region
        if x >= r or y >= b:
            return
        if not (0 <= x < r <= w and 0 <= y < b <= h):
            raise ValueError("Render region is outside the output")
        self.lib.compose(w, h, pixels.strides[0], C.c_void_p(pixels.ctypes.data),
                         address(a), C.c_float(clip), int(x), int(y), int(r), int(b),
                         int(full), int(samples), address(plate) if plate is not None else C.c_void_p(0))

    def close(self):
        if not self.closed:
            self.lib.finish()
            self._open.discard(self.handle)
            self.closed = True
