"""Read verified parcel-surface caches without importing a second HDF5 runtime."""
from pathlib import Path
import json,hashlib,numpy as np
class SavedWater:
    def __init__(self,root):
        self.root=Path(root);self.info=json.loads((self.root/'scene/scene.json').read_text());self.recipe=hashlib.sha256((self.root/'fluid_surface.py').read_bytes()).hexdigest()
    def frame(self,fi):
        p=self.root/'water-surfaces'/f'frame-{fi:04d}.npz';j=json.loads(p.with_suffix('.json').read_text())
        assert j['frame']==fi and j['recipe_sha256']==self.recipe and j['source_fluid_sha256']==self.info['source_files']['fluid_frames.h5']['sha256']
        assert not j['source_particle_positions_modified']and j['physics_steps']==0
        z=np.load(p);return z['vertices'],z['faces'],j
