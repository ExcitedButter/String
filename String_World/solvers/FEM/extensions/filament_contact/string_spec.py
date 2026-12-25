"""Use String World's one-dimensional constitutive parameters in contact solves.

See FEM/src/strings/string_system.cuh (StringInfo) and string_system.cu.
SI material input. The contact extension works in mm, kg, seconds, mN.
This module describes straight, stress-free reference lengths. It does not
apply an endpoint prestress, excite bridge audio or pin either end.
"""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class FreeString:
    h0: float             # unstretched segment length [m]
    EA: float             # axial rigidity [N]
    EI: float             # bending rigidity [N m^2]
    mass_per_length: float # [kg/m]
    radius: float          # [m]
    sigma0: float = 0.     # half the velocity damping rate [1/s]

    def __post_init__(self):
        a=(self.h0,self.EA,self.EI,self.mass_per_length,self.radius)
        if not all(np.isfinite(a)) or min(a)<=0 or not (0<=self.sigma0<np.inf):
            raise ValueError("Expected positive material constants and nonnegative loss")

    @property
    def axial(self):
        return self.EA/self.h0

    @property
    def bend(self):
        return self.EI/(self.h0**3)

    def start(self,world,points_mm,mu,contact_modulus):
        x=np.asarray(points_mm,dtype=float)
        if x.ndim!=2 or x.shape[1]!=3 or len(x)<3:
            raise ValueError("Specify a chain of three or more nodes")
        world.points(np.column_stack((x,np.full(len(x),self.mass_per_length*self.h0),
                                     np.full(len(x),self.radius*1000.))))
        world.string_drag=2.*self.sigma0
        world.cable(len(x),1000.*self.h0,self.axial,self.bend,mu,contact_modulus)

    def internal_force_mN(self,points_mm):
        """Elastic force associated with the two energy terms, free ends."""
        x=np.asarray(points_mm,dtype=float)
        d=np.diff(x,axis=0)
        stretch=np.linalg.norm(d,axis=1)
        if not np.all(stretch>0):raise ValueError("degenerate span")
        f=self.axial*(stretch-1000.*self.h0)[:,None]*(d/stretch[:,None])
        t=-self.bend*np.diff(x,2,axis=0)
        net=np.zeros_like(x)
        net[:-1]+=f;net[1:]-=f
        net[:-2]+=t;net[1:-1]-=2*t;net[2:]+=t
        return net
