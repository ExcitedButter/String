"""Real-loaf appearance mapping for saved bread surfaces; source particles unchanged."""
import numpy as np
from scipy.spatial import cKDTree
class BreadDisplay:
 def __init__(self,z,x0):
  self.rest=z['rest'].copy();self.c=self.rest.mean(0);self.center=x0.mean(0);u,_,vt=np.linalg.svd((self.rest-self.c).T@(x0-self.center));self.R=vt.T@u.T
  xx=(self.rest-self.c)@self.R.T;self.xy0=xx[:,:2];self.tree=cKDTree(self.rest);rad=np.linalg.norm(self.xy0,axis=1);unit=self.xy0/np.maximum(rad[:,None],1e-9)
  # Superellipse in the physical table axes, matching the small rectangular brioche.
  oldr=np.sqrt(np.sum(((self.rest-self.c)[:,:2]/np.array([.0864,.0386]))**2,axis=1))
  newrad=1/np.maximum((unit[:,0]/.078)**8+(unit[:,1]/.050)**8,1e-9)**.125
  target=unit*(newrad*oldr)[:,None];delta=target-self.xy0
  delta*=np.minimum(1,.04/np.maximum(np.linalg.norm(delta,axis=1),1e-9))[:,None]
  self.delta=np.c_[delta,np.zeros(len(delta))];self.split=self.rest[:,0]>np.median(self.rest[:,0]);self.x0=x0
 def map(self,v,owner,x):
  # Each cut half carries its own cosmetic shape through the saved deformation.
  out=v.copy();correction=np.zeros_like(v)
  for side in [False,True]:
   mask=self.split==side;rr=self.rest[mask];pp=x[mask];u,_,vt=np.linalg.svd((rr-rr.mean(0)).T@(pp-pp.mean(0)));rot=vt.T@u.T
   use=self.split[owner]==side;correction[use]=self.delta[owner[use]]@self.R@rot.T
  return out+correction
