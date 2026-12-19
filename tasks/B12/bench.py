"""Stage-local geometry for the B12 virtual elastomer fixture. Millimetres.
The dark perforated web has two preformed channels. No geometry cuts, timed
shapes, endpoint constraints, or unlatching triggers occur during a take.
"""
from dataclasses import dataclass
from pathlib import Path
from itertools import permutations, combinations
import os
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.interpolate import RegularGridInterpolator
from filament_contact import World
X = Path(os.environ["X"])
P = Path(os.environ["P12"])
FZ = np.array([0., 0., 1.])
FY = np.array([0., 1., 0.])
FX = np.array([1., 0., 0.])
R = 5.65
Z = R+.49
SPAN = 3.55
A0 = -1.40
L0 = -3.14
R0 = -.34
N = 106
NR = 210
DL = .378
RAD = .158
WIRE = .207
G_METAL = .35
G_FIBRE = .264
W = np.array([[.68,.25,.455,.069,.68,326.,1150.,.19],
              [.68,.25,.455,.069,.68,326.,1150.,.19],
              [.72,.26,.492,.070,.78,215.,890.,.20]])
L_PAD, R_PAD, THIRD = 0,1,2
CELL = [1,1,0]
CONTACT = ("strand", "membrane", "arc")

def unit(v):
    x=np.asarray(v, dtype=float)
    return x/np.maximum(np.linalg.norm(x, axis=-1, keepdims=True),1.e-12)

def basis(x,y):
    x=unit(x);z=unit(np.cross(x,y))
    return np.stack([x,np.cross(z,x),z],-1)

def pose(x,M,g):
    return np.r_[x,M.ravel(),g]

def arc(angle):
    a=np.asarray(angle)
    return R*np.stack([np.sin(a),a*0,-np.cos(a)],-1)

def rotate(a):
    return Rotation.from_rotvec(-a*FY).as_matrix()

def rail(theta,which,gap,off=0):
    a=theta+(L0 if which==0 else R0)
    u=(-FY if which==0 else FY)
    return pose(arc(a)+FZ*Z+u*off,basis(u,arc(a)),gap)

def arc_init(theta=A0):
    angles=np.linspace(-SPAN,0,N)
    r=WIRE*np.minimum(1.,.21+np.maximum(-angles,0)*4.5)
    local=arc(angles)
    com=np.average(local,weights=r*r,axis=0)
    body=np.column_stack((local-com,r))
    m=rotate(theta)
    p0=m@com+FZ*Z
    return body,np.r_[p0,m.ravel()]

def tend_dir():
    return unit([-0.735,.427,.543])

def tend_pose(theta,idx,slack=.05):
    a=theta-SPAN
    eye=arc(a)+Z*FZ
    gate=arc(-.838)+Z*FZ
    direction=tend_dir()
    t=np.clip((a+1.32)/.65,0.,1.)
    t=t*t*(3.-2*t)
    # Feed from outside the entrance. The controller uses only jaw travel
    # to provide reserve length over the nominal geometric path.
    paid=R*(a+.838)
    return pose((1.-t)*eye+t*gate+direction*(idx*DL-t*paid-slack),
                basis(FZ,np.cross(direction,FZ)),G_FIBRE)

def pay_out(eye,idx):
    # Line loaded in both end effectors at the start of the test.
    d=tend_dir()
    out=eye+np.outer(np.arange(NR)*DL,d)
    p=out[idx]
    s=np.arange(1,NR-idx)*DL
    directions=unit((d+FZ)*np.exp(-(s[:,None]/3.2)**2)-FZ+np.array([.0,.04,0]))
    out[idx+1:]=p+DL*np.cumsum(directions,axis=0)
    return out

def initial_rod(eye):
    # Equal-length polyline resting above the drape, with slack to pay out.
    # A single continuous filament. The far end is unsupported.
    from scipy.interpolate import CubicSpline
    ls=[eye,eye+[0,1.,.35],eye+[0,3.,.35], [3.,7.,4.6],
        [-3.,10.,3.9],[-12.,12.,3.25],[-19.,9.8,3.3],
        [-25.,3.,3.],[-25.,-3.,3.],[-19.,-7.,2.5],[-14.,-12.,2.],
        [-16.,-20.,.15],[-22.,-26.,-1.],[-39.,-24.,-4.],[-50,-9.,-4.]]
    u=np.r_[0,np.linalg.norm(np.diff(ls,axis=0),axis=1).cumsum()]
    f=CubicSpline(u,ls);vv=f(np.arange(0,u[-1],.012))
    dist=np.r_[0,np.linalg.norm(np.diff(vv,axis=0),axis=1).cumsum()]
    v=CubicSpline(dist,vv)(np.arange(NR)*DL)
    # Establish a stress-free reference state to roundoff.
    return np.vstack((eye,eye+np.cumsum(DL*unit(np.diff(v,axis=0)),axis=0)))

def surface():
    a=np.load(P/'exterior.npz')
    x=a["x"];y=a["y"];v=a["z"].copy()
    u,w=np.meshgrid(x,y)
    # Tunable soft insert extending down to the support on the original shell.
    shape=np.sqrt((u/9.8)**2+(w/7.8)**2)
    mask=np.clip(1.33-shape,0,1)
    carpet=np.clip((shape-.78)*3,0,1)
    z=v+1.16*carpet
    under=.068+1.06*np.clip(np.abs(w)/3.5,0,1)**1.7-.54*shape**4
    z=np.maximum(z,under)
    return x,y,z

def insert(material=None):
    fit=material or {}
    # Parametric grid. Index [side,row,column,layer]. All visible triangles
    # are facets of the same tetrahedra used in collision detection.
    ys=np.array([-7.9,-6.45,-4.9,-3.45,-2.25,-1.48,-.80,.80,
                  1.53,2.4,3.64,5.1,6.6,7.94])
    uvw=np.zeros((2,len(ys),8,3,3))
    ids=np.arange(uvw.size//3,dtype=int).reshape(uvw.shape[:-1])
    for si,s in enumerate((-1,1)):
        for j,y in enumerate(ys):
            for i in range(8):
                for k,u in enumerate([0.,.5,1.]):
                    taper=np.clip((abs(y)-1.25)/6.8,0,1)**1.82
                    sweep=np.clip((abs(y)-1)/5,0,1)
                    rough=.102*np.sin(1.72*y+.5*si+i*.71)+.063*np.cos(3.4*y-.724*i)
                    zr=1.739+.09*rough
                    face=[2.76,3.50,2.99,2.68,2.38,2.20,1.53,.94][i]
                    low=[1.644,1.66,1.693,zr,zr,1.14,.46,-.29][i]
                    fall=(.95+.36*si+.52*y/8)*taper*(1.-.12*(i>5))
                    z=low*(1-u)+face*u+rough*(.41+.55*u)-fall
                    bore=np.sqrt(max(.1,R*R-(Z-(z+fall))**2))
                    # Both tunnels follow the nominal curved path, with
                    # independent upper and lower apertures.
                    xs=[1.04,1.63,2.232,bore-.744,bore+.770,6.18,7.89,10.20]
                    delta=fit.get("inset",0.)*max(0.,1.-(abs(y)/7.72)**2)**1.05
                    slim=fit.get("slim",0.)
                    xs[3]+=slim*.91
                    xs[4]-=slim
                    if fit.get("slot",0):
                        xs[3]=bore+fit.get('shift',-.218)-fit.get('bore',.548)
                        xs[4]=bore+fit.get('shift',-.218)+fit.get('bore',.548)
                    for ci,mn in enumerate([1.,.95,.82,.0,.0,.0,.0]):
                        xs[ci]-=delta*mn
                    x=xs[i]-.79*taper-.34*taper*(i<3)+.44*rough
                    x+=.076*np.sin(y-.9*i)*s+.053*np.cos(i+y*1.7)
                    if i==0:x-=.095*u
                    if i==1:x+=.075*u
                    if i>=6:x+=.24*np.sin(y*2.67+i+s)*u
                    y1=y+.091*np.sin(.678*i-.724*s+1.3*y)+.21*np.sin(.83*i+s)*sweep
                    if j in (6,7):
                        y1-=(1 if j==7 else -1)*slim*(1. if i in (3,4) else .40)
                    if fit.get("slot",0.):
                        # A slanted slit with two initially opposed, free
                        # surfaces. No changing boundary or animated aperture.
                        if j in (6,7) and i in (3,4):
                            y1=((1 if j==7 else -1)*fit["slot"]+
                               .022*np.sin(i*1.51+s+.71*k)+.018*np.sin(1.2*i-s))
                            # Small, time-independent, tapered deviations in
                            # the rest mesh. The upper and lower lips do not
                            # have the same outline or thickness.
                            if fit.get("ruffle",0):
                                d=fit["ruffle"]
                                phi=(i-3.5)+.81*s+1.24*u
                                y1+=d*(.018*np.sin(1.72*phi)-(.013 if j==6 else -.013)*np.cos(2.37*phi+s))
                                x+=d*(.043*np.cos(1.12*phi-.76*y)+.027*np.sin(2.32*phi+1.28*y))
                                z+=d*(.045*np.cos(2.42*phi-.81*y)+.034*np.sin(phi+1.54*y))*(.48+.52*u)
                        # A common curved centreline, with unequal ridges.
                        spine=.242*np.sin(.86*y+.45)+.108*np.cos(1.74*y-.32)
                        weight=[1.,.72,.43,.0,.0,.0,.0,.0][i]
                        irregular=.138*np.cos(1.13*y+si+.93*i)-.064*np.sin(2.26*y-.71*i)
                        x+=irregular*weight*(.37+.53*u)
                        x-=fit.get('taper',.12)*min(1.,(abs(y)/4.65)**2)*weight
                        if i==0:x=max(x,.226+.061*(1-u))
                        z+=(.11*np.sin(y*1.26-s*.74)+.092*np.cos(y*.59+si))*u*weight
                        x+=s*spine*weight
                    uvw[si,j,i,k]=[s*x,y1,z]
    vertices=uvw.reshape(-1,3)
    tets=[]
    for si,j,i,k in np.ndindex(2,len(ys)-1,7,2):
        if i==3 and j==6:continue
        # Freudenthal subdivision, consistent across shared faces.
        for perm in permutations(range(3)):
            idx=[j,i,k];cell=[ids[si,j,i,k]]
            for a in perm:
                idx[a]+=1
                cell.append(ids[(si,*idx)])
            tets.append(cell)
    tets=np.asarray(tets)
    P0=vertices[tets]
    vol=np.linalg.det(P0[:,1:]-P0[:,:1])/6
    if fit.get("slot",0.):
        # In the two half grids the orientation of each permutation is
        # known. Detect a folded rest cell before orienting the elements.
        valid_sign=np.array([1.,-1.,-1.,1.,1.,-1.])
        orient=vol.reshape(2,-1,6)*valid_sign[None,None,:]*np.array([1.,-1.])[:,None,None]
        if (orient<=0.).any():raise ValueError(("folded reference tetrahedron",np.min(orient),np.sum(orient<=0.)))
    wrong=vol<0
    tets[wrong]=tets[wrong][:,[0,2,1,3]]
    vol=np.abs(vol)
    # A projective regularization of the outer, supported rim.
    skin={}
    ls={}
    mass=np.zeros(len(vertices))
    for cell,v in zip(tets,vol):
        mass[cell]+=v*.25
        for a,b in combinations(cell,2):
            key=tuple(sorted((a,b)))
            ls[key]=ls.get(key,0)+v
        for f in ((0,2,1),(0,1,3),(0,3,2),(1,2,3)):
            face=cell[list(f)]
            key=tuple(sorted(face))
            if key in skin:skin.pop(key)
            else:skin[key]=face
    skin=np.array(list(skin.values()))
    K=np.array([(*key, .28+8.6*vol/np.linalg.norm(vertices[key[0]]-vertices[key[1]])**2) for key,vol in ls.items()])
    ix=np.column_stack(np.unravel_index(np.arange(len(vertices)),ids.shape))
    side,row,col,layer=ix.T
    pins=(row==0)|(row==len(ys)-1)|(col==7)
    # Optionally build the fixture with a compliant perimeter. Parameters
    # are constant throughout the simulation, including the reference pose.
    rim=fit.get("rim",1.)
    core=fit.get("core",1.)
    support=np.maximum(np.clip((col-4.)/1.18,0,1),np.clip((np.abs(row-6.5)-3.45)/1.49,0,1))
    stiffness=core*(1.-support)+rim*support
    K[:,2]*=np.mean(stiffness[K[:,:2].astype('i4')],1)
    bulk=23.5*(1.+(np.mean(stiffness[tets],1)-1)*fit.get("volscale",.68))
    mass=np.clip(mass,.122,4.5)*1.315e-6
    mass[pins]=0.
    radius=np.zeros(len(vertices));radius[np.unique(skin)]=.167
    radius[(col<=2)&(layer>0)]=.225
    # Thickened edge against edge contacts across the web.
    bridge=np.array([(a,b) for a in ids[0,:,0:2,:].flat for b in ids[1,:,0:2,:].flat
                     if abs(vertices[a,1]-vertices[b,1])<2.8 and not pins[a] and not pins[b]],dtype=int)
    foundation=np.empty((0,4))
    if fit.get("base",0)>0:
        # The lower layer is supported on the outer shell. Tributary area
        # weights convert foundation modulus to per-site normal stiffness.
        rr=np.flatnonzero((layer==0)&(~pins))
        cg=mass.reshape(ids.shape).sum(-1).reshape(-1)
        nominal=np.clip(cg[rr//3]/2.e-6,.26,2.1)
        foundation=np.c_[rr,vertices[rr,2]-fit.get('sink',.20),
            nominal*fit['base'],np.full(len(rr),fit.get('friction',.016))]
    return dict(foundation=foundation,points=np.c_[vertices,mass,radius],cells=np.c_[tets,bulk],
                springs=K,triangles=skin,opposed=bridge,grid=ids,uv=ix,vol=vol)

@dataclass
class Bench:
    sub:int=30
    iterations:int=10
    full:bool=True
    cable:bool=True
    props:object=None
    spool:int=0
    material:object=None
    def __post_init__(self):
        if self.props is None:self.props=W.copy()
        self.p=np.stack([rail(A0,0,G_METAL),pose([10,8,12],basis(FY+.84*FZ,FX),2.4),
                         pose([-10,6,10],basis(-FX+FZ,FY),1.8)])
        self.body,self.q0=arc_init()
        self.startrod=initial_rod(arc(A0-SPAN)+Z*FZ)
        if self.spool:
            self.startrod=pay_out(self.startrod[0],self.spool)
            self.p[2]=tend_pose(A0,self.spool,0)
        s=self.s=World()
        s.dt=1/(24*self.sub);s.iterations=self.iterations
        if hasattr(s,"inertial_damping"):
            s.inertial_damping=bool((self.material or {}).get('inertial',False))
        s.string_drag=12;s.rigid_drag=3;s.soft_drag=44
        s.pad_k=174.;s.pad_mu=.24;s.object_mu=.15;s.margin=.098
        if self.cable:
            fit=self.material or {}
            if fit.get("law")=="free":
                import sys
                sys.path.insert(0,os.environ['SX'])
                from string_spec import FreeString
                h=DL*.001
                self.spec=FreeString(h,fit.get("EA",530.*h),fit.get("EI",.082*h**3),8.2e-8/h,RAD*.001,fit.get('sigma0',6.))
                self.spec.start(s,self.startrod,fit.get("mu",.36),fit.get("press",485.))
            else:
                s.points(np.column_stack((self.startrod,np.full(NR,8.2e-8),np.full(NR,RAD))))
                s.cable(NR,DL,530.,.082,fit.get('mu',.36),485.)
            if fit.get('web_shear',0.) or fit.get("cord_shear",0.):
                s.web_shear=float(fit.get("web_shear",0.))
                s.cord_shear=float(fit.get("cord_shear",0.))
        self.nr=nr=NR if self.cable else 0
        self.mesh=mesh=insert(self.material)
        if self.material:
            s.pad_mu=float(self.material.get("drag",.24))
            s.soft_drag=float(self.material.get("damp",44.))
        if self.full:
            s.points(mesh['points'])
            edges=mesh['springs'].copy();edges[:,:2]+=nr
            cells=mesh['cells'].copy();cells[:,:4]+=nr
            fit=self.material or {}
            interface=fit.get("patch",0.)
            pairs=np.empty((0,2))if interface else mesh['opposed']+nr
            s.lattice(edges,cells,mesh['triangles']+nr,pairs)
            if interface:
                side,_,col,_=mesh['uv'].T
                active=np.flatnonzero(col<=2)
                s.patches(np.c_[nr+active,1+side[active]],interface,fit.get("crossK",160.),fit.get("crossMu",.36))
            if len(mesh['foundation']):
                bearing=mesh['foundation'].copy()
                bearing[:,0]+=nr
                s.foundation(bearing)
        self.ns=ns=len(mesh['points']) if self.full else 0
        self.n=nr+ns
        s.solid(self.body,1.96e-5,self.q0)
        if self.cable:s.swage(0,0,2200)
        x,y,z=surface();self.floor=(x,y,z)
        s.bed(z,x[0],y[0],x[1]-x[0],-31.5,.31,254)
        s.start(self.p,self.props)

    def frame(self,p):
        a=self.s.advance(p,self.sub);self.p=p.copy()
        return a[:,:-16].reshape(self.sub,3,3,14),a[:,-16:]
    def eye(self):
        return self.s.positions()[self.n]
    def tip(self):
        return self.s.positions()[-1]
    def arcerr(self,theta):
        test=arc(np.linspace(theta-SPAN,theta,N))+Z*FZ
        return np.linalg.norm(self.s.positions()[self.n:]-test,axis=1).max()
    def view(self):
        pts=self.s.positions()
        return pts[:self.nr],pts[self.nr:self.n],pts[self.n:]

