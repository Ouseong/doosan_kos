"""Synthetic rays against a known 210x297x1 mm rigid plate; NOT calibrated contact physics.
G frame: x jaw closing, y pin columns, z pin rows (12 mm pitch, ascending).
R_GO = Ry(beta) @ Rz(gamma) @ Rx(psi); angles returned as psi,beta,gamma deg.
Plate frame: x thickness, y width, z length; near edge origin z=0, far z=297.
"""
import numpy as np

WIDTH, LENGTH, THICKNESS, EXTENSION = 210.,297.,1.,12.5
PROFILES={
    "a4": dict(width=210.,length=297.,thickness=1.,demo_gap=18.),
    "server_long_edge": dict(width=297.,length=105.,thickness=10.,demo_gap=27.),
}
PINS=np.array([(y,z) for z in [-24,-12,0,12,24] for y in [-24,-12,0,12,24]],float)
ANGLE_NAMES=['in_plane_psi_deg','tilt_beta_deg','tilt_gamma_deg']

def rotation(angles):
    psi,beta,gamma=np.deg2rad(np.asarray(angles)).T
    shape=np.shape(psi);rx=np.zeros(shape+(3,3));ry=rx.copy();rz=rx.copy()
    rx[...,0,0]=1;rx[...,1,1]=rx[...,2,2]=np.cos(psi);rx[...,1,2]=-np.sin(psi);rx[...,2,1]=np.sin(psi)
    ry[...,1,1]=1;ry[...,0,0]=ry[...,2,2]=np.cos(beta);ry[...,0,2]=np.sin(beta);ry[...,2,0]=-np.sin(beta)
    rz[...,2,2]=1;rz[...,0,0]=rz[...,1,1]=np.cos(gamma);rz[...,0,1]=-np.sin(gamma);rz[...,1,0]=np.sin(gamma)
    return ry@rz@rx

def observe(angles,edge_yz,gap,blur=1.,x_offset=0.,profile="a4"):
    """Return L25,R25 in mm. Gap is calibrated reference-jaw separation,
    free-tip gap=gap-2*EXTENSION, not necessarily the motor command or physical CAD gap.
    """
    cfg=PROFILES[profile];width,length,thickness=cfg["width"],cfg["length"],cfg["thickness"]
    angles=np.atleast_2d(angles);n=len(angles);r=rotation(angles);normal=r[:,:,0]
    edge=np.zeros((n,3));edge[:,0]=np.broadcast_to(x_offset,(n,));edge[:,1:]=edge_yz
    rhs=(normal*edge).sum(1)[:,None]-normal[:,1,None]*PINS[:,0]-normal[:,2,None]*PINS[:,1]
    gap=np.broadcast_to(gap,(n,))[:,None]-2*EXTENSION
    sides=[]
    for side in [-1,1]:
        x=(rhs+side*thickness/2)/normal[:,0,None]
        points=np.zeros((n,25,3));points[:,:,0]=x;points[:,:,1:]=PINS
        local=np.einsum('npi,nij->npj',points-edge[:,None,:],r)
        margin=np.minimum.reduce([local[:,:,2],length-local[:,:,2],width/2-local[:,:,1],width/2+local[:,:,1]])
        coverage=np.clip(.5+margin/np.broadcast_to(blur,(n,))[:,None],0,1)
        sides.append(np.clip(coverage*(side*x-gap/2),0,12.5))
    return np.concatenate(sides,axis=1)

def generate(n,seed,stress=False,interior=False,profile="a4"):
    cfg=PROFILES[profile]
    rng=np.random.default_rng(seed)
    angles=np.column_stack([rng.uniform(-75,75,n),rng.uniform(-10,10,n),rng.uniform(-10,10,n)])
    edges=np.column_stack([rng.uniform(-30,30,n),rng.uniform(-8,8,n)])
    if interior:edges[:,0]=0;edges[:,1]=-100
    press=rng.uniform(2.5,5.5,n);gap=2*EXTENSION+cfg["thickness"]-2*press
    d=observe(angles,edges,gap,blur=rng.uniform(.5,3. if stress else 1.8,n),x_offset=rng.uniform(-.4,.4,n),profile=profile)
    d+=rng.normal(0,.3 if stress else .1,d.shape)
    if stress:d=np.where(rng.random(d.shape)<.02,0,d)
    measured_gap=gap+rng.normal(0,.15 if stress else .05,n)
    return np.c_[np.clip(d,0,12.5),measured_gap],angles,edges
