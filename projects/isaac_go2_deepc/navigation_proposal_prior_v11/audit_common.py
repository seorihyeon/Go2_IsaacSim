"""Independent equations and raw ACK/physics checks; no controller helper imports."""
from pathlib import Path
import argparse,csv,json,math
from collections import Counter
from trace_io import read,seq,candidates,softmax,constrain,sg,META,np
from analyze import analyze,polygon,clip_rect,area,read_rows
HERE=Path(__file__).resolve().parent
C=json.loads((HERE/'controller_contract.json').read_text())
LOW=np.array([-C['reverse'],-C['lateral'],-C['yaw']]);HIGH=np.array([C['forward'],C['lateral'],C['yaw']])
DELTA=C['dt']*np.array([C['ax'],C['ay'],C['az']]);NORM=C['planar_norm']
profile=json.loads((HERE/'geometry_profiles.json').read_text())

def close(a,b,tol=4e-6):np.testing.assert_allclose(a,b,atol=tol,rtol=2e-5)

def input_mask(bank,previous,offset):
    finite=np.isfinite(bank).all(axis=(1,2))
    cap=((bank>=LOW-1e-6)&(bank<=HIGH+1e-6)).all(axis=(1,2))
    norm=(np.linalg.norm(bank[:,:,:2],axis=2)<=NORM+1e-6).all(axis=1)
    diffs=np.diff(np.concatenate([np.broadcast_to(previous,(len(bank),1,3)),bank[:,offset:]],axis=1),axis=1)
    rate=(np.abs(diffs)<=DELTA+1e-6).all(axis=(1,2))
    return finite&cap&norm&rate

def project(u,previous,offset):
    def amplitude(v):
        v=np.clip(v,LOW,HIGH);v[:2]*=min(1.,NORM/max(1e-20,np.linalg.norm(v[:2])));return v
    out=np.array(u,float).copy();previous=amplitude(np.array(previous,float).copy())
    for j in range(len(out)):
        v=amplitude(out[j])
        if j>=offset:
            v=np.clip(v,np.maximum(LOW,previous-DELTA),np.minimum(HIGH,previous+DELTA))
            if np.linalg.norm(v[:2])>NORM:
                # Independent monotone bisection on the segment from prior input.
                lo,hi=0.,1.
                for _ in range(52):
                    mid=(lo+hi)/2
                    if np.linalg.norm(previous[:2]+mid*(v[:2]-previous[:2]))<=NORM:lo=mid
                    else:hi=mid
                v[:2]=previous[:2]+lo*(v[:2]-previous[:2])
            previous=v.copy()
        out[j]=v
    return out

def footprint_bounds():
    # Read the canonical geometry data, rather than parse generated C++ output.
    p=profile['measured'] if 'measured' in profile else profile['profiles']['measured']
    b=np.array(p['bounds'],float);pad=p['padding_m'];return b+[-pad,pad,-pad,pad]

def free_pose(x,y,yaw,grid,geometry,bounds):
    ox,oy,res=geometry;poly=polygon(x,y,yaw,bounds)
    lo=np.min(poly,axis=0);hi=np.max(poly,axis=0)
    lower=np.floor((lo-[ox,oy])/res).astype(int);upper=np.floor((hi-[ox,oy])/res).astype(int)
    if min(lower)<0 or upper[0]>=grid.shape[1] or upper[1]>=grid.shape[0]:return False
    sub=grid[lower[1]:upper[1]+1,lower[0]:upper[0]+1]
    # Polygon clipping is independent of C++'s rectangle SAT implementation.
    for row,col in np.argwhere(sub>=254):
        xx=ox+(col+lower[0])*res;yy=oy+(row+lower[1])*res
        if clip_rect(poly,[xx,xx+res,yy,yy+res]):return False
    return True

def free_rollout(u,pose,velocity,grid,geometry,bounds,offset=0):
    x,y,yaw=pose;v=np.array(velocity,float)
    if not free_pose(x,y,yaw,grid,geometry,bounds):return False
    commands=list(u[offset:])
    for target in commands:
        if target is not None:v=np.clip(target,v-DELTA,v+DELTA)
        c,s=math.cos(yaw),math.sin(yaw)
        x+=C['dt']*(c*v[0]-s*v[1]);y+=C['dt']*(s*v[0]+c*v[1]);yaw+=C['dt']*v[2]
        if not free_pose(x,y,yaw,grid,geometry,bounds):return False
    return True
