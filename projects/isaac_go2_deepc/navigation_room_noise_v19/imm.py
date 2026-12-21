"""Three interacting ARX(1) filters with diagonal covariance; finite-window reinitialization."""
import json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
def get():
    return {k:np.array(v) for k,v in json.loads((ROOT/'imm.json').read_text()).items()}
def gate_inputs(u,prev):
    d=u-prev
    return np.column_stack((u[:,0],abs(u[:,1:]),prev[:,0],abs(prev[:,1:]),abs(d)))
def transition(m,u,prev):
    x=gate_inputs(u,prev);n=len(x);a=np.broadcast_to(m['root'].astype(int),(n,3)).copy()
    nodes=m['nodes']
    for _ in range(int(m['depth'])):
        z=nodes[a]
        a=np.where(x[np.arange(n)[:,None],z[:,:,0].astype(int)]<=z[:,:,1],z[:,:,2],z[:,:,3]).astype(int)
    return nodes[a,4:7]
def step(state,m,u,obs=None):
    prob,x,P,prev=state
    pair=prob[:,:,None]*transition(m,u,prev)
    pred=pair.sum(1);w=pair/pred[:,None,:]
    x0=np.einsum('nij,nik->njk',w,x)
    P0=np.einsum('nij,nik->njk',w,P+x*x)-x0*x0
    a=m['coef'][:,:,0];z=np.column_stack([u,prev,np.ones(len(u))])
    xp=a*x0+np.einsum('nk,ijk->nij',z,m['coef'][:,:,1:])
    pp=a*a*P0+m['Q']
    if obs is not None:
        err=obs[:,None,:]-xp;v=pp+m['R']
        lp=np.log(pred)-.5*(np.log(v)+err**2/v).sum(2)
        pred=np.exp(lp-lp.max(1,keepdims=True));pred/=pred.sum(1,keepdims=True)
        xp+=pp/v*err;pp*=m['R']/v
    return pred,xp,pp,u
def init(h,m):
    s=(np.broadcast_to(m['prior'],(len(h),3)),np.repeat(h[:,0:1,:3],3,axis=1),np.broadcast_to(m['R'],(len(h),3,3)),h[:,0,6:])
    for j in range(1,6):s=step(s,m,h[:,j,6:],h[:,j,:3])
    return s
def simulate(h,commands,p,m,diagnostics=False):
    s=init(h,m);ps=[s[0]];rows=[]
    for u in commands.transpose(1,0,2):
        s=step(s,m,u);ps.append(s[0])
        vel=np.einsum('ni,nij->nj',s[0],s[1])
        rows.append(vel)
    v=np.stack(rows,1)
    yaw=p[:,2:3]+.1*np.cumsum(v[:,:,2],axis=1);c=np.cos(yaw);sn=np.sin(yaw)
    xy=.1*np.stack((c*v[:,:,0]-sn*v[:,:,1],sn*v[:,:,0]+c*v[:,:,1]),axis=2).cumsum(1)+p[:,None,:2]
    path=np.concatenate((xy,yaw[:,:,None]),2)
    if diagnostics:return path,v,np.stack(ps,1)
    return path,v
