"""Deployed equations, independent NumPy implementation for raw-trace auditing."""
import json,sys,math
from pathlib import Path
sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7')
import numpy as np
R=Path(__file__).resolve().parent
def load(policy=0):return {k:np.array(v,float) for k,v in json.loads((R/('response_model.json' if policy else 'response_model_old.json')).read_text()).items()}
def infer(h,u,m):
    x=np.concatenate([(h[:,:,:6]-m['mean'])/m['scale'],h[:,:,6:]/m['uscale']],2).reshape(len(h),54)
    x=np.concatenate([x,u/m['uscale']],1)
    for i in [0,2,4]:x=np.tanh(x@m[f'layers.{i}.weight'].T+m[f'layers.{i}.bias'])
    return m['center']+m['radius']*x
def rollout(history,commands,pose,method,m=None):
    commands=np.asarray(commands,float);single=commands.ndim==2
    if single:commands=commands[None]
    n=len(commands);h=np.broadcast_to(np.asarray(history,float),(n,6,9)).copy();p=np.broadcast_to(np.asarray(pose,float),(n,3)).copy();states=[];paths=[]
    for j in range(commands.shape[1]):
        u=commands[:,j]
        s=infer(h,u,m) if method==2 else np.concatenate([np.clip(u,h[:,-1,:3]-[.06,.04,.15],h[:,-1,:3]+[.06,.04,.15]),h[:,-1,3:6]],1)
        h=np.concatenate([h[:,1:],np.concatenate([s,u],1)[:,None]],1)
        p[:,2]+=.1*s[:,2];c,sn=np.cos(p[:,2]),np.sin(p[:,2]);p[:,0]+=.1*(c*s[:,0]-sn*s[:,1]);p[:,1]+=.1*(sn*s[:,0]+c*s[:,1]);paths.append(p.copy());states.append(s)
    paths=np.stack(paths,1);states=np.stack(states,1)
    return (paths[0],states[0]) if single else (paths,states)
