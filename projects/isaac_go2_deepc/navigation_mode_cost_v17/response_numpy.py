"""Deployed equations, independent NumPy implementation for raw-trace auditing."""
import json,sys,math
from pathlib import Path
sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7')
import numpy as np
R=Path(__file__).resolve().parent
def load(policy=0):return {k:np.array(v,float) for k,v in json.loads((R/('response_model.json' if policy else 'response_model_old.json')).read_text()).items()}

def model(name):
    if name in ('imm','branch'):
        import imm
        return imm.get()
    m=load(1)
    if name!='mlp':
        a=json.loads((R/'coefficients.json').read_text())[name]
        m.update(gate=a['gate'],poly=a['poly'],coef=np.asarray(a['coef']))
    return m
def region(u,gate):
    x,y,w=u.T
    return np.where(x<-.01,np.where(abs(w)>=gate[2],3,np.where(abs(y)>=gate[1],2,np.where(x<=gate[0],1,0))),4)
def features(h,u,m,poly):
    x=np.concatenate([(h[:,:,:6]-m['mean'])/m['scale'],h[:,:,6:]/m['uscale']],2).reshape(len(h),54)
    x=np.concatenate([x,u/m['uscale']],1)
    if poly:
        cmds=np.concatenate([h[:,:,6:],u[:,None]],1)/m['uscale']
        i,j=np.triu_indices(3)
        x=np.column_stack([x,(cmds[:,:,i]*cmds[:,:,j]).reshape(len(x),42)])
    return np.column_stack([x,np.ones(len(x))])
def infer(h,u,m):
    if 'coef' in m:
        z=features(h,u,m,m['poly'])
        if not m['gate']:return z@m['coef'][0]
        out=np.empty((len(h),6))
        g=region(u,m['gate'])
        for i in np.unique(g):out[g==i]=z[g==i]@m['coef'][i]
        return out
    x=np.concatenate([(h[:,:,:6]-m['mean'])/m['scale'],h[:,:,6:]/m['uscale']],2).reshape(len(h),54)
    x=np.concatenate([x,u/m['uscale']],1)
    for i in [0,2,4]:x=np.tanh(x@m[f'layers.{i}.weight'].T+m[f'layers.{i}.bias'])
    return m['center']+m['radius']*x
def rollout(history,commands,pose,method,m=None):
    commands=np.asarray(commands,float);single=commands.ndim==2
    if single:commands=commands[None]
    n=len(commands);h=np.broadcast_to(np.asarray(history,float),(n,6,9)).copy();p=np.broadcast_to(np.asarray(pose,float),(n,3)).copy();states=[];paths=[]
    if method==2 and 'nodes' in m:
        import imm
        paths,v=imm.simulate(h,commands,p,m)
        return (paths[0],v[0]) if single else (paths,v)
    for j in range(commands.shape[1]):
        u=commands[:,j]
        s=infer(h,u,m) if method==2 else np.concatenate([np.clip(u,h[:,-1,:3]-[.06,.04,.15],h[:,-1,:3]+[.06,.04,.15]),h[:,-1,3:6]],1)
        h=np.concatenate([h[:,1:],np.concatenate([s,u],1)[:,None]],1)
        p[:,2]+=.1*s[:,2];c,sn=np.cos(p[:,2]),np.sin(p[:,2]);p[:,0]+=.1*(c*s[:,0]-sn*s[:,1]);p[:,1]+=.1*(sn*s[:,0]+c*s[:,1]);paths.append(p.copy());states.append(s)
    paths=np.stack(paths,1);states=np.stack(states,1)
    return (paths[0],states[0]) if single else (paths,states)
