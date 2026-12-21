"""Episode-separated, goal-free command -> interval-mean body response identification."""
import os,sys,json,hashlib,time,math
from pathlib import Path
os.environ['CUBLAS_WORKSPACE_CONFIG']=':4096:8'
sys.path[:0]=[r'C:\isaacsim-6.2.0\exts\omni.pip.compute\pip_prebundle',r'C:\isaacsim-6.2.0\extsDeprecated\omni.isaac.ml_archive\pip_prebundle']
import numpy as np
import torch
from torch import nn
ROOT=Path(__file__).resolve().parent;H=6;DT=.1;DEVICE='cuda' if torch.cuda.is_available() else 'cpu'
V=ROOT.parent/'navigation_mixed_response_v13'
protocol=json.loads((V/'data_protocol.json').read_text());G=protocol['validation_gate']
protocol['episodes']=[e for e in protocol['episodes'] if e['split'] in ('train','validation')]
aug,seed=sys.argv[1:3]
protocol['training']['seed']=int(seed)
if aug=='swap':
    extra=[e for e in json.loads((ROOT/'data_protocol.json').read_text())['episodes'] if e['split']=='train']
    assert len(extra)==16
    protocol['episodes'].extend(extra)
tag=aug+'_'+seed
print('TRAINING',tag,DEVICE,flush=True)
torch.manual_seed(protocol['training']['seed']);np.random.seed(protocol['training']['seed']);torch.set_num_threads(4);torch.use_deterministic_algorithms(True)
episodes=[]
for spec in protocol['episodes']:
    f=Path(spec['path'])
    assert f.exists(),f
    d=np.load(f);s=d['states'];u=d['commands'];p=d['poses']
    assert np.isfinite(s).all() and len(s)==len(spec['commands'])
    episodes.append(dict(spec=spec,s=s,u=u,p=p,sha256=hashlib.sha256(f.read_bytes()).hexdigest()))
fixed=json.loads((V/'response_model.json').read_text())
mean,scale,center,radius,uscale=[np.array(fixed[k],dtype='f') for k in ['mean','scale','center','radius','uscale']]
def windows(split,horizon):
    hh=[];uu=[];yy=[];pp=[];keys=[]
    for e in episodes:
        if e['spec']['split']!=split:continue
        s,u,p=e['s'],e['u'],e['p']
        # Entire history starts at t>=2s; k is LAST ALREADY OBSERVED interval.
        for k in range(19+H-1,len(s)-horizon):
            if np.any(np.abs(s[k-H+1:k+horizon+1,3:5])>.8) or np.any(s[k-H+1:k+horizon+1,5]<.1):continue
            hh.append(np.concatenate([s[k-H+1:k+1],u[k-H+1:k+1]],axis=1))
            uu.append(u[k+1:k+horizon+1]);yy.append(s[k+1:k+horizon+1]);pp.append(p[k:k+horizon+1]);keys.append([e['spec']['name'],k])
    return tuple(torch.tensor(np.array(v),device=DEVICE,dtype=torch.float32) for v in [hh,uu,yy,pp]),keys
class Model(nn.Module):
    def __init__(self):
        super().__init__();self.layers=nn.Sequential(nn.Linear(57,32),nn.Tanh(),nn.Linear(32,32),nn.Tanh(),nn.Linear(32,6),nn.Tanh())
        for name,value in [('mean',mean),('scale',scale),('center',center),('radius',radius),('uscale',uscale)]:self.register_buffer(name,torch.tensor(value,dtype=torch.float32))
    def forward(self,h,u):
        z=torch.cat([(h[:,:,:6]-self.mean)/self.scale,h[:,:,6:]/self.uscale],2).flatten(1)
        return self.center+self.radius*self.layers(torch.cat([z,u/self.uscale],1))
    def rollout(self,h,u):
        result=[]
        for j in range(u.shape[1]):
            y=self(h,u[:,j]);result.append(y);h=torch.cat([h[:,1:],torch.cat([y,u[:,j]],1)[:,None]],1)
        return torch.stack(result,1)
def displacement(y):
    yaw=DT*torch.cumsum(y[:,:,2],1);c,s=torch.cos(yaw),torch.sin(yaw)
    xy=DT*torch.stack([y[:,:,0]*c-y[:,:,1]*s,y[:,:,0]*s+y[:,:,1]*c],2).cumsum(1)
    return xy,yaw
def actual_displacement(p):
    d=p[:,1:,:2]-p[:,:1,:2];c,s=torch.cos(p[:,0,2]),torch.sin(p[:,0,2])
    xy=torch.stack([c[:,None]*d[:,:,0]+s[:,None]*d[:,:,1],-s[:,None]*d[:,:,0]+c[:,None]*d[:,:,1]],2)
    dy=p[:,1:,2]-p[:,:-1,2];yaw=torch.atan2(torch.sin(dy),torch.cos(dy)).cumsum(1)
    return xy,yaw
def loss(model,h,u,y,p):
    pred=model.rollout(h,u);xy,yaw=displacement(pred);targetxy,targetyaw=actual_displacement(p)
    state=((pred-y)/model.scale).square().mean((1,2))
    value=state+2*((xy-targetxy)/.15).square().mean((1,2))+.2*((yaw-targetyaw)/.2).square().mean(1)
    stationary=(torch.linalg.vector_norm(y[:,:,:2],dim=2).mean(1)<G['stationary_actual_mean_speed_max'])&(torch.linalg.vector_norm(targetxy,dim=2).max(1).values<G['stationary_actual_max_excursion_max'])
    return (value*(1.+(protocol['training']['stationary_window_weight']-1.)*stationary.float())).mean()
start=time.monotonic();model=Model().to(DEVICE);opt=torch.optim.Adam(model.parameters(),lr=.001)
tr,_=windows('train',30);va,_=windows('validation',30)
assert aug=='swap' and len(tr[0])==17252
alt=json.loads((ROOT/'balanced/data_protocol.json').read_text())['episodes']
_,keys=windows('train',30)
swaps=0
for e in alt:
    a=np.load(e['path']);s,u,p=a['states'],a['commands'],a['poses']
    for k in range(58,88):
        idx=keys.index([e['source'],k]);j=k+33
        replacement=[np.column_stack((s[j-5:j+1],u[j-5:j+1])),u[j+1:j+31],s[j+1:j+31],p[j:j+31]]
        assert np.array_equal(tr[0][idx,:,6:].cpu().numpy(),replacement[0][:,6:]) and np.array_equal(tr[1][idx].cpu().numpy(),replacement[1])
        for tensor,new in zip(tr,replacement):tensor[idx]=torch.tensor(new,device=DEVICE,dtype=torch.float32)
        swaps+=1
assert swaps==240
best=float('inf');history=[];beststate=None
for epoch in range(protocol['training']['epochs']):
    model.train();horizon=1 if epoch<100 else (10 if epoch<160 else 30)
    indices=torch.randperm(len(tr[0]),device=DEVICE)[:4096];tot=[]
    for ii in indices.split(256):
        opt.zero_grad();value=loss(model,tr[0][ii],tr[1][ii,:horizon],tr[2][ii,:horizon],tr[3][ii,:horizon+1]);value.backward();torch.nn.utils.clip_grad_norm_(model.parameters(),2.);opt.step();tot.append(value.item())
    if epoch%10==0:
        model.eval()
        with torch.no_grad():score=loss(model,va[0][::3],va[1][::3],va[2][::3],va[3][::3]).item()
        history.append(dict(epoch=epoch,train=float(np.mean(tot)),validation_recursive30=score,elapsed=time.monotonic()-start))
        print('TRAIN',json.dumps(history[-1]),flush=True)
        if epoch>=160 and score<best:best=score;beststate={k:v.detach().cpu().clone() for k,v in model.state_dict().items()}
assert beststate is not None;model.load_state_dict(beststate);model.eval()
export={k:v.detach().cpu().numpy().tolist() for k,v in model.state_dict().items()}
(ROOT/'results'/(tag+'.json')).write_text(json.dumps(export,separators=(',',':')),encoding='utf-8')
(ROOT/'evidence'/(tag+'_fit.json')).write_text(json.dumps(dict(epochs=history,best=best,train_count=len(tr[0]),validation_count=len(va[0][::3]),device=DEVICE,episodes={e['spec']['name']:e['sha256'] for e in episodes}),indent=2))
print('DONE',tag,best,flush=True)
