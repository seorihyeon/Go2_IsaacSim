"""Episode-separated, goal-free command -> interval-mean body response identification."""
import os,sys,json,hashlib,time,math
from pathlib import Path
os.environ['CUBLAS_WORKSPACE_CONFIG']=':4096:8'
sys.path[:0]=[r'C:\isaacsim-6.2.0\exts\omni.pip.compute\pip_prebundle',r'C:\isaacsim-6.2.0\extsDeprecated\omni.isaac.ml_archive\pip_prebundle']
import numpy as np
import torch
from torch import nn
ROOT=Path(__file__).resolve().parent;H=6;DT=.1;DEVICE='cuda' if torch.cuda.is_available() else 'cpu'
protocol=json.loads((ROOT/'data_protocol.json').read_text());G=protocol['validation_gate']
torch.manual_seed(protocol['training']['seed']);np.random.seed(protocol['training']['seed']);torch.set_num_threads(4);torch.use_deterministic_algorithms(True)
episodes=[]
for spec in protocol['episodes']:
    f=Path(spec['path'])
    assert f.exists(),f
    d=np.load(f);s=d['states'];u=d['commands'];p=d['poses']
    assert np.isfinite(s).all() and len(s)==len(spec['commands'])
    episodes.append(dict(spec=spec,s=s,u=u,p=p,sha256=hashlib.sha256(f.read_bytes()).hexdigest()))
train=np.concatenate([e['s'][19:] for e in episodes if e['spec']['split']=='train'])
mean=train.mean(0);scale=np.maximum(train.std(0),[.05,.03,.08,.02,.02,.02]).astype('f')
lo=train.min(0)-.2*np.ptp(train,axis=0);hi=train.max(0)+.2*np.ptp(train,axis=0)
center=(lo+hi)/2;radius=(hi-lo)/2;uscale=np.array([.3,.2,.7],dtype='f')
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
(ROOT/'response_model.json').write_text(json.dumps(export,separators=(',',':')),encoding='utf-8')
torch.save(beststate,ROOT/'response_model.pt')
def baseline(h,u):
    v=h[:,-1,:3];out=[];delta=torch.tensor([.06,.04,.15],device=DEVICE)
    for j in range(u.shape[1]):
        v=v+torch.clamp(u[:,j]-v,-delta,delta);out.append(torch.cat([v,h[:,-1,3:6]],1))
    return torch.stack(out,1)
metrics={}
with torch.no_grad():
    for split in ['train','validation','holdout']:
        data,keys=windows(split,30);h,u,y,p=data
        pred=torch.cat([model.rollout(hh,uu) for hh,uu in zip(h.split(256),u.split(256))]);base=baseline(h,u)
        metrics[split]={}
        for name,guess in [('identified',pred),('command_follower',base)]:
            xy,ya=displacement(guess);tx,ty=actual_displacement(p)
            per={}
            for n in [1,10,29,30]:
                err=torch.linalg.vector_norm(xy[:,n-1]-tx[:,n-1],dim=1).cpu().numpy();ae=(ya[:,n-1]-ty[:,n-1]).abs().cpu().numpy()
                per[str(n)]=dict(xy_median_m=float(np.median(err)),xy_p90_m=float(np.quantile(err,.9)),xy_rmse_m=float(np.sqrt(np.mean(err**2))),yaw_median_rad=float(np.median(ae)),windows=len(err))
            byepisode={}
            e30=torch.linalg.vector_norm(xy[:,-1]-tx[:,-1],dim=1).cpu().numpy()
            for name2 in sorted(set(k[0] for k in keys)):
                vals=e30[[i for i,k in enumerate(keys) if k[0]==name2]];byepisode[name2]=dict(median=float(np.median(vals)),p90=float(np.quantile(vals,.9)),windows=len(vals))
            metrics[split][name]=dict(horizons=per,episodes=byepisode)
        if split=='holdout':
            np.savez_compressed(ROOT/'evidence/model_golden.npz',history=h[:64].cpu().numpy(),commands=u[:64].cpu().numpy(),prediction=pred[:64].cpu().numpy())
            (ROOT/'evidence/model_holdout_windows.json').write_text(json.dumps(keys),encoding='utf-8')
report=dict(device=DEVICE,torch=torch.__version__,architecture='57-32tanh-32tanh-6tanh bounded direct state',history=H,dt=DT,training=history,selected_validation_loss=best,
    data=[dict(name=e['spec']['name'],split=e['spec']['split'],sha256=e['sha256']) for e in episodes],metrics=metrics,
    semantics='state[k],command[k] same ended interval; input command[k+1] -> state[k+1]; end-heading interval-mean velocity; all history t>=2s; recursive no teacher forcing',
    primary_gate_file='mixed_model_validation.json',legacy_aggregate_diagnostic_gate=dict(holdout_xy3s_median_max=.10,holdout_xy3s_p90_max=.20,passed=metrics['holdout']['identified']['horizons']['30']['xy_median_m']<=.10 and metrics['holdout']['identified']['horizons']['30']['xy_p90_m']<=.20))
(ROOT/'model_validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print('MODEL_RESULT',json.dumps(report['metrics']['holdout']),flush=True)
