"""Diagnostic direct three-second stall prediction. No changes to MPPI."""
import sys,json,os,copy
from pathlib import Path
R=Path(__file__).resolve().parent
sys.path[:0]=[r'C:\isaacsim-6.2.0\exts\omni.pip.compute\pip_prebundle',r'C:\isaacsim-6.2.0\extsDeprecated\omni.isaac.ml_archive\pip_prebundle']
import numpy as np,torch
from torch import nn
torch.set_num_threads(2);torch.use_deterministic_algorithms(True)
augment=sys.argv[1];loss=nn.BCEWithLogitsLoss()
def source(groups):
    fields=['h','feet','u','active','stalled']
    a=[np.load(R/'work'/(g+'.npz')) for g in groups]
    return {f:np.concatenate([z[f] for z in a]) for f in fields}
d=source(['train','extra'] if augment=='plus' else ['train'])
v=source(['val'])
def design(d,kind):
    flat=lambda x:x.reshape(len(x),-1)
    y=d['stalled'].astype('f')
    u=d['u'][:,:1] if kind=='57' else d['u']
    xs=[flat(u)]
    if kind!='commands':xs.append(flat(d['h'][:,-(18 if kind=='long' else 6):]))
    if kind=='feet':xs.append(flat(d['feet']))
    x=np.column_stack(xs)
    return x[d['active']],torch.tensor(y[d['active']])
logs=[]
for kind in ['commands','57','body','long','feet']:
    x,y=design(d,kind);z,t=design(v,kind)
    avg=x.mean(0);sd=np.maximum(x.std(0),.003)
    tr=torch.tensor((x-avg)/sd);va=torch.tensor((z-avg)/sd)
    for seed in [503,504,505]:
        torch.manual_seed(seed)
        net=nn.Sequential(nn.Linear(x.shape[1],32),nn.Tanh(),nn.Linear(32,32),nn.Tanh(),nn.Linear(32,1))
        opt=torch.optim.Adam(net.parameters(),lr=.002)
        best=1.e10
        for epoch in range(64):
            for idx in torch.randperm(len(y)).split(512):
                opt.zero_grad();value=loss(net(tr[idx])[:,0],y[idx]);value.backward();opt.step()
            if epoch%4==3:
                with torch.no_grad():metric=loss(net(va)[:,0],t).item()
                if metric<best:best=metric;beststate=copy.deepcopy(net.state_dict());picked=epoch
        label=f'probe_{augment}_{kind}_{seed}'
        np.savez(R/'evidence'/(label+'.npz'),mean=avg,scale=sd,**{k:z.cpu().numpy() for k,z in beststate.items()})
        logs.append(dict(model=label,input=x.shape[1],epoch=picked,loss=best,ntrain=len(y)))
        print(logs[-1],flush=True)
(R/'evidence'/('fit_probe_'+augment+'.json')).write_text(json.dumps(logs,indent=2))
