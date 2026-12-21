import sys,json
from pathlib import Path
sys.path[:0]=[r'C:\isaacsim-6.2.0\exts\omni.pip.compute\pip_prebundle',r'C:\isaacsim-6.2.0\extsDeprecated\omni.isaac.ml_archive\pip_prebundle']
import torch,numpy as np
R=Path(__file__).resolve().parent;m={k:torch.tensor(v,dtype=torch.float32) for k,v in json.loads((R/'response_model.json').read_text()).items()};hs=[];us=[];keys=[]
for i in range(12001,12007):
    d=np.load(R/f'data/holdout_{i}/episode.npz');s,u=d['states'],d['commands'];valid=np.arange(24,len(s)-30)
    # Four separated windows per family cover start/steady/change/stop regions.
    for k in valid[np.linspace(0,len(valid)-1,4).astype(int)]:
        hs.append(np.concatenate([s[k-5:k+1],u[k-5:k+1]],1));us.append(u[k+1:k+31]);keys.append([i,int(k)])
h=torch.tensor(np.array(hs));commands=torch.tensor(np.array(us));initial=h.clone();pred=[]
with torch.no_grad():
    for j in range(30):
        z=torch.cat([(h[:,:,:6]-m['mean'])/m['scale'],h[:,:,6:]/m['uscale']],2).flatten(1);z=torch.cat([z,commands[:,j]/m['uscale']],1)
        for k in [0,2,4]:z=torch.tanh(torch.nn.functional.linear(z,m[f'layers.{k}.weight'],m[f'layers.{k}.bias']))
        y=m['center']+m['radius']*z;pred.append(y);h=torch.cat([h[:,1:],torch.cat([y,commands[:,j]],1)[:,None]],1)
prediction=torch.stack(pred,1).numpy();np.savez_compressed(R/'evidence/model_golden.npz',history=initial.numpy(),commands=commands.numpy(),prediction=prediction)
(R/'evidence/golden_window_keys.json').write_text(json.dumps(keys),encoding='utf-8');print('STRATIFIED_TORCH_GOLDEN',len(keys))
