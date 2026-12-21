import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json
from response_numpy import np,load,rollout
from analyze import read_rows
R=Path(__file__).resolve().parent;p=json.loads((R/'protocol.json').read_text());models={'old':load(0),'refit':load(1)};out=[]
for t in p['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";rr=read_rows(R/'results'/name/'trace.csv');windows=[]
    for k in range(30,len(rr)-30,10):
        if not all(r['sync_kind']=='fresh' for r in rr[k:k+31]):continue
        h=np.array([[r[x] for x in ['vx','vy','wz','roll','pitch','height','applied_vx','applied_vy','applied_wz']] for r in rr[k-5:k+1]])
        u=np.array([[r['applied_'+a] for a in ['vx','vy','wz']] for r in rr[k+1:k+31]])
        pose=np.array([rr[k][a] for a in ['x','y','yaw']]);truth=np.array([[r[a] for a in ['x','y','yaw']] for r in rr[k+1:k+31]])
        w=dict(t=rr[k]['t'],actual_endpoint=truth[-1].tolist(),actual_displacement3_m=float(np.linalg.norm(truth[-1,:2]-pose[:2])))
        for key,m in models.items():
            path,s=rollout(h,u,pose,2,m);w[key]=dict(xy3_m=float(np.linalg.norm(path[-1,:2]-truth[-1,:2])),max_error_m=float(np.linalg.norm(path[:,:2]-truth[:,:2],axis=1).max()),predicted_endpoint=path[-1].tolist())
        windows.append(w)
    out.append(dict(trial=name,mode=t['mode'],mission=t['mission'],seed=t['seed'],windows=windows))
(R/'results/actual_input_prediction.json').write_text(json.dumps(out,indent=2),encoding='utf-8');print('ACTUAL_INPUT_MODELS_SCORED',len(out),sum(len(r['windows']) for r in out))
