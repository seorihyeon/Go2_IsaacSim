"""Posthoc actual-input rollouts; predictions are scored against stored physical poses."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import json,math
from pathlib import Path
from response_numpy import np,load,rollout
from analyze import read_rows
R=Path(__file__).resolve().parent;protocol=json.loads((R/'protocol.json').read_text());model=load();out=[]
for t in protocol['trials']:
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";rows=read_rows(R/'results'/name/'trace.csv');windows=[]
    for k in range(max(5,round(3/.1)),len(rows)-30,10):
        if any(r['sync_kind']!='fresh' for r in rows[k:k+31]):continue
        h=np.array([[r[x] for x in ['vx','vy','wz','roll','pitch','height','applied_vx','applied_vy','applied_wz']] for r in rows[k-5:k+1]])
        commands=np.array([[r['applied_'+a] for a in ['vx','vy','wz']] for r in rows[k+1:k+31]])
        pose=np.array([rows[k][x] for x in ['x','y','yaw']]);truth=np.array([[r[x] for x in ['x','y','yaw']] for r in rows[k+1:k+31]])
        window=dict(t=rows[k]['t'],commands=commands.tolist(),actual_endpoint=truth[-1].tolist(),actual_interval_mean_body_vx=float(np.mean([r['vx'] for r in rows[k+1:k+31]])))
        for method,label in [(1,'follower'),(2,'identified')]:
            pred,states=rollout(h,commands,pose,method,model);errors=np.linalg.norm(pred[:,:2]-truth[:,:2],axis=1);window[label]=dict(xy1_m=float(errors[9]),xy3_m=float(errors[29]),endpoint=pred[-1].tolist(),mean_body_vx=float(np.mean(states[:,0])))
        windows.append(window)
    out.append(dict(trial=name,mode=t['mode'],mission=t['mission'],seed=t['seed'],windows=windows,
        metrics={label:{'n':len(windows),'xy3_median_m':float(np.median([w[label]['xy3_m'] for w in windows])) if windows else None,
        'xy3_p90_m':float(np.quantile([w[label]['xy3_m'] for w in windows],.9)) if windows else None,
        'xy1_median_m':float(np.median([w[label]['xy1_m'] for w in windows])) if windows else None} for label in ['follower','identified']}))
(R/'results/actual_input_model_accuracy.json').write_text(json.dumps(out,indent=2),encoding='utf-8');print('ACTUAL_INPUT_MODEL_ACCURACY',len(out),sum(len(o['windows']) for o in out))
