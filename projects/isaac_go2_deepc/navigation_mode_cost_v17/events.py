"""Evaluate the prespecified switches. All forecast calls receive only history, start pose and commands."""
from pathlib import Path
import csv,json,hashlib
import numpy as np
from response_numpy import model, rollout
import imm
R=Path(__file__).resolve().parent
dest=R/'results'
def write_csv(name,rows):
    with (dest/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def label(cmd,velocity,poses):
    assert len(cmd)==len(velocity)==10 and len(poses)==11
    if (np.linalg.norm(cmd[:,:2],axis=1)>=.03).sum()<8:return 'inactive'
    speed=np.linalg.norm(velocity[:,:2],axis=1).mean()
    excursion=np.max(np.linalg.norm(poses[:,:2]-poses[0,:2],axis=1))
    if speed<.01 and excursion<.02:return 'stalled'
    if speed>=.03 and excursion>=.02:return 'moving'
    return 'uncertain'
def event(cmd,velocity,poses,target):
    states=[label(cmd[j:j+10],velocity[j:j+10],poses[j:j+11]) for j in range(21)]
    return ((10+states.index(target))/10 if target in states else None),states[-1]
def calculate(r):
    take=lambda k:[a[k] for a in r if a[k] is not None]
    def stat(k,quantile=.5):
        v=take(k);return float(np.quantile(v,quantile)) if v else None
    tp,fp,fn,tn=[sum(a['classification']==x for a in r) for x in ('TP','FP','FN','TN')]
    rate=lambda a,b:a/b if b else None
    return dict(n=len(r),tp=tp,fp=fp,fn=fn,tn=tn,accuracy=rate(tp+tn,len(r)),recall=rate(tp,tp+fn),
        precision=rate(tp,tp+fp),specificity=rate(tn,tn+fp),balanced=(tp/(tp+fn)+tn/(tn+fp))/2 if tp+fn and tn+fp else None,
        timing_mae_s=float(np.mean(take('timing_abs_s'))) if tp else None,within_05s=rate(sum(v<=.500001 for v in take('timing_abs_s')),tp+fn),
        endpoint_match=rate(sum(a['truth_last']==a['pred_last'] for a in r),len(r)),
        xy3_median_m=stat('xy3_m'),xy3_p90_m=stat('xy3_m',.9))
def evaluate():
    plan=json.loads((R/'data_protocol.json').read_text())
    mods={n:model(n) for n in ['piece','mlp','imm']}
    rows=[];excluded=[];hashes={};probs=[];cache=[]
    assert [e['seed'] for e in plan['episodes']]==json.loads((R/'protocol.json').read_text())['command_seeds']
    for e in plan['episodes']:
        f=R/'data'/e['name']/'episode.npz';hashes[e['name']]=hashlib.sha256(f.read_bytes()).hexdigest()
        with np.load(f) as d:u,y,p=[d[key].astype(float) for key in ['commands','states','poses']]
        assert np.array_equal(u,np.float32(e['commands'])) and np.isfinite(np.c_[u,y,p]).all()
        assert (np.abs(np.diff(u,axis=0))<=[.06,.04,.15]).all() and np.linalg.norm(u[:,:2],axis=1).max()<=.3
        assert u[:,0].min()>=-.150001 and u[:,0].max()<=.300001 and np.abs(u[:,1:]).max(0).tolist()[0]<=.200001 and abs(u[:,2]).max()<=.700001
        for k in e['anchors']:
            initial=label(u[k-9:k+1],y[k-9:k+1],p[k-10:k+1])
            target={'stalled':'moving','moving':'stalled'}.get(initial)
            info=dict(seed=e['seed'],index=k,initial=initial)
            if target is None:excluded.append(info);continue
            kind='entry' if target=='stalled' else 'exit'
            future=u[k+1:k+31];h=np.c_[y[k-5:k+1],u[k-5:k+1]]
            truth,last=event(future,y[k+1:k+31],p[k:k+31],target)
            for n,m in mods.items():
                path,s=rollout(h,future,p[k],2,m)
                if n=='imm':
                    _,_,ps=imm.simulate(h[None],future[None],p[k:k+1],m,True)
                    assert np.all(ps>=0) and np.allclose(ps.sum(-1),1.)
                    probs.extend(dict(**info,step=j,stalled=a[0],transition=a[1],moving=a[2]) for j,a in enumerate(ps[0]))
                poses=np.vstack([p[k],path])
                t,end=event(future,s,poses,target)
                classification=('T' if (t is None)==(truth is None) else 'F')+('P' if t is not None else 'N')
                rows.append(dict(**info,kind=kind,model=n,truth_s=truth,pred_s=t,classification=classification,
                    timing_abs_s=abs(t-truth) if classification=='TP' else None,truth_last=last,pred_last=end,
                    xy3_m=float(np.linalg.norm(path[-1,:2]-p[k+30,:2])),vx=future[-1,0],vy=future[-1,1],wz=future[-1,2]))
                cache.append(poses)
    assert len(rows)//3+len(excluded)==72
    np.savez_compressed(dest/'event_forecasts.npz',paths=cache)
    write_csv('events.csv',rows);write_csv('imm_modes.csv',probs)
    summary={n:{kind:calculate([r for r in rows if r['model']==n and (kind=='all' or r['kind']==kind)]) for kind in ['entry','exit','all']} for n in mods}
    write_csv('events_per_seed.csv',[dict(seed=e['seed'],kind=k,model=n,**calculate([r for r in rows if r['seed']==e['seed'] and r['model']==n and r['kind']==k])) for e in plan['episodes'] for k in ['entry','exit'] for n in mods])
    (dest/'event_summary.json').write_text(json.dumps(dict(excluded=excluded,summary=summary,sha256=hashes),indent=2))
    print('Excluded',len(excluded))
    for n in mods:
        for k,r in summary[n].items():print(n,k,*[r[z] for z in ['n','tp','fp','fn','tn','timing_mae_s','xy3_median_m']])
if __name__=='__main__':evaluate()
