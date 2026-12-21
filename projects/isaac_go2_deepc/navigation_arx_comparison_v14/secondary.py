"""Supplementary tests with no controller or fit changes."""
from models import *
from response_numpy import model
from predict_eval import quant,classify
from aggregate import goals,write_csv
import csv
results=R/'results'
def episodes():
    # Resample complete episodes in pairs to account for window overlap.
    raw=list(csv.DictReader((results/'prediction_windows.csv').open()))
    v=json.loads((results/'predictions.json').read_text())
    rng=np.random.default_rng(48191);q=[]
    seeds=[e['seed'] for e in v['episodes']]
    errors=[];hits=[];counts=[];rows=[]
    for name in names:
        subset=[r for r in raw if r['model']==name]
        errors.append([np.array([float(r['e3_m']) for r in subset if int(r['seed'])==s]) for s in seeds])
        stats=[v['models'][name]['by_episode'][str(s)]['stall'] for s in seeds]
        hits.append(np.array([r['tp'] for r in stats]))
        counts.append(np.array([r['tp']+r['fn'] for r in stats]))
        for s,err,st in zip(seeds,errors[-1],stats):
            rows.append(dict(model=name,seed=s,n=len(err),median_m=float(np.median(err)),p90_m=float(np.quantile(err,.9)),**st))
    assert (np.array(counts)==counts[0]).all()
    for ix in rng.integers(0,len(seeds),(3000,len(seeds))):
        total=counts[0][ix].sum()
        if not total:continue
        q.append([np.median(np.concatenate([err[i] for i in ix])) for err in errors]+[hit[ix].sum()/total for hit in hits])
    q=np.asarray(q);out={}
    for i,n in enumerate(names[:3]):
        out[n]={'mlp_minus_other_median_m':np.quantile(q[:,3]-q[:,i],[.025,.5,.975]).tolist(),'mlp_minus_other_recall':np.quantile(q[:,7]-q[:,4+i],[.025,.5,.975]).tolist()}
    write_csv(results/'prediction_episodes.csv',rows)
    (results/'episode_bootstrap.json').write_text(json.dumps(dict(unit='paired whole episode',resamples=len(q),seed=48191,difference=out),indent=2))
    print(out)
def replay():
    # All models see the same actually applied future inputs in every model's run, including its own.
    trials=json.loads((R/'protocol.json').read_text())['trials']
    from analyze import read_rows
    rows=[];out=[]
    for t in trials:
        folder=results/t['name']
        trace=read_rows(folder/'trace.csv');goal_time=json.loads((folder/'result.json').read_text())['goal_time']
        s=np.array([[r[a] for a in ['vx','vy','wz','roll','pitch','height']] for r in trace])
        u=np.array([[r['applied_'+a] for a in ['vx','vy','wz']] for r in trace])
        p=np.array([[r[a] for a in ['x','y','yaw']] for r in trace])
        for i in range(5,len(trace)-10):
            if trace[i]['t']<goal_time-1.e-6 or trace[i]['sync_kind']!='fresh' or trace[i]['sync_status']!=0:continue
            for n in [10,30]:
                if i+n>=len(trace):continue
                rows.append((t['name'],i,n,np.column_stack([s[i-5:i+1],u[i-5:i+1]]),u[i+1:i+n+1],p[i:i+n+1],s[i+1:i+n+1]))
    for n in [10,30]:
        subset=[r for r in rows if r[2]==n]
        h,cmd,p,s=[np.array(v) for v in list(zip(*subset))[3:]]
        active=(np.linalg.norm(cmd[:,:,:2],axis=2)>=.03).mean(1)>=.8
        stall=stationary(s,p)
        for name in names:
            path,y=rollout(h,cmd,p[:,0],2,model(name));err=np.linalg.norm(path[:,-1,:2]-p[:,-1,:2],axis=1)
            guess=stationary(y,np.concatenate([p[:,:1],path],axis=1))
            out.append(dict(model=name,steps=n,runs=len(set(r[0] for r in subset)),**quant(err),**classify(stall[active],guess[active])))
    print(out)
    write_csv(results/'applied_replay.csv',out)
if __name__=='__main__':
    episodes()
    if '--episodes' not in __import__('sys').argv:replay()
