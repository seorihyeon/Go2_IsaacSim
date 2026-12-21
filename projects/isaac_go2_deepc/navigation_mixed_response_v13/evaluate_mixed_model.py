"""Once-only physical heldout evaluation, separate from navigation seeds."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json,sys,hashlib
R=Path(__file__).resolve().parent
from response_numpy import np,load,rollout
p=json.loads((R/'data_protocol.json').read_text());g=p['validation_gate'];models={'old':load(0),'refit':load(1)};records=[]
for e in p['episodes']:
    if e['split'] not in ['validation','holdout']:continue
    a=np.load(e['path']);s,u,poses=a['states'],a['commands'],a['poses'];hh=[];uu=[];truth=[];origins=[];ys=[];ks=[]
    for k in range(24,len(s)-30,5):
        if np.any(abs(s[k-5:k+31,3:5])>.8) or np.any(s[k-5:k+31,5]<.1):continue
        hh.append(np.concatenate([s[k-5:k+1],u[k-5:k+1]],1));uu.append(u[k+1:k+31]);truth.append(poses[k+1:k+31]);origins.append(poses[k]);ys.append(s[k+1:k+31]);ks.append(k)
    h=np.array(hh);cmd=np.array(uu);gt=np.array(truth);origin=np.array(origins);ys=np.array(ys)
    if not len(h):continue
    gt_exc=np.linalg.norm(gt[:,:,:2]-origin[:,None,:2],axis=2);mean_speed=np.linalg.norm(ys[:,:,:2],axis=2).mean(1)
    stationary=(mean_speed<g['stationary_actual_mean_speed_max'])&(gt_exc.max(1)<g['stationary_actual_max_excursion_max']);moving=(gt_exc[:,-1]>=g['moving_actual_displacement_min'])&(mean_speed>g['moving_actual_mean_speed_min'])
    predictions={}
    for name,m in models.items():
        pred,ss=rollout(h,cmd,origin,2,m);error=np.linalg.norm(pred[:,:,:2]-gt[:,:,:2],axis=2)
        predictions[name]=dict(xy3_m=error[:,-1].tolist(),max_error_m=error.max(1).tolist(),pred_excursion_m=np.linalg.norm(pred[:,:,:2]-origin[:,None,:2],axis=2).max(1).tolist(),pred_mean_speed=np.linalg.norm(ss[:,:,:2],axis=2).mean(1).tolist())
    records.append(dict(episode=e['name'],split=e['split'],fresh=e['origin']=='new_goal_free_mixed',windows=len(h),k=ks,stationary=stationary.tolist(),moving=moving.tolist(),predictions=predictions,source_sha256=hashlib.sha256(Path(e['path']).read_bytes()).hexdigest()))
def aggregate(split,fresh,group):
    out={}
    for model in models:
        values={key:[] for key in ['xy3_m','max_error_m','pred_excursion_m','pred_mean_speed']}
        for r in records:
            if r['split']!=split or (fresh and not r['fresh']):continue
            mask=np.asarray(r[group],bool) if group!='all' else np.ones(r['windows'],bool)
            for key in values:values[key].extend(np.asarray(r['predictions'][model][key])[mask].tolist())
        out[model]={key:dict(n=len(v),median=float(np.median(v)) if v else None,p90=float(np.quantile(v,.9)) if v else None) for key,v in values.items()}
    return out
groups={f'{split}_{scope}_{group}':aggregate(split,scope=='fresh',group) for split in ['validation','holdout'] for scope in ['all','fresh'] for group in ['all','stationary','moving']}
stationary=groups['holdout_fresh_stationary'];moving=groups['holdout_fresh_moving']
def le(v,limit):return v is not None and v<=limit
def improves(v,old):return v is not None and old is not None and v<old
checks=dict(stationary_count_positive=stationary['refit']['xy3_m']['n']>0,moving_count_positive=moving['refit']['xy3_m']['n']>0,
    stationary_excursion_p90=le(stationary['refit']['pred_excursion_m']['p90'],g['stationary_pred_excursion_p90_max']),
    stationary_pred_speed_p90=le(stationary['refit']['pred_mean_speed']['p90'],g['stationary_pred_mean_speed_p90_max']),
    stationary_error_improves=improves(stationary['refit']['xy3_m']['p90'],stationary['old']['xy3_m']['p90']),
    moving_error_p90=le(moving['refit']['xy3_m']['p90'],g['moving_xy3_p90_max']),
    moving_median_preserved=le(moving['refit']['xy3_m']['median'],moving['old']['xy3_m']['median']+g['moving_median_degradation_vs_old_max']) if moving['old']['xy3_m']['median'] is not None else False)
out=dict(date='2026-12-12',passed=all(checks.values()),checks=checks,groups=groups,episodes=records,
    refit_sha256=hashlib.sha256((R/'response_model.json').read_bytes()).hexdigest(),old_sha256=hashlib.sha256((R/'response_model_old.json').read_bytes()).hexdigest(),
    note='Heldout once,sliding windows overlap;all physical parameters fixed;no navigation test input used;failure limits closed-loop comparison to exploratory evaluation')
(R/'mixed_model_validation.json').write_text(json.dumps(out,indent=2),encoding='utf-8');print('MIXED_MODEL_GATE',out['passed'],checks,flush=True)
