"""Read-only diagnosis of v8 costs, command persistence and matched-input prediction."""
from pathlib import Path
import sys,csv,json,math,hashlib
ROOT=Path(__file__).resolve().parent;BASE=ROOT.parent/'navigation_mppi_sync_v8'
sys.path.insert(0,str(BASE))
from trace_io import read,seq,candidates,META,np
AXES=['vx','vy','wz'];DELTA=np.array([.06,.04,.15])

def rows_of(path):
    with path.open(encoding='utf-8',newline='') as f:
        return [{k:v if k in ['state','phase','sync_kind'] else float(v) if v not in ['', 'None'] else None for k,v in r.items()} for r in csv.DictReader(f)]
def model_rollout(pose,velocity,commands,lag=False):
    p=np.array(pose,float);v=np.array(velocity,float);out=[]
    for k,u in enumerate(commands):
        if not lag or k>0:v=np.clip(commands[k-1] if lag else u,v-DELTA,v+DELTA)
        c,s=math.cos(p[2]),math.sin(p[2]);p+=.1*np.array([c*v[0]-s*v[1],s*v[0]+c*v[1],v[2]])
        out.append(p.copy())
    return np.array(out)
def persistence(u,threshold=-.12):
    longest=count=0
    for value in u:
        count=count+1 if value[0]<=threshold else 0;longest=max(longest,count)
    return longest*.1

def main():
    trials=[];selected=[]
    for seed in [8141,8142,8143]:
        for mode in ['original','mean','best']:
            name=f'eval{seed}_{mode}_reverse_goal_baseline';folder=BASE/'results'/name
            rows=rows_of(folder/'trace.csv');cost_rows=[];predictions=[]
            paths=sorted((BASE/'results'/(name+'_optimizer')).glob('*.gz'),key=lambda p:int(p.name.split('_')[1].split('.')[0]))
            lookup={int(round(r['t']*10)):r for r in rows}
            for path in paths:
                f=read(path);a=f['arrays'];m=dict(zip(META,a['metadata'].ravel()));token=int(a['sync'].ravel()[0]);r=lookup[token]
                bank=candidates(a);mask=a['valid_mask'].ravel().astype(bool);cost=a['total_cost'].ravel().astype(float)
                ends=np.stack([a['trajectory_x'][:,-1],a['trajectory_y'][:,-1]],axis=-1).astype(float)
                d0=math.hypot(m['x']-m['goal_x'],m['y']-m['goal_y'])
                progress=d0-np.linalg.norm(ends-[m['goal_x'],m['goal_y']],axis=1)
                chosen=int(a['selection'].ravel()[1]);global_best=int(cost.argmin())
                prefix=bank[:,1:11]
                coherent=(prefix[:,:,0].mean(axis=1)<=-.10)&(np.max(np.abs(prefix[:,:,1]),axis=1)<=.08)&(np.max(np.abs(prefix[:,:,2]),axis=1)<=.30)
                preferred=np.flatnonzero(mask&coherent)
                reverse_best=int(preferred[np.argmin(cost[preferred])]) if len(preferred) else None
                keys=[k for k in a if k.startswith('critic_') and k!='critic_total']
                parts={k[7:]:dict(min=float(a[k].min()),max=float(a[k].max()),global_best=float(a[k].ravel()[global_best]),
                    valid_best=float(a[k].ravel()[chosen]) if chosen>=0 else None,
                    coherent_best=float(a[k].ravel()[reverse_best]) if reverse_best is not None else None) for k in keys}
                # Recover PathFollow's common target from its distance costs;
                # validation against all endpoints prevents treating a fit as truth.
                target=None;follow=a.get('critic_PathFollowCritic')
                if follow is not None and float(follow.max())>0:
                    d=follow.ravel().astype(float)/20.;matrix=2*(ends[1:]-ends[0])
                    b=(np.sum(ends[1:]**2,axis=1)-d[1:]**2)-(np.sum(ends[0]**2)-d[0]**2)
                    q=np.linalg.lstsq(matrix,b,rcond=None)[0]
                    residual=float(np.max(np.abs(np.linalg.norm(ends-q,axis=1)-d)))
                    if residual<3e-4:target=dict(x=float(q[0]),y=float(q[1]),max_distance_residual_m=residual,
                        distance_from_robot=float(np.linalg.norm(q-[m['x'],m['y']])),distance_to_true_goal=float(np.linalg.norm(q-[m['goal_x'],m['goal_y']])))
                item=dict(id=token,t=r['t'],distance=d0,valid=int(mask.sum()),coherent_valid=len(preferred),
                    command=seq(a,'final')[1].tolist(),best=chosen,global_best=global_best,
                    best_predicted_progress=float(progress[chosen]) if chosen>=0 else None,
                    best_first_command=bank[chosen,1].tolist() if chosen>=0 else None,
                    best_mean_future_vx=float(bank[chosen,1:,0].mean()) if chosen>=0 else None,
                    max_valid_progress=float(progress[mask].max()) if mask.any() else None,
                    coherent_best=reverse_best,coherent_cost_regret=float(cost[reverse_best]-cost[chosen]) if reverse_best is not None and chosen>=0 else None,
                    gamma_global_best=float(cost[global_best]-a['critic_total'].ravel()[global_best]),
                    gamma_valid_best=float(cost[chosen]-a['critic_total'].ravel()[chosen]) if chosen>=0 else None,
                    costs=parts,path_follow_target=target)
                cost_rows.append(item)
                if seed==8141 and token in [30,80]:
                    selected.append(dict(source=name,mode=mode,id=token,source_frame=path.relative_to(BASE).as_posix(),**{k:v for k,v in item.items() if k!='id'}))
            for i,r in enumerate(rows):
                if r['state']!='active':continue
                for horizon in [1,10,29]:
                    if i+horizon>=len(rows) or any(z['state']!='active' for z in rows[i:i+horizon+1]):continue
                    commands=np.array([[z['command_'+axis] for axis in AXES] for z in rows[i:i+horizon]])
                    for j,u in enumerate(commands):
                        actual=[rows[i+j+1]['applied_'+axis] for axis in AXES];assert np.max(np.abs(u-actual))<1e-6
                    p=[r['x'],r['y'],r['yaw']];v=np.array([r[axis] for axis in AXES]);v=np.where(np.abs(v)>.001,v,0.)
                    truth=np.array([rows[i+horizon][k] for k in ['x','y','yaw']])
                    for variant,lag in [('executed_suffix',False),('scorer_initial_interval',True)]:
                        end=model_rollout(p,v,commands,lag)[-1]
                        predictions.append(dict(t=r['t'],horizon_s=horizon*.1,variant=variant,position_error_m=float(np.linalg.norm(end[:2]-truth[:2])),
                            predicted_goal_progress_m=float(np.linalg.norm(np.array(p[:2])-[.6,0])-np.linalg.norm(end[:2]-[.6,0])),
                            actual_goal_progress_m=float(np.linalg.norm(np.array(p[:2])-[.6,0])-np.linalg.norm(truth[:2]-[.6,0]))))
            active=[r for r in rows if r['state']=='active'];u=np.array([[r['command_'+a] for a in AXES] for r in active]);stats=[]
            for h in [.1,1.,2.9]:
                for variant in ['executed_suffix','scorer_initial_interval']:
                    pp=[r for r in predictions if abs(r['horizon_s']-h)<1e-8 and r['variant']==variant]
                    errors=[r['position_error_m'] for r in pp]
                    stats.append(dict(horizon_s=h,variant=variant,n=len(pp),median_error_m=float(np.median(errors)),rmse_m=float(np.sqrt(np.mean(np.square(errors)))),
                        p95_error_m=float(np.percentile(errors,95)),mean_predicted_progress_m=float(np.mean([r['predicted_goal_progress_m'] for r in pp])),
                        mean_actual_progress_m=float(np.mean([r['actual_goal_progress_m'] for r in pp]))))
            summary=dict(source=name,mode=mode,seed=seed,frames=len(cost_rows),mean_command_vx=float(u[:,0].mean()),
                reverse_strong_fraction=float(np.mean(u[:,0]<=-.12)),forward_fraction=float(np.mean(u[:,0]>.02)),
                longest_strong_reverse_s=persistence(u),mean_absolute_vy=float(np.abs(u[:,1]).mean()),mean_absolute_wz=float(np.abs(u[:,2]).mean()),
                valid_zero=sum(x['valid']==0 for x in cost_rows),coherent_present=sum(x['coherent_valid']>0 for x in cost_rows),
                valid_best_forward_first=sum(x['best_first_command'] is not None and x['best_first_command'][0]>.02 for x in cost_rows),
                valid_best_forward_but_future_reverse=sum(x['best_first_command'] is not None and x['best_first_command'][0]>.02 and x['best_mean_future_vx']<-.05 for x in cost_rows),
                prediction=stats)
            out=ROOT/'results'/name;out.mkdir(exist_ok=True)
            (out/'cost_analysis.json').write_text(json.dumps(dict(summary=summary,frames=cost_rows),indent=2),encoding='utf-8')
            (out/'matched_prediction.json').write_text(json.dumps(predictions),encoding='utf-8')
            trials.append(summary);print('ANALYZED',name,summary['longest_strong_reverse_s'],flush=True)
    (ROOT/'results/existing_summary.json').write_text(json.dumps(trials,indent=2),encoding='utf-8')
    (ROOT/'results/selected_frames.json').write_text(json.dumps(selected,indent=2),encoding='utf-8')
if __name__=='__main__':main()
