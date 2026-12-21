"""Same-bank ranking ablations and explicit feasible reverse coverage checks.

These are offline cost selections, not new closed-loop controller results.
"""
from pathlib import Path
import sys,json,math
ROOT=Path(__file__).resolve().parent;BASE=ROOT.parent/'navigation_mppi_sync_v8';sys.path.insert(0,str(BASE))
from trace_io import read,seq,candidates,META,np
from verify_v8 import input_mask,free_rollout,footprint_bounds
from analyze_existing import model_rollout,DELTA
from prepare_probes import ramp

def aggregate_rankings(rows):
    aggregate=[]
    for pool in ['all_candidates','same_valid_pool']:
        for variant in ['current','no_gamma','goal_only','terminal_distance_only']:
            selected=[r['ranking'][pool][variant] for r in rows if variant in r['ranking'][pool]]
            aggregate.append(dict(pool=pool,variant=variant,n=len(selected),informative_frames=sum(r['informative_cost'] for r in selected),
                mean_first_vx=float(np.mean([r['first_vx'] for r in selected])) if selected else None,
                mean_first_second_vx=float(np.mean([r['mean_first_second_vx'] for r in selected])) if selected else None,
                coherent_reverse_frames=sum(r['coherent_reverse'] for r in selected),
                changed_from_current=sum(r['ranking'][pool][variant]['candidate']!=r['ranking'][pool]['current']['candidate'] for r in rows if variant in r['ranking'][pool])))
    return aggregate

def refresh_aggregates():
    summaries=[]
    for trial in json.loads((ROOT/'results/existing_summary.json').read_text()):
        path=ROOT/'results'/trial['source']/'cost_ablation.json';saved=json.loads(path.read_text())
        saved['aggregate']=aggregate_rankings(saved['frames']);path.write_text(json.dumps(saved,indent=2),encoding='utf-8')
        expected=trial['frames']-trial['valid_zero']
        assert all(r['n']==expected for r in saved['aggregate'] if r['pool']=='same_valid_pool')
        summaries.append({k:saved[k] for k in ['source','aggregate','command_channel']})
    (ROOT/'results/cost_ablation_summary.json').write_text(json.dumps(summaries,indent=2),encoding='utf-8')

def main():
    summaries=[];hand=[]
    for source in json.loads((ROOT/'results/existing_summary.json').read_text()):
        name=source['source'];rows=[]
        for file in (BASE/'results'/(name+'_optimizer')).glob('*.gz'):
            frame=read(file);a=frame['arrays'];m=dict(zip(META,a['metadata'].ravel()));mask=a['valid_mask'].ravel().astype(bool)
            costs=a['total_cost'].ravel().astype(float);critic=a['critic_total'].ravel().astype(float);bank=candidates(a)
            endpoint=np.stack([a['trajectory_x'][:,-1],a['trajectory_y'][:,-1]],axis=-1).astype(float)
            goal=np.array([m['goal_x'],m['goal_y']]);dist=np.linalg.norm(endpoint-goal,axis=1)
            variants={'current':costs,'no_gamma':critic,'goal_only':a['critic_GoalCritic'].ravel().astype(float),
                      'terminal_distance_only':dist}
            first_min=float(bank[:,1,0].min());first_max=float(bank[:,1,0].max())
            bound=2*float(m['dt'])*float(m['ax_max'])
            assert first_min>=m['speed_vx']-bound-3e-6 and first_max<=m['speed_vx']+bound+3e-6
            out=dict(id=int(a['sync'].ravel()[0]),valid=int(mask.sum()),ranking={},
                measured_vx=float(m['speed_vx']),minimum_first_vx=first_min,maximum_first_vx=first_max,
                two_step_acceleration_span=bound,stronger_than_013_candidates=int((bank[:,1,0]<=-.13).sum()))
            for pool,valid in [('all_candidates',np.ones(len(mask),bool)),('same_valid_pool',mask)]:
                out['ranking'][pool]={}
                ids=np.flatnonzero(valid)
                for variant,values in variants.items():
                    if not len(ids):continue
                    best=int(ids[np.argmin(values[ids])]);u=bank[best,1:11]
                    out['ranking'][pool][variant]=dict(candidate=best,first_vx=float(bank[best,1,0]),mean_first_second_vx=float(u[:,0].mean()),
                        terminal_error_m=float(dist[best]),coherent_reverse=bool(u[:,0].mean()<=-.10 and np.abs(u[:,1]).max()<=.08 and np.abs(u[:,2]).max()<=.30),
                        informative_cost=bool(np.ptp(values[ids])>1e-6))
            rows.append(out)
            if source['seed']==8141 and out['id'] in [30,80]:
                previous=a['sync'].ravel()[4:7].astype(float);u=np.vstack([previous,ramp([-.15,0,0],previous,29)])
                pose=np.array([m['x'],m['y'],m['yaw']]);v=np.array([m['speed_vx'],m['speed_vy'],m['speed_wz']])
                geo=a['map_geometry'].ravel().astype(float);geometry=[geo[0]+geo[1],geo[2]+geo[3],geo[4]+geo[5]]
                feasible=bool(input_mask(u[None],previous,1)[0]);clear=free_rollout(u,pose,v,a['costmap'],geometry,footprint_bounds(),1)
                rollout=model_rollout(pose,v,u[1:]);progress=float(np.linalg.norm(pose[:2]-goal)-np.linalg.norm(rollout[-1,:2]-goal))
                existing_progress=max(float(np.linalg.norm(pose[:2]-goal)-np.linalg.norm(model_rollout(pose,v,bank[i,1:])[-1,:2]-goal)) for i in np.flatnonzero(mask)) if mask.any() else None
                hand.append(dict(source=name,id=out['id'],input_feasible=feasible,costmap_guard_clear=bool(clear),
                    executed_suffix_predicted_progress_m=progress,maximum_recorded_valid_predicted_progress_m=existing_progress,
                    sequence=u.tolist(),scope='Feasibility/coverage witness only; not a claim that an unlogged full critic score is minimum'))
        aggregate=aggregate_rankings(rows)
        near_rest=[r for r in rows if abs(r['measured_vx'])<.005]
        channel=dict(near_rest_frames=len(near_rest),near_rest_no_stronger_than_013=sum(r['stronger_than_013_candidates']==0 for r in near_rest),
            minimum_first_command_all_frames=min(r['minimum_first_vx'] for r in rows),
            median_minimum_first_command_near_rest=float(np.median([r['minimum_first_vx'] for r in near_rest])) if near_rest else None)
        result=dict(source=name,aggregate=aggregate,command_channel=channel,frames=rows)
        (ROOT/'results'/name/'cost_ablation.json').write_text(json.dumps(result,indent=2),encoding='utf-8');summaries.append(dict(source=name,aggregate=aggregate,command_channel=channel))
        print('RANKED',name,flush=True)
    (ROOT/'results/cost_ablation_summary.json').write_text(json.dumps(summaries,indent=2),encoding='utf-8')
    (ROOT/'results/feasible_reverse_witnesses.json').write_text(json.dumps(hand,indent=2),encoding='utf-8')
if __name__=='__main__':main()
