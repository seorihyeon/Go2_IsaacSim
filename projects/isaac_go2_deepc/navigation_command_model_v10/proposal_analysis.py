"""Measure proposal support and weights, including duplicated primitive mass."""
import json
from pathlib import Path
from trace_io import np,read,candidates,META,softmax,constrain,sg
from audit_common import project
R=Path(__file__).resolve().parent;p=json.loads((R/'protocol.json').read_text());records=[]
for t in p['trials']:
    if t['mode']=='original':continue
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=R/'results'/(name+'_optimizer');frames=[]
    for path in sorted(folder.glob('*.gz'),key=lambda x:int(x.name.split('_')[1].split('.')[0])):
        f=read(path);a=f['arrays'];w=a['weights'].ravel().astype(float);cost=a['total_cost'].ravel().astype(float);m=dict(zip(META,a['metadata'].ravel()));bank=candidates(a)
        # Pure reverse primitive is x=-.15,y=0,w=0, target index20, repeated10x.
        reverse=np.arange(20,450,45);best=int(np.argmin(cost));goal=np.array([m['goal_x'],m['goal_y']]);origin=np.array([m['x'],m['y']]);direction=(goal-origin)/max(1e-20,np.linalg.norm(goal-origin));endpoint=np.column_stack([a['trajectory_x'][:,-1],a['trajectory_y'][:,-1]])
        frames.append(dict(id=int(a['sync'].ravel()[0]),t=float(a['sync'].ravel()[1]),primitive_mass=float(w[:450].sum()),pure_reverse_mass=float(w[reverse].sum()),best_index=best,
            best_cost=float(cost[best]),pure_reverse_cost=float(cost[20]),pure_reverse_cost_rank=int(np.sum(cost<cost[20]))+1,
            best_goal_direction_projection_m=float((endpoint[best]-origin)@direction),pure_reverse_goal_direction_projection_m=float((endpoint[20]-origin)@direction),
            best_goal_distance_reduction_m=float(np.linalg.norm(goal-origin)-np.linalg.norm(goal-endpoint[best])),pure_reverse_goal_distance_reduction_m=float(np.linalg.norm(goal-origin)-np.linalg.norm(goal-endpoint[20])),
            returned_command=a['returned_command'].ravel().astype(float).tolist(),actual_body_velocity=[float(m['speed_'+axis]) for axis in ['vx','vy','wz']],ess=float(1/(w@w))))
        frames[-1]['best_critics']={k:float(v.ravel()[best]) for k,v in a.items() if k.startswith('critic_') and k!='critic_total'}
        frames[-1]['pure_reverse_critics']={k:float(v.ravel()[20]) for k,v in a.items() if k.startswith('critic_') and k!='critic_total'}
        frames[-1]['best_gamma_score']=float(cost[best]-a['critic_total'].ravel()[best]);frames[-1]['pure_reverse_gamma_score']=float(cost[20]-a['critic_total'].ravel()[20])
        critic=a['critic_total'].ravel().astype(float);nogamma=softmax(critic,float(m['temperature']));mean=np.einsum('b,bha->ha',nogamma,bank)
        alternative=project(sg(constrain(mean,m),a['history_before']),a['sync'].ravel()[4:7],1)
        frames[-1]['without_gamma_same_bank_diagnostic']=dict(best_index=int(np.argmin(critic)),pure_reverse_rank=int(np.sum(critic<critic[20]))+1,pre_guard_command_after_same_constraints_sg_projection=alternative[1].tolist(),
            warning='Offline rescore only,BEFORE final model collision guard; not an actually returned command,closed-loop intervention or evidence of successful goal arrival')
    assert frames
    records.append(dict(trial=name,mode=t['mode'],mission=t['mission'],seed=t['seed'],primitive_weight_median=float(np.median([f['primitive_mass'] for f in frames])),
        pure_reverse_weight_median=float(np.median([f['pure_reverse_mass'] for f in frames])),frames=frames))
(R/'results/proposal_analysis.json').write_text(json.dumps(dict(primitive_types=45,primitive_repeats=10,primitive_slots=450,gaussian_slots=1550,max_distinct_commands_before_projection=1595,
    warning='Candidate slot count is2000,not2000 independent/distinct sequences; seeds affect Gaussian slots only; fixed primitive dominance can suppress between-seed variation',trials=records),indent=2),encoding='utf-8')
print('PROPOSAL_SUPPORT_ANALYZED',len(records))
