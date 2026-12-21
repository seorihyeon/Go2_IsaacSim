"""Freeze goal-free calibration and import development data without test replays."""
from pathlib import Path
import sys,json,csv,hashlib
R=Path(__file__).resolve().parent;V=R.parent/'navigation_command_model_v10';D=R.parent/'navigation_reverse_response_diagnosis_v12'
sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7');import numpy as np
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
episodes=[]
old=json.loads((V/'data_protocol.json').read_text())
for e in old['episodes']:episodes.append(dict(e,path=str(V/'data'/e['name']/'episode.npz'),origin='v10_goal_free'))
diagnostic=json.loads((D/'protocol.json').read_text())['cases']+json.loads((D/'ablation_protocol.json').read_text())['cases']
for c in diagnostic:
    if c['kind']!='constant' or c['repetition']!=1 or c['world']!='free':continue
    world='components' if 'component' in c else 'free';src=D/'results'/world/c['name']/'trace.csv'
    rr=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(src.open())]
    name='dev_'+world+'_'+c['name'];folder=R/'data'/name;folder.mkdir()
    u=np.array([[r['applied_'+a] for a in ['vx','vy','wz']] for r in rr],np.float32)
    s=np.array([[r[k] for k in ['vx','vy','wz','roll','pitch','height']] for r in rr],np.float32)
    p=np.array([[r[k] for k in ['x','y','yaw']] for r in rr],np.float64)
    np.savez_compressed(folder/'episode.npz',states=s,commands=u,poses=p)
    episodes.append(dict(name=name,split='train',origin='v12_posthoc_goal_free_development_r1_only',commands=u.tolist(),path=str(folder/'episode.npz'),source=str(src),source_sha256=sha(src)))
new=[]
for split,count,offset in [('train',24,21001),('validation',6,22001),('holdout',6,23001)]:
    for i in range(count):
        seed=offset+i;rng=np.random.default_rng(seed);family=i%6;sign=float(rng.choice([-1,1]));x=float(rng.uniform(-.15,-.115));y=sign*float(rng.uniform(.14,.195));w=float(rng.choice([-1,1]))*float(rng.uniform(.4,.67))
        if family==0:segments=[(6,[-.13,0,0]),(6,[float(rng.choice([-.14,-.145])),0,0]),(8,[-.15,0,0])]
        elif family==1:segments=[(12,[x,y,w]),(3,[0,0,0]),(7,[-.15,0,0])]
        elif family==2:segments=[(7,[x,y,0]),(8,[x,y,w]),(7,[x,y,0])]
        elif family==3:segments=[(7,[0,0,w]),(8,[-.15,0,w]),(7,[-.15,y,w])]
        elif family==4:segments=[(5,[.2,0,0]),(3,[0,0,0]),(8,[-.15,0,0]),(6,[x,y,w])]
        else:segments=[(float(rng.uniform(2,5)),[float(rng.uniform(-.15,.3)),float(rng.uniform(-.2,.2)),float(rng.uniform(-.7,.7))]) for _ in range(6)]
        warm=float(rng.uniform(2.3,4.7));desired=[[0.,0.,0.]]*round(warm*10)
        for seconds,u in segments:desired.extend([u]*round(10*(seconds+rng.uniform(-.4,.4))))
        desired.extend([[0.,0.,0.]]*25);commands=[];previous=np.zeros(3)
        for target in desired:
            target=np.array(target,float);target[:2]*=min(1.,.3/max(1e-20,np.linalg.norm(target[:2])))
            value=previous+np.clip(target-previous,[-.06,-.04,-.15],[.06,.04,.15])
            if np.linalg.norm(value[:2])>.3:
                lo,hi=0.,1.
                for _ in range(40):
                    a=(lo+hi)/2
                    if np.linalg.norm(previous[:2]+a*(value[:2]-previous[:2]))<=.3:lo=a
                    else:hi=a
                value[:2]=previous[:2]+lo*(value[:2]-previous[:2])
            commands.append(value.tolist());previous=value
        e=dict(name=f'mixed_{split}_{seed}',split=split,seed=seed,family=family,warmup_s=warm,commands=commands,origin='new_goal_free_mixed',path=str(R/'data'/f'mixed_{split}_{seed}'/'episode.npz'))
        episodes.append(e);new.append(e)
assert len(new)==36 and len(episodes)==91
protocol=dict(date='2026-12-12',physics_dt=.005,observation_dt=.1,history=6,episodes=episodes,
    collection_episodes=[e['name'] for e in new],no_goals_or_controller_test_seeds=True,
    split_unit='Complete episode; no identical command profiles across fresh splits; v12 r2 and all navigation/replay excluded',
    validation_gate=dict(stationary_actual_mean_speed_max=.01,stationary_actual_max_excursion_max=.02,stationary_pred_excursion_p90_max=.05,stationary_pred_mean_speed_p90_max=.02,moving_actual_displacement_min=.06,moving_actual_mean_speed_min=.03,moving_xy3_p90_max=.20,moving_median_degradation_vs_old_max=.02),
    training=dict(seed=4471,architecture='same 57-32tanh-32tanh-6tanh',epochs=321,stationary_window_weight=5.,selection='Validation only;holdout once;no controller evaluation tuning'))
(R/'data_protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8')
print('DATA_FROZEN',len(episodes),'NEW',len(new),'new_sim_seconds',sum(len(e['commands']) for e in new)/10)
