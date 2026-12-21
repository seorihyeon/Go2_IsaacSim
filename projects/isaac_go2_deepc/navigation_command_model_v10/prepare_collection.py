"""Goal-free, episode-separated excitation schedule before fitting response model."""
from pathlib import Path
import json,sys
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,r'D:\IsaacSim\dependencies\analysis_v7')
import numpy as np
prior_protocol=json.loads((ROOT/'data_protocol.json').read_text()) if (ROOT/'data_protocol.json').exists() else None
episodes=[]
for split,count,offset in [('train',24,10001),('validation',8,11001),('holdout',6,12001)]:
    for index in range(count):
        seed=offset+index;rng=np.random.default_rng(seed);family=index%6
        warm=float(rng.choice([2.1,3.0,3.7,5.,6.2]))
        if family==0:segments=[(9+rng.integers(3),[-.15,0,0]),(4,[0,0,0]),(5,[.2,0,0]),(8,[-.13,0,0])]
        elif family==1:segments=[(5,[.2,0,0]),(3,[0,0,0]),(10,[-.15,0,0]),(4,[0,0,0])]
        elif family==2:segments=[(4,[0,0,float(rng.choice([-.5,.5]))]),(2,[0,0,0]),(10,[-.15,0,0]),(4,[.15,0,0])]
        elif family==3:segments=[(5,[0,float(rng.choice([-.15,.15])),0]),(8,[-.15,0,0]),(5,[.1,-.1,.2]),(4,[0,0,0])]
        elif family==4:segments=[(4,[-.06,0,0]),(4,[-.10,0,0]),(4,[-.13,0,0]),(8,[-.15,0,0]),(4,[0,0,0])]
        else:segments=[(int(rng.integers(2,5)),[float(rng.uniform(-.15,.3)),float(rng.uniform(-.2,.2)),float(rng.uniform(-.7,.7))]) for _ in range(8)]
        # Vary command duration to avoid duplicate physical trajectories across splits.
        targets=[];labels=[]
        for seconds,u in segments:
            n=int(round(10*(seconds+rng.uniform(-.4,.4))))
            targets.extend([list(u)]*n);labels.extend(['excitation']*n)
        desired=[[0.,0.,0.]]*round(warm*10)+targets+[[0.,0.,0.]]*30
        commands=[];previous=np.zeros(3)
        for u in desired:
            target=np.clip(u,[-.15,-.2,-.7],[.3,.2,.7]);target[:2]*=min(1.,.3/max(1e-20,np.linalg.norm(target[:2])))
            value=previous+np.clip(target-previous,[-.06,-.04,-.15],[.06,.04,.15])
            # Convex interpolation to the disk when rectangular rate clipping crosses it.
            if np.linalg.norm(value[:2])>.3:
                lo,hi=0.,1.
                for _ in range(40):
                    a=(lo+hi)/2
                    if np.linalg.norm(previous[:2]+a*(value[:2]-previous[:2]))<=.3:lo=a
                    else:hi=a
                value[:2]=previous[:2]+lo*(value[:2]-previous[:2])
            commands.append(value.tolist());previous=value
        episodes.append(dict(name=f'{split}_{seed}',split=split,seed=seed,family=family,warmup_s=warm,commands=commands))
if prior_protocol is not None:
    assert prior_protocol['episodes']==episodes[:len(prior_protocol['episodes'])]
    (ROOT/'evidence/data_protocol_before_holdout_extension.json').write_text(json.dumps(prior_protocol,indent=2),encoding='utf-8')
(ROOT/'data_protocol.json').write_text(json.dumps(dict(date='2026-12-12',physics_dt=.005,observation_dt=.1,history=6,
    state_definition=['interval_mean_vx_end_body','interval_mean_vy_end_body','interval_mean_yaw_rate','terminal_roll','terminal_pitch','terminal_height'],
    split_unit='complete physical episode; no history or rollout crosses episode',no_goals_or_controller_test_seeds=True,
    holdout_extension='Families4(low-speed staircase) and5(PRBS) added; prior36 episodes unchanged; training and validation unchanged; same frozen model-training procedure rerun',episodes=episodes),indent=2),encoding='utf-8')
print('GOAL_FREE_EPISODES_PREDECLARED',len(episodes),sum(len(e['commands']) for e in episodes)/10)
