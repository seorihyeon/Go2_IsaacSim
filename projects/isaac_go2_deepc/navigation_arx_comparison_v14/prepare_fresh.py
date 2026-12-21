from pathlib import Path
import json,numpy as np
R=Path(__file__).resolve().parent
episodes=[];new=[]
for split,count,offset in [('fresh',12,24101)]:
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

assert len(episodes)==12
prior=json.loads((R.parent/'navigation_mixed_response_v13/data_protocol.json').read_text())
sig=lambda e:np.asarray(e['commands'],'f').tobytes()
assert len(set(map(sig,episodes)))==12 and not set(map(sig,episodes)).intersection(map(sig,prior['episodes']))
(R/'data_protocol.json').write_text(json.dumps(dict(episodes=episodes,collection_episodes=[e['name'] for e in episodes]),indent=1))
