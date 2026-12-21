"""Generate new open-loop commands. No closed-loop trace enters fitting."""
import json, numpy as np,hashlib
from pathlib import Path
R=Path(__file__).resolve().parent
a=[]
for split,n,start in [('train',16,35101),('test',12,36101)]:
    for i in range(n):
        j=i if split=='train' else i//2
        seed=start+j
        rng=np.random.default_rng(seed)
        c1=[rng.uniform(-.148,-.128),rng.uniform(-.102,-.060),rng.uniform(-.115,-.023)]
        c2=[rng.uniform(-.15,-.139),rng.uniform(-.143,-.065),rng.uniform(-.69,-.60)]
        c3=[rng.uniform(-.150,-.130),rng.uniform(-.2,-.157),rng.uniform(-.065,.065)]
        variant=i%2;zero=[0,0,0]
        steps=[[zero]*28]
        def ramp(prev,target,n):
            out=[];v=np.asarray(prev,float)
            for _ in range(n):
                v=v+np.clip(np.array(target)-v,[-.05999,-.03999,-.14999],[.05999,.03999,.14999]);out.append(v.tolist())
            return out
        stages=[]
        for band,target in [('low_yaw',c1),('high_yaw',c2),('lateral',c3)]:
            before=zero if not variant else ([-.15,0,0] if band!='lateral' else [-.135,-.09,-.08])
            steps.append(ramp(steps[-1][-1],before,17))
            start_step=sum(map(len,steps));steps.append(ramp(before,target,73))
            stages.append(dict(band=band,target=target,first=start_step,last=start_step+72))
        steps.append(ramp(steps[-1][-1],zero,8))
        commands=sum(steps,[]);u=np.array(commands)
        assert np.all(abs(np.diff(u,axis=0))<=[.06,.04,.15]) and np.max(np.linalg.norm(u[:,:2],axis=1))<=.30
        name=f'{split}_{seed}_{variant}'
        a.append(dict(name=name,split=split,seed=seed,variant=variant,stages=stages,commands=commands,path=str(R/'data'/name/'episode.npz')))
assert len({tuple(z['target']) for e in a for z in e['stages']})==3*22
proto=dict(episodes=a,collection_episodes=[e['name'] for e in a],design='16 training episodes, 6 test triplets x 2 approach histories. Test pairs share targets. Never tune on trace 9142 or v14 evaluation. unchanged data normalization, coefficients refit with same lambda/gate; MLP 4471, old validation only. Dynamic rollouts 0.1/1/3s. Eval starts every .5s. Stationary speed < .01 AND excursion < .02, active request norm >= .03 on 80% of samples. Telemetry ablation only on matched snapshots. No MPPI re-runs.')
(R/'data_protocol.json').write_text(json.dumps(proto,indent=1))
print(len(a),len(commands))
