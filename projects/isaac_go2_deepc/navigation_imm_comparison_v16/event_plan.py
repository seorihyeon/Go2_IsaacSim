from pathlib import Path
import json,numpy as np
R=Path(__file__).resolve().parent
episodes=[]
for seed in range(46201,46213):
    rng=np.random.default_rng(seed)
    side=float(rng.choice([-1,1]));yaw=float(rng.choice([-1,1]))
    def drive():return [-rng.uniform(.14,.15),side*rng.uniform(.166,.20),yaw*rng.uniform(-.07,.07)]
    def high():return [-rng.uniform(.136,.15),side*rng.uniform(.075,.14),yaw*rng.uniform(.54,.69)]
    def low():return [-rng.uniform(.128,.147),side*rng.uniform(.064,.105),yaw*rng.uniform(.03,.13)]
    def soft():return [-rng.uniform(.075,.123),0.,0.]
    def reverse():return [-.15,0.,0.]
    profiles=[[drive(),reverse(),high(),low(),drive(),soft(),drive()],
              [reverse(),low(),high(),soft(),drive(),high(),reverse()],
              [drive(),high(),high(),low(),reverse(),drive(),high()]]
    targets=profiles[(seed-46201)%3]
    u=np.zeros(3);cmd=[u.tolist()]*30;anchors=[]
    for target in targets:
        anchors.append(len(cmd)-1)
        for _ in range(44):
            u+=np.clip(target-u,[-.05999,-.03999,-.14999],[.05999,.03999,.14999]);cmd.append(u.tolist())
    assert np.max(np.linalg.norm(np.array(cmd)[:,:2],axis=1))<.3
    name=f'events_{seed}'
    episodes.append(dict(name=name,split='test',seed=seed,anchors=anchors[1:],commands=cmd,path=str(R/'data'/name/'episode.npz')))
plan=dict(episodes=episodes,collection_episodes=[e['name'] for e in episodes],
  rules='At the six scheduled switches per episode use trailing 1s observed state. Active command norm >=.03 for >=8 of 10. Stationary: mean speed <.01 m/s and excursion <.02 m. Moving: mean >=.03 and excursion >=.02. Exclude ambiguous starts. Entry from moving or exit from stalled = first opposite qualifying complete 1s block in next 3s (sliding .1s). Same for forecast from commanded inputs, never future observations. Report confusion, conditional timing and endpoint errors. Also assess endpoint status in the last 1s. No sorting by observed result.')
(R/'data_protocol.json').write_text(json.dumps(plan,indent=1))
print(len(episodes),len(cmd))
