"""Secondary component interventions motivated by archived v11 mixed commands."""
from pathlib import Path
import csv,json,hashlib
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11'
source=B/'results/eval8731_prior_reverse_near_baseline/trace.csv'
rows=[r for r in csv.DictReader(source.open(encoding='utf-8')) if 8<float(r['t'])<=12]
plateau=[sum(float(r['applied_'+a]) for r in rows)/len(rows) for a in ['vx','vy','wz']]
x,y,w=plateau
targets={'vx':[x,0.,0.],'vy':[0.,y,0.],'wz':[0.,0.,w],'vx_vy':[x,y,0.],'vx_wz':[x,0.,w],'vy_wz':[0.,y,w],'full':[x,y,w],'full_max_reverse':[-.15,y,w]}
def sequence(target):
    u=[0.,0.,0.];out=[u.copy() for _ in range(30)]
    for goal,n in [(target,120),([0.,0.,0.],20)]:
        for _ in range(n):
            u=[max(v-d,min(v+d,g)) for v,g,d in zip(u,goal,[.06,.04,.15])];out.append(u.copy())
    return out
cases=[]
for rep in [1,2]:
    names=list(targets) if rep==1 else list(reversed(targets))
    for name in names:cases.append(dict(name=f'{name}_r{rep}',world='free',kind='constant',target_vx=targets[name][0],target_command=targets[name],component=name,repetition=rep,commands=sequence(targets[name])))
original=(R/'probe.py').read_text()
assert original.count("R/'protocol.json'")==1 and original.count("R/'results'/args.world")==1
derived=original.replace("R/'protocol.json'","R/'ablation_protocol.json'").replace("R/'results'/args.world","R/'results'/'components'")
(R/'probe_ablation.py').write_text(derived,encoding='utf-8')
protocol=dict(date='2026-12-12',secondary=True,source=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
    plateau_source_t='8<t<=12s',plateau_command=plateau,only_script_differences=['Protocol filename','Output folder'],
    probe_sha256=hashlib.sha256((R/'probe_ablation.py').read_bytes()).hexdigest(),
    purpose='Separate reverse, lateral, yaw, and coupled plant response under the actual stalled command; no optimization or tuning',cases=cases)
(R/'ablation_protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8');print('SECONDARY_FROZEN',len(cases),plateau)
