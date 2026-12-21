"""Freeze diagnostic inputs before native runs, preserving v11."""
from pathlib import Path
import json,csv,hashlib
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11'
for name in ['results','work','evidence','figures']:(R/name).mkdir(exist_ok=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
cases=[]
def constant(target):
    u=0.;out=[[0.,0.,0.] for _ in range(30)]
    for goal,n in [(target,120),(0.,20)]:
        for _ in range(n):u=max(u-.06,min(u+.06,goal));out.append([u,0.,0.])
    return out
for rep in [1,2]:
    values=[0.,-.06,-.10,-.13,-.15,.06,.10,.13,.15]
    if rep==2:values=list(reversed(values))
    for u in values:cases.append(dict(name=f'constant_{u:+.2f}_r{rep}',world='free',kind='constant',target_vx=u,repetition=rep,commands=constant(u)))
for seed in [8731,8732,8733]:
    name=f'eval{seed}_prior_reverse_near_baseline';src=B/'results'/name/'trace.csv'
    rows=list(csv.DictReader(src.open(encoding='utf-8')));commands=[[float(row['applied_'+a]) for a in ['vx','vy','wz']] for row in rows]+[[0.,0.,0.] for _ in range(23)]
    for world in ['free','room']:cases.append(dict(name=f'replay_{seed}',world=world,kind='replay',seed=seed,source=str(src),source_sha256=sha(src),commands=commands))
for u in [-.13,-.15]:cases.append(dict(name=f'constant_{u:+.2f}_r1',world='room',kind='constant',target_vx=u,repetition=1,commands=constant(u)))
sources={name:sha(B/name) for name in ['delivery_manifest.json','response_model.json','response_numpy.py','run_navigation.py','robot_envelope.py','layout.py','footprint.py','runtime_geometry.py']}
sources['new_probe.py']=sha(R/'probe.py')
sdk=Path(r'C:\isaacsim-6.2.0\exts\isaacsim.robot.policy.examples\isaacsim\robot\policy\examples')
sdk_files={str(sdk/name):sha(sdk/name) for name in ['runtime.py','controller.py','binding.py','bundled/go2.py']}
protocol=dict(date='2026-12-12',physics_dt=.005,command_dt=.1,warmup_s=2.,constant_hold_s=12.,clean_reset_per_case=True,
    no_controller_changes=True,no_policy_changes=True,no_model_training=True,source_sha256=sources,sdk_source_sha256=sdk_files,
    purpose='Distinguish plant response from inaccurate response prediction; replay applied commands with no optimizer',
    limitations=['Fresh repeated resets,not independent physical plants or hardware','Free-floor interventions alter environment;room replays retain original solid components','No internal learned-policy causal attribution from black-box response alone'],cases=cases)
(R/'protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8');print('FROZEN_CASES',len(cases))
