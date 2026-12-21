from pathlib import Path
import json,hashlib,subprocess
from configuration import parameters
from control import MODE_IDS
R=Path(__file__).resolve().parent;D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe';assert not (R/'protocol.json').exists()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert json.loads((R/'mixed_model_validation.json').read_text())['passed']
assert json.loads((R/'evidence/old_native_preservation.json').read_text())['passed']
assert all(t['returncode']==0 for t in json.loads((R/'evidence/model_build_checks.json').read_text())[:2])
arms=['original','prior','refit','structured','best']
for mode in arms:
    a=json.loads((R/'results'/f'pilot8850_{mode}_reverse_near_baseline'/'selection_audit.json').read_text())['summary'];assert a['normal_rate_violation_samples']==0
image=subprocess.run([D,'image','inspect','isaac-go2-mixed:v13','--format','{{.Id}}'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout.strip()
image_hashes=subprocess.run([D,'run','--rm','isaac-go2-mixed:v13','bash','-lc','sha256sum /tmp/go2_sync/instrumented/* /tmp/go2_sync/CMakeLists.txt'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout
live={line.split()[1].replace('/tmp/go2_sync/',''):line.split()[0] for line in image_hashes.splitlines()};expected={p.relative_to(R).as_posix():sha(p) for p in (R/'instrumented').iterdir() if p.is_file()};expected['CMakeLists.txt']=sha(R/'CMakeLists.txt');assert live==expected
(R/'evidence/image_source_parity.json').write_text(json.dumps(live,indent=2),encoding='utf-8')
for h in (R/'instrumented').glob('*.hpp'):
    if (R/h.name).exists():assert sha(h)==sha(R/h.name),h.name
parent=json.loads((R.parent/'navigation_proposal_prior_v11/protocol.json').read_text());names=set(parent['frozen_source_sha256'])
names.update(['candidate_policy.hpp','response_model_old.json','response_weights_refit.hpp','verify_v13.py','batch_v13.py','response_numpy.py'])
frozen={name:sha(R/name) for name in names};frozen.update(expected)
trials=[]
for seed in [8841,8842,8843]:
    for mission in ['reverse_near','reverse_goal']:
        for mode in arms:trials.append(dict(label='eval'+str(seed),seed=seed,mission=mission,mode=mode,scenario='baseline'))
for mode in arms:trials.append(dict(label='reg8841',seed=8841,mission='lateral_goal',mode=mode,scenario='baseline'))
protocol=dict(date='2026-12-12',development_seed=8850,held_out_seeds=[8841,8842,8843],arms=arms,trials=trials,mode_ids=MODE_IDS,
    image_id=image,frozen_source_sha256=frozen,effective_yaml_sha256={m:hashlib.sha256(parameters(m).encode()).hexdigest() for m in arms},
    model_sha256={'old':sha(R/'response_model_old.json'),'refit':sha(R/'response_model.json')},data_protocol_sha256=sha(R/'data_protocol.json'),model_gate_sha256=sha(R/'mixed_model_validation.json'),
    unchanged_parent='navigation_proposal_prior_v11',success=parent['success'].replace('prior3/3','best3/3'),stall_definition=parent['stall_definition'],
    rules=['No tuning after freeze','All physical constraints/geometry/goals/costs/temperature unchanged','best is sampled MPC,no SG;other arms preserve their selection','Seeds vary optimizer noise,not physical plant','One run per scheduled case,no automatic retries;emergency zero exceptions explicit'])
assert len(set(protocol['effective_yaml_sha256'].values()))==1
(R/'protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8');print('FROZEN_V13',len(trials),image)
