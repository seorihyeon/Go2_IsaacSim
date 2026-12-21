"""Freeze image, model, source and held-out comparison schedule."""
from pathlib import Path
import json,hashlib,subprocess
from control import MODES
from configuration import parameters
R=Path(__file__).resolve().parent;D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
assert not (R/'protocol.json').exists()
assert json.loads((R/'model_validation.json').read_text())['validation_gate']['passed']
assert json.loads((R/'evidence/baseline_guard_parity.json').read_text())['passed']
assert len(json.loads((R/'evidence/data_audit.json').read_text())['episodes'])==38
assert len(json.loads((R/'evidence/execution_audit_mutations.json').read_text())['rejected'])==4
for name in ['pilot8530_original_reverse_near_baseline','pilot8530_command_reverse_goal_baseline','pilot8530audit_identified_reverse_goal_baseline']:
    s=json.loads((R/'results'/name/'selection_audit.json').read_text())['summary'];assert s['normal_rate_violation_samples']==0 and s['duplicate_optimizer_frames']==0
assert (R/'response_model.json').read_bytes()==(R/'evidence/fit36_coverage_attempt/response_model.json').read_bytes()
mutations=json.loads((R/'evidence/command_mutations.json').read_text());assert len(mutations)==7
assert mutations[0]['name']=='correct' and mutations[0]['returncode']==0
assert {m['name'] for m in mutations[1:]}=={'offset0','history_not_shifted','commands_overwritten','wrong_end_heading','gaussian_disabled','raw_noise_replaced_with_body_velocity'}
assert all(m['returncode']!=0 and 'terminate called' in m['stderr'] for m in mutations[1:])
assert json.loads((R/'evidence/critic_shadow_parity.json').read_text())['passed']
image=subprocess.run([D,'image','inspect','isaac-go2-command:v10','--format','{{.Id}}'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout.strip()
for f in ['sync_gate.hpp','selection_core.hpp','selection_runtime.hpp','contract_generated.hpp','command_core.hpp','response_weights.hpp','trace_sink.hpp']:assert (R/f).read_bytes()==(R/'instrumented'/f).read_bytes(),f
header_sha=hashlib.sha256((R/'response_weights.hpp').read_bytes()).hexdigest()
image_header=subprocess.run([D,'run','--rm','isaac-go2-command:v10','sha256sum','/tmp/go2_sync/instrumented/response_weights.hpp'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout.split()[0];assert image_header==header_sha
image_sources=subprocess.run([D,'run','--rm','isaac-go2-command:v10','bash','-lc','sha256sum /tmp/go2_sync/instrumented/* /tmp/go2_sync/CMakeLists.txt'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout
image_source_manifest={line.split()[1].replace('/tmp/go2_sync/',''):line.split()[0] for line in image_sources.splitlines()}
expected_image_sources={p.relative_to(R).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in (R/'instrumented').iterdir() if p.is_file()}
expected_image_sources['CMakeLists.txt']=hashlib.sha256((R/'CMakeLists.txt').read_bytes()).hexdigest();assert image_source_manifest==expected_image_sources
(R/'evidence/image_source_parity.json').write_text(json.dumps(image_source_manifest,indent=2),encoding='utf-8')
frozen={p.relative_to(R).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in R.iterdir() if p.is_file() and (p.suffix in ['.py','.json','.yaml','.xml','.hpp','.sh','.cmd','.cpp'] or p.name in ['Dockerfile','CMakeLists.txt']) and p.name!='protocol.json'}
frozen.update({p.relative_to(R).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in (R/'instrumented').iterdir() if p.is_file()})
trials=[]
for seed in [8621,8622,8623]:
    for mission in ['reverse_near','reverse_goal']:
        for mode in MODES:trials.append(dict(label='eval'+str(seed),seed=seed,mode=mode,mission=mission,scenario='baseline',cohort='rear'))
for mode in MODES:trials.append(dict(label='reg8621',seed=8621,mode=mode,mission='lateral_goal',scenario='baseline',cohort='lateral'))
report=dict(date='2026-12-12',development_seed=8530,held_out_seeds=[8621,8622,8623],trials=trials,image_id=image,model_header_sha256=header_sha,
    frozen_source_sha256=frozen,effective_yaml_sha256={m:hashlib.sha256(parameters(m).encode()).hexdigest() for m in MODES},
    rules=['Same five critics, command limits,27 colliders,.03m padding,goals,progress checker',
    'No tuning after held-out evaluation; no automatic rerun of incomplete artifacts',
    'A preserves stock scoring/sampling; common final guard now3s; stored v8 original973frames guard parity only',
    'B/C constrained correlated/primitive proposal with MPPI-style softmax; gamma is score,not exact importance correction',
    'B/C history includes raw interval-mean body velocity and actually applied command',
    'B/C prediction and guard change together;same-bank costs and final-plan guard shadows logged',
    'No hardware/noisy localization/friction randomization;seeds change optimizer noise;physics pauses during computation',
    'Overlapping windows are not independent episodes;emergency and terminal zero slew exceptions counted'])
(R/'protocol.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print('FROZEN_V10',len(trials),image,header_sha,flush=True)
