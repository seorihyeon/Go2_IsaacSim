from pathlib import Path
import json,hashlib,subprocess
from configuration import parameters
from control import MODE_IDS
R=Path(__file__).resolve().parent;D=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe';assert not (R/'protocol.json').exists()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert json.loads((R/'evidence/source_scope_audit.json').read_text())['optimizer_changes_only_score_block']
assert json.loads((R/'evidence/stall_boundary_checks.json').read_text())['passed']
unit=json.loads((R/'evidence/score_mutations.json').read_text());assert len(unit)==4 and unit[0]['returncode']==0 and all(v['returncode']!=0 and 'terminate called' in v['stderr'] for v in unit[1:])
saved=json.loads((R/'evidence/same_snapshot_policy_audit.json').read_text());assert saved['same_bank_model_critic_exact'] and all(v.get('passed',v.get('rejected',False)) for v in saved['checks'])
for mode in ['original','identified','prior']:
    s=json.loads((R/'results'/f'pilot8650_{mode}_reverse_near_baseline'/'selection_audit.json').read_text())['summary'];assert s['normal_rate_violation_samples']==0 and s['duplicate_optimizer_frames']==0
image=subprocess.run([D,'image','inspect','isaac-go2-prior:v11','--format','{{.Id}}'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout.strip()
output=subprocess.run([D,'run','--rm','isaac-go2-prior:v11','bash','-lc','sha256sum /tmp/go2_sync/instrumented/* /tmp/go2_sync/CMakeLists.txt'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout
image_manifest={line.split()[1].replace('/tmp/go2_sync/',''):line.split()[0] for line in output.splitlines()};expected={p.relative_to(R).as_posix():sha(p) for p in (R/'instrumented').iterdir() if p.is_file()};expected['CMakeLists.txt']=sha(R/'CMakeLists.txt');assert image_manifest==expected
(R/'evidence/image_source_parity.json').write_text(json.dumps(image_manifest,indent=2),encoding='utf-8')
runtime=['CMakeLists.txt','Dockerfile','python.cmd','run_hidden.py','pipeline.py','freeze.py','configuration.py','control.py','controller_contract.json','contract_generated.hpp','command_core.hpp','selection_core.hpp','selection_runtime.hpp','sync_gate.hpp','trace_sink.hpp','proposal_score.hpp','score_contract.hpp','response_model.json','response_weights.hpp','settings.py','nav_server.py','nav_launch.py','navigate.xml','nav2.yaml','run_navigation.py','layout.py','missions.py','scanner.py','footprint.py','geometry_profiles.json','runtime_geometry.py','robot_envelope.py','stopping.py','clock_math.py','start_nav.sh','verify_v11.py','audit_common.py','actuation_audit.py','trace_io.py','response_numpy.py','analyze.py','verify_robot_geometry.py','batch_v11.py']
runtime+=['stagnation_analysis.py','stall_metrics.py']
frozen={name:sha(R/name) for name in runtime};frozen.update({p.relative_to(R).as_posix():sha(p) for p in (R/'instrumented').iterdir() if p.is_file()})
trials=[]
for seed in [8731,8732,8733]:
    for mission in ['reverse_near','reverse_goal']:
        for mode in ['original','identified','prior']:trials.append(dict(label='eval'+str(seed),seed=seed,mission=mission,mode=mode,scenario='baseline',cohort='rear'))
for mode in ['original','identified','prior']:trials.append(dict(label='reg8731',seed=8731,mission='lateral_goal',mode=mode,scenario='baseline',cohort='lateral'))
p=dict(date='2026-12-12',development_seed=8650,held_out_seeds=[8731,8732,8733],trials=trials,image_id=image,frozen_source_sha256=frozen,
    effective_yaml_sha256={mode:hashlib.sha256(parameters(mode).encode()).hexdigest() for mode in ['original','identified','prior']},mode_ids=MODE_IDS,
    objective='Finite slots q_i=1/2000, min_w w.J+T KL(w||q); numerically critic-only softmax/removing cross on same bank; not exact continuous mixed-proposal importance correction',
    unchanged_parent='navigation_command_model_v10',model_sha256=sha(R/'response_model.json'),
    success='Existing arrival+stopping criterion preserved; final<=.25m separately; stable near-goal resolution requires prior3/3 both criteria',
    stall_definition='Nonoverlap complete1s outside.25m;source ACK for each ended interval is previous row,fresh0 throughout;>=80% applied planar-command norm>=.03;goal-distance gain<.02=>progress-stall;also mean actual planar speed<.01=>translation-stall',
    rules=['No tuning or model/sampler changes after evaluation','No automatic rerun of incomplete trial','Same input caps,norm,slew,SG,guard,27colliders,pad,goals,progress checker and five critics',
    'A retains original cross; legacyNN versus priorNN isolates score change on identical algorithm components,not identical closed-loop future banks',
    'Seeds vary optimizer noise only; physical plant fixed; physics pauses during compute','Terminal/emergency zero slew exceptions counted'])
(R/'protocol.json').write_text(json.dumps(p,indent=2),encoding='utf-8');print('FROZEN_V11',len(trials),image,flush=True)
