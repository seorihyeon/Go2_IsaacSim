"""Freeze runtime, held-out trial schedule and image before evaluation."""
from pathlib import Path
import hashlib,json,subprocess
from configuration import parameters
HERE=Path(__file__).resolve().parent
DOCKER=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
def main():
    assert not (HERE/'protocol.json').exists()
    image=subprocess.run([DOCKER,'image','inspect','isaac-go2-sync:v8','--format','{{.Id}}'],capture_output=True,text=True,check=True,creationflags=subprocess.CREATE_NO_WINDOW).stdout.strip()
    frozen={p.relative_to(HERE).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in HERE.iterdir()
        if p.is_file() and (p.suffix in ['.py','.json','.yaml','.xml','.hpp','.sh','.cmd','.cpp'] or p.name in ['Dockerfile','CMakeLists.txt']) and p.name!='protocol.json'}
    frozen.update({p.relative_to(HERE).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in (HERE/'instrumented').iterdir() if p.is_file()})
    trials=[]
    for seed in [8141,8142,8143]:
        for mission in ['reverse_near','reverse_goal']:
            for mode in ['original','mean','best']:
                trials.append(dict(label='eval'+str(seed),seed=seed,mission=mission,mode=mode,scenario='baseline',cohort='rear_main'))
    for mode in ['original','mean','best']:
        trials.append(dict(label='reg8141',seed=8141,mission='lateral_goal',mode=mode,scenario='baseline',cohort='lateral_regression'))
    protocol=dict(date='2026-12-11',development_seed=8030,held_out_seeds=[8141,8142,8143],trials=trials,image_id=image,
        frozen_source_sha256=frozen,effective_yaml_sha256={mode:hashlib.sha256(parameters(mode).encode()).hexdigest() for mode in ['original','mean','best']},
        rules=['No coefficient tuning after held-out evaluation starts','One raw 2000-candidate bank per accepted observation; no hidden fallback retries',
               'No valid raw candidate means zero, with explicit count','Common amplitude, executed rate and predictive padded footprint guard',
               'Original reference includes common guard; mean versus best isolates selection on identical feasible subset, without SG',
               'Static scene and exact simulator pose; no real robot access; publication stamp is not proof of latest scan processing',
               'Seeds change optimizer Gaussian noise, not physics parameters; compare exact same-frame shadows separately from closed-loop trials',
               'Emergency and terminal zero rate exceptions reported separately; no claim of hard slew safety on emergency zero'])
    earlier=HERE/'work'/'protocol_before_trace_fix.json'
    if earlier.exists():
        previous=json.loads(earlier.read_text())
        changed=[name for name,digest in previous['frozen_source_sha256'].items()
                 if frozen.get(name)!=digest]
        assert set(changed)<=set(['trace_sink.hpp','instrumented/trace_sink.hpp','freeze_protocol.py']),changed
        assert previous['trials']==trials and previous['effective_yaml_sha256']==protocol['effective_yaml_sha256']
        protocol['measurement_amendment']=dict(reason='Thread-local trace id collided after Nav2 FollowPath worker restart; use process-wide atomic record id and exclusive file creation.',
            excluded_attempts=6,excluded_index='work/measurement_before_trace_fix/index.json',previous_protocol='work/protocol_before_trace_fix.json',
            changed_existing_files=changed,control_math_and_constraints_unchanged=True,all_21_conditions_remeasured=True,
            earlier_8141_observations_seen=True,no_control_tuning_after_earlier_observations=True)
    (HERE/'protocol.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8')
    print('FROZEN',len(trials),image,flush=True)
if __name__=='__main__':main()
