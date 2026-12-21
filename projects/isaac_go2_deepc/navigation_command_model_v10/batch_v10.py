import json,sys,subprocess,time
from pathlib import Path
from freeze import check
R=Path(__file__).resolve().parent;protocol=json.loads((R/'protocol.json').read_text());check('evaluation');progress=[];start=time.monotonic()
for index,t in enumerate(protocol['trials']):
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=R/'results'/name
    if (folder/'selection_audit.json').exists():progress.append(dict(name=name,state='already_verified'));continue
    assert not folder.exists(),('Incomplete trial requires investigation,not automatic rerun',name)
    command=[sys.executable,'-X','utf8','pipeline.py']
    for key in ['label','mode','mission','scenario','seed']:command+=['--'+key,str(t[key])]
    print('TRIAL_BEGIN',index+1,len(protocol['trials']),name,flush=True)
    with (R/'work'/(name+'_pipeline.log')).open('w',encoding='utf-8') as log:subprocess.run(command,cwd=R,check=True,creationflags=subprocess.CREATE_NO_WINDOW,stdout=log,stderr=subprocess.STDOUT)
    with (R/'work'/(name+'_verify.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8','verify_v10.py','--label',name],cwd=R,check=True,creationflags=subprocess.CREATE_NO_WINDOW,stdout=log,stderr=subprocess.STDOUT)
    s=json.loads((folder/'selection_audit.json').read_text())['summary'];progress.append(dict(name=name,state='verified',elapsed_wall_s=time.monotonic()-start,verdict=s['verdict'],distance_m=s['position_error_m']))
    (R/'work/batch_progress.json').write_text(json.dumps(progress,indent=2),encoding='utf-8');print('TRIAL_VERIFIED',index+1,len(protocol['trials']),json.dumps(progress[-1]),flush=True)
print('ALL_FROZEN_TRIALS_VERIFIED',len(progress),flush=True)
