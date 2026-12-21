from pathlib import Path
import subprocess,sys,time,json
from freeze import check
R=Path(__file__).resolve().parent;p=json.loads((R/'protocol.json').read_text());check('evaluation');progress=[];start=time.monotonic()
for i,t in enumerate(p['trials']):
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";folder=R/'results'/name
    if (folder/'selection_audit.json').exists():progress.append(dict(name=name,state='already_verified'));continue
    assert not folder.exists(),('Incomplete trial requires investigation,not rerun',name)
    cmd=[sys.executable,'-X','utf8','pipeline.py']
    for key in ['label','mode','mission','scenario','seed']:cmd+=['--'+key,str(t[key])]
    print('TRIAL_BEGIN',i+1,len(p['trials']),name,flush=True)
    with (R/'work'/(name+'_pipeline.log')).open('w',encoding='utf-8') as log:subprocess.run(cmd,cwd=R,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW,check=True)
    with (R/'work'/(name+'_verify.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8','verify_v11.py','--label',name],cwd=R,stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW,check=True)
    s=json.loads((folder/'selection_audit.json').read_text())['summary'];progress.append(dict(name=name,state='verified',verdict=s['verdict'],distance_m=s['position_error_m'],elapsed_wall_s=time.monotonic()-start));(R/'work/batch_progress.json').write_text(json.dumps(progress,indent=2),encoding='utf-8');print('TRIAL_VERIFIED',i+1,len(p['trials']),json.dumps(progress[-1]),flush=True)
print('ALL_FROZEN_TRIALS_VERIFIED',len(progress),flush=True)
