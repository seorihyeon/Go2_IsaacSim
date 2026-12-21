"""Run each frozen native trial once, then independently audit its raw output."""
import json,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
from freeze import check
protocol=json.loads((HERE/'protocol.json').read_text());check('evaluation')
progress=[];start=time.monotonic()
for index,trial in enumerate(protocol['trials']):
    name=f"{trial['label']}_{trial['mode']}_{trial['mission']}_{trial['scenario']}"
    marker=HERE/'results'/name/'selection_audit.json'
    if marker.exists():
        progress.append(dict(name=name,state='already_verified'));continue
    assert not (HERE/'results'/name).exists(),('Incomplete trial requires explicit investigation, not automatic rerun',name)
    command=[sys.executable,'-X','utf8','pipeline.py']
    for key in ['label','mode','mission','scenario','seed']:command+=['--'+key,str(trial[key])]
    print('TRIAL',index+1,len(protocol['trials']),name,flush=True)
    with (HERE/'work'/(name+'_pipeline.log')).open('w',encoding='utf-8') as log:
        subprocess.run(command,cwd=HERE,check=True,creationflags=subprocess.CREATE_NO_WINDOW,stdout=log,stderr=subprocess.STDOUT)
    subprocess.run([sys.executable,'-X','utf8','verify_v8.py','--label',name],cwd=HERE,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    progress.append(dict(name=name,state='verified',elapsed_wall_s=time.monotonic()-start))
    (HERE/'work'/'batch_progress.json').write_text(json.dumps(progress,indent=2),encoding='utf-8')
print('ALL_FROZEN_TRIALS_VERIFIED',len(progress),flush=True)
