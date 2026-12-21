from pathlib import Path
import json,subprocess,sys
from freeze import check
R=Path(__file__).resolve().parent;p=json.loads((R/'protocol.json').read_text());check('batch')
for i,t in enumerate(p['trials']):
    name=f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}";assert not (R/'results'/name).exists(),name
    print('TRIAL_BEGIN',i+1,len(p['trials']),name,flush=True)
    with (R/'work'/(name+'_pipeline.log')).open('w',encoding='utf-8') as log:
        subprocess.run([sys.executable,'-X','utf8','pipeline.py','--label',t['label'],'--mode',t['mode'],'--mission',t['mission'],'--scenario',t['scenario'],'--seed',str(t['seed'])],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    with (R/'work'/(name+'_audit.log')).open('w',encoding='utf-8') as log:
        subprocess.run([sys.executable,'-X','utf8','verify_v13.py','--label',name],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    result=json.loads((R/'results'/name/'selection_audit.json').read_text())['summary'];check('between')
    print('TRIAL_VERIFIED',i+1,name,result['verdict'],result['position_error_m'],flush=True)
print('ALL_FROZEN_TRIALS_VERIFIED',len(p['trials']),flush=True)
