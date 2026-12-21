import sys,subprocess
from pathlib import Path
R=Path(__file__).resolve().parent
for mode,mission in [('original','reverse_near'),('command','reverse_goal')]:
    name=f'pilot8530_{mode}_{mission}_baseline'
    with (R/'work'/(name+'_pipeline.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8','pipeline.py','--label','pilot8530','--mode',mode,'--mission',mission,'--seed','8530'],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    with (R/'work'/(name+'_verify.log')).open('w',encoding='utf-8') as log:subprocess.run([sys.executable,'-X','utf8','verify_v10.py','--label',name],cwd=R,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
    print('PILOT_RUNTIME_VERIFIED',name,flush=True)
