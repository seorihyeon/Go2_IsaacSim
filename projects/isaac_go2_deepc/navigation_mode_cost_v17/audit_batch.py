import os,sys,subprocess,json,time
from pathlib import Path
from freeze import check
R=Path(__file__).resolve().parent
trials=json.loads((R/'protocol.json').read_text())['trials']
failed=set()
while True:
    pending=0
    for t in trials:
        n=t['name'];f=R/'results'/n
        if (f/'selection_audit.json').exists() or n in failed:continue
        if not (f/'result.json').exists() or not (R/'work'/(n+'_live_controller.yaml')).exists():
            pending+=1;continue
        check('audit')
        with (R/'work'/(n+'_audit.log')).open('w') as log:
            rc=subprocess.run([sys.executable,'-X','utf8','verify_v17.py','--label',n],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW).returncode
        if rc:
            print('CHECK ERROR',n,flush=True);failed.add(n)
            if len(failed)>=2:sys.exit(2)
        else:
            a=json.loads((f/'selection_audit.json').read_text())['summary']
            print('AUDIT',n,a['verdict'],round(a['position_error_m'],4),a['optimizer_frames'],flush=True)
    if not pending or '--once' in sys.argv:break
    time.sleep(8)
if failed:sys.exit(1)
