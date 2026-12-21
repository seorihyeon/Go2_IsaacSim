"""Fixed settings, repeated native trials. No outcome-based tuning or silent retries."""
from pathlib import Path
import json
import subprocess
import sys
import hashlib
from analyze import analyze

HERE=Path(__file__).resolve().parent
results=[]
protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
tasks=protocol['trials']
assert len(tasks)==16
assert len({(t['label'],t['profile'],t['scenario']) for t in tasks})==16
for index,task in enumerate(tasks,1):
    for name,digest in protocol['frozen_control_files'].items():
        assert hashlib.sha256((HERE/name).read_bytes()).hexdigest()==digest,name+' changed after freeze'
    print('TRIAL_INDEX',index,'OF',len(tasks),json.dumps(task),flush=True)
    subprocess.run([sys.executable,'-X','utf8',str(HERE/'pipeline.py'),
                    '--scenario',task['scenario'],'--label',task['label'],
                    '--profile',task['profile'],'--mission',task['mission']],cwd=HERE,check=True,
                   creationflags=subprocess.CREATE_NO_WINDOW)
    name=f"{task['label']}_{task['profile']}_{task['scenario']}"
    metrics=analyze(HERE/'results'/name)
    results.append(metrics)
    (HERE/'results/final_verification.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
    print('RAW_VERIFIED',json.dumps(metrics),flush=True)
