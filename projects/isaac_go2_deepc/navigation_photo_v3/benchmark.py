"""Fixed settings, repeated native trials. No outcome-based tuning or silent retries."""
from pathlib import Path
import json
import subprocess
import sys
import hashlib
from layout import SCENARIOS
from analyze import analyze

HERE=Path(__file__).resolve().parent
results=[]
for repeat in [1,2]:
    for scenario in SCENARIOS:
        protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
        for name,digest in protocol['frozen_control_files'].items():
            assert hashlib.sha256((HERE/name).read_bytes()).hexdigest()==digest, name+' changed after freeze'
        label=f'final{repeat}'
        subprocess.run([sys.executable,'-X','utf8',str(HERE/'pipeline.py'),
                        '--scenario',scenario,'--label',label],cwd=HERE,check=True,
                       creationflags=subprocess.CREATE_NO_WINDOW)
        metrics=analyze(HERE/'results'/f'{label}_{scenario}')
        results.append(metrics)
        (HERE/'results'/'final_verification.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
        print('RAW_VERIFIED',json.dumps(metrics),flush=True)
