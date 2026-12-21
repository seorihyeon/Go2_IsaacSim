"""Double-click entry point: deliberate Isaac GUI, no terminal helper windows."""
from pathlib import Path
from datetime import datetime
import argparse
import ctypes
import json
import msvcrt
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent
DOCKER=r'C:\Program Files\Docker\Docker\resources\bin\docker.exe'
parser=argparse.ArgumentParser()
parser.add_argument('--scenario',default='baseline',choices=['baseline','pulled_chairs','blocked_main'])
parser.add_argument('--profile',choices=['legacy','measured'],default='measured')
parser.add_argument('--mission',choices=['room','gate_aligned'],default='room')
args=parser.parse_args()
HERE.joinpath('work').mkdir(exist_ok=True)
label='demo_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')
exit_code=1
try:
    with (HERE/'work'/'demo.lock').open('a+b') as lock:
        lock.seek(0)
        msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
        with (HERE/'work'/f'{label}.log').open('w',encoding='utf-8') as log:
            options=dict(creationflags=subprocess.CREATE_NO_WINDOW,stdout=log,stderr=subprocess.STDOUT)
            available=subprocess.run([DOCKER,'info','--format','{{.ServerVersion}}'],timeout=15,**options)
            if available.returncode:
                subprocess.run([DOCKER,'desktop','start','--detach'],check=True,timeout=30,**options)
                deadline=time.monotonic()+180
                while time.monotonic()<deadline:
                    if subprocess.run([DOCKER,'info','--format','{{.ServerVersion}}'],timeout=15,**options).returncode==0:
                        break
                    time.sleep(2)
                else:raise RuntimeError('Docker Desktop startup timeout; see work log')
            exit_code=subprocess.run([sys.executable,'-X','utf8',str(HERE/'pipeline.py'),
                                      '--scenario',args.scenario,'--label',label,'--gui',
                                      '--profile',args.profile,'--mission',args.mission],
                                     cwd=HERE,**options).returncode
        if exit_code:
            raise RuntimeError(f'Navigation process failed; {HERE / "work" / (label+".log")}')
        output=HERE/'results'/f'{label}_{args.profile}_{args.scenario}'
        result=json.loads((output/'result.json').read_text(encoding='utf-8'))
        from analyze import analyze
        verified=analyze(output)
        (output/'independent_verification.json').write_text(json.dumps(verified,indent=2)+'\n',encoding='utf-8')
        if verified['verdict'] not in ['arrived','no_route_stopped']:
            raise RuntimeError(f'Navigation result: {verified["verdict"]}; {output}')
except Exception as exc:
    (HERE/'work'/f'{label}_error.txt').write_text(repr(exc),encoding='utf-8')
    ctypes.windll.user32.MessageBoxW(0,str(exc),'Go2 simulation',0x10)
    exit_code=1
raise SystemExit(exit_code)
