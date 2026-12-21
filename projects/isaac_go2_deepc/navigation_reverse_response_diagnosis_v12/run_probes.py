"""Hidden SDK runner; no terminal popups; no ROS or Docker."""
from pathlib import Path
import subprocess,sys
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11'
for world in ['free','room']:
    with (R/'work'/f'probe_{world}.log').open('w',encoding='utf-8') as f:
        proc=subprocess.Popen(['cmd.exe','/d','/c',str(B/'python.cmd'),str(R/'probe.py'),'--world',world],cwd=R,stdout=f,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
        print('START',world,proc.pid,flush=True);code=proc.wait();print('EXIT',world,code,flush=True)
        if code:sys.exit(code)
