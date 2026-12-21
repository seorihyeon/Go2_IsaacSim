from pathlib import Path
import subprocess
R=Path(__file__).resolve().parent;B=R.parent/'navigation_proposal_prior_v11'
with (R/'work/probe_components.log').open('w',encoding='utf-8') as f:
    p=subprocess.Popen(['cmd.exe','/d','/c',str(B/'python.cmd'),str(R/'probe_ablation.py'),'--world','free'],cwd=R,stdout=f,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
    print('COMPONENT_START',p.pid,flush=True);code=p.wait();print('COMPONENT_EXIT',code,flush=True)
raise SystemExit(code)
