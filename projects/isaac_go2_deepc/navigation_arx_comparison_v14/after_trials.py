import time,subprocess,sys
from pathlib import Path
R=Path(__file__).resolve().parent
def run(script):
    print('BEGIN',script,time.ctime(),flush=True)
    subprocess.run([sys.executable,'-X','utf8',script],cwd=R,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
if __name__=='__main__':
    plan=__import__('json').loads((R/'protocol.json').read_text())
    for _ in range(130):
        if all((R/'results'/t['name']/'selection_audit.json').exists() for t in plan['trials']) and 'COMPLETE' in (R/'work/batch.log').read_text(encoding='utf8'):break
        time.sleep(5)
    else:raise TimeoutError('Check per-trial results')
    for f in ['aggregate.py','benchmark.py','safety_details.py','stall_replay.py','secondary.py','audit_quality.py']:run(f)
    print('CHECKS COMPLETE',flush=True)
