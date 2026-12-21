"""After main trials only: autonomous side/back goals with the frozen MPPI tuning."""
from pathlib import Path
import hashlib,json,shutil,subprocess,sys
HERE=Path(__file__).resolve().parent

def main():
    protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
    assert all((HERE/'results'/f"{t['label']}_{t['mode']}_{t['mission']}_{t['scenario']}"/'verification.json').exists() for t in protocol['trials']), 'Finish main trials before optional probes'
    target=HERE/'motion_probes'
    if not target.exists():
        target.mkdir()
        for name in protocol['frozen_source_sha256']:
            shutil.copy2(HERE/name,target/name)
        for name in ['work','results','figures']:(target/name).mkdir()
        # Only the goal fixtures and parser choice change; controller and geometry
        # sources are byte-identical to the main comparison.
        f=target/'missions.py';s=f.read_text(encoding='utf-8')
        s=s.replace("MISSIONS=['room','chair_gate','gate_aligned']","MISSIONS=['room','chair_gate','gate_aligned','reverse_probe','lateral_probe']")
        s=s.replace('def goals(mission):','def goals(mission):\n    if mission==\'reverse_probe\':return [[.6,0.]]\n    if mission==\'lateral_probe\':return [[.5,1.]]')
        s=s.replace('def start(mission):','def start(mission):\n    if mission==\'reverse_probe\':return [1.5,0.]\n    if mission==\'lateral_probe\':return [.5,0.]')
        f.write_text(s,encoding='utf-8')
        f=target/'pipeline.py';s=f.read_text(encoding='utf-8').replace("choices=['room','gate_aligned']","choices=['room','gate_aligned','reverse_probe','lateral_probe']");f.write_text(s,encoding='utf-8')
        changed=['missions.py','pipeline.py']
        for name,sha in protocol['frozen_source_sha256'].items():
            if name not in changed:assert hashlib.sha256((target/name).read_bytes()).hexdigest()==sha
        (target/'probe_protocol.json').write_text(json.dumps(dict(purpose='autonomous side/rear-goal command wiring; not included in main16',changed_only=changed,
          initial_heading_rad=0.,reverse_start=[1.5,0.],reverse_goal=[.6,0.],lateral_start=[.5,0.],lateral_goal=[.5,1.],
          controller='same frozen MPPI settings, no axis forced or minimum-command postprocessing'),indent=2)+'\n',encoding='utf-8')
    for mission in ['reverse_probe','lateral_probe']:
        name=f'pilot_motion_mppi_{mission}_baseline'
        if (target/'results'/name/'verification.json').exists():continue
        with (target/'work'/(mission+'.log')).open('w',encoding='utf-8') as log:
            subprocess.run([sys.executable,'pipeline.py','--mode','mppi','--scenario','baseline','--mission',mission,'--label','pilot_motion'],cwd=target,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
            subprocess.run([sys.executable,'verify_trial.py',name],cwd=target,stdout=log,stderr=subprocess.STDOUT,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
        print('PROBE_VERIFIED',mission,flush=True)

if __name__=='__main__':main()
