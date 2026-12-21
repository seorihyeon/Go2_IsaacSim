"""Predeclared alternating repetitions; stop on infrastructure error, keep failures."""
from pathlib import Path
import hashlib,json,subprocess,sys,time
from verify_trial import verify

HERE=Path(__file__).resolve().parent

def main():
    protocol=json.loads((HERE/'protocol.json').read_text(encoding='utf-8'))
    from freeze import check_frozen
    for trial in protocol['trials']:
        check_frozen(trial['label'])
        name=f"{trial['label']}_{trial['mode']}_{trial['mission']}_{trial['scenario']}"
        folder=HERE/'results'/name
        if (folder/'verification.json').exists():
            print('PRESERVED_VERIFIED',name,flush=True);continue
        assert not folder.exists(),f'Incomplete pre-existing trial requires audit: {name}'
        print('BATCH_BEGIN',name,time.time(),flush=True)
        subprocess.run([sys.executable,'pipeline.py',*[v for key in ['label','mode','scenario','mission'] for v in ['--'+key,trial[key]]]],
                       cwd=HERE,stdout=sys.stdout,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW,check=True)
        result=verify(folder)
        print('BATCH_VERIFIED',json.dumps(result),flush=True)
    print('ALL_TRIALS_VERIFIED',flush=True)

if __name__=='__main__':main()
